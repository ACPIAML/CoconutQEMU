/*
 * Renesas R-Car Gen2 system DMA controller
 *
 * Channels run to completion as long as their request line is asserted.
 * Descriptor mode has to be enabled with a property.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "hw/core/irq.h"
#include "hw/core/qdev-properties.h"
#include "hw/dma/rcar_dmac.h"
#include "system/address-spaces.h"
#include "system/dma.h"
#include "migration/vmstate.h"

#define DMAISTA     0x20
#define DMASEC      0x30
#define DMAOR       0x60
#define   DMAOR_AE      0x0004
#define   DMAOR_DME     0x0001
#define DMACHCLR    0x80
#define CH_BASE     0x8000
#define CH_SIZE     0x80
#define DESC_BASE   0xa000

/* Channel registers, as word indexes */
#define SAR         (0x00 / 4)
#define DAR         (0x04 / 4)
#define TCR         (0x08 / 4)
#define CHCR        (0x0c / 4)
#define   CHCR_CAE      0x80000000
#define   CHCR_DPM      0x30000000  /* descriptor mode */
#define   CHCR_DPM_ONCE 0x10000000
#define   CHCR_RPT_SAR  0x08000000  /* what is taken from descriptors */
#define   CHCR_RPT_DAR  0x04000000
#define   CHCR_RPT_TCR  0x02000000
#define   CHCR_DSE      0x00080000  /* end of a descriptor, and its interrupt */
#define   CHCR_DSIE     0x00040000
#define   CHCR_RS_AUTO  0x00000400
#define   CHCR_RS_DMARS 0x00000800
#define   CHCR_IE       0x00000004
#define   CHCR_TE       0x00000002
#define   CHCR_DE       0x00000001
#define FIXSAR      (0x10 / 4)      /* address bits 39 to 32 */
#define FIXDAR      (0x14 / 4)
#define TCRB        (0x18 / 4)
#define CHCRB       (0x1c / 4)
#define   CHCRB_DRST    0x00008000
/* A second view of SAR, DAR and CHCR, with the length in bytes */
#define SAR_T       (0x20 / 4)
#define DAR_T       (0x24 / 4)
#define TSR         (0x28 / 4)
#define CHCR_T      (0x2c / 4)
#define DMARS       (0x40 / 4)
#define DPBASE      (0x50 / 4)
#define   DPBASE_SEL    0x00000001  /* descriptors are in the controller */

static void rcar_dmac_update_irq(RCarDMACState *s, int n)
{
    uint32_t chcr = s->ch[n][CHCR];

    qemu_set_irq(s->irq[n], ((chcr & CHCR_IE) && (chcr & CHCR_TE)) ||
                            ((chcr & CHCR_DSIE) && (chcr & CHCR_DSE)));
}

static bool rcar_dmac_uses_descriptors(RCarDMACState *s, int n)
{
    return s->descriptors && (s->ch[n][CHCR] & CHCR_DPM);
}

/* Continue with the next descriptor. The pointer is then one ahead. */
static void rcar_dmac_load_descriptor(RCarDMACState *s, int n)
{
    uint32_t *r = s->ch[n];
    unsigned last = extract32(r[CHCRB], 24, 8);
    unsigned next = extract32(r[CHCRB], 16, 8);
    hwaddr offset = (r[DPBASE] & ~0xf) + next * 16;
    uint32_t d[3];
    int i;

    if (r[DPBASE] & DPBASE_SEL) {
        for (i = 0; i < ARRAY_SIZE(d); i++) {
            d[i] = s->desc[(offset / 4 + i) % ARRAY_SIZE(s->desc)];
        }
    } else {
        address_space_read(&address_space_memory, offset,
                           MEMTXATTRS_UNSPECIFIED, d, sizeof(d));
        for (i = 0; i < ARRAY_SIZE(d); i++) {
            d[i] = le32_to_cpu(d[i]);
        }
    }
    if (r[CHCR] & CHCR_RPT_SAR) {
        r[SAR] = d[0];
    }
    if (r[CHCR] & CHCR_RPT_DAR) {
        r[DAR] = d[1];
    }
    if (r[CHCR] & CHCR_RPT_TCR) {
        r[TCRB] = d[2] & 0xffffff;
    }
    r[TCR] = r[TCRB];
    r[CHCRB] = deposit32(r[CHCRB], 16, 8, next >= last ? 0 : next + 1);
    s->in_bytes[n] = false;
    s->exhausted[n] = false;
}

static void rcar_dmac_finish(RCarDMACState *s, int n)
{
    uint32_t *r = s->ch[n];

    s->exhausted[n] = true;
    if (rcar_dmac_uses_descriptors(s, n)) {
        r[CHCR] |= CHCR_DSE;
        if ((r[CHCR] & CHCR_DPM) != CHCR_DPM_ONCE ||
            extract32(r[CHCRB], 16, 8)) {
            rcar_dmac_load_descriptor(s, n);
        } else {
            r[CHCR] |= CHCR_TE;
        }
    } else {
        r[CHCR] |= CHCR_TE;
    }
    rcar_dmac_update_irq(s, n);
}

static bool rcar_dmac_ready(RCarDMACState *s, int n)
{
    uint32_t *r = s->ch[n];

    /* Clearing TE does not restart a channel; that needs a new count. */
    if (s->exhausted[n] || !(s->dmaor & DMAOR_DME) || (s->dmaor & DMAOR_AE) ||
        (r[CHCR] & (CHCR_DE | CHCR_TE | CHCR_CAE)) != CHCR_DE) {
        return false;
    }
    /*
     * The guest is late if it has not seen the end of the last descriptor.
     * Real hardware would go on, but here that is not the guest's fault.
     */
    if (rcar_dmac_uses_descriptors(s, n) && r[TCR] == 1 &&
        (r[CHCR] & CHCR_DSIE) && (r[CHCR] & CHCR_DSE)) {
        return false;
    }
    if (r[CHCR] & CHCR_RS_DMARS) {
        return s->request[r[DMARS] & 0xff];
    }
    return r[CHCR] & CHCR_RS_AUTO;
}

static uint32_t rcar_dmac_step(uint32_t addr, uint32_t mode, unsigned size)
{
    return mode == 1 ? addr + size : mode == 2 ? addr - size : addr;
}

static unsigned rcar_dmac_unit_size(uint32_t chcr)
{
    static const uint8_t sizes[8] = { 1, 2, 4, 16, 32, 64, 0, 8 };

    return sizes[extract32(chcr, 3, 2) | extract32(chcr, 20, 1) << 2];
}

/* The upper bits are fixed: a transfer does not carry into them */
static hwaddr rcar_dmac_src(const uint32_t *r)
{
    return (hwaddr)(r[FIXSAR] & 0xff) << 32 | r[SAR];
}

static hwaddr rcar_dmac_dst(const uint32_t *r)
{
    return (hwaddr)(r[FIXDAR] & 0xff) << 32 | r[DAR];
}

/* Move one unit. Units wider than a register use 32-bit accesses. */
static bool rcar_dmac_unit(uint32_t *r)
{
    uint32_t chcr = r[CHCR];
    unsigned size = rcar_dmac_unit_size(chcr);
    uint32_t sm = extract32(chcr, 12, 2);
    uint32_t dm = extract32(chcr, 14, 2);
    unsigned part = MIN(size, 4);
    MemTxAttrs attrs = MEMTXATTRS_UNSPECIFIED;
    uint8_t buf[64];
    MemTxResult res = MEMTX_OK;
    unsigned i;

    if (!size) {
        return false;
    }
    for (i = 0; i < size; i += part) {
        res |= address_space_read(&address_space_memory,
                                  rcar_dmac_src(r) + (sm ? i : 0), attrs,
                                  buf + i, part);
    }
    for (i = 0; i < size; i += part) {
        res |= address_space_write(&address_space_memory,
                                   rcar_dmac_dst(r) + (dm ? i : 0), attrs,
                                   buf + i, part);
    }
    r[SAR] = rcar_dmac_step(r[SAR], sm, size);
    r[DAR] = rcar_dmac_step(r[DAR], dm, size);
    return res == MEMTX_OK;
}

/*
 * Copy as many units as possible from RAM to RAM at once. Returns the number
 * of units moved, 0 if this transfer has to be done one unit at a time.
 */
static uint32_t rcar_dmac_copy(RCarDMACState *s, int n)
{
    uint32_t *r = s->ch[n];
    uint32_t chcr = r[CHCR];
    uint64_t left = r[TCR] ?: 0x1000000;
    unsigned size = rcar_dmac_unit_size(chcr);
    MemTxAttrs attrs = MEMTXATTRS_UNSPECIFIED;
    hwaddr src = rcar_dmac_src(r), dst = rcar_dmac_dst(r);
    hwaddr len, offset;
    MemoryRegion *mr;
    uint8_t buf[4096];

    if (!size || !(chcr & CHCR_RS_AUTO) || extract32(chcr, 12, 2) != 1 ||
        extract32(chcr, 14, 2) != 1) {
        return 0;
    }
    len = MIN(left * size, sizeof(buf));
    len = MIN(len, 0x100000000ULL - MAX(r[SAR], r[DAR]));
    if (src < dst + len && dst < src + len) {
        return 0;
    }

    RCU_READ_LOCK_GUARD();
    mr = address_space_translate(&address_space_memory, src, &offset, &len,
                                 false, attrs);
    if (!memory_access_is_direct(mr, false, attrs)) {
        return 0;
    }
    mr = address_space_translate(&address_space_memory, dst, &offset, &len,
                                 true, attrs);
    if (!memory_access_is_direct(mr, true, attrs)) {
        return 0;
    }
    len -= len % size;
    if (!len ||
        address_space_read(&address_space_memory, src, attrs, buf, len) ||
        address_space_write(&address_space_memory, dst, attrs, buf, len)) {
        return 0;
    }
    r[SAR] += len;
    r[DAR] += len;
    return len / size;
}

/*
 * Move units from a device register to RAM for as long as the device has data,
 * with a single write to RAM. Returns the number of units moved, 0 if this
 * transfer has to be done one unit at a time.
 */
static uint32_t rcar_dmac_burst(RCarDMACState *s, int n)
{
    uint32_t *r = s->ch[n];
    uint32_t chcr = r[CHCR];
    uint32_t left = r[TCR] ?: 0x1000000;
    MemTxAttrs attrs = MEMTXATTRS_UNSPECIFIED;
    hwaddr len, offset;
    MemoryRegion *src, *dst;
    uint32_t done = 0;
    uint8_t buf[4096];

    if (rcar_dmac_unit_size(chcr) != 4 || extract32(chcr, 12, 2) != 0 ||
        extract32(chcr, 14, 2) != 1 || (r[SAR] & 3) || (r[DAR] & 3)) {
        return 0;
    }

    RCU_READ_LOCK_GUARD();
    len = MIN((uint64_t)left * 4, sizeof(buf));
    dst = address_space_translate(&address_space_memory, rcar_dmac_dst(r),
                                  &offset, &len, true, attrs);
    if (!memory_access_is_direct(dst, true, attrs)) {
        return 0;
    }
    left = len / 4;
    len = 4;
    src = address_space_translate(&address_space_memory, rcar_dmac_src(r),
                                  &offset, &len, false, attrs);
    if (len < 4 || memory_access_is_direct(src, false, attrs)) {
        return 0;
    }

    while (done < left && rcar_dmac_ready(s, n)) {
        uint64_t value;

        if (memory_region_dispatch_read(src, offset, &value,
                                        MO_32 | MO_LE, attrs) != MEMTX_OK) {
            /* Nothing was moved: let the caller repeat it and report it */
            break;
        }
        stl_le_p(buf + done * 4, value);
        done++;
    }
    address_space_write(&address_space_memory, rcar_dmac_dst(r), attrs, buf,
                        done * 4);
    r[DAR] += done * 4;
    return done;
}

static void rcar_dmac_run(RCarDMACState *s)
{
    bool progress;
    int n;

    /* A transfer can change a request line, which calls back in here. */
    if (s->running) {
        return;
    }
    s->running = true;
    do {
        progress = false;
        for (n = 0; n < RCAR_DMAC_CHANNELS; n++) {
            uint32_t *r = s->ch[n];

            if (rcar_dmac_ready(s, n) && (r[CHCR] & CHCR_DPM) &&
                !s->descriptors) {
                /* Not implemented, see rcar_dmac_write() */
                continue;
            }
            while (rcar_dmac_ready(s, n)) {
                uint32_t units = rcar_dmac_copy(s, n) ?: rcar_dmac_burst(s, n);

                progress = true;
                if (!units && !rcar_dmac_unit(r)) {
                    qemu_log_mask(LOG_GUEST_ERROR, "%s: ch%d address error, "
                                  "SAR %010" HWADDR_PRIx " DAR %010"
                                  HWADDR_PRIx " CHCR %08x\n", __func__, n,
                                  rcar_dmac_src(r), rcar_dmac_dst(r), r[CHCR]);
                    r[CHCR] |= CHCR_CAE;
                    s->dmaor |= DMAOR_AE;
                    qemu_set_irq(s->irq_error, 1);
                    break;
                }
                /* A count of 0 means 2^24 units */
                r[TCR] = (r[TCR] - MAX(units, 1)) & 0xffffff;
                if (!r[TCR]) {
                    rcar_dmac_finish(s, n);
                }
            }
        }
    } while (progress);
    s->running = false;
}

static void rcar_dmac_set_request(void *opaque, int line, int level)
{
    RCarDMACState *s = opaque;

    s->request[line] = level;
    if (level) {
        rcar_dmac_run(s);
    }
}

static unsigned rcar_dmac_channel_reg(hwaddr offset)
{
    unsigned reg = (offset % CH_SIZE) / 4;

    switch (reg) {
    case SAR_T:
        return SAR;
    case DAR_T:
        return DAR;
    case CHCR_T:
        return CHCR;
    default:
        return reg;
    }
}

static uint64_t rcar_dmac_read(void *opaque, hwaddr offset, unsigned size)
{
    RCarDMACState *s = opaque;
    unsigned n = (offset - CH_BASE) / CH_SIZE;
    uint32_t value = 0;

    if (offset >= CH_BASE && n < RCAR_DMAC_CHANNELS) {
        unsigned reg = rcar_dmac_channel_reg(offset);

        value = s->ch[n][reg];
        if (reg == TSR && !s->in_bytes[n]) {
            value = s->ch[n][TCR] * rcar_dmac_unit_size(s->ch[n][CHCR]);
        }
        return extract32(value, (offset & 3) * 8, size * 8);
    }
    if (offset >= DESC_BASE && offset - DESC_BASE < sizeof(s->desc)) {
        return extract32(s->desc[(offset - DESC_BASE) / 4], (offset & 3) * 8,
                         size * 8);
    }
    switch (offset) {
    case DMAISTA:
        for (n = 0; n < RCAR_DMAC_CHANNELS; n++) {
            uint32_t chcr = s->ch[n][CHCR];

            if (((chcr & CHCR_IE) && (chcr & CHCR_TE)) ||
                ((chcr & CHCR_DSIE) && (chcr & CHCR_DSE))) {
                value |= 1u << n;
            }
        }
        return value;
    case DMASEC:
        return s->secure;
    case DMAOR:
        return s->dmaor;
    case DMACHCLR:
        return 0;
    }
    qemu_log_mask(LOG_UNIMP, "%s: offset 0x%" HWADDR_PRIx "\n", __func__,
                  offset);
    return 0;
}

static void rcar_dmac_write(void *opaque, hwaddr offset, uint64_t value,
                            unsigned size)
{
    RCarDMACState *s = opaque;
    unsigned n = (offset - CH_BASE) / CH_SIZE;

    if (offset >= CH_BASE && n < RCAR_DMAC_CHANNELS) {
        unsigned reg = rcar_dmac_channel_reg(offset);
        uint32_t *r = s->ch[n];
        uint32_t old = r[reg];

        r[reg] = deposit32(old, (offset & 3) * 8, size * 8, value);
        if (reg == CHCR) {
            /* Software can only clear these */
            r[CHCR] &= old | ~(CHCR_TE | CHCR_CAE | CHCR_DSE);
            if (rcar_dmac_uses_descriptors(s, n) &&
                (r[CHCR] & ~old & CHCR_DE)) {
                rcar_dmac_load_descriptor(s, n);
            }
            /* The unit size, which a length in bytes depends on, is known */
            if (s->in_bytes[n] && (r[CHCR] & CHCR_DE) &&
                rcar_dmac_unit_size(r[CHCR])) {
                r[TCR] = r[TSR] / rcar_dmac_unit_size(r[CHCR]);
                r[TCRB] = r[TCR];
                s->in_bytes[n] = false;
                /* Unlike in TCR, 0 is not the maximum */
                s->exhausted[n] = !r[TCR];
            }
            rcar_dmac_update_irq(s, n);
            if ((r[CHCR] & CHCR_DPM) && (r[CHCR] & ~old & CHCR_DE) &&
                !s->descriptors) {
                qemu_log_mask(LOG_UNIMP, "%s: ch%u descriptor mode\n",
                              __func__, n);
            }
        } else if (reg == CHCRB) {
            /* The pointer is read-only, but can be reset */
            r[CHCRB] = deposit32(r[CHCRB], 16, 8, r[CHCRB] & CHCRB_DRST ?
                                 0 : extract32(old, 16, 8)) & ~CHCRB_DRST;
        } else if (reg == TSR) {
            s->in_bytes[n] = true;
            s->exhausted[n] = false;
        } else if (reg == TCR) {
            r[TCRB] = r[TCR];
            s->in_bytes[n] = false;
            s->exhausted[n] = false;
        }
        rcar_dmac_run(s);
        return;
    }
    if (offset >= DESC_BASE && offset - DESC_BASE < sizeof(s->desc)) {
        uint32_t *word = &s->desc[(offset - DESC_BASE) / 4];

        *word = deposit32(*word, (offset & 3) * 8, size * 8, value);
        return;
    }
    switch (offset) {
    case DMASEC:
        s->secure = value;
        return;
    case DMAOR:
        /* AE is cleared by writing 0 */
        s->dmaor = value & (s->dmaor | ~DMAOR_AE) & 0xffff;
        qemu_set_irq(s->irq_error, !!(s->dmaor & DMAOR_AE));
        rcar_dmac_run(s);
        return;
    case DMACHCLR:
        for (n = 0; n < RCAR_DMAC_CHANNELS; n++) {
            if (value & (1u << n)) {
                memset(s->ch[n], 0, sizeof(s->ch[n]));
                s->exhausted[n] = false;
                s->in_bytes[n] = false;
                rcar_dmac_update_irq(s, n);
            }
        }
        return;
    }
    qemu_log_mask(LOG_UNIMP, "%s: offset 0x%" HWADDR_PRIx " value 0x%" PRIx64
                  "\n", __func__, offset, value);
}

static const MemoryRegionOps rcar_dmac_ops = {
    .read = rcar_dmac_read,
    .write = rcar_dmac_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid.min_access_size = 1,
    .valid.max_access_size = 4,
    .impl.min_access_size = 1,
    .impl.max_access_size = 4,
};

static void rcar_dmac_reset_hold(Object *obj, ResetType type)
{
    RCarDMACState *s = RCAR_DMAC(obj);

    s->dmaor = 0;
    s->secure = 0;
    s->running = false;
    memset(s->ch, 0, sizeof(s->ch));
    memset(s->desc, 0, sizeof(s->desc));
    memset(s->exhausted, 0, sizeof(s->exhausted));
    memset(s->in_bytes, 0, sizeof(s->in_bytes));
}

static void rcar_dmac_realize(DeviceState *dev, Error **errp)
{
    RCarDMACState *s = RCAR_DMAC(dev);
    SysBusDevice *sbd = SYS_BUS_DEVICE(dev);
    int i;

    memory_region_init_io(&s->iomem, OBJECT(s), &rcar_dmac_ops, s,
                          TYPE_RCAR_DMAC, RCAR_DMAC_SIZE);
    sysbus_init_mmio(sbd, &s->iomem);
    sysbus_init_irq(sbd, &s->irq_error);
    for (i = 0; i < RCAR_DMAC_CHANNELS; i++) {
        sysbus_init_irq(sbd, &s->irq[i]);
    }
    qdev_init_gpio_in(dev, rcar_dmac_set_request, RCAR_DMAC_REQUESTS);
}

static const Property rcar_dmac_properties[] = {
    DEFINE_PROP_BOOL("descriptors", RCarDMACState, descriptors, false),
};

static const VMStateDescription vmstate_rcar_dmac = {
    .name = "rcar-dmac",
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32(dmaor, RCarDMACState),
        VMSTATE_UINT32(secure, RCarDMACState),
        VMSTATE_UINT32_2DARRAY(ch, RCarDMACState, RCAR_DMAC_CHANNELS, 0x80 / 4),
        VMSTATE_UINT32_ARRAY(desc, RCarDMACState, RCAR_DMAC_DESC_SIZE / 4),
        VMSTATE_BOOL_ARRAY(request, RCarDMACState, RCAR_DMAC_REQUESTS),
        VMSTATE_BOOL_ARRAY(exhausted, RCarDMACState, RCAR_DMAC_CHANNELS),
        VMSTATE_BOOL_ARRAY(in_bytes, RCarDMACState, RCAR_DMAC_CHANNELS),
        VMSTATE_END_OF_LIST()
    },
};

static void rcar_dmac_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    dc->realize = rcar_dmac_realize;
    dc->vmsd = &vmstate_rcar_dmac;
    device_class_set_props(dc, rcar_dmac_properties);
    dc->user_creatable = false;
    RESETTABLE_CLASS(klass)->phases.hold = rcar_dmac_reset_hold;
}

static const TypeInfo rcar_dmac_info = {
    .name = TYPE_RCAR_DMAC,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(RCarDMACState),
    .class_init = rcar_dmac_class_init,
};

static void rcar_dmac_register_types(void)
{
    type_register_static(&rcar_dmac_info);
}
type_init(rcar_dmac_register_types)
