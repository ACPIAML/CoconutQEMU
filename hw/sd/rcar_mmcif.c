/*
 * Renesas R-Car Gen2 / SH-Mobile MMC interface (MMCIF)
 *
 * Commands complete at once. Data moves through CE_DATA one block at a time,
 * by CPU or DMA. Boot mode and command completion signals are not modelled.
 *
 * Only the word that ends a block has an effect outside of the buffer, so the
 * others are transferred without the BQL.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "qemu/osdep.h"
#include "qemu/bswap.h"
#include "qemu/log.h"
#include "qemu/main-loop.h"
#include "qemu/module.h"
#include "hw/core/irq.h"
#include "hw/sd/rcar_mmcif.h"
#include "migration/vmstate.h"

#define CE_CMD_SET      (0x00 / 4)
#define   CMD_RTYP_48       (1u << 22)
#define   CMD_RTYP_136      (2u << 22)
#define   CMD_RTYP_MASK     (3u << 22)
#define   CMD_RBSY          (1u << 21)
#define   CMD_WDAT          (1u << 19)
#define   CMD_DWEN          (1u << 18)
#define   CMD_CMLTE         (1u << 17)
#define   CMD_CMD12EN       (1u << 16)
#define CE_ARG          (0x08 / 4)
#define CE_ARG_CMD12    (0x0c / 4)
#define CE_CMD_CTRL     (0x10 / 4)
#define   CTRL_BREAK        (1u << 0)
#define CE_BLOCK_SET    (0x14 / 4)
#define CE_BUF_ACC      (0x1c / 4)
#define   BUF_DMAWEN        (1u << 25)
#define   BUF_DMAREN        (1u << 24)
#define   BUF_ATYP          (1u << 16)
#define CE_RESP3        (0x20 / 4)
#define CE_RESP0        (0x2c / 4)
#define CE_RESP_CMD12   (0x30 / 4)
#define CE_DATA         (0x34 / 4)
#define CE_INT          (0x40 / 4)
#define   INT_CMD12DRE      (1u << 26)
#define   INT_CMD12RBE      (1u << 25)
#define   INT_CMD12CRE      (1u << 24)
#define   INT_DTRANE        (1u << 23)
#define   INT_BUFRE         (1u << 22)
#define   INT_BUFWEN        (1u << 21)
#define   INT_BUFREN        (1u << 20)
#define   INT_RBSYE         (1u << 17)
#define   INT_CRSPE         (1u << 16)
#define   INT_RSPERR        (1u << 8)
#define   INT_RSPTO         (1u << 0)
#define CE_INT_MASK     (0x44 / 4)
#define CE_HOST_STS1    (0x48 / 4)
#define CE_HOST_STS2    (0x4c / 4)
#define CE_VERSION      (0x7c / 4)
#define   VERSION_SWRST     (1u << 31)

static void rcar_mmcif_update(RCarMMCIFState *s)
{
    uint32_t dma = s->regs[CE_BUF_ACC];

    qemu_set_irq(s->irq, !!(s->regs[CE_INT] & s->regs[CE_INT_MASK]));
    qemu_set_irq(s->drq_tx, s->blocks && s->write && (dma & BUF_DMAWEN));
    qemu_set_irq(s->drq_rx, s->blocks && !s->write && (dma & BUF_DMAREN));
}

/* Returns false if the card did not respond */
static bool rcar_mmcif_send(RCarMMCIFState *s, uint8_t cmd, uint32_t arg,
                            bool expect, uint8_t *resp)
{
    SDRequest req = { .cmd = cmd, .arg = arg };

    memset(resp, 0, 16);
    return sdbus_do_command(&s->sdbus, &req, resp, 16) || !expect;
}

static void rcar_mmcif_next_block(RCarMMCIFState *s)
{
    s->pos = 0;
    if (s->write) {
        s->regs[CE_INT] |= INT_BUFWEN;
    } else {
        sdbus_read_data(&s->sdbus, s->buf, s->len);
        s->regs[CE_INT] |= INT_BUFREN;
    }
}

static void rcar_mmcif_data_end(RCarMMCIFState *s)
{
    uint32_t cmd = s->regs[CE_CMD_SET];
    uint8_t resp[16];

    s->regs[CE_INT] |= INT_DTRANE | (s->write ? 0 : INT_BUFRE);
    if ((cmd & CMD_CMLTE) && (cmd & CMD_CMD12EN)) {
        if (rcar_mmcif_send(s, 12, s->regs[CE_ARG_CMD12], true, resp)) {
            s->regs[CE_RESP_CMD12] = ldl_be_p(resp);
            s->regs[CE_INT] |= INT_CMD12CRE | INT_CMD12RBE | INT_CMD12DRE;
        } else {
            s->regs[CE_INT] |= INT_RSPERR;
            s->regs[CE_HOST_STS2] |= 1;
        }
    }
}

/* One word has gone through CE_DATA */
static void rcar_mmcif_advance(RCarMMCIFState *s)
{
    s->pos += 4;
    if (s->pos < s->len) {
        return;
    }
    if (s->write) {
        sdbus_write_data(&s->sdbus, s->buf, s->len);
    }
    if (--s->blocks) {
        rcar_mmcif_next_block(s);
    } else {
        rcar_mmcif_data_end(s);
    }
    rcar_mmcif_update(s);
}

static void rcar_mmcif_command(RCarMMCIFState *s)
{
    uint32_t set = s->regs[CE_CMD_SET];
    uint32_t rtype = set & CMD_RTYP_MASK;
    uint8_t resp[16];
    int i;

    s->blocks = 0;
    if (!rcar_mmcif_send(s, extract32(set, 24, 6), s->regs[CE_ARG], rtype,
                         resp)) {
        s->regs[CE_INT] |= INT_RSPTO;
        rcar_mmcif_update(s);
        return;
    }
    if (rtype == CMD_RTYP_136) {
        for (i = 0; i < 4; i++) {
            s->regs[CE_RESP3 + i] = ldl_be_p(resp + i * 4);
        }
    } else if (rtype) {
        s->regs[CE_RESP0] = ldl_be_p(resp);
    }
    s->regs[CE_INT] |= INT_CRSPE | (set & CMD_RBSY ? INT_RBSYE : 0);

    if (set & CMD_WDAT) {
        s->write = set & CMD_DWEN;
        s->len = extract32(s->regs[CE_BLOCK_SET], 0, 16);
        s->blocks = set & CMD_CMLTE ?
                    extract32(s->regs[CE_BLOCK_SET], 16, 16) : 1;
        if (!s->len || (s->len & 3) || !s->blocks) {
            qemu_log_mask(LOG_UNIMP, "%s: block setting 0x%08x\n", __func__,
                          s->regs[CE_BLOCK_SET]);
            s->blocks = 0;
        } else {
            rcar_mmcif_next_block(s);
        }
    }
    rcar_mmcif_update(s);
}

static uint32_t rcar_mmcif_data_swap(RCarMMCIFState *s, uint32_t value)
{
    /* Without ATYP, the first byte is the most significant one */
    return s->regs[CE_BUF_ACC] & BUF_ATYP ? value : bswap32(value);
}

/* Returns true if this is a word inside of a block, and moves on from it */
static bool rcar_mmcif_inside(RCarMMCIFState *s, hwaddr offset, unsigned size,
                              bool write, uint32_t *pos)
{
    *pos = qatomic_read(&s->pos);
    if (offset != CE_DATA * 4 || size != 4 || !s->blocks ||
        s->write != write || *pos + 4 >= s->len) {
        return false;
    }
    qatomic_set(&s->pos, *pos + 4);
    return true;
}

static uint64_t rcar_mmcif_read(void *opaque, hwaddr offset, unsigned size)
{
    RCarMMCIFState *s = opaque;
    uint32_t value, pos;

    if (rcar_mmcif_inside(s, offset, size, false, &pos)) {
        return rcar_mmcif_data_swap(s, ldl_le_p(s->buf + pos));
    }

    BQL_LOCK_GUARD();
    switch (offset / 4) {
    case CE_DATA:
        if (!s->blocks || s->write || size != 4) {
            qemu_log_mask(LOG_GUEST_ERROR, "%s: no data to read\n", __func__);
            return 0;
        }
        value = rcar_mmcif_data_swap(s, ldl_le_p(s->buf + s->pos));
        rcar_mmcif_advance(s);
        return value;
    case CE_HOST_STS1:
        value = extract32(s->regs[CE_CMD_SET], 24, 6) << 24 | 0x40ff0000 |
                extract32(s->blocks, 0, 16);
        break;
    default:
        value = s->regs[offset / 4];
        break;
    }
    return extract32(value, (offset & 3) * 8, size * 8);
}

static void rcar_mmcif_write(void *opaque, hwaddr offset, uint64_t data,
                             unsigned size)
{
    RCarMMCIFState *s = opaque;
    unsigned reg = offset / 4;
    uint32_t value, pos;

    if (rcar_mmcif_inside(s, offset, size, true, &pos)) {
        stl_le_p(s->buf + pos, rcar_mmcif_data_swap(s, data));
        return;
    }

    BQL_LOCK_GUARD();
    value = deposit32(s->regs[reg], (offset & 3) * 8, size * 8, data);
    switch (reg) {
    case CE_CMD_SET:
        s->regs[reg] = value;
        /* The command field is in the upper half */
        if ((offset & 3) + size == 4) {
            rcar_mmcif_command(s);
        }
        return;
    case CE_DATA:
        if (!s->blocks || !s->write || size != 4) {
            qemu_log_mask(LOG_GUEST_ERROR, "%s: no data expected\n", __func__);
            return;
        }
        stl_le_p(s->buf + s->pos, rcar_mmcif_data_swap(s, data));
        rcar_mmcif_advance(s);
        return;
    case CE_INT:
        /* Bits are cleared by writing 0 */
        s->regs[reg] &= value;
        break;
    case CE_CMD_CTRL:
        s->regs[reg] = value;
        if (value & CTRL_BREAK) {
            s->blocks = 0;
        }
        break;
    case CE_VERSION:
        if (value & VERSION_SWRST) {
            memset(s->regs, 0, sizeof(s->regs));
            s->blocks = 0;
        }
        s->regs[reg] = value & VERSION_SWRST;
        break;
    case CE_RESP3 ... CE_RESP_CMD12:
    case CE_HOST_STS1:
    case CE_HOST_STS2:
        return;
    default:
        s->regs[reg] = value;
        break;
    }
    rcar_mmcif_update(s);
}

static const MemoryRegionOps rcar_mmcif_ops = {
    .read = rcar_mmcif_read,
    .write = rcar_mmcif_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid.min_access_size = 1,
    .valid.max_access_size = 4,
    .impl.min_access_size = 1,
    .impl.max_access_size = 4,
};

static void rcar_mmcif_reset_hold(Object *obj, ResetType type)
{
    RCarMMCIFState *s = RCAR_MMCIF(obj);

    memset(s->regs, 0, sizeof(s->regs));
    s->blocks = 0;
}

static void rcar_mmcif_realize(DeviceState *dev, Error **errp)
{
    RCarMMCIFState *s = RCAR_MMCIF(dev);

    memory_region_init_io(&s->iomem, OBJECT(s), &rcar_mmcif_ops, s,
                          TYPE_RCAR_MMCIF, sizeof(s->regs));
    /* Starting a command can make the DMA controller access CE_DATA */
    memory_region_enable_lockless_io(&s->iomem);
    sysbus_init_mmio(SYS_BUS_DEVICE(dev), &s->iomem);
    sysbus_init_irq(SYS_BUS_DEVICE(dev), &s->irq);
    qdev_init_gpio_out_named(dev, &s->drq_tx, "drq-tx", 1);
    qdev_init_gpio_out_named(dev, &s->drq_rx, "drq-rx", 1);
    qbus_init(&s->sdbus, sizeof(s->sdbus), TYPE_SD_BUS, dev, "sd-bus");
}

static const VMStateDescription vmstate_rcar_mmcif = {
    .name = "rcar-mmcif",
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32_ARRAY(regs, RCarMMCIFState, 0x80 / 4),
        VMSTATE_BUFFER(buf, RCarMMCIFState),
        VMSTATE_UINT32(len, RCarMMCIFState),
        VMSTATE_UINT32(pos, RCarMMCIFState),
        VMSTATE_UINT32(blocks, RCarMMCIFState),
        VMSTATE_BOOL(write, RCarMMCIFState),
        VMSTATE_END_OF_LIST()
    },
};

static void rcar_mmcif_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    dc->realize = rcar_mmcif_realize;
    dc->vmsd = &vmstate_rcar_mmcif;
    dc->user_creatable = false;
    RESETTABLE_CLASS(klass)->phases.hold = rcar_mmcif_reset_hold;
}

static const TypeInfo rcar_mmcif_info = {
    .name = TYPE_RCAR_MMCIF,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(RCarMMCIFState),
    .class_init = rcar_mmcif_class_init,
};

static void rcar_mmcif_register_types(void)
{
    type_register_static(&rcar_mmcif_info);
}
type_init(rcar_mmcif_register_types)
