/*
 * Renesas R-Car Gen2 video input (VIN)
 *
 * Captures whole pictures into one to three buffers in memory. The signal's own
 * format does not matter here: the source hands over RGB pictures.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "qemu/osdep.h"
#include "qemu/bswap.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "qemu/timer.h"
#include "hw/core/irq.h"
#include "hw/display/rcar_vin.h"
#include "system/address-spaces.h"
#include "migration/vmstate.h"

#define FRAME_NS    (NANOSECONDS_PER_SECOND / 30)

#define MC          (0x00 / 4)
#define   MC_ENABLE     (1u << 0)
#define MS          (0x04 / 4)
#define   MS_CAPTURING  (1u << 0)
#define   MS_ACTIVE     (1u << 1)
#define   MS_BUFFER     3           /* the last one that was filled, 3: none */
#define FC          (0x08 / 4)
#define   FC_SINGLE     (1u << 0)
#define   FC_CONTINUOUS (1u << 1)
#define SLPRC       (0x0c / 4)      /* lines and pixels to take */
#define ELPRC       (0x10 / 4)
#define SPPRC       (0x14 / 4)
#define EPPRC       (0x18 / 4)
#define SLPOC       (0x1c / 4)      /* and to write, after scaling */
#define ELPOC       (0x20 / 4)
#define SPPOC       (0x24 / 4)
#define EPPOC       (0x28 / 4)
#define IS          (0x2c / 4)
#define MB(n)       ((0x30 + (n) * 4) / 4)
#define IE          (0x40 / 4)
#define INTS        (0x44 / 4)
#define   INTS_FRAME    (1u << 1)
#define   INTS_FIELD    (1u << 4)
#define YS          (0x50 / 4)      /* 4096 / scale, or 0 for 1:1 */
#define XS          (0x54 / 4)
#define DMR         (0x58 / 4)
#define   DMR_XRGB8888  (1u << 8)
#define   DMR_FORMAT    3

#define BUFFERS     3
#define MAX_SIZE    2048

static void rcar_vin_update_irq(RCarVINState *s)
{
    qemu_set_irq(s->irq, !!(s->regs[INTS] & s->regs[IE]));
}

static void rcar_vin_capture(RCarVINState *s, const uint32_t *picture,
                             unsigned width, unsigned height)
{
    const uint32_t *r = s->regs;
    unsigned bpp = r[DMR] & DMR_XRGB8888 ? 4 : 2;
    unsigned xs = r[XS] & 0xffff ?: 0x1000, ys = r[YS] & 0xffff ?: 0x1000;
    hwaddr addr = r[MB(s->next)], stride = (hwaddr)(r[IS] & 0xfff0) * bpp;
    unsigned first = r[SPPOC] & 0x7ff, last = r[EPPOC] & 0x7ff;
    g_autofree uint8_t *line = NULL;
    unsigned x, y;

    if ((r[DMR] & DMR_FORMAT) && bpp == 2) {
        qemu_log_mask(LOG_UNIMP, "%s: format, DMR %08x\n", __func__, r[DMR]);
        return;
    }
    if (last < first || !addr) {
        return;
    }
    line = g_malloc(MAX_SIZE * 4);
    for (y = r[SLPOC] & 0x7ff; y <= (r[ELPOC] & 0x7ff); y++, addr += stride) {
        unsigned from = (r[SLPRC] & 0x7ff) + (y * ys >> 12);
        unsigned len = 0;

        if (from >= height || from > (r[ELPRC] & 0x7ff)) {
            break;
        }
        for (x = first; x <= last; x++) {
            unsigned at = (r[SPPRC] & 0x7ff) + (x * xs >> 12);
            uint32_t rgb;

            if (at >= width || at > (r[EPPRC] & 0x7ff)) {
                break;
            }
            rgb = picture[from * width + at];
            if (bpp == 4) {
                stl_le_p(line + len, rgb);
            } else {
                stw_le_p(line + len, extract32(rgb, 19, 5) << 11 |
                                     extract32(rgb, 10, 6) << 5 |
                                     extract32(rgb, 3, 5));
            }
            len += bpp;
        }
        address_space_write(&address_space_memory, addr, MEMTXATTRS_UNSPECIFIED,
                            line, len);
    }
}

static void rcar_vin_frame(void *opaque)
{
    RCarVINState *s = opaque;
    unsigned width = 0, height = 0;
    const uint32_t *picture = s->source ?
        s->source(s->source_opaque, &width, &height) : NULL;

    if (picture) {
        rcar_vin_capture(s, picture, width, height);
        s->regs[MS] = deposit32(s->regs[MS], MS_BUFFER, 2, s->next) |
                      MS_ACTIVE;
        s->next = (s->next + 1) % BUFFERS;
        s->regs[INTS] |= INTS_FRAME | INTS_FIELD;
        if (s->regs[FC] & FC_SINGLE) {
            s->regs[FC] = 0;
        }
    } else {
        s->regs[MS] &= ~MS_ACTIVE;
    }
    if (s->regs[FC]) {
        timer_mod(s->timer, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + FRAME_NS);
    } else {
        s->regs[MS] &= ~MS_CAPTURING;
    }
    rcar_vin_update_irq(s);
}

static void rcar_vin_start_stop(RCarVINState *s)
{
    if (!(s->regs[MC] & MC_ENABLE) || !s->regs[FC]) {
        timer_del(s->timer);
        s->regs[MS] &= ~MS_CAPTURING;
    } else if (!(s->regs[MS] & MS_CAPTURING)) {
        s->next = 0;
        s->regs[MS] = deposit32(s->regs[MS], MS_BUFFER, 2, 3) | MS_CAPTURING;
        timer_mod(s->timer, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + FRAME_NS);
    }
}

static uint64_t rcar_vin_read(void *opaque, hwaddr offset, unsigned size)
{
    RCarVINState *s = opaque;

    return offset / 4 < RCAR_VIN_REGS ? s->regs[offset / 4] : 0;
}

static void rcar_vin_write(void *opaque, hwaddr offset, uint64_t value,
                           unsigned size)
{
    RCarVINState *s = opaque;
    unsigned reg = offset / 4;

    switch (reg) {
    case MS:
        break;
    case INTS:
        s->regs[INTS] &= ~value;
        rcar_vin_update_irq(s);
        break;
    case IE:
        s->regs[IE] = value;
        rcar_vin_update_irq(s);
        break;
    case MC:
    case FC:
        s->regs[reg] = reg == FC ? value & (FC_SINGLE | FC_CONTINUOUS) : value;
        rcar_vin_start_stop(s);
        break;
    default:
        /* The colour conversion has more registers */
        if (reg < RCAR_VIN_REGS) {
            s->regs[reg] = value;
        }
        break;
    }
}

static const MemoryRegionOps rcar_vin_ops = {
    .read = rcar_vin_read,
    .write = rcar_vin_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .impl.min_access_size = 4,
    .impl.max_access_size = 4,
};

void rcar_vin_connect(RCarVINState *s, RCarVINSource *source, void *opaque)
{
    s->source = source;
    s->source_opaque = opaque;
}

unsigned rcar_vin_last_buffer(RCarVINState *s)
{
    unsigned last = extract32(s->regs[MS], MS_BUFFER, 2);

    return last < BUFFERS ? last : 0;
}

static void rcar_vin_reset_hold(Object *obj, ResetType type)
{
    RCarVINState *s = RCAR_VIN(obj);

    timer_del(s->timer);
    memset(s->regs, 0, sizeof(s->regs));
    s->regs[MS] = 3 << MS_BUFFER;
    s->next = 0;
    rcar_vin_update_irq(s);
}

static void rcar_vin_init(Object *obj)
{
    RCarVINState *s = RCAR_VIN(obj);

    memory_region_init_io(&s->iomem, obj, &rcar_vin_ops, s, TYPE_RCAR_VIN,
                          RCAR_VIN_SIZE);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->iomem);
    sysbus_init_irq(SYS_BUS_DEVICE(obj), &s->irq);
    s->timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, rcar_vin_frame, s);
}

static const VMStateDescription vmstate_rcar_vin = {
    .name = "rcar-vin",
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32_ARRAY(regs, RCarVINState, RCAR_VIN_REGS),
        VMSTATE_UINT8(next, RCarVINState),
        VMSTATE_TIMER_PTR(timer, RCarVINState),
        VMSTATE_END_OF_LIST()
    },
};

static void rcar_vin_class_init(ObjectClass *klass, const void *data)
{
    DEVICE_CLASS(klass)->vmsd = &vmstate_rcar_vin;
    /* Needs a source */
    DEVICE_CLASS(klass)->user_creatable = false;
    RESETTABLE_CLASS(klass)->phases.hold = rcar_vin_reset_hold;
}

static const TypeInfo rcar_vin_info = {
    .name = TYPE_RCAR_VIN,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(RCarVINState),
    .instance_init = rcar_vin_init,
    .class_init = rcar_vin_class_init,
};

static void rcar_vin_register_types(void)
{
    type_register_static(&rcar_vin_info);
}
type_init(rcar_vin_register_types)
