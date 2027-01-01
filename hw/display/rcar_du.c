/*
 * Renesas R-Car Gen2 display unit (DU)
 *
 * One group: two outputs that share eight planes. Planes are read from memory.
 * YUV, 8 bpp and planes fed by a VSP compositor are not implemented, and every
 * output refreshes at 60 Hz whatever its clock settings are.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "qemu/osdep.h"
#include "qemu/bswap.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "qemu/timer.h"
#include "hw/core/irq.h"
#include "hw/display/rcar_du.h"
#include "system/address-spaces.h"
#include "migration/vmstate.h"

#define NUM_PLANES  8
#define MAX_WIDTH   4095
#define MAX_HEIGHT  4095
#define FRAME_NS    (NANOSECONDS_PER_SECOND / 60)

/* Output registers, repeated for the second output at 0x30000 */
#define DU1_OFFSET  0x30000
#define DSYSR       (0x00 / 4)
#define   DSYSR_DRES    (1u << 9)
#define   DSYSR_DEN     (1u << 8)
#define DSSR        (0x08 / 4)
#define   DSSR_DFB(n)   (1u << ((n) + 15))
#define   DSSR_EVENTS   0xffff
#define   DSSR_FRM      (1u << 14)
#define   DSSR_VBK      (1u << 11)
#define DSRCR       (0x0c / 4)
#define DIER        (0x10 / 4)
#define DPPR        (0x18 / 4)
#define HDSR        (0x40 / 4)
#define HDER        (0x44 / 4)
#define VDSR        (0x48 / 4)
#define VDER        (0x4c / 4)
#define BPOR        (0x98 / 4)

/* Shared by both outputs */
#define DORCR       (0x11000 / 4)
#define   DORCR_DPRS    (1u << 0)
#define DPTSR       (0x11004 / 4)
#define   DPTSR_TS(n)   (1u << ((n) - 1))
#define DS1PR       (0x11020 / 4)

/* Plane registers, relative to the plane */
#define PLANE(n)    ((n) * 0x100 / 4)
#define PMR         (0x00 / 4)
#define   PMR_TP_OFF    (1u << 14)
#define   PMR_SPIM(v)   extract32(v, 12, 2)
#define   SPIM_ALPHA    1
#define   PMR_DC        (1u << 7)
#define   PMR_BM(v)     extract32(v, 4, 2)
#define   BM_MANUAL     0
#define   BM_VIDEO      3
#define   PMR_DDDF(v)   extract32(v, 0, 2)
#define   DDDF_16BPP    1
#define   DDDF_ARGB     2
#define PMWR        (0x04 / 4)
#define PALPHAR     (0x08 / 4)
#define PDSXR       (0x10 / 4)
#define PDSYR       (0x14 / 4)
#define PDPXR       (0x18 / 4)
#define PDPYR       (0x1c / 4)
#define PDSA0R      (0x20 / 4)
#define PDSA1R      (0x24 / 4)
#define PDSA2R      (0x28 / 4)
#define PSPXR       (0x30 / 4)
#define PSPYR       (0x34 / 4)
#define PTC2R       (0x48 / 4)
#define PTC3R       (0x4c / 4)
#define PDDCR4      (0x90 / 4)
#define   DDCR4_VSPS    (1u << 13)
#define   DDCR4_EDF(v)  extract32(v, 0, 3)
#define   EDF_ARGB8888  1
#define   EDF_RGB888    2

static void rcar_du_update_irq(RCarDUChannel *ch)
{
    qemu_set_irq(ch->irq,
                 !!(ch->regs[DSSR] & ch->regs[DIER] & DSSR_EVENTS));
}

static bool rcar_du_enabled(RCarDUChannel *ch)
{
    return (ch->regs[DSYSR] & (DSYSR_DEN | DSYSR_DRES)) == DSYSR_DEN;
}

/*
 * Swap the buffers of the planes that asked for it. Software waits for the
 * request bit to clear, or for the plane's DFB flag to change. That flag tells
 * which buffer is shown, and both outputs report it.
 */
static void rcar_du_flip(RCarDUChannel *ch)
{
    RCarDUState *s = ch->du;
    int n, i;

    for (n = 1; n <= NUM_PLANES; n++) {
        uint32_t *mr = &s->regs[PLANE(n) + PMR];

        if (!(*mr & PMR_DC) || PMR_BM(*mr) != BM_MANUAL ||
            !!(s->regs[DPTSR] & DPTSR_TS(n)) != ch->index) {
            continue;
        }
        *mr &= ~PMR_DC;
        for (i = 0; i < RCAR_DU_CHANNELS; i++) {
            s->ch[i].regs[DSSR] ^= DSSR_DFB(n);
        }
    }
}

/* DSSR bit 15 (TVR) reports lost synchronisation, which never happens here */
static void rcar_du_vblank(void *opaque)
{
    RCarDUChannel *ch = opaque;

    rcar_du_flip(ch);
    ch->regs[DSSR] |= DSSR_FRM | DSSR_VBK;
    rcar_du_update_irq(ch);
    timer_mod(ch->vblank, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + FRAME_NS);
}

/* Returns the plane at a priority, 0 being the topmost, or 0 for none */
static unsigned rcar_du_plane_at(RCarDUChannel *ch, unsigned priority)
{
    RCarDUState *s = ch->du;
    uint32_t value;

    if (s->regs[DORCR] & DORCR_DPRS) {
        value = extract32(s->regs[DS1PR + ch->index], priority * 4, 4);
        return value <= NUM_PLANES ? value : 0;
    }
    value = extract32(ch->regs[DPPR], priority * 4, 4);
    return value & 8 ? (value & 7) + 1 : 0;
}

static uint32_t rcar_du_blend(uint32_t under, uint32_t over, unsigned alpha)
{
    uint32_t out = 0;
    int i;

    for (i = 0; i < 24; i += 8) {
        out |= (extract32(over, i, 8) * alpha +
                extract32(under, i, 8) * (255 - alpha) + 127) / 255 << i;
    }
    return out;
}

/* A plane either has two buffers to flip, or the three of the video input */
static hwaddr rcar_du_buffer(RCarDUChannel *ch, unsigned n)
{
    const uint32_t *p = &ch->du->regs[PLANE(n)];

    if (PMR_BM(p[PMR]) == BM_VIDEO && ch->du->vin) {
        return p[PDSA0R + rcar_vin_last_buffer(ch->du->vin)];
    }
    return p[ch->regs[DSSR] & DSSR_DFB(n) ? PDSA1R : PDSA0R];
}

/*
 * Draw a plane, or with a buffer instead of a surface, add everything to it
 * that the result depends on.
 */
static void rcar_du_draw_plane(RCarDUChannel *ch, unsigned n,
                               DisplaySurface *surface, GByteArray *copy)
{
    const uint32_t *p = &ch->du->regs[PLANE(n)];
    uint32_t mr = p[PMR];
    uint32_t edf = DDCR4_EDF(p[PDDCR4]);
    unsigned dx = p[PDPXR] & 0xfff, dy = p[PDPYR] & 0xfff;
    unsigned stride = p[PMWR] & 0x1fff;
    unsigned bpp = edf ? 4 : 2;
    bool argb1555 = !edf && PMR_DDDF(mr) == DDDF_ARGB;
    bool key = !(mr & PMR_TP_OFF);
    uint32_t key_colour = edf ? p[PTC3R] & 0xffffff : p[PTC2R] & 0xffff;
    unsigned fixed_alpha = p[PALPHAR] & 0xff;
    unsigned width, height, x, y;
    g_autofree uint8_t *line = NULL;
    hwaddr addr;

    if ((p[PDDCR4] & DDCR4_VSPS) || edf > EDF_RGB888 ||
        (!edf && PMR_DDDF(mr) != DDDF_16BPP && !argb1555)) {
        qemu_log_mask(LOG_UNIMP, "%s: plane %u format, PMR %08x PDDCR4 %08x\n",
                      __func__, n, mr, p[PDDCR4]);
        return;
    }
    if (dx >= surface_width(surface) || dy >= surface_height(surface)) {
        return;
    }
    width = MIN(p[PDSXR] & 0xfff, surface_width(surface) - dx);
    height = MIN(p[PDSYR] & 0xfff, surface_height(surface) - dy);
    line = g_malloc(width * bpp + 1);
    addr = rcar_du_buffer(ch, n);
    addr += ((hwaddr)(p[PSPYR] & 0xffff) * stride + (p[PSPXR] & 0xfff)) * bpp;

    if (copy) {
        const uint32_t setup[] = {
            n, mr, edf, dx, dy, width, height, key_colour, fixed_alpha
        };
        guint pos;

        g_byte_array_append(copy, (const uint8_t *)setup, sizeof(setup));
        pos = copy->len;
        g_byte_array_set_size(copy, pos + width * height * bpp);
        for (y = 0; y < height; y++, addr += stride * bpp) {
            address_space_read(&address_space_memory, addr,
                               MEMTXATTRS_UNSPECIFIED,
                               copy->data + pos + y * width * bpp, width * bpp);
        }
        return;
    }

    for (y = 0; y < height; y++, addr += stride * bpp) {
        uint32_t *dest = (uint32_t *)((uint8_t *)surface_data(surface) +
                                      (dy + y) * surface_stride(surface)) + dx;

        address_space_read(&address_space_memory, addr, MEMTXATTRS_UNSPECIFIED,
                           line, width * bpp);
        for (x = 0; x < width; x++) {
            uint32_t raw, rgb;
            unsigned alpha = 255;

            if (edf) {
                raw = ldl_le_p(line + x * 4);
                rgb = raw & 0xffffff;
                raw = rgb;
                if (edf == EDF_ARGB8888) {
                    alpha = line[x * 4 + 3];
                }
            } else {
                raw = lduw_le_p(line + x * 2);
                if (argb1555) {
                    rgb = extract32(raw, 10, 5) << 19 |
                          extract32(raw, 5, 5) << 11 |
                          extract32(raw, 0, 5) << 3;
                    alpha = raw & 0x8000 ? fixed_alpha : 0;
                } else {
                    rgb = extract32(raw, 11, 5) << 19 |
                          extract32(raw, 5, 6) << 10 |
                          extract32(raw, 0, 5) << 3;
                    alpha = fixed_alpha;
                }
                rgb |= (rgb >> 5) & 0x070007;
                rgb |= (rgb >> (argb1555 ? 5 : 6)) & (argb1555 ? 0x700 : 0x300);
            }
            if (key && raw == key_colour) {
                continue;
            }
            if (PMR_SPIM(mr) != SPIM_ALPHA || alpha == 255) {
                dest[x] = rgb;
            } else if (alpha) {
                dest[x] = rcar_du_blend(dest[x], rgb, alpha);
            }
        }
    }
}

static void rcar_du_draw_planes(RCarDUChannel *ch, DisplaySurface *surface,
                                GByteArray *copy)
{
    int i;

    for (i = NUM_PLANES - 1; i >= 0; i--) {
        unsigned n = rcar_du_plane_at(ch, i);

        if (n) {
            rcar_du_draw_plane(ch, n, surface, copy);
        }
    }
}

/* Making and showing a picture holds up the CPUs, so see if it is needed */
static bool rcar_du_changed(RCarDUChannel *ch, DisplaySurface *surface,
                            uint32_t background)
{
    GByteArray *last = ch->shown;
    bool enabled = rcar_du_enabled(ch);
    const uint32_t setup[] = { enabled, background };

    ch->shown = ch->latest;
    ch->latest = last;
    g_byte_array_set_size(ch->shown, 0);
    g_byte_array_append(ch->shown, (const uint8_t *)setup, sizeof(setup));
    if (enabled) {
        rcar_du_draw_planes(ch, surface, ch->shown);
    }
    return ch->shown->len != last->len ||
           memcmp(ch->shown->data, last->data, last->len);
}

static void rcar_du_gfx_invalidate(void *opaque)
{
    RCarDUChannel *ch = opaque;

    ch->redraw = true;
}

static bool rcar_du_gfx_update(void *opaque)
{
    RCarDUChannel *ch = opaque;
    DisplaySurface *surface = qemu_console_surface(ch->con);
    unsigned width = (ch->regs[HDER] - ch->regs[HDSR]) & 0xfff;
    unsigned height = (ch->regs[VDER] - ch->regs[VDSR]) & 0xfff;
    uint32_t background = 0;
    int i;

    if (rcar_du_enabled(ch) && width && height) {
        if (surface_width(surface) != width ||
            surface_height(surface) != height) {
            qemu_console_resize(ch->con, width, height);
            surface = qemu_console_surface(ch->con);
            ch->redraw = true;
        }
        background = ch->regs[BPOR] & 0xffffff;
    }
    if (!rcar_du_changed(ch, surface, background) && !ch->redraw) {
        return true;
    }
    ch->redraw = false;
    width = surface_width(surface);
    for (i = 0; i < surface_height(surface); i++) {
        uint32_t *dest = (uint32_t *)((uint8_t *)surface_data(surface) +
                                      i * surface_stride(surface));
        int x;

        for (x = 0; x < width; x++) {
            dest[x] = background;
        }
    }
    if (rcar_du_enabled(ch)) {
        rcar_du_draw_planes(ch, surface, NULL);
    }
    qemu_console_update_full(ch->con);
    return true;
}

static const GraphicHwOps rcar_du_gfx_ops = {
    .invalidate = rcar_du_gfx_invalidate,
    .gfx_update = rcar_du_gfx_update,
};

static uint64_t rcar_du_read(void *opaque, hwaddr offset, unsigned size)
{
    RCarDUState *s = opaque;

    return extract32(s->regs[offset / 4], (offset & 3) * 8, size * 8);
}

static void rcar_du_write(void *opaque, hwaddr offset, uint64_t data,
                          unsigned size)
{
    RCarDUState *s = opaque;
    RCarDUChannel *ch = &s->ch[offset >= DU1_OFFSET];
    unsigned reg = offset / 4;
    uint32_t value = deposit32(s->regs[reg], (offset & 3) * 8, size * 8, data);

    if (offset >= 0x100 && offset < DU1_OFFSET) {
        s->regs[reg] = value;
        return;
    }
    switch (reg - (ch->regs - s->regs)) {
    case DSSR:
        return;
    case DSRCR:
        ch->regs[DSSR] &= ~(value & DSSR_EVENTS);
        break;
    case DSYSR:
        s->regs[reg] = value;
        if (!rcar_du_enabled(ch)) {
            timer_del(ch->vblank);
        } else if (!timer_pending(ch->vblank)) {
            timer_mod(ch->vblank,
                      qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + FRAME_NS);
        }
        break;
    default:
        s->regs[reg] = value;
        break;
    }
    rcar_du_update_irq(ch);
}

static const MemoryRegionOps rcar_du_ops = {
    .read = rcar_du_read,
    .write = rcar_du_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid.min_access_size = 1,
    .valid.max_access_size = 4,
    .impl.min_access_size = 1,
    .impl.max_access_size = 4,
};

static void rcar_du_reset_hold(Object *obj, ResetType type)
{
    RCarDUState *s = RCAR_DU(obj);
    int i;

    memset(s->regs, 0, sizeof(s->regs));
    for (i = 0; i < RCAR_DU_CHANNELS; i++) {
        s->ch[i].regs[DSYSR] = DSYSR_DRES;
        timer_del(s->ch[i].vblank);
        rcar_du_update_irq(&s->ch[i]);
    }
}

static void rcar_du_realize(DeviceState *dev, Error **errp)
{
    RCarDUState *s = RCAR_DU(dev);
    int i;

    memory_region_init_io(&s->iomem, OBJECT(s), &rcar_du_ops, s, TYPE_RCAR_DU,
                          RCAR_DU_SIZE);
    sysbus_init_mmio(SYS_BUS_DEVICE(dev), &s->iomem);
    for (i = 0; i < RCAR_DU_CHANNELS; i++) {
        RCarDUChannel *ch = &s->ch[i];

        ch->du = s;
        ch->index = i;
        ch->regs = &s->regs[i * DU1_OFFSET / 4];
        ch->redraw = true;
        ch->shown = g_byte_array_new();
        ch->latest = g_byte_array_new();
        ch->vblank = timer_new_ns(QEMU_CLOCK_VIRTUAL, rcar_du_vblank, ch);
        ch->con = qemu_graphic_console_create(dev, i, &rcar_du_gfx_ops, ch);
        sysbus_init_irq(SYS_BUS_DEVICE(dev), &ch->irq);
    }
}

static int rcar_du_post_load(void *opaque, int version_id)
{
    RCarDUState *s = opaque;
    int i;

    for (i = 0; i < RCAR_DU_CHANNELS; i++) {
        s->ch[i].redraw = true;
    }
    return 0;
}

static const VMStateDescription vmstate_rcar_du_channel = {
    .name = "rcar-du-channel",
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_TIMER_PTR(vblank, RCarDUChannel),
        VMSTATE_END_OF_LIST()
    },
};

static const VMStateDescription vmstate_rcar_du = {
    .name = "rcar-du",
    .version_id = 1,
    .minimum_version_id = 1,
    .post_load = rcar_du_post_load,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32_ARRAY(regs, RCarDUState, RCAR_DU_SIZE / 4),
        VMSTATE_STRUCT_ARRAY(ch, RCarDUState, RCAR_DU_CHANNELS, 1,
                             vmstate_rcar_du_channel, RCarDUChannel),
        VMSTATE_END_OF_LIST()
    },
};

static void rcar_du_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    dc->realize = rcar_du_realize;
    dc->vmsd = &vmstate_rcar_du;
    dc->user_creatable = false;
    RESETTABLE_CLASS(klass)->phases.hold = rcar_du_reset_hold;
}

static const TypeInfo rcar_du_info = {
    .name = TYPE_RCAR_DU,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(RCarDUState),
    .class_init = rcar_du_class_init,
};

static void rcar_du_register_types(void)
{
    type_register_static(&rcar_du_info);
}
type_init(rcar_du_register_types)
