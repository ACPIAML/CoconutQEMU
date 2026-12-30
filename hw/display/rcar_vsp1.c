/*
 * Renesas R-Car Gen2 video signal processor (VSP1)
 *
 * It reads pictures from memory (RPF), sends them through a chain of units and
 * writes the result (WPF). The Volvo IHU scales and crops the video of phones
 * with it. Only one picture, the scaler (UDS) and the conversion to RGB are
 * here, not the units that blend pictures or change their colours.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "hw/core/irq.h"
#include "hw/display/rcar_vsp1.h"
#include "block/thread-pool.h"
#include "system/address-spaces.h"
#include "migration/vmstate.h"

#define CMD(n)          ((0x00 + (n) * 4) / 4)
#define   CMD_START         (1u << 0)
#define SRESET          (0x28 / 4)
#define STATUS          (0x38 / 4)
#define   STATUS_ACTIVE(n)  (0x100u << (n))
#define IRQ_ENB(n)      ((0x48 + (n) * 12) / 4)
#define IRQ_STA(n)      ((0x4c + (n) * 12) / 4)
#define   IRQ_FRAME_END     (1u << 0)

#define RPFS            5
#define RPF(n, reg)     ((0x300 + (n) * 0x100 + (reg)) / 4)
#define   SRC_BSIZE         0x00
#define   SRC_ESIZE         0x04
#define   INFMT             0x08
#define   DSWAP             0x0c
#define   SRCM_PSTRIDE      0x34
#define   SRCM_ADDR         0x3c        /* Y, C0 and C1 */
#define WPF(n, reg)     ((0x1000 + (n) * 0x100 + (reg)) / 4)
#define   SRCRPF            0x00
#define   HSZCLIP           0x04
#define   VSZCLIP           0x08
#define   OUTFMT            0x0c
#define   OUT_DSWAP         0x10
#define   DSTM_STRIDE       0x1c
#define   DSTM_ADDR         0x24
#define   FMT_CONVERT       8           /* between YUV and RGB */
#define   FMT_MATRIX        9
#define   INFMT_SWAP_UV     14
#define   INFMT_SWAP_YC     15
#define   OUTFMT_PIXEL_ALPHA    23
#define   OUTFMT_ALPHA          24
#define RPF_ROUTE(n)    ((0x2000 + (n) * 4) / 4)
#define UDS_ROUTE(n)    ((0x2028 + (n) * 4) / 4)
#define   NODE_UDS          17
#define   NODE_WPF          56
#define UDSES           3
#define UDS(n, reg)     ((0x2300 + (n) * 0x100 + (reg)) / 4)
#define   UDS_SCALE         0x04
#define   UDS_CLIP_SIZE     0x24

#define MAX_WIDTH       8190

enum {
    RGB565 = 0x06, ARGB8888 = 0x13, RGBA8888 = 0x14, RGB888 = 0x15,
    NV16 = 0x41, NV12 = 0x42, YUYV = 0x47, YUV420 = 0x4c,
};

/* The parts of a pixel: alpha and red, green, blue, or Y, U, V */
typedef struct Pixel {
    uint8_t a, c[3];
} Pixel;

typedef struct Job {
    RCarVSP1State *vsp;
    unsigned wpf, generation;
    uint32_t regs[RCAR_VSP1_REGS];
} Job;

/*
 * The order of the bytes in memory. With all swaps on, the most significant
 * byte of a pixel comes first.
 */
static bool rcar_vsp1_rw(uint32_t addr, void *data, unsigned size,
                         unsigned swap, bool write)
{
    unsigned flip = ~swap & 0xf, skip = addr & 0xf, i;
    unsigned whole = ROUND_UP(skip + size, 16);
    g_autofree uint8_t *block = NULL;
    uint8_t *bytes = data;

    if (!flip) {
        return address_space_rw(&address_space_memory, addr,
                                MEMTXATTRS_UNSPECIFIED, data, size,
                                write) == MEMTX_OK;
    }
    block = g_malloc(whole);
    /* What is around the pixels stays as it is */
    if (address_space_read(&address_space_memory, addr - skip,
                           MEMTXATTRS_UNSPECIFIED, block, whole) != MEMTX_OK) {
        return false;
    }
    for (i = 0; i < size; i++) {
        uint8_t *in_memory = &block[(skip + i) ^ flip];

        if (write) {
            *in_memory = bytes[i];
        } else {
            bytes[i] = *in_memory;
        }
    }
    return !write ||
           address_space_write(&address_space_memory, addr - skip,
                               MEMTXATTRS_UNSPECIFIED, block,
                               whole) == MEMTX_OK;
}

static unsigned rcar_vsp1_pixel_size(unsigned format)
{
    switch (format) {
    case RGB565:
        return 2;
    case RGB888:
        return 3;
    case ARGB8888:
    case RGBA8888:
        return 4;
    default:
        return 0;
    }
}

static uint8_t rcar_vsp1_clamp(int value)
{
    return MIN(MAX(value, 0), 255);
}

static void rcar_vsp1_to_rgb(Pixel *line, unsigned width, unsigned matrix)
{
    /* Each in 1/256: brightness, red of V, green of U and V, blue of U */
    static const int16_t factors[4][5] = {
        { 298, 409, 100, 208, 516 },    /* BT.601 */
        { 256, 359, 88, 183, 454 },     /* BT.601, full range */
        { 298, 459, 55, 136, 541 },     /* BT.709 */
        { 256, 403, 48, 120, 475 },     /* BT.709, full range */
    };
    const int16_t *f = factors[matrix & 3];
    int black = matrix & 1 ? 0 : 16;

    for (Pixel *p = line; p < line + width; p++) {
        int y = (p->c[0] - black) * f[0] + 128;
        int u = p->c[1] - 128, v = p->c[2] - 128;

        p->c[0] = rcar_vsp1_clamp((y + f[1] * v) >> 8);
        p->c[1] = rcar_vsp1_clamp((y - f[2] * u - f[3] * v) >> 8);
        p->c[2] = rcar_vsp1_clamp((y + f[4] * u) >> 8);
    }
}

static bool rcar_vsp1_read_line(const uint32_t *regs, unsigned n,
                                unsigned width, unsigned y, uint8_t *data,
                                Pixel *line)
{
    uint32_t infmt = regs[RPF(n, INFMT)];
    unsigned format = extract32(infmt, 0, 7);
    unsigned swap = regs[RPF(n, DSWAP)] & 0xf;
    unsigned stride = regs[RPF(n, SRCM_PSTRIDE)] >> 16;
    unsigned stride_c = regs[RPF(n, SRCM_PSTRIDE)] & 0xffff;
    const uint32_t *addr = &regs[RPF(n, SRCM_ADDR)];
    uint32_t luma = addr[0] + y * stride;
    uint8_t *u, *v;
    unsigned x, size = rcar_vsp1_pixel_size(format), step = 2;
    unsigned even = ROUND_UP(width, 2);

    if (size) {
        if (!rcar_vsp1_rw(luma, data, width * size, swap, false)) {
            return false;
        }
        for (x = 0; x < width; x++, data += size) {
            if (format == RGB565) {
                line[x].a = 0xff;
                line[x].c[0] = (data[0] >> 3) * 255 / 31;
                line[x].c[1] = ((data[0] & 7) << 3 | data[1] >> 5) * 255 / 63;
                line[x].c[2] = (data[1] & 0x1f) * 255 / 31;
            } else {
                line[x].a = format == ARGB8888 ? data[0] :
                            format == RGBA8888 ? data[3] : 0xff;
                memcpy(line[x].c, data + (format == ARGB8888), 3);
            }
        }
        return true;
    }

    u = data + even;
    v = u + 1;
    switch (format) {
    case NV12:
    case NV16:
        if (!rcar_vsp1_rw(luma, data, width, swap, false) ||
            !rcar_vsp1_rw(addr[1] + (format == NV12 ? y / 2 : y) * stride_c,
                          u, even, swap, false)) {
            return false;
        }
        break;
    case YUV420:
        v = u + even / 2;
        step = 1;
        if (!rcar_vsp1_rw(luma, data, width, swap, false) ||
            !rcar_vsp1_rw(addr[1] + y / 2 * stride_c, u, even / 2, swap,
                          false) ||
            !rcar_vsp1_rw(addr[2] + y / 2 * stride_c, v, even / 2, swap,
                          false)) {
            return false;
        }
        break;
    case YUYV: {
        unsigned first = extract32(infmt, INFMT_SWAP_YC, 1);
        uint8_t *packed = data + 2 * even;

        if (!rcar_vsp1_rw(luma, packed, even * 2, swap, false)) {
            return false;
        }
        for (x = 0; x < even; x++) {
            data[x] = packed[2 * x + !first];
            u[x] = packed[2 * x + first];
        }
        break;
    }
    default:
        return false;
    }
    if (extract32(infmt, INFMT_SWAP_UV, 1)) {
        uint8_t *other = u;

        u = v;
        v = other;
    }
    for (x = 0; x < width; x++) {
        line[x] = (Pixel) { 0xff, { data[x], u[x / 2 * step],
                                    v[x / 2 * step] } };
    }
    return true;
}

static bool rcar_vsp1_write_line(const uint32_t *regs, unsigned n,
                                 unsigned width, unsigned y, uint8_t *data,
                                 const Pixel *line)
{
    uint32_t outfmt = regs[WPF(n, OUTFMT)];
    unsigned format = extract32(outfmt, 0, 7);
    unsigned size = rcar_vsp1_pixel_size(format), x;
    uint8_t *out = data;

    if (!size) {
        return false;
    }
    for (x = 0; x < width; x++, line++) {
        uint8_t alpha = extract32(outfmt, OUTFMT_PIXEL_ALPHA, 1) ?
                        line->a : outfmt >> OUTFMT_ALPHA;

        switch (format) {
        case RGB565:
            *out++ = (line->c[0] & 0xf8) | line->c[1] >> 5;
            *out++ = (line->c[1] & 0x1c) << 3 | line->c[2] >> 3;
            break;
        case ARGB8888:
            *out++ = alpha;
            memcpy(out, line->c, 3);
            out += 3;
            break;
        default:
            memcpy(out, line->c, 3);
            out += 3;
            if (format == RGBA8888) {
                *out++ = alpha;
            }
            break;
        }
    }
    return rcar_vsp1_rw(regs[WPF(n, DSTM_ADDR)] +
                        y * (regs[WPF(n, DSTM_STRIDE)] & 0xffff), data,
                        width * size, regs[WPF(n, OUT_DSWAP)] & 0xf, true);
}

/* One pixel, or part of the way from it to the next one */
static uint8_t rcar_vsp1_mix(uint8_t a, uint8_t b, unsigned part)
{
    return (a * (4096 - part) + b * part + 2048) >> 12;
}

static void rcar_vsp1_mix_pixel(Pixel *out, const Pixel *a, const Pixel *b,
                                unsigned part)
{
    out->a = rcar_vsp1_mix(a->a, b->a, part);
    for (int i = 0; i < 3; i++) {
        out->c[i] = rcar_vsp1_mix(a->c[i], b->c[i], part);
    }
}

static int rcar_vsp1_work(void *opaque)
{
    const Job *job = opaque;
    const uint32_t *regs = job->regs;
    uint32_t sources = regs[WPF(job->wpf, SRCRPF)];
    uint32_t hclip = regs[WPF(job->wpf, HSZCLIP)];
    uint32_t vclip = regs[WPF(job->wpf, VSZCLIP)];
    unsigned rpf, node, in_width, in_height, width, height, left = 0, top = 0;
    unsigned scale_x = 4096, scale_y = 4096, x, y, i;
    int have[2] = { -1, -1 };
    g_autofree uint8_t *data = NULL;
    g_autofree Pixel *pixels = NULL;
    Pixel *lines[2], *out;
    bool convert;

    for (rpf = 0; rpf < RPFS && !extract32(sources, 2 * rpf, 2); rpf++) {
        /* Look for the one that is used */
    }
    if (rpf == RPFS || sources >> (2 * rpf + 2)) {
        goto cannot;
    }
    in_width = width = extract32(regs[RPF(rpf, SRC_ESIZE)], 16, 13);
    in_height = height = extract32(regs[RPF(rpf, SRC_ESIZE)], 0, 13);

    node = extract32(regs[RPF_ROUTE(rpf)], 0, 6);
    if (node >= NODE_UDS && node < NODE_UDS + UDSES) {
        unsigned uds = node - NODE_UDS;

        scale_x = regs[UDS(uds, UDS_SCALE)] >> 16;
        scale_y = regs[UDS(uds, UDS_SCALE)] & 0xffff;
        width = extract32(regs[UDS(uds, UDS_CLIP_SIZE)], 16, 13);
        height = extract32(regs[UDS(uds, UDS_CLIP_SIZE)], 0, 13);
        node = extract32(regs[UDS_ROUTE(uds)], 0, 6);
    }
    if (node != NODE_WPF + job->wpf) {
        goto cannot;
    }
    if (hclip >> 28 & 1) {
        left = extract32(hclip, 16, 8);
        width = MIN(width - MIN(left, width), extract32(hclip, 0, 13));
    }
    if (vclip >> 28 & 1) {
        top = extract32(vclip, 16, 8);
        height = MIN(height - MIN(top, height), extract32(vclip, 0, 13));
    }
    if (!in_width || !in_height || in_width > MAX_WIDTH || width > MAX_WIDTH) {
        goto cannot;
    }

    data = g_malloc((MAX_WIDTH + 2) * 4);
    pixels = g_new(Pixel, 3 * (MAX_WIDTH + 2));
    lines[0] = pixels;
    lines[1] = pixels + MAX_WIDTH + 2;
    out = lines[1] + MAX_WIDTH + 2;
    convert = extract32(regs[RPF(rpf, INFMT)], FMT_CONVERT, 1);
    if (convert != (extract32(regs[RPF(rpf, INFMT)], 6, 1) !=
                    extract32(regs[WPF(job->wpf, OUTFMT)], 6, 1))) {
        goto cannot;
    }

    for (y = 0; y < height; y++) {
        uint32_t from_y = (y + top) * scale_y;

        for (i = 0; i < 2; i++) {
            int line = MIN((from_y >> 12) + i, in_height - 1);

            if (have[i] == line) {
                continue;
            }
            if (i == 0 && have[1] == line) {
                Pixel *other = lines[0];

                lines[0] = lines[1];
                lines[1] = other;
                have[0] = line;
                have[1] = -1;
                continue;
            }
            if (!rcar_vsp1_read_line(regs, rpf, in_width, line, data,
                                     lines[i])) {
                goto cannot;
            }
            if (convert) {
                rcar_vsp1_to_rgb(lines[i], in_width,
                                 extract32(regs[RPF(rpf, INFMT)], FMT_MATRIX,
                                           3));
            }
            have[i] = line;
        }
        for (x = 0; x < width; x++) {
            uint32_t from_x = (x + left) * scale_x;
            unsigned a = MIN(from_x >> 12, in_width - 1);
            unsigned b = MIN(a + 1, in_width - 1);
            Pixel upper, lower;

            rcar_vsp1_mix_pixel(&upper, &lines[0][a], &lines[0][b],
                                from_x & 0xfff);
            rcar_vsp1_mix_pixel(&lower, &lines[1][a], &lines[1][b],
                                from_x & 0xfff);
            rcar_vsp1_mix_pixel(&out[x], &upper, &lower, from_y & 0xfff);
        }
        if (!rcar_vsp1_write_line(regs, job->wpf, width, y, data, out)) {
            goto cannot;
        }
    }
    return 0;

cannot:
    qemu_log_mask(LOG_UNIMP, "VSP1: cannot do the job of WPF%u: sources %08x, "
                  "format %08x to %08x\n", job->wpf, sources,
                  regs[RPF(MIN(rpf, RPFS - 1), INFMT)],
                  regs[WPF(job->wpf, OUTFMT)]);
    return -1;
}

static void rcar_vsp1_update_irq(RCarVSP1State *s)
{
    bool level = false;

    for (int i = 0; i < RCAR_VSP1_WPFS; i++) {
        level |= s->regs[IRQ_STA(i)] & s->regs[IRQ_ENB(i)];
    }
    qemu_set_irq(s->irq, level);
}

static void rcar_vsp1_done(void *opaque, int ret)
{
    Job *job = opaque;
    RCarVSP1State *s = job->vsp;

    if (s->busy[job->wpf] && s->generation[job->wpf] == job->generation) {
        s->busy[job->wpf] = false;
        s->regs[IRQ_STA(job->wpf)] |= IRQ_FRAME_END;
        rcar_vsp1_update_irq(s);
    }
    object_unref(OBJECT(s));
    g_free(job);
}

static void rcar_vsp1_start(RCarVSP1State *s, unsigned wpf)
{
    Job *job = g_new0(Job, 1);

    s->busy[wpf] = true;
    job->vsp = s;
    job->wpf = wpf;
    job->generation = ++s->generation[wpf];
    memcpy(job->regs, s->regs, sizeof(job->regs));
    object_ref(OBJECT(s));
    thread_pool_submit_aio(rcar_vsp1_work, job, rcar_vsp1_done, job);
}

static uint64_t rcar_vsp1_read(void *opaque, hwaddr offset, unsigned size)
{
    RCarVSP1State *s = opaque;
    uint32_t value = 0;

    offset /= 4;
    if (offset == STATUS) {
        for (int i = 0; i < RCAR_VSP1_WPFS; i++) {
            value |= s->busy[i] ? STATUS_ACTIVE(i) : 0;
        }
        return value;
    }
    return offset < RCAR_VSP1_REGS ? s->regs[offset] : 0;
}

static void rcar_vsp1_write(void *opaque, hwaddr offset, uint64_t value,
                            unsigned size)
{
    RCarVSP1State *s = opaque;
    int i;

    offset /= 4;
    /* What follows are tables for units that are not here */
    if (offset >= RCAR_VSP1_REGS) {
        return;
    }
    switch (offset) {
    case CMD(0) ... CMD(RCAR_VSP1_WPFS - 1):
        if (value & CMD_START) {
            rcar_vsp1_start(s, offset - CMD(0));
        }
        return;
    case SRESET:
        for (i = 0; i < RCAR_VSP1_WPFS; i++) {
            if (value & 1u << i) {
                s->busy[i] = false;
                s->regs[IRQ_STA(i)] = 0;
            }
        }
        break;
    case IRQ_STA(0):
    case IRQ_STA(1):
    case IRQ_STA(2):
    case IRQ_STA(3):
        s->regs[offset] &= value;
        break;
    default:
        s->regs[offset] = value;
        break;
    }
    rcar_vsp1_update_irq(s);
}

static const MemoryRegionOps rcar_vsp1_ops = {
    .read = rcar_vsp1_read,
    .write = rcar_vsp1_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid.min_access_size = 4,
    .valid.max_access_size = 4,
};

static void rcar_vsp1_reset_hold(Object *obj, ResetType type)
{
    RCarVSP1State *s = RCAR_VSP1(obj);

    memset(s->busy, 0, sizeof(s->busy));
    memset(s->regs, 0, sizeof(s->regs));
    rcar_vsp1_update_irq(s);
}

static void rcar_vsp1_realize(DeviceState *dev, Error **errp)
{
    RCarVSP1State *s = RCAR_VSP1(dev);

    memory_region_init_io(&s->iomem, OBJECT(s), &rcar_vsp1_ops, s,
                          TYPE_RCAR_VSP1, RCAR_VSP1_SIZE);
    sysbus_init_mmio(SYS_BUS_DEVICE(dev), &s->iomem);
    sysbus_init_irq(SYS_BUS_DEVICE(dev), &s->irq);
}

static int rcar_vsp1_post_load(void *opaque, int version_id)
{
    RCarVSP1State *s = opaque;

    for (int i = 0; i < RCAR_VSP1_WPFS; i++) {
        s->generation[i]++;
        if (s->busy[i]) {
            rcar_vsp1_start(s, i);
        }
    }
    return 0;
}

static const VMStateDescription vmstate_rcar_vsp1 = {
    .name = "rcar-vsp1",
    .version_id = 1,
    .minimum_version_id = 1,
    .post_load = rcar_vsp1_post_load,
    .fields = (const VMStateField[]) {
        VMSTATE_BOOL_ARRAY(busy, RCarVSP1State, RCAR_VSP1_WPFS),
        VMSTATE_UINT32_ARRAY(regs, RCarVSP1State, RCAR_VSP1_REGS),
        VMSTATE_END_OF_LIST()
    },
};

static void rcar_vsp1_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    dc->realize = rcar_vsp1_realize;
    dc->vmsd = &vmstate_rcar_vsp1;
    dc->user_creatable = false;
    RESETTABLE_CLASS(klass)->phases.hold = rcar_vsp1_reset_hold;
}

static const TypeInfo rcar_vsp1_info = {
    .name = TYPE_RCAR_VSP1,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(RCarVSP1State),
    .class_init = rcar_vsp1_class_init,
};

static void rcar_vsp1_register_types(void)
{
    type_register_static(&rcar_vsp1_info);
}
type_init(rcar_vsp1_register_types)
