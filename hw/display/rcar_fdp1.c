/*
 * Renesas R-Car Gen2 fine display processor (FDP1)
 *
 * It makes whole pictures of interlaced ones and converts between the layouts
 * of a picture in memory. The video decoder of the Volvo IHU passes everything
 * through it. Only the conversion is here: the lines of an interlaced picture
 * are shown twice.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "qemu/osdep.h"
#include "qemu/bswap.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "hw/core/irq.h"
#include "hw/display/rcar_fdp1.h"
#include "block/thread-pool.h"
#include "system/address-spaces.h"
#include "migration/vmstate.h"

#define CMD             (0x00 / 4)
#define   CMD_START         (1u << 0)
#define SGCMD           (0x04 / 4)
#define   SGCMD_GENERATE    (1u << 0)
#define OPMODE          (0x10 / 4)
#define   OPMODE_PROGRESSIVE    (1u << 4)
#define SRESET          (0x1c / 4)
#define IRQENB          (0x38 / 4)
#define IRQSTA          (0x3c / 4)
#define   IRQ_FREE          (1u << 0)   /* done, ready for the next one */
#define IRQFSET         (0x40 / 4)
#define RPF_SIZE        (0x60 / 4)
#define RPF_FORMAT      (0x64 / 4)
#define   RPF_FORMAT_SWAP_UV    12
#define   RPF_FORMAT_SWAP_YC    13
#define RPF_STRIDE      (0x68 / 4)
#define RPF_ADDR        (0x78 / 4)
#define WPF_FORMAT      (0xc0 / 4)
#define   WPF_FORMAT_MATRIX     9
#define   WPF_FORMAT_SWAP_UV    14
#define   WPF_FORMAT_SWAP_YC    15
#define WPF_STRIDE      (0xc8 / 4)
#define WPF_ADDR        (0xcc / 4)

enum {
    RGB565 = 0x06, RGBA8888 = 0x14, RGB888 = 0x15,
    YUV_FORMATS = 0x40,
    NV16 = 0x41, NV12 = 0x42, YUYV = 0x47, YUV420 = 0x4c,
};

typedef struct Job {
    RCarFDP1State *fdp;
    unsigned generation;
    uint32_t regs[RCAR_FDP1_REGS];
} Job;

/* A line in between, with a pair of colours for each two pixels */
typedef struct Line {
    uint8_t y[2048];
    uint8_t uv[2048];
} Line;

typedef struct Layout {
    unsigned format;
    bool swap_uv, swap_yc;
    uint32_t addr[3];
    uint32_t stride, stride_c;
} Layout;

static bool rcar_fdp1_rw(uint32_t addr, void *data, unsigned size, bool write)
{
    return address_space_rw(&address_space_memory, addr,
                            MEMTXATTRS_UNSPECIFIED, data, size,
                            write) == MEMTX_OK;
}

static bool rcar_fdp1_read_line(const Layout *in, unsigned width, unsigned y,
                                Line *line)
{
    uint8_t data[4096], *uv = line->uv;
    unsigned x, luma = in->swap_yc;

    switch (in->format) {
    case NV12:
    case NV16:
        if (!rcar_fdp1_rw(in->addr[0] + y * in->stride, line->y, width,
                          false) ||
            !rcar_fdp1_rw(in->addr[1] +
                          (in->format == NV12 ? y / 2 : y) * in->stride_c,
                          uv, width, false)) {
            return false;
        }
        break;
    case YUV420:
        if (!rcar_fdp1_rw(in->addr[0] + y * in->stride, line->y, width,
                          false) ||
            !rcar_fdp1_rw(in->addr[1] + y / 2 * in->stride_c, data, width / 2,
                          false) ||
            !rcar_fdp1_rw(in->addr[2] + y / 2 * in->stride_c, data + width / 2,
                          width / 2, false)) {
            return false;
        }
        for (x = 0; x < width / 2; x++) {
            uv[2 * x] = data[x];
            uv[2 * x + 1] = data[width / 2 + x];
        }
        break;
    case YUYV:
        if (!rcar_fdp1_rw(in->addr[0] + y * in->stride, data, width * 2,
                          false)) {
            return false;
        }
        for (x = 0; x < width; x++) {
            line->y[x] = data[2 * x + luma];
            uv[x] = data[2 * x + !luma];
        }
        break;
    default:
        return false;
    }
    if (in->swap_uv) {
        for (x = 0; x < width; x += 2) {
            uint8_t u = uv[x + 1];

            uv[x + 1] = uv[x];
            uv[x] = u;
        }
    }
    return true;
}

static uint8_t rcar_fdp1_clamp(int value)
{
    return MIN(MAX(value, 0), 255);
}

static void rcar_fdp1_rgb(const Line *line, unsigned width, unsigned format,
                          unsigned matrix, uint8_t *out)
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
    unsigned x;

    for (x = 0; x < width; x++) {
        int y = (line->y[x] - black) * f[0] + 128;
        int u = line->uv[x & ~1] - 128, v = line->uv[x | 1] - 128;
        uint8_t r = rcar_fdp1_clamp((y + f[1] * v) >> 8);
        uint8_t g = rcar_fdp1_clamp((y - f[2] * u - f[3] * v) >> 8);
        uint8_t b = rcar_fdp1_clamp((y + f[4] * u) >> 8);

        switch (format) {
        case RGB565:
            stw_le_p(out, (r >> 3) << 11 | (g >> 2) << 5 | b >> 3);
            out += 2;
            break;
        case RGBA8888:
            *out++ = r;
            *out++ = g;
            *out++ = b;
            *out++ = 0xff;
            break;
        default:
            *out++ = r;
            *out++ = g;
            *out++ = b;
            break;
        }
    }
}

static bool rcar_fdp1_write_line(const Layout *out, unsigned width, unsigned y,
                                 unsigned matrix, Line *line)
{
    uint8_t data[8192], *uv = line->uv;
    uint32_t addr = out->addr[0] + y * out->stride;
    unsigned x, luma = out->swap_yc;

    if (out->swap_uv) {
        for (x = 0; x < width; x += 2) {
            uint8_t u = uv[x + 1];

            uv[x + 1] = uv[x];
            uv[x] = u;
        }
    }
    switch (out->format) {
    case NV12:
    case NV16:
        if (!rcar_fdp1_rw(addr, line->y, width, true)) {
            return false;
        }
        if (out->format == NV12) {
            if (y & 1) {
                return true;
            }
            y /= 2;
        }
        return rcar_fdp1_rw(out->addr[1] + y * out->stride_c, uv, width, true);
    case YUV420:
        if (!rcar_fdp1_rw(addr, line->y, width, true)) {
            return false;
        }
        if (y & 1) {
            return true;
        }
        for (x = 0; x < width / 2; x++) {
            data[x] = uv[2 * x];
            data[width / 2 + x] = uv[2 * x + 1];
        }
        return rcar_fdp1_rw(out->addr[1] + y / 2 * out->stride_c, data,
                            width / 2, true) &&
               rcar_fdp1_rw(out->addr[2] + y / 2 * out->stride_c,
                            data + width / 2, width / 2, true);
    case YUYV:
        for (x = 0; x < width; x++) {
            data[2 * x + luma] = line->y[x];
            data[2 * x + !luma] = uv[x];
        }
        return rcar_fdp1_rw(addr, data, width * 2, true);
    case RGB565:
    case RGBA8888:
    case RGB888:
        rcar_fdp1_rgb(line, width, out->format, matrix, data);
        x = out->format == RGB565 ? 2 : out->format == RGB888 ? 3 : 4;
        return rcar_fdp1_rw(addr, data, width * x, true);
    default:
        return false;
    }
}

static int rcar_fdp1_work(void *opaque)
{
    const uint32_t *regs = ((Job *)opaque)->regs;
    unsigned width = extract32(regs[RPF_SIZE], 16, 13) & ~1;
    unsigned height = extract32(regs[RPF_SIZE], 0, 13);
    bool progressive = regs[OPMODE] & OPMODE_PROGRESSIVE;
    Layout in = {
        .format = extract32(regs[RPF_FORMAT], 0, 7),
        .swap_uv = extract32(regs[RPF_FORMAT], RPF_FORMAT_SWAP_UV, 1),
        .swap_yc = extract32(regs[RPF_FORMAT], RPF_FORMAT_SWAP_YC, 1),
        .stride = regs[RPF_STRIDE] >> 16,
        .stride_c = regs[RPF_STRIDE] & 0xffff,
        .addr = { regs[RPF_ADDR], regs[RPF_ADDR + 1], regs[RPF_ADDR + 2] },
    };
    Layout out = {
        .format = extract32(regs[WPF_FORMAT], 0, 7),
        .swap_uv = extract32(regs[WPF_FORMAT], WPF_FORMAT_SWAP_UV, 1),
        .swap_yc = extract32(regs[WPF_FORMAT], WPF_FORMAT_SWAP_YC, 1),
        .stride = regs[WPF_STRIDE] >> 16,
        .stride_c = regs[WPF_STRIDE] & 0xffff,
        .addr = { regs[WPF_ADDR], regs[WPF_ADDR + 1], regs[WPF_ADDR + 2] },
    };
    unsigned matrix = extract32(regs[WPF_FORMAT], WPF_FORMAT_MATRIX, 3);
    g_autofree Line *line = g_new(Line, 1);
    unsigned y;

    if (width > sizeof(line->y)) {
        return -1;
    }
    if (!progressive) {
        qemu_log_mask(LOG_UNIMP, "FDP1: interlaced picture\n");
        height *= 2;
    }
    for (y = 0; y < height; y++) {
        if (!rcar_fdp1_read_line(&in, width, progressive ? y : y / 2, line) ||
            !rcar_fdp1_write_line(&out, width, y, matrix, line)) {
            qemu_log_mask(LOG_UNIMP, "FDP1: cannot convert format %02x to "
                          "%02x\n", in.format, out.format);
            return -1;
        }
    }
    return 0;
}

static void rcar_fdp1_update_irq(RCarFDP1State *s)
{
    qemu_set_irq(s->irq, !!(s->regs[IRQSTA] & s->regs[IRQENB]));
}

static void rcar_fdp1_done(void *opaque, int ret)
{
    Job *job = opaque;
    RCarFDP1State *s = job->fdp;

    if (s->busy && s->generation == job->generation) {
        s->busy = false;
        s->regs[IRQSTA] |= IRQ_FREE;
        rcar_fdp1_update_irq(s);
    }
    object_unref(OBJECT(s));
    g_free(job);
}

static void rcar_fdp1_start(RCarFDP1State *s)
{
    Job *job = g_new0(Job, 1);

    s->busy = true;
    job->fdp = s;
    job->generation = ++s->generation;
    memcpy(job->regs, s->regs, sizeof(job->regs));
    object_ref(OBJECT(s));
    thread_pool_submit_aio(rcar_fdp1_work, job, rcar_fdp1_done, job);
}

static uint64_t rcar_fdp1_read(void *opaque, hwaddr offset, unsigned size)
{
    RCarFDP1State *s = opaque;

    return offset / 4 < RCAR_FDP1_REGS ? s->regs[offset / 4] : 0;
}

static void rcar_fdp1_write(void *opaque, hwaddr offset, uint64_t value,
                            unsigned size)
{
    RCarFDP1State *s = opaque;

    offset /= 4;
    /* What follows are tables for making whole pictures of interlaced ones */
    if (offset >= RCAR_FDP1_REGS) {
        return;
    }
    switch (offset) {
    case SGCMD:
        if (value & SGCMD_GENERATE && s->regs[CMD] & CMD_START) {
            rcar_fdp1_start(s);
        }
        break;
    case SRESET:
        if (value & 1) {
            s->busy = false;
            s->regs[IRQSTA] = 0;
        }
        break;
    case IRQSTA:
        s->regs[IRQSTA] &= value;
        break;
    case IRQFSET:
        s->regs[IRQSTA] |= value;
        break;
    default:
        s->regs[offset] = value;
        break;
    }
    rcar_fdp1_update_irq(s);
}

static const MemoryRegionOps rcar_fdp1_ops = {
    .read = rcar_fdp1_read,
    .write = rcar_fdp1_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid.min_access_size = 4,
    .valid.max_access_size = 4,
};

static void rcar_fdp1_reset_hold(Object *obj, ResetType type)
{
    RCarFDP1State *s = RCAR_FDP1(obj);

    s->busy = false;
    memset(s->regs, 0, sizeof(s->regs));
    rcar_fdp1_update_irq(s);
}

static void rcar_fdp1_realize(DeviceState *dev, Error **errp)
{
    RCarFDP1State *s = RCAR_FDP1(dev);

    memory_region_init_io(&s->iomem, OBJECT(s), &rcar_fdp1_ops, s,
                          TYPE_RCAR_FDP1, RCAR_FDP1_SIZE);
    sysbus_init_mmio(SYS_BUS_DEVICE(dev), &s->iomem);
    sysbus_init_irq(SYS_BUS_DEVICE(dev), &s->irq);
}

static int rcar_fdp1_post_load(void *opaque, int version_id)
{
    RCarFDP1State *s = opaque;

    s->generation++;
    if (s->busy) {
        rcar_fdp1_start(s);
    }
    return 0;
}

static const VMStateDescription vmstate_rcar_fdp1 = {
    .name = "rcar-fdp1",
    .version_id = 1,
    .minimum_version_id = 1,
    .post_load = rcar_fdp1_post_load,
    .fields = (const VMStateField[]) {
        VMSTATE_BOOL(busy, RCarFDP1State),
        VMSTATE_UINT32_ARRAY(regs, RCarFDP1State, RCAR_FDP1_REGS),
        VMSTATE_END_OF_LIST()
    },
};

static void rcar_fdp1_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    dc->realize = rcar_fdp1_realize;
    dc->vmsd = &vmstate_rcar_fdp1;
    dc->user_creatable = false;
    RESETTABLE_CLASS(klass)->phases.hold = rcar_fdp1_reset_hold;
}

static const TypeInfo rcar_fdp1_info = {
    .name = TYPE_RCAR_FDP1,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(RCarFDP1State),
    .class_init = rcar_fdp1_class_init,
};

static void rcar_fdp1_register_types(void)
{
    type_register_static(&rcar_fdp1_info);
}
type_init(rcar_fdp1_register_types)
