/*
 * Renesas R-Car H2 video codec processor (VCP3)
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "hw/core/irq.h"
#include "hw/display/rcar_vcp3.h"
#include "rcar_vcp3_h264.h"
#include "block/thread-pool.h"
#include "system/address-spaces.h"
#include "migration/vmstate.h"

#define VERSION     (0x00 / 4)
#define   VERSION_VCP3  0x55f4
#define CHIP        (0x04 / 4)
#define   CHIP_H2       0x60020000  /* one that the IHU's decoder accepts */
#define START       (0x08 / 4)
#define INT_ENABLE  (0x10 / 4)
#define INT_STATUS  (0x14 / 4)
#define   INT_DONE      (1u << 0)
#define   INT_ERROR     (1u << 1)
#define PIXEL_CONTROL   (0x7c / 4)  /* size of the list, in 128 bytes */
#define PIXEL_LIST      (0x80 / 4)
#define STREAM_CONTROL  (0x84 / 4)
#define STREAM_LIST     (0x88 / 4)
#define RESULTS     (0xb0 / 4)
#define STREAM_USED (0xc4 / 4)
#define DATA_USED   (0xd0 / 4)

#define CACHE_CONTROL   (0x04 / 4)
#define   CACHE_FLUSH       (1u << 1)
#define CACHE_STATUS    (0x08 / 4)
#define   CACHE_IDLE        (1u << 0)

/* Registers with addresses, in the lists */
#define LIST_STREAM     0x8000081
#define LIST_DATA       0x80000d2   /* in two parts at the end of a ring */
#define LIST_PIXEL_DATA 0x8000100   /* the same, for the second stage */

#define ITEM_LAST       (1u << 27)

#define DATA_MAGIC      0x33504356

typedef struct Job {
    RCarVCP3Unit *unit;
    unsigned generation;
    uint32_t regs[RCAR_VCP3_REGS];
} Job;

/* The first stage leaves this for the second, then its list and the stream */
typedef struct Data {
    uint32_t magic;
    uint32_t list_size;
    uint32_t stream_size;
    uint32_t skip;
} Data;

static void rcar_vcp3_update_irq(RCarVCP3Unit *u)
{
    qemu_set_irq(u->irq, !!(u->regs[INT_STATUS] & u->regs[INT_ENABLE]));
}

static uint32_t rcar_vcp3_list_size(uint32_t control)
{
    return (extract32(control, 14, 8) + 1) * 128;
}

static bool rcar_vcp3_load(uint32_t addr, void *data, uint32_t size)
{
    return address_space_read(&address_space_memory, addr,
                              MEMTXATTRS_UNSPECIFIED, data, size) == MEMTX_OK;
}

/* Copies from or to the buffer between the stages */
static bool rcar_vcp3_copy_data(RCarVCP3List list, uint32_t reg,
                                uint32_t offset, void *data, uint32_t size,
                                bool write)
{
    int i;

    for (i = 0; i < 2 && size; i++) {
        const uint32_t *item = rcar_vcp3_item(list, reg + i);
        uint32_t room = item ? extract32(item[2], 3, 24) : 0;
        uint32_t part;

        if (offset >= room) {
            offset -= room;
            continue;
        }
        part = MIN(size, room - offset);
        if (address_space_rw(&address_space_memory, item[3] + offset,
                             MEMTXATTRS_UNSPECIFIED, data, part, write)) {
            return false;
        }
        data += part;
        size -= part;
        offset = 0;
    }
    return !size;
}

/*
 * How much of the stream belongs to this picture. It starts inside the first
 * slice. The others follow, and none of them has the first macroblock.
 */
static uint32_t rcar_vcp3_picture_size(const uint8_t *data, uint32_t size)
{
    uint32_t i;

    for (i = 0; i + 4 < size; i++) {
        if (!data[i] && !data[i + 1] && data[i + 2] == 1) {
            unsigned type = data[i + 3] & 0x1f;

            if ((type != 1 && type != 5) || data[i + 4] & 0x80) {
                return i;
            }
            i += 2;
        }
    }
    return size;
}

/*
 * The first stage. The real one takes the stream apart into coefficients and
 * motion vectors. Here the second stage does everything, so this only finds
 * the end of the picture and passes the stream on.
 */
static int rcar_vcp3_stream(Job *job)
{
    Data data = {
        .magic = DATA_MAGIC,
        .list_size = rcar_vcp3_list_size(job->regs[STREAM_CONTROL]),
    };
    g_autofree uint32_t *words = g_malloc(data.list_size);
    g_autofree uint8_t *stream = NULL;
    RCarVCP3List list = { words, data.list_size };
    const uint32_t *item;
    uint32_t parts[4], sizes[2] = { 0 };
    bool two;

    if (!rcar_vcp3_load(job->regs[STREAM_LIST], words, list.size)) {
        return -1;
    }
    item = rcar_vcp3_item(list, LIST_STREAM);
    if (!item || !rcar_vcp3_load(item[3], parts, sizeof(parts))) {
        return -1;
    }
    data.skip = parts[0] & 7;
    two = !(parts[0] & ITEM_LAST);
    sizes[0] = extract32(parts[0], 3, 24);
    if (two) {
        sizes[1] = extract32(parts[2], 3, 24);
    }
    /* The last part has 1 KB more than there is */
    if (sizes[two] < 0x400) {
        return -1;
    }
    sizes[two] -= 0x400;
    stream = g_try_malloc(sizes[0] + sizes[1] + 1);
    if (!stream || !rcar_vcp3_load(parts[1], stream, sizes[0]) ||
        !rcar_vcp3_load(parts[3], stream + sizes[0], sizes[1])) {
        return -1;
    }
    data.stream_size = rcar_vcp3_picture_size(stream, sizes[0] + sizes[1]);
    if (!rcar_vcp3_copy_data(list, LIST_DATA, 0, &data, sizeof(data), true) ||
        !rcar_vcp3_copy_data(list, LIST_DATA, sizeof(data), words, list.size,
                             true) ||
        !rcar_vcp3_copy_data(list, LIST_DATA, sizeof(data) + list.size, stream,
                             data.stream_size, true)) {
        qemu_log_mask(LOG_UNIMP, "VCP3: no space for %u bytes of stream\n",
                      data.stream_size);
        return -1;
    }
    job->regs[STREAM_USED] = data.stream_size;
    job->regs[DATA_USED] = sizeof(data) + list.size + data.stream_size;
    return 0;
}

/* The memory of the guest that a picture uses */
typedef struct Mapping {
    void *data;
    hwaddr size;
    bool write;
} Mapping;

static void *rcar_vcp3_map(void *opaque, uint32_t addr, uint32_t size,
                           bool write)
{
    Mapping mapping = { .size = size, .write = write };

    mapping.data = address_space_map(&address_space_memory, addr,
                                     &mapping.size, write,
                                     MEMTXATTRS_UNSPECIFIED);
    if (!mapping.data) {
        return NULL;
    }
    g_array_append_val((GArray *)opaque, mapping);
    return mapping.size == size ? mapping.data : NULL;
}

static int rcar_vcp3_picture(Job *job)
{
    uint32_t size = rcar_vcp3_list_size(job->regs[PIXEL_CONTROL]);
    g_autofree uint32_t *words = g_malloc(size);
    g_autofree uint8_t *input = NULL;
    g_autoptr(GArray) mappings = g_array_new(false, false, sizeof(Mapping));
    RCarVCP3List list = { words, size };
    Data data;
    int i, missing;

    if (!rcar_vcp3_load(job->regs[PIXEL_LIST], words, size) ||
        !rcar_vcp3_copy_data(list, LIST_PIXEL_DATA, 0, &data, sizeof(data),
                             false) ||
        data.magic != DATA_MAGIC || data.list_size > 0x8000 ||
        data.stream_size > 0x1000000) {
        return -1;
    }
    input = g_malloc(data.list_size + data.stream_size);
    if (!rcar_vcp3_copy_data(list, LIST_PIXEL_DATA, sizeof(data), input,
                             data.list_size + data.stream_size, false)) {
        return -1;
    }
    missing = rcar_vcp3_h264((RCarVCP3List) { (uint32_t *)input,
                                              data.list_size },
                             list, input + data.list_size, data.stream_size,
                             data.skip & 7, rcar_vcp3_map, mappings);
    for (i = 0; i < mappings->len; i++) {
        Mapping *m = &g_array_index(mappings, Mapping, i);

        address_space_unmap(&address_space_memory, m->data, m->size, m->write,
                            m->write ? m->size : 0);
    }
    if (missing > 0) {
        qemu_log_mask(LOG_GUEST_ERROR, "VCP3: %d macroblocks of a picture are "
                      "missing\n", missing);
    }
    return MIN(missing, 0);
}

static int rcar_vcp3_work(void *opaque)
{
    Job *job = opaque;

    return job->unit->pixels ? rcar_vcp3_picture(job) : rcar_vcp3_stream(job);
}

static void rcar_vcp3_done(void *opaque, int ret)
{
    Job *job = opaque;
    RCarVCP3Unit *u = job->unit;

    if (u->busy && u->generation == job->generation) {
        u->busy = false;
        memcpy(&u->regs[RESULTS], &job->regs[RESULTS],
               sizeof(u->regs) - RESULTS * sizeof(u->regs[0]));
        u->regs[INT_STATUS] |= ret ? INT_ERROR : INT_DONE;
        rcar_vcp3_update_irq(u);
    }
    object_unref(OBJECT(u->vcp));
    g_free(job);
}

static void rcar_vcp3_start(RCarVCP3Unit *u)
{
    Job *job = g_new0(Job, 1);

    u->busy = true;
    job->unit = u;
    job->generation = ++u->generation;
    memcpy(job->regs, u->regs, sizeof(job->regs));
    object_ref(OBJECT(u->vcp));
    thread_pool_submit_aio(rcar_vcp3_work, job, rcar_vcp3_done, job);
}

static bool rcar_vcp3_find(RCarVCP3State *s, hwaddr offset, unsigned *channel,
                           RCarVCP3Unit **u)
{
    *channel = offset >> 16;
    offset &= 0xffff;
    *u = offset < 0x400 ? &s->unit[*channel * 2 + (offset >> 9)] : NULL;
    return *u || (offset >= 0x8000 && offset < 0x8090);
}

static uint64_t rcar_vcp3_read(void *opaque, hwaddr offset, unsigned size)
{
    RCarVCP3State *s = opaque;
    unsigned channel;
    RCarVCP3Unit *u;

    if (!rcar_vcp3_find(s, offset, &channel, &u)) {
        qemu_log_mask(LOG_UNIMP, "VCP3: read of %05" HWADDR_PRIx "\n", offset);
        return 0;
    }
    if (u) {
        offset = (offset & 0x1ff) / 4;
        switch (offset) {
        case VERSION:
            return VERSION_VCP3;
        case CHIP:
            return CHIP_H2;
        default:
            return u->regs[offset];
        }
    }
    offset = (offset & 0xff) / 4;
    return offset == CACHE_STATUS ? CACHE_IDLE : s->cache[channel][offset];
}

static void rcar_vcp3_write(void *opaque, hwaddr offset, uint64_t value,
                            unsigned size)
{
    RCarVCP3State *s = opaque;
    unsigned channel;
    RCarVCP3Unit *u;

    if (!rcar_vcp3_find(s, offset, &channel, &u)) {
        qemu_log_mask(LOG_UNIMP, "VCP3: write of %05" HWADDR_PRIx "\n", offset);
        return;
    }
    if (!u) {
        offset = (offset & 0xff) / 4;
        s->cache[channel][offset] =
            offset == CACHE_CONTROL ? value & ~CACHE_FLUSH : value;
        return;
    }
    offset = (offset & 0x1ff) / 4;
    if (offset == INT_STATUS) {
        u->regs[INT_STATUS] &= value;
    } else {
        u->regs[offset] = value;
        if (offset == START) {
            u->busy = false;
            if (value & 1) {
                rcar_vcp3_start(u);
            }
        }
    }
    rcar_vcp3_update_irq(u);
}

static const MemoryRegionOps rcar_vcp3_ops = {
    .read = rcar_vcp3_read,
    .write = rcar_vcp3_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid.min_access_size = 4,
    .valid.max_access_size = 4,
};

static void rcar_vcp3_reset_hold(Object *obj, ResetType type)
{
    RCarVCP3State *s = RCAR_VCP3(obj);
    int i;

    memset(s->cache, 0, sizeof(s->cache));
    for (i = 0; i < ARRAY_SIZE(s->unit); i++) {
        s->unit[i].busy = false;
        memset(s->unit[i].regs, 0, sizeof(s->unit[i].regs));
        rcar_vcp3_update_irq(&s->unit[i]);
    }
}

static void rcar_vcp3_realize(DeviceState *dev, Error **errp)
{
    RCarVCP3State *s = RCAR_VCP3(dev);
    int i;

    memory_region_init_io(&s->iomem, OBJECT(s), &rcar_vcp3_ops, s,
                          TYPE_RCAR_VCP3, RCAR_VCP3_SIZE);
    sysbus_init_mmio(SYS_BUS_DEVICE(dev), &s->iomem);
    for (i = 0; i < ARRAY_SIZE(s->unit); i++) {
        s->unit[i].vcp = s;
        s->unit[i].pixels = i & 1;
        sysbus_init_irq(SYS_BUS_DEVICE(dev), &s->unit[i].irq);
    }
}

static int rcar_vcp3_post_load(void *opaque, int version_id)
{
    RCarVCP3State *s = opaque;
    int i;

    /* What a job works on is in memory, so it can start again */
    for (i = 0; i < ARRAY_SIZE(s->unit); i++) {
        s->unit[i].generation++;
        if (s->unit[i].busy) {
            rcar_vcp3_start(&s->unit[i]);
        }
    }
    return 0;
}

static const VMStateDescription vmstate_rcar_vcp3_unit = {
    .name = "rcar-vcp3-unit",
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_BOOL(busy, RCarVCP3Unit),
        VMSTATE_UINT32_ARRAY(regs, RCarVCP3Unit, RCAR_VCP3_REGS),
        VMSTATE_END_OF_LIST()
    },
};

static const VMStateDescription vmstate_rcar_vcp3 = {
    .name = "rcar-vcp3",
    .version_id = 1,
    .minimum_version_id = 1,
    .post_load = rcar_vcp3_post_load,
    .fields = (const VMStateField[]) {
        VMSTATE_STRUCT_ARRAY(unit, RCarVCP3State, RCAR_VCP3_CHANNELS * 2, 1,
                             vmstate_rcar_vcp3_unit, RCarVCP3Unit),
        VMSTATE_UINT32_2DARRAY(cache, RCarVCP3State, RCAR_VCP3_CHANNELS,
                               0x90 / 4),
        VMSTATE_END_OF_LIST()
    },
};

static void rcar_vcp3_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    dc->realize = rcar_vcp3_realize;
    dc->vmsd = &vmstate_rcar_vcp3;
    dc->user_creatable = false;
    RESETTABLE_CLASS(klass)->phases.hold = rcar_vcp3_reset_hold;
}

static const TypeInfo rcar_vcp3_info = {
    .name = TYPE_RCAR_VCP3,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(RCarVCP3State),
    .class_init = rcar_vcp3_class_init,
};

static void rcar_vcp3_register_types(void)
{
    type_register_static(&rcar_vcp3_info);
}
type_init(rcar_vcp3_register_types)
