/*
 * Catch-all register bank for unmodelled R-Car peripherals
 *
 * Registers read back what was last written, apart from a table of status
 * bits that firmware waits for. Every access is logged with -d unimp, and
 * repeats of the same access are collapsed.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "hw/core/qdev-properties.h"
#include "hw/misc/rcar_regbank.h"
#include "migration/vmstate.h"

static void rcar_regbank_log(RCarRegbankState *s, hwaddr addr, uint64_t value,
                             unsigned size, bool write)
{
    const RCarRegName *n;
    const char *name = "unknown";
    hwaddr base = addr & ~0xffffULL;

    if (!qemu_loglevel_mask(LOG_UNIMP)) {
        return;
    }
    if (addr == s->last_addr && value == s->last_value &&
        write == s->last_write) {
        s->repeats++;
        return;
    }
    if (s->repeats) {
        qemu_log("rcar: last access repeated %u times\n", s->repeats);
    }
    s->repeats = 0;
    s->last_addr = addr;
    s->last_value = value;
    s->last_write = write;

    for (n = s->names; n && n->name; n++) {
        if (addr >= n->base && addr - n->base < n->size) {
            name = n->name;
            base = n->base;
            break;
        }
    }
    qemu_log("rcar: %s%u %08" HWADDR_PRIx " %s %0*" PRIx64 " (%s+0x%"
             HWADDR_PRIx ")\n", write ? "W" : "R", size * 8, addr,
             write ? "<-" : "->", size * 2, value, name, addr - base);
}

static uint32_t rcar_regbank_get(RCarRegbankState *s, hwaddr word)
{
    return GPOINTER_TO_UINT(g_hash_table_lookup(s->regs,
                                                GUINT_TO_POINTER(word)));
}

void rcar_regbank_set_bit(RCarRegbankState *s, hwaddr addr, int bit,
                          bool level)
{
    uint32_t value = deposit32(rcar_regbank_get(s, addr), bit, 1, level);

    g_hash_table_insert(s->regs, GUINT_TO_POINTER(addr),
                        GUINT_TO_POINTER(value));
}

static uint64_t rcar_regbank_read(void *opaque, hwaddr offset, unsigned size)
{
    RCarRegbankState *s = opaque;
    hwaddr addr = s->base + offset;
    hwaddr word = addr & ~3ULL;
    uint32_t value = rcar_regbank_get(s, word);
    const RCarRegFixup *f;

    for (f = s->fixups; f && f->addr; f++) {
        if (f->addr == word) {
            if (f->source) {
                value = rcar_regbank_get(s, f->source);
            }
            value = (value & ~f->clear) | f->set;
        }
    }
    value = extract32(value, (addr & 3) * 8, size * 8);
    rcar_regbank_log(s, addr, value, size, false);
    return value;
}

static void rcar_regbank_write(void *opaque, hwaddr offset, uint64_t value,
                               unsigned size)
{
    RCarRegbankState *s = opaque;
    hwaddr addr = s->base + offset;
    hwaddr word = addr & ~3ULL;
    uint32_t old = rcar_regbank_get(s, word);

    rcar_regbank_log(s, addr, value, size, true);
    old = deposit32(old, (addr & 3) * 8, size * 8, value);
    g_hash_table_insert(s->regs, GUINT_TO_POINTER(word), GUINT_TO_POINTER(old));
    if (s->watch && word == s->watch_addr && !s->watch_done) {
        s->watch_done = true;
        s->watch();
    }
}

static const MemoryRegionOps rcar_regbank_ops = {
    .read = rcar_regbank_read,
    .write = rcar_regbank_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid.min_access_size = 1,
    .valid.max_access_size = 4,
    .impl.min_access_size = 1,
    .impl.max_access_size = 4,
};

static void rcar_regbank_reset_hold(Object *obj, ResetType type)
{
    RCarRegbankState *s = RCAR_REGBANK(obj);

    g_hash_table_remove_all(s->regs);
    s->last_addr = HWADDR_MAX;
    s->repeats = 0;
    s->watch_done = false;
}

static void rcar_regbank_init(Object *obj)
{
    RCAR_REGBANK(obj)->regs = g_hash_table_new(NULL, NULL);
}

static void rcar_regbank_finalize(Object *obj)
{
    g_hash_table_destroy(RCAR_REGBANK(obj)->regs);
}

static void rcar_regbank_realize(DeviceState *dev, Error **errp)
{
    RCarRegbankState *s = RCAR_REGBANK(dev);

    memory_region_init_io(&s->iomem, OBJECT(s), &rcar_regbank_ops, s,
                          TYPE_RCAR_REGBANK, s->size);
    sysbus_init_mmio(SYS_BUS_DEVICE(dev), &s->iomem);
}

static const Property rcar_regbank_properties[] = {
    DEFINE_PROP_UINT64("base", RCarRegbankState, base, 0),
    DEFINE_PROP_UINT64("size", RCarRegbankState, size, 0x1000),
};

static int rcar_regbank_pre_save(void *opaque)
{
    RCarRegbankState *s = opaque;
    GHashTableIter it;
    gpointer addr, value;
    uint32_t n = 0;

    s->num_saved = g_hash_table_size(s->regs) * 2;
    s->saved = g_new(uint32_t, s->num_saved);
    g_hash_table_iter_init(&it, s->regs);
    while (g_hash_table_iter_next(&it, &addr, &value)) {
        s->saved[n++] = GPOINTER_TO_UINT(addr);
        s->saved[n++] = GPOINTER_TO_UINT(value);
    }
    return 0;
}

static void rcar_regbank_post_save(void *opaque)
{
    RCarRegbankState *s = opaque;

    g_clear_pointer(&s->saved, g_free);
}

static int rcar_regbank_post_load(void *opaque, int version_id)
{
    RCarRegbankState *s = opaque;
    uint32_t n;

    g_hash_table_remove_all(s->regs);
    for (n = 0; n + 1 < s->num_saved; n += 2) {
        g_hash_table_insert(s->regs, GUINT_TO_POINTER(s->saved[n]),
                            GUINT_TO_POINTER(s->saved[n + 1]));
    }
    g_clear_pointer(&s->saved, g_free);
    return 0;
}

static const VMStateDescription vmstate_rcar_regbank = {
    .name = "rcar-regbank",
    .version_id = 1,
    .minimum_version_id = 1,
    .pre_save = rcar_regbank_pre_save,
    .post_save = rcar_regbank_post_save,
    .post_load = rcar_regbank_post_load,
    .fields = (const VMStateField[]) {
        VMSTATE_BOOL(watch_done, RCarRegbankState),
        VMSTATE_UINT32(num_saved, RCarRegbankState),
        VMSTATE_VARRAY_UINT32_ALLOC(saved, RCarRegbankState, num_saved, 1,
                                    vmstate_info_uint32, uint32_t),
        VMSTATE_END_OF_LIST()
    },
};

static void rcar_regbank_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    dc->realize = rcar_regbank_realize;
    dc->vmsd = &vmstate_rcar_regbank;
    dc->user_creatable = false;
    RESETTABLE_CLASS(klass)->phases.hold = rcar_regbank_reset_hold;
    device_class_set_props(dc, rcar_regbank_properties);
}

static const TypeInfo rcar_regbank_info = {
    .name = TYPE_RCAR_REGBANK,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(RCarRegbankState),
    .instance_init = rcar_regbank_init,
    .instance_finalize = rcar_regbank_finalize,
    .class_init = rcar_regbank_class_init,
};

static void rcar_regbank_register_types(void)
{
    type_register_static(&rcar_regbank_info);
}
type_init(rcar_regbank_register_types)
