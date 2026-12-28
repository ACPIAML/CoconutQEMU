/*
 * R-Car H2 Cortex-A15 power and reset control (parts of APMU and RST)
 *
 * A secondary core starts at the address in CA15BAR once it is powered up
 * through WUPCR and its reset is released in CA15RESCNT. Powering cores down
 * is not modelled.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "hw/core/qdev-properties.h"
#include "hw/misc/rcar_cpuctl.h"
#include "target/arm/arm-powerctl.h"
#include "migration/vmstate.h"

/* APMU */
#define WUPCR       (0x10 / 4)      /* bit n: power up core n, self-clearing */
#define PSTR        (0x40 / 4)      /* 4 bits per core: 0 running, 3 off */

/* RST */
#define CA15BAR     (0x10 / 4)      /* boot address >> 8, bit 4 enables it */
#define   CA15BAR_ENABLE    0x10
#define CA15RESCNT  (0x40 / 4)      /* bit 3 - n: hold core n in reset */

static void rcar_cpuctl_start(RCarCPUCtlState *s)
{
    uint32_t bar = s->rst_regs[CA15BAR];
    uint32_t entry = bar & CA15BAR_ENABLE ? (bar & 0xfffffc) << 8 : 0;
    int n;

    for (n = 1; n < s->num_cpus; n++) {
        if ((s->started & (1u << n)) || !(s->powered & (1u << n)) ||
            (s->rst_regs[CA15RESCNT] & (1u << (3 - n)))) {
            continue;
        }
        qemu_log_mask(LOG_UNIMP, "rcar: starting core %d at %08x\n", n, entry);
        if (arm_set_cpu_on(n, entry & ~0xffu, 0, 3, false) ==
            QEMU_ARM_POWERCTL_RET_SUCCESS) {
            s->started |= 1u << n;
        }
    }
}

static uint64_t rcar_cpuctl_apmu_read(void *opaque, hwaddr offset,
                                      unsigned size)
{
    RCarCPUCtlState *s = opaque;
    uint32_t value = 0;
    int n;

    switch (offset / 4) {
    case WUPCR:
        return 0;
    case PSTR:
        for (n = 0; n < s->num_cpus; n++) {
            if (!(s->powered & (1u << n))) {
                value |= 3u << (n * 4);
            }
        }
        return value;
    default:
        return s->apmu_regs[offset / 4];
    }
}

static void rcar_cpuctl_apmu_write(void *opaque, hwaddr offset,
                                   uint64_t value, unsigned size)
{
    RCarCPUCtlState *s = opaque;

    s->apmu_regs[offset / 4] = value;
    if (offset / 4 == WUPCR) {
        s->powered |= value & 0xf;
        rcar_cpuctl_start(s);
    }
}

static uint64_t rcar_cpuctl_rst_read(void *opaque, hwaddr offset,
                                     unsigned size)
{
    RCarCPUCtlState *s = opaque;

    return s->rst_regs[offset / 4];
}

static void rcar_cpuctl_rst_write(void *opaque, hwaddr offset,
                                  uint64_t value, unsigned size)
{
    RCarCPUCtlState *s = opaque;

    if (offset / 4 == CA15RESCNT) {
        /* Writes need a key in the upper half */
        if (value >> 16 != 0xa5a5) {
            return;
        }
        value &= 0xffff;
    }
    s->rst_regs[offset / 4] = value;
    rcar_cpuctl_start(s);
}

static const MemoryRegionOps rcar_cpuctl_apmu_ops = {
    .read = rcar_cpuctl_apmu_read,
    .write = rcar_cpuctl_apmu_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid.min_access_size = 4,
    .valid.max_access_size = 4,
};

static const MemoryRegionOps rcar_cpuctl_rst_ops = {
    .read = rcar_cpuctl_rst_read,
    .write = rcar_cpuctl_rst_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid.min_access_size = 4,
    .valid.max_access_size = 4,
};

static void rcar_cpuctl_reset_hold(Object *obj, ResetType type)
{
    RCarCPUCtlState *s = RCAR_CPUCTL(obj);

    memset(s->apmu_regs, 0, sizeof(s->apmu_regs));
    memset(s->rst_regs, 0, sizeof(s->rst_regs));
    s->rst_regs[CA15RESCNT] = 0x7;
    s->powered = 1;
    s->started = 1;
}

static void rcar_cpuctl_realize(DeviceState *dev, Error **errp)
{
    RCarCPUCtlState *s = RCAR_CPUCTL(dev);

    memory_region_init_io(&s->apmu, OBJECT(s), &rcar_cpuctl_apmu_ops, s,
                          "rcar-apmu", RCAR_CPUCTL_APMU_SIZE);
    memory_region_init_io(&s->rst, OBJECT(s), &rcar_cpuctl_rst_ops, s,
                          "rcar-rst", RCAR_CPUCTL_RST_SIZE);
    sysbus_init_mmio(SYS_BUS_DEVICE(dev), &s->apmu);
    sysbus_init_mmio(SYS_BUS_DEVICE(dev), &s->rst);
}

static const Property rcar_cpuctl_properties[] = {
    DEFINE_PROP_UINT32("num-cpus", RCarCPUCtlState, num_cpus, 1),
};

static const VMStateDescription vmstate_rcar_cpuctl = {
    .name = "rcar-cpuctl",
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32_ARRAY(apmu_regs, RCarCPUCtlState,
                             RCAR_CPUCTL_APMU_SIZE / 4),
        VMSTATE_UINT32_ARRAY(rst_regs, RCarCPUCtlState,
                             RCAR_CPUCTL_RST_SIZE / 4),
        VMSTATE_UINT32(powered, RCarCPUCtlState),
        VMSTATE_UINT32(started, RCarCPUCtlState),
        VMSTATE_END_OF_LIST()
    },
};

static void rcar_cpuctl_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    dc->realize = rcar_cpuctl_realize;
    dc->vmsd = &vmstate_rcar_cpuctl;
    dc->user_creatable = false;
    RESETTABLE_CLASS(klass)->phases.hold = rcar_cpuctl_reset_hold;
    device_class_set_props(dc, rcar_cpuctl_properties);
}

static const TypeInfo rcar_cpuctl_info = {
    .name = TYPE_RCAR_CPUCTL,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(RCarCPUCtlState),
    .class_init = rcar_cpuctl_class_init,
};

static void rcar_cpuctl_register_types(void)
{
    type_register_static(&rcar_cpuctl_info);
}
type_init(rcar_cpuctl_register_types)
