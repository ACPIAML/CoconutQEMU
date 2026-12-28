/*
 * R-Car H2 system controller (SYSC): power domain control
 *
 * Requests to switch a domain complete at once. The domains themselves are
 * not affected, and the CPU core domains always read as powered, since the
 * cores are controlled through the APMU. The interrupt is not connected.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "hw/misc/rcar_sysc.h"
#include "migration/vmstate.h"

#define SYSCSR      0x00
#define   SYSCSR_READY  0x3     /* accepts power-on and power-off requests */
#define SYSCISR     0x04
#define SYSCISCR    0x08
#define SYSCIER     0x0c
#define SYSCIMR     0x10

/* Each domain has a block of registers from here on */
#define DOMAIN_BASE 0x40
#define DOMAIN_SIZE 0x40
#define PWRSR       0x00
#define   PWRSR_OFF     0x01
#define   PWRSR_ON      0x10
#define PWROFFCR    0x04
#define PWRONCR     0x0c

/* Interrupt status bit of each domain, or -1 for groups of CPU cores */
static const struct {
    const char *name;
    int isr_bit;
    bool on_at_reset;
} rcar_sysc_domains[] = {
    { "ca15-cpu", -1, true },
    { "sh4a", 16, true },
    { "rgx", 20, false },
    { "ca7-scu", 21, true },
    { "imp", 24, false },
    { "ca15-scu", 12, true },
    { "ca7-cpu", -1, true },
};

static uint64_t rcar_sysc_read(void *opaque, hwaddr offset, unsigned size)
{
    RCarSYSCState *s = opaque;
    unsigned int n;

    switch (offset) {
    case SYSCSR:
        return SYSCSR_READY;
    case SYSCISR:
        return s->isr;
    case SYSCIER:
        return s->ier;
    case SYSCIMR:
        return s->imr;
    }

    if (offset >= DOMAIN_BASE) {
        n = (offset - DOMAIN_BASE) / DOMAIN_SIZE;
        if (n < ARRAY_SIZE(rcar_sysc_domains) &&
            offset % DOMAIN_SIZE == PWRSR) {
            return s->powered & (1u << n) ? PWRSR_ON : PWRSR_OFF;
        }
    }
    /* This includes the request and error registers, which read as 0 */
    return 0;
}

static void rcar_sysc_switch(RCarSYSCState *s, unsigned int n, bool on)
{
    if (n >= ARRAY_SIZE(rcar_sysc_domains) ||
        rcar_sysc_domains[n].isr_bit < 0) {
        qemu_log_mask(LOG_UNIMP, "rcar-sysc: cannot switch domain %u\n", n);
        return;
    }
    qemu_log_mask(LOG_UNIMP, "rcar-sysc: %s %s\n", rcar_sysc_domains[n].name,
                  on ? "on" : "off");
    s->powered = deposit32(s->powered, n, 1, on);
    s->isr |= 1u << rcar_sysc_domains[n].isr_bit;
}

static void rcar_sysc_write(void *opaque, hwaddr offset, uint64_t value,
                            unsigned size)
{
    RCarSYSCState *s = opaque;
    unsigned int n;

    switch (offset) {
    case SYSCISCR:
        s->isr &= ~value;
        return;
    case SYSCIER:
        s->ier = value;
        return;
    case SYSCIMR:
        s->imr = value;
        return;
    }

    if (offset >= DOMAIN_BASE && (value & 1)) {
        n = (offset - DOMAIN_BASE) / DOMAIN_SIZE;
        switch (offset % DOMAIN_SIZE) {
        case PWROFFCR:
            rcar_sysc_switch(s, n, false);
            break;
        case PWRONCR:
            rcar_sysc_switch(s, n, true);
            break;
        }
    }
}

static const MemoryRegionOps rcar_sysc_ops = {
    .read = rcar_sysc_read,
    .write = rcar_sysc_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid.min_access_size = 4,
    .valid.max_access_size = 4,
};

static void rcar_sysc_reset_hold(Object *obj, ResetType type)
{
    RCarSYSCState *s = RCAR_SYSC(obj);
    unsigned int n;

    s->isr = 0;
    s->ier = 0;
    s->imr = 0;
    s->powered = 0;
    for (n = 0; n < ARRAY_SIZE(rcar_sysc_domains); n++) {
        s->powered |= (uint32_t)rcar_sysc_domains[n].on_at_reset << n;
    }
}

static void rcar_sysc_init(Object *obj)
{
    RCarSYSCState *s = RCAR_SYSC(obj);

    memory_region_init_io(&s->iomem, obj, &rcar_sysc_ops, s, TYPE_RCAR_SYSC,
                          RCAR_SYSC_SIZE);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->iomem);
}

static const VMStateDescription vmstate_rcar_sysc = {
    .name = "rcar-sysc",
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32(isr, RCarSYSCState),
        VMSTATE_UINT32(ier, RCarSYSCState),
        VMSTATE_UINT32(imr, RCarSYSCState),
        VMSTATE_UINT32(powered, RCarSYSCState),
        VMSTATE_END_OF_LIST()
    },
};

static void rcar_sysc_class_init(ObjectClass *klass, const void *data)
{
    DEVICE_CLASS(klass)->vmsd = &vmstate_rcar_sysc;
    DEVICE_CLASS(klass)->user_creatable = false;
    RESETTABLE_CLASS(klass)->phases.hold = rcar_sysc_reset_hold;
}

static const TypeInfo rcar_sysc_info = {
    .name = TYPE_RCAR_SYSC,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(RCarSYSCState),
    .instance_init = rcar_sysc_init,
    .class_init = rcar_sysc_class_init,
};

static void rcar_sysc_register_types(void)
{
    type_register_static(&rcar_sysc_info);
}
type_init(rcar_sysc_register_types)
