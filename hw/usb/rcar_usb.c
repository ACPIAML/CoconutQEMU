/*
 * Renesas R-Car Gen2 USB 2.0 host (AHB-PCI bridge with OHCI and EHCI)
 *
 * Each bridge has one port. Its windows are taken to map addresses one to
 * one, so only its interrupt registers are modelled; the others are left to
 * the register bank below.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "qemu/osdep.h"
#include "qapi/error.h"
#include "qemu/module.h"
#include "hw/core/irq.h"
#include "hw/usb/rcar_usb.h"
#include "migration/vmstate.h"

/* PCI interrupt registers, from offset 0x820 of the bridge */
#define INT_ENABLE  0x0
#define INT_STATUS  0x4
#define INT_SIZE    0x8

#define INT_OHCI    16          /* INTA */
#define INT_EHCI    17          /* INTB */
#define INT_LEVEL   (BIT(INT_OHCI) | BIT(INT_EHCI))

static void rcar_usb_update(RCarUSBState *s)
{
    qemu_set_irq(s->irq, !!(s->int_enable & s->int_status & INT_LEVEL));
}

static void rcar_usb_set_irq(void *opaque, int n, int level)
{
    RCarUSBState *s = opaque;

    s->int_status = deposit32(s->int_status, n, 1, !!level);
    rcar_usb_update(s);
}

static uint64_t rcar_usb_read(void *opaque, hwaddr offset, unsigned size)
{
    RCarUSBState *s = opaque;

    return offset == INT_ENABLE ? s->int_enable : s->int_status;
}

static void rcar_usb_write(void *opaque, hwaddr offset, uint64_t value,
                           unsigned size)
{
    RCarUSBState *s = opaque;

    /* The status bits follow the controllers */
    if (offset == INT_ENABLE) {
        s->int_enable = value;
        rcar_usb_update(s);
    }
}

static const MemoryRegionOps rcar_usb_ops = {
    .read = rcar_usb_read,
    .write = rcar_usb_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .impl.min_access_size = 4,
    .impl.max_access_size = 4,
};

static void rcar_usb_reset_hold(Object *obj, ResetType type)
{
    RCarUSBState *s = RCAR_USB(obj);

    s->int_enable = 0;
    s->int_status = 0;
}

static void rcar_usb_init(Object *obj)
{
    RCarUSBState *s = RCAR_USB(obj);

    object_initialize_child(obj, "ehci", &s->ehci, TYPE_RCAR_EHCI);
    object_initialize_child(obj, "ohci", &s->ohci, TYPE_SYSBUS_OHCI);
}

static void rcar_usb_realize(DeviceState *dev, Error **errp)
{
    RCarUSBState *s = RCAR_USB(dev);
    SysBusDevice *sbd = SYS_BUS_DEVICE(dev);
    SysBusDevice *ehci = SYS_BUS_DEVICE(&s->ehci);
    SysBusDevice *ohci = SYS_BUS_DEVICE(&s->ohci);

    qdev_init_gpio_in_named(dev, rcar_usb_set_irq, "int", INT_EHCI + 1);

    /* The EHCI hands the port to the OHCI for slower devices */
    object_property_set_bool(OBJECT(ehci), "companion-enable", true,
                             &error_abort);
    if (!sysbus_realize(ehci, errp)) {
        return;
    }
    object_property_set_str(OBJECT(ohci), "masterbus",
                            BUS(&s->ehci.ehci.bus)->name, &error_abort);
    object_property_set_uint(OBJECT(ohci), "num-ports", 1, &error_abort);
    if (!sysbus_realize(ohci, errp)) {
        return;
    }
    sysbus_connect_irq(ohci, 0, qdev_get_gpio_in_named(dev, "int", INT_OHCI));
    sysbus_connect_irq(ehci, 0, qdev_get_gpio_in_named(dev, "int", INT_EHCI));

    memory_region_init_io(&s->iomem, OBJECT(s), &rcar_usb_ops, s,
                          TYPE_RCAR_USB, INT_SIZE);
    sysbus_init_mmio(sbd, &s->iomem);
    sysbus_init_mmio(sbd, sysbus_mmio_get_region(ohci, 0));
    sysbus_init_mmio(sbd, sysbus_mmio_get_region(ehci, 0));
    sysbus_init_irq(sbd, &s->irq);
}

static const VMStateDescription vmstate_rcar_usb = {
    .name = TYPE_RCAR_USB,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32(int_enable, RCarUSBState),
        VMSTATE_UINT32(int_status, RCarUSBState),
        VMSTATE_END_OF_LIST()
    }
};

static void rcar_usb_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    dc->realize = rcar_usb_realize;
    dc->vmsd = &vmstate_rcar_usb;
    dc->user_creatable = false;
    RESETTABLE_CLASS(klass)->phases.hold = rcar_usb_reset_hold;
}

static void rcar_ehci_class_init(ObjectClass *klass, const void *data)
{
    SysBusEHCIClass *sec = SYS_BUS_EHCI_CLASS(klass);

    sec->capsbase = 0x0;
    sec->opregbase = 0x20;
    sec->portnr = 1;
}

static const TypeInfo rcar_usb_types[] = {
    {
        .name = TYPE_RCAR_USB,
        .parent = TYPE_SYS_BUS_DEVICE,
        .instance_size = sizeof(RCarUSBState),
        .instance_init = rcar_usb_init,
        .class_init = rcar_usb_class_init,
    }, {
        .name = TYPE_RCAR_EHCI,
        .parent = TYPE_SYS_BUS_EHCI,
        .class_init = rcar_ehci_class_init,
    },
};

DEFINE_TYPES(rcar_usb_types)
