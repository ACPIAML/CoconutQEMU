/*
 * Volvo SPA+ IHU: the maker's debug board
 *
 * A board on the external bus that production units do not have. With it, the
 * debugger that Windows CE starts for a crashed program takes commands on the
 * debug serial port. The kernel of production releases leaves the receiver of
 * that port off, so its input is passed on regardless while the board is
 * connected. The bootloader reads its switches and button, and shows
 * its progress on the 7-segment display.
 *
 * It also has a USB device controller (EPSON S1R72V17) for downloads and for
 * kernel debugging over KITL. That one is not emulated: it only has its
 * registers, and looks as if no cable is connected.
 *
 * The board can be connected and used at any time, with these properties of
 * the object /machine/debug-board: connected, switches, force-button. The
 * property segments is what the display shows, and found tells whether the
 * guest has looked for the board and got an answer since the last reset.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "qemu/osdep.h"
#include "qapi/error.h"
#include "qapi/qapi-type-infos-common.h"
#include "qapi/visitor.h"
#include "qemu/module.h"
#include "hw/arm/volvo_ihu.h"
#include "hw/char/rcar_scif.h"
#include "hw/core/qdev-properties.h"
#include "hw/core/sysbus.h"
#include "migration/vmstate.h"

#define DEBUG_SIZE          0x400

/* USB controller */
#define USB_INT_STATUS      0x000   /* 8 registers */
#define   USB_FINISHED_PM   0x01
#define USB_WAKEUP_TIME     0x014   /* tells older boards from an empty bus */
#define USB_EP_INT_STATUS   0x0b0   /* 16 registers */

#define DEBUG_SEGMENTS      0x202   /* 0: lit */
#define DEBUG_SWITCHES      0x210   /* 0: on */
#define DEBUG_KEYS          0x220   /* 1: pressed */
#define   KEY_FORCE         0x08
#define DEBUG_KEY_SELECT    0x222   /* 0: selected */
#define DEBUG_ID            0x232
#define   ID_NEW_BOARD      0xa5

OBJECT_DECLARE_SIMPLE_TYPE(IHUDebugState, IHU_DEBUG)

struct IHUDebugState {
    SysBusDevice parent_obj;

    MemoryRegion iomem;
    RCarSCIFState *serial;
    uint8_t mem[DEBUG_SIZE];
    bool found;

    /* Set by the user */
    bool connected;
    bool force_button;
    uint8_t switches;
};

static uint8_t ihu_debug_read_byte(IHUDebugState *s, hwaddr offset)
{
    switch (offset) {
    case USB_INT_STATUS:
        return USB_FINISHED_PM;
    case USB_INT_STATUS + 1 ... USB_INT_STATUS + 7:
    case USB_EP_INT_STATUS ... USB_EP_INT_STATUS + 15:
        return 0;
    case USB_WAKEUP_TIME:
        s->found |= s->mem[offset] != 0;
        break;
    case DEBUG_SWITCHES:
        return ~s->switches;
    case DEBUG_KEYS:
        return s->force_button && !(s->mem[DEBUG_KEY_SELECT] & KEY_FORCE) ?
               KEY_FORCE : 0;
    case DEBUG_ID:
        return ID_NEW_BOARD;
    }
    return s->mem[offset];
}

static uint64_t ihu_debug_read(void *opaque, hwaddr offset, unsigned size)
{
    IHUDebugState *s = opaque;

    return s->connected ? ihu_debug_read_byte(s, offset) : 0;
}

static void ihu_debug_write(void *opaque, hwaddr offset, uint64_t value,
                            unsigned size)
{
    IHUDebugState *s = opaque;

    if (s->connected) {
        s->mem[offset] = value;
    }
}

static const MemoryRegionOps ihu_debug_ops = {
    .read = ihu_debug_read,
    .write = ihu_debug_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid.min_access_size = 1,
    .valid.max_access_size = 4,
    .impl.min_access_size = 1,
    .impl.max_access_size = 1,
};

static void ihu_debug_clear(IHUDebugState *s)
{
    memset(s->mem, 0, sizeof(s->mem));
    s->mem[DEBUG_SEGMENTS] = 0xff;
    s->mem[DEBUG_KEY_SELECT] = 0x0f;
    s->found = false;
}

static void ihu_debug_reset_hold(Object *obj, ResetType type)
{
    ihu_debug_clear(IHU_DEBUG(obj));
}

static bool ihu_debug_get_connected(Object *obj, Error **errp)
{
    return IHU_DEBUG(obj)->connected;
}

static void ihu_debug_set_connected(Object *obj, bool value, Error **errp)
{
    IHUDebugState *s = IHU_DEBUG(obj);

    if (value != s->connected) {
        s->connected = value;
        ihu_debug_clear(s);
        if (s->serial) {
            s->serial->always_receive = value;
        }
    }
}

static bool ihu_debug_get_force_button(Object *obj, Error **errp)
{
    return IHU_DEBUG(obj)->force_button;
}

static void ihu_debug_set_force_button(Object *obj, bool value, Error **errp)
{
    IHU_DEBUG(obj)->force_button = value;
}

static bool ihu_debug_get_found(Object *obj, Error **errp)
{
    IHUDebugState *s = IHU_DEBUG(obj);

    return s->connected && s->found;
}

static void ihu_debug_get_segments(Object *obj, Visitor *v, const char *name,
                                   void *opaque, Error **errp)
{
    IHUDebugState *s = IHU_DEBUG(obj);
    uint8_t value = s->connected ? ~s->mem[DEBUG_SEGMENTS] : 0;

    visit_type_uint8(v, name, &value, errp);
}

static void ihu_debug_realize(DeviceState *dev, Error **errp)
{
    IHUDebugState *s = IHU_DEBUG(dev);

    if (s->serial) {
        s->serial->always_receive = s->connected;
    }
}

static const Property ihu_debug_properties[] = {
    DEFINE_PROP_LINK("serial", IHUDebugState, serial, TYPE_RCAR_SCIF,
                     RCarSCIFState *),
};

static void ihu_debug_init(Object *obj)
{
    IHUDebugState *s = IHU_DEBUG(obj);

    memory_region_init_io(&s->iomem, obj, &ihu_debug_ops, s, TYPE_IHU_DEBUG,
                          DEBUG_SIZE);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->iomem);
    object_property_add_uint8_ptr(obj, "switches", &s->switches,
                                  OBJ_PROP_FLAG_READWRITE);
}

/* What the user has set is not part of a snapshot */
static const VMStateDescription vmstate_ihu_debug = {
    .name = "ihu-debug",
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_BUFFER(mem, IHUDebugState),
        VMSTATE_BOOL(found, IHUDebugState),
        VMSTATE_END_OF_LIST()
    },
};

static void ihu_debug_class_init(ObjectClass *klass, const void *data)
{
    ResettableClass *rc = RESETTABLE_CLASS(klass);

    DEVICE_CLASS(klass)->realize = ihu_debug_realize;
    DEVICE_CLASS(klass)->vmsd = &vmstate_ihu_debug;
    device_class_set_props(DEVICE_CLASS(klass), ihu_debug_properties);
    rc->phases.hold = ihu_debug_reset_hold;
    object_class_property_add_bool(klass, "connected", ihu_debug_get_connected,
                                   ihu_debug_set_connected);
    object_class_property_add_bool(klass, "force-button",
                                   ihu_debug_get_force_button,
                                   ihu_debug_set_force_button);
    object_class_property_add_bool(klass, "found", ihu_debug_get_found, NULL);
    object_class_property_add(klass, "segments", "uint8",
                              &uint8_type_info, ihu_debug_get_segments, NULL,
                              NULL, NULL);
}

static const TypeInfo ihu_debug_info = {
    .name = TYPE_IHU_DEBUG,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(IHUDebugState),
    .instance_init = ihu_debug_init,
    .class_init = ihu_debug_class_init,
};

static void ihu_debug_register_types(void)
{
    type_register_static(&ihu_debug_info);
}
type_init(ihu_debug_register_types)
