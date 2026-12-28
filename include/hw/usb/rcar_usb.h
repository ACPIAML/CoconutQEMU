/*
 * Renesas R-Car Gen2 USB 2.0 host (AHB-PCI bridge with OHCI and EHCI)
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#ifndef HW_USB_RCAR_USB_H
#define HW_USB_RCAR_USB_H

#include "hw/core/sysbus.h"
#include "hw/usb/hcd-ehci.h"
#include "hw/usb/hcd-ohci.h"

#define TYPE_RCAR_USB "rcar-usb"
OBJECT_DECLARE_SIMPLE_TYPE(RCarUSBState, RCAR_USB)

#define TYPE_RCAR_EHCI "rcar-ehci-usb"

struct RCarUSBState {
    SysBusDevice parent_obj;

    MemoryRegion iomem;         /* interrupt registers of the bridge */
    qemu_irq irq;
    EHCISysBusState ehci;
    OHCISysBusState ohci;

    uint32_t int_enable;
    uint32_t int_status;
};

#endif
