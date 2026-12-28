/*
 * Renesas R-Car Gen2 serial ports: SCIF, SCIFA, SCIFB and HSCIF
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#ifndef HW_CHAR_RCAR_SCIF_H
#define HW_CHAR_RCAR_SCIF_H

#include "hw/core/sysbus.h"
#include "chardev/char-fe.h"
#include "qemu/fifo8.h"

#define TYPE_RCAR_SCIF "rcar-scif"
OBJECT_DECLARE_SIMPLE_TYPE(RCarSCIFState, RCAR_SCIF)

typedef enum RCarSCIFKind {
    RCAR_SCIF_SCIF,
    RCAR_SCIF_SCIFA,
    RCAR_SCIF_SCIFB,
    RCAR_SCIF_HSCIF,
} RCarSCIFKind;

struct RCarSCIFState {
    SysBusDevice parent_obj;

    MemoryRegion iomem;
    CharFrontend chr;
    qemu_irq irq;
    qemu_irq drq_tx;
    qemu_irq drq_rx;

    uint8_t kind;
    bool always_receive;        /* also while the guest has not enabled it */
    uint16_t regs[0x100 / 2];
    Fifo8 rx;
};

#endif
