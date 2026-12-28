/*
 * Renesas R-Car Gen2 QSPI controller
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#ifndef HW_SSI_RCAR_QSPI_H
#define HW_SSI_RCAR_QSPI_H

#include "hw/core/sysbus.h"
#include "hw/ssi/ssi.h"
#include "qemu/fifo8.h"

#define TYPE_RCAR_QSPI "rcar-qspi"
OBJECT_DECLARE_SIMPLE_TYPE(RCarQSPIState, RCAR_QSPI)

struct RCarQSPIState {
    SysBusDevice parent_obj;

    MemoryRegion iomem;
    SSIBus *bus;
    qemu_irq irq;
    qemu_irq cs;
    qemu_irq drq_rx;
    qemu_irq drq_tx;

    uint8_t regs[0x40];
    Fifo8 rx;
    uint8_t seq;        /* current SPCMD */
    uint32_t count;     /* units transferred for the current SPCMD */
    bool done;          /* the whole sequence has completed */
};

#endif
