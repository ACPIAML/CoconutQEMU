/*
 * Renesas R-Car Gen2 Serial ATA interface
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#ifndef HW_IDE_RCAR_SATA_H
#define HW_IDE_RCAR_SATA_H

#include "hw/core/sysbus.h"
#include "hw/ide/ide-bus.h"

#define TYPE_RCAR_SATA "rcar-sata"
OBJECT_DECLARE_SIMPLE_TYPE(RCarSATAState, RCAR_SATA)

#define RCAR_SATA_SIZE  0x2000

struct RCarSATAState {
    SysBusDevice parent_obj;

    MemoryRegion iomem;
    qemu_irq irq;
    IDEBus bus;

    /* DMA */
    IDEDMA dma;
    BlockCompletionFunc *dma_cb;
    uint32_t dma_waiting;       /* for saving: the command, or -1 */
    uint32_t desc_addr;         /* next descriptor */
    uint32_t desc_count;
    bool desc_last;

    bool intrq;                 /* interrupt request of the drive */
    uint32_t status;
    uint32_t intstat;
    uint32_t regs[RCAR_SATA_SIZE / 4];
};

#endif
