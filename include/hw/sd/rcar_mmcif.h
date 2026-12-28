/*
 * Renesas R-Car Gen2 / SH-Mobile MMC interface (MMCIF)
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#ifndef HW_SD_RCAR_MMCIF_H
#define HW_SD_RCAR_MMCIF_H

#include "hw/core/sysbus.h"
#include "hw/sd/sd.h"

#define TYPE_RCAR_MMCIF "rcar-mmcif"
OBJECT_DECLARE_SIMPLE_TYPE(RCarMMCIFState, RCAR_MMCIF)

struct RCarMMCIFState {
    SysBusDevice parent_obj;

    MemoryRegion iomem;
    SDBus sdbus;
    qemu_irq irq;
    qemu_irq drq_tx;
    qemu_irq drq_rx;

    uint32_t regs[0x80 / 4];
    uint8_t buf[0x10000];
    uint32_t len;           /* block size of the current transfer */
    uint32_t pos;
    uint32_t blocks;        /* blocks left, 0 when no transfer is active */
    bool write;
};

#endif
