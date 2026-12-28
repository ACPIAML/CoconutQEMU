/*
 * Renesas R-Car Gen2 2D graphics engine (2DG)
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#ifndef HW_DISPLAY_RCAR_2DG_H
#define HW_DISPLAY_RCAR_2DG_H

#include "hw/core/sysbus.h"

#define TYPE_RCAR_2DG "rcar-2dg"
OBJECT_DECLARE_SIMPLE_TYPE(RCar2DGState, RCAR_2DG)

#define RCAR_2DG_SIZE   0x1000

struct RCar2DGState {
    SysBusDevice parent_obj;

    MemoryRegion iomem;
    qemu_irq irq;
    QEMUBH *bh;
    uint32_t regs[RCAR_2DG_SIZE / 4];
};

#endif
