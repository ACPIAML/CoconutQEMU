/*
 * Renesas R-Car Gen2 video signal processor (VSP1)
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#ifndef HW_DISPLAY_RCAR_VSP1_H
#define HW_DISPLAY_RCAR_VSP1_H

#include "hw/core/sysbus.h"

#define TYPE_RCAR_VSP1 "rcar-vsp1"
OBJECT_DECLARE_SIMPLE_TYPE(RCarVSP1State, RCAR_VSP1)

#define RCAR_VSP1_SIZE  0x8000
#define RCAR_VSP1_REGS  (0x4000 / 4)
#define RCAR_VSP1_WPFS  4

struct RCarVSP1State {
    SysBusDevice parent_obj;

    MemoryRegion iomem;
    qemu_irq irq;
    bool busy[RCAR_VSP1_WPFS];
    unsigned generation[RCAR_VSP1_WPFS];    /* to ignore a stopped job */
    uint32_t regs[RCAR_VSP1_REGS];
};

#endif
