/*
 * Renesas R-Car Gen2 fine display processor (FDP1)
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#ifndef HW_DISPLAY_RCAR_FDP1_H
#define HW_DISPLAY_RCAR_FDP1_H

#include "hw/core/sysbus.h"

#define TYPE_RCAR_FDP1 "rcar-fdp1"
OBJECT_DECLARE_SIMPLE_TYPE(RCarFDP1State, RCAR_FDP1)

#define RCAR_FDP1_SIZE  0x2400
#define RCAR_FDP1_REGS  (0x200 / 4)

struct RCarFDP1State {
    SysBusDevice parent_obj;

    MemoryRegion iomem;
    qemu_irq irq;
    bool busy;
    unsigned generation;        /* to ignore the result of a stopped job */
    uint32_t regs[RCAR_FDP1_REGS];
};

#endif
