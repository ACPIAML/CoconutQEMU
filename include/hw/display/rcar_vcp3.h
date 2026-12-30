/*
 * Renesas R-Car H2 video codec processor (VCP3)
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#ifndef HW_DISPLAY_RCAR_VCP3_H
#define HW_DISPLAY_RCAR_VCP3_H

#include "hw/core/sysbus.h"

#define TYPE_RCAR_VCP3 "rcar-vcp3"
OBJECT_DECLARE_SIMPLE_TYPE(RCarVCP3State, RCAR_VCP3)

#define RCAR_VCP3_CHANNELS  2
#define RCAR_VCP3_SIZE      0x20000
#define RCAR_VCP3_REGS      (0x200 / 4)

typedef struct RCarVCP3Unit {
    RCarVCP3State *vcp;
    qemu_irq irq;
    bool pixels;                /* the second stage, which makes pictures */
    bool busy;
    unsigned generation;        /* to ignore the result of a stopped job */
    uint32_t regs[RCAR_VCP3_REGS];
} RCarVCP3Unit;

struct RCarVCP3State {
    SysBusDevice parent_obj;

    MemoryRegion iomem;
    /* For each channel, entropy decoding and then reconstruction */
    RCarVCP3Unit unit[RCAR_VCP3_CHANNELS * 2];
    uint32_t cache[RCAR_VCP3_CHANNELS][0x90 / 4];
};

#endif
