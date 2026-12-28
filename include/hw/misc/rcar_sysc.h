/*
 * R-Car H2 system controller (SYSC): power domain control
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#ifndef HW_MISC_RCAR_SYSC_H
#define HW_MISC_RCAR_SYSC_H

#include "hw/core/sysbus.h"

#define TYPE_RCAR_SYSC "rcar-sysc"
OBJECT_DECLARE_SIMPLE_TYPE(RCarSYSCState, RCAR_SYSC)

#define RCAR_SYSC_SIZE  0x200

struct RCarSYSCState {
    SysBusDevice parent_obj;

    MemoryRegion iomem;

    uint32_t isr;
    uint32_t ier;
    uint32_t imr;
    uint32_t powered;       /* one bit per domain */
};

#endif
