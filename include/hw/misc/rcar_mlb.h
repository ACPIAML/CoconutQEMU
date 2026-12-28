/*
 * R-Car H2 MediaLB (DIM2) interface
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#ifndef HW_MISC_RCAR_MLB_H
#define HW_MISC_RCAR_MLB_H

#include "hw/core/sysbus.h"

#define TYPE_RCAR_MLB "rcar-mlb"
OBJECT_DECLARE_SIMPLE_TYPE(RCarMLBState, RCAR_MLB)

#define RCAR_MLB_SIZE       0x400
#define RCAR_MLB_CTR_ROWS   256
#define RCAR_MLB_DBR_SIZE   0x4000

struct RCarMLBState {
    SysBusDevice parent_obj;

    MemoryRegion iomem;

    uint32_t regs[RCAR_MLB_SIZE / 4];
    uint32_t ctr[RCAR_MLB_CTR_ROWS][4];     /* channel table */
    uint8_t dbr[RCAR_MLB_DBR_SIZE];         /* data buffer */
};

#endif
