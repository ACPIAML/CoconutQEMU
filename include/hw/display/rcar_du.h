/*
 * Renesas R-Car Gen2 display unit (DU)
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#ifndef HW_DISPLAY_RCAR_DU_H
#define HW_DISPLAY_RCAR_DU_H

#include "hw/core/sysbus.h"
#include "hw/display/rcar_vin.h"
#include "ui/console.h"

#define TYPE_RCAR_DU "rcar-du"
OBJECT_DECLARE_SIMPLE_TYPE(RCarDUState, RCAR_DU)

#define RCAR_DU_SIZE        0x40000
#define RCAR_DU_CHANNELS    2

typedef struct RCarDUChannel {
    RCarDUState *du;
    uint32_t *regs;
    QemuConsole *con;
    QEMUTimer *vblank;
    qemu_irq irq;
    uint32_t index;

    /* What the picture was last made from */
    bool redraw;
    GByteArray *shown;
    GByteArray *latest;
} RCarDUChannel;

struct RCarDUState {
    SysBusDevice parent_obj;

    MemoryRegion iomem;
    uint32_t regs[RCAR_DU_SIZE / 4];
    RCarDUChannel ch[RCAR_DU_CHANNELS];
    RCarVINState *vin;          /* planes can follow what it captures */
};

#endif
