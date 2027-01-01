/*
 * Renesas R-Car Gen2 video input (VIN)
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#ifndef HW_DISPLAY_RCAR_VIN_H
#define HW_DISPLAY_RCAR_VIN_H

#include "hw/core/sysbus.h"

#define TYPE_RCAR_VIN "rcar-vin"
OBJECT_DECLARE_SIMPLE_TYPE(RCarVINState, RCAR_VIN)

#define RCAR_VIN_SIZE   0x1000
#define RCAR_VIN_REGS   (0x80 / 4)

/*
 * What is connected to the input. Returns a picture of width * height pixels,
 * 0x00RRGGBB each, that stays valid until the next call, or NULL for no signal.
 */
typedef const uint32_t *RCarVINSource(void *opaque, unsigned *width,
                                      unsigned *height);

struct RCarVINState {
    SysBusDevice parent_obj;

    MemoryRegion iomem;
    qemu_irq irq;
    QEMUTimer *timer;
    uint32_t regs[RCAR_VIN_REGS];
    uint8_t next;               /* buffer to fill */
    RCarVINSource *source;
    void *source_opaque;
};

void rcar_vin_connect(RCarVINState *s, RCarVINSource *source, void *opaque);

/* The buffer that was filled last, for a display plane that follows it */
unsigned rcar_vin_last_buffer(RCarVINState *s);

#endif
