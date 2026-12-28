/*
 * Renesas R-Car Gen2 system DMA controller
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#ifndef HW_DMA_RCAR_DMAC_H
#define HW_DMA_RCAR_DMAC_H

#include "hw/core/sysbus.h"

#define TYPE_RCAR_DMAC "rcar-dmac"
OBJECT_DECLARE_SIMPLE_TYPE(RCarDMACState, RCAR_DMAC)

#define RCAR_DMAC_CHANNELS 15
#define RCAR_DMAC_REQUESTS 256
#define RCAR_DMAC_SIZE     0x10000
#define RCAR_DMAC_DESC_SIZE 0x800

/*
 * GPIO inputs: one request line per DMARS value.
 * IRQs: 0 is the error interrupt, 1 + n is channel n.
 */
struct RCarDMACState {
    SysBusDevice parent_obj;

    MemoryRegion iomem;
    qemu_irq irq_error;
    qemu_irq irq[RCAR_DMAC_CHANNELS];

    bool descriptors;

    uint32_t dmaor;
    uint32_t secure;
    uint32_t ch[RCAR_DMAC_CHANNELS][0x80 / 4];
    uint32_t desc[RCAR_DMAC_DESC_SIZE / 4];
    bool request[RCAR_DMAC_REQUESTS];
    bool exhausted[RCAR_DMAC_CHANNELS]; /* TCR counted down to 0 */
    bool in_bytes[RCAR_DMAC_CHANNELS];  /* TSR holds the length, not TCR */
    bool running;
};

#endif
