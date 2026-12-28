/*
 * Renesas R-Car Gen2 timer unit (TMU)
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#ifndef HW_TIMER_RCAR_TMU_H
#define HW_TIMER_RCAR_TMU_H

#include "hw/core/ptimer.h"
#include "hw/core/sysbus.h"
#include "qemu/seqlock.h"

#define TYPE_RCAR_TMU "rcar-tmu"
OBJECT_DECLARE_SIMPLE_TYPE(RCarTMUState, RCAR_TMU)

#define RCAR_TMU_CHANNELS 3

typedef struct RCarTMUChannel {
    ptimer_state *timer;
    qemu_irq irq;
    uint32_t tcor;
    uint16_t tcr;

    /* For reading a channel that wraps around at 32 bits without the BQL */
    QemuSeqLock lock;
    bool running;
    uint32_t start_count;
    uint32_t start_freq;
    int64_t start_time;
} RCarTMUChannel;

struct RCarTMUState {
    SysBusDevice parent_obj;

    MemoryRegion iomem;
    uint32_t freq;
    uint8_t tstr;
    RCarTMUChannel ch[RCAR_TMU_CHANNELS];
};

#endif
