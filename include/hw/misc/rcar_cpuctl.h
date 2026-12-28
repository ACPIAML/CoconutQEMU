/*
 * R-Car H2 Cortex-A15 power and reset control (parts of APMU and RST)
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#ifndef HW_MISC_RCAR_CPUCTL_H
#define HW_MISC_RCAR_CPUCTL_H

#include "hw/core/sysbus.h"

#define TYPE_RCAR_CPUCTL "rcar-cpuctl"
OBJECT_DECLARE_SIMPLE_TYPE(RCarCPUCtlState, RCAR_CPUCTL)

#define RCAR_CPUCTL_APMU_SIZE   0x200
#define RCAR_CPUCTL_RST_SIZE    0x100

struct RCarCPUCtlState {
    SysBusDevice parent_obj;

    MemoryRegion apmu;
    MemoryRegion rst;
    uint32_t num_cpus;

    uint32_t apmu_regs[RCAR_CPUCTL_APMU_SIZE / 4];
    uint32_t rst_regs[RCAR_CPUCTL_RST_SIZE / 4];
    uint32_t powered;       /* one bit per core */
    uint32_t started;
};

#endif
