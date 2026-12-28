/*
 * Renesas R-Car Gen2 I2C controller (master mode)
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#ifndef HW_I2C_RCAR_I2C_H
#define HW_I2C_RCAR_I2C_H

#include "hw/core/sysbus.h"
#include "hw/i2c/i2c.h"

#define TYPE_RCAR_I2C "rcar-i2c"
OBJECT_DECLARE_SIMPLE_TYPE(RCarI2CState, RCAR_I2C)

struct RCarI2CState {
    SysBusDevice parent_obj;

    MemoryRegion iomem;
    I2CBus *bus;
    qemu_irq irq;

    uint32_t regs[0x40 / 4];
    uint8_t rx;
    bool active;        /* a transfer is in progress */
};

#endif
