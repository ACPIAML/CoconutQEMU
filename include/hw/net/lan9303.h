/*
 * SMSC LAN9303 Ethernet switch, controlled over I2C
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#ifndef HW_NET_LAN9303_H
#define HW_NET_LAN9303_H

#include "hw/i2c/i2c.h"

#define TYPE_LAN9303 "lan9303"
OBJECT_DECLARE_SIMPLE_TYPE(LAN9303State, LAN9303)

#define LAN9303_NUM_PHYS 2

struct LAN9303State {
    I2CSlave parent_obj;

    uint32_t regs[256];
    uint16_t phy[LAN9303_NUM_PHYS][32];
    uint8_t buf[4];
    uint8_t index;
    uint8_t count;
    bool have_index;
};

#endif
