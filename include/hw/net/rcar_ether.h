/*
 * Renesas R-Car Gen2 Ethernet controller ("ETHER")
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#ifndef HW_NET_RCAR_ETHER_H
#define HW_NET_RCAR_ETHER_H

#include "hw/core/sysbus.h"
#include "net/net.h"

#define TYPE_RCAR_ETHER "rcar-ether"
OBJECT_DECLARE_SIMPLE_TYPE(RCarEtherState, RCAR_ETHER)

#define RCAR_ETHER_SIZE 0x400

struct RCarEtherState {
    SysBusDevice parent_obj;

    MemoryRegion iomem;
    qemu_irq irq;
    NICState *nic;
    NICConf conf;

    uint32_t regs[RCAR_ETHER_SIZE / 4];
    uint32_t tx_desc;
    uint32_t rx_desc;

    /* The PHY, and what was seen on the wires to it */
    uint16_t phy[32];
    uint32_t mdio_in;
    uint32_t mdio_bits;
    uint32_t mdio_out;      /* data of a read */
    bool mdi;
};

#endif
