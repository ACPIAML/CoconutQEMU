/*
 * Renesas R-Car Gen2 Ethernet controller ("ETHER", 10/100 Mbit/s)
 *
 * Has the DMA engine, the address filter and the wires to the PHY, which
 * software drives bit by bit. The PHY is one that is connected at 100 Mbit/s
 * right away, like the one of a switch chip. Pause frames, magic packets and
 * most error counters are not modelled.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "qemu/osdep.h"
#include "qemu/bswap.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "hw/core/irq.h"
#include "hw/core/qdev-properties.h"
#include "hw/net/mii.h"
#include "hw/net/rcar_ether.h"
#include "migration/vmstate.h"
#include "net/eth.h"
#include "system/dma.h"

#define EDMR        (0x200 / 4)
#define   EDMR_SRST     0x03
#define   EDMR_DL(v)    extract32(v, 4, 2)
#define   EDMR_EL       0x40        /* little endian frames */
#define EDTRR       (0x208 / 4)
#define   EDTRR_TR      0x01
#define EDRRR       (0x210 / 4)
#define   EDRRR_RR      0x01
#define TDLAR       (0x218 / 4)
#define RDLAR       (0x220 / 4)
#define EESR        (0x228 / 4)
#define   EESR_TWB      0x40000000
#define   EESR_ADE      0x00800000
#define   EESR_ECI      0x00400000
#define   EESR_TC       0x00200000
#define   EESR_TDE      0x00100000
#define   EESR_FR       0x00040000
#define   EESR_RDE      0x00020000
#define   EESR_RMAF     0x00000080
#define EESIPR      (0x230 / 4)
#define ECMR        (0x300 / 4)
#define   ECMR_PRM      0x01
#define   ECMR_TE       0x20
#define   ECMR_RE       0x40
#define ECSR        (0x310 / 4)
#define ECSIPR      (0x318 / 4)
#define PIR         (0x320 / 4)
#define   PIR_MDC       0x01
#define   PIR_MMD       0x02        /* the controller drives the data wire */
#define   PIR_MDO       0x04
#define   PIR_MDI       0x08
#define MAHR        (0x3c0 / 4)
#define MALR        (0x3c8 / 4)

/* Descriptors: status, length (buffer or frame << 16 | received), address */
#define DESC_ACT        0x80000000
#define DESC_LAST       0x40000000  /* of the ring */
#define DESC_FP         0x30000000
#define   DESC_FP_START 0x20000000
#define   DESC_FP_END   0x10000000
#define DESC_ERROR      0x08000000
#define RD_MULTICAST    0x00000080

#define MAX_FRAME       1536
#define MIN_FRAME       60

#define PHY_ADDRESS     0
#define PHY_SPECIAL     31
#define   PHY_100_FULL  0x18

static void rcar_ether_update_irq(RCarEtherState *s)
{
    if (s->regs[ECSR] & s->regs[ECSIPR]) {
        s->regs[EESR] |= EESR_ECI;
    }
    qemu_set_irq(s->irq, !!(s->regs[EESR] & s->regs[EESIPR]));
}

static uint32_t rcar_ether_desc_size(RCarEtherState *s)
{
    return 16 << MIN(EDMR_DL(s->regs[EDMR]), 2);
}

static bool rcar_ether_read_desc(RCarEtherState *s, uint32_t addr,
                                 uint32_t *desc)
{
    int i;

    if (dma_memory_read(&address_space_memory, addr, desc, 12,
                        MEMTXATTRS_UNSPECIFIED) != MEMTX_OK) {
        s->regs[EESR] |= EESR_ADE;
        return false;
    }
    for (i = 0; i < 3; i++) {
        desc[i] = le32_to_cpu(desc[i]);
    }
    return true;
}

static void rcar_ether_write_desc(uint32_t addr, uint32_t *desc)
{
    uint32_t len = cpu_to_le32(desc[1]), status = cpu_to_le32(desc[0]);

    /* The guest looks at the status first */
    dma_memory_write(&address_space_memory, addr + 4, &len, 4,
                     MEMTXATTRS_UNSPECIFIED);
    dma_memory_write(&address_space_memory, addr, &status, 4,
                     MEMTXATTRS_UNSPECIFIED);
}

/* Without EDMR.EL, the bytes of each word are swapped */
static void rcar_ether_order(RCarEtherState *s, uint8_t *data, size_t size)
{
    size_t i;

    if (!(s->regs[EDMR] & EDMR_EL)) {
        for (i = 0; i + 4 <= size; i += 4) {
            bswap32s((uint32_t *)(data + i));
        }
    }
}

static void rcar_ether_transmit(RCarEtherState *s)
{
    uint32_t frame[MAX_FRAME / 4];
    size_t size = 0;
    bool drop = false;

    while (s->regs[ECMR] & ECMR_TE) {
        uint32_t desc[3], len, addr = s->tx_desc;

        if (!rcar_ether_read_desc(s, addr, desc)) {
            break;
        }
        if (!(desc[0] & DESC_ACT)) {
            s->regs[EESR] |= EESR_TDE;
            break;
        }
        if (desc[0] & DESC_FP_START) {
            size = 0;
            drop = false;
        }
        len = desc[1] >> 16;
        if (len > sizeof(frame) - size) {
            qemu_log_mask(LOG_GUEST_ERROR, "rcar-ether: frame too long\n");
            drop = true;
        } else {
            uint32_t buf[MAX_FRAME / 4 + 1];
            uint32_t padded = ROUND_UP(len, 4);

            dma_memory_read(&address_space_memory, desc[2], buf, padded,
                            MEMTXATTRS_UNSPECIFIED);
            rcar_ether_order(s, (uint8_t *)buf, padded);
            memcpy((uint8_t *)frame + size, buf, len);
            size += len;
        }
        s->tx_desc = desc[0] & DESC_LAST ? s->regs[TDLAR]
                                         : addr + rcar_ether_desc_size(s);
        desc[0] &= ~(DESC_ACT | DESC_ERROR | 0xfff);
        rcar_ether_write_desc(addr, desc);
        if (desc[0] & DESC_FP_END) {
            if (!drop) {
                qemu_send_packet(qemu_get_queue(s->nic), (uint8_t *)frame,
                                 size);
            }
            s->regs[EESR] |= EESR_TC | EESR_TWB;
            size = 0;
        }
    }
    s->regs[EDTRR] &= ~EDTRR_TR;
    rcar_ether_update_irq(s);
}

static bool rcar_ether_wants(RCarEtherState *s, const uint8_t *data)
{
    uint8_t mac[ETH_ALEN];

    if ((s->regs[ECMR] & ECMR_PRM) || is_multicast_ether_addr(data)) {
        return true;
    }
    stl_be_p(mac, s->regs[MAHR]);
    stw_be_p(mac + 4, s->regs[MALR]);
    return !memcmp(data, mac, ETH_ALEN);
}

static ssize_t rcar_ether_receive(NetClientState *nc, const uint8_t *data,
                                  size_t size)
{
    RCarEtherState *s = qemu_get_nic_opaque(nc);
    uint32_t frame[MAX_FRAME / 4] = { 0 };
    uint32_t desc[3], addr = s->rx_desc;
    size_t len = MAX(size, MIN_FRAME);

    if (!(s->regs[ECMR] & ECMR_RE) || size < ETH_ALEN ||
        len > sizeof(frame) || !rcar_ether_wants(s, data)) {
        return size;
    }
    if (!(s->regs[EDRRR] & EDRRR_RR)) {
        return 0;
    }
    if (!rcar_ether_read_desc(s, addr, desc)) {
        rcar_ether_update_irq(s);
        return size;
    }
    if (!(desc[0] & DESC_ACT)) {
        s->regs[EDRRR] &= ~EDRRR_RR;
        s->regs[EESR] |= EESR_RDE;
        rcar_ether_update_irq(s);
        return 0;
    }
    if (len > desc[1] >> 16) {
        qemu_log_mask(LOG_GUEST_ERROR, "rcar-ether: buffer too short\n");
        return size;
    }
    memcpy(frame, data, size);
    rcar_ether_order(s, (uint8_t *)frame, ROUND_UP(len, 4));
    dma_memory_write(&address_space_memory, desc[2], frame, len,
                     MEMTXATTRS_UNSPECIFIED);

    desc[0] = (desc[0] & DESC_LAST) | DESC_FP;
    if (is_multicast_ether_addr(data) && !is_broadcast_ether_addr(data)) {
        desc[0] |= RD_MULTICAST;
        s->regs[EESR] |= EESR_RMAF;
    }
    desc[1] = deposit32(desc[1], 0, 16, len);
    rcar_ether_write_desc(addr, desc);
    s->rx_desc = desc[0] & DESC_LAST ? s->regs[RDLAR]
                                     : addr + rcar_ether_desc_size(s);
    s->regs[EESR] |= EESR_FR;
    rcar_ether_update_irq(s);
    return size;
}

static uint16_t rcar_ether_phy_read(RCarEtherState *s, unsigned reg)
{
    if (reg == MII_BMSR && qemu_get_queue(s->nic)->link_down) {
        return s->phy[reg] & ~(MII_BMSR_LINK_ST | MII_BMSR_AN_COMP);
    }
    return s->phy[reg];
}

static void rcar_ether_phy_write(RCarEtherState *s, unsigned reg,
                                 uint16_t value)
{
    switch (reg) {
    case MII_BMCR:
        s->phy[reg] = value & ~(MII_BMCR_RESET | MII_BMCR_ANRESTART);
        break;
    case MII_BMSR:
    case MII_PHYID1:
    case MII_PHYID2:
    case MII_ANLPAR:
    case PHY_SPECIAL:
        break;
    default:
        s->phy[reg] = value;
    }
}

static void rcar_ether_phy_reset(RCarEtherState *s)
{
    memset(s->phy, 0, sizeof(s->phy));
    s->phy[MII_BMCR] = MII_BMCR_AUTOEN | MII_BMCR_SPEED100 | MII_BMCR_FD;
    s->phy[MII_BMSR] = 0x782d;      /* everything up to 100 full, connected */
    s->phy[MII_PHYID1] = 0x0007;    /* SMSC LAN9303 */
    s->phy[MII_PHYID2] = 0xc0d1;
    s->phy[MII_ANAR] = 0x01e1;
    s->phy[MII_ANLPAR] = 0x41e1;
    s->phy[PHY_SPECIAL] = PHY_100_FULL;
}

/*
 * A frame to the PHY starts with 01 after at least one 1. Then come 2 bits
 * for the operation, the addresses of the PHY and register with 5 bits each,
 * 2 bits for a change of direction, and 16 bits of data.
 */
#define MDIO_HEADER     14
#define MDIO_FRAME      32
#define MDIO_READ       2
#define MDIO_WRITE      1

static void rcar_ether_mdio_clock(RCarEtherState *s, bool drive, bool bit)
{
    uint32_t header;

    if (!s->mdio_bits) {
        if (drive && !bit) {
            s->mdio_bits = 1;
            s->mdio_in = 0;
        }
        s->mdi = true;
        return;
    }
    s->mdio_bits++;
    s->mdio_in = s->mdio_in << 1 | (drive ? bit : 1);
    if (s->mdio_bits == 2 && !(s->mdio_in & 1)) {
        s->mdio_bits = 0;           /* not a start */
        return;
    }
    if (s->mdio_bits == MDIO_HEADER) {
        s->mdio_out = 0x1ffff;
        if (extract32(s->mdio_in, 10, 2) == MDIO_READ &&
            extract32(s->mdio_in, 5, 5) == PHY_ADDRESS) {
            s->mdio_out = rcar_ether_phy_read(s, extract32(s->mdio_in, 0, 5));
        }
        s->mdio_out <<= 15;         /* one 0 and the data, from bit 31 */
        return;
    }
    if (s->mdio_bits < MDIO_HEADER) {
        return;
    }
    s->mdi = s->mdio_out >> 31;
    s->mdio_out <<= 1;
    if (!drive && s->mdio_bits == MDIO_FRAME - 1) {
        s->mdio_bits = 0;           /* that was the last bit of a read */
    } else if (s->mdio_bits == MDIO_FRAME) {
        header = s->mdio_in >> 18;
        if (extract32(header, 10, 2) == MDIO_WRITE &&
            extract32(header, 5, 5) == PHY_ADDRESS) {
            rcar_ether_phy_write(s, extract32(header, 0, 5), s->mdio_in);
        }
        s->mdio_bits = 0;
    }
}

static uint64_t rcar_ether_read(void *opaque, hwaddr offset, unsigned size)
{
    RCarEtherState *s = opaque;

    if (offset / 4 == PIR) {
        return s->regs[PIR] | (s->mdi ? PIR_MDI : 0);
    }
    return s->regs[offset / 4];
}

static void rcar_ether_write(void *opaque, hwaddr offset, uint64_t value,
                             unsigned size)
{
    RCarEtherState *s = opaque;
    uint32_t old = s->regs[offset / 4];

    switch (offset / 4) {
    case EDMR:
        if (value & EDMR_SRST) {
            s->regs[EDTRR] = 0;
            s->regs[EDRRR] = 0;
            s->regs[EESR] = 0;
            s->regs[EESIPR] = 0;
            s->regs[ECMR] = 0;
            s->tx_desc = s->regs[TDLAR];
            s->rx_desc = s->regs[RDLAR];
        }
        s->regs[EDMR] = value & ~EDMR_SRST;
        rcar_ether_update_irq(s);
        break;
    case EDTRR:
        s->regs[EDTRR] = value & EDTRR_TR;
        if (value & EDTRR_TR) {
            rcar_ether_transmit(s);
        }
        break;
    case EDRRR:
        s->regs[EDRRR] = value & EDRRR_RR;
        if (value & EDRRR_RR) {
            qemu_flush_queued_packets(qemu_get_queue(s->nic));
        }
        break;
    case TDLAR:
        s->regs[TDLAR] = s->tx_desc = value;
        break;
    case RDLAR:
        s->regs[RDLAR] = s->rx_desc = value;
        break;
    case EESR:
    case ECSR:
        s->regs[offset / 4] &= ~value;
        rcar_ether_update_irq(s);
        break;
    case EESIPR:
    case ECSIPR:
        s->regs[offset / 4] = value;
        rcar_ether_update_irq(s);
        break;
    case PIR:
        s->regs[PIR] = value & (PIR_MDC | PIR_MMD | PIR_MDO);
        if (value & ~old & PIR_MDC) {
            rcar_ether_mdio_clock(s, value & PIR_MMD, value & PIR_MDO);
        }
        break;
    default:
        s->regs[offset / 4] = value;
    }
}

static const MemoryRegionOps rcar_ether_ops = {
    .read = rcar_ether_read,
    .write = rcar_ether_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid.min_access_size = 4,
    .valid.max_access_size = 4,
};

static NetClientInfo rcar_ether_net_info = {
    .type = NET_CLIENT_DRIVER_NIC,
    .size = sizeof(NICState),
    .receive = rcar_ether_receive,
};

static void rcar_ether_reset_hold(Object *obj, ResetType type)
{
    RCarEtherState *s = RCAR_ETHER(obj);

    memset(s->regs, 0, sizeof(s->regs));
    s->tx_desc = 0;
    s->rx_desc = 0;
    s->mdio_in = 0;
    s->mdio_bits = 0;
    s->mdio_out = 0;
    s->mdi = true;
    rcar_ether_phy_reset(s);
    rcar_ether_update_irq(s);
}

static void rcar_ether_realize(DeviceState *dev, Error **errp)
{
    RCarEtherState *s = RCAR_ETHER(dev);

    qemu_macaddr_default_if_unset(&s->conf.macaddr);
    s->nic = qemu_new_nic(&rcar_ether_net_info, &s->conf,
                          object_get_typename(OBJECT(dev)), dev->id,
                          &dev->mem_reentrancy_guard, s);
    qemu_format_nic_info_str(qemu_get_queue(s->nic), s->conf.macaddr.a);
}

static void rcar_ether_init(Object *obj)
{
    RCarEtherState *s = RCAR_ETHER(obj);

    memory_region_init_io(&s->iomem, obj, &rcar_ether_ops, s, TYPE_RCAR_ETHER,
                          RCAR_ETHER_SIZE);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->iomem);
    sysbus_init_irq(SYS_BUS_DEVICE(obj), &s->irq);
}

static const VMStateDescription vmstate_rcar_ether = {
    .name = "rcar-ether",
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32_ARRAY(regs, RCarEtherState, RCAR_ETHER_SIZE / 4),
        VMSTATE_UINT32(tx_desc, RCarEtherState),
        VMSTATE_UINT32(rx_desc, RCarEtherState),
        VMSTATE_UINT16_ARRAY(phy, RCarEtherState, 32),
        VMSTATE_UINT32(mdio_in, RCarEtherState),
        VMSTATE_UINT32(mdio_bits, RCarEtherState),
        VMSTATE_UINT32(mdio_out, RCarEtherState),
        VMSTATE_BOOL(mdi, RCarEtherState),
        VMSTATE_END_OF_LIST()
    },
};

static const Property rcar_ether_properties[] = {
    DEFINE_NIC_PROPERTIES(RCarEtherState, conf),
};

static void rcar_ether_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    dc->realize = rcar_ether_realize;
    dc->vmsd = &vmstate_rcar_ether;
    device_class_set_props(dc, rcar_ether_properties);
    set_bit(DEVICE_CATEGORY_NETWORK, dc->categories);
    RESETTABLE_CLASS(klass)->phases.hold = rcar_ether_reset_hold;
}

static const TypeInfo rcar_ether_info = {
    .name = TYPE_RCAR_ETHER,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(RCarEtherState),
    .instance_init = rcar_ether_init,
    .class_init = rcar_ether_class_init,
};

static void rcar_ether_register_types(void)
{
    type_register_static(&rcar_ether_info);
}
type_init(rcar_ether_register_types)
