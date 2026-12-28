/*
 * SMSC LAN9303 Ethernet switch, controlled over I2C
 *
 * Only what software sets up is here: the system registers and those of the
 * PHYs of ports 1 and 2, which are reached through two of them. Both ports are
 * always connected at 100 Mbit/s. The switch forwards all frames without
 * further setup, so the boards connect the network cards directly.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "qemu/osdep.h"
#include "qemu/bswap.h"
#include "qemu/module.h"
#include "hw/i2c/i2c.h"
#include "hw/net/lan9303.h"
#include "hw/net/mii.h"
#include "migration/vmstate.h"

/* The I2C address of a register is its offset / 4 */
#define ID_REV      (0x50 / 4)
#define   ID_REV_VALUE  0x93030001
#define INT_STS     (0x58 / 4)
#define HW_CFG      (0x74 / 4)
#define   HW_CFG_READY  0x08000000
#define PMI_DATA    (0xa4 / 4)
#define PMI_ACCESS  (0xa8 / 4)
#define   PMI_WRITE     0x2
#define   PMI_BUSY      0x1

#define PHY_INT_SOURCE  29
#define PHY_SPECIAL     31
#define   PHY_100_FULL  0x18

static uint16_t *lan9303_phy_reg(LAN9303State *s, uint32_t access)
{
    unsigned port = extract32(access, 11, 5);

    if (port < 1 || port > LAN9303_NUM_PHYS) {
        return NULL;
    }
    return &s->phy[port - 1][extract32(access, 6, 5)];
}

static void lan9303_phy_access(LAN9303State *s, uint32_t access)
{
    uint16_t *reg = lan9303_phy_reg(s, access);

    s->regs[PMI_ACCESS] = access & ~PMI_BUSY;
    if (!(access & PMI_WRITE)) {
        s->regs[PMI_DATA] = reg ? *reg : 0xffff;
        return;
    }
    if (!reg) {
        return;
    }
    switch (extract32(access, 6, 5)) {
    case MII_BMCR:
        *reg = s->regs[PMI_DATA] & ~(MII_BMCR_RESET | MII_BMCR_ANRESTART);
        break;
    case MII_BMSR:
    case MII_PHYID1:
    case MII_PHYID2:
    case MII_ANLPAR:
    case PHY_INT_SOURCE:
    case PHY_SPECIAL:
        break;
    default:
        *reg = s->regs[PMI_DATA];
    }
}

static void lan9303_write_reg(LAN9303State *s, uint32_t value)
{
    switch (s->index) {
    case ID_REV:
    case HW_CFG:
        break;
    case INT_STS:
        s->regs[INT_STS] &= ~value;
        break;
    case PMI_ACCESS:
        lan9303_phy_access(s, value);
        break;
    default:
        s->regs[s->index] = value;
    }
}

static int lan9303_event(I2CSlave *i2c, enum i2c_event event)
{
    LAN9303State *s = LAN9303(i2c);

    if (event == I2C_START_SEND) {
        s->have_index = false;
    }
    s->count = 0;
    return 0;
}

static int lan9303_send(I2CSlave *i2c, uint8_t data)
{
    LAN9303State *s = LAN9303(i2c);

    if (!s->have_index) {
        s->index = data;
        s->have_index = true;
        return 0;
    }
    s->buf[s->count++] = data;
    if (s->count == sizeof(s->buf)) {
        lan9303_write_reg(s, ldl_be_p(s->buf));
        s->index++;
        s->count = 0;
    }
    return 0;
}

static uint8_t lan9303_recv(I2CSlave *i2c)
{
    LAN9303State *s = LAN9303(i2c);
    uint8_t data;

    if (!s->count) {
        stl_be_p(s->buf, s->regs[s->index]);
    }
    data = s->buf[s->count++];
    if (s->count == sizeof(s->buf)) {
        s->index++;
        s->count = 0;
    }
    return data;
}

static void lan9303_reset_hold(Object *obj, ResetType type)
{
    LAN9303State *s = LAN9303(obj);
    int i;

    memset(s->regs, 0, sizeof(s->regs));
    memset(s->phy, 0, sizeof(s->phy));
    s->regs[ID_REV] = ID_REV_VALUE;
    s->regs[HW_CFG] = HW_CFG_READY;
    s->index = 0;
    s->count = 0;
    s->have_index = false;
    for (i = 0; i < LAN9303_NUM_PHYS; i++) {
        s->phy[i][MII_BMCR] = MII_BMCR_AUTOEN | MII_BMCR_SPEED100 | MII_BMCR_FD;
        s->phy[i][MII_BMSR] = 0x782d;   /* up to 100 full, connected */
        s->phy[i][MII_PHYID1] = 0x0007;
        s->phy[i][MII_PHYID2] = 0xc0d1;
        s->phy[i][MII_ANAR] = 0x01e1;
        s->phy[i][MII_ANLPAR] = 0x41e1;
        s->phy[i][PHY_SPECIAL] = PHY_100_FULL;
    }
}

static const VMStateDescription vmstate_lan9303 = {
    .name = "lan9303",
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_I2C_SLAVE(parent_obj, LAN9303State),
        VMSTATE_UINT32_ARRAY(regs, LAN9303State, 256),
        VMSTATE_UINT16_2DARRAY(phy, LAN9303State, LAN9303_NUM_PHYS, 32),
        VMSTATE_UINT8_ARRAY(buf, LAN9303State, 4),
        VMSTATE_UINT8(index, LAN9303State),
        VMSTATE_UINT8(count, LAN9303State),
        VMSTATE_BOOL(have_index, LAN9303State),
        VMSTATE_END_OF_LIST()
    },
};

static void lan9303_class_init(ObjectClass *klass, const void *data)
{
    I2CSlaveClass *sc = I2C_SLAVE_CLASS(klass);

    DEVICE_CLASS(klass)->vmsd = &vmstate_lan9303;
    set_bit(DEVICE_CATEGORY_NETWORK, DEVICE_CLASS(klass)->categories);
    RESETTABLE_CLASS(klass)->phases.hold = lan9303_reset_hold;
    sc->event = lan9303_event;
    sc->send = lan9303_send;
    sc->recv = lan9303_recv;
}

static const TypeInfo lan9303_info = {
    .name = TYPE_LAN9303,
    .parent = TYPE_I2C_SLAVE,
    .instance_size = sizeof(LAN9303State),
    .class_init = lan9303_class_init,
};

static void lan9303_register_types(void)
{
    type_register_static(&lan9303_info);
}
type_init(lan9303_register_types)
