/*
 * Renesas R-Car Gen2 I2C controller (master mode)
 *
 * Each byte moves when software clears its status bit (MDE or MDR), which is
 * what releases the clock on hardware. Slave mode and DMA are not modelled.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "qemu/osdep.h"
#include "qemu/module.h"
#include "hw/core/irq.h"
#include "hw/i2c/rcar_i2c.h"
#include "migration/vmstate.h"

#define ICMCR       (0x04 / 4)
#define   ICMCR_MDBS    0x80
#define   ICMCR_FSCL    0x40
#define   ICMCR_FSDA    0x20
#define   ICMCR_MIE     0x08
#define   ICMCR_FSB     0x02
#define   ICMCR_ESG     0x01
#define ICMSR       (0x0c / 4)
#define   ICMSR_MNR     0x40
#define   ICMSR_MST     0x10
#define   ICMSR_MDE     0x08
#define   ICMSR_MDT     0x04
#define   ICMSR_MDR     0x02
#define   ICMSR_MAT     0x01
#define ICMIER      (0x14 / 4)
#define ICMAR       (0x20 / 4)
#define ICRXTX      (0x24 / 4)

static void rcar_i2c_update_irq(RCarI2CState *s)
{
    qemu_set_irq(s->irq, !!(s->regs[ICMSR] & s->regs[ICMIER]));
}

static void rcar_i2c_stop(RCarI2CState *s)
{
    if (s->active) {
        i2c_end_transfer(s->bus);
        s->active = false;
    }
    s->regs[ICMSR] |= ICMSR_MST;
}

static void rcar_i2c_start(RCarI2CState *s)
{
    bool read = s->regs[ICMAR] & 1;

    if (i2c_start_transfer(s->bus, s->regs[ICMAR] >> 1, read)) {
        s->active = false;
        s->regs[ICMSR] |= ICMSR_MNR;
        return;
    }
    s->active = true;
    s->regs[ICMSR] |= ICMSR_MAT | (read ? ICMSR_MDR : ICMSR_MDE);
}

static void rcar_i2c_send_byte(RCarI2CState *s)
{
    if (s->regs[ICMCR] & ICMCR_FSB) {
        rcar_i2c_stop(s);
    } else if (i2c_send(s->bus, s->regs[ICRXTX])) {
        s->regs[ICMSR] |= ICMSR_MNR;
    } else if (s->regs[ICMCR] & ICMCR_ESG) {
        /* Still set after the byte: a repeated start, maybe to read */
        rcar_i2c_start(s);
    } else {
        s->regs[ICMSR] |= ICMSR_MDE | ICMSR_MDT;
    }
}

static void rcar_i2c_receive_byte(RCarI2CState *s)
{
    s->rx = i2c_recv(s->bus);
    s->regs[ICMSR] |= ICMSR_MDR;
    if (s->regs[ICMCR] & ICMCR_FSB) {
        i2c_nack(s->bus);
        rcar_i2c_stop(s);
    }
}

static uint64_t rcar_i2c_read(void *opaque, hwaddr offset, unsigned size)
{
    RCarI2CState *s = opaque;

    switch (offset / 4) {
    case ICMCR:
        /* The lines follow the manual controls and are otherwise idle */
        if (!(s->regs[ICMCR] & ICMCR_MDBS)) {
            return s->regs[ICMCR] & ~(ICMCR_FSCL | ICMCR_FSDA);
        }
        return s->regs[ICMCR];
    case ICRXTX:
        return s->rx;
    default:
        return s->regs[offset / 4];
    }
}

static void rcar_i2c_write(void *opaque, hwaddr offset, uint64_t value,
                           unsigned size)
{
    RCarI2CState *s = opaque;
    uint32_t old = s->regs[offset / 4];

    switch (offset / 4) {
    case ICMCR:
        s->regs[ICMCR] = value;
        if (!(value & ICMCR_MIE)) {
            if (s->active) {
                rcar_i2c_stop(s);
                s->regs[ICMSR] &= ~ICMSR_MST;
            }
        } else if ((value & ICMCR_ESG) && !(old & ICMCR_ESG)) {
            rcar_i2c_start(s);
        } else if ((value & ICMCR_FSB) && !s->active) {
            rcar_i2c_stop(s);
        }
        break;
    case ICMSR:
        /* Bits are cleared by writing 0 */
        s->regs[ICMSR] &= value;
        if (s->active && (old & ~value & ICMSR_MDE)) {
            rcar_i2c_send_byte(s);
        } else if (s->active && (old & ~value & ICMSR_MDR)) {
            rcar_i2c_receive_byte(s);
        }
        break;
    default:
        s->regs[offset / 4] = value;
        break;
    }
    rcar_i2c_update_irq(s);
}

static const MemoryRegionOps rcar_i2c_ops = {
    .read = rcar_i2c_read,
    .write = rcar_i2c_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid.min_access_size = 1,
    .valid.max_access_size = 4,
    .impl.min_access_size = 4,
    .impl.max_access_size = 4,
};

static void rcar_i2c_reset_hold(Object *obj, ResetType type)
{
    RCarI2CState *s = RCAR_I2C(obj);

    memset(s->regs, 0, sizeof(s->regs));
    s->rx = 0;
    s->active = false;
}

static void rcar_i2c_realize(DeviceState *dev, Error **errp)
{
    RCarI2CState *s = RCAR_I2C(dev);

    memory_region_init_io(&s->iomem, OBJECT(s), &rcar_i2c_ops, s,
                          TYPE_RCAR_I2C, sizeof(s->regs));
    sysbus_init_mmio(SYS_BUS_DEVICE(dev), &s->iomem);
    sysbus_init_irq(SYS_BUS_DEVICE(dev), &s->irq);
    s->bus = i2c_init_bus(dev, "i2c");
}

static const VMStateDescription vmstate_rcar_i2c = {
    .name = "rcar-i2c",
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32_ARRAY(regs, RCarI2CState, 0x40 / 4),
        VMSTATE_UINT8(rx, RCarI2CState),
        VMSTATE_BOOL(active, RCarI2CState),
        VMSTATE_END_OF_LIST()
    },
};

static void rcar_i2c_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    dc->realize = rcar_i2c_realize;
    dc->vmsd = &vmstate_rcar_i2c;
    dc->user_creatable = false;
    RESETTABLE_CLASS(klass)->phases.hold = rcar_i2c_reset_hold;
}

static const TypeInfo rcar_i2c_info = {
    .name = TYPE_RCAR_I2C,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(RCarI2CState),
    .class_init = rcar_i2c_class_init,
};

static void rcar_i2c_register_types(void)
{
    type_register_static(&rcar_i2c_info);
}
type_init(rcar_i2c_register_types)
