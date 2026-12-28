/*
 * Renesas R-Car Gen2 QSPI controller
 *
 * Transfers complete instantly. A sequence of up to four commands (SPCMDn),
 * each SPBMULn units long, is followed as on hardware.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "qemu/osdep.h"
#include "qemu/bswap.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "hw/core/irq.h"
#include "hw/ssi/rcar_qspi.h"
#include "migration/vmstate.h"

#define SPCR        0x00
#define   SPCR_SPRIE    0x80
#define   SPCR_SPE      0x40
#define   SPCR_SPTIE    0x20
#define SPSR        0x03
#define   SPSR_SPRFF    0x80
#define   SPSR_TEND     0x40
#define   SPSR_SPTEF    0x20
#define SPDR        0x04
#define SPSCR       0x08
#define SPSSR       0x09
#define SPCMD0      0x10
#define   SPCMD_SSLKP   0x0080
#define   SPCMD_MODE    0x0060  /* 0 single, 0x20 dual, 0x40 quad */
#define   SPCMD_SPRW    0x0010  /* read, in dual and quad modes */
#define SPBFCR      0x18
#define   SPBFCR_RESET  0xc0
#define SPBDCR      0x1a
#define SPBMUL0     0x1c

#define RX_FIFO_SIZE 32

static uint16_t rcar_qspi_cmd(RCarQSPIState *s)
{
    return lduw_le_p(&s->regs[SPCMD0 + s->seq * 2]);
}

static bool rcar_qspi_reading(RCarQSPIState *s)
{
    uint16_t cmd = rcar_qspi_cmd(s);

    return (s->regs[SPCR] & SPCR_SPE) && !s->done &&
           (cmd & SPCMD_MODE) && (cmd & SPCMD_SPRW);
}

static void rcar_qspi_update(RCarQSPIState *s)
{
    bool rx = (s->regs[SPCR] & SPCR_SPRIE) &&
              (!fifo8_is_empty(&s->rx) || rcar_qspi_reading(s));
    bool tx = (s->regs[SPCR] & SPCR_SPTIE) && (s->regs[SPCR] & SPCR_SPE);

    qemu_set_irq(s->irq, rx || tx);
    qemu_set_irq(s->drq_rx, rx);
    qemu_set_irq(s->drq_tx, tx);
}

/* Account for one transferred unit and step through the sequence. */
static void rcar_qspi_unit_done(RCarQSPIState *s)
{
    uint32_t length = ldl_le_p(&s->regs[SPBMUL0 + s->seq * 4]);

    if (++s->count < length) {
        return;
    }
    s->count = 0;
    if (!(rcar_qspi_cmd(s) & SPCMD_SSLKP)) {
        qemu_set_irq(s->cs, 1);
    }
    if (s->seq < (s->regs[SPSCR] & 3)) {
        s->seq++;
    } else {
        s->done = s->seq > 0;
        s->seq = 0;
    }
}

static void rcar_qspi_transmit(RCarQSPIState *s, uint32_t value, unsigned size)
{
    int i;

    if (!(s->regs[SPCR] & SPCR_SPE) || s->done) {
        qemu_log_mask(LOG_GUEST_ERROR, "%s: write while stopped\n", __func__);
        return;
    }
    qemu_set_irq(s->cs, 0);
    for (i = size - 1; i >= 0; i--) {
        uint8_t in = ssi_transfer(s->bus, extract32(value, i * 8, 8));

        if (!(rcar_qspi_cmd(s) & SPCMD_MODE) && !fifo8_is_full(&s->rx)) {
            fifo8_push(&s->rx, in);
        }
    }
    rcar_qspi_unit_done(s);
}

static uint32_t rcar_qspi_receive(RCarQSPIState *s, unsigned size)
{
    uint32_t value = 0;
    int i;

    if (fifo8_is_empty(&s->rx) && rcar_qspi_reading(s)) {
        qemu_set_irq(s->cs, 0);
        for (i = 0; i < size; i++) {
            value = value << 8 | (ssi_transfer(s->bus, 0) & 0xff);
        }
        rcar_qspi_unit_done(s);
        return value;
    }
    for (i = 0; i < size && !fifo8_is_empty(&s->rx); i++) {
        value = value << 8 | fifo8_pop(&s->rx);
    }
    return value;
}

static uint64_t rcar_qspi_read(void *opaque, hwaddr offset, unsigned size)
{
    RCarQSPIState *s = opaque;
    uint32_t value;

    switch (offset) {
    case SPDR:
        value = rcar_qspi_receive(s, size);
        rcar_qspi_update(s);
        return value;
    case SPSR:
        value = SPSR_TEND | SPSR_SPTEF;
        if (!fifo8_is_empty(&s->rx) || rcar_qspi_reading(s)) {
            value |= SPSR_SPRFF;
        }
        return value;
    case SPSSR:
        return s->seq;
    case SPBDCR:
        return fifo8_num_used(&s->rx);
    default:
        return ldn_le_p(&s->regs[offset], size);
    }
}

static void rcar_qspi_write(void *opaque, hwaddr offset, uint64_t value,
                            unsigned size)
{
    RCarQSPIState *s = opaque;

    if (offset == SPDR) {
        rcar_qspi_transmit(s, value, size);
        rcar_qspi_update(s);
        return;
    }

    stn_le_p(&s->regs[offset], size, value);
    switch (offset) {
    case SPCR:
        if (!(value & SPCR_SPE)) {
            qemu_set_irq(s->cs, 1);
            s->seq = 0;
            s->count = 0;
            s->done = false;
        }
        break;
    case SPBFCR:
        if (value & SPBFCR_RESET) {
            fifo8_reset(&s->rx);
        }
        break;
    }
    rcar_qspi_update(s);
}

static const MemoryRegionOps rcar_qspi_ops = {
    .read = rcar_qspi_read,
    .write = rcar_qspi_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid.min_access_size = 1,
    .valid.max_access_size = 4,
    .impl.min_access_size = 1,
    .impl.max_access_size = 4,
};

static void rcar_qspi_reset_hold(Object *obj, ResetType type)
{
    RCarQSPIState *s = RCAR_QSPI(obj);

    memset(s->regs, 0, sizeof(s->regs));
    fifo8_reset(&s->rx);
    s->seq = 0;
    s->count = 0;
    s->done = false;
    qemu_set_irq(s->cs, 1);
}

static void rcar_qspi_realize(DeviceState *dev, Error **errp)
{
    RCarQSPIState *s = RCAR_QSPI(dev);
    SysBusDevice *sbd = SYS_BUS_DEVICE(dev);

    memory_region_init_io(&s->iomem, OBJECT(s), &rcar_qspi_ops, s,
                          TYPE_RCAR_QSPI, sizeof(s->regs));
    sysbus_init_mmio(sbd, &s->iomem);
    sysbus_init_irq(sbd, &s->irq);
    qdev_init_gpio_out_named(dev, &s->cs, "cs", 1);
    qdev_init_gpio_out_named(dev, &s->drq_rx, "drq-rx", 1);
    qdev_init_gpio_out_named(dev, &s->drq_tx, "drq-tx", 1);
    s->bus = ssi_create_bus(dev, "spi");
    fifo8_create(&s->rx, RX_FIFO_SIZE);
}

static const VMStateDescription vmstate_rcar_qspi = {
    .name = "rcar-qspi",
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_BUFFER(regs, RCarQSPIState),
        VMSTATE_FIFO8(rx, RCarQSPIState),
        VMSTATE_UINT8(seq, RCarQSPIState),
        VMSTATE_UINT32(count, RCarQSPIState),
        VMSTATE_BOOL(done, RCarQSPIState),
        VMSTATE_END_OF_LIST()
    },
};

static void rcar_qspi_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    dc->realize = rcar_qspi_realize;
    dc->vmsd = &vmstate_rcar_qspi;
    dc->user_creatable = false;
    RESETTABLE_CLASS(klass)->phases.hold = rcar_qspi_reset_hold;
}

static const TypeInfo rcar_qspi_info = {
    .name = TYPE_RCAR_QSPI,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(RCarQSPIState),
    .class_init = rcar_qspi_class_init,
};

static void rcar_qspi_register_types(void)
{
    type_register_static(&rcar_qspi_info);
}
type_init(rcar_qspi_register_types)
