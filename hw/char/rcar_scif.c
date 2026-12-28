/*
 * Renesas R-Car Gen2 serial ports: SCIF, SCIFA, SCIFB and HSCIF
 *
 * The four variants share their control registers and status bits, but differ
 * in where the data and FIFO registers are.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "qemu/osdep.h"
#include "qemu/module.h"
#include "hw/char/rcar_scif.h"
#include "hw/core/irq.h"
#include "hw/core/qdev-properties.h"
#include "hw/core/qdev-properties-system.h"
#include "migration/vmstate.h"

#define SCSCR       0x08
#define   SCSCR_TDRQE   0x8000  /* SCIFA and SCIFB only */
#define   SCSCR_RDRQE   0x4000
#define   SCSCR_TIE     0x0080
#define   SCSCR_RIE     0x0040
#define   SCSCR_TE      0x0020
#define   SCSCR_RE      0x0010
#define SCFCR       0x18
#define   SCFCR_RFRST   0x0002

#define SR_TEND     0x0040
#define SR_TDFE     0x0020
#define SR_RDF      0x0002
#define SR_DR       0x0001

#define RX_FIFO_SIZE 256

typedef struct RCarSCIFLayout {
    uint8_t status;
    uint8_t tx;
    uint8_t rx;
    uint8_t rx_count;
    bool split_drq;     /* has TDRQE and RDRQE */
} RCarSCIFLayout;

static const RCarSCIFLayout layouts[] = {
    [RCAR_SCIF_SCIF]  = { 0x10, 0x0c, 0x14, 0x1c, false },
    [RCAR_SCIF_SCIFA] = { 0x14, 0x20, 0x24, 0x1c, true },
    [RCAR_SCIF_SCIFB] = { 0x14, 0x40, 0x60, 0x3c, true },
    [RCAR_SCIF_HSCIF] = { 0x10, 0x0c, 0x14, 0x1c, false },
};

static uint16_t rcar_scif_status(RCarSCIFState *s)
{
    uint16_t status = SR_TEND | SR_TDFE;

    if (!fifo8_is_empty(&s->rx)) {
        status |= SR_RDF | SR_DR;
    }
    return status;
}

static void rcar_scif_update(RCarSCIFState *s)
{
    const RCarSCIFLayout *l = &layouts[s->kind];
    uint16_t scr = s->regs[SCSCR / 2];
    bool rx = !fifo8_is_empty(&s->rx) && (scr & SCSCR_RIE);
    bool tx = (scr & SCSCR_TE) && (scr & SCSCR_TIE);
    /* Without RDRQE and TDRQE, DMA does not depend on the interrupt enables */
    bool drq_tx = scr & SCSCR_TE;
    bool drq_rx = !fifo8_is_empty(&s->rx) && (scr & SCSCR_RE);

    if (l->split_drq) {
        drq_tx = (scr & SCSCR_TE) && (scr & SCSCR_TDRQE);
        drq_rx = !fifo8_is_empty(&s->rx) && (scr & SCSCR_RDRQE);
        tx = tx && !drq_tx;
        rx = rx && !drq_rx;
    }
    qemu_set_irq(s->irq, tx || rx);
    qemu_set_irq(s->drq_tx, drq_tx);
    qemu_set_irq(s->drq_rx, drq_rx);
}

static uint64_t rcar_scif_read(void *opaque, hwaddr offset, unsigned size)
{
    RCarSCIFState *s = opaque;
    const RCarSCIFLayout *l = &layouts[s->kind];
    uint8_t ch = 0;

    if (offset == l->rx) {
        if (!fifo8_is_empty(&s->rx)) {
            ch = fifo8_pop(&s->rx);
            qemu_chr_fe_accept_input(&s->chr);
        }
        rcar_scif_update(s);
        return ch;
    }
    if (offset == l->status) {
        return rcar_scif_status(s);
    }
    if (offset == l->rx_count) {
        return fifo8_num_used(&s->rx);
    }
    return s->regs[offset / 2];
}

static void rcar_scif_write(void *opaque, hwaddr offset, uint64_t value,
                            unsigned size)
{
    RCarSCIFState *s = opaque;
    const RCarSCIFLayout *l = &layouts[s->kind];
    uint8_t ch = value;

    if (offset == l->tx) {
        if (s->regs[SCSCR / 2] & SCSCR_TE) {
            qemu_chr_fe_write_all(&s->chr, &ch, 1);
        }
        return;
    }
    s->regs[offset / 2] = value;
    if (offset == SCFCR && (value & SCFCR_RFRST)) {
        fifo8_reset(&s->rx);
    }
    rcar_scif_update(s);
}

static const MemoryRegionOps rcar_scif_ops = {
    .read = rcar_scif_read,
    .write = rcar_scif_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid.min_access_size = 1,
    .valid.max_access_size = 4,
    .impl.min_access_size = 1,
    .impl.max_access_size = 2,
};

static int rcar_scif_can_receive(void *opaque)
{
    RCarSCIFState *s = opaque;

    return s->always_receive || (s->regs[SCSCR / 2] & SCSCR_RE) ?
           fifo8_num_free(&s->rx) : 0;
}

static void rcar_scif_receive(void *opaque, const uint8_t *buf, int size)
{
    RCarSCIFState *s = opaque;

    fifo8_push_all(&s->rx, buf, size);
    rcar_scif_update(s);
}

static void rcar_scif_reset_hold(Object *obj, ResetType type)
{
    RCarSCIFState *s = RCAR_SCIF(obj);

    memset(s->regs, 0, sizeof(s->regs));
    fifo8_reset(&s->rx);
}

static void rcar_scif_realize(DeviceState *dev, Error **errp)
{
    RCarSCIFState *s = RCAR_SCIF(dev);
    SysBusDevice *sbd = SYS_BUS_DEVICE(dev);

    memory_region_init_io(&s->iomem, OBJECT(s), &rcar_scif_ops, s,
                          TYPE_RCAR_SCIF, sizeof(s->regs));
    sysbus_init_mmio(sbd, &s->iomem);
    sysbus_init_irq(sbd, &s->irq);
    qdev_init_gpio_out_named(dev, &s->drq_tx, "drq-tx", 1);
    qdev_init_gpio_out_named(dev, &s->drq_rx, "drq-rx", 1);
    fifo8_create(&s->rx, RX_FIFO_SIZE);
    qemu_chr_fe_set_handlers(&s->chr, rcar_scif_can_receive, rcar_scif_receive,
                             NULL, NULL, s, NULL, true);
}

static const Property rcar_scif_properties[] = {
    DEFINE_PROP_CHR("chardev", RCarSCIFState, chr),
    DEFINE_PROP_UINT8("kind", RCarSCIFState, kind, RCAR_SCIF_SCIF),
};

static const VMStateDescription vmstate_rcar_scif = {
    .name = "rcar-scif",
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT16_ARRAY(regs, RCarSCIFState, 0x100 / 2),
        VMSTATE_FIFO8(rx, RCarSCIFState),
        VMSTATE_END_OF_LIST()
    },
};

static void rcar_scif_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    dc->realize = rcar_scif_realize;
    dc->vmsd = &vmstate_rcar_scif;
    dc->user_creatable = false;
    RESETTABLE_CLASS(klass)->phases.hold = rcar_scif_reset_hold;
    device_class_set_props(dc, rcar_scif_properties);
}

static const TypeInfo rcar_scif_info = {
    .name = TYPE_RCAR_SCIF,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(RCarSCIFState),
    .class_init = rcar_scif_class_init,
};

static void rcar_scif_register_types(void)
{
    type_register_static(&rcar_scif_info);
}
type_init(rcar_scif_register_types)
