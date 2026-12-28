/*
 * Renesas R-Car Gen2 Serial ATA interface
 *
 * The drive is accessed through the ATA registers, and data is moved by a
 * bus master with a table of descriptors in RAM. The PHY is not modelled.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "hw/core/irq.h"
#include "hw/ide/rcar_sata.h"
#include "system/address-spaces.h"
#include "system/dma.h"
#include "ide-internal.h"
#include "migration/vmstate.h"

/* The ATA registers can be reached at two addresses, one word for each */
#define ATA_REGS        0x100
#define ATA_CONTROL     0x138
#define ATA_REGS_2      0x1100
#define ATA_CONTROL_2   0x1204

#define CONTROL1        0x180
#define   CONTROL1_STOP     (1u << 1)
#define   CONTROL1_START    (1u << 0)
#define STATUS          0x184
#define   STATUS_SATAINT    (1u << 11)
#define   STATUS_DNEND      (1u << 6)   /* transfer done */
#define   STATUS_DEVINT     (1u << 4)   /* interrupt request of the drive */
#define   STATUS_ERR        (1u << 2)
#define   STATUS_ACT        (1u << 0)
#define INT_ENABLE      0x188
#define DTB_ADR         0x198

#define SSTATUS         0x1400
#define   SSTATUS_GEN2      0x123       /* device present, 3 Gbps */
#define SERROR          0x1404
#define SCONTROL        0x1408
#define   SCONTROL_DET      0xf
#define SATAINTSTAT     0x1508
#define   SATAINTSTAT_ATA   (1u << 0)
#define SATAINTMASK     0x150c

/* Descriptor: address, length in bytes */
#define DESC_LAST       1u              /* in the address */
#define DESC_MAX        0x10000

static uint32_t rcar_sata_status(RCarSATAState *s)
{
    uint32_t status = s->status;

    if (s->intrq) {
        status |= STATUS_DEVINT;
    }
    if (s->intstat & ~s->regs[SATAINTMASK / 4]) {
        status |= STATUS_SATAINT;
    }
    return status;
}

static void rcar_sata_update_irq(RCarSATAState *s)
{
    qemu_set_irq(s->irq, !!(rcar_sata_status(s) & s->regs[INT_ENABLE / 4]));
}

static void rcar_sata_set_intrq(void *opaque, int n, int level)
{
    RCarSATAState *s = opaque;

    if (level && !s->intrq) {
        s->intstat |= SATAINTSTAT_ATA;
    }
    s->intrq = level;
    rcar_sata_update_irq(s);
}

static void rcar_sata_dma_rewind(RCarSATAState *s)
{
    s->desc_addr = s->regs[DTB_ADR / 4] & ~3u;
    s->desc_count = 0;
    s->desc_last = false;
}

static void rcar_sata_start_dma(const IDEDMA *dma, IDEState *ide,
                                BlockCompletionFunc *dma_cb)
{
    RCarSATAState *s = container_of(dma, RCarSATAState, dma);

    s->dma_cb = dma_cb;
    if (s->status & STATUS_ACT) {
        dma_cb(ide, 0);
    }
}

static int32_t rcar_sata_prepare_buf(const IDEDMA *dma, int32_t limit)
{
    RCarSATAState *s = container_of(dma, RCarSATAState, dma);
    IDEState *ide = ide_bus_active_if(&s->bus);
    uint64_t total = 0;

    qemu_sglist_init(&ide->sg, DEVICE(s), 16, &address_space_memory);
    while (!s->desc_last && s->desc_count < DESC_MAX) {
        uint32_t desc[2];
        uint64_t len;

        if (dma_memory_read(&address_space_memory, s->desc_addr, desc,
                            sizeof(desc), MEMTXATTRS_UNSPECIFIED)) {
            qemu_log_mask(LOG_GUEST_ERROR, "%s: no descriptor at %08x\n",
                          __func__, s->desc_addr);
            s->status |= STATUS_ERR;
            break;
        }
        s->desc_addr += sizeof(desc);
        s->desc_count++;
        s->desc_last = le32_to_cpu(desc[0]) & DESC_LAST;

        /* Anything beyond what the command transfers is skipped */
        len = MIN(le32_to_cpu(desc[1]), limit - ide->sg.size);
        if (len) {
            qemu_sglist_add(&ide->sg, le32_to_cpu(desc[0]) & ~DESC_LAST, len);
        }
        total += le32_to_cpu(desc[1]);
    }
    ide->io_buffer_size = MIN(total, INT32_MAX);
    return ide->sg.size;
}

static int rcar_sata_rw_buf(const IDEDMA *dma, bool is_write)
{
    /* Only for ATAPI, which is not supported */
    return 0;
}

static void rcar_sata_restart_dma(const IDEDMA *dma)
{
    rcar_sata_dma_rewind(container_of(dma, RCarSATAState, dma));
}

static void rcar_sata_set_inactive(const IDEDMA *dma, bool more)
{
    RCarSATAState *s = container_of(dma, RCarSATAState, dma);

    s->dma_cb = NULL;
    if (!more && (s->status & STATUS_ACT)) {
        s->status &= ~STATUS_ACT;
        s->status |= STATUS_DNEND;
        s->regs[CONTROL1 / 4] &= ~CONTROL1_START;
        rcar_sata_update_irq(s);
    }
}

static void rcar_sata_dma_reset(const IDEDMA *dma)
{
    RCarSATAState *s = container_of(dma, RCarSATAState, dma);

    s->dma_cb = NULL;
    s->status = 0;
    s->regs[CONTROL1 / 4] &= ~CONTROL1_START;
}

static const IDEDMAOps rcar_sata_dma_ops = {
    .start_dma = rcar_sata_start_dma,
    .prepare_buf = rcar_sata_prepare_buf,
    .rw_buf = rcar_sata_rw_buf,
    .restart_dma = rcar_sata_restart_dma,
    .set_inactive = rcar_sata_set_inactive,
    .reset = rcar_sata_dma_reset,
};

static void rcar_sata_control1_write(RCarSATAState *s, uint32_t value)
{
    s->regs[CONTROL1 / 4] = value & ~CONTROL1_STOP;

    if ((value & CONTROL1_START) && !(value & CONTROL1_STOP)) {
        if (!(s->status & STATUS_ACT)) {
            rcar_sata_dma_rewind(s);
            s->status &= ~STATUS_DNEND;
            s->status |= STATUS_ACT;
            /* Otherwise the transfer starts with the command */
            if (s->dma_cb) {
                s->dma_cb(ide_bus_active_if(&s->bus), 0);
            }
        }
    } else {
        s->regs[CONTROL1 / 4] &= ~CONTROL1_START;
        if (s->status & STATUS_ACT) {
            ide_cancel_dma_sync(ide_bus_active_if(&s->bus));
            s->status &= ~STATUS_ACT;
        }
    }
}

/* Index of the ATA register at an offset, or -1 */
static int rcar_sata_ata_reg(hwaddr offset)
{
    if (offset >= ATA_REGS && offset < ATA_REGS + 8 * 4) {
        return (offset - ATA_REGS) / 4;
    }
    if (offset >= ATA_REGS_2 && offset < ATA_REGS_2 + 8 * 4) {
        return (offset - ATA_REGS_2) / 4;
    }
    return -1;
}

static uint64_t rcar_sata_read(void *opaque, hwaddr offset, unsigned size)
{
    RCarSATAState *s = opaque;
    int reg = rcar_sata_ata_reg(offset);

    if (reg == 0) {
        return ide_data_readw(&s->bus, 0);
    } else if (reg > 0) {
        return ide_ioport_read(&s->bus, reg);
    }

    switch (offset) {
    case ATA_CONTROL:
    case ATA_CONTROL_2:
        return ide_status_read(&s->bus, 0);
    case STATUS:
        return rcar_sata_status(s);
    case SSTATUS:
        return s->bus.ifs[0].blk ? SSTATUS_GEN2 : 0;
    case SERROR:
        return 0;
    case SATAINTSTAT:
        return s->intstat;
    default:
        return s->regs[offset / 4];
    }
}

static void rcar_sata_write(void *opaque, hwaddr offset, uint64_t value,
                            unsigned size)
{
    RCarSATAState *s = opaque;
    int reg = rcar_sata_ata_reg(offset);
    uint32_t old;

    if (reg == 0) {
        ide_data_writew(&s->bus, 0, value);
        return;
    } else if (reg > 0) {
        ide_ioport_write(&s->bus, reg, value);
        return;
    }

    switch (offset) {
    case ATA_CONTROL:
    case ATA_CONTROL_2:
        ide_ctrl_write(&s->bus, 0, value);
        break;
    case CONTROL1:
        rcar_sata_control1_write(s, value);
        break;
    case STATUS:
        /* Cleared by writing 0. A transfer in progress is not affected. */
        s->status &= value | STATUS_ACT;
        break;
    case SCONTROL:
        old = s->regs[offset / 4];
        s->regs[offset / 4] = value;
        /* The link comes back up after a reset */
        if ((old & SCONTROL_DET) == 1 && (value & SCONTROL_DET) == 0) {
            ide_bus_reset(&s->bus, IDE_RESET_HARDWARE);
        }
        break;
    case SATAINTSTAT:
        s->intstat &= value;
        break;
    default:
        s->regs[offset / 4] = value;
        break;
    }
    rcar_sata_update_irq(s);
}

static const MemoryRegionOps rcar_sata_ops = {
    .read = rcar_sata_read,
    .write = rcar_sata_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid.min_access_size = 4,
    .valid.max_access_size = 4,
};

static void rcar_sata_reset_hold(Object *obj, ResetType type)
{
    RCarSATAState *s = RCAR_SATA(obj);

    ide_bus_reset(&s->bus, IDE_RESET_HARDWARE);
    memset(s->regs, 0, sizeof(s->regs));
    s->intrq = false;
    s->status = 0;
    s->intstat = 0;
    rcar_sata_dma_rewind(s);
}

static void rcar_sata_realize(DeviceState *dev, Error **errp)
{
    RCarSATAState *s = RCAR_SATA(dev);

    ide_bus_init_output_irq(&s->bus, qdev_get_gpio_in(dev, 0));
    s->dma.ops = &rcar_sata_dma_ops;
    s->bus.dma = &s->dma;
    ide_bus_register_restart_cb(&s->bus);
}

static void rcar_sata_init(Object *obj)
{
    RCarSATAState *s = RCAR_SATA(obj);
    SysBusDevice *sbd = SYS_BUS_DEVICE(obj);

    memory_region_init_io(&s->iomem, obj, &rcar_sata_ops, s, TYPE_RCAR_SATA,
                          RCAR_SATA_SIZE);
    sysbus_init_mmio(sbd, &s->iomem);
    sysbus_init_irq(sbd, &s->irq);
    ide_bus_init(&s->bus, sizeof(s->bus), DEVICE(obj), 0, 1);
    qdev_init_gpio_in(DEVICE(obj), rcar_sata_set_intrq, 1);
}

static int rcar_sata_pre_save(void *opaque)
{
    RCarSATAState *s = opaque;

    /* No transfer is active by now, but a command can wait for the start */
    s->dma_waiting = s->dma_cb ? ide_bus_active_if(&s->bus)->dma_cmd : -1;
    return 0;
}

static int rcar_sata_post_load(void *opaque, int version_id)
{
    RCarSATAState *s = opaque;

    s->dma_cb = NULL;
    if (s->dma_waiting != -1) {
        IDEState *ide = ide_bus_active_if(&s->bus);

        ide->dma_cmd = s->dma_waiting;
        ide->io_buffer_index = 0;
        ide->io_buffer_size = 0;
        s->dma_cb = ide_dma_cb;
    }
    return 0;
}

static const VMStateDescription vmstate_rcar_sata = {
    .name = "rcar-sata",
    .version_id = 1,
    .minimum_version_id = 1,
    .pre_save = rcar_sata_pre_save,
    .post_load = rcar_sata_post_load,
    .fields = (const VMStateField[]) {
        VMSTATE_IDE_BUS(bus, RCarSATAState),
        VMSTATE_IDE_DRIVES(bus.ifs, RCarSATAState),
        VMSTATE_UINT32(dma_waiting, RCarSATAState),
        VMSTATE_UINT32(desc_addr, RCarSATAState),
        VMSTATE_UINT32(desc_count, RCarSATAState),
        VMSTATE_BOOL(desc_last, RCarSATAState),
        VMSTATE_BOOL(intrq, RCarSATAState),
        VMSTATE_UINT32(status, RCarSATAState),
        VMSTATE_UINT32(intstat, RCarSATAState),
        VMSTATE_UINT32_ARRAY(regs, RCarSATAState, RCAR_SATA_SIZE / 4),
        VMSTATE_END_OF_LIST()
    },
};

static void rcar_sata_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    dc->realize = rcar_sata_realize;
    dc->vmsd = &vmstate_rcar_sata;
    dc->user_creatable = false;
    RESETTABLE_CLASS(klass)->phases.hold = rcar_sata_reset_hold;
}

static const TypeInfo rcar_sata_info = {
    .name = TYPE_RCAR_SATA,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(RCarSATAState),
    .instance_init = rcar_sata_init,
    .class_init = rcar_sata_class_init,
};

static void rcar_sata_register_types(void)
{
    type_register_static(&rcar_sata_info);
}
type_init(rcar_sata_register_types)
