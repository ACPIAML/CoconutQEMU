/*
 * R-Car H2 MediaLB (DIM2) interface
 *
 * Models the registers and the access to the internal memories. Nothing is
 * attached to the bus, so it never locks, and no data is transferred.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "qemu/osdep.h"
#include "qemu/module.h"
#include "hw/misc/rcar_mlb.h"
#include "migration/vmstate.h"

#define MLBC0       (0x000 / 4)
#define   MLBC0_MLBLK   (1u << 7)       /* locked to the bus clock */
#define MS0         (0x00c / 4)
#define MS1         (0x014 / 4)
#define HCER0       (0x090 / 4)
#define HCBR1       (0x09c / 4)
#define MDAT0       (0x0c0 / 4)
#define MDWE0       (0x0d0 / 4)
#define MCTL        (0x0e0 / 4)
#define   MCTL_XCMP     (1u << 0)       /* memory access complete */
#define MADR        (0x0e4 / 4)
#define   MADR_WNR      (1u << 31)
#define   MADR_TB       (1u << 30)      /* data buffer instead of the table */
#define ACSR0       (0x3d0 / 4)
#define ACSR1       (0x3d4 / 4)

static void rcar_mlb_memory_access(RCarMLBState *s, uint32_t madr)
{
    uint32_t *data = &s->regs[MDAT0];
    int i;

    if (madr & MADR_TB) {
        uint8_t *byte = &s->dbr[madr % RCAR_MLB_DBR_SIZE];

        if (madr & MADR_WNR) {
            *byte = data[0];
        } else {
            data[0] = *byte;
        }
    } else {
        uint32_t *row = s->ctr[madr % RCAR_MLB_CTR_ROWS];

        for (i = 0; i < 4; i++) {
            if (madr & MADR_WNR) {
                uint32_t mask = s->regs[MDWE0 + i];

                row[i] = (row[i] & ~mask) | (data[i] & mask);
            } else {
                data[i] = row[i];
            }
        }
    }
    s->regs[MCTL] |= MCTL_XCMP;
}

static uint64_t rcar_mlb_read(void *opaque, hwaddr offset, unsigned size)
{
    RCarMLBState *s = opaque;

    return s->regs[offset / 4];
}

static void rcar_mlb_write(void *opaque, hwaddr offset, uint64_t value,
                           unsigned size)
{
    RCarMLBState *s = opaque;
    hwaddr reg = offset / 4;

    switch (reg) {
    case MLBC0:
        s->regs[reg] = value & ~MLBC0_MLBLK;
        break;
    case MS0:
    case MS1:
    case HCER0 ... HCBR1:
    case ACSR0:
    case ACSR1:
        /* Status that nothing here ever raises */
        break;
    case MADR:
        s->regs[reg] = value;
        rcar_mlb_memory_access(s, value);
        break;
    default:
        s->regs[reg] = value;
        break;
    }
}

static const MemoryRegionOps rcar_mlb_ops = {
    .read = rcar_mlb_read,
    .write = rcar_mlb_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid.min_access_size = 4,
    .valid.max_access_size = 4,
};

static void rcar_mlb_reset_hold(Object *obj, ResetType type)
{
    RCarMLBState *s = RCAR_MLB(obj);

    memset(s->regs, 0, sizeof(s->regs));
    memset(s->ctr, 0, sizeof(s->ctr));
    memset(s->dbr, 0, sizeof(s->dbr));
}

static void rcar_mlb_init(Object *obj)
{
    RCarMLBState *s = RCAR_MLB(obj);

    memory_region_init_io(&s->iomem, obj, &rcar_mlb_ops, s, TYPE_RCAR_MLB,
                          RCAR_MLB_SIZE);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->iomem);
}

static const VMStateDescription vmstate_rcar_mlb = {
    .name = "rcar-mlb",
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32_ARRAY(regs, RCarMLBState, RCAR_MLB_SIZE / 4),
        VMSTATE_UINT32_2DARRAY(ctr, RCarMLBState, RCAR_MLB_CTR_ROWS, 4),
        VMSTATE_UINT8_ARRAY(dbr, RCarMLBState, RCAR_MLB_DBR_SIZE),
        VMSTATE_END_OF_LIST()
    },
};

static void rcar_mlb_class_init(ObjectClass *klass, const void *data)
{
    DEVICE_CLASS(klass)->vmsd = &vmstate_rcar_mlb;
    DEVICE_CLASS(klass)->user_creatable = false;
    RESETTABLE_CLASS(klass)->phases.hold = rcar_mlb_reset_hold;
}

static const TypeInfo rcar_mlb_info = {
    .name = TYPE_RCAR_MLB,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(RCarMLBState),
    .instance_init = rcar_mlb_init,
    .class_init = rcar_mlb_class_init,
};

static void rcar_mlb_register_types(void)
{
    type_register_static(&rcar_mlb_info);
}
type_init(rcar_mlb_register_types)
