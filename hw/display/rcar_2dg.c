/*
 * Renesas R-Car Gen2 2D graphics engine (2DG)
 *
 * The engine runs a display list from memory and interrupts when it reaches
 * the end. Only the commands that control the list are implemented: a list
 * that draws ends early, as if it had been completed, and draws nothing.
 * There is no public documentation, this follows what the Volvo IHU's display
 * driver does.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/main-loop.h"
#include "qemu/module.h"
#include "hw/core/irq.h"
#include "hw/display/rcar_2dg.h"
#include "system/address-spaces.h"
#include "migration/vmstate.h"

#define SCLR        (0x00 / 4)
#define   SCLR_SRES     (1u << 31)
#define   SCLR_RS       (1u << 0)
#define SR          (0x04 / 4)
#define   SR_TRA        (1u << 0)   /* end of the list */
#define   SR_CER        (1u << 2)   /* command error */
#define SRCR        (0x08 / 4)
#define IER         (0x0c / 4)
#define DLSAR       (0x48 / 4)
#define ADREXTR     (0x6c / 4)      /* top bits of list addresses */
#define   ADREXTR_MASK  0xe0000000

/* The top byte of a command */
#define CMD_TRAP    0x00
#define CMD_WPR     0x18
#define CMD_JUMP    0x28
#define CMD_GOSUB   0x30
#define CMD_RET     0x38

#define MAX_COMMANDS    1000000
#define MAX_DEPTH       16

static void rcar_2dg_update_irq(RCar2DGState *s)
{
    qemu_set_irq(s->irq, !!(s->regs[SR] & s->regs[IER]));
}

static uint32_t rcar_2dg_address(RCar2DGState *s, uint32_t addr)
{
    return (addr & ~ADREXTR_MASK) | (s->regs[ADREXTR] & ADREXTR_MASK);
}

static uint32_t rcar_2dg_fetch(uint32_t *pc)
{
    uint32_t value = address_space_ldl_le(&address_space_memory, *pc,
                                          MEMTXATTRS_UNSPECIFIED, NULL);

    *pc += 4;
    return value;
}

/* Registers that a list may set: not those that control the engine */
static void rcar_2dg_write_parameters(RCar2DGState *s, uint32_t *pc)
{
    uint32_t target = rcar_2dg_fetch(pc);
    unsigned reg = extract32(target, 2, 10);
    int count = extract32(target, 16, 8) + 1;

    for (; count > 0; count--, reg++) {
        uint32_t value = rcar_2dg_fetch(pc);

        if (reg >= DLSAR && reg < ARRAY_SIZE(s->regs)) {
            s->regs[reg] = value;
        }
    }
}

/* Returns the status flag to end with */
static uint32_t rcar_2dg_run_list(RCar2DGState *s)
{
    uint32_t stack[MAX_DEPTH];
    uint32_t pc = rcar_2dg_address(s, s->regs[DLSAR]);
    unsigned depth = 0;
    int i;

    for (i = 0; i < MAX_COMMANDS; i++) {
        uint32_t cmd = rcar_2dg_fetch(&pc);
        uint32_t target;

        switch (cmd >> 24) {
        case CMD_TRAP:
            return SR_TRA;
        case CMD_WPR:
            rcar_2dg_write_parameters(s, &pc);
            break;
        case CMD_JUMP:
            pc = rcar_2dg_address(s, rcar_2dg_fetch(&pc));
            break;
        case CMD_GOSUB:
            target = rcar_2dg_address(s, rcar_2dg_fetch(&pc));
            if (depth == MAX_DEPTH) {
                qemu_log_mask(LOG_GUEST_ERROR, "2DG: calls nested too deep\n");
                return SR_CER;
            }
            stack[depth++] = pc;
            pc = target;
            break;
        case CMD_RET:
            if (!depth) {
                qemu_log_mask(LOG_GUEST_ERROR, "2DG: return without a call\n");
                return SR_CER;
            }
            pc = stack[--depth];
            break;
        default:
            qemu_log_mask(LOG_UNIMP, "2DG: command %08x at %08x\n",
                          cmd, pc - 4);
            return SR_TRA;
        }
    }
    qemu_log_mask(LOG_GUEST_ERROR, "2DG: endless list\n");
    return SR_CER;
}

static void rcar_2dg_run(void *opaque)
{
    RCar2DGState *s = opaque;

    if (s->regs[SCLR] & SCLR_RS) {
        s->regs[SR] |= rcar_2dg_run_list(s);
        s->regs[SCLR] &= ~SCLR_RS;
        rcar_2dg_update_irq(s);
    }
}

static uint64_t rcar_2dg_read(void *opaque, hwaddr offset, unsigned size)
{
    RCar2DGState *s = opaque;

    return s->regs[offset / 4];
}

static void rcar_2dg_write(void *opaque, hwaddr offset, uint64_t value,
                           unsigned size)
{
    RCar2DGState *s = opaque;

    switch (offset / 4) {
    case SCLR:
        s->regs[SCLR] = value;
        if (value & SCLR_SRES) {
            s->regs[SCLR] &= ~SCLR_RS;
            s->regs[SR] = 0;
        } else if (value & SCLR_RS) {
            qemu_bh_schedule(s->bh);
        }
        break;
    case SR:
        return;
    case SRCR:
        s->regs[SR] &= ~value;
        break;
    default:
        s->regs[offset / 4] = value;
        break;
    }
    rcar_2dg_update_irq(s);
}

static const MemoryRegionOps rcar_2dg_ops = {
    .read = rcar_2dg_read,
    .write = rcar_2dg_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid.min_access_size = 4,
    .valid.max_access_size = 4,
};

static void rcar_2dg_reset_hold(Object *obj, ResetType type)
{
    RCar2DGState *s = RCAR_2DG(obj);

    qemu_bh_cancel(s->bh);
    memset(s->regs, 0, sizeof(s->regs));
    rcar_2dg_update_irq(s);
}

static void rcar_2dg_realize(DeviceState *dev, Error **errp)
{
    RCar2DGState *s = RCAR_2DG(dev);

    memory_region_init_io(&s->iomem, OBJECT(s), &rcar_2dg_ops, s,
                          TYPE_RCAR_2DG, RCAR_2DG_SIZE);
    sysbus_init_mmio(SYS_BUS_DEVICE(dev), &s->iomem);
    sysbus_init_irq(SYS_BUS_DEVICE(dev), &s->irq);
    s->bh = qemu_bh_new_guarded(rcar_2dg_run, s, &dev->mem_reentrancy_guard);
}

static int rcar_2dg_post_load(void *opaque, int version_id)
{
    RCar2DGState *s = opaque;

    /* The bottom half has still to run */
    if (s->regs[SCLR] & SCLR_RS) {
        qemu_bh_schedule(s->bh);
    }
    return 0;
}

static const VMStateDescription vmstate_rcar_2dg = {
    .name = "rcar-2dg",
    .version_id = 1,
    .minimum_version_id = 1,
    .post_load = rcar_2dg_post_load,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32_ARRAY(regs, RCar2DGState, RCAR_2DG_SIZE / 4),
        VMSTATE_END_OF_LIST()
    },
};

static void rcar_2dg_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    dc->realize = rcar_2dg_realize;
    dc->vmsd = &vmstate_rcar_2dg;
    dc->user_creatable = false;
    RESETTABLE_CLASS(klass)->phases.hold = rcar_2dg_reset_hold;
}

static const TypeInfo rcar_2dg_info = {
    .name = TYPE_RCAR_2DG,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(RCar2DGState),
    .class_init = rcar_2dg_class_init,
};

static void rcar_2dg_register_types(void)
{
    type_register_static(&rcar_2dg_info);
}
type_init(rcar_2dg_register_types)
