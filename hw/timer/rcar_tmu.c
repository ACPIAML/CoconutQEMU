/*
 * Renesas R-Car Gen2 timer unit (TMU)
 *
 * Three 32-bit down counters with auto-reload. Input capture is not modelled.
 *
 * Software uses a counter that wraps around at 32 bits as its clock, and reads
 * it all the time. That is done without the BQL.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "qemu/osdep.h"
#include "qemu/host-utils.h"
#include "qemu/log.h"
#include "qemu/main-loop.h"
#include "qemu/module.h"
#include "qemu/timer.h"
#include "hw/core/irq.h"
#include "hw/core/qdev-properties.h"
#include "hw/timer/rcar_tmu.h"
#include "migration/vmstate.h"

#define TSTR        0x04
#define CH_BASE     0x08
#define CH_SIZE     0x0c
#define TCOR        0x00
#define TCNT        0x04
#define TCR         0x08
#define   TCR_UNF       0x0100
#define   TCR_UNIE      0x0020
#define   TCR_TPSC      0x0007

static void rcar_tmu_update_irq(RCarTMUChannel *c)
{
    qemu_set_irq(c->irq, (c->tcr & TCR_UNF) && (c->tcr & TCR_UNIE));
}

static void rcar_tmu_underflow(void *opaque)
{
    RCarTMUChannel *c = opaque;

    c->tcr |= TCR_UNF;
    rcar_tmu_update_irq(c);
}

static uint32_t rcar_tmu_freq(RCarTMUState *s, RCarTMUChannel *c)
{
    static const uint16_t divisors[8] = { 4, 16, 64, 256, 1024, 4, 4, 4 };

    return s->freq / divisors[c->tcr & TCR_TPSC];
}

static uint32_t rcar_tmu_free_count(RCarTMUChannel *c)
{
    int64_t elapsed;

    if (!c->running) {
        return c->start_count;
    }
    elapsed = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) - c->start_time;
    return c->start_count - (uint32_t)muldiv64(elapsed, c->start_freq,
                                               NANOSECONDS_PER_SECOND);
}

/* Note a change of the counter. This needs the BQL. */
static void rcar_tmu_restart(RCarTMUState *s, unsigned n, uint32_t count,
                             bool running)
{
    RCarTMUChannel *c = &s->ch[n];

    seqlock_write_begin(&c->lock);
    c->start_count = count;
    c->start_time = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    c->start_freq = rcar_tmu_freq(s, c);
    c->running = running;
    seqlock_write_end(&c->lock);
}

static uint32_t rcar_tmu_count(RCarTMUChannel *c)
{
    unsigned seq;
    uint32_t count;

    if (qatomic_read(&c->tcor) != UINT32_MAX) {
        BQL_LOCK_GUARD();
        return ptimer_get_count(c->timer);
    }
    do {
        seq = seqlock_read_begin(&c->lock);
        count = rcar_tmu_free_count(c);
    } while (seqlock_read_retry(&c->lock, seq));
    return count;
}

static uint64_t rcar_tmu_read(void *opaque, hwaddr offset, unsigned size)
{
    RCarTMUState *s = opaque;
    unsigned n = (offset - CH_BASE) / CH_SIZE;

    if (offset >= CH_BASE && n < RCAR_TMU_CHANNELS &&
        (offset - CH_BASE) % CH_SIZE == TCNT) {
        return rcar_tmu_count(&s->ch[n]);
    }

    BQL_LOCK_GUARD();
    if (offset == TSTR) {
        return s->tstr;
    }
    if (offset >= CH_BASE && n < RCAR_TMU_CHANNELS) {
        RCarTMUChannel *c = &s->ch[n];

        switch ((offset - CH_BASE) % CH_SIZE) {
        case TCOR:
            return c->tcor;
        case TCR:
            return c->tcr;
        }
    }
    qemu_log_mask(LOG_UNIMP, "%s: offset 0x%" HWADDR_PRIx "\n", __func__,
                  offset);
    return 0;
}

static void rcar_tmu_write(void *opaque, hwaddr offset, uint64_t value,
                           unsigned size)
{
    RCarTMUState *s = opaque;
    unsigned n = (offset - CH_BASE) / CH_SIZE;
    uint32_t count;

    BQL_LOCK_GUARD();
    if (offset == TSTR) {
        for (n = 0; n < RCAR_TMU_CHANNELS; n++) {
            ptimer_state *t = s->ch[n].timer;

            if ((value ^ s->tstr) & (1 << n)) {
                count = rcar_tmu_count(&s->ch[n]);
                rcar_tmu_restart(s, n, count, value & (1 << n));
                ptimer_transaction_begin(t);
                if (value & (1 << n)) {
                    ptimer_run(t, 0);
                } else {
                    ptimer_stop(t);
                }
                ptimer_transaction_commit(t);
            }
        }
        s->tstr = value & 7;
        return;
    }
    if (offset >= CH_BASE && n < RCAR_TMU_CHANNELS) {
        RCarTMUChannel *c = &s->ch[n];

        count = rcar_tmu_count(c);
        ptimer_transaction_begin(c->timer);
        switch ((offset - CH_BASE) % CH_SIZE) {
        case TCOR:
            rcar_tmu_restart(s, n, count, s->tstr & (1 << n));
            qatomic_set(&c->tcor, value);
            ptimer_set_limit(c->timer, c->tcor, 0);
            break;
        case TCNT:
            ptimer_set_count(c->timer, (uint32_t)value);
            rcar_tmu_restart(s, n, value, s->tstr & (1 << n));
            break;
        case TCR:
            /* UNF can only be cleared by software */
            c->tcr = value & (c->tcr | ~TCR_UNF) & 0xffff;
            if (rcar_tmu_freq(s, c) != c->start_freq) {
                ptimer_set_freq(c->timer, rcar_tmu_freq(s, c));
                rcar_tmu_restart(s, n, count, s->tstr & (1 << n));
            }
            rcar_tmu_update_irq(c);
            break;
        }
        ptimer_transaction_commit(c->timer);
        return;
    }
    qemu_log_mask(LOG_UNIMP, "%s: offset 0x%" HWADDR_PRIx " value 0x%" PRIx64
                  "\n", __func__, offset, value);
}

static const MemoryRegionOps rcar_tmu_ops = {
    .read = rcar_tmu_read,
    .write = rcar_tmu_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid.min_access_size = 1,
    .valid.max_access_size = 4,
};

static void rcar_tmu_reset_hold(Object *obj, ResetType type)
{
    RCarTMUState *s = RCAR_TMU(obj);
    int n;

    s->tstr = 0;
    for (n = 0; n < RCAR_TMU_CHANNELS; n++) {
        RCarTMUChannel *c = &s->ch[n];

        c->tcor = UINT32_MAX;
        c->tcr = 0;
        ptimer_transaction_begin(c->timer);
        ptimer_stop(c->timer);
        ptimer_set_limit(c->timer, c->tcor, 1);
        ptimer_set_freq(c->timer, rcar_tmu_freq(s, c));
        ptimer_transaction_commit(c->timer);
        rcar_tmu_restart(s, n, c->tcor, false);
    }
}

static void rcar_tmu_realize(DeviceState *dev, Error **errp)
{
    RCarTMUState *s = RCAR_TMU(dev);
    SysBusDevice *sbd = SYS_BUS_DEVICE(dev);
    int n;

    memory_region_init_io(&s->iomem, OBJECT(s), &rcar_tmu_ops, s,
                          TYPE_RCAR_TMU, 0x30);
    memory_region_enable_lockless_io(&s->iomem);
    sysbus_init_mmio(sbd, &s->iomem);
    for (n = 0; n < RCAR_TMU_CHANNELS; n++) {
        seqlock_init(&s->ch[n].lock);
        sysbus_init_irq(sbd, &s->ch[n].irq);
        s->ch[n].timer = ptimer_init(rcar_tmu_underflow, &s->ch[n],
                                     PTIMER_POLICY_WRAP_AFTER_ONE_PERIOD |
                                     PTIMER_POLICY_NO_IMMEDIATE_TRIGGER |
                                     PTIMER_POLICY_NO_IMMEDIATE_RELOAD |
                                     PTIMER_POLICY_NO_COUNTER_ROUND_DOWN);
    }
}

static const Property rcar_tmu_properties[] = {
    DEFINE_PROP_UINT32("clock-frequency", RCarTMUState, freq, 10000000),
};

static const VMStateDescription vmstate_rcar_tmu_channel = {
    .name = "rcar-tmu-channel",
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_PTIMER(timer, RCarTMUChannel),
        VMSTATE_UINT32(tcor, RCarTMUChannel),
        VMSTATE_UINT16(tcr, RCarTMUChannel),
        VMSTATE_BOOL(running, RCarTMUChannel),
        VMSTATE_UINT32(start_count, RCarTMUChannel),
        VMSTATE_UINT32(start_freq, RCarTMUChannel),
        VMSTATE_INT64(start_time, RCarTMUChannel),
        VMSTATE_END_OF_LIST()
    },
};

static const VMStateDescription vmstate_rcar_tmu = {
    .name = "rcar-tmu",
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT8(tstr, RCarTMUState),
        VMSTATE_STRUCT_ARRAY(ch, RCarTMUState, RCAR_TMU_CHANNELS, 1,
                             vmstate_rcar_tmu_channel, RCarTMUChannel),
        VMSTATE_END_OF_LIST()
    },
};

static void rcar_tmu_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    dc->realize = rcar_tmu_realize;
    dc->vmsd = &vmstate_rcar_tmu;
    dc->user_creatable = false;
    RESETTABLE_CLASS(klass)->phases.hold = rcar_tmu_reset_hold;
    device_class_set_props(dc, rcar_tmu_properties);
}

static const TypeInfo rcar_tmu_info = {
    .name = TYPE_RCAR_TMU,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(RCarTMUState),
    .class_init = rcar_tmu_class_init,
};

static void rcar_tmu_register_types(void)
{
    type_register_static(&rcar_tmu_info);
}
type_init(rcar_tmu_register_types)
