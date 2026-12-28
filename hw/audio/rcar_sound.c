/*
 * Renesas R-Car Gen2 sampling rate converters, as sound outputs
 *
 * What is played goes by DMA to a sampling rate converter (SRC), and from
 * there to a serial interface. Here each converter that gets data is a stream
 * for the host, which converts the rate and mixes them. Where the serial
 * interfaces send them is not modelled, and neither is recording.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "qemu/timer.h"
#include "hw/audio/rcar_sound.h"
#include "hw/core/irq.h"
#include "hw/core/qdev-properties.h"
#include "migration/vmstate.h"

/* Registers of a converter, two groups */
#define SRC_CTRL(n)     (0x010 + (n) * 0x20)
#define   CTRL_START        0x01
#define SRC_ADINR(n)    (0x214 + (n) * 0x40)
#define   ADINR_BITS_SHIFT  16
#define   ADINR_16_BITS     8
#define SRC_IFSCR(n)    (0x21c + (n) * 0x40)
#define   IFSCR_IFSVR       1
#define SRC_IFSVR(n)    (0x220 + (n) * 0x40)
#define   IFSVR_ONE         0x400000    /* equal rates */

#define OUTPUT_RATE     48000
#define MIN_RATE        4000
#define MAX_RATE        192000

/*
 * The guest refills one half of a buffer of about 20 ms while the other half
 * is read. So read at a steady pace, and not when the host wants data. If
 * time was lost, catch up at no more than twice the speed.
 */
#define TICK_NS         (2 * SCALE_MS)
#define MAX_BACKLOG_NS  (100 * SCALE_MS)

/* What is kept to bridge delays, and when it has become too much */
#define PREFILL_MS      40
#define MAX_FILL_MS     160

static unsigned rcar_sound_frame_size(RCarSoundStream *t)
{
    return t->wide ? 8 : 4;
}

static int64_t rcar_sound_bytes(RCarSoundStream *t, int64_t ns)
{
    return muldiv64(ns, t->freq, NANOSECONDS_PER_SECOND) *
           rcar_sound_frame_size(t);
}

static void rcar_sound_host_wants(void *opaque, int avail)
{
    RCarSoundStream *t = opaque;
    AudioBackend *be = t->sound->audio_be;

    while (t->used && avail > 0) {
        uint32_t len = MIN(MIN(t->used, avail), RCAR_SOUND_BUFFER - t->head);
        size_t done;

        len -= len % rcar_sound_frame_size(t);
        done = len ? audio_be_write(be, t->voice, t->buffer + t->head, len) : 0;
        if (!done) {
            break;
        }
        t->head = (t->head + done) % RCAR_SOUND_BUFFER;
        t->used -= done;
        avail -= done;
    }
    if (t->used < rcar_sound_frame_size(t)) {
        /* Collect some data before going on */
        t->playing = false;
        t->used = 0;
        audio_be_set_active_out(be, t->voice, false);
    }
}

static void rcar_sound_play(RCarSoundStream *t)
{
    if (!t->playing && t->used && t->voice) {
        t->playing = true;
        audio_be_set_active_out(t->sound->audio_be, t->voice, true);
    }
}

static void rcar_sound_discard(RCarSoundStream *t)
{
    t->head = 0;
    t->used = 0;
    if (t->playing) {
        t->playing = false;
        audio_be_set_active_out(t->sound->audio_be, t->voice, false);
    }
}

static void rcar_sound_set_format(RCarSoundState *s, int n)
{
    RCarSoundStream *t = &s->stream[n];
    g_autofree char *name = g_strdup_printf("src%d", n);
    uint32_t bits = extract32(s->regs[SRC_ADINR(n) / 4], ADINR_BITS_SHIFT, 5);
    uint32_t ratio = s->regs[SRC_IFSVR(n) / 4];
    struct audsettings as = { .nchannels = 2 };

    as.freq = OUTPUT_RATE;
    if ((s->regs[SRC_IFSCR(n) / 4] & IFSCR_IFSVR) && ratio) {
        as.freq = ((uint64_t)ratio * OUTPUT_RATE + IFSVR_ONE / 2) / IFSVR_ONE;
        as.freq = MIN(MAX(as.freq, MIN_RATE), MAX_RATE);
    }
    as.fmt = bits == ADINR_16_BITS ? AUDIO_FORMAT_S16 : AUDIO_FORMAT_S32;
    if (t->freq == as.freq && t->wide == (as.fmt == AUDIO_FORMAT_S32)) {
        return;
    }
    rcar_sound_discard(t);
    t->freq = as.freq;
    t->wide = as.fmt == AUDIO_FORMAT_S32;
    t->wanted = 0;
    t->credit = 0;
    if (s->audio_be) {
        t->voice = audio_be_open_out(s->audio_be, t->voice, name, t,
                                     rcar_sound_host_wants, &as);
    }
}

static void rcar_sound_tick(void *opaque)
{
    RCarSoundState *s = opaque;
    int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    bool any = false;
    int n;

    for (n = 0; n < RCAR_SOUND_STREAMS; n++) {
        RCarSoundStream *t = &s->stream[n];
        int64_t due;

        if (!t->running) {
            continue;
        }
        any = true;
        /* Do not lose the fractions of a frame */
        due = rcar_sound_bytes(t, now) - rcar_sound_bytes(t, t->last_time);
        t->last_time = now;
        t->wanted = MIN(t->wanted + due, rcar_sound_bytes(t, MAX_BACKLOG_NS));
        t->credit = MIN(t->wanted, rcar_sound_bytes(t, 2 * TICK_NS));
        if (t->credit >= 4) {
            qemu_irq_raise(s->drq[n]);
        }
    }
    if (any) {
        timer_mod(s->timer, now + TICK_NS);
    }
}

static void rcar_sound_update(RCarSoundState *s, int n)
{
    RCarSoundStream *t = &s->stream[n];
    bool run = s->regs[SRC_CTRL(n) / 4] & CTRL_START;

    if (run == t->running) {
        return;
    }
    t->running = run;
    t->wanted = 0;
    t->credit = 0;
    if (run) {
        rcar_sound_set_format(s, n);
        t->last_time = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
        if (!timer_pending(s->timer)) {
            timer_mod(s->timer, t->last_time + TICK_NS);
        }
    } else {
        qemu_irq_lower(s->drq[n]);
        /* Short sounds may not have reached the prefill */
        rcar_sound_play(t);
    }
}

static uint64_t rcar_sound_read(void *opaque, hwaddr offset, unsigned size)
{
    RCarSoundState *s = opaque;

    return s->regs[offset / 4];
}

static void rcar_sound_write(void *opaque, hwaddr offset, uint64_t value,
                             unsigned size)
{
    RCarSoundState *s = opaque;
    int n;

    s->regs[offset / 4] = value;
    for (n = 0; n < RCAR_SOUND_STREAMS; n++) {
        if (offset == SRC_CTRL(n)) {
            rcar_sound_update(s, n);
        } else if (s->stream[n].running &&
                   (offset == SRC_ADINR(n) || offset == SRC_IFSCR(n) ||
                    offset == SRC_IFSVR(n))) {
            rcar_sound_set_format(s, n);
        }
    }
}

static const MemoryRegionOps rcar_sound_ops = {
    .read = rcar_sound_read,
    .write = rcar_sound_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .impl.min_access_size = 4,
    .impl.max_access_size = 4,
};

static uint64_t rcar_sound_port_read(void *opaque, hwaddr offset,
                                     unsigned size)
{
    qemu_log_mask(LOG_UNIMP, "%s: offset 0x%" HWADDR_PRIx "\n", __func__,
                  offset);
    return 0;
}

static void rcar_sound_port_write(void *opaque, hwaddr offset, uint64_t value,
                                  unsigned size)
{
    RCarSoundState *s = opaque;
    int n = offset / RCAR_SOUND_PORT_SIZE;
    RCarSoundStream *t = &s->stream[n];

    if (!t->running) {
        qemu_log_mask(LOG_GUEST_ERROR, "%s: converter %d is off\n", __func__,
                      n);
        return;
    }
    if (t->voice) {
        /* The host is too slow: drop the oldest data */
        if (t->used + 4 > rcar_sound_bytes(t, MAX_FILL_MS * SCALE_MS)) {
            uint32_t drop = t->used - rcar_sound_bytes(t, PREFILL_MS *
                                                       SCALE_MS);

            drop -= drop % rcar_sound_frame_size(t);
            t->head = (t->head + drop) % RCAR_SOUND_BUFFER;
            t->used -= drop;
        }
        stl_he_p(t->buffer + (t->head + t->used) % RCAR_SOUND_BUFFER, value);
        t->used += 4;
        if (t->used >= rcar_sound_bytes(t, PREFILL_MS * SCALE_MS)) {
            rcar_sound_play(t);
        }
    }
    t->wanted -= 4;
    t->credit -= 4;
    if (t->credit < 4) {
        qemu_irq_lower(s->drq[n]);
    }
}

static const MemoryRegionOps rcar_sound_port_ops = {
    .read = rcar_sound_port_read,
    .write = rcar_sound_port_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid.min_access_size = 4,
    .valid.max_access_size = 4,
};

static void rcar_sound_reset_hold(Object *obj, ResetType type)
{
    RCarSoundState *s = RCAR_SOUND(obj);
    int n;

    memset(s->regs, 0, sizeof(s->regs));
    timer_del(s->timer);
    for (n = 0; n < RCAR_SOUND_STREAMS; n++) {
        s->stream[n].running = false;
        rcar_sound_discard(&s->stream[n]);
        qemu_irq_lower(s->drq[n]);
    }
}

static void rcar_sound_realize(DeviceState *dev, Error **errp)
{
    RCarSoundState *s = RCAR_SOUND(dev);
    int n;

    if (!audio_be_check(&s->audio_be, errp)) {
        return;
    }
    for (n = 0; n < RCAR_SOUND_STREAMS; n++) {
        s->stream[n].sound = s;
    }
    s->timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, rcar_sound_tick, s);

    memory_region_init_io(&s->iomem, OBJECT(s), &rcar_sound_ops, s,
                          TYPE_RCAR_SOUND, RCAR_SOUND_REGS_SIZE);
    sysbus_init_mmio(SYS_BUS_DEVICE(dev), &s->iomem);
    memory_region_init_io(&s->ports, OBJECT(s), &rcar_sound_port_ops, s,
                          TYPE_RCAR_SOUND "-ports",
                          RCAR_SOUND_STREAMS * RCAR_SOUND_PORT_SIZE);
    /* Data arrives as an effect of the timer or a write to the registers */
    s->ports.disable_reentrancy_guard = true;
    sysbus_init_mmio(SYS_BUS_DEVICE(dev), &s->ports);
    qdev_init_gpio_out_named(dev, s->drq, "drq", RCAR_SOUND_STREAMS);
}

static const Property rcar_sound_properties[] = {
    DEFINE_AUDIO_PROPERTIES(RCarSoundState, audio_be),
};

static int rcar_sound_post_load(void *opaque, int version_id)
{
    RCarSoundState *s = opaque;
    int n;

    for (n = 0; n < RCAR_SOUND_STREAMS; n++) {
        RCarSoundStream *t = &s->stream[n];
        RCarSoundStream loaded = *t;

        if (t->head >= RCAR_SOUND_BUFFER || t->used > RCAR_SOUND_BUFFER) {
            return -EINVAL;
        }
        if (t->running || t->used) {
            /* This may open the host's output again, and forget the data */
            rcar_sound_set_format(s, n);
            t->head = loaded.head;
            t->used = loaded.used;
            t->wanted = loaded.wanted;
            t->credit = loaded.credit;
            rcar_sound_play(t);
        }
    }
    return 0;
}

static const VMStateDescription vmstate_rcar_sound_stream = {
    .name = "rcar-sound-stream",
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_BOOL(running, RCarSoundStream),
        VMSTATE_INT64(last_time, RCarSoundStream),
        VMSTATE_INT64(wanted, RCarSoundStream),
        VMSTATE_INT64(credit, RCarSoundStream),
        VMSTATE_UINT32(head, RCarSoundStream),
        VMSTATE_UINT32(used, RCarSoundStream),
        VMSTATE_BUFFER(buffer, RCarSoundStream),
        VMSTATE_END_OF_LIST()
    },
};

static const VMStateDescription vmstate_rcar_sound = {
    .name = "rcar-sound",
    .version_id = 1,
    .minimum_version_id = 1,
    .post_load = rcar_sound_post_load,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32_ARRAY(regs, RCarSoundState, RCAR_SOUND_REGS_SIZE / 4),
        VMSTATE_TIMER_PTR(timer, RCarSoundState),
        VMSTATE_STRUCT_ARRAY(stream, RCarSoundState, RCAR_SOUND_STREAMS, 1,
                             vmstate_rcar_sound_stream, RCarSoundStream),
        VMSTATE_END_OF_LIST()
    },
};

static void rcar_sound_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    dc->realize = rcar_sound_realize;
    dc->vmsd = &vmstate_rcar_sound;
    dc->user_creatable = false;
    device_class_set_props(dc, rcar_sound_properties);
    RESETTABLE_CLASS(klass)->phases.hold = rcar_sound_reset_hold;
}

static const TypeInfo rcar_sound_info = {
    .name = TYPE_RCAR_SOUND,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(RCarSoundState),
    .class_init = rcar_sound_class_init,
};

static void rcar_sound_register_types(void)
{
    type_register_static(&rcar_sound_info);
}
type_init(rcar_sound_register_types)
