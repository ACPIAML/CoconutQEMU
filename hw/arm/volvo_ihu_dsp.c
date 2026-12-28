/*
 * Volvo SPA+ IHU: sounds of the audio DSP
 *
 * A DSP next to the sub-CPU mixes short recordings into what is playing, such
 * as the click when a button on the screen is tapped. Windows CE does not play
 * these, but asks for them by number. The unit keeps them for the DSP on the
 * eMMC, outside of the partitions:
 *
 *   0 "FGHD", 4 size of the header, 20 number of recordings,
 *   24- for each: offset from the end of the header, size
 *
 * All values are little endian. The recordings are 16-bit stereo.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "qemu/osdep.h"
#include "qemu/audio.h"
#include "qemu/bswap.h"
#include "qemu/error-report.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "qemu/units.h"
#include "qapi/error.h"
#include "hw/arm/volvo_ihu.h"
#include "hw/core/qdev-properties.h"
#include "hw/core/sysbus.h"
#include "system/block-backend.h"

#define SOUNDS_EMMC_OFFSET  (11796480ULL * 512)
#define SOUNDS_MAX_SIZE     (64 * MiB)
#define SOUNDS_MAGIC        "FGHD"
#define SOUNDS_HEADER_SIZE  4
#define SOUNDS_COUNT        20
#define SOUNDS_TABLE        24
#define SOUNDS_RATE         48000
#define FRAME_SIZE          4

/*
 * The numbers of the touch sounds. The DSP's program is not available, so it
 * is not known for sure how it finds the recording. There are ten touch sounds
 * and the file starts with ten recordings of the same kind, some of which are
 * silent. Taking the first one for number 1 gives a click for 3 and 6, which
 * the guest asks for when buttons are tapped. Otherwise both would be silent.
 */
#define TOUCH_SOUND_FIRST   1
#define TOUCH_SOUND_LAST    10

struct IHUDSPState {
    SysBusDevice parent_obj;

    AudioBackend *audio_be;
    SWVoiceOut *voice;
    char *path;
    uint8_t *file;
    const uint8_t *data;    /* what is left to play */
    size_t len;
};
OBJECT_DECLARE_SIMPLE_TYPE(IHUDSPState, IHU_DSP)

static void ihu_dsp_play(void *opaque, int avail)
{
    IHUDSPState *s = opaque;

    while (s->len && avail >= FRAME_SIZE) {
        size_t len = QEMU_ALIGN_DOWN(MIN(avail, s->len), FRAME_SIZE);
        size_t done = audio_be_write(s->audio_be, s->voice, (void *)s->data,
                                     len);

        if (!done) {
            return;
        }
        s->data += done;
        s->len -= done;
        avail -= done;
    }
    if (!s->len) {
        audio_be_set_active_out(s->audio_be, s->voice, false);
    }
}

void volvo_ihu_dsp_sound(DeviceState *dev, unsigned number)
{
    IHUDSPState *s = IHU_DSP(dev);
    const uint8_t *entry;

    if (number < TOUCH_SOUND_FIRST || number > TOUCH_SOUND_LAST) {
        qemu_log_mask(LOG_UNIMP, "DSP: sound %02x\n", number);
        return;
    }
    if (!s->file) {
        warn_report_once("no sound for taps: the eMMC has none");
        return;
    }
    number -= TOUCH_SOUND_FIRST;
    if (!s->voice || number >= ldl_le_p(s->file + SOUNDS_COUNT)) {
        return;
    }
    entry = s->file + SOUNDS_TABLE + number * 8;
    s->data = s->file + ldl_le_p(s->file + SOUNDS_HEADER_SIZE) +
              ldl_le_p(entry);
    s->len = QEMU_ALIGN_DOWN(ldl_le_p(entry + 4), FRAME_SIZE);
    audio_be_set_active_out(s->audio_be, s->voice, true);
}

/*
 * How much of the file the touch sounds need, or 0 if it has no sounds. The
 * start of the file must have room for the entries of these sounds.
 */
#define SOUNDS_START        (SOUNDS_TABLE + TOUCH_SOUND_LAST * 8)

static uint64_t ihu_dsp_sounds_size(const uint8_t *start)
{
    uint64_t header = ldl_le_p(start + SOUNDS_HEADER_SIZE);
    uint64_t count = ldl_le_p(start + SOUNDS_COUNT);
    uint64_t size = header;
    int i;

    if (memcmp(start, SOUNDS_MAGIC, 4) || count < TOUCH_SOUND_LAST ||
        SOUNDS_TABLE + count * 8 > header) {
        return 0;
    }
    for (i = 0; i < TOUCH_SOUND_LAST; i++) {
        const uint8_t *entry = start + SOUNDS_TABLE + i * 8;

        size = MAX(size, header + ldl_le_p(entry) + ldl_le_p(entry + 4));
    }
    return size <= SOUNDS_MAX_SIZE ? size : 0;
}

void volvo_ihu_dsp_read_emmc(DeviceState *dev, BlockBackend *blk)
{
    IHUDSPState *s = IHU_DSP(dev);
    uint8_t start[SOUNDS_START];
    g_autofree uint8_t *file = NULL;
    uint64_t size;

    if (s->file ||
        blk_pread(blk, SOUNDS_EMMC_OFFSET, sizeof(start), start, 0) < 0) {
        return;
    }
    size = ihu_dsp_sounds_size(start);
    if (!size) {
        return;
    }
    file = g_malloc(size);
    if (blk_pread(blk, SOUNDS_EMMC_OFFSET, size, file, 0) >= 0) {
        s->file = g_steal_pointer(&file);
    }
}

static void ihu_dsp_realize(DeviceState *dev, Error **errp)
{
    static const struct audsettings as = {
        .freq = SOUNDS_RATE,
        .nchannels = 2,
        .fmt = AUDIO_FORMAT_S16,
    };
    IHUDSPState *s = IHU_DSP(dev);

    if (!audio_be_check(&s->audio_be, errp)) {
        return;
    }
    if (s->path) {
        g_autoptr(GError) err = NULL;
        gsize size;
        uint64_t need;

        if (!g_file_get_contents(s->path, (char **)&s->file, &size, &err)) {
            error_setg(errp, "%s", err->message);
            return;
        }
        need = size < SOUNDS_START ? 0 : ihu_dsp_sounds_size(s->file);
        if (!need || need > size) {
            error_setg(errp, "%s is not a file with sounds", s->path);
            g_clear_pointer(&s->file, g_free);
            return;
        }
    }
    s->voice = audio_be_open_out(s->audio_be, NULL, "dsp", s, ihu_dsp_play,
                                 &as);
}

static void ihu_dsp_reset_hold(Object *obj, ResetType type)
{
    IHUDSPState *s = IHU_DSP(obj);

    s->len = 0;
    if (s->voice) {
        audio_be_set_active_out(s->audio_be, s->voice, false);
    }
}

static const Property ihu_dsp_properties[] = {
    DEFINE_AUDIO_PROPERTIES(IHUDSPState, audio_be),
    /* A file to use instead of the sounds on the eMMC */
    DEFINE_PROP_STRING("sounds", IHUDSPState, path),
};

static void ihu_dsp_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    dc->realize = ihu_dsp_realize;
    device_class_set_props(dc, ihu_dsp_properties);
    RESETTABLE_CLASS(klass)->phases.hold = ihu_dsp_reset_hold;
    /* Needs to be wired to the sub-CPU */
    dc->user_creatable = false;
}

static const TypeInfo ihu_dsp_info = {
    .name = TYPE_IHU_DSP,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(IHUDSPState),
    .class_init = ihu_dsp_class_init,
};

static void ihu_dsp_register_types(void)
{
    type_register_static(&ihu_dsp_info);
}
type_init(ihu_dsp_register_types)
