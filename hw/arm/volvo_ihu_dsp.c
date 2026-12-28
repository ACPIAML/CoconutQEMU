/*
 * Volvo SPA+ IHU: sounds of the audio DSP
 *
 * A DSP next to the sub-CPU mixes short recordings into what is playing, such
 * as the click when a button on the screen is tapped. Windows CE does not play
 * these, but asks for them by number. They are in a file that the unit keeps
 * for the DSP:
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
#include "qemu/datadir.h"
#include "qemu/error-report.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "qapi/error.h"
#include "hw/arm/volvo_ihu.h"
#include "hw/core/qdev-properties.h"
#include "hw/core/sysbus.h"

#define SOUNDS_FILE         "FG_PCM.bin"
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
    gsize file_size;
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
        warn_report_once("no sound for taps: %s was not found", SOUNDS_FILE);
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

static bool ihu_dsp_file_valid(const uint8_t *file, uint64_t size)
{
    uint64_t header, count, i;

    if (size < SOUNDS_TABLE || memcmp(file, SOUNDS_MAGIC, 4)) {
        return false;
    }
    header = ldl_le_p(file + SOUNDS_HEADER_SIZE);
    count = ldl_le_p(file + SOUNDS_COUNT);
    if (header > size || SOUNDS_TABLE + count * 8 > header) {
        return false;
    }
    for (i = 0; i < count; i++) {
        const uint8_t *entry = file + SOUNDS_TABLE + i * 8;

        if (header + ldl_le_p(entry) + ldl_le_p(entry + 4) > size) {
            return false;
        }
    }
    return true;
}

static void ihu_dsp_realize(DeviceState *dev, Error **errp)
{
    static const struct audsettings as = {
        .freq = SOUNDS_RATE,
        .nchannels = 2,
        .fmt = AUDIO_FORMAT_S16,
    };
    IHUDSPState *s = IHU_DSP(dev);
    g_autofree char *path = s->path ? g_strdup(s->path) :
                            qemu_find_file(QEMU_FILE_TYPE_BIOS, SOUNDS_FILE);
    g_autoptr(GError) err = NULL;

    if (!audio_be_check(&s->audio_be, errp)) {
        return;
    }
    if (path) {
        if (!g_file_get_contents(path, (char **)&s->file, &s->file_size,
                                 &err)) {
            error_setg(errp, "%s", err->message);
            return;
        }
        if (!ihu_dsp_file_valid(s->file, s->file_size)) {
            error_setg(errp, "%s is not a file with sounds", path);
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
