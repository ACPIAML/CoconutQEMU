/*
 * Renesas R-Car Gen2 sampling rate converters, as sound outputs
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#ifndef HW_AUDIO_RCAR_SOUND_H
#define HW_AUDIO_RCAR_SOUND_H

#include "hw/core/sysbus.h"
#include "qemu/audio.h"

#define TYPE_RCAR_SOUND "rcar-sound"
OBJECT_DECLARE_SIMPLE_TYPE(RCarSoundState, RCAR_SOUND)

#define RCAR_SOUND_STREAMS      10
#define RCAR_SOUND_REGS_SIZE    0x1000
#define RCAR_SOUND_PORT_SIZE    0x400
#define RCAR_SOUND_BUFFER       (128 * 1024)    /* a power of 2 */

typedef struct RCarSoundStream {
    RCarSoundState *sound;
    SWVoiceOut *voice;
    int freq;
    bool wide;              /* 32 bits for each sample, not 16 */

    bool running;
    bool playing;           /* the host gets data */
    int64_t last_time;      /* up to which data was requested (ns) */
    int64_t wanted;         /* bytes that are due */
    int64_t credit;         /* bytes the DMA controller may write now */

    uint32_t head;
    uint32_t used;
    uint8_t buffer[RCAR_SOUND_BUFFER];
} RCarSoundStream;

/*
 * MMIO regions: 0 is the registers, 1 the ports that data is written to.
 * GPIO outputs: "drq", one for each converter.
 */
struct RCarSoundState {
    SysBusDevice parent_obj;

    MemoryRegion iomem;
    MemoryRegion ports;
    qemu_irq drq[RCAR_SOUND_STREAMS];
    AudioBackend *audio_be;
    QEMUTimer *timer;

    uint32_t regs[RCAR_SOUND_REGS_SIZE / 4];
    RCarSoundStream stream[RCAR_SOUND_STREAMS];
};

#endif
