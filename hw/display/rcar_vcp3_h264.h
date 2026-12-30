/*
 * H.264 pictures of the Renesas video decoder (VCP3)
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#ifndef HW_DISPLAY_RCAR_VCP3_H264_H
#define HW_DISPLAY_RCAR_VCP3_H264_H

/* A list of registers for one stage: items of four words, {tag, reg, hi, lo} */
typedef struct RCarVCP3List {
    const uint32_t *words;
    uint32_t size;              /* in bytes */
} RCarVCP3List;

#define RCAR_VCP3_NOP   0x10

static inline const uint32_t *rcar_vcp3_item(RCarVCP3List list, uint32_t reg)
{
    uint32_t i;

    for (i = 0; i + 4 <= list.size / 4; i += 4) {
        if (list.words[i] != RCAR_VCP3_NOP && list.words[i + 1] == reg) {
            return &list.words[i];
        }
    }
    return NULL;
}

/* Gives access to memory of the guest until the picture is done, or NULL */
typedef void *RCarVCP3Map(void *opaque, uint32_t addr, uint32_t size,
                          bool write);

/*
 * Decodes a picture from the lists of the two stages and the stream after the
 * header of the first slice. Returns how many macroblocks were missing, or -1
 * for what is not supported.
 */
int rcar_vcp3_h264(RCarVCP3List stream_list, RCarVCP3List pixel_list,
                   const uint8_t *data, uint32_t size, unsigned skip,
                   RCarVCP3Map *map, void *opaque);

#endif
