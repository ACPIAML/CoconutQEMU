/*
 * H.264 pictures of the Renesas video decoder (VCP3)
 *
 * Takes the description of a picture from the lists that the driver makes for
 * the two stages.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "qemu/osdep.h"
#include "qemu/bitops.h"
#include "qemu/log.h"
#include "hw/display/h264.h"
#include "rcar_vcp3_h264.h"

/* First stage */
#define MOTION_WRITE    0x80000af
#define MOTION_READ     0x80000b0   /* for each slot */
#define PICTURE         0x1000010
#define PARAMETERS      0x1000011
#define SLICE           0x1000012
#define SEQUENCE        0x1000013
#define NUMBERS         0x1000014
#define ORDER_SLOT      0x1000060   /* for each slot */
#define ORDER           0x1000070
#define WEIGHTS         0x1000080   /* two lists of 32 */
#define LISTS           0x10000c0   /* two lists of 32, 8 in an item */
#define DEFAULT_LISTS   0x10000c8   /* three lists of 32, 2 in an item */

/* Second stage */
#define LUMA            0x80000a3
#define CHROMA          0x80000a4
#define REFERENCE       0x80000c0   /* 4 for each slot, two are for fields */
#define SCALING4        0x3000020   /* six of 2 */
#define SCALING8        0x3000030   /* two of 8 */

static uint64_t get_reg(RCarVCP3List list, uint32_t reg)
{
    const uint32_t *item = rcar_vcp3_item(list, reg);

    return item ? (uint64_t)item[2] << 32 | item[3] : 0;
}

static void get_scaling(H264Picture *p, RCarVCP3List list)
{
    int i, k, n;

    for (k = 0; k < 6; k++) {
        for (i = 0; i < 16; i++) {
            p->scaling4[k][i] = get_reg(list, SCALING4 + k * 2 + i / 8) >>
                                (56 - i % 8 * 8);
        }
    }
    /* An item has two lines of four, one above the other */
    for (k = 0; k < 2; k++) {
        for (n = 0; n < 8; n++) {
            uint64_t item = get_reg(list, SCALING8 + k * 8 + n);
            int x = n & 2 ? 4 : 0, y = (n & 4) + (n & 1) * 2;

            for (i = 0; i < 8; i++) {
                p->scaling8[k][(y + i / 4) * 8 + x + i % 4] =
                    item >> (56 - i * 8);
            }
        }
    }
}

static void get_first_slice(H264Picture *p, RCarVCP3List list)
{
    static const uint8_t types[4] = {
        H264_SLICE_I, H264_SLICE_P, H264_SLICE_B, H264_SLICE_I,
    };
    uint64_t slice = get_reg(list, SLICE);
    H264Slice *s = &p->first;
    int i, k;

    s->type = types[extract64(slice, 32 + 11, 2)];
    s->qp = extract64(slice, 3, 6);
    s->cabac_init = MIN(extract64(slice, 0, 2), 2);
    s->spatial_direct = extract64(slice, 2, 1);
    s->beta = sextract64(slice, 9, 4) * 2;
    s->alpha = sextract64(slice, 13, 4) * 2;
    s->deblock = extract64(slice, 17, 2);
    s->denom[1] = extract64(slice, 19, 3);
    s->denom[0] = extract64(slice, 22, 3);
    if (s->type != H264_SLICE_I) {
        s->num_refs[0] = extract64(slice, 32 + 5, 5) + 1;
    }
    if (s->type == H264_SLICE_B) {
        s->num_refs[1] = extract64(slice, 32, 5) + 1;
    }
    for (k = 0; k < 2; k++) {
        for (i = 0; i < H264_LIST_SIZE; i++) {
            uint8_t ref = get_reg(list, LISTS + k * 4 + i / 8) >>
                          (56 - i % 8 * 8);
            uint64_t weight = get_reg(list, WEIGHTS + k * 32 + i);
            H264Weight *w = &s->weights[k][i];

            s->refs[k][i] = extract32(ref, 1, 4) | (ref & H264_LONG_TERM);
            w->weight[0] = sextract64(weight, 32 + 17, 9);
            w->offset[0] = sextract64(weight, 32 + 9, 8);
            w->weight[1] = sextract64(weight, 32, 9);
            w->offset[1] = sextract64(weight, 24, 8);
            w->weight[2] = sextract64(weight, 15, 9);
            w->offset[2] = sextract64(weight, 7, 8);
        }
    }
}

static int lower_order(uint64_t orders)
{
    return MIN((int32_t)(orders >> 32), (int32_t)orders);
}

int rcar_vcp3_h264(RCarVCP3List stream_list, RCarVCP3List pixel_list,
                   const uint8_t *data, uint32_t size, unsigned skip,
                   RCarVCP3Map *map, void *opaque)
{
    g_autofree H264Picture *p = g_new0(H264Picture, 1);
    uint64_t picture = get_reg(stream_list, PICTURE);
    uint64_t parameters = get_reg(stream_list, PARAMETERS);
    uint64_t sequence = get_reg(stream_list, SEQUENCE);
    uint64_t luma = get_reg(pixel_list, LUMA);
    uint64_t chroma = get_reg(pixel_list, CHROMA);
    uint32_t luma_size, chroma_size, motion_size, addr;
    int i, k;

    p->width = (extract64(picture, 18, 14) + 16) / 16;
    p->height = (extract64(picture, 4, 14) + 16) / 16;
    if (extract64(picture, 2, 1) || extract64(parameters, 32 + 1, 1) ||
        extract64(parameters, 32 + 12, 2) != 1 ||
        extract64(parameters, 32 + 14, 6)) {
        qemu_log_mask(LOG_UNIMP, "VCP3: H.264 that is interlaced or not "
                      "4:2:0 with 8 bits\n");
        return -1;
    }
    p->stride = extract64(luma, 32, 16) * 16;
    p->stride_chroma = extract64(chroma, 32, 16) * 16;
    if (p->width > 256 || p->height > 256 || p->stride < p->width * 16 ||
        p->stride_chroma < p->width * 16) {
        return -1;
    }
    luma_size = p->stride * p->height * 16;
    chroma_size = p->stride_chroma * p->height * 8;
    motion_size = p->width * p->height * H264_MOTION_SIZE;

    p->luma = map(opaque, luma, luma_size, true);
    p->chroma = map(opaque, chroma, chroma_size, true);
    if (!p->luma || !p->chroma) {
        return -1;
    }
    addr = get_reg(stream_list, MOTION_WRITE);
    if (addr) {
        p->motion = map(opaque, addr, motion_size, true);
    }
    p->poc = lower_order(get_reg(stream_list, ORDER));
    get_first_slice(p, stream_list);
    for (i = 0; i < H264_SLOTS; i++) {
        H264Reference *r = &p->refs[i];

        r->luma = map(opaque, get_reg(pixel_list, REFERENCE + i * 4),
                      luma_size, false);
        r->chroma = map(opaque, get_reg(pixel_list, REFERENCE + i * 4 + 1),
                        chroma_size, false);
        if (!r->luma || !r->chroma) {
            return -1;
        }
        r->poc = lower_order(get_reg(stream_list, ORDER_SLOT + i));
        addr = get_reg(stream_list, MOTION_READ + i);
        if (addr) {
            r->motion = map(opaque, addr, motion_size, false);
        }
    }

    p->cabac = extract64(parameters, 32, 1);
    p->direct_8x8 = extract64(parameters, 32 + 3, 1);
    p->transform_8x8 = extract64(parameters, 1, 1);
    p->init_qp = extract64(parameters, 2, 6);
    p->chroma_qp[1] = sextract64(parameters, 8, 5);
    p->chroma_qp[0] = sextract64(parameters, 13, 5);
    p->num_refs[1] = extract64(parameters, 18, 5) + 1;
    p->num_refs[0] = extract64(parameters, 23, 5) + 1;
    p->constrained_intra = extract64(parameters, 28, 1);
    p->weighted_bipred = extract64(parameters, 29, 2);
    p->weighted_pred = extract64(parameters, 31, 1);
    get_scaling(p, pixel_list);

    p->frame_mbs_only = !extract64(picture, 3, 1);
    p->deblock_control = extract64(get_reg(stream_list, SLICE), 32 + 14, 1);
    p->poc_present = extract64(sequence, 32 + 1, 1);
    p->frame_num_bits = extract64(sequence, 20, 4) + 4;
    p->poc_bits = extract64(sequence, 24, 4) + 4;
    p->delta_poc_zero = extract64(sequence, 28, 1);
    p->poc_type = extract64(sequence, 30, 2);
    p->frame_num = extract64(get_reg(stream_list, NUMBERS), 16, 16);
    for (k = 0; k < 3; k++) {
        for (i = 0; i < H264_LIST_SIZE; i++) {
            uint32_t entry = get_reg(stream_list, DEFAULT_LISTS + k * 16 +
                                     i / 2) >> (i & 1 ? 0 : 32);

            p->default_nums[k][i] = extract32(entry, 0, 19);
            p->default_refs[k][i] = extract32(entry, 20, 4) |
                (extract32(entry, 26, 1) ? H264_LONG_TERM : 0);
        }
    }
    return h264_decode(p, data, size, skip);
}
