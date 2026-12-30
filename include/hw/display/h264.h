/*
 * H.264 decoder for the models of hardware decoders
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#ifndef HW_DISPLAY_H264_H
#define HW_DISPLAY_H264_H

#define H264_SLOTS          16
#define H264_LIST_SIZE      32

/* Bytes for each macroblock in the buffers with motion vectors */
#define H264_MOTION_SIZE    64

/* In the reference lists, with the slot */
#define H264_LONG_TERM      0x80

enum { H264_SLICE_P, H264_SLICE_B, H264_SLICE_I };

typedef struct H264Weight {
    int16_t weight[3];      /* of Y, Cb and Cr */
    int16_t offset[3];
} H264Weight;

typedef struct H264Slice {
    uint8_t type;
    int8_t qp;
    uint8_t cabac_init;
    bool spatial_direct;
    uint8_t deblock;        /* disable_deblocking_filter_idc */
    int8_t alpha, beta;     /* offsets */
    uint8_t num_refs[2];
    uint8_t refs[2][H264_LIST_SIZE];
    uint8_t denom[2];       /* log2, of luma and chroma */
    H264Weight weights[2][H264_LIST_SIZE];
} H264Slice;

/* A picture that others refer to */
typedef struct H264Reference {
    const uint8_t *luma, *chroma;
    const uint32_t *motion;
    int poc;
} H264Reference;

/*
 * What a hardware decoder knows of a picture. The driver has read the headers
 * of the stream up to the data of the first slice. Only 4:2:0 with 8 bits,
 * without interlacing.
 */
typedef struct H264Picture {
    unsigned width, height;             /* in macroblocks */
    uint8_t *luma, *chroma;             /* the result, as NV12 */
    unsigned stride, stride_chroma;
    uint32_t *motion;                   /* NULL if not needed later */
    int poc;
    H264Reference refs[H264_SLOTS];

    bool cabac;
    bool direct_8x8;
    bool transform_8x8;
    bool constrained_intra;
    bool weighted_pred;
    uint8_t weighted_bipred;
    int8_t chroma_qp[2];
    uint8_t scaling4[6][16];            /* by rows */
    uint8_t scaling8[2][64];

    /* To read the headers of the other slices */
    bool deblock_control;
    bool frame_mbs_only;
    bool poc_present;
    bool delta_poc_zero;
    uint8_t poc_type;
    uint8_t poc_bits;
    uint8_t frame_num_bits;
    unsigned frame_num;
    int init_qp;
    uint8_t num_refs[2];
    /* Default lists for P and the two of B: numbers and slots */
    uint32_t default_nums[3][H264_LIST_SIZE];
    uint8_t default_refs[3][H264_LIST_SIZE];

    H264Slice first;
} H264Picture;

/* Set in default_nums for long-term pictures */
#define H264_LONG_TERM_NUM  0x40000
#define H264_NUM_MASK       0x3ffff

/*
 * Decodes a picture. The data starts with the first slice, of which skip bits
 * are used. Returns how many macroblocks could not be decoded.
 */
unsigned h264_decode(const H264Picture *picture, const uint8_t *data,
                     size_t size, unsigned skip);

#endif
