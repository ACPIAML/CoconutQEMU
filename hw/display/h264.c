/*
 * H.264 decoder for the models of hardware decoders
 *
 * After ITU-T H.264. The numbers in comments are its sections.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "qemu/osdep.h"
#include "qemu/bitops.h"
#include "qemu/bswap.h"
#include "qemu/host-utils.h"
#include "hw/display/h264.h"
#include "h264_tables.h"

#define NO_SLICE        0xffff
#define NO_REF          (-1)
#define UNAVAILABLE     (-2)

#define ALL_BLOCKS      0x0f
#define WHOLE           0x10    /* not as four blocks */

enum { MB_INTRA4, MB_INTRA8, MB_INTRA16, MB_PCM, MB_INTER };

typedef struct Mb {
    uint16_t slice;
    uint8_t type;
    bool skip;
    bool transform8;
    int8_t qp;              /* for the deblocking filter */
    int8_t qp_chroma[2];
    uint8_t pattern;        /* coded_block_pattern */
    uint8_t dc;             /* bits: which DC blocks have coefficients */
    uint8_t chroma_mode;
    uint8_t direct;         /* bits: 8x8 blocks with predicted vectors */
    uint8_t deblock;
    int8_t alpha, beta;
    uint8_t coeffs[24];     /* of the 4x4 blocks: 16 Y by rows, 4 Cb, 4 Cr */
    int8_t modes[16];       /* of intra prediction */
    int8_t ref[2][4];       /* index in the list */
    uint8_t slot[2][4];     /* picture, 0xff for none */
    int16_t mv[2][16][2];
    uint8_t mvd[2][16][2];
} Mb;

typedef struct Bits {
    const uint8_t *data;
    size_t size;            /* in bits */
    size_t pos;
} Bits;

typedef struct Cabac {
    uint64_t value;         /* 9 bits, then those read ahead */
    int ahead;
    uint32_t range;
    size_t pos;             /* in bytes */
    uint8_t state[H264_CONTEXTS];
} Cabac;

typedef struct Decoder {
    const H264Picture *p;
    H264Slice s;
    uint16_t slice;
    Bits bits;
    Cabac cabac;

    Mb *mbs;
    Mb *mb;                 /* the current one */
    unsigned x, y;
    const Mb *a, *b, *c, *d;    /* left, above, above right and left */
    int qp;
    bool last_delta;        /* the last macroblock changed the QP */
    uint8_t intra16_mode;
    int32_t coeffs[384];
    uint32_t scale4[6][6][16];
    uint32_t scale8[2][6][64];
} Decoder;

static const uint8_t zigzag4[16] = {
    0, 1, 4, 8, 5, 2, 3, 6, 9, 12, 13, 10, 7, 11, 14, 15,
};

static const uint8_t zigzag8[64] = {
    0, 1, 8, 16, 9, 2, 3, 10, 17, 24, 32, 25, 18, 11, 4, 5,
    12, 19, 26, 33, 40, 48, 41, 34, 27, 20, 13, 6, 7, 14, 21, 28,
    35, 42, 49, 56, 57, 50, 43, 36, 29, 22, 15, 23, 30, 37, 44, 51,
    58, 59, 52, 45, 38, 31, 39, 46, 53, 60, 61, 54, 47, 55, 62, 63,
};

/* From the order of the 4x4 blocks in the stream to rows. And back. */
static const uint8_t block_row[16] = {
    0, 1, 4, 5, 2, 3, 6, 7, 8, 9, 12, 13, 10, 11, 14, 15,
};

static int clip(int value, int low, int high)
{
    return value < low ? low : value > high ? high : value;
}

static uint8_t clip8(int value)
{
    return clip(value, 0, 255);
}

/* Reading bits */

static uint32_t bits_peek(const Bits *b, unsigned n)
{
    uint64_t value = 0;
    size_t byte = b->pos / 8, size = b->size / 8;
    int i;

    for (i = 0; i < 5; i++) {
        value = value << 8 | (byte + i < size ? b->data[byte + i] : 0);
    }
    return n ? (value << (24 + b->pos % 8)) >> (64 - n) : 0;
}

static uint32_t bits_read(Bits *b, unsigned n)
{
    uint32_t value = bits_peek(b, n);

    b->pos += n;
    return value;
}

static uint32_t bits_ue(Bits *b)
{
    uint32_t next = bits_peek(b, 32);
    unsigned zeros = next ? clz32(next) : 32;

    if (zeros > 24) {
        /* Nothing has numbers this big. Go to the end, which is an error. */
        b->pos = b->size + 1;
        return 0;
    }
    b->pos += zeros;
    return bits_read(b, zeros + 1) - 1;
}

static int bits_se(Bits *b)
{
    uint32_t value = bits_ue(b);

    return value & 1 ? (value + 1) / 2 : -(int)(value / 2);
}

/* 9.1: te(v) */
static uint32_t bits_te(Bits *b, unsigned max)
{
    return max > 1 ? bits_ue(b) : !bits_read(b, 1);
}

/* 9.3: arithmetic decoding */

static void cabac_fill(Decoder *d)
{
    Cabac *c = &d->cabac;
    size_t size = d->bits.size / 8;

    while (c->ahead < 32) {
        c->value = c->value << 8 | (c->pos < size ? d->bits.data[c->pos] : 0);
        c->pos++;
        c->ahead += 8;
    }
}

static void cabac_start(Decoder *d)
{
    d->cabac.pos = DIV_ROUND_UP(d->bits.pos, 8);
    d->cabac.value = 0;
    d->cabac.ahead = -9;
    d->cabac.range = 510;
    cabac_fill(d);
}

static void cabac_init_states(Decoder *d)
{
    const int8_t (*init)[2] = h264_context_init[
        d->s.type == H264_SLICE_I ? 0 : 1 + d->s.cabac_init];
    int i, qp = clip(d->s.qp, 0, 51);

    for (i = 0; i < H264_CONTEXTS; i++) {
        int state = clip(((init[i][0] * qp) >> 4) + init[i][1], 1, 126);

        d->cabac.state[i] = state < 64 ? (63 - state) << 1 :
                                         (state - 64) << 1 | 1;
    }
}

static unsigned cabac_read(Decoder *d, unsigned context)
{
    Cabac *c = &d->cabac;
    uint8_t *state = &c->state[context];
    unsigned index = *state >> 1, bit = *state & 1;
    uint32_t lps = h264_range_lps[index][(c->range >> 6) & 3];
    uint64_t scaled;
    int shift;

    c->range -= lps;
    scaled = (uint64_t)c->range << c->ahead;
    if (c->value < scaled) {
        *state = MIN(index + 1, 62) << 1 | bit;
        if (c->range >= 256) {
            return bit;
        }
        shift = 1;
    } else {
        c->value -= scaled;
        c->range = lps;
        shift = clz32(lps) - 23;
        *state = h264_next_lps[index] << 1 | (index ? bit : !bit);
        bit = !bit;
    }
    c->range <<= shift;
    c->ahead -= shift;
    if (c->ahead < 0) {
        cabac_fill(d);
    }
    return bit;
}

static unsigned cabac_bypass(Decoder *d)
{
    Cabac *c = &d->cabac;
    uint64_t scaled;

    if (--c->ahead < 0) {
        cabac_fill(d);
    }
    scaled = (uint64_t)c->range << c->ahead;
    if (c->value < scaled) {
        return 0;
    }
    c->value -= scaled;
    return 1;
}

static unsigned cabac_terminate(Decoder *d)
{
    Cabac *c = &d->cabac;
    uint64_t scaled;

    c->range -= 2;
    scaled = (uint64_t)c->range << c->ahead;
    if (c->value >= scaled) {
        return 1;
    }
    if (c->range < 256) {
        c->range <<= 1;
        if (--c->ahead < 0) {
            cabac_fill(d);
        }
    }
    return 0;
}

/* 6.4: neighbours. In units of 4 pixels, x from -1 to 4, y from -1. */

static const Mb *neighbour(const Decoder *d, int x, int y)
{
    if (y < 0) {
        return x < 0 ? d->d : x < 4 ? d->b : d->c;
    }
    return x < 0 ? d->a : x < 4 ? d->mb : NULL;
}

static unsigned block_index(int x, int y)
{
    return (y & 3) * 4 + (x & 3);
}

static unsigned block8_index(int x, int y)
{
    return (y & 2) + ((x & 2) >> 1);
}

static bool is_intra(const Mb *mb)
{
    return mb->type != MB_INTER;
}

static const Mb *available(const Decoder *d, int x, int y)
{
    const Mb *mb;

    if (x < 0 || y < 0 || x >= d->p->width) {
        return NULL;
    }
    mb = &d->mbs[y * d->p->width + x];
    return mb->slice == d->slice ? mb : NULL;
}

static void find_neighbours(Decoder *d)
{
    d->a = available(d, d->x - 1, d->y);
    d->b = available(d, d->x, d->y - 1);
    d->c = available(d, d->x + 1, d->y - 1);
    d->d = available(d, d->x - 1, d->y - 1);
}

/* 8.4.1.3: prediction of motion vectors */

static int motion_neighbour(const Decoder *d, int list, int x, int y,
                            const int16_t **mv)
{
    static const int16_t none[2];
    const Mb *mb = neighbour(d, x, y);
    int ref;

    *mv = none;
    if (!mb) {
        return UNAVAILABLE;
    }
    ref = mb->ref[list][block8_index(x, y)];
    if (ref >= 0) {
        *mv = mb->mv[list][block_index(x, y)];
    }
    return ref;
}

/* The one above and to the right, or else the one above and to the left */
static int motion_neighbour_c(const Decoder *d, int list, int x, int y, int w,
                              const int16_t **mv)
{
    int ref = UNAVAILABLE;

    /* Blocks of this macroblock must come earlier */
    if (y <= 0 || (x + w < 4 && block_row[block_index(x + w, y - 1)] <
                                block_row[block_index(x, y)])) {
        ref = motion_neighbour(d, list, x + w, y - 1, mv);
    }
    if (ref == UNAVAILABLE) {
        ref = motion_neighbour(d, list, x - 1, y - 1, mv);
    }
    return ref;
}

static int median(int a, int b, int c)
{
    return MAX(MIN(a, b), MIN(MAX(a, b), c));
}

static void predict_mv(const Decoder *d, int list, int x, int y, int w, int h,
                       int ref, int16_t *mv)
{
    const int16_t *a, *b, *c, *from = NULL;
    int ref_a = motion_neighbour(d, list, x - 1, y, &a);
    int ref_b = motion_neighbour(d, list, x, y - 1, &b);
    int ref_c = motion_neighbour_c(d, list, x, y, w, &c);
    int same = (ref_a == ref) + (ref_b == ref) + (ref_c == ref);

    if (w == 4 && h == 2 && (y ? ref_a : ref_b) == ref) {
        from = y ? a : b;
    } else if (w == 2 && h == 4 && (x ? ref_c : ref_a) == ref) {
        from = x ? c : a;
    } else if (ref_b == UNAVAILABLE && ref_c == UNAVAILABLE &&
               ref_a != UNAVAILABLE) {
        from = a;
    } else if (same == 1) {
        from = ref_a == ref ? a : ref_b == ref ? b : c;
    }
    if (from) {
        mv[0] = from[0];
        mv[1] = from[1];
    } else {
        mv[0] = median(a[0], b[0], c[0]);
        mv[1] = median(a[1], b[1], c[1]);
    }
}

static void fill_mv(int16_t (*mvs)[2], int x, int y, int w, int h,
                    const int16_t *mv)
{
    int16_t value[2] = { mv[0], mv[1] };
    int i, j;

    for (j = y; j < y + h; j++) {
        for (i = x; i < x + w; i++) {
            memcpy(mvs[j * 4 + i], value, sizeof(value));
        }
    }
}

static void predict_skip(Decoder *d)
{
    Mb *mb = d->mb;
    const int16_t *a, *b;
    int16_t mv[2] = { 0, 0 };
    int ref_a = motion_neighbour(d, 0, -1, 0, &a);
    int ref_b = motion_neighbour(d, 0, 0, -1, &b);

    memset(mb->ref[0], 0, sizeof(mb->ref[0]));
    if (ref_a != UNAVAILABLE && ref_b != UNAVAILABLE &&
        (ref_a || a[0] || a[1]) && (ref_b || b[0] || b[1])) {
        predict_mv(d, 0, 0, 0, 4, 4, 0, mv);
    }
    fill_mv(mb->mv[0], 0, 0, 4, 4, mv);
}

/*
 * The buffers with motion vectors. Our own layout: a word for each 4x4 block,
 * those of an 8x8 block together, with 14 bits of X and 12 of Y. Six bits are
 * left. The first word of an 8x8 block has the slot of its picture there, or
 * MOTION_INTRA. The second has whether it was the first of the list.
 */
#define MOTION_INTRA    0x20

static void store_motion(const Decoder *d)
{
    const Mb *mb = d->mb;
    uint32_t *out = d->p->motion + (d->y * d->p->width + d->x) * 16;
    int i;

    for (i = 0; i < 16; i++) {
        int b8 = i / 4, list = mb->ref[0][b8] < 0;
        const int16_t *mv = mb->mv[list][block_row[i]];
        uint32_t more = 0;

        if (is_intra(mb)) {
            stl_le_p(out + i, (uint32_t)MOTION_INTRA << 26);
            continue;
        }
        if (i % 4 == 0) {
            more = mb->slot[list][b8] & 0xf;
        } else if (i % 4 == 1) {
            more = mb->ref[list][b8] == 0;
        }
        stl_le_p(out + i, (mv[0] & 0x3fff) | (mv[1] & 0xfff) << 14 |
                 more << 26);
    }
}

/* Returns the slot, or -1 for intra */
static int load_motion(const Decoder *d, int b8, int b4, int16_t *mv,
                       bool *first)
{
    const H264Reference *r = &d->p->refs[d->s.refs[1][0] & 0xf];
    const uint32_t *in;
    uint32_t word;

    mv[0] = mv[1] = 0;
    *first = false;
    if (!r->motion) {
        return -1;
    }
    in = r->motion + (d->y * d->p->width + d->x) * 16 + b8 * 4;
    word = ldl_le_p(in);
    if ((word >> 26) & MOTION_INTRA) {
        return -1;
    }
    *first = (ldl_le_p(in + 1) >> 26) & 1;
    /* With direct_8x8_inference it is the one in the corner */
    b4 = ldl_le_p(in + (d->p->direct_8x8 ? b8 : b4));
    mv[0] = sextract32(b4, 0, 14);
    mv[1] = sextract32(b4, 14, 12);
    return (word >> 26) & 0xf;
}

/* 8.4.1.2.3: how far this picture is between two others, in 1/256 */
static int distance_scale(const Decoder *d, int ref0, int ref1, bool *valid)
{
    int poc0 = d->p->refs[ref0 & 0xf].poc, poc1 = d->p->refs[ref1 & 0xf].poc;
    int tb = clip(d->p->poc - poc0, -128, 127);
    int td = clip(poc1 - poc0, -128, 127);

    *valid = td && !(ref0 & H264_LONG_TERM);
    if (!*valid) {
        return 256;
    }
    return clip((tb * ((16384 + abs(td / 2)) / td) + 32) >> 6, -1024, 1023);
}

static void predict_direct_spatial(Decoder *d, unsigned blocks)
{
    Mb *mb = d->mb;
    int16_t mv[2][2] = { };
    int ref[2], list, i, k;
    bool none;

    for (list = 0; list < 2; list++) {
        const int16_t *unused;
        unsigned a = motion_neighbour(d, list, -1, 0, &unused);
        unsigned b = motion_neighbour(d, list, 0, -1, &unused);
        unsigned c = motion_neighbour_c(d, list, 0, 0, 4, &unused);

        /* The smallest that is not negative */
        ref[list] = MIN(MIN(a, b), c);
        if (ref[list] < 0) {
            ref[list] = NO_REF;
        } else {
            predict_mv(d, list, 0, 0, 4, 4, ref[list], mv[list]);
        }
    }
    none = ref[0] < 0 && ref[1] < 0;
    if (none) {
        ref[0] = ref[1] = 0;
    }
    for (i = 0; i < 4; i++) {
        if (!(blocks & 1 << i)) {
            continue;
        }
        mb->ref[0][i] = ref[0];
        mb->ref[1][i] = ref[1];
        for (k = 0; k < 4; k++) {
            int16_t col[2];
            bool first;
            bool still = load_motion(d, i, k, col, &first) >= 0 && first &&
                         !(d->s.refs[1][0] & H264_LONG_TERM) &&
                         abs(col[0]) <= 1 && abs(col[1]) <= 1;

            for (list = 0; list < 2; list++) {
                int16_t *out = mb->mv[list][block_row[i * 4 + k]];

                if (none || ref[list] < 0 || (ref[list] == 0 && still)) {
                    out[0] = out[1] = 0;
                } else {
                    memcpy(out, mv[list], sizeof(mv[list]));
                }
            }
        }
    }
}

static void predict_direct_temporal(Decoder *d, unsigned blocks)
{
    Mb *mb = d->mb;
    int i, j, k;

    for (i = 0; i < 4; i++) {
        if (!(blocks & 1 << i)) {
            continue;
        }
        mb->ref[1][i] = 0;
        for (k = 0; k < 4; k++) {
            unsigned index = block_row[i * 4 + k];
            int16_t *mv0 = mb->mv[0][index], *mv1 = mb->mv[1][index], col[2];
            bool first, valid;
            int scale, slot = load_motion(d, i, k, col, &first), ref = 0;

            for (j = 0; slot >= 0 && j < d->s.num_refs[0]; j++) {
                if ((d->s.refs[0][j] & 0xf) == slot) {
                    ref = j;
                    break;
                }
            }
            mb->ref[0][i] = ref;
            scale = distance_scale(d, d->s.refs[0][ref], d->s.refs[1][0],
                                   &valid);
            for (j = 0; j < 2; j++) {
                mv0[j] = valid ? (scale * col[j] + 128) >> 8 : col[j];
                mv1[j] = valid ? mv0[j] - col[j] : 0;
            }
        }
    }
}

static void predict_direct(Decoder *d, unsigned blocks)
{
    d->mb->direct |= blocks;
    if (d->s.spatial_direct) {
        predict_direct_spatial(d, blocks);
    } else {
        predict_direct_temporal(d, blocks);
    }
}

/* 9.2: coefficients with variable length codes */

static int read_code(Bits *b, const uint8_t *len, const uint8_t *code,
                     unsigned count)
{
    uint32_t next = bits_peek(b, 16);
    unsigned i;

    for (i = 0; i < count; i++) {
        if (len[i] && next >> (16 - len[i]) == code[i]) {
            b->pos += len[i];
            return i;
        }
    }
    return -1;
}

/* Returns how many there are, or -1 for an error */
static int cavlc_block(Decoder *d, int32_t *out, const uint8_t *scan,
                       unsigned max, int context)
{
    Bits *b = &d->bits;
    int32_t levels[16];
    int token, total, ones, suffix, zeros = 0, i, pos;

    if (context >= 8) {
        token = bits_read(b, 6);
        token = token == 3 ? 0 : token + 4;
    } else {
        unsigned table = context < 0 ? 3 : context < 2 ? 0 :
                         context < 4 ? 1 : 2;

        token = read_code(b, h264_coeff_token_len[table],
                          h264_coeff_token_bits[table], table == 3 ? 20 : 68);
    }
    total = token >> 2;
    ones = token & 3;
    if (token < 0 || total > max || ones > total) {
        return -1;
    }
    if (!total) {
        return 0;
    }

    suffix = total > 10 && ones < 3;
    for (i = 0; i < total; i++) {
        uint32_t next;
        int prefix, size, level;

        if (i < ones) {
            levels[i] = bits_read(b, 1) ? -1 : 1;
            continue;
        }
        next = bits_peek(b, 32);
        prefix = next ? clz32(next) : 32;
        if (prefix > 25) {
            return -1;
        }
        b->pos += prefix + 1;
        size = prefix >= 15 ? prefix - 3 :
               prefix == 14 && !suffix ? 4 : suffix;
        level = (MIN(prefix, 15) << suffix) + bits_read(b, size);
        if (prefix >= 15 && !suffix) {
            level += 15;
        }
        if (prefix >= 16) {
            level += (1 << (prefix - 3)) - 4096;
        }
        if (i == ones && ones < 3) {
            level += 2;
        }
        levels[i] = level & 1 ? -(level + 1) / 2 : level / 2 + 1;
        if (!suffix) {
            suffix = 1;
        }
        if (abs(levels[i]) > 3 << (suffix - 1) && suffix < 6) {
            suffix++;
        }
    }

    if (total < max) {
        zeros = context < 0 ?
            read_code(b, h264_chroma_zeros_len[total - 1],
                      h264_chroma_zeros_bits[total - 1], 4) :
            read_code(b, h264_total_zeros_len[total - 1],
                      h264_total_zeros_bits[total - 1], 16);
        if (zeros < 0 || zeros + total > max) {
            return -1;
        }
    }
    pos = zeros + total - 1;
    for (i = 0; i < total; i++) {
        out[scan[pos--]] = levels[i];
        if (zeros && i < total - 1) {
            unsigned table = MIN(zeros, 7) - 1;
            int run = read_code(b, h264_run_before_len[table],
                                h264_run_before_bits[table], 15);

            if (run < 0 || run > zeros) {
                return -1;
            }
            zeros -= run;
            pos -= run;
        }
    }
    return total;
}

/* 9.3.3.1.3: coefficients with arithmetic coding */

enum { CAT_DC16, CAT_AC16, CAT_LUMA4, CAT_CHROMA_DC, CAT_CHROMA_AC, CAT_LUMA8 };

static int cabac_block(Decoder *d, int32_t *out, const uint8_t *scan,
                       unsigned max, unsigned cat)
{
    static const uint16_t base_used[] = { 105, 120, 134, 149, 152, 402 };
    static const uint16_t base_last[] = { 166, 181, 195, 210, 213, 417 };
    static const uint16_t base_level[] = { 227, 237, 247, 257, 266, 426 };
    static const uint8_t used8[63] = {
        0, 1, 2, 3, 4, 5, 5, 4, 4, 3, 3, 4, 4, 4, 5, 5,
        4, 4, 4, 4, 3, 3, 6, 7, 7, 7, 8, 9, 10, 9, 8, 7,
        7, 6, 11, 12, 13, 11, 6, 7, 8, 9, 14, 10, 9, 8, 6, 11,
        12, 13, 11, 6, 9, 14, 10, 9, 11, 12, 13, 11, 14, 10, 12,
    };
    static const uint8_t last8[63] = {
        0, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1,
        2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2,
        3, 3, 3, 3, 3, 3, 3, 3, 4, 4, 4, 4, 4, 4, 4, 4,
        5, 5, 5, 5, 6, 6, 6, 6, 7, 7, 7, 7, 8, 8, 8,
    };
    uint8_t index[64];
    unsigned i, total = 0, ones = 0, more = 0;
    int n;

    for (i = 0; i < max - 1; i++) {
        if (cabac_read(d, base_used[cat] + (cat == CAT_LUMA8 ? used8[i] : i))) {
            index[total++] = i;
            if (cabac_read(d, base_last[cat] +
                           (cat == CAT_LUMA8 ? last8[i] : i))) {
                break;
            }
        }
    }
    if (i == max - 1) {
        index[total++] = i;
    }
    for (n = total - 1; n >= 0; n--) {
        unsigned context = base_level[cat] + (more ? 0 : MIN(4, 1 + ones));
        int level = 1;

        if (cabac_read(d, context)) {
            context = base_level[cat] + 5 +
                      MIN(4 - (cat == CAT_CHROMA_DC), more);
            level = 2;
            while (level < 15 && cabac_read(d, context)) {
                level++;
            }
            if (level == 15) {
                unsigned k = 0;

                while (k < 20 && cabac_bypass(d)) {
                    level += 1 << k++;
                }
                while (k--) {
                    level += cabac_bypass(d) << k;
                }
            }
            more++;
        } else {
            ones++;
        }
        out[scan[index[n]]] = cabac_bypass(d) ? -level : level;
    }
    return total;
}

/*
 * One block of coefficients. The two are the neighbours' counts, or -1 if
 * they are not available.
 */
static int read_block(Decoder *d, int32_t *out, const uint8_t *scan,
                      unsigned max, unsigned cat, int a, int b)
{
    static const uint8_t base[] = { 85, 89, 93, 97, 101 };

    if (d->p->cabac) {
        bool intra = is_intra(d->mb);

        a = a < 0 ? intra : a > 0;
        b = b < 0 ? intra : b > 0;
        return cabac_read(d, base[cat] + a + 2 * b) ?
               cabac_block(d, out, scan, max, cat) : 0;
    }
    if (cat == CAT_CHROMA_DC) {
        a = -1;
    } else if (a >= 0 && b >= 0) {
        a = (a + b + 1) >> 1;
    } else {
        a = a >= 0 ? a : b >= 0 ? b : 0;
    }
    return cavlc_block(d, out, scan, max, a);
}

static int coeffs_at(const Decoder *d, int x, int y)
{
    const Mb *mb = neighbour(d, x, y);

    return mb ? mb->coeffs[block_index(x, y)] : -1;
}

static int coeffs_chroma_at(const Decoder *d, int plane, int x, int y)
{
    const Mb *mb = x < 0 ? d->a : y < 0 ? d->b : d->mb;

    return mb ? mb->coeffs[16 + plane * 4 + (y & 1) * 2 + (x & 1)] : -1;
}

static int dc_bit(const Mb *mb, int bit)
{
    return mb ? (mb->dc >> bit) & 1 : -1;
}

/* 8.5: from coefficients to differences */

static void transform4(int32_t *c, uint8_t *out, int stride, int step)
{
    int i, j;

    for (i = 0; i < 4; i++) {
        int32_t *r = c + i * 4;
        int e = r[0] + r[2], f = r[0] - r[2];
        int g = (r[1] >> 1) - r[3], h = r[1] + (r[3] >> 1);

        r[0] = e + h;
        r[1] = f + g;
        r[2] = f - g;
        r[3] = e - h;
    }
    for (i = 0; i < 4; i++) {
        int e = c[i] + c[i + 8], f = c[i] - c[i + 8];
        int g = (c[i + 4] >> 1) - c[i + 12], h = c[i + 4] + (c[i + 12] >> 1);
        int column[4] = { e + h, f + g, f - g, e - h };

        for (j = 0; j < 4; j++) {
            uint8_t *pixel = out + j * stride + i * step;

            *pixel = clip8(*pixel + ((column[j] + 32) >> 6));
        }
    }
}

static void transform8_line(int32_t *c, unsigned step)
{
    int c0 = c[0], c1 = c[step], c2 = c[2 * step], c3 = c[3 * step];
    int c4 = c[4 * step], c5 = c[5 * step], c6 = c[6 * step], c7 = c[7 * step];
    int a0 = c0 + c4, a4 = c0 - c4;
    int a2 = (c2 >> 1) - c6, a6 = c2 + (c6 >> 1);
    int a1 = c5 - c3 - c7 - (c7 >> 1), a3 = c1 + c7 - c3 - (c3 >> 1);
    int a5 = c7 - c1 + c5 + (c5 >> 1), a7 = c3 + c5 + c1 + (c1 >> 1);
    int b0 = a0 + a6, b2 = a4 + a2, b4 = a4 - a2, b6 = a0 - a6;
    int b1 = a1 + (a7 >> 2), b7 = a7 - (a1 >> 2);
    int b3 = a3 + (a5 >> 2), b5 = (a3 >> 2) - a5;

    c[0] = b0 + b7;
    c[step] = b2 + b5;
    c[2 * step] = b4 + b3;
    c[3 * step] = b6 + b1;
    c[4 * step] = b6 - b1;
    c[5 * step] = b4 - b3;
    c[6 * step] = b2 - b5;
    c[7 * step] = b0 - b7;
}

static void transform8(int32_t *c, uint8_t *out, int stride)
{
    int i, j;

    for (i = 0; i < 8; i++) {
        transform8_line(c + i * 8, 1);
    }
    for (i = 0; i < 8; i++) {
        transform8_line(c + i, 8);
    }
    for (i = 0; i < 8; i++) {
        for (j = 0; j < 8; j++) {
            out[i * stride + j] = clip8(out[i * stride + j] +
                                        ((c[i * 8 + j] + 32) >> 6));
        }
    }
}

/* Coefficients times scale and 2^shift. They can be anything, so no signs. */
static int32_t scale(int32_t value, uint32_t factor, int shift)
{
    uint32_t product = (uint32_t)value * factor;

    return shift >= 0 ? (int32_t)(product << shift) :
           (int32_t)(product + (1u << (-shift - 1))) >> -shift;
}

static void hadamard4(int32_t *c)
{
    int i, k;

    for (k = 0; k < 2; k++) {
        unsigned line = k ? 1 : 4, step = k ? 4 : 1;

        for (i = 0; i < 4; i++) {
            int32_t *r = c + i * line;
            int e = r[0] + r[2 * step], f = r[0] - r[2 * step];
            int g = r[step] - r[3 * step], h = r[step] + r[3 * step];

            r[0] = e + h;
            r[step] = f + g;
            r[2 * step] = f - g;
            r[3 * step] = e - h;
        }
    }
}

static void init_scales(Decoder *d)
{
    static const uint8_t adjust4[6][3] = {
        { 10, 16, 13 }, { 11, 18, 14 }, { 13, 20, 16 },
        { 14, 23, 18 }, { 16, 25, 20 }, { 18, 29, 23 },
    };
    static const uint8_t adjust8[6][6] = {
        { 20, 18, 32, 19, 25, 24 }, { 22, 19, 35, 21, 28, 26 },
        { 26, 23, 42, 24, 33, 31 }, { 28, 25, 45, 26, 35, 33 },
        { 32, 28, 51, 30, 40, 38 }, { 36, 32, 58, 34, 46, 43 },
    };
    int i, k, qp;

    for (qp = 0; qp < 6; qp++) {
        for (i = 0; i < 16; i++) {
            int x = i & 1, y = (i >> 2) & 1;

            for (k = 0; k < 6; k++) {
                d->scale4[k][qp][i] = d->p->scaling4[k][i] *
                                      adjust4[qp][x != y ? 2 : x];
            }
        }
        for (i = 0; i < 64; i++) {
            int x = i & 3, y = (i >> 3) & 3, n;

            if (x & 1 || y & 1) {
                n = x & y & 1 ? 1 : !x || !y ? 3 : 5;
            } else {
                n = !x && !y ? 0 : x && y ? 2 : 4;
            }
            for (k = 0; k < 2; k++) {
                d->scale8[k][qp][i] = d->p->scaling8[k][i] * adjust8[qp][n];
            }
        }
    }
}

/* 8.3: intra prediction */

/* Pixels of this macroblock can be used to predict others from them */
static bool usable(const Decoder *d, const Mb *mb)
{
    return mb && (is_intra(mb) || !d->p->constrained_intra);
}

enum {
    VERTICAL, HORIZONTAL, DC, DOWN_LEFT, DOWN_RIGHT,
    VERTICAL_RIGHT, HORIZONTAL_DOWN, VERTICAL_LEFT, HORIZONTAL_UP,
};

/*
 * 8.3.1.2 and 8.3.2.2, which are the same but for the size. The pixels around
 * are in a line, from the lowest on the left over the corner e[0] to the right.
 */
static void predict_directional(uint8_t *out, int stride, int size,
                                int mode, const uint8_t *e)
{
    int x, y;

#define TWO(i)      ((e[i] + e[(i) + 1] + 1) >> 1)
#define THREE(i)    ((e[(i) - 1] + 2 * e[i] + e[(i) + 1] + 2) >> 2)
    for (y = 0; y < size; y++) {
        for (x = 0; x < size; x++) {
            int value, z;

            switch (mode) {
            case VERTICAL:
                value = e[x + 1];
                break;
            case HORIZONTAL:
                value = e[-y - 1];
                break;
            case DOWN_LEFT:
                value = x + y == 2 * size - 2 ?
                        (e[2 * size - 1] + 3 * e[2 * size] + 2) >> 2 :
                        THREE(x + y + 2);
                break;
            case DOWN_RIGHT:
                value = THREE(x - y);
                break;
            case VERTICAL_RIGHT:
                z = 2 * x - y;
                value = z < 0 ? THREE(z == -1 ? 0 : 2 * x - y + 1) :
                        z & 1 ? THREE(x - (y >> 1)) : TWO(x - (y >> 1));
                break;
            case HORIZONTAL_DOWN:
                z = 2 * y - x;
                value = z < 0 ? THREE(z == -1 ? 0 : x - 2 * y - 1) :
                        z & 1 ? THREE((x >> 1) - y) : TWO((x >> 1) - y - 1);
                break;
            case VERTICAL_LEFT:
                z = x + (y >> 1) + 1;
                value = y & 1 ? THREE(z + 1) : TWO(z);
                break;
            default: /* HORIZONTAL_UP */
                z = x + 2 * y;
                if (z > 2 * size - 3) {
                    value = e[-size];
                } else if (z == 2 * size - 3) {
                    value = (e[1 - size] + 3 * e[-size] + 2) >> 2;
                } else {
                    z = y + (x >> 1) + 1;
                    value = x & 1 ? THREE(-z - 1) : TWO(-z - 1);
                }
                break;
            }
            out[y * stride + x] = value;
        }
    }
#undef TWO
#undef THREE
}

/* For one 4x4 or 8x8 block. In units of 4 pixels. */
static bool predict_intra_block(Decoder *d, uint8_t *out, int x, int y,
                                int size, int mode)
{
    int stride = d->p->stride;
    int w = size / 4, i, sum = 0;
    bool left = usable(d, neighbour(d, x - 1, y));
    bool above = usable(d, neighbour(d, x, y - 1));
    bool corner = usable(d, neighbour(d, x - 1, y - 1));
    bool right = usable(d, neighbour(d, x + w, y - 1));
    uint8_t raw[33], smooth[33], *e = raw + 16;

    if (y > 0 && (x + w > 3 || block_row[block_index(x + w, y - 1)] >
                               block_row[block_index(x, y)])) {
        right = false;
    }
    switch (mode) {
    case VERTICAL:
    case DOWN_LEFT:
    case VERTICAL_LEFT:
        if (!above) {
            return false;
        }
        break;
    case HORIZONTAL:
    case HORIZONTAL_UP:
        if (!left) {
            return false;
        }
        break;
    case DC:
        break;
    default:
        if (!left || !above || !corner) {
            return false;
        }
        break;
    }

    memset(raw, 128, sizeof(raw));
    if (left) {
        for (i = 0; i < size; i++) {
            e[-1 - i] = out[i * stride - 1];
        }
    }
    if (corner) {
        e[0] = out[-stride - 1];
    }
    if (above) {
        memcpy(e + 1, out - stride, size);
        if (right) {
            memcpy(e + 1 + size, out - stride + size, size);
        } else {
            memset(e + 1 + size, e[size], size);
        }
    }
    if (size == 8) {
        /* 8.3.2.2.1: smooth the pixels around */
        uint8_t *s = smooth + 16;

        memset(smooth, 128, sizeof(smooth));
        if (left) {
            s[-1] = ((corner ? e[0] : e[-1]) + 2 * e[-1] + e[-2] + 2) >> 2;
            for (i = 2; i < 8; i++) {
                s[-i] = (e[1 - i] + 2 * e[-i] + e[-1 - i] + 2) >> 2;
            }
            s[-8] = (e[-7] + 3 * e[-8] + 2) >> 2;
        }
        if (corner) {
            s[0] = ((left ? e[-1] : e[0]) + 2 * e[0] +
                    (above ? e[1] : e[0]) + 2) >> 2;
        }
        if (above) {
            s[1] = ((corner ? e[0] : e[1]) + 2 * e[1] + e[2] + 2) >> 2;
            for (i = 2; i < 16; i++) {
                s[i] = (e[i - 1] + 2 * e[i] + e[i + 1] + 2) >> 2;
            }
            s[16] = (e[15] + 3 * e[16] + 2) >> 2;
        }
        e = s;
    }

    if (mode != DC) {
        predict_directional(out, stride, size, mode, e);
        return true;
    }
    for (i = 1; i <= size; i++) {
        sum += (left ? e[-i] : 0) + (above ? e[i] : 0);
    }
    if (left && above) {
        sum = (sum + size) / (2 * size);
    } else {
        sum = left || above ? (sum + size / 2) / size : 128;
    }
    for (i = 0; i < size; i++) {
        memset(out + i * stride, sum, size);
    }
    return true;
}

/* 8.3.3.4 and 8.3.4.4 */
static void predict_plane(uint8_t *out, int stride, int step, int size)
{
    const uint8_t *above = out - stride;
    int half = size / 2, h = 0, v = 0, a, b, c, i, x, y;

    for (i = 1; i <= half; i++) {
        int low = half - 1 - i;     /* -1 is the corner */

        h += i * (above[(half - 1 + i) * step] - above[low * step]);
        v += i * (out[(half - 1 + i) * stride - step] -
                  out[low * stride - step]);
    }
    a = 16 * (out[(size - 1) * stride - step] + above[(size - 1) * step]);
    b = size == 16 ? (5 * h + 32) >> 6 : (34 * h + 32) >> 6;
    c = size == 16 ? (5 * v + 32) >> 6 : (34 * v + 32) >> 6;
    for (y = 0; y < size; y++) {
        for (x = 0; x < size; x++) {
            out[y * stride + x * step] =
                clip8((a + b * (x - half + 1) + c * (y - half + 1) + 16) >> 5);
        }
    }
}

static bool predict_intra16(Decoder *d, uint8_t *out)
{
    int stride = d->p->stride;
    bool left = usable(d, d->a), above = usable(d, d->b);
    int i, sum = 0;

    switch (d->intra16_mode) {
    case 0:
        for (i = 0; above && i < 16; i++) {
            memcpy(out + i * stride, out - stride, 16);
        }
        return above;
    case 1:
        for (i = 0; left && i < 16; i++) {
            memset(out + i * stride, out[i * stride - 1], 16);
        }
        return left;
    case 2:
        for (i = 0; i < 16; i++) {
            sum += (left ? out[i * stride - 1] : 0) +
                   (above ? out[i - stride] : 0);
        }
        if (left && above) {
            sum = (sum + 16) >> 5;
        } else {
            sum = left || above ? (sum + 8) >> 4 : 128;
        }
        for (i = 0; i < 16; i++) {
            memset(out + i * stride, sum, 16);
        }
        return true;
    default:
        if (!left || !above || !usable(d, d->d)) {
            return false;
        }
        predict_plane(out, stride, 1, 16);
        return true;
    }
}

static bool predict_intra_chroma(Decoder *d, uint8_t *out)
{
    int stride = d->p->stride_chroma;
    bool left = usable(d, d->a), above = usable(d, d->b);
    int plane, x, y, i;

    switch (d->mb->chroma_mode) {
    case 0:
        for (plane = 0; plane < 2; plane++, out++) {
            for (y = 0; y < 8; y += 4) {
                for (x = 0; x < 8; x += 4) {
                    int sum_a = 0, sum_b = 0, value;
                    /* Off the diagonal, one side is preferred */
                    bool use_a = left && !(x > y && above);
                    bool use_b = above && !(y > x && left);

                    for (i = 0; i < 4; i++) {
                        sum_a += use_a ? out[(y + i) * stride - 2] : 0;
                        sum_b += use_b ? out[(x + i) * 2 - stride] : 0;
                    }
                    value = use_a && use_b ? (sum_a + sum_b + 4) >> 3 :
                            use_a || use_b ? (sum_a + sum_b + 2) >> 2 : 128;
                    for (i = 0; i < 16; i++) {
                        out[(y + i / 4) * stride + (x + i % 4) * 2] = value;
                    }
                }
            }
        }
        return true;
    case 1:
        for (y = 0; left && y < 8; y++) {
            for (x = 0; x < 16; x++) {
                out[y * stride + x] = out[y * stride - 2 + x % 2];
            }
        }
        return left;
    case 2:
        for (y = 0; above && y < 8; y++) {
            memcpy(out + y * stride, out - stride, 16);
        }
        return above;
    default:
        if (!left || !above || !usable(d, d->d)) {
            return false;
        }
        predict_plane(out, stride, 2, 8);
        predict_plane(out + 1, stride, 2, 8);
        return true;
    }
}

/* 8.4.2: prediction from other pictures */

/*
 * Pixels of a picture that may be outside of it, where the last ones repeat.
 * The size and x are in bytes, with step bytes for each pixel.
 */
static const uint8_t *fetch(const uint8_t *in, int *stride, int width,
                            int height, int step, int x, int y, int w, int h,
                            uint8_t *buffer)
{
    int i, j;

    if (x >= 0 && y >= 0 && x + w <= width && y + h <= height) {
        return in + (size_t)y * *stride + x * step;
    }
    for (j = 0; j < h; j++) {
        const uint8_t *line = in + (size_t)clip(y + j, 0, height - 1) * *stride;

        for (i = 0; i < w; i++) {
            memcpy(buffer + j * 64 + i * step,
                   line + clip(x + i, 0, width - 1) * step, step);
        }
    }
    *stride = 64;
    return buffer;
}

#define TAP(p, s) \
    ((p)[-2 * (s)] - 5 * (p)[-(s)] + 20 * (p)[0] + 20 * (p)[s] - \
     5 * (p)[2 * (s)] + (p)[3 * (s)])

static void average(uint8_t *out, const uint8_t *in, int stride, int w, int h)
{
    int x, y;

    for (y = 0; y < h; y++) {
        for (x = 0; x < w; x++) {
            out[y * 16 + x] = (out[y * 16 + x] + in[y * stride + x] + 1) >> 1;
        }
    }
}

static void half_across(uint8_t *out, const uint8_t *in, int stride, int w,
                        int h)
{
    int x, y;

    for (y = 0; y < h; y++) {
        for (x = 0; x < w; x++) {
            out[y * 16 + x] = clip8((TAP(in + y * stride + x, 1) + 16) >> 5);
        }
    }
}

static void half_down(uint8_t *out, const uint8_t *in, int stride, int w,
                      int h)
{
    int x, y;

    for (y = 0; y < h; y++) {
        for (x = 0; x < w; x++) {
            out[y * 16 + x] = clip8((TAP(in + y * stride + x, stride) + 16)
                                    >> 5);
        }
    }
}

static void half_both(uint8_t *out, const uint8_t *in, int stride, int w,
                      int h)
{
    int16_t between[21 * 16];
    int x, y;

    in -= 2 * stride;
    for (y = 0; y < h + 5; y++) {
        for (x = 0; x < w; x++) {
            between[y * 16 + x] = TAP(in + y * stride + x, 1);
        }
    }
    for (y = 0; y < h; y++) {
        for (x = 0; x < w; x++) {
            out[y * 16 + x] = clip8((TAP(between + (y + 2) * 16 + x, 16) + 512)
                                    >> 10);
        }
    }
}

/* 8.4.2.2.1. Of the pixels in between, a quarter is the mean of two others. */
static void motion_luma(const Decoder *d, const H264Reference *r, int x, int y,
                        int w, int h, const int16_t *mv, uint8_t *out)
{
    uint8_t buffer[64 * 21], other[256];
    int stride = d->p->stride;
    int dx = mv[0] & 3, dy = mv[1] & 3, i;
    const uint8_t *in = fetch(r->luma, &stride, d->p->width * 16,
                              d->p->height * 16, 1, x + (mv[0] >> 2) - 2,
                              y + (mv[1] >> 2) - 2, w + 5, h + 5, buffer);

    in += 2 * stride + 2;
    if (!dy) {
        if (!dx) {
            for (i = 0; i < h; i++) {
                memcpy(out + i * 16, in + i * stride, w);
            }
            return;
        }
        half_across(out, in, stride, w, h);
        if (dx != 2) {
            average(out, in + (dx == 3), stride, w, h);
        }
    } else if (!dx) {
        half_down(out, in, stride, w, h);
        if (dy != 2) {
            average(out, in + (dy == 3) * stride, stride, w, h);
        }
    } else if (dx == 2) {
        half_both(out, in, stride, w, h);
        if (dy != 2) {
            half_across(other, in + (dy == 3) * stride, stride, w, h);
            average(out, other, 16, w, h);
        }
    } else {
        half_down(out, in + (dx == 3), stride, w, h);
        if (dy == 2) {
            half_both(other, in, stride, w, h);
        } else {
            half_across(other, in + (dy == 3) * stride, stride, w, h);
        }
        average(out, other, 16, w, h);
    }
}

/* 8.4.2.2.2. Of both colours, as in NV12. */
static void motion_chroma(const Decoder *d, const H264Reference *r, int x,
                          int y, int w, int h, const int16_t *mv, uint8_t *out)
{
    uint8_t buffer[64 * 9];
    int stride = d->p->stride_chroma;
    int dx = mv[0] & 7, dy = mv[1] & 7, i, j;
    const uint8_t *in = fetch(r->chroma, &stride, d->p->width * 8,
                              d->p->height * 8, 2, x + (mv[0] >> 3),
                              y + (mv[1] >> 3), w + 1, h + 1, buffer);

    for (j = 0; j < h; j++) {
        for (i = 0; i < w * 2; i++) {
            const uint8_t *p = in + j * stride + i;

            out[j * 16 + i] = ((8 - dx) * (8 - dy) * p[0] +
                               dx * (8 - dy) * p[2] +
                               (8 - dx) * dy * p[stride] +
                               dx * dy * p[stride + 2] + 32) >> 6;
        }
    }
}

/* 8.4.2.3 */
static void weigh_one(uint8_t *out, int stride, const uint8_t *in, int w,
                      int h, int step, int weight, int offset, int shift)
{
    int x, y, round = shift ? 1 << (shift - 1) : 0;

    for (y = 0; y < h; y++) {
        for (x = 0; x < w * step; x += step) {
            out[y * stride + x] = clip8(((in[y * 16 + x] * weight + round)
                                         >> shift) + offset);
        }
    }
}

static void weigh_two(uint8_t *out, int stride, const uint8_t *in0,
                      const uint8_t *in1, int w, int h, int step, int weight0,
                      int weight1, int offset, int shift)
{
    int x, y;

    for (y = 0; y < h; y++) {
        for (x = 0; x < w * step; x += step) {
            out[y * stride + x] = clip8(((in0[y * 16 + x] * weight0 +
                                          in1[y * 16 + x] * weight1 +
                                          (1 << shift)) >> (shift + 1)) +
                                        offset);
        }
    }
}

static void put_block(uint8_t *out, int stride, const uint8_t *in, int w,
                      int h)
{
    int y;

    for (y = 0; y < h; y++) {
        memcpy(out + y * stride, in + y * 16, w);
    }
}

/* A part of the macroblock, in units of 4 pixels */
static void predict_inter_part(const Decoder *d, uint8_t *luma,
                               uint8_t *chroma, int x, int y, int size)
{
    const Mb *mb = d->mb;
    const H264Slice *s = &d->s;
    unsigned b8 = block8_index(x, y);
    int stride = d->p->stride;
    int stride_chroma = d->p->stride_chroma;
    uint8_t y_part[2][256], c_part[2][128];
    int list, plane, w = size * 4, w_chroma = size * 2;
    int ref0 = mb->ref[0][b8], ref1 = mb->ref[1][b8];
    bool explicit_weights = s->type == H264_SLICE_P ? d->p->weighted_pred :
                            d->p->weighted_bipred == 1;

    luma += (y * stride + x) * 4;
    chroma += y * 2 * stride_chroma + x * 4;
    for (list = 0; list < 2; list++) {
        const int16_t *mv = mb->mv[list][y * 4 + x];
        const H264Reference *r;

        if (mb->ref[list][b8] < 0) {
            continue;
        }
        r = &d->p->refs[mb->slot[list][b8]];
        motion_luma(d, r, d->x * 16 + x * 4, d->y * 16 + y * 4, w, w, mv,
                    y_part[list]);
        motion_chroma(d, r, d->x * 8 + x * 2, d->y * 8 + y * 2, w_chroma,
                      w_chroma, mv, c_part[list]);
    }

    if (ref0 >= 0 && ref1 >= 0) {
        if (explicit_weights) {
            const H264Weight *w0 = &s->weights[0][ref0];
            const H264Weight *w1 = &s->weights[1][ref1];

            weigh_two(luma, stride, y_part[0], y_part[1], w, w, 1,
                      w0->weight[0], w1->weight[0],
                      (w0->offset[0] + w1->offset[0] + 1) >> 1, s->denom[0]);
            for (plane = 0; plane < 2; plane++) {
                weigh_two(chroma + plane, stride_chroma, c_part[0] + plane,
                          c_part[1] + plane, w_chroma, w_chroma, 2,
                          w0->weight[1 + plane], w1->weight[1 + plane],
                          (w0->offset[1 + plane] + w1->offset[1 + plane] + 1)
                          >> 1, s->denom[1]);
            }
            return;
        }
        if (d->p->weighted_bipred == 2) {
            bool valid;
            int second = distance_scale(d, s->refs[0][ref0], s->refs[1][ref1],
                                        &valid) >> 2;

            if (!valid || s->refs[1][ref1] & H264_LONG_TERM || second < -64 ||
                second > 128) {
                second = 32;
            }
            if (second != 32) {
                weigh_two(luma, stride, y_part[0], y_part[1], w, w, 1,
                          64 - second, second, 0, 5);
                weigh_two(chroma, stride_chroma, c_part[0], c_part[1], w,
                          w_chroma, 1, 64 - second, second, 0, 5);
                return;
            }
        }
        average(y_part[0], y_part[1], 16, w, w);
        average(c_part[0], c_part[1], 16, w, w_chroma);
        list = 0;
    } else {
        list = ref0 < 0;
        if (explicit_weights) {
            const H264Weight *one = &s->weights[list][list ? ref1 : ref0];

            weigh_one(luma, stride, y_part[list], w, w, 1, one->weight[0],
                      one->offset[0], s->denom[0]);
            for (plane = 0; plane < 2; plane++) {
                weigh_one(chroma + plane, stride_chroma, c_part[list] + plane,
                          w_chroma, w_chroma, 2, one->weight[1 + plane],
                          one->offset[1 + plane], s->denom[1]);
            }
            return;
        }
    }
    put_block(luma, stride, y_part[list], w, w);
    put_block(chroma, stride_chroma, c_part[list], w, w_chroma);
}

static bool same_motion(const Mb *mb, int x, int y, int size)
{
    int list, i, j;

    for (list = 0; list < 2; list++) {
        for (j = y; j < y + size; j++) {
            for (i = x; i < x + size; i++) {
                if (mb->ref[list][block8_index(i, j)] !=
                    mb->ref[list][block8_index(x, y)] ||
                    memcmp(mb->mv[list][j * 4 + i], mb->mv[list][y * 4 + x],
                           sizeof(mb->mv[0][0]))) {
                    return false;
                }
            }
        }
    }
    return true;
}

static void predict_inter(const Decoder *d, uint8_t *luma, uint8_t *chroma)
{
    int i, k;

    if (same_motion(d->mb, 0, 0, 4)) {
        predict_inter_part(d, luma, chroma, 0, 0, 4);
        return;
    }
    for (i = 0; i < 4; i++) {
        int x = (i & 1) * 2, y = i & 2;

        if (same_motion(d->mb, x, y, 2)) {
            predict_inter_part(d, luma, chroma, x, y, 2);
            continue;
        }
        for (k = 0; k < 4; k++) {
            predict_inter_part(d, luma, chroma, x + (k & 1), y + (k >> 1), 1);
        }
    }
}

/* 7.3.5: macroblocks */

static unsigned read_intra_type(Decoder *d, unsigned base, bool only_intra)
{
    unsigned type, step = only_intra;

    if (only_intra) {
        unsigned context = (d->a && d->a->type != MB_INTRA4 &&
                            d->a->type != MB_INTRA8) +
                           (d->b && d->b->type != MB_INTRA4 &&
                            d->b->type != MB_INTRA8);

        if (!cabac_read(d, base + context)) {
            return 0;
        }
        base += 2;
    } else if (!cabac_read(d, base)) {
        return 0;
    }
    if (cabac_terminate(d)) {
        return 25;
    }
    type = 1 + 12 * cabac_read(d, base + 1);
    if (cabac_read(d, base + 2)) {
        type += 4 + 4 * cabac_read(d, base + 2 + step);
    }
    type += 2 * cabac_read(d, base + 3 + step);
    return type + cabac_read(d, base + 3 + 2 * step);
}

static unsigned read_type_p(Decoder *d)
{
    if (cabac_read(d, 14)) {
        return 5 + read_intra_type(d, 17, false);
    }
    if (cabac_read(d, 15)) {
        return 2 - cabac_read(d, 17);
    }
    return 3 * cabac_read(d, 16);
}

static unsigned read_type_b(Decoder *d)
{
    unsigned context = (d->a && !(d->a->direct & WHOLE)) +
                       (d->b && !(d->b->direct & WHOLE));
    unsigned bits;

    if (!cabac_read(d, 27 + context)) {
        return 0;
    }
    if (!cabac_read(d, 30)) {
        return 1 + cabac_read(d, 32);
    }
    bits = cabac_read(d, 31) << 3;
    bits |= cabac_read(d, 32) << 2;
    bits |= cabac_read(d, 32) << 1;
    bits |= cabac_read(d, 32);
    switch (bits) {
    case 0 ... 7:
        return bits + 3;
    case 13:
        return 23 + read_intra_type(d, 32, false);
    case 14:
        return 11;
    case 15:
        return 22;
    default:
        bits = bits << 1 | cabac_read(d, 32);
        return bits - 4;
    }
}

static unsigned read_sub_type(Decoder *d)
{
    unsigned type;

    if (!d->p->cabac) {
        return bits_ue(&d->bits);
    }
    if (d->s.type == H264_SLICE_P) {
        return cabac_read(d, 21) ? 0 : !cabac_read(d, 22) ? 1 :
               cabac_read(d, 23) ? 2 : 3;
    }
    if (!cabac_read(d, 36)) {
        return 0;
    }
    if (!cabac_read(d, 37)) {
        return 1 + cabac_read(d, 39);
    }
    type = 3;
    if (cabac_read(d, 38)) {
        if (cabac_read(d, 39)) {
            return 11 + cabac_read(d, 39);
        }
        type += 4;
    }
    type += 2 * cabac_read(d, 39);
    return type + cabac_read(d, 39);
}

static bool ref_above_zero(const Decoder *d, int list, int x, int y)
{
    const Mb *mb = neighbour(d, x, y);
    unsigned b8 = block8_index(x, y);

    return mb && !(mb->direct & 1 << b8) && mb->ref[list][b8] > 0;
}

static int read_ref(Decoder *d, int list, int x, int y)
{
    unsigned ref = 0, context;

    if (d->s.num_refs[list] == 1) {
        return 0;
    }
    if (!d->p->cabac) {
        ref = bits_te(&d->bits, d->s.num_refs[list] - 1);
    } else {
        context = ref_above_zero(d, list, x - 1, y) +
                  2 * ref_above_zero(d, list, x, y - 1);
        while (ref < H264_LIST_SIZE && cabac_read(d, 54 + context)) {
            ref++;
            context = (context >> 2) + 4;
        }
    }
    return ref < d->s.num_refs[list] ? ref : -1;
}

static int read_mvd(Decoder *d, unsigned base, unsigned around, uint8_t *size)
{
    int value = 0;

    if (!d->p->cabac) {
        return bits_se(&d->bits);
    }
    if (cabac_read(d, base + (around > 2) + (around > 32))) {
        unsigned context = base + 3, k = 3;

        value = 1;
        while (value < 9 && cabac_read(d, context)) {
            if (value < 4) {
                context++;
            }
            value++;
        }
        if (value == 9) {
            while (k < 16 && cabac_bypass(d)) {
                value += 1 << k++;
            }
            while (k--) {
                value += cabac_bypass(d) << k;
            }
        }
    }
    *size = MIN(value, 255);
    return value && cabac_bypass(d) ? -value : value;
}

static void read_mv(Decoder *d, int list, int x, int y, int w, int h)
{
    static const uint8_t none[2];
    Mb *mb = d->mb;
    const Mb *a = neighbour(d, x - 1, y), *b = neighbour(d, x, y - 1);
    const uint8_t *mvd_a = a ? a->mvd[list][block_index(x - 1, y)] : none;
    const uint8_t *mvd_b = b ? b->mvd[list][block_index(x, y - 1)] : none;
    uint8_t mvd[2] = { };
    int16_t mv[2];
    int i, j;

    predict_mv(d, list, x, y, w, h, mb->ref[list][block8_index(x, y)], mv);
    mv[0] += read_mvd(d, 40, mvd_a[0] + mvd_b[0], &mvd[0]);
    mv[1] += read_mvd(d, 47, mvd_a[1] + mvd_b[1], &mvd[1]);
    fill_mv(mb->mv[list], x, y, w, h, mv);
    for (j = y; j < y + h; j++) {
        for (i = x; i < x + w; i++) {
            memcpy(mb->mvd[list][j * 4 + i], mvd, sizeof(mvd));
        }
    }
}

/* Bits for the lists that a prediction uses */
enum { L0 = 1, L1 = 2, BI = 3 };

/* Returns whether the 8x8 transform is possible, or -1 for an error */
static int read_inter(Decoder *d, unsigned type)
{
    static const uint8_t lists[22][2] = {
        { }, { L0, L0 }, { L1, L1 }, { BI, BI }, { L0, L0 }, { L0, L0 },
        { L1, L1 }, { L1, L1 }, { L0, L1 }, { L0, L1 }, { L1, L0 }, { L1, L0 },
        { L0, BI }, { L0, BI }, { L1, BI }, { L1, BI }, { BI, L0 }, { BI, L0 },
        { BI, L1 }, { BI, L1 }, { BI, BI }, { BI, BI },
    };
    static const uint8_t sub_lists[13] = {
        0, L0, L1, BI, L0, L0, L1, L1, BI, BI, L0, L1, BI,
    };
    /* 1 for halves above each other, 2 for side by side, 3 for quarters */
    static const uint8_t sub_shapes[13] = {
        0, 0, 0, 0, 1, 2, 1, 2, 1, 2, 3, 3, 3,
    };
    Mb *mb = d->mb;
    bool is_b = d->s.type == H264_SLICE_B, transform8 = true;
    int list, i, k, w = 4, h = 4;
    uint8_t use[4], shape[4] = { };
    unsigned direct = 0;

    if (type == (is_b ? 22 : 3) || (!is_b && type == 4)) {
        for (i = 0; i < 4; i++) {
            unsigned sub = read_sub_type(d);

            if (sub > (is_b ? 12 : 3)) {
                return -1;
            }
            use[i] = is_b ? sub_lists[sub] : L0;
            shape[i] = is_b ? sub_shapes[sub] : sub;
            if (is_b && !sub) {
                direct |= 1 << i;
                transform8 = transform8 && d->p->direct_8x8;
            }
            transform8 = transform8 && !shape[i];
        }
        if (direct) {
            predict_direct(d, direct);
        }
        w = h = 2;
    } else if (is_b) {
        if (type > 3) {
            w = type & 1 ? 2 : 4;
            h = type & 1 ? 4 : 2;
        }
        use[0] = lists[type][0];
        use[3] = lists[type][1];
        use[1] = w == 2 ? use[3] : use[0];
        use[2] = w == 2 ? use[0] : use[3];
    } else {
        w = type == 2 ? 2 : 4;
        h = type == 1 ? 2 : 4;
        memset(use, L0, sizeof(use));
    }

    for (list = 0; list < 2; list++) {
        for (i = 0; i < 4; i++) {
            if (direct & 1 << i) {
                continue;
            }
            if (!(use[i] & 1 << list)) {
                mb->ref[list][i] = NO_REF;
            } else if ((i & 1 && w == 4) || (i & 2 && h == 4)) {
                /* The part has started in another block */
                mb->ref[list][i] = mb->ref[list][w == 4 ? i & 2 : i & 1];
                if (w == 4 && h == 4) {
                    mb->ref[list][i] = mb->ref[list][0];
                }
            } else {
                /* P type 4 has no references, all are the first */
                int ref = !is_b && type == 4 ? 0 :
                          read_ref(d, list, (i & 1) * 2, i & 2);

                if (ref < 0) {
                    return -1;
                }
                mb->ref[list][i] = ref;
            }
        }
    }
    for (list = 0; list < 2; list++) {
        for (i = 0; i < 4; i++) {
            int x = (i & 1) * 2, y = i & 2;

            if (direct & 1 << i || !(use[i] & 1 << list) ||
                (i & 1 && w == 4) || (i & 2 && h == 4)) {
                continue;
            }
            if (w == 2 && h == 2 && shape[i]) {
                int sub_w = shape[i] & 2 ? 1 : 2, sub_h = shape[i] & 1 ? 1 : 2;

                for (k = 0; k < 4; k++) {
                    if ((k & 1 && sub_w == 2) || (k & 2 && sub_h == 2)) {
                        continue;
                    }
                    read_mv(d, list, x + (k & 1), y + (k >> 1), sub_w, sub_h);
                }
            } else {
                read_mv(d, list, x, y, w, h);
            }
        }
    }
    return transform8;
}

static void read_intra_modes(Decoder *d)
{
    Mb *mb = d->mb;
    int i, k, step = mb->type == MB_INTRA8 ? 4 : 1;

    for (i = 0; i < 16; i += step) {
        int x = block_row[i] & 3, y = block_row[i] >> 2, mode, rest;
        const Mb *a = neighbour(d, x - 1, y), *b = neighbour(d, x, y - 1);
        bool same;

        if (!usable(d, a) || !usable(d, b)) {
            mode = DC;
        } else {
            mode = MIN(a->modes[block_index(x - 1, y)],
                       b->modes[block_index(x, y - 1)]);
        }
        if (d->p->cabac) {
            same = cabac_read(d, 68);
            if (!same) {
                rest = cabac_read(d, 69);
                rest |= cabac_read(d, 69) << 1;
                rest |= cabac_read(d, 69) << 2;
            }
        } else {
            same = bits_read(&d->bits, 1);
            if (!same) {
                rest = bits_read(&d->bits, 3);
            }
        }
        if (!same) {
            mode = rest + (rest >= mode);
        }
        for (k = 0; k < step; k++) {
            mb->modes[block_row[i + k]] = mode;
        }
    }
}

static unsigned read_chroma_mode(Decoder *d)
{
    if (!d->p->cabac) {
        return bits_ue(&d->bits);
    }
    if (!cabac_read(d, 64 + (d->a && d->a->chroma_mode) +
                    (d->b && d->b->chroma_mode))) {
        return 0;
    }
    return !cabac_read(d, 67) ? 1 : !cabac_read(d, 67) ? 2 : 3;
}

static bool pattern_missing(const Decoder *d, int x, int y)
{
    const Mb *mb = neighbour(d, x, y);

    return mb && !(mb->pattern & 1 << block8_index(x, y));
}

static unsigned read_pattern(Decoder *d)
{
    unsigned i, a, b;

    if (!d->p->cabac) {
        unsigned code = bits_ue(&d->bits);

        return code < 48 ? h264_block_pattern[is_intra(d->mb)][code] : 48;
    }
    d->mb->pattern = 0;
    for (i = 0; i < 4; i++) {
        int x = (i & 1) * 2, y = i & 2;

        d->mb->pattern |= cabac_read(d, 73 + pattern_missing(d, x - 1, y) +
                                     2 * pattern_missing(d, x, y - 1)) << i;
    }
    a = d->a ? d->a->pattern >> 4 : 0;
    b = d->b ? d->b->pattern >> 4 : 0;
    if (!cabac_read(d, 77 + !!a + 2 * !!b)) {
        return d->mb->pattern;
    }
    return d->mb->pattern | 16 << cabac_read(d, 81 + (a == 2) + 2 * (b == 2));
}

static bool read_qp_delta(Decoder *d)
{
    int delta;

    if (d->p->cabac) {
        unsigned context = d->last_delta;

        for (delta = 0; cabac_read(d, 60 + context); delta++) {
            context = 2 + (context >> 1);
            if (delta > 104) {
                return false;
            }
        }
        delta = delta & 1 ? (delta + 1) / 2 : -(delta / 2);
    } else {
        delta = bits_se(&d->bits);
    }
    if (abs(delta) > 26) {
        return false;
    }
    d->last_delta = delta != 0;
    d->qp = (d->qp + delta + 52) % 52;
    return true;
}

/* 8.5.8 */
static int chroma_qp(const Decoder *d, int qp, int plane)
{
    static const uint8_t table[22] = {
        29, 30, 31, 32, 32, 33, 34, 34, 35, 35, 36,
        36, 37, 37, 37, 38, 38, 38, 39, 39, 39, 39,
    };

    qp = clip(qp + d->p->chroma_qp[plane], 0, 51);
    return qp < 30 ? qp : table[qp - 30];
}

static void set_qp(Decoder *d, int qp)
{
    d->mb->qp = qp;
    d->mb->qp_chroma[0] = chroma_qp(d, qp, 0);
    d->mb->qp_chroma[1] = chroma_qp(d, qp, 1);
}

/* 7.3.5.3: all coefficients of a macroblock, scaled */
static bool read_residual(Decoder *d)
{
    static const uint8_t dc_scan[4] = { 0, 1, 2, 3 };
    Mb *mb = d->mb;
    bool intra16 = mb->type == MB_INTRA16, intra = is_intra(mb);
    int i, k, n, plane, qp = mb->qp;
    const uint32_t *factors = d->scale4[intra ? 0 : 3][qp % 6];

    if (intra16) {
        int32_t dc[16] = { };

        n = read_block(d, dc, zigzag4, 16, CAT_DC16,
                       d->p->cabac ? dc_bit(d->a, 0) : coeffs_at(d, -1, 0),
                       d->p->cabac ? dc_bit(d->b, 0) : coeffs_at(d, 0, -1));
        if (n < 0) {
            return false;
        }
        if (n) {
            mb->dc |= 1;
            hadamard4(dc);
            for (i = 0; i < 16; i++) {
                d->coeffs[i * 16] = scale(dc[block_row[i]], factors[0],
                                          qp / 6 - 6);
            }
        }
    }
    for (i = 0; i < 16; i++) {
        int32_t *c = d->coeffs + i * 16;
        int x = block_row[i] & 3, y = block_row[i] >> 2;

        if (!(mb->pattern & 1 << i / 4)) {
            i |= 3;
            continue;
        }
        if (mb->transform8 && d->p->cabac) {
            n = cabac_block(d, c, zigzag8, 64, CAT_LUMA8);
            for (k = 0; k < 4; k++) {
                mb->coeffs[block_row[i + k]] = n;
            }
            i += 3;
            continue;
        }
        if (mb->transform8) {
            uint8_t scan[16];

            for (k = 0; k < 16; k++) {
                scan[k] = zigzag8[k * 4 + i % 4];
            }
            n = read_block(d, d->coeffs + (i & ~3) * 16, scan, 16, CAT_LUMA4,
                           coeffs_at(d, x - 1, y), coeffs_at(d, x, y - 1));
        } else if (intra16) {
            n = read_block(d, c, zigzag4 + 1, 15, CAT_AC16,
                           coeffs_at(d, x - 1, y), coeffs_at(d, x, y - 1));
        } else {
            n = read_block(d, c, zigzag4, 16, CAT_LUMA4,
                           coeffs_at(d, x - 1, y), coeffs_at(d, x, y - 1));
        }
        if (n < 0) {
            return false;
        }
        mb->coeffs[block_row[i]] = n;
        if (n && !mb->transform8) {
            for (k = intra16; k < 16; k++) {
                if (c[k]) {
                    c[k] = scale(c[k], factors[k], qp / 6 - 4);
                }
            }
        }
    }
    if (mb->transform8) {
        factors = d->scale8[!intra][qp % 6];
        for (i = 0; i < 256; i++) {
            if (d->coeffs[i]) {
                d->coeffs[i] = scale(d->coeffs[i], factors[i % 64],
                                     qp / 6 - 6);
            }
        }
    }

    for (plane = 0; plane < 2 && mb->pattern & 0x30; plane++) {
        int32_t dc[4] = { }, *c = d->coeffs + 256 + plane * 64;

        qp = mb->qp_chroma[plane];
        factors = d->scale4[(intra ? 1 : 4) + plane][qp % 6];
        n = read_block(d, dc, dc_scan, 4, CAT_CHROMA_DC,
                       dc_bit(d->a, 1 + plane), dc_bit(d->b, 1 + plane));
        if (n < 0) {
            return false;
        }
        if (n) {
            int sum[4] = {
                dc[0] + dc[1] + dc[2] + dc[3], dc[0] - dc[1] + dc[2] - dc[3],
                dc[0] + dc[1] - dc[2] - dc[3], dc[0] - dc[1] - dc[2] + dc[3],
            };

            mb->dc |= 2 << plane;
            for (i = 0; i < 4; i++) {
                c[i * 16] = (int32_t)(((uint32_t)sum[i] * factors[0])
                                      << (qp / 6)) >> 5;
            }
        }
    }
    for (plane = 0; plane < 2 && mb->pattern & 0x20; plane++) {
        qp = mb->qp_chroma[plane];
        factors = d->scale4[(intra ? 1 : 4) + plane][qp % 6];
        for (i = 0; i < 4; i++) {
            int32_t *c = d->coeffs + 256 + plane * 64 + i * 16;
            int x = i & 1, y = i >> 1;

            n = read_block(d, c, zigzag4 + 1, 15, CAT_CHROMA_AC,
                           coeffs_chroma_at(d, plane, x - 1, y),
                           coeffs_chroma_at(d, plane, x, y - 1));
            if (n < 0) {
                return false;
            }
            mb->coeffs[16 + plane * 4 + i] = n;
            for (k = 1; n && k < 16; k++) {
                c[k] = scale(c[k], factors[k], qp / 6 - 4);
            }
        }
    }
    return true;
}

static bool any_coeffs(const int32_t *c, int count)
{
    int32_t any = 0;
    int i;

    for (i = 0; i < count; i++) {
        any |= c[i];
    }
    return any;
}

/* Predicts the macroblock and adds the differences */
static bool make_pixels(Decoder *d)
{
    const Mb *mb = d->mb;
    int stride = d->p->stride, stride_chroma = d->p->stride_chroma;
    uint8_t *luma = d->p->luma + (d->y * stride + d->x) * 16;
    uint8_t *chroma = d->p->chroma + d->y * 8 * stride_chroma + d->x * 16;
    int i, plane;

    if (mb->type == MB_INTRA16) {
        if (!predict_intra16(d, luma)) {
            return false;
        }
    } else if (mb->type == MB_INTER) {
        predict_inter(d, luma, chroma);
        if (!mb->pattern) {
            return true;
        }
    }
    for (i = 0; i < 16; i++) {
        int x = block_row[i] & 3, y = block_row[i] >> 2;
        uint8_t *out = luma + (y * stride + x) * 4;
        int32_t *c = d->coeffs + i * 16;

        if (mb->transform8) {
            if (mb->type == MB_INTRA8 &&
                !predict_intra_block(d, out, x, y, 8, mb->modes[y * 4 + x])) {
                return false;
            }
            if (mb->pattern & 1 << i / 4) {
                transform8(c, out, stride);
            }
            i += 3;
            continue;
        }
        if (mb->type == MB_INTRA4 &&
            !predict_intra_block(d, out, x, y, 4, mb->modes[y * 4 + x])) {
            return false;
        }
        if ((mb->pattern & 1 << i / 4 || mb->dc & 1) && any_coeffs(c, 16)) {
            transform4(c, out, stride, 1);
        }
    }

    if (is_intra(mb) && !predict_intra_chroma(d, chroma)) {
        return false;
    }
    for (plane = 0; plane < 2 && mb->pattern & 0x30; plane++) {
        for (i = 0; i < 4; i++) {
            int32_t *c = d->coeffs + 256 + plane * 64 + i * 16;

            if (any_coeffs(c, 16)) {
                transform4(c, chroma + (i >> 1) * 4 * stride_chroma +
                           (i & 1) * 8 + plane, stride_chroma, 2);
            }
        }
    }
    return true;
}

static bool read_pcm(Decoder *d)
{
    Mb *mb = d->mb;
    Bits *b = &d->bits;
    uint8_t *luma = d->p->luma + (d->y * d->p->stride + d->x) * 16;
    uint8_t *chroma = d->p->chroma + d->y * 8 * d->p->stride_chroma +
                      d->x * 16;
    const uint8_t *in;
    int x, y;

    if (d->p->cabac) {
        /* Without those read ahead */
        b->pos = d->cabac.pos * 8 - d->cabac.ahead;
    }
    b->pos = ROUND_UP(b->pos, 8);
    if (b->pos + 384 * 8 > b->size) {
        return false;
    }
    in = b->data + b->pos / 8;
    b->pos += 384 * 8;
    for (y = 0; y < 16; y++) {
        memcpy(luma + y * d->p->stride, in + y * 16, 16);
    }
    for (y = 0; y < 8; y++) {
        for (x = 0; x < 8; x++) {
            chroma[y * d->p->stride_chroma + 2 * x] = in[256 + y * 8 + x];
            chroma[y * d->p->stride_chroma + 2 * x + 1] = in[320 + y * 8 + x];
        }
    }
    if (d->p->cabac) {
        cabac_start(d);
    }
    mb->pattern = 0x2f;
    mb->dc = 7;
    memset(mb->coeffs, 16, sizeof(mb->coeffs));
    set_qp(d, 0);
    d->last_delta = false;
    return true;
}

static void start_mb(Decoder *d, unsigned address)
{
    Mb *mb = &d->mbs[address];

    d->mb = mb;
    d->x = address % d->p->width;
    d->y = address / d->p->width;
    find_neighbours(d);
    memset(mb, 0, sizeof(*mb));
    mb->slice = d->slice;
    mb->deblock = d->s.deblock;
    mb->alpha = d->s.alpha;
    mb->beta = d->s.beta;
    memset(mb->modes, DC, sizeof(mb->modes));
    memset(mb->ref, NO_REF, sizeof(mb->ref));
    memset(mb->slot, 0xff, sizeof(mb->slot));
}

static bool finish_mb(Decoder *d)
{
    Mb *mb = d->mb;
    int list, i;

    for (list = 0; list < 2; list++) {
        for (i = 0; i < 4; i++) {
            if (mb->ref[list][i] >= 0) {
                mb->slot[list][i] = d->s.refs[list][mb->ref[list][i]] & 0xf;
            }
        }
    }
    if (d->p->motion) {
        store_motion(d);
    }
    return mb->type == MB_PCM || make_pixels(d);
}

static bool decode_skipped(Decoder *d, unsigned address)
{
    start_mb(d, address);
    d->mb->type = MB_INTER;
    d->mb->skip = true;
    set_qp(d, d->qp);
    d->last_delta = false;
    if (d->s.type == H264_SLICE_B) {
        predict_direct(d, ALL_BLOCKS | WHOLE);
    } else {
        predict_skip(d);
    }
    return finish_mb(d);
}

static bool decode_mb(Decoder *d)
{
    Mb *mb = d->mb;
    static const uint8_t first_intra[] = {
        [H264_SLICE_P] = 5, [H264_SLICE_B] = 23, [H264_SLICE_I] = 0,
    };
    unsigned type;
    bool transform8 = false;
    int result;

    if (!d->p->cabac) {
        type = bits_ue(&d->bits);
    } else if (d->s.type == H264_SLICE_I) {
        type = read_intra_type(d, 3, true);
    } else {
        type = d->s.type == H264_SLICE_P ? read_type_p(d) : read_type_b(d);
    }

    if (type < first_intra[d->s.type]) {
        mb->type = MB_INTER;
        if (d->s.type == H264_SLICE_B && !type) {
            predict_direct(d, ALL_BLOCKS | WHOLE);
            transform8 = d->p->direct_8x8;
        } else {
            result = read_inter(d, type);
            if (result < 0) {
                return false;
            }
            transform8 = result;
        }
    } else {
        type -= first_intra[d->s.type];
        if (type > 25) {
            return false;
        }
        if (type == 25) {
            mb->type = MB_PCM;
            return read_pcm(d) && finish_mb(d);
        }
        if (type) {
            mb->type = MB_INTRA16;
            d->intra16_mode = (type - 1) % 4;
            mb->pattern = (type >= 13 ? 15 : 0) | ((type - 1) / 4 % 3) << 4;
        } else {
            mb->type = MB_INTRA4;
            if (d->p->transform_8x8 &&
                (d->p->cabac ? cabac_read(d, 399 + (d->a && d->a->transform8) +
                                          (d->b && d->b->transform8)) :
                               bits_read(&d->bits, 1))) {
                mb->type = MB_INTRA8;
                mb->transform8 = true;
            }
            read_intra_modes(d);
        }
        mb->chroma_mode = read_chroma_mode(d);
        if (mb->chroma_mode > 3) {
            return false;
        }
    }

    if (mb->type != MB_INTRA16) {
        mb->pattern = read_pattern(d);
        if (mb->pattern > 47) {
            return false;
        }
        if (mb->pattern & 15 && transform8 && d->p->transform_8x8) {
            mb->transform8 = d->p->cabac ?
                cabac_read(d, 399 + (d->a && d->a->transform8) +
                           (d->b && d->b->transform8)) :
                bits_read(&d->bits, 1);
        }
    }
    memset(d->coeffs, 0, sizeof(d->coeffs));
    if (mb->pattern || mb->type == MB_INTRA16) {
        if (!read_qp_delta(d)) {
            return false;
        }
        set_qp(d, d->qp);
        if (!read_residual(d)) {
            return false;
        }
    } else {
        set_qp(d, d->qp);
        d->last_delta = false;
    }
    return finish_mb(d);
}

/* 7.3.4: macroblocks until the end of the slice */

static bool more_data(const Bits *b)
{
    size_t end = b->size / 8;

    /* What is left must be more than a one and zeros */
    while (end && !b->data[end - 1]) {
        end--;
    }
    return end && b->pos < end * 8 - 1 - ctz32(b->data[end - 1]);
}

/* If it fails, the macroblock is missing */
static void decode_slice(Decoder *d, unsigned address)
{
    unsigned count = d->p->width * d->p->height, skip;
    size_t limit = d->bits.size / 8 + 16;

    d->qp = d->s.qp;
    d->last_delta = false;
    if (d->p->cabac) {
        cabac_start(d);
        cabac_init_states(d);
        for (; address < count; address++) {
            start_mb(d, address);
            if (d->s.type != H264_SLICE_I &&
                cabac_read(d, (d->s.type == H264_SLICE_P ? 11 : 24) +
                           (d->a && !d->a->skip) + (d->b && !d->b->skip))) {
                if (!decode_skipped(d, address)) {
                    break;
                }
            } else if (!decode_mb(d)) {
                break;
            }
            if (d->cabac.pos > limit) {
                break;
            }
            if (cabac_terminate(d)) {
                return;
            }
        }
    } else {
        for (; address < count && more_data(&d->bits); address++) {
            if (d->s.type != H264_SLICE_I) {
                for (skip = bits_ue(&d->bits); skip; skip--) {
                    if (address >= count || !decode_skipped(d, address)) {
                        break;
                    }
                    address++;
                }
                if (!skip && !more_data(&d->bits)) {
                    return;
                }
                if (skip || address >= count) {
                    break;
                }
            }
            start_mb(d, address);
            if (!decode_mb(d) || d->bits.pos > d->bits.size) {
                break;
            }
        }
        if (address < count && d->mbs[address].slice != d->slice) {
            return;             /* It is not one of this slice */
        }
    }
    if (address < count) {
        d->mbs[address].slice = NO_SLICE;
    }
}

/* 7.3.3: the header of a slice after the first. Returns where it starts. */

static bool read_ref_list(Decoder *d, int list)
{
    const H264Picture *p = d->p;
    unsigned which = d->s.type == H264_SLICE_P ? 0 : 1 + list;
    unsigned max = 1u << p->frame_num_bits, i, j, k, op, value;
    unsigned num = p->frame_num, count = d->s.num_refs[list];
    uint8_t *refs = d->s.refs[list];

    memcpy(refs, p->default_refs[which], H264_LIST_SIZE);
    if (!bits_read(&d->bits, 1)) {
        return true;
    }
    for (i = 0; (op = bits_ue(&d->bits)) != 3; i++) {
        uint32_t wanted;
        uint8_t ref;

        value = bits_ue(&d->bits);
        if (op > 2 || i >= count) {
            return false;
        }
        if (op == 2) {
            wanted = value | H264_LONG_TERM_NUM;
        } else {
            num = (op ? num + value + 1 : num - value - 1) & (max - 1);
            wanted = (num > p->frame_num ? num - max : num) & H264_NUM_MASK;
        }
        for (j = 0; j < H264_LIST_SIZE; j++) {
            if (p->default_nums[which][j] == wanted) {
                break;
            }
        }
        if (j == H264_LIST_SIZE) {
            return false;
        }
        /* Goes to place i, and the others move but for the one it was */
        ref = p->default_refs[which][j];
        for (j = i, k = ref; j < count; j++) {
            uint8_t next = refs[j];

            refs[j] = k;
            if (next == ref) {
                break;
            }
            k = next;
        }
    }
    return true;
}

static void read_weights(Decoder *d)
{
    Bits *b = &d->bits;
    H264Slice *s = &d->s;
    int list, i, plane;

    s->denom[0] = bits_ue(b) & 7;
    s->denom[1] = bits_ue(b) & 7;
    for (list = 0; list <= (s->type == H264_SLICE_B); list++) {
        for (i = 0; i < s->num_refs[list]; i++) {
            H264Weight *w = &s->weights[list][i];
            bool used = false;

            for (plane = 0; plane < 3; plane++) {
                if (plane < 2) {
                    used = bits_read(b, 1);
                }
                w->weight[plane] = used ? bits_se(b) : 1 << s->denom[!!plane];
                w->offset[plane] = used ? bits_se(b) : 0;
            }
        }
    }
}

static int read_slice_header(Decoder *d, unsigned nal)
{
    const H264Picture *p = d->p;
    H264Slice *s = &d->s;
    Bits *b = &d->bits;
    bool idr = (nal & 0x1f) == 5;
    unsigned address = bits_ue(b), op;
    int list;

    switch (bits_ue(b) % 5) {
    case 0:
        s->type = H264_SLICE_P;
        break;
    case 1:
        s->type = H264_SLICE_B;
        break;
    case 2:
        s->type = H264_SLICE_I;
        break;
    default:
        return -1;
    }
    bits_ue(b);                         /* pic_parameter_set_id */
    bits_read(b, p->frame_num_bits);
    if (!p->frame_mbs_only && bits_read(b, 1)) {
        return -1;                      /* a field */
    }
    if (idr) {
        bits_ue(b);
    }
    if (p->poc_type == 0) {
        bits_read(b, p->poc_bits);
        if (p->poc_present) {
            bits_se(b);
        }
    } else if (p->poc_type == 1 && !p->delta_poc_zero) {
        bits_se(b);
        if (p->poc_present) {
            bits_se(b);
        }
    }
    s->num_refs[0] = s->type == H264_SLICE_I ? 0 : p->num_refs[0];
    s->num_refs[1] = s->type == H264_SLICE_B ? p->num_refs[1] : 0;
    if (s->type == H264_SLICE_B) {
        s->spatial_direct = bits_read(b, 1);
    }
    if (s->type != H264_SLICE_I && bits_read(b, 1)) {
        for (list = 0; list <= (s->type == H264_SLICE_B); list++) {
            op = bits_ue(b) + 1;
            if (op > H264_LIST_SIZE) {
                return -1;
            }
            s->num_refs[list] = op;
        }
    }
    for (list = 0; list < 2; list++) {
        if (s->num_refs[list] && !read_ref_list(d, list)) {
            return -1;
        }
    }
    if ((s->type == H264_SLICE_P && p->weighted_pred) ||
        (s->type == H264_SLICE_B && p->weighted_bipred == 1)) {
        read_weights(d);
    }
    if (nal & 0x60) {
        /* dec_ref_pic_marking, which the driver has read */
        if (idr) {
            bits_read(b, 2);
        } else if (bits_read(b, 1)) {
            while ((op = bits_ue(b))) {
                if (op > 6 || b->pos > b->size) {
                    return -1;
                }
                if (op != 5) {
                    bits_ue(b);
                }
                if (op == 3) {
                    bits_ue(b);
                }
            }
        }
    }
    s->cabac_init = 0;
    if (p->cabac && s->type != H264_SLICE_I) {
        s->cabac_init = bits_ue(b);
    }
    s->qp = clip(p->init_qp + bits_se(b), 0, 51);
    s->deblock = 0;
    s->alpha = s->beta = 0;
    if (p->deblock_control) {
        s->deblock = bits_ue(b);
        if (s->deblock != 1) {
            s->alpha = clip(bits_se(b), -6, 6) * 2;
            s->beta = clip(bits_se(b), -6, 6) * 2;
        }
    }
    if (b->pos > b->size || address >= p->width * p->height ||
        s->cabac_init > 2 || s->deblock > 2) {
        return -1;
    }
    return address;
}

/* 8.7: deblocking */

static const uint8_t deblock_alpha[52] = {
    [16] = 4, 4, 5, 6, 7, 8, 9, 10, 12, 13, 15, 17, 20, 22, 25, 28, 32, 36, 40,
    45, 50, 56, 63, 71, 80, 90, 101, 113, 127, 144, 162, 182, 203, 226, 255,
    255,
};

static const uint8_t deblock_beta[52] = {
    [16] = 2, 2, 2, 3, 3, 3, 3, 4, 4, 4, 6, 6, 7, 7, 8, 8, 9, 9, 10, 10, 11,
    11, 12, 12, 13, 13, 14, 14, 15, 15, 16, 16, 17, 17, 18, 18,
};

static const uint8_t deblock_limit[52][3] = {
    [17] = { 0, 0, 1 }, { 0, 0, 1 }, { 0, 0, 1 }, { 0, 0, 1 }, { 0, 1, 1 },
    { 0, 1, 1 }, { 1, 1, 1 }, { 1, 1, 1 }, { 1, 1, 1 }, { 1, 1, 1 },
    { 1, 1, 2 }, { 1, 1, 2 }, { 1, 1, 2 }, { 1, 1, 2 }, { 1, 2, 3 },
    { 1, 2, 3 }, { 2, 2, 3 }, { 2, 2, 4 }, { 2, 3, 4 }, { 2, 3, 4 },
    { 3, 3, 5 }, { 3, 4, 6 }, { 3, 4, 6 }, { 4, 5, 7 }, { 4, 5, 8 },
    { 4, 6, 9 }, { 5, 7, 10 }, { 6, 8, 11 }, { 6, 8, 13 }, { 7, 10, 14 },
    { 8, 11, 16 }, { 9, 12, 18 }, { 10, 13, 20 }, { 11, 15, 23 },
    { 13, 17, 25 },
};

/*
 * An edge of a macroblock. The pixels p are on one side, q on the other, step
 * apart. The next ones along the edge are line apart.
 */
static void deblock_edge(uint8_t *pix, int step, int line, int count,
                         const uint8_t *strength, int qp, int offset_a,
                         int offset_b, bool chroma)
{
    int index_a = clip(qp + offset_a, 0, 51);
    int alpha = deblock_alpha[index_a];
    int beta = deblock_beta[clip(qp + offset_b, 0, 51)];
    int i;

    if (!alpha || !beta) {
        return;
    }
    for (i = 0; i < count * 4; i++, pix += line) {
        int s = strength[i / count];
        int p0 = pix[-step], p1 = pix[-2 * step];
        int q0 = pix[0], q1 = pix[step];
        int p2, q2, limit, delta;
        bool more_p, more_q;

        if (!s || abs(p0 - q0) >= alpha || abs(p1 - p0) >= beta ||
            abs(q1 - q0) >= beta) {
            continue;
        }
        if (chroma) {
            if (s == 4) {
                pix[-step] = (2 * p1 + p0 + q1 + 2) >> 2;
                pix[0] = (2 * q1 + q0 + p1 + 2) >> 2;
                continue;
            }
            limit = deblock_limit[index_a][s - 1] + 1;
            delta = clip(((q0 - p0) * 4 + p1 - q1 + 4) >> 3, -limit, limit);
            pix[-step] = clip8(p0 + delta);
            pix[0] = clip8(q0 - delta);
            continue;
        }
        p2 = pix[-3 * step];
        q2 = pix[2 * step];
        more_p = abs(p2 - p0) < beta;
        more_q = abs(q2 - q0) < beta;
        if (s == 4) {
            bool close = abs(p0 - q0) < (alpha >> 2) + 2;

            if (more_p && close) {
                pix[-step] = (p2 + 2 * p1 + 2 * p0 + 2 * q0 + q1 + 4) >> 3;
                pix[-2 * step] = (p2 + p1 + p0 + q0 + 2) >> 2;
                pix[-3 * step] = (2 * pix[-4 * step] + 3 * p2 + p1 + p0 + q0 +
                                  4) >> 3;
            } else {
                pix[-step] = (2 * p1 + p0 + q1 + 2) >> 2;
            }
            if (more_q && close) {
                pix[0] = (p1 + 2 * p0 + 2 * q0 + 2 * q1 + q2 + 4) >> 3;
                pix[step] = (p0 + q0 + q1 + q2 + 2) >> 2;
                pix[2 * step] = (2 * pix[3 * step] + 3 * q2 + q1 + q0 + p0 +
                                 4) >> 3;
            } else {
                pix[0] = (2 * q1 + q0 + p1 + 2) >> 2;
            }
            continue;
        }
        limit = deblock_limit[index_a][s - 1];
        if (more_p) {
            pix[-2 * step] = p1 + clip((p2 + ((p0 + q0 + 1) >> 1) - 2 * p1)
                                       >> 1, -limit, limit);
        }
        if (more_q) {
            pix[step] = q1 + clip((q2 + ((p0 + q0 + 1) >> 1) - 2 * q1) >> 1,
                                  -limit, limit);
        }
        limit += more_p + more_q;
        delta = clip(((q0 - p0) * 4 + p1 - q1 + 4) >> 3, -limit, limit);
        pix[-step] = clip8(p0 + delta);
        pix[0] = clip8(q0 - delta);
    }
}

static bool mv_differs(const int16_t *a, const int16_t *b)
{
    return abs(a[0] - b[0]) >= 4 || abs(a[1] - b[1]) >= 4;
}

/* 8.7.2.1, for two blocks that are not intra */
static unsigned edge_strength(const Mb *p, unsigned ip, const Mb *q,
                              unsigned iq)
{
    unsigned p8 = block8_index(ip & 3, ip >> 2);
    unsigned q8 = block8_index(iq & 3, iq >> 2);
    uint8_t p0 = p->slot[0][p8], p1 = p->slot[1][p8];
    uint8_t q0 = q->slot[0][q8], q1 = q->slot[1][q8];
    bool straight = p0 == q0 && p1 == q1, crossed = p0 == q1 && p1 == q0;

    if (p->coeffs[ip] || q->coeffs[iq]) {
        return 2;
    }
    if (!straight && !crossed) {
        return 1;
    }
    /* Vectors that are not used are zero */
    straight = straight && !mv_differs(p->mv[0][ip], q->mv[0][iq]) &&
               !mv_differs(p->mv[1][ip], q->mv[1][iq]);
    crossed = crossed && !mv_differs(p->mv[0][ip], q->mv[1][iq]) &&
              !mv_differs(p->mv[1][ip], q->mv[0][iq]);
    return !straight && !crossed;
}

static void deblock_mb(Decoder *d, unsigned address)
{
    const Mb *mb = &d->mbs[address];
    int stride = d->p->stride, stride_chroma = d->p->stride_chroma;
    unsigned x = address % d->p->width, y = address / d->p->width;
    uint8_t *luma = d->p->luma + (y * stride + x) * 16;
    uint8_t *chroma = d->p->chroma + y * 8 * stride_chroma + x * 16;
    int down, edge, i, plane;

    if (mb->slice == NO_SLICE || mb->deblock == 1) {
        return;
    }
    for (down = 0; down < 2; down++) {
        for (edge = 0; edge < 4; edge++) {
            const Mb *p = mb;
            uint8_t strength[4];
            unsigned any = 0;

            if (!edge) {
                if (down ? !y : !x) {
                    continue;
                }
                p = mb - (down ? d->p->width : 1);
                if (p->slice == NO_SLICE ||
                    (mb->deblock == 2 && p->slice != mb->slice)) {
                    continue;
                }
            } else if (edge & 1 && mb->transform8) {
                continue;
            }
            for (i = 0; i < 4; i++) {
                unsigned q4 = down ? edge * 4 + i : i * 4 + edge;
                unsigned p4 = down ? ((edge + 3) & 3) * 4 + i :
                                     i * 4 + ((edge + 3) & 3);

                strength[i] = is_intra(mb) || is_intra(p) ? (edge ? 3 : 4) :
                              edge_strength(p, p4, mb, q4);
                any |= strength[i];
            }
            if (!any) {
                continue;
            }
            deblock_edge(luma + edge * 4 * (down ? stride : 1),
                         down ? stride : 1, down ? 1 : stride, 4, strength,
                         (p->qp + mb->qp + 1) >> 1, mb->alpha, mb->beta,
                         false);
            for (plane = 0; plane < 2 && !(edge & 1); plane++) {
                deblock_edge(chroma + plane +
                             edge * 2 * (down ? stride_chroma : 2),
                             down ? stride_chroma : 2,
                             down ? 2 : stride_chroma, 2, strength,
                             (p->qp_chroma[plane] + mb->qp_chroma[plane] + 1)
                             >> 1, mb->alpha, mb->beta, true);
            }
        }
    }
}

/* The coefficients of an 8x8 block count for all of it, not just a quarter */
static void join_coeffs(Mb *mb)
{
    int i;

    for (i = 0; i < 4; i++) {
        uint8_t *c = &mb->coeffs[block_row[i * 4]];

        c[0] = c[1] = c[4] = c[5] = c[0] | c[1] | c[4] | c[5];
    }
}

/* Takes a macroblock that is missing from the first reference */
static void conceal_mb(Decoder *d, unsigned address)
{
    const H264Picture *p = d->p;
    unsigned x = address % p->width * 16, y = address / p->width * 16, i;
    const H264Reference *r = NULL;

    if (p->first.type != H264_SLICE_I) {
        r = &p->refs[p->first.refs[0][0] & 0xf];
    }
    for (i = 0; i < 16; i++) {
        size_t offset = (size_t)(y + i) * p->stride + x;

        if (r) {
            memcpy(p->luma + offset, r->luma + offset, 16);
        } else {
            memset(p->luma + offset, 128, 16);
        }
    }
    for (i = 0; i < 8; i++) {
        size_t offset = (size_t)(y / 2 + i) * p->stride_chroma + x;

        if (r) {
            memcpy(p->chroma + offset, r->chroma + offset, 16);
        } else {
            memset(p->chroma + offset, 128, 16);
        }
    }
    if (p->motion) {
        for (i = 0; i < 16; i++) {
            stl_le_p(p->motion + address * 16 + i,
                     (uint32_t)MOTION_INTRA << 26);
        }
    }
}

/* Removes the bytes that keep start codes out of the data */
static size_t unescape(uint8_t *out, const uint8_t *in, size_t size)
{
    size_t i, count = 0, zeros = 0;

    for (i = 0; i < size; i++) {
        if (zeros >= 2 && in[i] == 3) {
            zeros = 0;
            continue;
        }
        zeros = in[i] ? 0 : zeros + 1;
        out[count++] = in[i];
    }
    return count;
}

static size_t find_start_code(const uint8_t *data, size_t pos, size_t size)
{
    for (; pos + 3 <= size; pos++) {
        if (!data[pos] && !data[pos + 1] && data[pos + 2] == 1) {
            return pos;
        }
    }
    return size;
}

unsigned h264_decode(const H264Picture *p, const uint8_t *data, size_t size,
                     unsigned skip)
{
    g_autofree Decoder *d = g_new0(Decoder, 1);
    g_autofree uint8_t *buffer = g_malloc(size + 1);
    unsigned count = p->width * p->height, i, missing = 0;
    g_autofree Mb *mbs = g_new0(Mb, count);
    size_t pos = 0;

    d->p = p;
    d->s = p->first;
    d->mbs = mbs;
    init_scales(d);
    for (i = 0; i < count; i++) {
        mbs[i].slice = NO_SLICE;
    }

    while (pos < size && d->slice < NO_SLICE) {
        size_t end = find_start_code(data, pos, size);
        int address = 0;

        d->bits.data = buffer;
        d->bits.size = unescape(buffer, data + pos, end - pos) * 8;
        if (!pos) {
            d->bits.pos = skip;
        } else {
            d->bits.pos = 8;
            address = d->bits.size > 8 ? read_slice_header(d, buffer[0]) : -1;
        }
        if (address >= 0) {
            decode_slice(d, address);
        }
        d->slice++;
        pos = end + 3;
    }

    for (i = 0; i < count; i++) {
        if (mbs[i].slice == NO_SLICE) {
            conceal_mb(d, i);
            missing++;
        }
    }
    for (i = 0; i < count; i++) {
        if (mbs[i].transform8) {
            join_coeffs(&mbs[i]);
        }
        deblock_mb(d, i);
    }
    return missing;
}
