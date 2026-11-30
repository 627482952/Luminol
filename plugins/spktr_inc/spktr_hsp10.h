#ifndef SPKTR_HSP10_H
#define SPKTR_HSP10_H

#include <stdint.h>
#include "spktr_spatial.h"

/* ============================================================================
 * 10-bit HLG Photo (.HSP / HEVC Main10) 8+2 Split-Plane 4:2:0 Engine
 *
 * Firmware-verified on Panasonic Lumix DC-S5 (MC801 V2.9) 07_postboot3.bin:
 *   - Dispatch hook: 0x078D3DC8 (ScoCmd_EncodeYcToHlg encoder entry)
 *       Sig0: 0x4604B538 (push {r3,r4,r5,lr}; mov r4, r0)
 *       Sig1: 0x2001460D (mov r5, r1; movs r0, #1)
 *   - HlgEncParam layout (verified @ 0x078D3DC8..0x078D3E90 & 0x078D02B6..0x078D02E2):
 *       +0x1C : yc_compress (0 = uncompressed 8+2 Split-Plane, 1 = HW compressed)
 *       +0x20 : y_msb_addr  (uint8_t[H * msb_stride], top 8 bits of 10-bit Y)
 *       +0x24 : c_msb_addr  (uint8_t[(H/2) * msb_stride], interleaved Cb/Cr top 8 bits)
 *       +0x28 : y_lsb_addr  (uint8_t[H * lsb_stride], 4 px/byte packed 2-bit Y LSB)
 *       +0x2C : c_lsb_addr  (uint8_t[(H/2) * lsb_stride], 4 samples/byte packed 2-bit C LSB)
 *       +0x30 : msb_stride  (Y_MSB & C_MSB line stride in bytes)
 *       +0x34 : lsb_stride  (Y_LSB & C_LSB line stride in bytes)
 *       +0x40 : width       (e.g. 5984)
 *       +0x44 : height      (e.g. 3984 / 4000)
 *
 * Zero extra LUT RAM: reuses s_lut_ycbcr[33*33*33] (uint32_t) in packed 10:10:10 format:
 *   node = y10 | (cb10 << 10) | (cr10 << 20), with exact 5-bit (0..32) tetrahedral interp!
 * ============================================================================ */

#define VA_HSP_ENC_START   0x078D3DC8u
#define HSP_ENC_SIG0       0x4604B538u /* 38 b5 04 46 */
#define HSP_ENC_SIG1       0x2001460Du /* 0d 46 01 20 */

/* 05_postboot1.bin 10-bit HLG YC converter & HlgEncParam dispatch (yc_compress=0 unlock) */
#define VA_HSP_CONV_CALL   0x072E90C6u /* bl 0x072E804C (conv_cfg, buf_desc, out_desc) */
#define HSP_CONV_HW0       0xF7FEu
#define HSP_CONV_HW1       0xFFC1u
#define HSP_CONV_HW2       0x0007u     /* movs r7, r0 */

#define VA_HSP_SEND_CALL   0x072E838Eu /* bl 0x065B627A (HlgEncParam, res, cb) */
#define HSP_SEND_HW0       0xF6CDu
#define HSP_SEND_HW1       0xD774u
#define HSP_SEND_HW2       0xB900u     /* cbnz r0, ... */

#define SPK_HSP_OFF        0
#define SPK_HSP_PROBE      1
#define SPK_HSP_SDR_HLG    2
#define SPK_HSP_HDR_FILM   3

#define SPK_HSP_SNAP_MAGIC 0x30505348u /* "HSP0" */

/* Uncompressed 10-bit 8+2 Split-Plane handoff from 0x072E90C6 -> 0x072E838E (36 B BSS) */
typedef struct {
    uint32_t valid;
    uint32_t w;
    uint32_t h;
    uint32_t y_msb;
    uint32_t c_msb;
    uint32_t y_lsb;
    uint32_t c_lsb;
    uint32_t msb_stride;
    uint32_t lsb_stride;
} SpkHspUncompPlanes;

/* Compact 384-byte Phase 0 hardware probe snapshot (static BSS; zero FS in encoder thread!) */
typedef struct {
    uint32_t magic;
    uint32_t shot_num;
    uint32_t param_words[24];  /* param[0x00..0x5F] verbatim */
    uint8_t  c_is_signed;      /* Auto-detected C_MSB signedness (0=u8@128, 1=s8@0) */
    uint8_t  y_cached;
    uint8_t  c_cached;
    uint8_t  flags;            /* bit0=processed, bit1=skipped_compressed, bit2=lsb_msb_first */
    uint32_t reserved[3];      /* pad to 128 B */
    uint8_t  mid_y_msb[32];    /* center-frame 32B samples */
    uint8_t  mid_c_msb[32];
    uint8_t  mid_y_lsb[32];
    uint8_t  mid_c_lsb[32];
    uint8_t  top_y_msb[32];    /* top-left 32B samples */
    uint8_t  top_c_msb[32];
    uint8_t  top_y_lsb[32];
    uint8_t  top_c_lsb[32];
} SpkHspProbeSnap;

static inline uint32_t spk_clamp_u10_i32(int32_t v) {
#if defined(__ARM_ARCH) && (__ARM_ARCH >= 6)
    uint32_t out;
    __asm__("usat %0, #10, %1" : "=r"(out) : "r"(v));
    return out;
#else
    if (v < 0) return 0u;
    if (v > 1023) return 1023u;
    return (uint32_t)v;
#endif
}

/* Auto-detect whether C_MSB plane uses unsigned 0x80-centered or Milbeaut signed 0x00-centered chroma.
 * Across 64 samples of any natural image, >90% of unsigned chroma falls in [64..191],
 * whereas Milbeaut signed chroma clusters near 0 (0..45 and 210..255). */
static inline uint8_t spk_hsp_detect_c_signed(const uint8_t *c_msb, uint32_t w, uint32_t c_h, uint32_t msb_s) {
    uint32_t in_mid = 0u;
    uint32_t total = 0u;
    for (uint32_t iy = 1u; iy <= 8u; ++iy) {
        uint32_t cy = (iy * c_h) / 9u;
        const uint8_t *row = c_msb + cy * msb_s;
        for (uint32_t ix = 1u; ix <= 8u; ++ix) {
            uint32_t cx = ((ix * w) / 9u) & ~1u;
            uint8_t v = row[cx];
            if (v >= 64u && v <= 191u) in_mid++;
            total++;
        }
    }
    return (in_mid < (total >> 1)) ? 1u : 0u;
}

/* Unpack 4 consecutive 2-bit LSBs from one packed byte */
static inline void spk_unpack_lsb4(uint8_t b, int msb_first, uint32_t out[4]) {
    if (msb_first) {
        out[0] = (uint32_t)((b >> 6) & 3u);
        out[1] = (uint32_t)((b >> 4) & 3u);
        out[2] = (uint32_t)((b >> 2) & 3u);
        out[3] = (uint32_t)(b & 3u);
    } else {
        out[0] = (uint32_t)(b & 3u);
        out[1] = (uint32_t)((b >> 2) & 3u);
        out[2] = (uint32_t)((b >> 4) & 3u);
        out[3] = (uint32_t)((b >> 6) & 3u);
    }
}

static inline uint8_t spk_pack_lsb4(uint32_t a, uint32_t b, uint32_t c, uint32_t d, int msb_first) {
    if (msb_first)
        return (uint8_t)(((a & 3u) << 6) | ((b & 3u) << 4) | ((c & 3u) << 2) | (d & 3u));
    return (uint8_t)((a & 3u) | ((b & 3u) << 2) | ((c & 3u) << 4) | ((d & 3u) << 6));
}

/* Exact 33^3 Packed 10:10:10 Tetrahedral LUT evaluation (0..1023 -> 0..1023).
 * Node layout in lut33: y10 | (cb10 << 10) | (cr10 << 20). */
static inline void spk_lut33_eval_u10_ycc(const uint32_t *p_uv, uint32_t y10,
                                          uint32_t cbw, uint32_t crw, int cb_ge_cr,
                                          uint32_t *out_y, uint32_t *out_cb, uint32_t *out_cr) {
    const uint32_t *p0 = p_uv + (y10 >> 5);
    uint32_t yw = (y10 & 31u) + (y10 >= 1008u ? 1u : 0u);
    uint32_t v0 = p0[0], v3 = p0[1123], v1, v2, w1, w2, w3;
    if (cb_ge_cr) {
        if (yw >= cbw)      { v1 = p0[1];    v2 = p0[34];   w1 = yw;  w2 = cbw; w3 = crw; }
        else if (yw >= crw) { v1 = p0[33];   v2 = p0[34];   w1 = cbw; w2 = yw;  w3 = crw; }
        else                { v1 = p0[33];   v2 = p0[1122]; w1 = cbw; w2 = crw; w3 = yw;  }
    } else {
        if (yw >= crw)      { v1 = p0[1];    v2 = p0[1090]; w1 = yw;  w2 = crw; w3 = cbw; }
        else if (yw >= cbw) { v1 = p0[1089]; v2 = p0[1090]; w1 = crw; w2 = yw;  w3 = cbw; }
        else                { v1 = p0[1089]; v2 = p0[1122]; w1 = crw; w2 = cbw; w3 = yw;  }
    }
    uint32_t k0 = 32u - w1, k1 = w1 - w2, k2 = w2 - w3, k3 = w3;
    *out_y  = ((v0 & 0x3FFu) * k0 + (v1 & 0x3FFu) * k1 +
               (v2 & 0x3FFu) * k2 + (v3 & 0x3FFu) * k3 + 16u) >> 5;
    *out_cb = (((v0 >> 10) & 0x3FFu) * k0 + ((v1 >> 10) & 0x3FFu) * k1 +
               ((v2 >> 10) & 0x3FFu) * k2 + ((v3 >> 10) & 0x3FFu) * k3 + 16u) >> 5;
    *out_cr = (((v0 >> 20) & 0x3FFu) * k0 + ((v1 >> 20) & 0x3FFu) * k1 +
               ((v2 >> 20) & 0x3FFu) * k2 + ((v3 >> 20) & 0x3FFu) * k3 + 16u) >> 5;
}

/* Fast Y-only tetrahedral evaluation for the remaining 3 pixels of a 2x2 chroma block */
static inline uint32_t spk_lut33_eval_u10_y(const uint32_t *p_uv, uint32_t y10,
                                            uint32_t cbw, uint32_t crw, int cb_ge_cr) {
    const uint32_t *p0 = p_uv + (y10 >> 5);
    uint32_t yw = (y10 & 31u) + (y10 >= 1008u ? 1u : 0u);
    uint32_t v0 = p0[0] & 0x3FFu, v3 = p0[1123] & 0x3FFu, v1, v2, w1, w2, w3;
    if (cb_ge_cr) {
        if (yw >= cbw)      { v1 = p0[1] & 0x3FFu;    v2 = p0[34] & 0x3FFu;   w1 = yw;  w2 = cbw; w3 = crw; }
        else if (yw >= crw) { v1 = p0[33] & 0x3FFu;   v2 = p0[34] & 0x3FFu;   w1 = cbw; w2 = yw;  w3 = crw; }
        else                { v1 = p0[33] & 0x3FFu;   v2 = p0[1122] & 0x3FFu; w1 = cbw; w2 = crw; w3 = yw;  }
    } else {
        if (yw >= crw)      { v1 = p0[1] & 0x3FFu;    v2 = p0[1090] & 0x3FFu; w1 = yw;  w2 = crw; w3 = cbw; }
        else if (yw >= cbw) { v1 = p0[1089] & 0x3FFu; v2 = p0[1090] & 0x3FFu; w1 = crw; w2 = yw;  w3 = cbw; }
        else                { v1 = p0[1089] & 0x3FFu; v2 = p0[1122] & 0x3FFu; w1 = crw; w2 = cbw; w3 = yw;  }
    }
    return (v0 * (32u - w1) + v1 * (w1 - w2) + v2 * (w2 - w3) + v3 * w3 + 16u) >> 5;
}

/* Extract specular highlight energy from 10-bit HLG (MSB planes, 4:2:0, BT.2020) into s_hal_buf.
 * Operates in parallel across 3 cores on disjoint pyramid rows [by0..by1). */
static void spk_hal_extract_rows_hsp(uint8_t hal_buf[SPK_HAL_H][SPK_HAL_W][3],
                                     uint32_t ym_va, uint32_t cm_va,
                                     uint32_t w, uint32_t h, uint32_t msb_s,
                                     int c_is_signed, uint32_t by0, uint32_t by1,
                                     int32_t thresh_y8) {
    for (uint32_t by = by0; by < by1 && by < SPK_HAL_H; ++by) {
        uint32_t sy_base = (by * h) / SPK_HAL_H;
        uint32_t sy_step = h / (SPK_HAL_H * 2u);
        if (sy_step < 1u) sy_step = 1u;
        uint32_t sy0 = sy_base;
        uint32_t sy1 = (sy_base + sy_step < h) ? (sy_base + sy_step) : sy_base;

        const uint8_t *yr0 = (const uint8_t *)(uintptr_t)(ym_va + sy0 * msb_s);
        const uint8_t *yr1 = (const uint8_t *)(uintptr_t)(ym_va + sy1 * msb_s);
        const uint8_t *cr0 = (const uint8_t *)(uintptr_t)(cm_va + (sy0 >> 1) * msb_s);
        const uint8_t *cr1 = (const uint8_t *)(uintptr_t)(cm_va + (sy1 >> 1) * msb_s);

        for (uint32_t bx = 0u; bx < SPK_HAL_W; ++bx) {
            uint32_t sx0 = ((bx * w) / SPK_HAL_W) & ~1u;
            uint32_t sx1 = (sx0 + (w / (SPK_HAL_W * 2u))) & ~1u;
            if (sx1 >= w) sx1 = sx0;

            int32_t acc_r = 0, acc_g = 0, acc_b = 0;
            const uint8_t *ys_p[2] = { yr0, yr1 };
            const uint8_t *cs_p[2] = { cr0, cr1 };
            uint32_t       xs_p[2] = { sx0, sx1 };
            for (uint32_t ry = 0u; ry < 2u; ++ry) {
                for (uint32_t rx = 0u; rx < 2u; ++rx) {
                    uint32_t sx = xs_p[rx];
                    int32_t yv = (int32_t)ys_p[ry][sx];
                    if (yv <= thresh_y8) continue;
                    int32_t cb = c_is_signed ? (int32_t)(int8_t)cs_p[ry][sx]
                                             : ((int32_t)cs_p[ry][sx] - 128);
                    int32_t cr = c_is_signed ? (int32_t)(int8_t)cs_p[ry][sx + 1u]
                                             : ((int32_t)cs_p[ry][sx + 1u] - 128);
                    /* BT.2020 NCL fast integer RGB */
                    int32_t r = yv + ((378 * cr) >> 8);
                    int32_t g = yv - ((42 * cb + 146 * cr) >> 8);
                    int32_t b = yv + ((482 * cb) >> 8);
                    int32_t er = r - thresh_y8;
                    int32_t eg = g - thresh_y8;
                    int32_t eb = b - thresh_y8;
                    /* HLG specular range above 215 spans 40 codes (vs 67 in V-Log); >> 3 normalizes to 0..200 */
                    if (er > 0) acc_r += (er * er) >> 3;
                    if (eg > 0) acc_g += (eg * eg) >> 3;
                    if (eb > 0) acc_b += (eb * eb) >> 3;
                }
            }
            hal_buf[by][bx][0] = spk_clamp_u8_i32(acc_r >> 2);
            hal_buf[by][bx][1] = spk_clamp_u8_i32(acc_g >> 2);
            hal_buf[by][bx][2] = spk_clamp_u8_i32(acc_b >> 2);
        }
    }
}

/* Bilinear sample from 200x134x3 halation pyramid -> BT.2020 10-bit (dY, dCb, dCr) */
static inline void spk_hal_sample_u10(const uint8_t hal_buf[SPK_HAL_H][SPK_HAL_W][3],
                                      uint32_t by0, uint32_t by1, uint32_t wy0, uint32_t wy1,
                                      uint32_t fx_q16, const uint16_t hal_w_q8[3],
                                      int32_t *out_dy, int32_t *out_dcb, int32_t *out_dcr) {
    uint32_t bx0 = fx_q16 >> 16;
    uint32_t bx1 = (bx0 + 1u < SPK_HAL_W) ? (bx0 + 1u) : bx0;
    uint32_t wx1 = (fx_q16 >> 8) & 0xFFu;
    uint32_t wx0 = 256u - wx1;

    const uint8_t *p00 = hal_buf[by0][bx0];
    const uint8_t *p01 = hal_buf[by0][bx1];
    const uint8_t *p10 = hal_buf[by1][bx0];
    const uint8_t *p11 = hal_buf[by1][bx1];

    uint32_t hr = ((p00[0] * wx0 + p01[0] * wx1) * wy0 + (p10[0] * wx0 + p11[0] * wx1) * wy1) >> 16;
    uint32_t hg = ((p00[1] * wx0 + p01[1] * wx1) * wy0 + (p10[1] * wx0 + p11[1] * wx1) * wy1) >> 16;
    uint32_t hb = ((p00[2] * wx0 + p01[2] * wx1) * wy0 + (p10[2] * wx0 + p11[2] * wx1) * wy1) >> 16;

    if ((hr | hg | hb) == 0u) {
        *out_dy = 0; *out_dcb = 0; *out_dcr = 0;
        return;
    }

    /* Scale 8-bit pyramid glow to 10-bit domain (x4) */
    int32_t dr = (int32_t)((hr * hal_w_q8[0]) >> 6);
    int32_t dg = (int32_t)((hg * hal_w_q8[1]) >> 6);
    int32_t db = (int32_t)((hb * hal_w_q8[2]) >> 6);

    /* BT.2020 NCL RGB -> YCbCr delta */
    *out_dy  = (67 * dr + 174 * dg + 15 * db) >> 8;
    *out_dcb = (-36 * dr - 92 * dg + 128 * db) >> 8;
    *out_dcr = (128 * dr - 118 * dg - 10 * db) >> 8;
}

/* 10-bit silver-halide luma grain envelope (Q8 in 0..256): peaks in midtones (Y10 ~ 400..560) */
static inline int32_t spk_grain_env10_q8(uint32_t y10) {
    uint32_t y8 = y10 >> 2;
    uint32_t t = (y8 * (268u - y8)) >> 6;
    return (t > 256u) ? 256 : (int32_t)t;
}

/* Process a 2-row (pair) 4:2:0 10-bit 8+2 Split-Plane band (4 pixels wide per step!).
 * Fuses: Pre-LUT 10-bit Halation -> 33^3 Packed 10:10:10 Tetrahedral LUT -> 10-bit Grain & USM.
 * Stack footprint < 256 B (strictly Gate 3 <= 1024 B safe!). */
static void spk_hsp_process_rowpair(uint8_t *ym0, uint8_t *ym1, uint8_t *cm,
                                    uint8_t *yl0, uint8_t *yl1, uint8_t *cl,
                                    uint32_t w, uint32_t row0, uint32_t h,
                                    const uint32_t *lut33_u10,
                                    int c_is_signed, int msb_first,
                                    int do_hal, const uint8_t hal_buf[SPK_HAL_H][SPK_HAL_W][3],
                                    const uint16_t hal_w_q8[3],
                                    int32_t grain_amp, int grain_3x3, int32_t usm_q8,
                                    uint32_t seed_base,
                                    int8_t *prev_noise, uint8_t *prev_y, int has_prev) {
    /* Halation vertical bilinear coords for this row pair */
    uint32_t by0 = 0u, by1 = 0u, wy0 = 256u, wy1 = 0u, dx_q8 = 0u, fx_q16 = 0u;
    if (do_hal) {
        uint32_t fy_q8 = (h > 1u) ? ((row0 * ((SPK_HAL_H - 1u) << 8)) / (h - 1u)) : 0u;
        by0 = fy_q8 >> 8;
        by1 = (by0 + 1u < SPK_HAL_H) ? (by0 + 1u) : by0;
        wy1 = fy_q8 & 0xFFu;
        wy0 = 256u - wy1;
        dx_q8 = (w > 1u) ? (((SPK_HAL_W - 1u) << 16) / (w - 1u)) : 0u;
    }

    uint32_t st0 = seed_base ^ (row0 * 2654435761u) ^ 0x9E3779B9u;
    uint32_t st1 = seed_base ^ ((row0 + 1u) * 2654435761u) ^ 0x9E3779B9u;
    if (st0 == 0u) st0 = 0x12345678u;
    if (st1 == 0u) st1 = 0x87654321u;

    int32_t n_prev0 = 0, n_prev1 = 0;
    int32_t left0 = 0, left1 = 0;
    int can_post = (w <= SPK_MAX_ROW_W) && (grain_amp > 0 || usm_q8 > 0);

    /* Process 4 pixels wide x 2 rows high per iteration (= 1 Y_LSB byte/row + 1 C_LSB byte!) */
    for (uint32_t x = 0u; x + 4u <= w; x += 4u) {
        uint32_t lx = x >> 2;
        uint32_t yl0_u[4], yl1_u[4], cl_u[4];
        spk_unpack_lsb4(yl0[lx], msb_first, yl0_u);
        spk_unpack_lsb4(yl1[lx], msb_first, yl1_u);
        spk_unpack_lsb4(cl[lx],  msb_first, cl_u);

        uint32_t out_yl0[4], out_yl1[4], out_cl[4];

        /* Two 2x2 chroma blocks: sub=0 covers [x+0, x+1], sub=1 covers [x+2, x+3] */
        for (uint32_t sub = 0u; sub < 2u; ++sub) {
            uint32_t xo = x + sub * 2u;
            uint32_t c_idx = sub * 2u;

            uint32_t cb_m = c_is_signed ? (uint32_t)(cm[xo] ^ 0x80u) : (uint32_t)cm[xo];
            uint32_t cr_m = c_is_signed ? (uint32_t)(cm[xo + 1u] ^ 0x80u) : (uint32_t)cm[xo + 1u];
            uint32_t cb10 = (cb_m << 2) | cl_u[c_idx];
            uint32_t cr10 = (cr_m << 2) | cl_u[c_idx + 1u];

            uint32_t y00 = ((uint32_t)ym0[xo]      << 2) | yl0_u[c_idx];
            uint32_t y01 = ((uint32_t)ym0[xo + 1u] << 2) | yl0_u[c_idx + 1u];
            uint32_t y10 = ((uint32_t)ym1[xo]      << 2) | yl1_u[c_idx];
            uint32_t y11 = ((uint32_t)ym1[xo + 1u] << 2) | yl1_u[c_idx + 1u];

            /* 1. Pre-LUT 10-bit Halation injection */
            if (do_hal) {
                int32_t dy, dcb, dcr;
                spk_hal_sample_u10(hal_buf, by0, by1, wy0, wy1, fx_q16, hal_w_q8, &dy, &dcb, &dcr);
                fx_q16 += dx_q8 * 2u;
                if ((dy | dcb | dcr) != 0) {
                    y00  = spk_clamp_u10_i32((int32_t)y00 + ((dy * (1023 - (int32_t)y00)) >> 10));
                    y01  = spk_clamp_u10_i32((int32_t)y01 + ((dy * (1023 - (int32_t)y01)) >> 10));
                    y10  = spk_clamp_u10_i32((int32_t)y10 + ((dy * (1023 - (int32_t)y10)) >> 10));
                    y11  = spk_clamp_u10_i32((int32_t)y11 + ((dy * (1023 - (int32_t)y11)) >> 10));
                    cb10 = spk_clamp_u10_i32((int32_t)cb10 + dcb);
                    cr10 = spk_clamp_u10_i32((int32_t)cr10 + dcr);
                }
            }

            /* 2. 33^3 Packed 10:10:10 Tetrahedral LUT lookup (native 10-bit precision!) */
            const uint32_t *p_uv = lut33_u10 + (cr10 >> 5) * 1089u + (cb10 >> 5) * 33u;
            uint32_t cbw = (cb10 & 31u) + (cb10 >= 1008u ? 1u : 0u);
            uint32_t crw = (cr10 & 31u) + (cr10 >= 1008u ? 1u : 0u);
            int cb_ge_cr = (cbw >= crw);

            uint32_t y_avg = (y00 + y01 + y10 + y11 + 2u) >> 2;
            uint32_t oy_tmp, ocb, ocr;
            spk_lut33_eval_u10_ycc(p_uv, y_avg, cbw, crw, cb_ge_cr, &oy_tmp, &ocb, &ocr);
            uint32_t oy00 = spk_lut33_eval_u10_y(p_uv, y00, cbw, crw, cb_ge_cr);
            uint32_t oy01 = spk_lut33_eval_u10_y(p_uv, y01, cbw, crw, cb_ge_cr);
            uint32_t oy10 = spk_lut33_eval_u10_y(p_uv, y10, cbw, crw, cb_ge_cr);
            uint32_t oy11 = spk_lut33_eval_u10_y(p_uv, y11, cbw, crw, cb_ge_cr);

            /* 3. Post-LUT 10-bit Scanner USM + Dye-Cloud Film Grain */
            if (can_post) {
                if (usm_q8 > 0) {
                    int32_t up0 = has_prev ? ((int32_t)prev_y[xo] << 2) : (int32_t)oy00;
                    int32_t up1 = has_prev ? ((int32_t)prev_y[xo + 1u] << 2) : (int32_t)oy01;
                    if (xo == 0u) { left0 = (int32_t)oy00; left1 = (int32_t)oy10; }
                    int32_t avg00 = (left0 + 2 * (int32_t)oy00 + (int32_t)oy01 + 2 * up0) / 6;
                    int32_t avg01 = ((int32_t)oy00 + 2 * (int32_t)oy01 + (int32_t)oy11 + 2 * up1) / 6;
                    int32_t avg10 = (left1 + 2 * (int32_t)oy10 + (int32_t)oy11 + 2 * (int32_t)oy00) / 6;
                    int32_t avg11 = ((int32_t)oy10 + 3 * (int32_t)oy11 + 2 * (int32_t)oy01) / 6;
                    left0 = (int32_t)oy01;
                    left1 = (int32_t)oy11;
                    prev_y[xo]      = (uint8_t)(oy10 >> 2);
                    prev_y[xo + 1u] = (uint8_t)(oy11 >> 2);
                    oy00 = spk_clamp_u10_i32((int32_t)oy00 + ((((int32_t)oy00 - avg00) * usm_q8) >> 8));
                    oy01 = spk_clamp_u10_i32((int32_t)oy01 + ((((int32_t)oy01 - avg01) * usm_q8) >> 8));
                    oy10 = spk_clamp_u10_i32((int32_t)oy10 + ((((int32_t)oy10 - avg10) * usm_q8) >> 8));
                    oy11 = spk_clamp_u10_i32((int32_t)oy11 + ((((int32_t)oy11 - avg11) * usm_q8) >> 8));
                }
                if (grain_amp > 0) {
                    uint32_t r0 = spk_xorshift32(&st0);
                    uint32_t r1 = spk_xorshift32(&st0);
                    uint32_t r2 = spk_xorshift32(&st1);
                    uint32_t r3 = spk_xorshift32(&st1);
                    int32_t g00 = (int32_t)((r0 & 0x7Fu) + ((r0 >> 8) & 0x7Fu)) - 127;
                    int32_t g01 = (int32_t)((r1 & 0x7Fu) + ((r1 >> 8) & 0x7Fu)) - 127;
                    int32_t g10 = (int32_t)((r2 & 0x7Fu) + ((r2 >> 8) & 0x7Fu)) - 127;
                    int32_t g11 = (int32_t)((r3 & 0x7Fu) + ((r3 >> 8) & 0x7Fu)) - 127;
                    if (grain_3x3) {
                        int32_t u0 = has_prev ? (int32_t)prev_noise[xo] : g00;
                        int32_t u1 = has_prev ? (int32_t)prev_noise[xo + 1u] : g01;
                        int32_t f00 = (n_prev0 + 2 * g00 + g01 + 2 * u0) / 6;
                        int32_t f01 = (g00 + 2 * g01 + u1) >> 2;
                        int32_t f10 = (n_prev1 + 2 * g10 + g11 + 2 * g00) / 6;
                        int32_t f11 = (g10 + 2 * g11 + g01) >> 2;
                        prev_noise[xo]      = (int8_t)g10;
                        prev_noise[xo + 1u] = (int8_t)g11;
                        n_prev0 = g01; n_prev1 = g11;
                        g00 = f00; g01 = f01; g10 = f10; g11 = f11;
                    }
                    /* 10-bit grain amplitude (>> 12 vs 8-bit >> 14 = exact 4x scaling with sub-8-bit smoothness!) */
                    int32_t e00 = spk_grain_env10_q8(oy00);
                    int32_t e01 = spk_grain_env10_q8(oy01);
                    int32_t e10 = spk_grain_env10_q8(oy10);
                    int32_t e11 = spk_grain_env10_q8(oy11);
                    oy00 = spk_clamp_u10_i32((int32_t)oy00 + ((g00 * grain_amp * e00) >> 12));
                    oy01 = spk_clamp_u10_i32((int32_t)oy01 + ((g01 * grain_amp * e01) >> 12));
                    oy10 = spk_clamp_u10_i32((int32_t)oy10 + ((g10 * grain_amp * e10) >> 12));
                    oy11 = spk_clamp_u10_i32((int32_t)oy11 + ((g11 * grain_amp * e11) >> 12));

                    /* Subtle 10-bit CMY dye-cloud chroma grain */
                    int32_t cg_cb = (int32_t)(((r0 >> 16) & 0x7Fu) + ((r0 >> 24) & 0x7Fu)) - 127;
                    int32_t cg_cr = (int32_t)(((r1 >> 16) & 0x7Fu) + ((r1 >> 24) & 0x7Fu)) - 127;
                    ocb = spk_clamp_u10_i32((int32_t)ocb + ((cg_cb * grain_amp * e00) >> 14));
                    ocr = spk_clamp_u10_i32((int32_t)ocr + ((cg_cr * grain_amp * e00) >> 14));
                }
            }

            /* 4. Split back to 8-bit MSB + 2-bit LSB */
            ym0[xo]      = (uint8_t)(oy00 >> 2);
            ym0[xo + 1u] = (uint8_t)(oy01 >> 2);
            ym1[xo]      = (uint8_t)(oy10 >> 2);
            ym1[xo + 1u] = (uint8_t)(oy11 >> 2);
            out_yl0[c_idx]      = oy00 & 3u;
            out_yl0[c_idx + 1u] = oy01 & 3u;
            out_yl1[c_idx]      = oy10 & 3u;
            out_yl1[c_idx + 1u] = oy11 & 3u;

            uint8_t ocb_m = (uint8_t)(ocb >> 2);
            uint8_t ocr_m = (uint8_t)(ocr >> 2);
            cm[xo]      = c_is_signed ? (uint8_t)(ocb_m ^ 0x80u) : ocb_m;
            cm[xo + 1u] = c_is_signed ? (uint8_t)(ocr_m ^ 0x80u) : ocr_m;
            out_cl[c_idx]      = ocb & 3u;
            out_cl[c_idx + 1u] = ocr & 3u;
        }

        yl0[lx] = spk_pack_lsb4(out_yl0[0], out_yl0[1], out_yl0[2], out_yl0[3], msb_first);
        yl1[lx] = spk_pack_lsb4(out_yl1[0], out_yl1[1], out_yl1[2], out_yl1[3], msb_first);
        cl[lx]  = spk_pack_lsb4(out_cl[0],  out_cl[1],  out_cl[2],  out_cl[3],  msb_first);
    }
}

#endif /* SPKTR_HSP10_H */
