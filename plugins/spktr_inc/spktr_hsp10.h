#ifndef SPKTR_HSP10_H
#define SPKTR_HSP10_H

#include <stdint.h>
#include "spktr_spatial.h"

/* ============================================================================
 * 10-bit HLG Photo (.HSP / HEVC Main10) 8+2 Split-Plane 4:2:0 Engine
 * Full Physical Parity with upstream andreavolpato/spektrafilm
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

/* Auto-detect whether C_MSB plane uses unsigned 0x80-centered or Milbeaut signed 0x00-centered chroma. */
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

#ifdef __ARM_NEON
static const uint32_t SPK_HSP_TET33[8] = {
    (1122u << 16) | 1089u, (1122u << 16) | 1089u, (1122u << 16) |   33u, (  34u << 16) |   33u,
    (1090u << 16) | 1089u, (1090u << 16) |    1u, (  34u << 16) |    1u, (  34u << 16) |    1u,
};

/* Branchless 4-pixel NEON tetrahedral Y-only lookup for a 2x2 block (100% bit-exact!) */
static inline void spk_lut33_eval_u10_y4_neon(const uint32_t *p_uv,
                                              uint32_t y00, uint32_t y01, uint32_t y10, uint32_t y11,
                                              uint32_t cbw, uint32_t crw, int cb_ge_cr,
                                              uint32_t out[4]) {
    uint32_t ys_arr[4] = { y00, y01, y10, y11 };
    uint32x4_t vy  = vld1q_u32(ys_arr);
    uint32x4_t vcb = vdupq_n_u32(cbw);
    uint32x4_t vcr = vdupq_n_u32(crw);
    uint32x4_t yw  = vsubq_u32(vandq_u32(vy, vdupq_n_u32(31u)), vcgeq_u32(vy, vdupq_n_u32(1008u)));
    uint32x4_t cd_v = vorrq_u32(
        vorrq_u32(vandq_u32(vcgeq_u32(yw, vcb), vdupq_n_u32(4u)),
                  vdupq_n_u32(cb_ge_cr ? 2u : 0u)),
        vandq_u32(vcgeq_u32(yw, vcr), vdupq_n_u32(1u)));

    uint32x4_t mx = vmaxq_u32(yw, vcb), mn = vminq_u32(yw, vcb);
    uint32x4_t w1 = vmaxq_u32(mx, vcr), t  = vminq_u32(mx, vcr);
    uint32x4_t w2 = vmaxq_u32(mn, t),   w3 = vminq_u32(mn, t);

    uint32_t yi[4], cd[4];
    vst1q_u32(yi, vshrq_n_u32(vy, 5));
    vst1q_u32(cd, cd_v);

    uint32x4_t v0 = vdupq_n_u32(0u), v1 = vdupq_n_u32(0u), v2 = vdupq_n_u32(0u), v3 = vdupq_n_u32(0u);
    const uint32_t *p; uint32_t off;
    #define GH10(L) p = p_uv + yi[L]; off = SPK_HSP_TET33[cd[L]]; \
        v0 = vld1q_lane_u32(p, v0, L); v1 = vld1q_lane_u32(p + (off & 0xFFFFu), v1, L); \
        v2 = vld1q_lane_u32(p + (off >> 16), v2, L); v3 = vld1q_lane_u32(p + 1123u, v3, L)
    GH10(0); GH10(1); GH10(2); GH10(3);
    #undef GH10

    const uint32x4_t m10 = vdupq_n_u32(0x3FFu);
    uint32x4_t acc = vmlaq_u32(vdupq_n_u32(16u), vandq_u32(v0, m10), vsubq_u32(vdupq_n_u32(32u), w1));
    acc = vmlaq_u32(acc, vandq_u32(v1, m10), vsubq_u32(w1, w2));
    acc = vmlaq_u32(acc, vandq_u32(v2, m10), vsubq_u32(w2, w3));
    acc = vmlaq_u32(acc, vandq_u32(v3, m10), w3);
    vst1q_u32(out, vshrq_n_u32(acc, 5));
}
#endif /* __ARM_NEON */

/* Full-block Linear Irradiance area-average downsample from 10-bit HLG (MSB planes, BT.2020).
 * Row-major linear scan + per-row dcache_clean_inv (50% less cache flush, zero L2 thrash!). */
static SPK_NOINLINE void spk_opt_extract_rows_hsp10(const SpkOptPlan *plan,
                                       float *opt_r, float *opt_g, float *opt_b,
                                       uint32_t ym_va, uint32_t cm_va,
                                       uint32_t w, uint32_t h, uint32_t msb_s,
                                       int c_is_signed, int y_cached, int c_cached,
                                       const float dec_u8_hlg[256],
                                       uint32_t by0, uint32_t by1) {
    uint32_t ow = plan->opt_w;
    uint32_t oh = plan->opt_h;
    int use_mat = (plan->use_raw_mat != 0u);
    uint32_t step_y = (h / oh >= 4u) ? 2u : 1u;
    uint32_t step_x = 2u;
    uint32_t span   = (w + 31u) & ~31u;

    for (uint32_t by = by0; by < by1 && by < oh; ++by) {
        uint32_t sy0 = (by * h) / oh;
        uint32_t sy1 = ((by + 1u) * h) / oh;
        if (sy1 <= sy0) sy1 = sy0 + 1u;
        if (sy1 > h) sy1 = h;
        uint32_t row_off = by * ow;

        if (y_cached || c_cached) {
            uint32_t prev_crow = 0xFFFFFFFFu;
            for (uint32_t sy = sy0; sy < sy1; sy += step_y) {
                if (y_cached) spk_dcache_clean_inv_span(ym_va + sy * msb_s, span);
                if (c_cached) {
                    uint32_t crow = sy >> 1;
                    if (crow != prev_crow) {
                        spk_dcache_clean_inv_span(cm_va + crow * msb_s, span);
                        prev_crow = crow;
                    }
                }
            }
            spk_dsb_sy();
        }

        float *dr = opt_r + row_off;
        float *dg = opt_g + row_off;
        float *db = opt_b + row_off;
        for (uint32_t bx = 0u; bx < ow; ++bx) {
            dr[bx] = 0.0f; dg[bx] = 0.0f; db[bx] = 0.0f;
        }

        uint32_t n_sy = 0u;
        for (uint32_t sy = sy0; sy < sy1; sy += step_y) {
            const uint8_t *yr = (const uint8_t *)(uintptr_t)(ym_va + sy * msb_s);
            const uint8_t *cr = (const uint8_t *)(uintptr_t)(cm_va + (sy >> 1) * msb_s);
            for (uint32_t bx = 0u; bx < ow; ++bx) {
                uint32_t sx0 = ((bx * w) / ow) & ~1u;
                uint32_t sx1 = (((bx + 1u) * w) / ow + 1u) & ~1u;
                if (sx1 <= sx0) sx1 = sx0 + 2u;
                if (sx1 > w) sx1 = w;

                float sr = dr[bx], sg = dg[bx], sb = db[bx];
                for (uint32_t sx = sx0; sx < sx1; sx += step_x) {
                    int32_t yv = (int32_t)yr[sx];
                    int32_t cb = c_is_signed ? (int32_t)(int8_t)cr[sx]
                                             : ((int32_t)cr[sx] - 128);
                    int32_t cv = c_is_signed ? (int32_t)(int8_t)cr[sx + 1u]
                                             : ((int32_t)cr[sx + 1u] - 128);
                    uint32_t r = spk_clamp_u8_i32(yv + ((378 * cv + 128) >> 8));
                    uint32_t g = spk_clamp_u8_i32(yv - ((42 * cb + 146 * cv + 128) >> 8));
                    uint32_t b = spk_clamp_u8_i32(yv + ((482 * cb + 128) >> 8));
                    sr += dec_u8_hlg[r];
                    sg += dec_u8_hlg[g];
                    sb += dec_u8_hlg[b];
                }
                dr[bx] = sr; dg[bx] = sg; db[bx] = sb;
            }
            n_sy++;
        }

        for (uint32_t bx = 0u; bx < ow; ++bx) {
            uint32_t sx0 = ((bx * w) / ow) & ~1u;
            uint32_t sx1 = (((bx + 1u) * w) / ow + 1u) & ~1u;
            if (sx1 <= sx0) sx1 = sx0 + 2u;
            if (sx1 > w) sx1 = w;
            uint32_t n_sx = (sx1 - sx0 + 1u) >> 1;
            uint32_t cnt  = n_sy * n_sx;
            float inv = (cnt > 0u) ? (1.0f / (float)cnt) : 0.0f;
            float r_avg = dr[bx] * inv;
            float g_avg = dg[bx] * inv;
            float b_avg = db[bx] * inv;
            if (use_mat) {
                spk_mat3_mul_clamp0(plan->film_raw_mat, r_avg, g_avg, b_avg,
                                    &r_avg, &g_avg, &b_avg);
            }
            dr[bx] = r_avg; dg[bx] = g_avg; db[bx] = b_avg;
        }
    }
}

/* Decode 10-bit BT.2020 HLG pixel -> Linear -> Film Emulsion Raw -> Boost */
static inline void spk_opt_decode_px_u10(int32_t yv, int32_t dr_c, int32_t dg_c, int32_t db_c,
                                         const SpkOptPlan *plan, const float dec_u10[1024],
                                         float out_e[3]) {
    float r = dec_u10[spk_clamp_u10_i32(yv + dr_c)];
    float g = dec_u10[spk_clamp_u10_i32(yv - dg_c)];
    float b = dec_u10[spk_clamp_u10_i32(yv + db_c)];
    if (plan->use_raw_mat) {
        spk_mat3_mul_clamp0(plan->film_raw_mat, r, g, b, &r, &g, &b);
    }
    if (plan->boost_active) {
        r = spk_boost_scalar(r, plan);
        g = spk_boost_scalar(g, plan);
        b = spk_boost_scalar(b, plan);
    }
    out_e[0] = r;
    out_e[1] = g;
    out_e[2] = b;
}

/* Encode Film Emulsion Raw -> Linear BT.2020 -> 10-bit HLG [0..1023] */
static inline void spk_opt_encode_px_u10(float er, float eg, float eb,
                                         const SpkOptPlan *plan,
                                         float *out_r, float *out_g, float *out_b) {
    if (plan->use_raw_mat) {
        spk_mat3_mul_clamp0(plan->film_raw_inv, er, eg, eb, &er, &eg, &eb);
    }
    *out_r = spk_encode_hlg(er) * 1023.0f;
    *out_g = spk_encode_hlg(eg) * 1023.0f;
    *out_b = spk_encode_hlg(eb) * 1023.0f;
}

/* Exact 10-bit BT.2020 HLG Emulsion-Space Optical Injection on one 2x2 block (direct path) */
static inline void spk_opt_apply_block_u10(uint32_t *y00, uint32_t *y01,
                                           uint32_t *y10, uint32_t *y11,
                                           uint32_t *cb10, uint32_t *cr10,
                                           const SpkOptPlan *plan,
                                           float ara, float aga, float aba,
                                           float arb, float agb, float abb,
                                           const float dec_u10[1024]) {
    int32_t cb = (int32_t)(*cb10) - 512;
    int32_t cr = (int32_t)(*cr10) - 512;
    int32_t dr_c = (378 * cr + 128) >> 8;
    int32_t dg_c = (42 * cb + 146 * cr + 128) >> 8;
    int32_t db_c = (482 * cb + 128) >> 8;

    float c0r = plan->direct_m[0] + plan->hf_k[0][0];
    float c0g = plan->direct_m[1] + plan->hf_k[1][0];
    float c0b = plan->direct_m[2] + plan->hf_k[2][0];

#ifdef __ARM_NEON
    int32_t yv[4] = { (int32_t)(*y00), (int32_t)(*y01), (int32_t)(*y10), (int32_t)(*y11) };
    float32x4_t r = vdupq_n_f32(0.0f), g = vdupq_n_f32(0.0f), b = vdupq_n_f32(0.0f);
    #define DL10(K) \
        r = vld1q_lane_f32(&dec_u10[spk_clamp_u10_i32(yv[K] + dr_c)], r, K); \
        g = vld1q_lane_f32(&dec_u10[spk_clamp_u10_i32(yv[K] - dg_c)], g, K); \
        b = vld1q_lane_f32(&dec_u10[spk_clamp_u10_i32(yv[K] + db_c)], b, K)
    DL10(0); DL10(1); DL10(2); DL10(3);
    #undef DL10

    const float32x4_t zero = vdupq_n_f32(0.0f);
    if (plan->use_raw_mat) {
        const float *m = plan->film_raw_mat;
        float32x4_t nr = vmaxq_f32(vmlaq_n_f32(vmlaq_n_f32(vmulq_n_f32(r, m[0]), g, m[1]), b, m[2]), zero);
        float32x4_t ng = vmaxq_f32(vmlaq_n_f32(vmlaq_n_f32(vmulq_n_f32(r, m[3]), g, m[4]), b, m[5]), zero);
        float32x4_t nb = vmaxq_f32(vmlaq_n_f32(vmlaq_n_f32(vmulq_n_f32(r, m[6]), g, m[7]), b, m[8]), zero);
        r = nr; g = ng; b = nb;
    }
    if (plan->boost_active) {
        r = spk_boost4_neon(r, plan);
        g = spk_boost4_neon(g, plan);
        b = spk_boost4_neon(b, plan);
    }
    r = vmlaq_n_f32(vcombine_f32(vdup_n_f32(ara), vdup_n_f32(arb)), r, c0r);
    g = vmlaq_n_f32(vcombine_f32(vdup_n_f32(aga), vdup_n_f32(agb)), g, c0g);
    b = vmlaq_n_f32(vcombine_f32(vdup_n_f32(aba), vdup_n_f32(abb)), b, c0b);
    if (plan->use_raw_mat) {
        const float *m = plan->film_raw_inv;
        float32x4_t nr = vmaxq_f32(vmlaq_n_f32(vmlaq_n_f32(vmulq_n_f32(r, m[0]), g, m[1]), b, m[2]), zero);
        float32x4_t ng = vmaxq_f32(vmlaq_n_f32(vmlaq_n_f32(vmulq_n_f32(r, m[3]), g, m[4]), b, m[5]), zero);
        float32x4_t nb = vmaxq_f32(vmlaq_n_f32(vmlaq_n_f32(vmulq_n_f32(r, m[6]), g, m[7]), b, m[8]), zero);
        r = nr; g = ng; b = nb;
    }
    r = spk_encode_hlg_q_f32(r, 1023.0f);
    g = spk_encode_hlg_q_f32(g, 1023.0f);
    b = spk_encode_hlg_q_f32(b, 1023.0f);

    float32x4_t yf = vmlaq_n_f32(vmlaq_n_f32(vmlaq_n_f32(vdupq_n_f32(0.5f), r, 0.262700f), g, 0.678000f), b, 0.059300f);
    int32_t yi[4];
    vst1q_s32(yi, vcvtq_s32_f32(yf));
    *y00 = spk_clamp_u10_i32(yi[0]);
    *y01 = spk_clamp_u10_i32(yi[1]);
    *y10 = spk_clamp_u10_i32(yi[2]);
    *y11 = spk_clamp_u10_i32(yi[3]);

    float32x2_t pr = vpadd_f32(vget_low_f32(r), vget_high_f32(r));
    float32x2_t pg = vpadd_f32(vget_low_f32(g), vget_high_f32(g));
    float32x2_t pb = vpadd_f32(vget_low_f32(b), vget_high_f32(b));
    float rm = 0.25f * (vget_lane_f32(pr, 0) + vget_lane_f32(pr, 1));
    float gm = 0.25f * (vget_lane_f32(pg, 0) + vget_lane_f32(pg, 1));
    float bm = 0.25f * (vget_lane_f32(pb, 0) + vget_lane_f32(pb, 1));
    *cb10 = spk_clamp_u10_i32((int32_t)(-0.139630f * rm - 0.360370f * gm + 0.500000f * bm + 512.5f));
    *cr10 = spk_clamp_u10_i32((int32_t)( 0.500000f * rm - 0.459786f * gm - 0.040214f * bm + 512.5f));
#else
    uint32_t *ys[4] = { y00, y01, y10, y11 };
    float r_sum = 0.0f, g_sum = 0.0f, b_sum = 0.0f;
    for (uint32_t k = 0u; k < 4u; ++k) {
        float e[3];
        spk_opt_decode_px_u10((int32_t)(*ys[k]), dr_c, dg_c, db_c, plan, dec_u10, e);
        float ar = (k < 2u) ? ara : arb;
        float ag = (k < 2u) ? aga : agb;
        float ab = (k < 2u) ? aba : abb;
        float ro, go, bo;
        spk_opt_encode_px_u10(c0r * e[0] + ar, c0g * e[1] + ag, c0b * e[2] + ab,
                              plan, &ro, &go, &bo);
        *ys[k] = spk_clamp_u10_i32((int32_t)(0.262700f * ro + 0.678000f * go + 0.059300f * bo + 0.5f));
        r_sum += ro; g_sum += go; b_sum += bo;
    }
    float rm = 0.25f * r_sum;
    float gm = 0.25f * g_sum;
    float bm = 0.25f * b_sum;
    *cb10 = spk_clamp_u10_i32((int32_t)(-0.139630f * rm - 0.360370f * gm + 0.500000f * bm + 512.5f));
    *cr10 = spk_clamp_u10_i32((int32_t)( 0.500000f * rm - 0.459786f * gm - 0.040214f * bm + 512.5f));
#endif
}

/* Unpack a 2x2 block at even column xo from unmodified 10-bit 8+2 planes into Film Raw + Boost */
static inline void spk_hsp_decode_pair_u10(const uint8_t *ym0, const uint8_t *ym1, const uint8_t *cm,
                                           const uint8_t *yl0, const uint8_t *yl1, const uint8_t *cl,
                                           uint32_t xo, int c_is_signed, int msb_first,
                                           const SpkOptPlan *plan, const float dec_u10[1024],
                                           float a0[3], float a1[3], float b0[3], float b1[3]) {
    uint32_t lx  = xo >> 2;
    uint32_t ci  = (xo & 2u);
    uint32_t yl0_u[4], yl1_u[4], cl_u[4];
    spk_unpack_lsb4(yl0[lx], msb_first, yl0_u);
    spk_unpack_lsb4(yl1[lx], msb_first, yl1_u);
    spk_unpack_lsb4(cl[lx],  msb_first, cl_u);

    uint32_t cb_m = c_is_signed ? (uint32_t)(cm[xo] ^ 0x80u) : (uint32_t)cm[xo];
    uint32_t cr_m = c_is_signed ? (uint32_t)(cm[xo + 1u] ^ 0x80u) : (uint32_t)cm[xo + 1u];
    int32_t cb = (int32_t)((cb_m << 2) | cl_u[ci]) - 512;
    int32_t cr = (int32_t)((cr_m << 2) | cl_u[ci + 1u]) - 512;
    int32_t dr_c = (378 * cr + 128) >> 8;
    int32_t dg_c = (42 * cb + 146 * cr + 128) >> 8;
    int32_t db_c = (482 * cb + 128) >> 8;

    int32_t y00 = (int32_t)(((uint32_t)ym0[xo]      << 2) | yl0_u[ci]);
    int32_t y01 = (int32_t)(((uint32_t)ym0[xo + 1u] << 2) | yl0_u[ci + 1u]);
    int32_t y10 = (int32_t)(((uint32_t)ym1[xo]      << 2) | yl1_u[ci]);
    int32_t y11 = (int32_t)(((uint32_t)ym1[xo + 1u] << 2) | yl1_u[ci + 1u]);

    spk_opt_decode_px_u10(y00, dr_c, dg_c, db_c, plan, dec_u10, a0);
    spk_opt_decode_px_u10(y01, dr_c, dg_c, db_c, plan, dec_u10, a1);
    spk_opt_decode_px_u10(y10, dr_c, dg_c, db_c, plan, dec_u10, b0);
    spk_opt_decode_px_u10(y11, dr_c, dg_c, db_c, plan, dec_u10, b1);
}

/* Post-LUT 10-bit Symmetric 5-Tap USM [1,4,6,4,1]/16 + Coordinate-Hashed 3x3 Dye-Cloud Grain.
 * Completely stateless, zero strip seams, zero asymmetric avg00/01/10/11 bias, stack < 256 B! */
static void spk_hsp_post_row_u10(uint8_t *ym, uint8_t *yl, uint8_t *cm, uint8_t *cl,
                                 int do_chroma, uint32_t w, uint32_t phys_row,
                                 int c_is_signed, int msb_first,
                                 const uint8_t *grain_y_sig,
                                 const uint8_t *grain_cb_sig,
                                 const uint8_t *grain_cr_sig,
                                 int32_t grain_scale_pct, int grain_3x3,
                                 int32_t usm_q8, uint32_t seed_base,
                                 SpkGrainRing *ring) {
    uint32_t w4 = w & ~3u;
    if (w4 < 4u) return;

    /* 1. Exact symmetric 5-tap horizontal Gaussian [1, 4, 6, 4, 1]/16 USM in native 10-bit */
    if (usm_q8 > 0) {
        uint32_t lsb0[4];
        spk_unpack_lsb4(yl[0], msb_first, lsb0);
        int32_t cur[4] = {
            (int32_t)(((uint32_t)ym[0] << 2) | lsb0[0]),
            (int32_t)(((uint32_t)ym[1] << 2) | lsb0[1]),
            (int32_t)(((uint32_t)ym[2] << 2) | lsb0[2]),
            (int32_t)(((uint32_t)ym[3] << 2) | lsb0[3]),
        };
        int32_t ym1 = cur[0];
        int32_t ym2 = cur[1];

        for (uint32_t x = 0u; x < w4; x += 4u) {
            uint32_t lx = x >> 2;
            int32_t nxt[4];
            if (x + 4u < w4) {
                uint32_t lsb_n[4];
                spk_unpack_lsb4(yl[lx + 1u], msb_first, lsb_n);
                nxt[0] = (int32_t)(((uint32_t)ym[x + 4u] << 2) | lsb_n[0]);
                nxt[1] = (int32_t)(((uint32_t)ym[x + 5u] << 2) | lsb_n[1]);
                nxt[2] = (int32_t)(((uint32_t)ym[x + 6u] << 2) | lsb_n[2]);
                nxt[3] = (int32_t)(((uint32_t)ym[x + 7u] << 2) | lsb_n[3]);
            } else {
                nxt[0] = cur[3];
                nxt[1] = cur[2];
                nxt[2] = cur[1];
                nxt[3] = cur[0];
            }

#ifdef __ARM_NEON
            int32_t vm2_a[4] = { ym2, ym1, cur[0], cur[1] };
            int32_t vm1_a[4] = { ym1, cur[0], cur[1], cur[2] };
            int32_t vp1_a[4] = { cur[1], cur[2], cur[3], nxt[0] };
            int32_t vp2_a[4] = { cur[2], cur[3], nxt[0], nxt[1] };
            int32x4_t vc  = vld1q_s32(cur);
            int32x4_t s1  = vaddq_s32(vld1q_s32(vm1_a), vld1q_s32(vp1_a));
            int32x4_t s2  = vaddq_s32(vld1q_s32(vm2_a), vld1q_s32(vp2_a));
            int32x4_t bl  = vshrq_n_s32(vaddq_s32(vaddq_s32(s2, vshlq_n_s32(s1, 2)),
                                                  vmlaq_n_s32(vdupq_n_s32(8), vc, 6)), 4);
            int32x4_t hp  = vsubq_s32(vc, bl);
            int32x4_t ov  = vaddq_s32(vc, vshrq_n_s32(vmlaq_n_s32(vdupq_n_s32(128), hp, usm_q8), 8));
            ov = vminq_s32(vmaxq_s32(ov, vdupq_n_s32(0)), vdupq_n_s32(1023));
            int32_t oo[4];
            vst1q_s32(oo, ov);
            uint32_t o0 = (uint32_t)oo[0], o1 = (uint32_t)oo[1], o2 = (uint32_t)oo[2], o3 = (uint32_t)oo[3];
#else
            int32_t b0 = (ym2    + 4 * ym1    + 6 * cur[0] + 4 * cur[1] + cur[2] + 8) >> 4;
            int32_t b1 = (ym1    + 4 * cur[0] + 6 * cur[1] + 4 * cur[2] + cur[3] + 8) >> 4;
            int32_t b2 = (cur[0] + 4 * cur[1] + 6 * cur[2] + 4 * cur[3] + nxt[0] + 8) >> 4;
            int32_t b3 = (cur[1] + 4 * cur[2] + 6 * cur[3] + 4 * nxt[0] + nxt[1] + 8) >> 4;

            uint32_t o0 = spk_clamp_u10_i32(cur[0] + (((cur[0] - b0) * usm_q8 + 128) >> 8));
            uint32_t o1 = spk_clamp_u10_i32(cur[1] + (((cur[1] - b1) * usm_q8 + 128) >> 8));
            uint32_t o2 = spk_clamp_u10_i32(cur[2] + (((cur[2] - b2) * usm_q8 + 128) >> 8));
            uint32_t o3 = spk_clamp_u10_i32(cur[3] + (((cur[3] - b3) * usm_q8 + 128) >> 8));
#endif
            ym[x]      = (uint8_t)(o0 >> 2);
            ym[x + 1u] = (uint8_t)(o1 >> 2);
            ym[x + 2u] = (uint8_t)(o2 >> 2);
            ym[x + 3u] = (uint8_t)(o3 >> 2);
            yl[lx]     = spk_pack_lsb4(o0 & 3u, o1 & 3u, o2 & 3u, o3 & 3u, msb_first);

            ym2 = cur[2]; ym1 = cur[3];
            cur[0] = nxt[0]; cur[1] = nxt[1]; cur[2] = nxt[2]; cur[3] = nxt[3];
        }
    }

    /* 2. Deterministic Physical 10-bit Silver-Halide Dye-Cloud Grain (>> 18 = 4x 8-bit >> 20) */
    if (grain_scale_pct <= 0) return;
    if (grain_scale_pct > 400) grain_scale_pct = 400;

    int32_t scale_k = grain_3x3
                    ? ((grain_scale_pct * 209 + 50) / 100)
                    : ((grain_scale_pct * 1254 + 50) / 100);

    uint32_t seed_y = seed_base ^ 0x9E3779B9u;
#ifdef __ARM_NEON
    if (grain_3x3 && ring && w4 <= SPK_MAX_ROW_W) {
        const int8_t *r_m1, *r_0, *r_p1;
        spk_grain_ring_get_y(ring, seed_y, w4, phys_row, &r_m1, &r_0, &r_p1);
        const int32x4_t vhalf = vdupq_n_s32(131072);
        const int32x4_t vsk   = vdupq_n_s32(scale_k);
        for (uint32_t x = 0u; x < w4; x += 4u) {
            uint32_t lx = x >> 2;
            uint32_t lsb[4];
            spk_unpack_lsb4(yl[lx], msb_first, lsb);
            int32_t gv[4], sv[4], yv[4];
            for (uint32_t k = 0u; k < 4u; ++k) {
                uint32_t xi = x + k;
                int32_t cm1 = (int32_t)r_m1[xi]      + 2 * (int32_t)r_0[xi]      + (int32_t)r_p1[xi];
                int32_t c0  = (int32_t)r_m1[xi + 1u] + 2 * (int32_t)r_0[xi + 1u] + (int32_t)r_p1[xi + 1u];
                int32_t cp1 = (int32_t)r_m1[xi + 2u] + 2 * (int32_t)r_0[xi + 2u] + (int32_t)r_p1[xi + 2u];
                gv[k] = cm1 + 2 * c0 + cp1;
                uint32_t y8 = (uint32_t)ym[xi];
                yv[k] = (int32_t)((y8 << 2) | lsb[k]);
                sv[k] = grain_y_sig ? (int32_t)grain_y_sig[y8] : ((spk_grain_env_q8(y8) * 100) >> 8);
            }
            int32x4_t dy = vshrq_n_s32(vaddq_s32(vmulq_s32(vmulq_s32(vld1q_s32(gv), vld1q_s32(sv)), vsk), vhalf), 18);
            int32x4_t oy = vminq_s32(vmaxq_s32(vaddq_s32(vld1q_s32(yv), dy), vdupq_n_s32(0)), vdupq_n_s32(1023));
            int32_t oo[4];
            vst1q_s32(oo, oy);
            ym[x]      = (uint8_t)(oo[0] >> 2);
            ym[x + 1u] = (uint8_t)(oo[1] >> 2);
            ym[x + 2u] = (uint8_t)(oo[2] >> 2);
            ym[x + 3u] = (uint8_t)(oo[3] >> 2);
            yl[lx]     = spk_pack_lsb4((uint32_t)oo[0] & 3u, (uint32_t)oo[1] & 3u,
                                       (uint32_t)oo[2] & 3u, (uint32_t)oo[3] & 3u, msb_first);
        }

        if (do_chroma && cm && cl) {
            uint32_t seed_cb = seed_base ^ 0x51F15E11u;
            uint32_t seed_cr = seed_base ^ 0xA2D37B4Du;
            uint32_t cy      = phys_row >> 1;
            uint32_t n_pairs = w4 >> 1;
            const int8_t *cb_m1, *cb_0, *cb_p1, *cr_m1, *cr_0, *cr_p1;
            spk_grain_ring_get_c(ring, seed_base, seed_cb, seed_cr, n_pairs, cy,
                                 &cb_m1, &cb_0, &cb_p1, &cr_m1, &cr_0, &cr_p1);
            for (uint32_t x = 0u; x < w4; x += 4u) {
                uint32_t lx = x >> 2;
                uint32_t cl_u[4], out_cl[4];
                spk_unpack_lsb4(cl[lx], msb_first, cl_u);
                for (uint32_t sub = 0u; sub < 2u; ++sub) {
                    uint32_t xo = x + sub * 2u;
                    uint32_t cx = xo >> 1;
                    uint32_t ci = sub * 2u;
                    int32_t bm1 = (int32_t)cb_m1[cx]      + 2 * (int32_t)cb_0[cx]      + (int32_t)cb_p1[cx];
                    int32_t b0  = (int32_t)cb_m1[cx + 1u] + 2 * (int32_t)cb_0[cx + 1u] + (int32_t)cb_p1[cx + 1u];
                    int32_t bp1 = (int32_t)cb_m1[cx + 2u] + 2 * (int32_t)cb_0[cx + 2u] + (int32_t)cb_p1[cx + 2u];
                    int32_t rm1 = (int32_t)cr_m1[cx]      + 2 * (int32_t)cr_0[cx]      + (int32_t)cr_p1[cx];
                    int32_t r0  = (int32_t)cr_m1[cx + 1u] + 2 * (int32_t)cr_0[cx + 1u] + (int32_t)cr_p1[cx + 1u];
                    int32_t rp1 = (int32_t)cr_m1[cx + 2u] + 2 * (int32_t)cr_0[cx + 2u] + (int32_t)cr_p1[cx + 2u];
                    uint32_t y8    = ((uint32_t)ym[xo] + (uint32_t)ym[xo + 1u]) >> 1;
                    int32_t sig_cb = grain_cb_sig ? (int32_t)grain_cb_sig[y8] : ((spk_grain_env_q8(y8) * 32) >> 8);
                    int32_t sig_cr = grain_cr_sig ? (int32_t)grain_cr_sig[y8] : ((spk_grain_env_q8(y8) * 20) >> 8);
                    uint32_t cb_m  = c_is_signed ? (uint32_t)(cm[xo] ^ 0x80u) : (uint32_t)cm[xo];
                    uint32_t cr_m  = c_is_signed ? (uint32_t)(cm[xo + 1u] ^ 0x80u) : (uint32_t)cm[xo + 1u];
                    uint32_t ocb   = spk_clamp_u10_i32((int32_t)((cb_m << 2) | cl_u[ci])      + (((bm1 + 2 * b0 + bp1) * sig_cb * scale_k + 131072) >> 18));
                    uint32_t ocr   = spk_clamp_u10_i32((int32_t)((cr_m << 2) | cl_u[ci + 1u]) + (((rm1 + 2 * r0 + rp1) * sig_cr * scale_k + 131072) >> 18));
                    uint8_t ocb_m  = (uint8_t)(ocb >> 2);
                    uint8_t ocr_m  = (uint8_t)(ocr >> 2);
                    cm[xo]         = c_is_signed ? (uint8_t)(ocb_m ^ 0x80u) : ocb_m;
                    cm[xo + 1u]    = c_is_signed ? (uint8_t)(ocr_m ^ 0x80u) : ocr_m;
                    out_cl[ci]     = ocb & 3u;
                    out_cl[ci + 1u] = ocr & 3u;
                }
                cl[lx] = spk_pack_lsb4(out_cl[0], out_cl[1], out_cl[2], out_cl[3], msb_first);
            }
        }
        return;
    }
#else
    (void)ring;
#endif

    int32_t c_m1 = grain_3x3 ? spk_hash_col3(seed_y, 0xFFFFFFFFu, phys_row) : 0;
    int32_t c_0  = grain_3x3 ? spk_hash_col3(seed_y, 0u, phys_row) : 0;

    for (uint32_t x = 0u; x < w4; x += 4u) {
        uint32_t lx = x >> 2;
        uint32_t lsb[4], out_l[4];
        spk_unpack_lsb4(yl[lx], msb_first, lsb);
        for (uint32_t k = 0u; k < 4u; ++k) {
            uint32_t xi = x + k;
            int32_t g;
            if (grain_3x3) {
                int32_t c_p1 = spk_hash_col3(seed_y, xi + 1u, phys_row);
                g = c_m1 + 2 * c_0 + c_p1;
                c_m1 = c_0; c_0 = c_p1;
            } else {
                g = spk_hash_tri(seed_y, xi, phys_row);
            }
            uint32_t y10  = ((uint32_t)ym[xi] << 2) | lsb[k];
            uint32_t y8   = y10 >> 2;
            int32_t sig_y = grain_y_sig ? (int32_t)grain_y_sig[y8]
                                        : ((spk_grain_env_q8(y8) * 100) >> 8);
            int32_t dy    = (g * sig_y * scale_k + 131072) >> 18;
            uint32_t oy   = spk_clamp_u10_i32((int32_t)y10 + dy);
            ym[xi]        = (uint8_t)(oy >> 2);
            out_l[k]      = oy & 3u;
        }
        yl[lx] = spk_pack_lsb4(out_l[0], out_l[1], out_l[2], out_l[3], msb_first);
    }

    if (do_chroma && cm && cl) {
        uint32_t seed_cb = seed_base ^ 0x51F15E11u;
        uint32_t seed_cr = seed_base ^ 0xA2D37B4Du;
        uint32_t cy      = phys_row >> 1;
        int32_t cb_m1 = grain_3x3 ? spk_hash_col3(seed_cb, 0xFFFFFFFFu, cy) : 0;
        int32_t cb_0  = grain_3x3 ? spk_hash_col3(seed_cb, 0u, cy) : 0;
        int32_t cr_m1 = grain_3x3 ? spk_hash_col3(seed_cr, 0xFFFFFFFFu, cy) : 0;
        int32_t cr_0  = grain_3x3 ? spk_hash_col3(seed_cr, 0u, cy) : 0;

        for (uint32_t x = 0u; x < w4; x += 4u) {
            uint32_t lx = x >> 2;
            uint32_t cl_u[4], out_cl[4];
            spk_unpack_lsb4(cl[lx], msb_first, cl_u);
            for (uint32_t sub = 0u; sub < 2u; ++sub) {
                uint32_t xo = x + sub * 2u;
                uint32_t cx = xo >> 1;
                uint32_t ci = sub * 2u;
                int32_t g_cb, g_cr;
                if (grain_3x3) {
                    int32_t cb_p1 = spk_hash_col3(seed_cb, cx + 1u, cy);
                    int32_t cr_p1 = spk_hash_col3(seed_cr, cx + 1u, cy);
                    g_cb = cb_m1 + 2 * cb_0 + cb_p1;
                    g_cr = cr_m1 + 2 * cr_0 + cr_p1;
                    cb_m1 = cb_0; cb_0 = cb_p1;
                    cr_m1 = cr_0; cr_0 = cr_p1;
                } else {
                    g_cb = spk_hash_tri(seed_cb, cx, cy);
                    g_cr = spk_hash_tri(seed_cr, cx, cy);
                }

                uint32_t y8     = ((uint32_t)ym[xo] + (uint32_t)ym[xo + 1u]) >> 1;
                int32_t sig_cb  = grain_cb_sig ? (int32_t)grain_cb_sig[y8]
                                               : ((spk_grain_env_q8(y8) * 32) >> 8);
                int32_t sig_cr  = grain_cr_sig ? (int32_t)grain_cr_sig[y8]
                                               : ((spk_grain_env_q8(y8) * 20) >> 8);
                uint32_t cb_m = c_is_signed ? (uint32_t)(cm[xo] ^ 0x80u) : (uint32_t)cm[xo];
                uint32_t cr_m = c_is_signed ? (uint32_t)(cm[xo + 1u] ^ 0x80u) : (uint32_t)cm[xo + 1u];
                uint32_t cb10 = (cb_m << 2) | cl_u[ci];
                uint32_t cr10 = (cr_m << 2) | cl_u[ci + 1u];

                int32_t dcb = (g_cb * sig_cb * scale_k + 131072) >> 18;
                int32_t dcr = (g_cr * sig_cr * scale_k + 131072) >> 18;
                uint32_t ocb = spk_clamp_u10_i32((int32_t)cb10 + dcb);
                uint32_t ocr = spk_clamp_u10_i32((int32_t)cr10 + dcr);

                uint8_t ocb_m = (uint8_t)(ocb >> 2);
                uint8_t ocr_m = (uint8_t)(ocr >> 2);
                cm[xo]         = c_is_signed ? (uint8_t)(ocb_m ^ 0x80u) : ocb_m;
                cm[xo + 1u]    = c_is_signed ? (uint8_t)(ocr_m ^ 0x80u) : ocr_m;
                out_cl[ci]     = ocb & 3u;
                out_cl[ci + 1u] = ocr & 3u;
            }
            cl[lx] = spk_pack_lsb4(out_cl[0], out_cl[1], out_cl[2], out_cl[3], msb_first);
        }
    }
}

#ifndef __ARM_NEON
/* Evaluate 5-tap HF + LR additive field for one 10-bit 2-pixel pair from rolling window w[6][3] */
static SPK_NOINLINE void spk_opt_eval_hf_pair_u10(const SpkOptPlan *plan,
                                                  const float w[6][3],
                                                  float ar, float ag, float ab,
                                                  uint32_t *y_out0, uint32_t *y_out1,
                                                  float *r_sum, float *g_sum, float *b_sum) {
    float c0r = plan->direct_m[0] + plan->hf_k[0][0];
    float c0g = plan->direct_m[1] + plan->hf_k[1][0];
    float c0b = plan->direct_m[2] + plan->hf_k[2][0];
    float c1r = plan->hf_k[0][1], c1g = plan->hf_k[1][1], c1b = plan->hf_k[2][1];
    float c2r = plan->hf_k[0][2], c2g = plan->hf_k[1][2], c2b = plan->hf_k[2][2];

    float ro, go, bo;
    spk_opt_encode_px_u10(
        c0r * w[2][0] + c1r * (w[1][0] + w[3][0]) + c2r * (w[0][0] + w[4][0]) + ar,
        c0g * w[2][1] + c1g * (w[1][1] + w[3][1]) + c2g * (w[0][1] + w[4][1]) + ag,
        c0b * w[2][2] + c1b * (w[1][2] + w[3][2]) + c2b * (w[0][2] + w[4][2]) + ab,
        plan, &ro, &go, &bo);
    *y_out0 = spk_clamp_u10_i32((int32_t)(0.262700f * ro + 0.678000f * go + 0.059300f * bo + 0.5f));
    *r_sum += ro; *g_sum += go; *b_sum += bo;

    spk_opt_encode_px_u10(
        c0r * w[3][0] + c1r * (w[2][0] + w[4][0]) + c2r * (w[1][0] + w[5][0]) + ar,
        c0g * w[3][1] + c1g * (w[2][1] + w[4][1]) + c2g * (w[1][1] + w[5][1]) + ag,
        c0b * w[3][2] + c1b * (w[2][2] + w[4][2]) + c2b * (w[1][2] + w[5][2]) + ab,
        plan, &ro, &go, &bo);
    *y_out1 = spk_clamp_u10_i32((int32_t)(0.262700f * ro + 0.678000f * go + 0.059300f * bo + 0.5f));
    *r_sum += ro; *g_sum += go; *b_sum += bo;
}
#else
/* Evaluate 5-tap HF + LR additive field for an entire 2x2 block [wa0, wa1, wb0, wb1] in 1 NEON float32x4_t! */
static SPK_HOT_NOINLINE void spk_opt_eval_hf_block2x2_u10_neon(const SpkOptPlan *plan,
                                                           const float wa[6][3], const float wb[6][3],
                                                           float ara, float aga, float aba,
                                                           float arb, float agb, float abb,
                                                           uint32_t *y00, uint32_t *y01,
                                                           uint32_t *y10, uint32_t *y11,
                                                           uint32_t *cb10, uint32_t *cr10) {
    float c0r = plan->direct_m[0] + plan->hf_k[0][0];
    float c0g = plan->direct_m[1] + plan->hf_k[1][0];
    float c0b = plan->direct_m[2] + plan->hf_k[2][0];
    float c1r = plan->hf_k[0][1], c1g = plan->hf_k[1][1], c1b = plan->hf_k[2][1];
    float c2r = plan->hf_k[0][2], c2g = plan->hf_k[1][2], c2b = plan->hf_k[2][2];

    float vr[4] = {
        c0r * wa[2][0] + c1r * (wa[1][0] + wa[3][0]) + c2r * (wa[0][0] + wa[4][0]) + ara,
        c0r * wa[3][0] + c1r * (wa[2][0] + wa[4][0]) + c2r * (wa[1][0] + wa[5][0]) + ara,
        c0r * wb[2][0] + c1r * (wb[1][0] + wb[3][0]) + c2r * (wb[0][0] + wb[4][0]) + arb,
        c0r * wb[3][0] + c1r * (wb[2][0] + wb[4][0]) + c2r * (wb[1][0] + wb[5][0]) + arb,
    };
    float vg[4] = {
        c0g * wa[2][1] + c1g * (wa[1][1] + wa[3][1]) + c2g * (wa[0][1] + wa[4][1]) + aga,
        c0g * wa[3][1] + c1g * (wa[2][1] + wa[4][1]) + c2g * (wa[1][1] + wa[5][1]) + aga,
        c0g * wb[2][1] + c1g * (wb[1][1] + wb[3][1]) + c2g * (wb[0][1] + wb[4][1]) + agb,
        c0g * wb[3][1] + c1g * (wb[2][1] + wb[4][1]) + c2g * (wb[1][1] + wb[5][1]) + agb,
    };
    float vb[4] = {
        c0b * wa[2][2] + c1b * (wa[1][2] + wa[3][2]) + c2b * (wa[0][2] + wa[4][2]) + aba,
        c0b * wa[3][2] + c1b * (wa[2][2] + wa[4][2]) + c2b * (wa[1][2] + wa[5][2]) + aba,
        c0b * wb[2][2] + c1b * (wb[1][2] + wb[3][2]) + c2b * (wb[0][2] + wb[4][2]) + abb,
        c0b * wb[3][2] + c1b * (wb[2][2] + wb[4][2]) + c2b * (wb[1][2] + wb[5][2]) + abb,
    };
    float32x4_t r = vld1q_f32(vr), g = vld1q_f32(vg), b = vld1q_f32(vb);
    if (plan->use_raw_mat) {
        const float *m = plan->film_raw_inv;
        const float32x4_t zero = vdupq_n_f32(0.0f);
        float32x4_t nr = vmaxq_f32(vmlaq_n_f32(vmlaq_n_f32(vmulq_n_f32(r, m[0]), g, m[1]), b, m[2]), zero);
        float32x4_t ng = vmaxq_f32(vmlaq_n_f32(vmlaq_n_f32(vmulq_n_f32(r, m[3]), g, m[4]), b, m[5]), zero);
        float32x4_t nb = vmaxq_f32(vmlaq_n_f32(vmlaq_n_f32(vmulq_n_f32(r, m[6]), g, m[7]), b, m[8]), zero);
        r = nr; g = ng; b = nb;
    }
    r = spk_encode_hlg_q_f32(r, 1023.0f);
    g = spk_encode_hlg_q_f32(g, 1023.0f);
    b = spk_encode_hlg_q_f32(b, 1023.0f);

    float32x4_t yf = vmlaq_n_f32(vmlaq_n_f32(vmlaq_n_f32(vdupq_n_f32(0.5f), r, 0.262700f), g, 0.678000f), b, 0.059300f);
    int32_t yi[4];
    vst1q_s32(yi, vcvtq_s32_f32(yf));
    *y00 = spk_clamp_u10_i32(yi[0]);
    *y01 = spk_clamp_u10_i32(yi[1]);
    *y10 = spk_clamp_u10_i32(yi[2]);
    *y11 = spk_clamp_u10_i32(yi[3]);

    float32x2_t pr = vpadd_f32(vget_low_f32(r), vget_high_f32(r));
    float32x2_t pg = vpadd_f32(vget_low_f32(g), vget_high_f32(g));
    float32x2_t pb = vpadd_f32(vget_low_f32(b), vget_high_f32(b));
    float rm = 0.25f * (vget_lane_f32(pr, 0) + vget_lane_f32(pr, 1));
    float gm = 0.25f * (vget_lane_f32(pg, 0) + vget_lane_f32(pg, 1));
    float bm = 0.25f * (vget_lane_f32(pb, 0) + vget_lane_f32(pb, 1));
    *cb10 = spk_clamp_u10_i32((int32_t)(-0.139630f * rm - 0.360370f * gm + 0.500000f * bm + 512.5f));
    *cr10 = spk_clamp_u10_i32((int32_t)( 0.500000f * rm - 0.459786f * gm - 0.040214f * bm + 512.5f));
}
#endif

/* Pre-LUT 10-bit HF Optics + 33^3 Packed 10:10:10 LUT pass for a rowpair (stack <= 240 B!) */
static SPK_NOINLINE void spk_hsp_opt_lut_hf_rowpair(uint8_t *ym0, uint8_t *ym1, uint8_t *cm,
                                                    uint8_t *yl0, uint8_t *yl1, uint8_t *cl,
                                                    uint32_t w4, uint32_t row0, uint32_t h,
                                                    const uint32_t *lut33_u10,
                                                    int c_is_signed, int msb_first,
                                                    const SpkOptPlan *plan,
                                                    const float *acc_r, const float *acc_g, const float *acc_b,
                                                    const float dec_u10[1024],
                                                    SpkOptScratch *sc) {
    if (!sc) return;
    uint32_t ow = plan->opt_w;
    uint32_t oh = plan->opt_h;
    int do_lr = (plan->lr_active && acc_r && acc_g && acc_b) ? 1 : 0;

    uint32_t r0a = 0u, r1a = 0u, r0b = 0u, r1b = 0u;
    float wy0a = 1.0f, wy1a = 0.0f, wy0b = 1.0f, wy1b = 0.0f;
    if (do_lr) {
        spk_opt_calc_y_coord(row0,      h, ow, oh, &r0a, &r1a, &wy0a, &wy1a);
        spk_opt_calc_y_coord(row0 + 1u, h, ow, oh, &r0b, &r1b, &wy0b, &wy1b);
    }
    float dx = (w4 > 1u) ? ((float)ow / (float)w4) : 0.0f;
    float fx = dx - 0.5f;

    /* Rolling 6-element windows in per-worker heap scratch: [0]=m2..[5]=p3 */
    float (*wa)[3] = sc->wa;
    float (*wb)[3] = sc->wb;
    spk_hsp_decode_pair_u10(ym0, ym1, cm, yl0, yl1, cl, 0u,
                            c_is_signed, msb_first, plan, dec_u10, wa[2], wa[3], wb[2], wb[3]);
    for (uint32_t c = 0u; c < 3u; ++c) {
        wa[1][c] = wa[2][c]; wa[0][c] = wa[3][c];
        wb[1][c] = wb[2][c]; wb[0][c] = wb[3][c];
    }

    for (uint32_t x = 0u; x < w4; x += 4u) {
        uint32_t lx = x >> 2;
        uint32_t out_y0[4], out_y1[4], out_c[4];

        for (uint32_t sub = 0u; sub < 2u; ++sub) {
            uint32_t xo = x + sub * 2u;
            uint32_t ci = sub * 2u;
            if (xo + 2u < w4) {
                spk_hsp_decode_pair_u10(ym0, ym1, cm, yl0, yl1, cl, xo + 2u,
                                        c_is_signed, msb_first, plan, dec_u10, wa[4], wa[5], wb[4], wb[5]);
            } else {
                for (uint32_t c = 0u; c < 3u; ++c) {
                    wa[4][c] = wa[3][c]; wa[5][c] = wa[2][c];
                    wb[4][c] = wb[3][c]; wb[5][c] = wb[2][c];
                }
            }

            float ara = 0.0f, aga = 0.0f, aba = 0.0f;
            float arb = 0.0f, agb = 0.0f, abb = 0.0f;
            if (do_lr) {
                spk_opt_sample_acc(ow, r0a, r1a, wy0a, wy1a, fx, acc_r, acc_g, acc_b, &ara, &aga, &aba);
                spk_opt_sample_acc(ow, r0b, r1b, wy0b, wy1b, fx, acc_r, acc_g, acc_b, &arb, &agb, &abb);
            }
            fx += dx * 2.0f;

            uint32_t y00, y01, y10, y11, cb10, cr10;
#ifdef __ARM_NEON
            spk_opt_eval_hf_block2x2_u10_neon(plan, wa, wb, ara, aga, aba, arb, agb, abb,
                                              &y00, &y01, &y10, &y11, &cb10, &cr10);
#else
            float r_sum = 0.0f, g_sum = 0.0f, b_sum = 0.0f;
            spk_opt_eval_hf_pair_u10(plan, wa, ara, aga, aba, &y00, &y01, &r_sum, &g_sum, &b_sum);
            spk_opt_eval_hf_pair_u10(plan, wb, arb, agb, abb, &y10, &y11, &r_sum, &g_sum, &b_sum);

            float rm = 0.25f * r_sum;
            float gm = 0.25f * g_sum;
            float bm = 0.25f * b_sum;
            cb10 = spk_clamp_u10_i32((int32_t)(-0.139630f * rm - 0.360370f * gm + 0.500000f * bm + 512.5f));
            cr10 = spk_clamp_u10_i32((int32_t)( 0.500000f * rm - 0.459786f * gm - 0.040214f * bm + 512.5f));
#endif

            const uint32_t *p_uv = lut33_u10 + (cr10 >> 5) * 1089u + (cb10 >> 5) * 33u;
            uint32_t cbw = (cb10 & 31u) + (cb10 >= 1008u ? 1u : 0u);
            uint32_t crw = (cr10 & 31u) + (cr10 >= 1008u ? 1u : 0u);
            int cb_ge_cr = (cbw >= crw);

            uint32_t y_avg = (y00 + y01 + y10 + y11 + 2u) >> 2;
            uint32_t oy_tmp, ocb, ocr;
            spk_lut33_eval_u10_ycc(p_uv, y_avg, cbw, crw, cb_ge_cr, &oy_tmp, &ocb, &ocr);
#ifdef __ARM_NEON
            uint32_t oys[4];
            spk_lut33_eval_u10_y4_neon(p_uv, y00, y01, y10, y11, cbw, crw, cb_ge_cr, oys);
            out_y0[ci]      = oys[0];
            out_y0[ci + 1u] = oys[1];
            out_y1[ci]      = oys[2];
            out_y1[ci + 1u] = oys[3];
#else
            out_y0[ci]      = spk_lut33_eval_u10_y(p_uv, y00, cbw, crw, cb_ge_cr);
            out_y0[ci + 1u] = spk_lut33_eval_u10_y(p_uv, y01, cbw, crw, cb_ge_cr);
            out_y1[ci]      = spk_lut33_eval_u10_y(p_uv, y10, cbw, crw, cb_ge_cr);
            out_y1[ci + 1u] = spk_lut33_eval_u10_y(p_uv, y11, cbw, crw, cb_ge_cr);
#endif
            out_c[ci]       = ocb;
            out_c[ci + 1u]  = ocr;

            for (uint32_t c = 0u; c < 3u; ++c) {
                wa[0][c] = wa[2][c]; wa[1][c] = wa[3][c]; wa[2][c] = wa[4][c]; wa[3][c] = wa[5][c];
                wb[0][c] = wb[2][c]; wb[1][c] = wb[3][c]; wb[2][c] = wb[4][c]; wb[3][c] = wb[5][c];
            }
        }

        /* Write all 4 pixels after both lookaheads have completed */
        for (uint32_t k = 0u; k < 4u; ++k) {
            ym0[x + k] = (uint8_t)(out_y0[k] >> 2);
            ym1[x + k] = (uint8_t)(out_y1[k] >> 2);
            uint8_t cm_v = (uint8_t)(out_c[k] >> 2);
            cm[x + k] = c_is_signed ? (uint8_t)(cm_v ^ 0x80u) : cm_v;
        }
        yl0[lx] = spk_pack_lsb4(out_y0[0] & 3u, out_y0[1] & 3u, out_y0[2] & 3u, out_y0[3] & 3u, msb_first);
        yl1[lx] = spk_pack_lsb4(out_y1[0] & 3u, out_y1[1] & 3u, out_y1[2] & 3u, out_y1[3] & 3u, msb_first);
        cl[lx]  = spk_pack_lsb4(out_c[0]  & 3u, out_c[1]  & 3u, out_c[2]  & 3u, out_c[3]  & 3u, msb_first);
    }
}

/* Process a 2-row (pair) 4:2:0 10-bit 8+2 Split-Plane band (4 pixels wide per step!).
 * Fuses: Pre-LUT 10-bit Emulsion-Space Optics (Boost + Diff + Scatter + Halation)
 *     -> 33^3 Packed 10:10:10 Tetrahedral LUT
 *     -> Post-LUT 10-bit Symmetric 5-Tap USM & Deterministic 3x3 Dye-Cloud Film Grain.
 * Completely stateless (zero prev_noise/prev_y seams), stack <= 384 B (Gate 3 <= 1024 B safe!). */
static SPK_NOINLINE void spk_hsp_process_rowpair(uint8_t *ym0, uint8_t *ym1, uint8_t *cm,
                                    uint8_t *yl0, uint8_t *yl1, uint8_t *cl,
                                    uint32_t w, uint32_t row0, uint32_t h,
                                    const uint32_t *lut33_u10,
                                    int c_is_signed, int msb_first,
                                    int do_opt, const SpkOptPlan *opt_plan,
                                    const float *acc_r, const float *acc_g, const float *acc_b,
                                    const float dec_u10[1024],
                                    const uint8_t *grain_y_sig,
                                    const uint8_t *grain_cb_sig,
                                    const uint8_t *grain_cr_sig,
                                    int32_t grain_scale_pct, int grain_3x3,
                                    int32_t usm_q8, uint32_t seed_base,
                                    SpkGrainRing *ring,
                                    SpkOptScratch *sc) {
    uint32_t w4 = w & ~3u;
    if (w4 < 4u) return;

    if (do_opt && opt_plan && opt_plan->hf_active) {
        spk_hsp_opt_lut_hf_rowpair(ym0, ym1, cm, yl0, yl1, cl, w4, row0, h,
                                   lut33_u10, c_is_signed, msb_first,
                                   opt_plan, acc_r, acc_g, acc_b, dec_u10, sc);
    } else {
        uint32_t ow = 1u, r0a = 0u, r1a = 0u, r0b = 0u, r1b = 0u;
        float wy0a = 1.0f, wy1a = 0.0f, wy0b = 1.0f, wy1b = 0.0f;
        float dx = 0.0f, fx = 0.0f;
        int do_lr = 0;
        if (do_opt && opt_plan) {
            ow = opt_plan->opt_w;
            uint32_t oh = opt_plan->opt_h;
            do_lr = (opt_plan->lr_active && acc_r && acc_g && acc_b) ? 1 : 0;
            if (do_lr) {
                spk_opt_calc_y_coord(row0,      h, ow, oh, &r0a, &r1a, &wy0a, &wy1a);
                spk_opt_calc_y_coord(row0 + 1u, h, ow, oh, &r0b, &r1b, &wy0b, &wy1b);
            }
            dx = (w4 > 1u) ? ((float)ow / (float)w4) : 0.0f;
            fx = dx - 0.5f;
        }

        for (uint32_t x = 0u; x < w4; x += 4u) {
            uint32_t lx = x >> 2;
            uint32_t yl0_u[4], yl1_u[4], cl_u[4];
            spk_unpack_lsb4(yl0[lx], msb_first, yl0_u);
            spk_unpack_lsb4(yl1[lx], msb_first, yl1_u);
            spk_unpack_lsb4(cl[lx],  msb_first, cl_u);

            uint32_t out_yl0[4], out_yl1[4], out_cl[4];

            for (uint32_t sub = 0u; sub < 2u; ++sub) {
                uint32_t xo = x + sub * 2u;
                uint32_t ci = sub * 2u;

                uint32_t cb_m = c_is_signed ? (uint32_t)(cm[xo] ^ 0x80u) : (uint32_t)cm[xo];
                uint32_t cr_m = c_is_signed ? (uint32_t)(cm[xo + 1u] ^ 0x80u) : (uint32_t)cm[xo + 1u];
                uint32_t cb10 = (cb_m << 2) | cl_u[ci];
                uint32_t cr10 = (cr_m << 2) | cl_u[ci + 1u];

                uint32_t y00 = ((uint32_t)ym0[xo]      << 2) | yl0_u[ci];
                uint32_t y01 = ((uint32_t)ym0[xo + 1u] << 2) | yl0_u[ci + 1u];
                uint32_t y10 = ((uint32_t)ym1[xo]      << 2) | yl1_u[ci];
                uint32_t y11 = ((uint32_t)ym1[xo + 1u] << 2) | yl1_u[ci + 1u];

                if (do_opt && opt_plan) {
                    float ara = 0.0f, aga = 0.0f, aba = 0.0f;
                    float arb = 0.0f, agb = 0.0f, abb = 0.0f;
                    if (do_lr) {
                        spk_opt_sample_acc(ow, r0a, r1a, wy0a, wy1a, fx, acc_r, acc_g, acc_b, &ara, &aga, &aba);
                        spk_opt_sample_acc(ow, r0b, r1b, wy0b, wy1b, fx, acc_r, acc_g, acc_b, &arb, &agb, &abb);
                    }
                    fx += dx * 2.0f;
                    spk_opt_apply_block_u10(&y00, &y01, &y10, &y11, &cb10, &cr10,
                                            opt_plan, ara, aga, aba, arb, agb, abb, dec_u10);
                }

                const uint32_t *p_uv = lut33_u10 + (cr10 >> 5) * 1089u + (cb10 >> 5) * 33u;
                uint32_t cbw = (cb10 & 31u) + (cb10 >= 1008u ? 1u : 0u);
                uint32_t crw = (cr10 & 31u) + (cr10 >= 1008u ? 1u : 0u);
                int cb_ge_cr = (cbw >= crw);

                uint32_t y_avg = (y00 + y01 + y10 + y11 + 2u) >> 2;
                uint32_t oy_tmp, ocb, ocr;
                spk_lut33_eval_u10_ycc(p_uv, y_avg, cbw, crw, cb_ge_cr, &oy_tmp, &ocb, &ocr);
#ifdef __ARM_NEON
                uint32_t oys[4];
                spk_lut33_eval_u10_y4_neon(p_uv, y00, y01, y10, y11, cbw, crw, cb_ge_cr, oys);
                uint32_t oy00 = oys[0], oy01 = oys[1], oy10 = oys[2], oy11 = oys[3];
#else
                uint32_t oy00 = spk_lut33_eval_u10_y(p_uv, y00, cbw, crw, cb_ge_cr);
                uint32_t oy01 = spk_lut33_eval_u10_y(p_uv, y01, cbw, crw, cb_ge_cr);
                uint32_t oy10 = spk_lut33_eval_u10_y(p_uv, y10, cbw, crw, cb_ge_cr);
                uint32_t oy11 = spk_lut33_eval_u10_y(p_uv, y11, cbw, crw, cb_ge_cr);
#endif

                ym0[xo]      = (uint8_t)(oy00 >> 2);
                ym0[xo + 1u] = (uint8_t)(oy01 >> 2);
                ym1[xo]      = (uint8_t)(oy10 >> 2);
                ym1[xo + 1u] = (uint8_t)(oy11 >> 2);
                out_yl0[ci]      = oy00 & 3u;
                out_yl0[ci + 1u] = oy01 & 3u;
                out_yl1[ci]      = oy10 & 3u;
                out_yl1[ci + 1u] = oy11 & 3u;

                uint8_t ocb_m = (uint8_t)(ocb >> 2);
                uint8_t ocr_m = (uint8_t)(ocr >> 2);
                cm[xo]         = c_is_signed ? (uint8_t)(ocb_m ^ 0x80u) : ocb_m;
                cm[xo + 1u]    = c_is_signed ? (uint8_t)(ocr_m ^ 0x80u) : ocr_m;
                out_cl[ci]     = ocb & 3u;
                out_cl[ci + 1u] = ocr & 3u;
            }

            yl0[lx] = spk_pack_lsb4(out_yl0[0], out_yl0[1], out_yl0[2], out_yl0[3], msb_first);
            yl1[lx] = spk_pack_lsb4(out_yl1[0], out_yl1[1], out_yl1[2], out_yl1[3], msb_first);
            cl[lx]  = spk_pack_lsb4(out_cl[0],  out_cl[1],  out_cl[2],  out_cl[3],  msb_first);
        }
    }

    /* Post-LUT 10-bit Symmetric 5-Tap USM & Deterministic 3x3 Dye-Cloud Grain */
    if (usm_q8 > 0 || grain_scale_pct > 0) {
        spk_hsp_post_row_u10(ym0, yl0, cm, cl, 1, w4, row0, c_is_signed, msb_first,
                             grain_y_sig, grain_cb_sig, grain_cr_sig,
                             grain_scale_pct, grain_3x3, usm_q8, seed_base, ring);
        spk_hsp_post_row_u10(ym1, yl1, 0,  0,  0, w4, row0 + 1u, c_is_signed, msb_first,
                             grain_y_sig, grain_cb_sig, grain_cr_sig,
                             grain_scale_pct, grain_3x3, usm_q8, seed_base, ring);
    }
}

#endif /* SPKTR_HSP10_H */
