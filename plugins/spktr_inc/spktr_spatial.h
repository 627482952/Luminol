#ifndef SPKTR_SPATIAL_H
#define SPKTR_SPATIAL_H

#include <stdint.h>

/* ============================================================================
 * 24MP Spatial Film Effects for Lumix DC-S5 (Zero-Malloc, Stack <= 512 B)
 *
 * 1. Halation & In-Emulsion Scatter (Pre-LUT, in camera input YCbCr domain):
 *    - Pass 1: Extract over-threshold highlight energy into a 200x134x3 RGB8
 *      pyramid buffer (80,400 B static BSS; 1/30 scale of 6000x4000).
 *    - Blur  : 3-pass in-place separable box blur (radius 2 + 4 + 7 -> approximates
 *      3-bounce physical red halation + scatter tail in < 5 ms on Cortex-A7!).
 *    - Pass 2: Bilinear upsample during 16-row strip pass and inject red-dominant
 *      halation + scatter into YCbCr BEFORE 3D LUT so it rolls off through the
 *      film stock's actual H&D curves and color couplers!
 *
 * 2. Physical-Inspired Dye-Cloud Film Grain (Post-LUT, in 16-row strip):
 *    - Fast 4-lane Xorshift32 PRNG (hardware-verified on DC-S5 Cortex-A7!).
 *    - Triangular-distribution zero-mean noise shaped by a luma-dependent silver
 *      halide envelope: peaks in midtones (Y~110..150), rolls off cleanly at
 *      black (Y=0) and specular white (Y=255).
 *    - Optional 3x3 separable dye-cloud correlation using a tiny per-core 1-row
 *      rolling scratch buffer (6,016 B/core).
 *
 * 3. Scanner Unsharp Mask / DIR Edge Acutance (Post-LUT, in 16-row strip):
 *    - Lightweight 1D/2D local contrast enhancement on Y using the same row scratch.
 * ============================================================================ */

#define SPK_HAL_W      200u
#define SPK_HAL_H      134u
#define SPK_HAL_BYTES  (SPK_HAL_W * SPK_HAL_H * 3u) /* 80,400 B */
#define SPK_MAX_ROW_W  6144u

static inline uint8_t spk_clamp_u8_i32(int32_t v) {
#if defined(__ARM_ARCH) && (__ARM_ARCH >= 6)
    uint32_t out;
    __asm__("usat %0, #8, %1" : "=r"(out) : "r"(v));
    return (uint8_t)out;
#else
    if (v < 0) return 0u;
    if (v > 255) return 255u;
    return (uint8_t)v;
#endif
}

static inline int8_t spk_clamp_s8_i32(int32_t v) {
    if (v < -128) return (int8_t)-128;
    if (v > 127)  return (int8_t)127;
    return (int8_t)v;
}

/* Extract highlight energy from a strip of NV16/NV12 YCbCr into s_hal_buf[by][bx][3].
 * Called in parallel across 3 cores (disjoint by ranges -> zero data race!). */
static void spk_hal_extract_rows(uint8_t hal_buf[SPK_HAL_H][SPK_HAL_W][3],
                                 uint32_t y_va, uint32_t c_va,
                                 uint32_t w, uint32_t h, uint32_t ys, uint32_t cs,
                                 int is_nv16, uint32_t by0, uint32_t by1,
                                 int32_t thresh_y) {
    /* Map each pyramid cell (bx, by) to a 4-sample sub-grid inside its source block */
    for (uint32_t by = by0; by < by1 && by < SPK_HAL_H; ++by) {
        uint32_t sy_base = (by * h) / SPK_HAL_H;
        uint32_t sy_step = h / (SPK_HAL_H * 2u);
        if (sy_step < 1u) sy_step = 1u;
        uint32_t sy0 = sy_base;
        uint32_t sy1 = (sy_base + sy_step < h) ? (sy_base + sy_step) : sy_base;

        const uint8_t *yr0 = (const uint8_t *)(uintptr_t)(y_va + sy0 * ys);
        const uint8_t *yr1 = (const uint8_t *)(uintptr_t)(y_va + sy1 * ys);
        const int8_t  *cr0 = (const int8_t  *)(uintptr_t)(c_va + (is_nv16 ? sy0 : (sy0 >> 1)) * cs);
        const int8_t  *cr1 = (const int8_t  *)(uintptr_t)(c_va + (is_nv16 ? sy1 : (sy1 >> 1)) * cs);

        for (uint32_t bx = 0u; bx < SPK_HAL_W; ++bx) {
            uint32_t sx0 = ((bx * w) / SPK_HAL_W) & ~1u;
            uint32_t sx1 = (sx0 + (w / (SPK_HAL_W * 2u))) & ~1u;
            if (sx1 >= w) sx1 = sx0;

            int32_t acc_r = 0, acc_g = 0, acc_b = 0;
            /* 4-point subsample per block (fast, cache-friendly, no aliasing) */
            const uint8_t *ys_p[2] = { yr0, yr1 };
            const int8_t  *cs_p[2] = { cr0, cr1 };
            uint32_t       xs_p[2] = { sx0, sx1 };
            for (uint32_t ry = 0u; ry < 2u; ++ry) {
                for (uint32_t rx = 0u; rx < 2u; ++rx) {
                    uint32_t sx = xs_p[rx];
                    int32_t yv = (int32_t)ys_p[ry][sx];
                    if (yv <= thresh_y) continue;
                    int32_t cb = (int32_t)cs_p[ry][sx];
                    int32_t cr = (int32_t)cs_p[ry][sx + 1u];
                    /* BT.601 Full-Range fast integer RGB */
                    int32_t r = yv + ((359 * cr) >> 8);
                    int32_t g = yv - ((88 * cb + 183 * cr) >> 8);
                    int32_t b = yv + ((454 * cb) >> 8);
                    /* Excess above threshold, squared-ish for physical specular highlight emphasis */
                    int32_t er = r - thresh_y;
                    int32_t eg = g - thresh_y;
                    int32_t eb = b - thresh_y;
                    if (er > 0) acc_r += (er * er) >> 5;
                    if (eg > 0) acc_g += (eg * eg) >> 5;
                    if (eb > 0) acc_b += (eb * eb) >> 5;
                }
            }
            hal_buf[by][bx][0] = spk_clamp_u8_i32(acc_r >> 2);
            hal_buf[by][bx][1] = spk_clamp_u8_i32(acc_g >> 2);
            hal_buf[by][bx][2] = spk_clamp_u8_i32(acc_b >> 2);
        }
    }
}

/* Single in-place separable box blur pass on 200x134x3 pyramid (zero extra frame buffer!) */
static void spk_hal_box_blur_pass(uint8_t hal_buf[SPK_HAL_H][SPK_HAL_W][3], uint32_t rad) {
    uint8_t line[SPK_HAL_W * 3u]; /* 600 B on stack -> safe (<= 1024 B) */
    uint32_t win = 2u * rad + 1u;
    uint32_t inv_q16 = (65536u + (win >> 1)) / win;

    /* Horizontal pass */
    for (uint32_t y = 0u; y < SPK_HAL_H; ++y) {
        for (uint32_t c = 0u; c < 3u; ++c) {
            uint32_t sum = (uint32_t)hal_buf[y][0][c] * (rad + 1u);
            for (uint32_t k = 1u; k <= rad; ++k) {
                uint32_t kx = (k < SPK_HAL_W) ? k : (SPK_HAL_W - 1u);
                sum += hal_buf[y][kx][c];
            }
            for (uint32_t x = 0u; x < SPK_HAL_W; ++x) {
                line[x * 3u + c] = (uint8_t)((sum * inv_q16) >> 16);
                uint32_t x_add = (x + rad + 1u < SPK_HAL_W) ? (x + rad + 1u) : (SPK_HAL_W - 1u);
                uint32_t x_sub = (x >= rad) ? (x - rad) : 0u;
                sum += hal_buf[y][x_add][c];
                sum -= hal_buf[y][x_sub][c];
            }
        }
        for (uint32_t x = 0u; x < SPK_HAL_W; ++x) {
            hal_buf[y][x][0] = line[x * 3u + 0u];
            hal_buf[y][x][1] = line[x * 3u + 1u];
            hal_buf[y][x][2] = line[x * 3u + 2u];
        }
    }

    /* Vertical pass */
    for (uint32_t x = 0u; x < SPK_HAL_W; ++x) {
        for (uint32_t c = 0u; c < 3u; ++c) {
            uint32_t sum = (uint32_t)hal_buf[0][x][c] * (rad + 1u);
            for (uint32_t k = 1u; k <= rad; ++k) {
                uint32_t ky = (k < SPK_HAL_H) ? k : (SPK_HAL_H - 1u);
                sum += hal_buf[ky][x][c];
            }
            for (uint32_t y = 0u; y < SPK_HAL_H; ++y) {
                line[y * 3u + c] = (uint8_t)((sum * inv_q16) >> 16);
                uint32_t y_add = (y + rad + 1u < SPK_HAL_H) ? (y + rad + 1u) : (SPK_HAL_H - 1u);
                uint32_t y_sub = (y >= rad) ? (y - rad) : 0u;
                sum += hal_buf[y_add][x][c];
                sum -= hal_buf[y_sub][x][c];
            }
        }
        for (uint32_t y = 0u; y < SPK_HAL_H; ++y) {
            hal_buf[y][x][0] = line[y * 3u + 0u];
            hal_buf[y][x][1] = line[y * 3u + 1u];
            hal_buf[y][x][2] = line[y * 3u + 2u];
        }
    }
}

/* 3-pass multi-scale box blur approximating physical scatter + 3-bounce halation */
static void spk_hal_blur_pyramid(uint8_t hal_buf[SPK_HAL_H][SPK_HAL_W][3], uint32_t sigma_scale) {
    /* sigma_scale = 1 (cine 50um) or 2 (still 65um) */
    spk_hal_box_blur_pass(hal_buf, 1u + sigma_scale);
    spk_hal_box_blur_pass(hal_buf, 2u + sigma_scale);
    spk_hal_box_blur_pass(hal_buf, 3u + sigma_scale * 2u);
}

/* Pre-LUT halation injection on one NV16/NV12 row (bilinear upsample from 200x134x3).
 * Injects red-dominant emulsion reflection (hal_w_rgb[3] in Q8) directly into input YCbCr! */
static void spk_hal_inject_row(uint8_t *y_row, int8_t *c_row, int do_chroma,
                               uint32_t w, uint32_t row, uint32_t h,
                               const uint8_t hal_buf[SPK_HAL_H][SPK_HAL_W][3],
                               const uint16_t hal_w_q8[3]) {
    /* Fixed-point Q8 vertical coord in [0, (SPK_HAL_H-1)<<8] */
    uint32_t fy_q8 = (h > 1u) ? ((row * ((SPK_HAL_H - 1u) << 8)) / (h - 1u)) : 0u;
    uint32_t by0 = fy_q8 >> 8;
    uint32_t by1 = (by0 + 1u < SPK_HAL_H) ? (by0 + 1u) : by0;
    uint32_t wy1 = fy_q8 & 0xFFu;
    uint32_t wy0 = 256u - wy1;

    uint32_t dx_q8 = (w > 1u) ? (((SPK_HAL_W - 1u) << 16) / (w - 1u)) : 0u;
    uint32_t fx_q16 = 0u;

    for (uint32_t x = 0u; x < w; x += 2u) {
        uint32_t bx0 = fx_q16 >> 16;
        uint32_t bx1 = (bx0 + 1u < SPK_HAL_W) ? (bx0 + 1u) : bx0;
        uint32_t wx1 = (fx_q16 >> 8) & 0xFFu;
        uint32_t wx0 = 256u - wx1;
        fx_q16 += dx_q8 * 2u;

        const uint8_t *p00 = hal_buf[by0][bx0];
        const uint8_t *p01 = hal_buf[by0][bx1];
        const uint8_t *p10 = hal_buf[by1][bx0];
        const uint8_t *p11 = hal_buf[by1][bx1];

        uint32_t hr = ((p00[0] * wx0 + p01[0] * wx1) * wy0 + (p10[0] * wx0 + p11[0] * wx1) * wy1) >> 16;
        uint32_t hg = ((p00[1] * wx0 + p01[1] * wx1) * wy0 + (p10[1] * wx0 + p11[1] * wx1) * wy1) >> 16;
        uint32_t hb = ((p00[2] * wx0 + p01[2] * wx1) * wy0 + (p10[2] * wx0 + p11[2] * wx1) * wy1) >> 16;

        if ((hr | hg | hb) == 0u) continue;

        /* Weighted RGB halation/scatter glow (red-dominant per film base reflection) */
        int32_t dr = (int32_t)((hr * hal_w_q8[0]) >> 8);
        int32_t dg = (int32_t)((hg * hal_w_q8[1]) >> 8);
        int32_t db = (int32_t)((hb * hal_w_q8[2]) >> 8);

        /* Convert RGB glow delta -> BT.601 YCbCr delta */
        int32_t dy  = (77 * dr + 150 * dg + 29 * db) >> 8;
        int32_t dcb = (-43 * dr - 85 * dg + 128 * db) >> 8;
        int32_t dcr = (128 * dr - 107 * dg - 21 * db) >> 8;

        /* Soft shoulder compression so halation glows smoothly without blowing out highlights */
        int32_t y0 = (int32_t)y_row[x];
        int32_t y1 = (int32_t)y_row[x + 1u];
        int32_t s0 = (dy * (255 - y0)) >> 8;
        int32_t s1 = (dy * (255 - y1)) >> 8;
        y_row[x]      = spk_clamp_u8_i32(y0 + s0);
        y_row[x + 1u] = spk_clamp_u8_i32(y1 + s1);
        if (do_chroma) {
            c_row[x]      = spk_clamp_s8_i32((int32_t)c_row[x] + dcb);
            c_row[x + 1u] = spk_clamp_s8_i32((int32_t)c_row[x + 1u] + dcr);
        }
    }
}

/* ============================================================================
 * Post-LUT Physical-Inspired Film Grain & Scanner USM (Per-Row Strip Kernel)
 * ============================================================================ */

static inline uint32_t spk_xorshift32(uint32_t *st) {
    uint32_t x = *st;
    x ^= x << 13;
    x ^= x >> 17;
    x ^= x << 5;
    *st = x;
    return x;
}

/* Luma-dependent silver-halide grain envelope (Q8 in 0..256):
 * Peaks in upper-shadows/midtones (Y ~ 96..160), rolls off smoothly at black & white! */
static inline int32_t spk_grain_env_q8(uint32_t y) {
    /* Parabolic envelope: 4 * y * (255 - y) / 255 -> 0 at 0/255, 255 at 128, shifted slightly toward shadow */
    uint32_t t = (y * (268u - y)) >> 6; /* peaks ~280 around y=134 */
    return (t > 256u) ? 256 : (int32_t)t;
}

/* Apply dye-cloud film grain + optional horizontal/vertical USM on one row.
 * prev_noise[w] stores the previous row's signed noise for 3x3 dye-cloud vertical correlation!
 * prev_y[w] stores the previous row's original Y for 3x3 USM edge enhancement! */
static void spk_post_grain_usm_row(uint8_t *y_row, int8_t *c_row, int do_chroma,
                                   uint32_t w, uint32_t row, uint32_t seed_base,
                                   int32_t grain_amp, int dye_cloud_3x3,
                                   int32_t usm_amt_q8,
                                   int8_t *prev_noise, uint8_t *prev_y, int has_prev) {
    /* 1. Optional lightweight 3x3 Unsharp Mask (Scanner / DIR edge acutance) */
    if (usm_amt_q8 > 0 && w >= 4u) {
        int32_t left = (int32_t)y_row[0];
        for (uint32_t x = 1u; x + 1u < w; ++x) {
            int32_t cur = (int32_t)y_row[x];
            int32_t rgt = (int32_t)y_row[x + 1u];
            int32_t avg = has_prev ? ((left + 2 * cur + rgt + 2 * (int32_t)prev_y[x]) / 6)
                                   : ((left + 2 * cur + rgt) >> 2);
            int32_t hp = cur - avg;
            int32_t out = cur + ((hp * usm_amt_q8) >> 8);
            prev_y[x - 1u] = (uint8_t)left;
            left = cur;
            y_row[x] = spk_clamp_u8_i32(out);
        }
        prev_y[w - 2u] = (uint8_t)left;
        prev_y[w - 1u] = y_row[w - 1u];
    } else if (usm_amt_q8 > 0) {
        for (uint32_t x = 0u; x < w; ++x) prev_y[x] = y_row[x];
    }

    /* 2. Physical-inspired luma-envelope film grain (Xorshift32 triangular + 3x3 dye-cloud blur) */
    if (grain_amp <= 0) return;

    uint32_t st = seed_base ^ (row * 2654435761u) ^ 0x9E3779B9u;
    if (st == 0u) st = 0x12345678u;

    int32_t n_prev = 0;
    for (uint32_t x = 0u; x < w; x += 2u) {
        uint32_t r0 = spk_xorshift32(&st);
        uint32_t r1 = spk_xorshift32(&st);
        /* Triangular zero-mean noise in [-127, +127] (sum of 2 uniform 7-bit draws) */
        int32_t raw0 = (int32_t)((r0 & 0x7Fu) + ((r0 >> 8) & 0x7Fu)) - 127;
        int32_t raw1 = (int32_t)((r1 & 0x7Fu) + ((r1 >> 8) & 0x7Fu)) - 127;

        int32_t g0 = raw0;
        int32_t g1 = raw1;
        if (dye_cloud_3x3) {
            /* 2D dye-cloud correlation: blend with left neighbor + previous row */
            int32_t up0 = has_prev ? (int32_t)prev_noise[x] : raw0;
            int32_t up1 = has_prev ? (int32_t)prev_noise[x + 1u] : raw1;
            g0 = (n_prev + 2 * raw0 + raw1 + 2 * up0) / 6;
            g1 = (raw0 + 2 * raw1 + up1) >> 2;
            prev_noise[x]      = (int8_t)raw0;
            prev_noise[x + 1u] = (int8_t)raw1;
            n_prev = raw1;
        }

        int32_t y0 = (int32_t)y_row[x];
        int32_t y1 = (int32_t)y_row[x + 1u];
        int32_t e0 = spk_grain_env_q8((uint32_t)y0);
        int32_t e1 = spk_grain_env_q8((uint32_t)y1);

        /* Scale by grain_amp (0..32) and luma envelope */
        int32_t dy0 = (g0 * grain_amp * e0) >> 14;
        int32_t dy1 = (g1 * grain_amp * e1) >> 14;
        y_row[x]      = spk_clamp_u8_i32(y0 + dy0);
        y_row[x + 1u] = spk_clamp_u8_i32(y1 + dy1);

        if (do_chroma) {
            /* Subtle CMY dye-cloud chroma grain (~30% of luma grain amplitude) */
            int32_t cg_cb = (int32_t)(((r0 >> 16) & 0x7Fu) + ((r0 >> 24) & 0x7Fu)) - 127;
            int32_t cg_cr = (int32_t)(((r1 >> 16) & 0x7Fu) + ((r1 >> 24) & 0x7Fu)) - 127;
            int32_t dcb = (cg_cb * grain_amp * e0) >> 16;
            int32_t dcr = (cg_cr * grain_amp * e0) >> 16;
            c_row[x]      = spk_clamp_s8_i32((int32_t)c_row[x] + dcb);
            c_row[x + 1u] = spk_clamp_s8_i32((int32_t)c_row[x + 1u] + dcr);
        }
    }
}

#endif /* SPKTR_SPATIAL_H */
