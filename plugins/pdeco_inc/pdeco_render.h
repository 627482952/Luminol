#ifndef PDECO_RENDER_H
#define PDECO_RENDER_H

/* ============================================================================
 * Panasonic Lumix DC-S5 (MC801 V2.90) Direct SOOC Photo Frame & Watermark Engine
 * Header-only, freestanding, Zero-libc, -mno-unaligned-access safe.
 * Compiles cleanly for BOTH ARMv7-A (.s5p with NEON + 3-Core SMP) and Host PC
 * (-DS5_HOST_TEST) for pixel-exact preview generation & automated verification.
 *
 * Styles:
 *   0 = OFF      (standalone Quartz Date Stamp still works -> 100% lut17 parity)
 *   1 = MODERN   (semi-utils white bottom bar: LUMIX logo + Av/Tv/ISO + Filter + Date)
 *   2 = POLAROID (centered minimalist archival white mat: warm cotton paper + rounded corners + bevel)
 *   3 = INSTANT  (classic asymmetric Polaroid/Instax: heavy bottom chin + 画心 upward shift)
 *   4 = FILM     (35mm film border + rounded sprockets + amber edge text + dust & aging)
 *
 * Key geometric invariant:
 *   Every border keeps the original optical center (W/2, H/2) aligned EXACTLY on
 *   the inner window center ("画心") — asymmetric styles shift in-place with zero
 *   extra frame buffer, while symmetric styles preserve 1:1 untouched optical center.
 * ============================================================================ */

#include <stdint.h>
#include "s5_photo_abi.h"
#include "pdeco_assets.h"

#if !defined(S5_HOST_TEST) && defined(__ARM_NEON)
#include <arm_neon.h>
#define PF_HAS_NEON 1
#else
#define PF_HAS_NEON 0
#endif

#if defined(__GNUC__) && !defined(S5_HOST_TEST)
#define PF_NOINLINE __attribute__((noinline))
#else
#define PF_NOINLINE
#endif

enum {
    PF_STYLE_OFF      = 0,
    PF_STYLE_MODERN   = 1,
    PF_STYLE_POLAROID = 2, /* Centered minimalist archival white mat (rounded corners + cotton paper) */
    PF_STYLE_INSTANT  = 3, /* Classic asymmetric Polaroid / Instax (heavy bottom chin + 画心 shift) */
    PF_STYLE_FILM     = 4, /* Vintage 35mm film rebate + sprockets */
    PF_STYLE_COUNT    = 5,
};

enum {
    PF_ORIENT_LAND    = 0, /* Landscape bottom bar (0 deg) */
    PF_ORIENT_PORT_R  = 1, /* Portrait 90 deg CW  (EXIF 6: logical bottom = physical right) */
    PF_ORIENT_PORT_L  = 2, /* Portrait 270 deg CW (EXIF 8: logical bottom = physical left) */
    PF_ORIENT_COUNT   = 3,
};

enum {
    PF_SHADOW_INSET   = 0, /* Default: recessed mat casting soft inward shadow onto photo */
    PF_SHADOW_OUTSET  = 1, /* Floating card casting soft outward shadow onto white mat */
    PF_SHADOW_NONE    = 2, /* Pure flat white mat with rounded corners, zero shadow */
    PF_SHADOW_COUNT   = 3,
};

typedef struct {
    int32_t style;         /* PF_STYLE_* */
    int32_t orient;        /* PF_ORIENT_* */
    int32_t dust;          /* 0=Off, 1=Light, 2=Medium, 3=Heavy */
    int32_t stamp_fmt;     /* 0=Off, 1..6 = Classic 35mm quartz date stamp format */
    int32_t stamp_size;    /* 0=Small, 1=Medium, 2=Large */
    int32_t mat_shadow;    /* PF_SHADOW_* (0=Inset default, 1=Outset, 2=None) */
    int32_t show_filter;   /* 1=Show filter/style in Modern bar, 0=Hide */
} PfConfig;

typedef struct {
    uint32_t px0, py0;     /* Tight physical stamp ROI (even-aligned) */
    uint32_t px1, py1;
    uint32_t bx0, by0;     /* Logical stamp ROI (8px / 2px aligned) */
    uint32_t bx1, by1;
    uint32_t ox, oy, dh;   /* Logical text origin & digit height */
    uint32_t valid;
} PfStampBox;

typedef struct {
    uint32_t lw, lh;       /* Logical canvas width & height */
    uint32_t top, bot;     /* Logical top & bottom border thickness (even px) */
    uint32_t left, right;  /* Logical left & right border thickness (even px) */
    uint32_t in_w, in_h;   /* Logical inner visible photo window */
    uint32_t shift;        /* Center-alignment shift along logical Y (even px, >=0) */
} PfLayout;

/* Physical YUV frame descriptor (Milbeaut Semi-Planar NV16 4:2:2 or NV12 4:2:0) */
typedef struct {
    uint8_t  *y_base;
    int8_t   *c_base;
    uint32_t  w;
    uint32_t  h;
    uint32_t  ys;
    uint32_t  cs;
    uint8_t   is_nv16;     /* 1 = 4:2:2, 0 = 4:2:0 */
    uint8_t   y_cached;
    uint8_t   c_cached;
    uint8_t   orient;      /* PF_ORIENT_* */
} PfFrame;

typedef void (*pf_cache_fn)(uint32_t addr, uint32_t bytes);

typedef struct {
    pf_cache_fn clean_inv;
    pf_cache_fn clean;
} PfCacheOps;

/* ----------------------------------------------------------------------------
 * Small Freestanding Helpers
 * ---------------------------------------------------------------------------- */

static inline uint8_t pf_clamp_u8(int32_t v) {
    if (v < 0) return 0u;
    if (v > 255) return 255u;
    return (uint8_t)v;
}

static inline int8_t pf_clamp_s8(int32_t v) {
    if (v < -128) return (int8_t)-128;
    if (v > 127)  return (int8_t)127;
    return (int8_t)v;
}

static inline uint32_t pf_round_even(uint32_t v) {
    return (v + 1u) & ~1u;
}

static inline uint32_t pf_xorshift32(uint32_t *st) {
    uint32_t x = *st;
    if (x == 0u) x = 0x9E3779B9u;
    x ^= x << 13;
    x ^= x >> 17;
    x ^= x << 5;
    *st = x;
    return x;
}

static inline uint32_t pf_hash_xy(uint32_t x, uint32_t y, uint32_t seed) {
    uint32_t h = (x * 374761393u) ^ (y * 668265263u) ^ (seed * 2246822519u);
    h = (h ^ (h >> 13)) * 1274126177u;
    return h ^ (h >> 16);
}

static inline void pf_str_append(char *dst, uint32_t *pos, uint32_t cap, const char *s) {
    while (s && *s && *pos + 1u < cap)
        dst[(*pos)++] = *s++;
    if (cap > 0u) dst[*pos] = '\0';
}

static inline void pf_str_ch(char *dst, uint32_t *pos, uint32_t cap, char c) {
    if (*pos + 1u < cap) {
        dst[(*pos)++] = c;
        dst[*pos] = '\0';
    }
}

static inline void pf_str_u32(char *dst, uint32_t *pos, uint32_t cap, uint32_t v) {
    char tmp[12];
    uint32_t n = 0u;
    if (v == 0u) {
        pf_str_ch(dst, pos, cap, '0');
        return;
    }
    while (v > 0u && n < sizeof(tmp)) {
        tmp[n++] = (char)('0' + (v % 10u));
        v /= 10u;
    }
    while (n > 0u)
        pf_str_ch(dst, pos, cap, tmp[--n]);
}

static inline void pf_str_pad2(char *dst, uint32_t *pos, uint32_t cap, uint32_t v, char pad) {
    uint32_t tens = (v / 10u) % 10u;
    uint32_t ones = v % 10u;
    if (tens == 0u && pad != '0') {
        if (pad != '\0') pf_str_ch(dst, pos, cap, pad);
    } else {
        pf_str_ch(dst, pos, cap, (char)('0' + tens));
    }
    pf_str_ch(dst, pos, cap, (char)('0' + ones));
}

/* Native Panasonic DC-S5 V2.90 Photo Style enum (0x08CC1864) -> clean display label.
 * Verified 1:1 against 03_program 0x0708B90C menu table & MakerNote 0x067A3B28 (PR #75). */
static inline const char *pf_photo_style_name(uint8_t ps) {
    switch (ps) {
    case 0x00u: return "STANDARD";
    case 0x01u: return "VIVID";
    case 0x02u: return "NATURAL";
    case 0x03u: return "MONOCHROME";
    case 0x04u: return "L.MONOCHROME";
    case 0x05u: return "LANDSCAPE";
    case 0x06u: return "PORTRAIT";
    case 0x07u: return "CINELIKE D";
    case 0x08u: return "CINELIKE V";
    case 0x09u: return "LIKE709";
    case 0x0Au:
    case 0x0Bu: return "V-LOG";
    case 0x0Cu: return "LIKE2100 HLG";
    case 0x0Du: return "L.MONOCHROME D";
    case 0x0Eu: return "FLAT";
    case 0x0Fu: return "CINELIKE D2";
    case 0x10u: return "CINELIKE V2";
    case 0x1Cu: return "L.CLASSIC NEO";
    case 0x1Du: return "L.MONOCHROME S";
    default:
        if (ps >= 0x11u && ps <= 0x1Bu) return "HLG PHOTO";
        if (ps >= 0x1Eu && ps <= 0x27u) return "MY PHOTO STYLE";
        return "LUMIX COLOR";
    }
}

/* Compute exact proportional border layout & center-alignment shift */
static inline void pf_compute_layout(uint32_t w, uint32_t h, int32_t style, int32_t orient,
                                     PfLayout *lo) {
    uint32_t lw = (orient == PF_ORIENT_LAND) ? w : h;
    uint32_t lh = (orient == PF_ORIENT_LAND) ? h : w;
    uint32_t short_s = (lw < lh) ? lw : lh;
    uint32_t long_s  = (lw > lh) ? lw : lh;
    lo->lw    = lw;
    lo->lh    = lh;
    lo->top   = 0u;
    lo->bot   = 0u;
    lo->left  = 0u;
    lo->right = 0u;

    switch (style) {
    case PF_STYLE_MODERN: {
        /* semi-utils white bottom bar: 12% on landscape, slightly leaner 9.5% on tall portrait */
        uint32_t pm = (lh > lw) ? 95u : 120u;
        lo->bot = pf_round_even((lh * pm) / 1000u);
        if (lo->bot < 48u) lo->bot = 48u;
        break;
    }
    case PF_STYLE_POLAROID: {
        /* Centered minimalist archival white mat:
         * Balanced near-uniform bezel (13.1% short-axis, 9.8% long-axis -> ~59% inner area,
         * 168x188px on 1920x1280) with 1:1 optical center alignment (shift == 0)! */
        uint32_t m_s = pf_round_even((short_s * 131u) / 1000u);
        uint32_t m_l = pf_round_even((long_s  *  98u) / 1000u);
        if (m_s < 32u) m_s = 32u;
        if (m_l < 32u) m_l = 32u;
        if (lw >= lh) {
            lo->left = lo->right = m_l;
            lo->top  = lo->bot   = m_s;
        } else {
            lo->left = lo->right = m_s;
            lo->top  = lo->bot   = m_l;
        }
        break;
    }
    case PF_STYLE_INSTANT: {
        /* Classic asymmetric Polaroid 600 / Instax Wide & Mini proportions + 画心 upward shift:
         *   Landscape (Instax Wide feel) : slim top (7.2% H) & sides (7.5% W), heavy chin (22.2% H)
         *   Portrait  (Polaroid 600/Mini): uniform slim top/left/right (7.5% W), iconic chin (22.1% H) */
        if (lw >= lh) {
            lo->left  = pf_round_even((lw *  75u) / 1000u);
            lo->right = lo->left;
            lo->top   = pf_round_even((lh *  72u) / 1000u);
            lo->bot   = pf_round_even((lh * 222u) / 1000u);
        } else {
            uint32_t rim = pf_round_even((lw * 75u) / 1000u);
            lo->left  = rim;
            lo->right = rim;
            lo->top   = rim;
            lo->bot   = pf_round_even((lh * 221u) / 1000u);
        }
        if (lo->left  < 24u) lo->left  = 24u;
        if (lo->right < 24u) lo->right = 24u;
        if (lo->top   < 24u) lo->top   = 24u;
        if (lo->bot   < 64u) lo->bot   = 64u;
        break;
    }
    case PF_STYLE_FILM: {
        /* Classic 35mm film rebate: scale off short_s so sprockets keep authentic proportions in portrait too */
        uint32_t side = pf_round_even((lw * 22u) / 1000u);
        uint32_t tb   = pf_round_even((short_s * 96u) / 1000u);
        if (side < 8u)  side = 8u;
        if (tb   < 36u) tb   = 36u;
        lo->left  = side;
        lo->right = side;
        lo->top   = tb;
        lo->bot   = tb;
        break;
    }
    default:
        break;
    }

    if (lo->left + lo->right + 64u >= lw) { lo->left = 0u; lo->right = 0u; }
    if (lo->top  + lo->bot   + 64u >= lh) { lo->top  = 0u; lo->bot   = 0u; }

    lo->in_w  = lw - lo->left - lo->right;
    lo->in_h  = lh - lo->top  - lo->bot;
    lo->shift = (lo->bot > lo->top) ? (((lo->bot - lo->top) / 2u) & ~1u) : 0u;
}

/* Map logical (lx, ly) -> physical (px, py) according to manual orientation */
static inline void pf_orient_to_phys(const PfFrame *fr, uint32_t lx, uint32_t ly,
                                     uint32_t *out_px, uint32_t *out_py) {
    if (fr->orient == PF_ORIENT_PORT_R) {
        *out_px = ly;
        *out_py = fr->h - 1u - lx;
    } else if (fr->orient == PF_ORIENT_PORT_L) {
        *out_px = fr->w - 1u - ly;
        *out_py = lx;
    } else {
        *out_px = lx;
        *out_py = ly;
    }
}

/* Blend a single physical pixel in YCbCr (alpha in 0..255).
 * Chroma is updated on even px (and even py for NV12) for zero color bleed. */
static inline void pf_blend_phys_px(const PfFrame *fr, uint32_t px, uint32_t py,
                                    uint8_t ty, int8_t tcb, int8_t tcr, uint32_t alpha) {
    if (px >= fr->w || py >= fr->h || alpha == 0u)
        return;
    uint8_t *yp = fr->y_base + py * fr->ys + px;
    if (alpha >= 255u) {
        *yp = ty;
    } else {
        int32_t y0 = (int32_t)*yp;
        *yp = (uint8_t)(y0 + (((int32_t)ty - y0) * (int32_t)alpha + 128) / 255);
    }

    uint32_t cx = px & ~1u;
    uint32_t cy = fr->is_nv16 ? py : (py >> 1);
    int8_t  *cp = fr->c_base + cy * fr->cs + cx;
    if (alpha >= 255u) {
        cp[0] = tcb;
        cp[1] = tcr;
    } else {
        /* Half-weight chroma blend per pixel in 2-pixel pair prevents overshooting */
        int32_t ca = (int32_t)(fr->is_nv16 ? ((alpha + 1u) >> 1) : ((alpha + 2u) >> 2));
        int32_t cb0 = (int32_t)cp[0];
        int32_t cr0 = (int32_t)cp[1];
        cp[0] = pf_clamp_s8(cb0 + (((int32_t)tcb - cb0) * ca + 128) / 255);
        cp[1] = pf_clamp_s8(cr0 + (((int32_t)tcr - cr0) * ca + 128) / 255);
    }
}

static inline void pf_blend_log_px(const PfFrame *fr, uint32_t lx, uint32_t ly,
                                   uint8_t ty, int8_t tcb, int8_t tcr, uint32_t alpha) {
    uint32_t px, py;
    pf_orient_to_phys(fr, lx, ly, &px, &py);
    pf_blend_phys_px(fr, px, py, ty, tcb, tcr, alpha);
}

/* Fast physical rectangle fill (optionally with subtle +-grain_amp paper/film grain) */
static inline void pf_fill_phys_rect(const PfFrame *fr, uint32_t x0, uint32_t y0,
                                     uint32_t x1, uint32_t y1,
                                     uint8_t ty, int8_t tcb, int8_t tcr,
                                     int32_t grain_amp, uint32_t seed) {
    if (x0 >= x1 || y0 >= y1) return;
    if (x1 > fr->w) x1 = fr->w;
    if (y1 > fr->h) y1 = fr->h;
    uint32_t cx0 = x0 & ~1u;
    uint32_t cx1 = (x1 + 1u) & ~1u;
    if (cx1 > fr->w) cx1 = fr->w & ~1u;

    for (uint32_t y = y0; y < y1; ++y) {
        uint8_t *yr = fr->y_base + y * fr->ys;
        if (grain_amp == 0) {
            uint32_t x = x0;
#if PF_HAS_NEON
            uint8x16_t vy = vdupq_n_u8(ty);
            for (; x + 16u <= x1; x += 16u)
                vst1q_u8(yr + x, vy);
#endif
            for (; x < x1; ++x)
                yr[x] = ty;
        } else {
            uint32_t st = pf_hash_xy(x0, y, seed);
            for (uint32_t x = x0; x < x1; ++x) {
                st = st * 1664525u + 1013904223u;
                int32_t d = (int32_t)((st >> 24) % (uint32_t)(grain_amp * 2 + 1)) - grain_amp;
                yr[x] = pf_clamp_u8((int32_t)ty + d);
            }
        }
        if (fr->is_nv16 || (y & 1u) == 0u) {
            uint32_t cy = fr->is_nv16 ? y : (y >> 1);
            int8_t  *cr = fr->c_base + cy * fr->cs;
            uint32_t x  = cx0;
#if PF_HAS_NEON
            int8x8x2_t vc_pair;
            vc_pair.val[0] = vdup_n_s8(tcb);
            vc_pair.val[1] = vdup_n_s8(tcr);
            for (; x + 16u <= cx1; x += 16u)
                vst2_s8(cr + x, vc_pair);
#endif
            for (; x < cx1; x += 2u) {
                cr[x]      = tcb;
                cr[x + 1u] = tcr;
            }
        }
    }
}

/* Fill logical rectangle (automatically maps to physical rect for all 3 orientations) */
static inline void pf_fill_log_rect(const PfFrame *fr, uint32_t lx0, uint32_t ly0,
                                    uint32_t lx1, uint32_t ly1,
                                    uint8_t ty, int8_t tcb, int8_t tcr,
                                    int32_t grain_amp, uint32_t seed) {
    if (lx0 >= lx1 || ly0 >= ly1) return;
    if (fr->orient == PF_ORIENT_LAND) {
        pf_fill_phys_rect(fr, lx0, ly0, lx1, ly1, ty, tcb, tcr, grain_amp, seed);
    } else if (fr->orient == PF_ORIENT_PORT_R) {
        /* px = ly, py = H - 1 - lx */
        uint32_t py0 = (lx1 < fr->h) ? (fr->h - lx1) : 0u;
        uint32_t py1 = (lx0 < fr->h) ? (fr->h - lx0) : 0u;
        pf_fill_phys_rect(fr, ly0, py0, ly1, py1, ty, tcb, tcr, grain_amp, seed);
    } else {
        /* px = W - 1 - ly, py = lx */
        uint32_t px0 = (ly1 < fr->w) ? (fr->w - ly1) : 0u;
        uint32_t px1 = (ly0 < fr->w) ? (fr->w - ly0) : 0u;
        pf_fill_phys_rect(fr, px0, lx0, px1, lx1, ty, tcb, tcr, grain_amp, seed);
    }
}

/* ----------------------------------------------------------------------------
 * Step 1: Zero-Copy In-Place Center-Alignment Shift (Column-Strip / Row-Strip)
 * ---------------------------------------------------------------------------- */

/* Landscape vertical shift UP by `shift` rows on column strip [col0, col1) (even aligned).
 * Safe for 3-core SMP parallelism when column strips are 64B-aligned and disjoint! */
static inline void pf_shift_land_col_strip(const PfFrame *fr, const PfLayout *lo,
                                           uint32_t col0, uint32_t col1) {
    uint32_t shift = lo->shift;
    if (shift == 0u || col0 >= col1)
        return;
    uint32_t y_start = lo->top;
    uint32_t y_end   = fr->h - lo->bot;
    uint32_t span    = col1 - col0;

    for (uint32_t y = y_start; y < y_end; ++y) {
        uint8_t *dst_y = fr->y_base + y * fr->ys + col0;
        const uint8_t *src_y = fr->y_base + (y + shift) * fr->ys + col0;
        uint32_t x = 0u;
#if PF_HAS_NEON
        for (; x + 32u <= span; x += 32u) {
            uint8x16_t a = vld1q_u8(src_y + x);
            uint8x16_t b = vld1q_u8(src_y + x + 16u);
            vst1q_u8(dst_y + x, a);
            vst1q_u8(dst_y + x + 16u, b);
        }
#endif
        for (; x < span; ++x)
            dst_y[x] = src_y[x];

        if (fr->is_nv16) {
            int8_t *dst_c = fr->c_base + y * fr->cs + col0;
            const int8_t *src_c = fr->c_base + (y + shift) * fr->cs + col0;
            x = 0u;
#if PF_HAS_NEON
            for (; x + 32u <= span; x += 32u) {
                int8x16_t a = vld1q_s8(src_c + x);
                int8x16_t b = vld1q_s8(src_c + x + 16u);
                vst1q_s8(dst_c + x, a);
                vst1q_s8(dst_c + x + 16u, b);
            }
#endif
            for (; x < span; ++x)
                dst_c[x] = src_c[x];
        } else if ((y & 1u) == 0u) {
            uint32_t cy = y >> 1;
            uint32_t scy = (y + shift) >> 1;
            int8_t *dst_c = fr->c_base + cy * fr->cs + col0;
            const int8_t *src_c = fr->c_base + scy * fr->cs + col0;
            for (x = 0u; x < span; ++x)
                dst_c[x] = src_c[x];
        }
    }
}

/* Portrait horizontal shift on physical row strip [row0, row1), NEON 32B accelerated.
 *   PORT_R: shift LEFT  (dst[x] <- src[x + shift], x ascending; safe for 32B chunks when shift >= 32)
 *   PORT_L: shift RIGHT (dst[x] <- src[x - shift], x descending; safe for 32B chunks when shift >= 32) */
static PF_NOINLINE void pf_shift_port_row_strip(const PfFrame *fr, const PfLayout *lo,
                                                uint32_t row0, uint32_t row1) {
    uint32_t shift = lo->shift;
    if (shift == 0u || row0 >= row1)
        return;

    if (fr->orient == PF_ORIENT_PORT_R) {
        uint32_t x0 = lo->top;
        uint32_t x1 = fr->w - lo->bot;
        for (uint32_t y = row0; y < row1; ++y) {
            uint8_t *yr = fr->y_base + y * fr->ys;
            uint32_t x = x0;
#if PF_HAS_NEON
            if (shift >= 32u) {
                for (; x + 32u <= x1; x += 32u) {
                    uint8x16_t v0 = vld1q_u8(yr + x + shift);
                    uint8x16_t v1 = vld1q_u8(yr + x + shift + 16u);
                    vst1q_u8(yr + x,       v0);
                    vst1q_u8(yr + x + 16u, v1);
                }
            }
#endif
            for (; x < x1; ++x)
                yr[x] = yr[x + shift];
            if (fr->is_nv16 || (y & 1u) == 0u) {
                int8_t *cr = fr->c_base + (fr->is_nv16 ? y : (y >> 1)) * fr->cs;
                uint32_t cx = x0;
#if PF_HAS_NEON
                if (shift >= 32u) {
                    for (; cx + 32u <= x1; cx += 32u) {
                        int8x16_t v0 = vld1q_s8(cr + cx + shift);
                        int8x16_t v1 = vld1q_s8(cr + cx + shift + 16u);
                        vst1q_s8(cr + cx,       v0);
                        vst1q_s8(cr + cx + 16u, v1);
                    }
                }
#endif
                for (; cx < x1; cx += 2u) {
                    cr[cx]      = cr[cx + shift];
                    cr[cx + 1u] = cr[cx + shift + 1u];
                }
            }
        }
    } else if (fr->orient == PF_ORIENT_PORT_L) {
        uint32_t x0 = lo->bot;
        uint32_t x1 = fr->w - lo->top;
        for (uint32_t y = row0; y < row1; ++y) {
            uint8_t *yr = fr->y_base + y * fr->ys;
            uint32_t x = x1;
#if PF_HAS_NEON
            if (shift >= 32u) {
                while (x >= x0 + 32u) {
                    x -= 32u;
                    uint8x16_t v1 = vld1q_u8(yr + x + 16u - shift);
                    uint8x16_t v0 = vld1q_u8(yr + x - shift);
                    vst1q_u8(yr + x + 16u, v1);
                    vst1q_u8(yr + x,       v0);
                }
            }
#endif
            for (; x > x0; --x)
                yr[x - 1u] = yr[x - 1u - shift];
            if (fr->is_nv16 || (y & 1u) == 0u) {
                int8_t *cr = fr->c_base + (fr->is_nv16 ? y : (y >> 1)) * fr->cs;
                uint32_t cx = x1;
#if PF_HAS_NEON
                if (shift >= 32u) {
                    while (cx >= x0 + 32u) {
                        cx -= 32u;
                        int8x16_t v1 = vld1q_s8(cr + cx + 16u - shift);
                        int8x16_t v0 = vld1q_s8(cr + cx - shift);
                        vst1q_s8(cr + cx + 16u, v1);
                        vst1q_s8(cr + cx,       v0);
                    }
                }
#endif
                for (; cx > x0; cx -= 2u) {
                    cr[cx - 2u] = cr[cx - 2u - shift];
                    cr[cx - 1u] = cr[cx - 1u - shift];
                }
            }
        }
    }
}

/* ----------------------------------------------------------------------------
 * Step 2: Compact 4-Bit Anti-Aliased Bilinear Text & LUMIX Wordmark Renderer
 * ---------------------------------------------------------------------------- */

static inline uint32_t pf_sample_4bit_bilinear(const uint8_t *buf, uint32_t bw, uint32_t bh,
                                               uint32_t row_bytes, uint32_t sx_q8, uint32_t sy_q8) {
    uint32_t ix = sx_q8 >> 8;
    uint32_t iy = sy_q8 >> 8;
    uint32_t fx = sx_q8 & 0xFFu;
    uint32_t fy = sy_q8 & 0xFFu;
    if (ix >= bw || iy >= bh) return 0u;
    uint32_t ix1 = (ix + 1u < bw) ? (ix + 1u) : ix;
    uint32_t iy1 = (iy + 1u < bh) ? (iy + 1u) : iy;

    const uint8_t *r0 = buf + iy  * row_bytes;
    const uint8_t *r1 = buf + iy1 * row_bytes;
    uint32_t p00 = (r0[ix  >> 1] >> ((ix  & 1u) << 2)) & 0x0Fu;
    uint32_t p10 = (r0[ix1 >> 1] >> ((ix1 & 1u) << 2)) & 0x0Fu;
    uint32_t p01 = (r1[ix  >> 1] >> ((ix  & 1u) << 2)) & 0x0Fu;
    uint32_t p11 = (r1[ix1 >> 1] >> ((ix1 & 1u) << 2)) & 0x0Fu;

    uint32_t top = p00 * (256u - fx) + p10 * fx;
    uint32_t bot = p01 * (256u - fx) + p11 * fx;
    uint32_t val = (top * (256u - fy) + bot * fy + 32768u) >> 16; /* 0..15 */
    return val * 17u; /* 0..255 */
}

/* Draw scaled 4-bit bitmap mask at logical (lx0, ly0) with target height `dst_h` */
static inline void pf_draw_mask_4bit(const PfFrame *fr, const uint8_t *buf,
                                     uint32_t bw, uint32_t bh,
                                     uint32_t lx0, uint32_t ly0,
                                     uint32_t dst_w, uint32_t dst_h,
                                     uint8_t ty, int8_t tcb, int8_t tcr, uint32_t opacity_255) {
    if (bw == 0u || bh == 0u || dst_w == 0u || dst_h == 0u || opacity_255 == 0u)
        return;
    uint32_t row_bytes = (bw + 1u) >> 1;
    uint32_t step_x_q8 = (bw << 8) / dst_w;
    uint32_t step_y_q8 = (bh << 8) / dst_h;

    for (uint32_t dy = 0u; dy < dst_h; ++dy) {
        uint32_t sy_q8 = dy * step_y_q8 + (step_y_q8 >> 1);
        if (sy_q8 >= (bh << 8)) sy_q8 = (bh << 8) - 1u;
        uint32_t sx_q8 = step_x_q8 >> 1;
        for (uint32_t dx = 0u; dx < dst_w; ++dx) {
            uint32_t a = pf_sample_4bit_bilinear(buf, bw, bh, row_bytes, sx_q8, sy_q8);
            sx_q8 += step_x_q8;
            if (a > 4u) {
                uint32_t eff = (a * opacity_255 + 127u) / 255u;
                pf_blend_log_px(fr, lx0 + dx, ly0 + dy, ty, tcb, tcr, eff);
            }
        }
    }
}

static inline uint32_t pf_measure_text(const char *s, int bold, uint32_t target_h) {
    const PfGlyph *tbl = bold ? PF_GLYPHS_BOLD : PF_GLYPHS_REG;
    uint32_t base_h    = bold ? PF_FONT_BOLD_H : PF_FONT_REG_H;
    uint32_t adv_sum   = 0u;
    for (uint32_t i = 0u; s && s[i] != '\0'; ++i) {
        uint8_t c = (uint8_t)s[i];
        if (c < PF_ASCII_LO || c > PF_ASCII_HI) c = (uint8_t)' ';
        adv_sum += tbl[c - PF_ASCII_LO].adv;
    }
    return (adv_sum * target_h + base_h / 2u) / base_h;
}

static inline void pf_draw_text(const PfFrame *fr, const char *s, int bold,
                                uint32_t lx0, uint32_t ly0, uint32_t target_h,
                                uint8_t ty, int8_t tcb, int8_t tcr, uint32_t opacity_255) {
    if (!s || target_h < 6u || opacity_255 == 0u) return;
    const PfGlyph *tbl  = bold ? PF_GLYPHS_BOLD : PF_GLYPHS_REG;
    const uint8_t *blob = bold ? PF_BLOB_BOLD   : PF_BLOB_REG;
    uint32_t base_h     = bold ? PF_FONT_BOLD_H : PF_FONT_REG_H;
    uint32_t pen_src    = 0u;

    for (uint32_t i = 0u; s[i] != '\0'; ++i) {
        uint8_t c = (uint8_t)s[i];
        if (c < PF_ASCII_LO || c > PF_ASCII_HI) c = (uint8_t)' ';
        const PfGlyph *g = &tbl[c - PF_ASCII_LO];
        if (g->w > 0u && g->h > 0u) {
            int32_t gx = (int32_t)lx0 + (((int32_t)pen_src + (int32_t)g->xoff) * (int32_t)target_h) / (int32_t)base_h;
            int32_t gy = (int32_t)ly0 + ((int32_t)g->yoff * (int32_t)target_h) / (int32_t)base_h;
            uint32_t gw = ((uint32_t)g->w * target_h + base_h / 2u) / base_h;
            uint32_t gh = ((uint32_t)g->h * target_h + base_h / 2u) / base_h;
            if (gw < 1u) gw = 1u;
            if (gh < 1u) gh = 1u;
            if (gx >= 0 && gy >= 0) {
                pf_draw_mask_4bit(fr, blob + g->off, g->w, g->h,
                                  (uint32_t)gx, (uint32_t)gy, gw, gh,
                                  ty, tcb, tcr, opacity_255);
            }
        }
        pen_src += g->adv;
    }
}

/* ----------------------------------------------------------------------------
 * Step 3: Vintage Film Surface Dust, Micro-Fibers & Aging Vignette
 * ---------------------------------------------------------------------------- */

static PF_NOINLINE void pf_apply_dust_and_aging(const PfFrame *fr, const PfLayout *lo,
                                                int32_t dust_lvl, uint32_t seed) {
    if (dust_lvl <= 0) return;
    if (dust_lvl > 3) dust_lvl = 3;

    uint32_t x0 = lo->left;
    uint32_t y0 = lo->top;
    uint32_t iw = lo->in_w;
    uint32_t ih = lo->in_h;
    uint32_t short_s = (iw < ih) ? iw : ih;
    uint32_t st = seed ^ 0xA531C729u;

    /* 1. Gentle analog edge/corner aging vignette (darkens outer rim softly without harsh ring) */
    uint32_t vig_band = (short_s * 12u) / 100u; /* 12% soft edge falloff */
    uint32_t vig_max  = (uint32_t)(dust_lvl * 14 + 10); /* 24 / 38 / 52 out of 255 */
    if (vig_band > 4u) {
        /* Top & bottom soft darkening strips (only touch outer bands -> super fast!) */
        for (uint32_t dy = 0u; dy < vig_band && dy < ih / 2u; ++dy) {
            uint32_t t = vig_band - dy;
            uint32_t a = (vig_max * t * t) / (vig_band * vig_band);
            if (a < 2u) continue;
            for (uint32_t dx = 0u; dx < iw; ++dx) {
                pf_blend_log_px(fr, x0 + dx, y0 + dy,            16u, -2, 2, a);
                pf_blend_log_px(fr, x0 + dx, y0 + ih - 1u - dy,  16u, -2, 2, a);
            }
        }
        for (uint32_t dx = 0u; dx < vig_band && dx < iw / 2u; ++dx) {
            uint32_t t = vig_band - dx;
            uint32_t a = (vig_max * t * t) / (vig_band * vig_band);
            if (a < 2u) continue;
            for (uint32_t dy = vig_band; dy + vig_band < ih; ++dy) {
                pf_blend_log_px(fr, x0 + dx,            y0 + dy, 16u, -2, 2, a);
                pf_blend_log_px(fr, x0 + iw - 1u - dx,  y0 + dy, 16u, -2, 2, a);
            }
        }
    }

    /* 2. Organic scanned-film dust specks (elliptical, soft-edged, mostly light negative dust + subtle dark specks) */
    static const uint32_t SPECK_CNT[4] = { 0u, 32u, 64u, 110u };
    uint32_t n_specks = SPECK_CNT[dust_lvl];
    for (uint32_t i = 0u; i < n_specks; ++i) {
        uint32_t rx_u = pf_xorshift32(&st) % iw;
        uint32_t ry_u = pf_xorshift32(&st) % ih;
        uint32_t r_px = 1u + ((pf_xorshift32(&st) % ((short_s / 550u) + 2u)));
        if (r_px > 9u) r_px = 9u;
        uint32_t r_py = 1u + ((pf_xorshift32(&st) % ((r_px * 3u) / 2u + 1u)));
        int is_bright = ((pf_xorshift32(&st) & 3u) != 0u); /* 75% warm-white dust, 25% dark speck */
        uint8_t  sy   = is_bright ? 236u : 28u;
        int8_t   scb  = is_bright ? -2 : 0;
        int8_t   scr  = is_bright ? 2  : 0;
        uint32_t op   = 55u + (pf_xorshift32(&st) % 115u);

        int32_t irx = (int32_t)r_px;
        int32_t iry = (int32_t)r_py;
        int32_t rr2 = irx * irx * iry * iry;
        if (rr2 < 1) rr2 = 1;
        for (int32_t dy = -iry; dy <= iry; ++dy) {
            int32_t ly = (int32_t)(y0 + ry_u) + dy;
            if (ly < (int32_t)y0 || ly >= (int32_t)(y0 + ih)) continue;
            for (int32_t dx = -irx; dx <= irx; ++dx) {
                int32_t lx = (int32_t)(x0 + rx_u) + dx;
                if (lx < (int32_t)x0 || lx >= (int32_t)(x0 + iw)) continue;
                int32_t d = dx * dx * iry * iry + dy * dy * irx * irx;
                if (d >= rr2) continue;
                uint32_t a = (op * (uint32_t)(rr2 - d)) / (uint32_t)rr2;
                pf_blend_log_px(fr, (uint32_t)lx, (uint32_t)ly, sy, scb, scr, a);
            }
        }
    }

    /* 3. Delicate short curved micro-fibers (biased toward outer margins so center subject stays clean) */
    static const uint32_t FIBER_CNT[4] = { 0u, 3u, 6u, 11u };
    uint32_t n_fibers = FIBER_CNT[dust_lvl];
    for (uint32_t i = 0u; i < n_fibers; ++i) {
        uint32_t fx = pf_xorshift32(&st) % iw;
        uint32_t fy = pf_xorshift32(&st) % ih;
        /* Push fibers out of the central 45% subject zone */
        if (fx > (iw * 28u) / 100u && fx < (iw * 72u) / 100u &&
            fy > (ih * 28u) / 100u && fy < (ih * 72u) / 100u) {
            fx = (i & 1u) ? (fx % ((iw * 24u) / 100u + 1u))
                          : (iw - 1u - (fx % ((iw * 24u) / 100u + 1u)));
        }
        uint32_t len = (short_s * (8u + (pf_xorshift32(&st) % 14u))) / 1000u;
        if (len < 8u) len = 8u;
        if (len > 140u) len = 140u;
        int32_t vx = (int32_t)(pf_xorshift32(&st) % 513u) - 256;
        int32_t vy = (int32_t)(pf_xorshift32(&st) % 513u) - 256;
        if (vx == 0 && vy == 0) vx = 256;
        int32_t cur_x = (int32_t)(x0 + fx) << 8;
        int32_t cur_y = (int32_t)(y0 + fy) << 8;
        uint32_t op   = 70u + (pf_xorshift32(&st) % 75u);
        uint32_t thick = (short_s >= 2400u) ? 2u : 1u;

        for (uint32_t step = 0u; step < len; ++step) {
            int32_t px = cur_x >> 8;
            int32_t py = cur_y >> 8;
            if (px >= (int32_t)x0 && px < (int32_t)(x0 + iw) &&
                py >= (int32_t)y0 && py < (int32_t)(y0 + ih)) {
                uint32_t fade = (step < 4u) ? (op * (step + 1u) / 5u)
                              : ((len - step < 4u) ? (op * (len - step) / 4u) : op);
                pf_blend_log_px(fr, (uint32_t)px, (uint32_t)py, 232u, -2, 2, fade);
                if (thick > 1u && px + 1 < (int32_t)(x0 + iw))
                    pf_blend_log_px(fr, (uint32_t)(px + 1), (uint32_t)py, 232u, -2, 2, fade >> 1);
            }
            /* Gentle smooth curvature */
            vx += ((int32_t)(pf_xorshift32(&st) % 65u) - 32);
            vy += ((int32_t)(pf_xorshift32(&st) % 65u) - 32);
            if (vx > 280) vx = 280;
            if (vx < -280) vx = -280;
            if (vy > 280) vy = 280;
            if (vy < -280) vy = -280;
            cur_x += vx;
            cur_y += vy;
        }
    }

    /* 4. Ultra-faint analog film transport micro-scratch (1..2 faint vertical lines at Medium/Heavy) */
    if (dust_lvl >= 2) {
        uint32_t n_scr = (dust_lvl >= 3) ? 2u : 1u;
        for (uint32_t s = 0u; s < n_scr; ++s) {
            uint32_t sx = x0 + ((iw * (12u + (pf_xorshift32(&st) % 76u))) / 100u);
            uint32_t sy0 = y0 + (pf_xorshift32(&st) % (ih / 3u + 1u));
            uint32_t sy1 = sy0 + (ih / 3u) + (pf_xorshift32(&st) % (ih / 3u + 1u));
            if (sy1 > y0 + ih) sy1 = y0 + ih;
            uint32_t sop = (dust_lvl >= 3) ? 34u : 22u;
            for (uint32_t y = sy0; y < sy1; ++y) {
                pf_blend_log_px(fr, sx, y, 224u, -1, 1, sop);
                if (short_s >= 2400u && sx + 1u < x0 + iw)
                    pf_blend_log_px(fr, sx + 1u, y, 224u, -1, 1, sop >> 1);
            }
        }
    }
}

/* ----------------------------------------------------------------------------
 * Step 4: Style Renderers (Modern White Bar / Polaroid / Vintage 35mm Film)
 * ---------------------------------------------------------------------------- */

static inline void pf_format_exposure_line(const S5PhotoExposure *exp, char *out, uint32_t cap) {
    uint32_t pos = 0u;
    if (cap == 0u) return;
    out[0] = '\0';
    if (!exp) return;

    if ((exp->valid_mask & S5_PHOTO_EXP_VALID_FOCAL) && exp->focal_mm > 0u) {
        pf_str_u32(out, &pos, cap, exp->focal_mm);
        pf_str_append(out, &pos, cap, "mm");
    }
    if ((exp->valid_mask & S5_PHOTO_EXP_VALID_AV) && exp->fnum_x10 > 0u) {
        if (pos > 0u) pf_str_append(out, &pos, cap, "  ");
        pf_str_append(out, &pos, cap, "f/");
        pf_str_u32(out, &pos, cap, exp->fnum_x10 / 10u);
        uint32_t frac = exp->fnum_x10 % 10u;
        if (frac != 0u || exp->fnum_x10 < 100u) {
            pf_str_ch(out, &pos, cap, '.');
            pf_str_u32(out, &pos, cap, frac);
        }
    }
    if ((exp->valid_mask & S5_PHOTO_EXP_VALID_TV) && exp->shutter_den > 0u) {
        if (pos > 0u) pf_str_append(out, &pos, cap, "  ");
        if (exp->shutter_num == 1u && exp->shutter_den > 1u) {
            pf_str_append(out, &pos, cap, "1/");
            pf_str_u32(out, &pos, cap, exp->shutter_den);
            pf_str_ch(out, &pos, cap, 's');
        } else if (exp->shutter_den == 10u) {
            pf_str_u32(out, &pos, cap, exp->shutter_num / 10u);
            uint32_t f = exp->shutter_num % 10u;
            if (f != 0u) {
                pf_str_ch(out, &pos, cap, '.');
                pf_str_u32(out, &pos, cap, f);
            }
            pf_str_ch(out, &pos, cap, 's');
        } else {
            pf_str_u32(out, &pos, cap, exp->shutter_num);
            pf_str_ch(out, &pos, cap, '/');
            pf_str_u32(out, &pos, cap, exp->shutter_den);
            pf_str_ch(out, &pos, cap, 's');
        }
    }
    if ((exp->valid_mask & S5_PHOTO_EXP_VALID_ISO) && exp->iso > 0u) {
        if (pos > 0u) pf_str_append(out, &pos, cap, "  ");
        pf_str_append(out, &pos, cap, "ISO ");
        pf_str_u32(out, &pos, cap, exp->iso);
    }
}

static inline void pf_format_filter_and_time(const S5PhotoExposure *exp, const char *color_note,
                                             int show_filter, char *out, uint32_t cap) {
    uint32_t pos = 0u;
    if (cap == 0u) return;
    out[0] = '\0';

    if (show_filter) {
        if (color_note && color_note[0] != '\0') {
            /* Strip redundant " | TimeStamp" suffix if an older plugin emitted it */
            for (uint32_t i = 0u; color_note[i] != '\0' && pos + 1u < cap && i < 28u; ++i) {
                if (color_note[i] == ' ' && color_note[i + 1u] == '|' && color_note[i + 2u] == ' ')
                    break;
                out[pos++] = color_note[i];
            }
            out[pos] = '\0';
        } else if (exp) {
            pf_str_append(out, &pos, cap, pf_photo_style_name(exp->photo_style));
        }
    }

    if (exp && (exp->valid_mask & S5_PHOTO_EXP_VALID_CLOCK)) {
        if (pos > 0u) pf_str_append(out, &pos, cap, "  |  ");
        pf_str_u32(out, &pos, cap, exp->year);
        pf_str_ch(out, &pos, cap, '.');
        pf_str_pad2(out, &pos, cap, exp->month, '0');
        pf_str_ch(out, &pos, cap, '.');
        pf_str_pad2(out, &pos, cap, exp->day, '0');
        pf_str_ch(out, &pos, cap, ' ');
        pf_str_pad2(out, &pos, cap, exp->hour, '0');
        pf_str_ch(out, &pos, cap, ':');
        pf_str_pad2(out, &pos, cap, exp->min, '0');
    }
}

/* Style 1 (Modern White Bottom Bar — semi-utils layout with LUMIX wordmark + Av/Tv/ISO + Filter + Time) */
static PF_NOINLINE void pf_render_modern(const PfFrame *fr, const PfLayout *lo,
                                         const S5PhotoExposure *exp, const char *color_note,
                                         int show_filter) {
    uint32_t bar_y = lo->lh - lo->bot;
    uint32_t bar_h = lo->bot;
    uint32_t lw    = lo->lw;

    /* 1. Crisp gallery-white bottom bar + subtle 2px hairline top separator */
    pf_fill_log_rect(fr, 0u, bar_y, lw, lo->lh, 252u, 0, 0, 0, 0u);
    uint32_t sep_h = (bar_h >= 240u) ? 2u : 1u;
    pf_fill_log_rect(fr, 0u, bar_y, lw, bar_y + sep_h, 226u, 0, 0, 0, 0u);

    /* 2. Left Brand Block: LUMIX wordmark + DC-S5 subtitle (classic semi-utils proportions;
     *    cap logo height relative to lw so tall portrait bars stay balanced with right metadata) */
    uint32_t pad_x   = (lw * 42u) / 1000u;
    uint32_t logo_h  = (bar_h * 27u) / 100u;
    uint32_t max_lh  = (lw * 36u) / 1000u;
    if (max_lh >= 14u && logo_h > max_lh) logo_h = max_lh;
    if (logo_h < 14u) logo_h = 14u;
    uint32_t logo_w  = (logo_h * PF_LOGO_LUMIX_W + PF_LOGO_LUMIX_H / 2u) / PF_LOGO_LUMIX_H;
    uint32_t sub_h   = (logo_h * 63u) / 100u;
    if (sub_h < 10u) sub_h = 10u;
    uint32_t l_gap   = (bar_h * 9u) / 100u;
    uint32_t l_tot_h = logo_h + l_gap + sub_h;
    uint32_t logo_y  = bar_y + (bar_h > l_tot_h ? (bar_h - l_tot_h) / 2u : 0u);

    pf_draw_mask_4bit(fr, PF_LOGO_LUMIX_4BIT, PF_LOGO_LUMIX_W, PF_LOGO_LUMIX_H,
                      pad_x, logo_y, logo_w, logo_h, 20u, 0, 0, 255u);
    pf_draw_text(fr, "DC-S5", 0, pad_x, logo_y + logo_h + l_gap, sub_h, 128u, 0, 0, 255u);

    /* 3. Right Metadata Block (semi-utils 2-line stack + hugging vertical hairline divider) */
    char top_line[64];
    char bot_line[64];
    pf_format_exposure_line(exp, top_line, (uint32_t)sizeof(top_line));
    pf_format_filter_and_time(exp, color_note, show_filter, bot_line, (uint32_t)sizeof(bot_line));

    /* Graceful fallback if AE metadata isn't populated (e.g. unseeded frame) */
    if (top_line[0] == '\0') {
        if (show_filter && color_note && color_note[0] != '\0') {
            uint32_t p = 0u;
            pf_str_append(top_line, &p, (uint32_t)sizeof(top_line), color_note);
            pf_format_filter_and_time(exp, 0, 0, bot_line, (uint32_t)sizeof(bot_line));
        } else {
            uint32_t p = 0u;
            pf_str_append(top_line, &p, (uint32_t)sizeof(top_line),
                          exp ? pf_photo_style_name(exp->photo_style) : "LUMIX DC-S5");
            pf_format_filter_and_time(exp, 0, 0, bot_line, (uint32_t)sizeof(bot_line));
        }
    }

    uint32_t top_h = (bar_h * 24u) / 100u;
    uint32_t bot_h = (bar_h * 18u) / 100u;
    if (top_h < 12u) top_h = 12u;
    if (bot_h < 10u) bot_h = 10u;

    uint32_t top_w = pf_measure_text(top_line, 1, top_h);
    uint32_t bot_w = pf_measure_text(bot_line, 0, bot_h);
    uint32_t max_rw = (top_w > bot_w) ? top_w : bot_w;
    /* Clamp right text gracefully on narrow portrait bars */
    uint32_t max_allow = (lw > pad_x * 2u + logo_w + pad_x) ? (lw - pad_x * 3u - logo_w) : (lw / 2u);
    if (max_rw > max_allow && max_rw > 0u) {
        top_h = (top_h * max_allow) / max_rw;
        bot_h = (bot_h * max_allow) / max_rw;
        if (top_h < 10u) top_h = 10u;
        if (bot_h < 8u)  bot_h = 8u;
        top_w  = pf_measure_text(top_line, 1, top_h);
        bot_w  = pf_measure_text(bot_line, 0, bot_h);
        max_rw = (top_w > bot_w) ? top_w : bot_w;
    }

    uint32_t r_gap   = (bar_h * 10u) / 100u;
    uint32_t r_tot_h = (bot_line[0] != '\0') ? (top_h + r_gap + bot_h) : top_h;
    uint32_t top_y   = bar_y + (bar_h > r_tot_h ? (bar_h - r_tot_h) / 2u : 0u);
    uint32_t block_x = (lw > pad_x + max_rw) ? (lw - pad_x - max_rw) : (lw / 2u);

    pf_draw_text(fr, top_line, 1, block_x, top_y, top_h, 24u, 0, 0, 255u);
    if (bot_line[0] != '\0')
        pf_draw_text(fr, bot_line, 0, block_x, top_y + top_h + r_gap, bot_h, 122u, 0, 0, 255u);

    /* Thin vertical silver hairline divider hugging left of metadata block */
    uint32_t div_gap = (lw * 20u) / 1000u;
    if (block_x > pad_x + logo_w + div_gap + 8u) {
        uint32_t div_x = block_x - div_gap;
        uint32_t div_w = (bar_h >= 240u) ? 4u : 2u;
        uint32_t div_h = (bar_h * 46u) / 100u;
        uint32_t div_y = bar_y + (bar_h - div_h) / 2u;
        pf_fill_log_rect(fr, div_x, div_y, div_x + div_w, div_y + div_h, 206u, 0, 0, 0, 0u);
    }
}

/* Exact integer square root for smooth sub-pixel anti-aliased rounded-corner & shadow SDF */
static inline uint32_t pf_isqrt32(uint32_t n) {
    uint32_t x = n;
    uint32_t c = 0u;
    uint32_t d = 1u << 30;
    while (d > x) d >>= 2;
    while (d != 0u) {
        if (x >= c + d) {
            x -= c + d;
            c = (c >> 1) + d;
        } else {
            c >>= 1;
        }
        d >>= 2;
    }
    return c;
}

/* Smooth cubic shadow attenuation (d_q8 in [0 .. sh_r*256]): returns drop/alpha [0..max_drop] */
static inline uint32_t pf_shadow_drop(uint32_t d_q8, uint32_t sh_r_q8, uint32_t max_drop) {
    if (d_q8 >= sh_r_q8 || sh_r_q8 == 0u) return 0u;
    uint32_t u = ((sh_r_q8 - d_q8) * 255u) / sh_r_q8; /* 255 at edge -> 0 at sh_r */
    uint32_t u2 = (u * u) >> 8;
    uint32_t u3 = (u2 * u) >> 8;
    /* Blend quadratic + cubic for silky natural Gaussian-like ambient drop shadow */
    uint32_t w = (u2 + u3 * 2u) / 3u;
    return (max_drop * w + 128u) >> 8;
}

/* Exact pixel-center Inigo Quilez 2D rounded-box SDF in Q8 pixels:
 *   > 0 strictly inside rounded window, < 0 outside in paper mat, 0 on exact boundary.
 *   Uses 2x pixel-center coordinates (2*x + 1, 2*y + 1) -> exact C1 continuity at tangents!
 *   Also optionally outputs the exact analytical 2D pixel-square AA half-width `out_hw_q8`
 *   (128 = 0.50px on straight edges, smoothly expanding to 181 = 0.707px at 45° corners!). */
static inline int32_t pf_rrect_sdf_q8(int32_t lx, int32_t ly,
                                      int32_t mid_x2, int32_t mid_y2,
                                      int32_t bx2, int32_t by2, uint32_t r,
                                      int32_t *out_hw_q8) {
    int32_t px2 = (lx << 1) + 1;
    int32_t py2 = (ly << 1) + 1;
    int32_t dx2 = px2 - mid_x2; if (dx2 < 0) dx2 = -dx2;
    int32_t dy2 = py2 - mid_y2; if (dy2 < 0) dy2 = -dy2;
    int32_t qx2 = dx2 - bx2;
    int32_t qy2 = dy2 - by2;

    int32_t outside_q8;
    int32_t hw = 128;
    if (qx2 > 0 && qy2 > 0) {
        uint32_t ux = (uint32_t)qx2;
        uint32_t uy = (uint32_t)qy2;
        uint32_t s2 = ux * ux + uy * uy;
        uint32_t d_q8 = (s2 <= 262143u) ? pf_isqrt32(s2 << 14) : (pf_isqrt32(s2 << 8) << 3);
        outside_q8 = (int32_t)d_q8;
        if (out_hw_q8 && d_q8 > 0u) {
            hw = (int32_t)(((ux + uy) * 16384u) / d_q8);
            if (hw < 128) hw = 128;
            if (hw > 184) hw = 184;
        }
    } else {
        int32_t m = (qx2 > qy2) ? qx2 : qy2;
        outside_q8 = m * 128;
    }
    if (out_hw_q8) *out_hw_q8 = hw;
    return ((int32_t)r << 8) - outside_q8;
}

/* Smoothstep outer coverage [0..255] from exact Q8 SDF and pixel-footprint half-width */
static inline uint32_t pf_sdf_out_alpha(int32_t sdf_q8, int32_t hw_q8) {
    if (sdf_q8 <= -hw_q8) return 255u;
    if (sdf_q8 >=  hw_q8) return 0u;
    uint32_t t = (uint32_t)((hw_q8 - sdf_q8) * 255) / (uint32_t)(hw_q8 * 2);
    return (t * t * (765u - 2u * t) + 32512u) / 65025u;
}

/* Authentic warm archival Polaroid cotton paper luma at logical (lx, ly):
 *   - Warm ivory base (Y~247, Cb=-2, Cr=+1 -> RGB #F8F7F4, never harsh clinical digital white)
 *   - Whisper-soft top-left -> bottom-right natural sheet illumination (250 -> 243) in Q4
 *   - 2-octave organic cotton paper tooth (+-1.5 luma fine stipple + soft fiber, zero banding)
 *   Deterministic per (lx, ly) so outer strips, bevel lip, corners & shadows match seamlessly! */
static inline uint8_t pf_polaroid_paper_y(uint32_t lx, uint32_t ly,
                                          uint32_t inv_lw_q16, uint32_t inv_lh_q16) {
    int32_t base_q4 = (250 << 4) - (int32_t)(((lx * inv_lw_q16) >> 16) + ((ly * inv_lh_q16) >> 16));
    uint32_t h1 = (lx * 374761393u + ly * 668265263u) ^ 0x5BF03635u;
    h1 = (h1 ^ (h1 >> 13)) * 1274126177u;
    uint32_t h2 = ((lx >> 1) * 374761393u + (ly >> 1) * 668265263u) ^ 0x27D4EB2Fu;
    h2 = (h2 ^ (h2 >> 13)) * 1274126177u;
    int32_t g1 = (int32_t)((h1 >> 27) & 31u) - 15; /* fine paper tooth [-15..+16] Q4 */
    int32_t g2 = (int32_t)((h2 >> 28) & 15u) - 7;  /* soft cotton fiber [-7..+8] Q4 */
    return pf_clamp_u8((base_q4 + g1 + g2 + 8) >> 4);
}

/* Fast warm archival Polaroid paper fill over logical rect [lx0, lx1) x [ly0, ly1) */
static PF_NOINLINE void pf_fill_polaroid_paper_rect(const PfFrame *fr, const PfLayout *lo,
                                                    uint32_t lx0, uint32_t ly0,
                                                    uint32_t lx1, uint32_t ly1,
                                                    uint32_t inv_lw_q16, uint32_t inv_lh_q16) {
    const int8_t PAPER_CB = -2;
    const int8_t PAPER_CR =  1;
    if (lx0 >= lx1 || ly0 >= ly1) return;
    if (lx1 > lo->lw) lx1 = lo->lw;
    if (ly1 > lo->lh) ly1 = lo->lh;

    /* Fill chroma plane at full NEON speed first */
    uint32_t px0, py0, px1, py1;
    if (fr->orient == PF_ORIENT_LAND) {
        px0 = lx0; px1 = lx1; py0 = ly0; py1 = ly1;
    } else if (fr->orient == PF_ORIENT_PORT_R) {
        px0 = ly0; px1 = ly1;
        py0 = (lx1 < fr->h) ? (fr->h - lx1) : 0u;
        py1 = (lx0 < fr->h) ? (fr->h - lx0) : 0u;
    } else {
        px0 = (ly1 < fr->w) ? (fr->w - ly1) : 0u;
        px1 = (ly0 < fr->w) ? (fr->w - ly0) : 0u;
        py0 = lx0; py1 = lx1;
    }
    if (px1 > fr->w) px1 = fr->w;
    if (py1 > fr->h) py1 = fr->h;
    uint32_t cx0 = px0 & ~1u;
    uint32_t cx1 = (px1 + 1u) & ~1u;
    if (cx1 > fr->w) cx1 = fr->w & ~1u;
    for (uint32_t py = py0; py < py1; ++py) {
        if (fr->is_nv16 || (py & 1u) == 0u) {
            uint32_t cy = fr->is_nv16 ? py : (py >> 1);
            int8_t *cr = fr->c_base + cy * fr->cs;
            uint32_t x = cx0;
#if PF_HAS_NEON
            int8x8x2_t vc_pair;
            vc_pair.val[0] = vdup_n_s8(PAPER_CB);
            vc_pair.val[1] = vdup_n_s8(PAPER_CR);
            for (; x + 16u <= cx1; x += 16u)
                vst2_s8(cr + x, vc_pair);
#endif
            for (; x < cx1; x += 2u) {
                cr[x]      = PAPER_CB;
                cr[x + 1u] = PAPER_CR;
            }
        }
    }

    /* Fill luma plane with warm archival cotton paper texture (division-free!) */
    if (fr->orient == PF_ORIENT_LAND) {
        for (uint32_t ly = ly0; ly < ly1; ++ly) {
            uint8_t *yr = fr->y_base + ly * fr->ys;
            int32_t row_base_q4 = (250 << 4) - (int32_t)((ly * inv_lh_q16) >> 16);
            uint32_t hy1 = ly * 668265263u;
            uint32_t hy2 = (ly >> 1) * 668265263u;
            for (uint32_t lx = lx0; lx < lx1; ++lx) {
                int32_t bq4 = row_base_q4 - (int32_t)((lx * inv_lw_q16) >> 16);
                uint32_t h1 = (lx * 374761393u + hy1) ^ 0x5BF03635u;
                h1 = (h1 ^ (h1 >> 13)) * 1274126177u;
                uint32_t h2 = ((lx >> 1) * 374761393u + hy2) ^ 0x27D4EB2Fu;
                h2 = (h2 ^ (h2 >> 13)) * 1274126177u;
                int32_t g = (int32_t)((h1 >> 27) & 31u) + (int32_t)((h2 >> 28) & 15u) - 22;
                yr[lx] = pf_clamp_u8((bq4 + g + 8) >> 4);
            }
        }
    } else {
        /* Contiguous physical-row walk for Portrait 90°/270° (cache-friendly!) */
        for (uint32_t py = py0; py < py1; ++py) {
            uint8_t *yr = fr->y_base + py * fr->ys;
            uint32_t lx = (fr->orient == PF_ORIENT_PORT_R) ? (fr->h - 1u - py) : py;
            int32_t col_base_q4 = (250 << 4) - (int32_t)((lx * inv_lw_q16) >> 16);
            uint32_t hx1 = lx * 374761393u;
            uint32_t hx2 = (lx >> 1) * 374761393u;
            for (uint32_t px = px0; px < px1; ++px) {
                uint32_t ly = (fr->orient == PF_ORIENT_PORT_R) ? px : (fr->w - 1u - px);
                int32_t bq4 = col_base_q4 - (int32_t)((ly * inv_lh_q16) >> 16);
                uint32_t h1 = (hx1 + ly * 668265263u) ^ 0x5BF03635u;
                h1 = (h1 ^ (h1 >> 13)) * 1274126177u;
                uint32_t h2 = (hx2 + (ly >> 1) * 668265263u) ^ 0x27D4EB2Fu;
                h2 = (h2 ^ (h2 >> 13)) * 1274126177u;
                int32_t g = (int32_t)((h1 >> 27) & 31u) + (int32_t)((h2 >> 28) & 15u) - 22;
                yr[px] = pf_clamp_u8((bq4 + g + 8) >> 4);
            }
        }
    }
}

/* Unified dual-layer continuous SDF inset shadow alpha [0..255]:
 * Used identically on all 4 straight edges AND all 4 corner patches -> mathematically ZERO seams! */
static inline uint32_t pf_inset_shadow_alpha(int32_t sdf0, int32_t sdir,
                                             uint32_t sh_ao_q8, uint32_t sh_cast_q8,
                                             uint32_t a_ao, uint32_t a_cast) {
    uint32_t a1 = (sdf0 < (int32_t)sh_ao_q8)
                      ? pf_shadow_drop((sdf0 > 0) ? (uint32_t)sdf0 : 0u, sh_ao_q8, a_ao)
                      : 0u;
    uint32_t a2 = (sdir < (int32_t)sh_cast_q8)
                      ? pf_shadow_drop((sdir > 0) ? (uint32_t)sdir : 0u, sh_cast_q8, a_cast)
                      : 0u;
    return a1 + ((a2 * (255u - a1)) >> 8);
}

/* Style 2 (Centered Minimalist Textless Polaroid / Gallery Mat):
 *   - Warm archival cotton paper base (Y~247, Cb=-2, Cr=+1 -> #F8F7F4) with whisper-soft
 *     natural sheet illumination and 2-octave organic cotton paper tooth.
 *   - Exact pixel-center Q8 rounded-box SDF with analytical 2D pixel-square smoothstep AA
 *     (zero stairstepping, zero tangent clipping, zero corner seams!).
 *   - Selectable shadow mode:
 *       PF_SHADOW_INSET  (0, default): Physical Polaroid recessed die-cut mat — crisp
 *         bottom/right bevel catch-light lip + unified continuous dual-layer SDF inset shadow
 *         (tight recessed contact AO + soft top-left overhead cast shadow).
 *       PF_SHADOW_OUTSET (1)         : Floating photo card casting soft outward drop shadow.
 *       PF_SHADOW_NONE   (2)         : Pure flat archival cotton mat with smooth rounded window. */
static PF_NOINLINE void pf_render_polaroid_minimal(const PfFrame *fr, const PfLayout *lo,
                                                   int32_t shadow_mode) {
    const int8_t PAPER_CB = -2;
    const int8_t PAPER_CR =  1;
    uint32_t ix0 = lo->left, iy0 = lo->top;
    uint32_t ix1 = lo->lw - lo->right, iy1 = lo->lh - lo->bot;
    uint32_t short_s = (lo->lw < lo->lh) ? lo->lw : lo->lh;
    uint32_t inv_lw_q16 = (lo->lw > 0u) ? ((48u << 16) / lo->lw) : 0u;
    uint32_t inv_lh_q16 = (lo->lh > 0u) ? ((64u << 16) / lo->lh) : 0u;

    /* 1. Fill generous warm archival cotton paper mat */
    pf_fill_polaroid_paper_rect(fr, lo, 0u,  0u,  lo->lw, iy0,    inv_lw_q16, inv_lh_q16);
    pf_fill_polaroid_paper_rect(fr, lo, 0u,  iy1, lo->lw, lo->lh, inv_lw_q16, inv_lh_q16);
    pf_fill_polaroid_paper_rect(fr, lo, 0u,  iy0, ix0,    iy1,    inv_lw_q16, inv_lh_q16);
    pf_fill_polaroid_paper_rect(fr, lo, ix1, iy0, lo->lw, iy1,    inv_lw_q16, inv_lh_q16);

    /* Subtle rounded corner radius (~1.2% of short_s) */
    uint32_t r = (short_s * 12u) / 1000u;
    if (r < 8u)  r = 8u;
    if (r > 72u) r = 72u;
    if (r * 4u > lo->in_w) r = lo->in_w / 4u;
    if (r * 4u > lo->in_h) r = lo->in_h / 4u;

    int32_t mid_x2 = (int32_t)(ix0 + ix1);
    int32_t mid_y2 = (int32_t)(iy0 + iy1);
    int32_t bx2    = (int32_t)(ix1 - ix0) - (int32_t)(r * 2u);
    int32_t by2    = (int32_t)(iy1 - iy0) - (int32_t)(r * 2u);

    /* --- Mode A: Recessed Polaroid Die-Cut Mat (Default!) or Flat No-Shadow --- */
    if (shadow_mode != PF_SHADOW_OUTSET) {
        uint32_t sh_ao   = 0u;
        uint32_t sh_cast = 0u;
        uint32_t off_x   = 0u;
        uint32_t off_y   = 0u;
        uint32_t bevel_w = 0u;

        if (shadow_mode == PF_SHADOW_INSET) {
            sh_ao   = (short_s * 50u) / 10000u;
            if (sh_ao < 5u)  sh_ao = 5u;
            if (sh_ao > 22u) sh_ao = 22u;

            sh_cast = (short_s * 18u) / 1000u;
            if (sh_cast < 10u) sh_cast = 10u;
            if (sh_cast > 76u) sh_cast = 76u;

            off_y   = (short_s * 80u) / 10000u;
            if (off_y < 4u)  off_y = 4u;
            if (off_y > 32u) off_y = 32u;

            off_x   = (short_s * 40u) / 10000u;
            if (off_x < 2u)  off_x = 2u;
            if (off_x > 16u) off_x = 16u;

            bevel_w = (short_s * 22u) / 10000u;
            if (bevel_w < 2u) bevel_w = 2u;
            if (bevel_w > 9u) bevel_w = 9u;
            if (bevel_w + 2u > lo->top) bevel_w = (lo->top > 2u) ? (lo->top - 2u) : 0u;
        }

        const uint32_t A_AO   = 42u; /* Tight contact recess lip (~16% peak — defines edge even on white!) */
        const uint32_t A_CAST = 68u; /* Soft top-left overhead cast shadow (~27% peak) */
        uint32_t sh_ao_q8   = (sh_ao   > 0u) ? (sh_ao   << 8) : 1u;
        uint32_t sh_cast_q8 = (sh_cast > 0u) ? (sh_cast << 8) : 1u;
        uint32_t bev_q8     = (bevel_w > 0u) ? (bevel_w << 8) : 1u;

        /* Inner reach of inset shadow from each straight edge (covers full shifted SDF!) */
        uint32_t reach_in = sh_cast + off_y;
        if (reach_in < sh_ao) reach_in = sh_ao;
        if (reach_in * 3u > lo->in_w) reach_in = lo->in_w / 3u;
        if (reach_in * 3u > lo->in_h) reach_in = lo->in_h / 3u;

        uint32_t cbox = r + reach_in;
        if (cbox * 2u > lo->in_w) cbox = lo->in_w / 2u;
        if (cbox * 2u > lo->in_h) cbox = lo->in_h / 2u;

        uint32_t sx0 = ix0 + cbox;
        uint32_t sx1 = (ix1 > cbox) ? (ix1 - cbox) : sx0;
        uint32_t sy0 = iy0 + cbox;
        uint32_t sy1 = (iy1 > cbox) ? (iy1 - cbox) : sy0;

        /* 2A. Straight interior dual-layer inset shadow bands (100% identical formula to corners!) */
        if (shadow_mode == PF_SHADOW_INSET) {
            if (sx1 > sx0) {
                /* Top edge: sdir = sdf0 - off_y */
                for (uint32_t k = 0u; k < reach_in; ++k) {
                    int32_t s0 = (int32_t)((k << 8) + 128u);
                    uint32_t a = pf_inset_shadow_alpha(s0, s0 - (int32_t)(off_y << 8),
                                                       sh_ao_q8, sh_cast_q8, A_AO, A_CAST);
                    if (a == 0u) break;
                    for (uint32_t x = sx0; x < sx1; ++x)
                        pf_blend_log_px(fr, x, iy0 + k, 0u, 0, 0, a);
                }
                /* Bottom edge: sdir = sdf0 + off_y (matches shifted cutout SDF identically!) */
                for (uint32_t k = 0u; k < reach_in; ++k) {
                    int32_t s0 = (int32_t)((k << 8) + 128u);
                    uint32_t a = pf_inset_shadow_alpha(s0, s0 + (int32_t)(off_y << 8),
                                                       sh_ao_q8, sh_cast_q8, A_AO, A_CAST);
                    if (a == 0u) break;
                    for (uint32_t x = sx0; x < sx1; ++x)
                        pf_blend_log_px(fr, x, iy1 - 1u - k, 0u, 0, 0, a);
                }
                /* Outer die-cut paper bevel lip: top crease (-8), bottom catch-light (+10) */
                for (uint32_t k = 0u; k < bevel_w; ++k) {
                    uint32_t d_q8 = (k << 8) + 128u;
                    int32_t dt = -(int32_t)pf_shadow_drop(d_q8, bev_q8, 8u);
                    int32_t db =  (int32_t)pf_shadow_drop(d_q8, bev_q8, 10u);
                    if (dt != 0) {
                        uint32_t ty_row = iy0 - 1u - k;
                        for (uint32_t x = sx0; x < sx1; ++x) {
                            uint8_t py = pf_clamp_u8((int32_t)pf_polaroid_paper_y(x, ty_row, inv_lw_q16, inv_lh_q16) + dt);
                            pf_blend_log_px(fr, x, ty_row, py, PAPER_CB, PAPER_CR, 255u);
                        }
                    }
                    if (db != 0) {
                        uint32_t by_row = iy1 + k;
                        for (uint32_t x = sx0; x < sx1; ++x) {
                            uint8_t py = pf_clamp_u8((int32_t)pf_polaroid_paper_y(x, by_row, inv_lw_q16, inv_lh_q16) + db);
                            pf_blend_log_px(fr, x, by_row, py, PAPER_CB, PAPER_CR, 255u);
                        }
                    }
                }
            }
            if (sy1 > sy0) {
                /* Left edge: sdir = sdf0 - off_x */
                for (uint32_t k = 0u; k < reach_in; ++k) {
                    int32_t s0 = (int32_t)((k << 8) + 128u);
                    uint32_t a = pf_inset_shadow_alpha(s0, s0 - (int32_t)(off_x << 8),
                                                       sh_ao_q8, sh_cast_q8, A_AO, A_CAST);
                    if (a == 0u) break;
                    for (uint32_t y = sy0; y < sy1; ++y)
                        pf_blend_log_px(fr, ix0 + k, y, 0u, 0, 0, a);
                }
                /* Right edge: sdir = sdf0 + off_x (matches shifted cutout SDF identically!) */
                for (uint32_t k = 0u; k < reach_in; ++k) {
                    int32_t s0 = (int32_t)((k << 8) + 128u);
                    uint32_t a = pf_inset_shadow_alpha(s0, s0 + (int32_t)(off_x << 8),
                                                       sh_ao_q8, sh_cast_q8, A_AO, A_CAST);
                    if (a == 0u) break;
                    for (uint32_t y = sy0; y < sy1; ++y)
                        pf_blend_log_px(fr, ix1 - 1u - k, y, 0u, 0, 0, a);
                }
                /* Outer die-cut paper bevel lip on left (-5 crease) & right (+7 catch-light) */
                for (uint32_t k = 0u; k < bevel_w; ++k) {
                    uint32_t d_q8 = (k << 8) + 128u;
                    int32_t dl = -(int32_t)pf_shadow_drop(d_q8, bev_q8, 5u);
                    int32_t dr =  (int32_t)pf_shadow_drop(d_q8, bev_q8, 7u);
                    if (dl != 0) {
                        uint32_t lx_col = ix0 - 1u - k;
                        for (uint32_t y = sy0; y < sy1; ++y) {
                            uint8_t py = pf_clamp_u8((int32_t)pf_polaroid_paper_y(lx_col, y, inv_lw_q16, inv_lh_q16) + dl);
                            pf_blend_log_px(fr, lx_col, y, py, PAPER_CB, PAPER_CR, 255u);
                        }
                    }
                    if (dr != 0) {
                        uint32_t rx_col = ix1 + k;
                        for (uint32_t y = sy0; y < sy1; ++y) {
                            uint8_t py = pf_clamp_u8((int32_t)pf_polaroid_paper_y(rx_col, y, inv_lw_q16, inv_lh_q16) + dr);
                            pf_blend_log_px(fr, rx_col, y, py, PAPER_CB, PAPER_CR, 255u);
                        }
                    }
                }
            }
        }

        /* 3A. 4 unified Q8-SDF corner patches: razor-smooth AA cutout + 100% seamless inset shadow + bevel! */
        for (int corner = 0; corner < 4; ++corner) {
            int is_right = corner & 1;
            int is_bot   = (corner >> 1) & 1;

            uint32_t bx0 = is_right ? (ix1 - cbox) : ((ix0 > bevel_w) ? (ix0 - bevel_w) : 0u);
            uint32_t bx1 = is_right ? ((ix1 + bevel_w < lo->lw) ? (ix1 + bevel_w) : lo->lw) : (ix0 + cbox);
            uint32_t by0 = is_bot   ? (iy1 - cbox) : ((iy0 > bevel_w) ? (iy0 - bevel_w) : 0u);
            uint32_t by1 = is_bot   ? ((iy1 + bevel_w < lo->lh) ? (iy1 + bevel_w) : lo->lh) : (iy0 + cbox);

            int32_t ccx2 = is_right ? (int32_t)((ix1 - r) << 1) : (int32_t)((ix0 + r) << 1);
            int32_t ccy2 = is_bot   ? (int32_t)((iy1 - r) << 1) : (int32_t)((iy0 + r) << 1);

            for (uint32_t y = by0; y < by1; ++y) {
                for (uint32_t x = bx0; x < bx1; ++x) {
                    int32_t hw_q8 = 128;
                    int32_t sdf0 = pf_rrect_sdf_q8((int32_t)x, (int32_t)y, mid_x2, mid_y2, bx2, by2, r, &hw_q8);
                    uint32_t out_a = pf_sdf_out_alpha(sdf0, hw_q8);

                    /* Compute paper color (with smooth die-cut bevel highlight/crease near outer rim) */
                    uint8_t paper_y = 0u;
                    if (out_a > 0u) {
                        int32_t py = (int32_t)pf_polaroid_paper_y(x, y, inv_lw_q16, inv_lh_q16);
                        if (bevel_w > 0u && sdf0 < 0) {
                            uint32_t dout_q8 = (uint32_t)(-sdf0);
                            if (dout_q8 < bev_q8) {
                                int32_t vx = ((int32_t)x * 2 + 1) - ccx2;
                                int32_t vy = ((int32_t)y * 2 + 1) - ccy2;
                                if (!is_right && vx > 0) vx = 0;
                                if ( is_right && vx < 0) vx = 0;
                                if (!is_bot   && vy > 0) vy = 0;
                                if ( is_bot   && vy < 0) vy = 0;
                                int32_t ax = (vx < 0) ? -vx : vx;
                                int32_t ay = (vy < 0) ? -vy : vy;
                                int32_t den = ax + ay;
                                int32_t peak = 0;
                                if (den > 0) {
                                    int32_t px_b = is_right ? 7 : -5;
                                    int32_t py_b = is_bot   ? 10 : -8;
                                    peak = (px_b * ax + py_b * ay) / den;
                                }
                                if (peak > 0)
                                    py += (int32_t)pf_shadow_drop(dout_q8, bev_q8, (uint32_t)peak);
                                else if (peak < 0)
                                    py -= (int32_t)pf_shadow_drop(dout_q8, bev_q8, (uint32_t)(-peak));
                            }
                        }
                        paper_y = pf_clamp_u8(py);
                    }

                    if (out_a == 255u) {
                        if ((x >= ix0 && x < ix1 && y >= iy0 && y < iy1) || (bevel_w > 0u && sdf0 > -(int32_t)bev_q8))
                            pf_blend_log_px(fr, x, y, paper_y, PAPER_CB, PAPER_CR, 255u);
                        continue;
                    }

                    /* Single unified continuous dual-layer SDF inset shadow (ZERO seam possible!) */
                    if (shadow_mode == PF_SHADOW_INSET) {
                        int32_t sdir = pf_rrect_sdf_q8((int32_t)x - (int32_t)off_x,
                                                       (int32_t)y - (int32_t)off_y,
                                                       mid_x2, mid_y2, bx2, by2, r, 0);
                        uint32_t sh_a = pf_inset_shadow_alpha(sdf0, sdir, sh_ao_q8, sh_cast_q8, A_AO, A_CAST);
                        if (sh_a > 0u)
                            pf_blend_log_px(fr, x, y, 0u, 0, 0, sh_a);
                    }

                    /* Anti-aliased rounded paper cutout over shadowed photo */
                    if (out_a > 0u)
                        pf_blend_log_px(fr, x, y, paper_y, PAPER_CB, PAPER_CR, out_a);
                }
            }
        }
        return;
    }

    /* --- Mode B: Floating Outward Drop Shadow (PF_SHADOW_OUTSET) --- */
    uint32_t sh_r  = (short_s * 24u) / 1000u;
    uint32_t sh_dy = (short_s * 6u)  / 1000u;
    if (sh_r  < 12u) sh_r  = 12u;
    if (sh_r  > 112u) sh_r = 112u;
    if (sh_dy < 2u)  sh_dy = 2u;
    if (sh_dy > 28u) sh_dy = 28u;
    if (sh_r + sh_dy + 4u > lo->bot) sh_r = (lo->bot > sh_dy + 4u) ? (lo->bot - sh_dy - 4u) : 8u;

    const uint32_t MAX_DROP = 44u; /* Subtle refined ambient elevation over warm cotton paper */
    const uint32_t sh_r_q8  = sh_r << 8;

    /* 2B. Fast 1D shadow bands along the 4 straight spans (preserving warm paper texture!) */
    uint32_t sx0 = ix0 + r;
    uint32_t sx1 = (ix1 > r) ? (ix1 - r) : sx0;
    uint32_t sy0 = iy0 + r + sh_dy;
    uint32_t sy1 = (iy1 > r) ? (iy1 - r) : sy0;

    if (sx1 > sx0) {
        for (uint32_t k = 0u; k < sh_r && k < iy0; ++k) {
            uint32_t d = k + sh_dy;
            if (d >= sh_r) break;
            uint32_t drop = pf_shadow_drop((d << 8) + 128u, sh_r_q8, MAX_DROP);
            if (drop == 0u) break;
            uint32_t y_row = iy0 - 1u - k;
            for (uint32_t x = sx0; x < sx1; ++x) {
                uint8_t py = pf_clamp_u8((int32_t)pf_polaroid_paper_y(x, y_row, inv_lw_q16, inv_lh_q16) - (int32_t)drop);
                pf_blend_log_px(fr, x, y_row, py, PAPER_CB, PAPER_CR, 255u);
            }
        }
        for (uint32_t k = 0u; k < sh_r + sh_dy && iy1 + k < lo->lh; ++k) {
            uint32_t d = (k > sh_dy) ? (k - sh_dy) : 0u;
            uint32_t drop = pf_shadow_drop((d << 8) + 128u, sh_r_q8, MAX_DROP);
            if (drop == 0u) break;
            uint32_t y_row = iy1 + k;
            for (uint32_t x = sx0; x < sx1; ++x) {
                uint8_t py = pf_clamp_u8((int32_t)pf_polaroid_paper_y(x, y_row, inv_lw_q16, inv_lh_q16) - (int32_t)drop);
                pf_blend_log_px(fr, x, y_row, py, PAPER_CB, PAPER_CR, 255u);
            }
        }
    }
    if (sy1 > sy0) {
        for (uint32_t k = 0u; k < sh_r; ++k) {
            uint32_t drop = pf_shadow_drop((k << 8) + 128u, sh_r_q8, MAX_DROP);
            if (drop == 0u) break;
            if (ix0 > k) {
                uint32_t lx_col = ix0 - 1u - k;
                for (uint32_t y = sy0; y < sy1; ++y) {
                    uint8_t py = pf_clamp_u8((int32_t)pf_polaroid_paper_y(lx_col, y, inv_lw_q16, inv_lh_q16) - (int32_t)drop);
                    pf_blend_log_px(fr, lx_col, y, py, PAPER_CB, PAPER_CR, 255u);
                }
            }
            if (ix1 + k < lo->lw) {
                uint32_t rx_col = ix1 + k;
                for (uint32_t y = sy0; y < sy1; ++y) {
                    uint8_t py = pf_clamp_u8((int32_t)pf_polaroid_paper_y(rx_col, y, inv_lw_q16, inv_lh_q16) - (int32_t)drop);
                    pf_blend_log_px(fr, rx_col, y, py, PAPER_CB, PAPER_CR, 255u);
                }
            }
        }
    }

    /* 3B. Exact Q8-SDF anti-aliased rounded photo corners + outward shadow wrap-around */
    const uint32_t pad_top = sh_r;
    const uint32_t pad_bot = sh_r + sh_dy;
    const uint32_t pad_lr  = sh_r;

    for (int corner = 0; corner < 4; ++corner) {
        int is_right = corner & 1;
        int is_bot   = (corner >> 1) & 1;

        uint32_t cx0 = is_right ? (ix1 - r) : ((ix0 > pad_lr) ? (ix0 - pad_lr) : 0u);
        uint32_t cx1 = is_right ? ((ix1 + pad_lr < lo->lw) ? (ix1 + pad_lr) : lo->lw) : (ix0 + r);
        uint32_t cy0 = is_bot   ? (iy1 - r) : ((iy0 > pad_top) ? (iy0 - pad_top) : 0u);
        uint32_t cy1 = is_bot   ? ((iy1 + pad_bot < lo->lh) ? (iy1 + pad_bot) : lo->lh) : (iy0 + r + sh_dy);

        for (uint32_t y = cy0; y < cy1; ++y) {
            for (uint32_t x = cx0; x < cx1; ++x) {
                int32_t hw_q8 = 128;
                int32_t sdf0  = pf_rrect_sdf_q8((int32_t)x, (int32_t)y, mid_x2, mid_y2, bx2, by2, r, &hw_q8);
                uint32_t out_a = pf_sdf_out_alpha(sdf0, hw_q8);
                if (out_a == 0u) continue;

                int32_t sdf_sh = pf_rrect_sdf_q8((int32_t)x, (int32_t)y - (int32_t)sh_dy,
                                                 mid_x2, mid_y2, bx2, by2, r, 0);
                uint32_t sd_q8 = (sdf_sh < 0) ? (uint32_t)(-sdf_sh) : 0u;
                uint32_t drop  = pf_shadow_drop(sd_q8, sh_r_q8, MAX_DROP);
                if (out_a == 255u && drop == 0u && !(x >= ix0 && x < ix1 && y >= iy0 && y < iy1))
                    continue;
                uint8_t bg_y = pf_clamp_u8((int32_t)pf_polaroid_paper_y(x, y, inv_lw_q16, inv_lh_q16) - (int32_t)drop);
                pf_blend_log_px(fr, x, y, bg_y, PAPER_CB, PAPER_CR, out_a);
            }
        }
    }
}

/* Helper: draw razor-smooth pixel-center Q8-SDF anti-aliased rounded rectangle (35mm sprockets) */
static inline void pf_draw_rrect_log(const PfFrame *fr, uint32_t x0, uint32_t y0,
                                     uint32_t w, uint32_t h, uint32_t r,
                                     uint8_t ty, int8_t tcb, int8_t tcr) {
    if (w < 4u || h < 4u) return;
    if (r * 2u > w) r = w / 2u;
    if (r * 2u > h) r = h / 2u;

    /* Fast interior solid fill */
    if (h > r * 2u)
        pf_fill_log_rect(fr, x0, y0 + r, x0 + w, y0 + h - r, ty, tcb, tcr, 0, 0u);
    if (w > r * 2u) {
        pf_fill_log_rect(fr, x0 + r, y0, x0 + w - r, y0 + r, ty, tcb, tcr, 0, 0u);
        pf_fill_log_rect(fr, x0 + r, y0 + h - r, x0 + w - r, y0 + h, ty, tcb, tcr, 0, 0u);
    }

    /* 4 exact pixel-center Q8-SDF anti-aliased rounded corners */
    int32_t mid_x2 = (int32_t)(x0 + x0 + w);
    int32_t mid_y2 = (int32_t)(y0 + y0 + h);
    int32_t bx2    = (int32_t)w - (int32_t)(r * 2u);
    int32_t by2    = (int32_t)h - (int32_t)(r * 2u);

    for (uint32_t dy = 0u; dy < r; ++dy) {
        for (uint32_t dx = 0u; dx < r; ++dx) {
            int32_t hw_q8 = 128;
            int32_t sdf = pf_rrect_sdf_q8((int32_t)(x0 + dx), (int32_t)(y0 + dy),
                                          mid_x2, mid_y2, bx2, by2, r, &hw_q8);
            uint32_t a = 255u - pf_sdf_out_alpha(sdf, hw_q8);
            if (a == 0u) continue;
            pf_blend_log_px(fr, x0 + dx,           y0 + dy,           ty, tcb, tcr, a);
            pf_blend_log_px(fr, x0 + w - 1u - dx,  y0 + dy,           ty, tcb, tcr, a);
            pf_blend_log_px(fr, x0 + dx,           y0 + h - 1u - dy,  ty, tcb, tcr, a);
            pf_blend_log_px(fr, x0 + w - 1u - dx,  y0 + h - 1u - dy,  ty, tcb, tcr, a);
        }
    }
}

/* Style 4 (Vintage 35mm Film Frame — matte black rebate + sprockets + amber edge markings + gate edge) */
static PF_NOINLINE void pf_render_film_border(const PfFrame *fr, const PfLayout *lo,
                                              const S5PhotoExposure *exp, uint32_t seed) {
    /* 1. Matte dark charcoal film rebates (Y=14, Cb=0, Cr=+1, +-2 analog base texture) */
    pf_fill_log_rect(fr, 0u, 0u, lo->lw, lo->top,                14u, 0, 1, 2, seed ^ 11u);
    pf_fill_log_rect(fr, 0u, lo->lh - lo->bot, lo->lw, lo->lh,   14u, 0, 1, 2, seed ^ 12u);
    pf_fill_log_rect(fr, 0u, lo->top, lo->left, lo->lh - lo->bot, 14u, 0, 1, 2, seed ^ 13u);
    pf_fill_log_rect(fr, lo->lw - lo->right, lo->top, lo->lw, lo->lh - lo->bot, 14u, 0, 1, 2, seed ^ 14u);

    /* 2. Authentic 35mm rounded sprocket holes along top and bottom rebates
     *    Scale sprocket geometry from lo->top (which already tracks short_s) so portrait sprockets stay near-square! */
    uint32_t sp_h     = (lo->top * 48u) / 100u;
    uint32_t sp_w     = (sp_h * 96u) / 100u;
    uint32_t sp_pitch = (sp_w * 255u) / 100u;
    if (sp_w < 8u)     sp_w = 8u;
    if (sp_pitch < sp_w + 8u) sp_pitch = sp_w + 8u;
    uint32_t sp_r     = sp_h / 5u;
    if (sp_r < 2u) sp_r = 2u;
    uint32_t sp_top_y = (lo->top - sp_h) * 42u / 100u;
    uint32_t sp_bot_y = (lo->lh - lo->bot) + (lo->bot - sp_h) * 58u / 100u;

    uint32_t count = (lo->lw > sp_w) ? ((lo->lw - sp_w) / sp_pitch + 1u) : 0u;
    uint32_t span  = (count > 0u) ? ((count - 1u) * sp_pitch + sp_w) : 0u;
    uint32_t start_x = (lo->lw > span) ? ((lo->lw - span) / 2u) : 0u;

    for (uint32_t i = 0u; i < count; ++i) {
        uint32_t sx = start_x + i * sp_pitch;
        pf_draw_rrect_log(fr, sx, sp_top_y, sp_w, sp_h, sp_r, 236u, -2, 1);
        pf_draw_rrect_log(fr, sx, sp_bot_y, sp_w, sp_h, sp_r, 236u, -2, 1);
    }

    /* 3. Subtle amber-orange 35mm edge markings (RGB ~ 225,148,58 -> Y=160, Cb=-55, Cr=+46) */
    uint32_t mark_h = (lo->top * 22u) / 100u;
    if (mark_h >= 10u) {
        uint32_t fnum = 24u;
        if (exp && (exp->valid_mask & S5_PHOTO_EXP_VALID_CLOCK))
            fnum = ((uint32_t)exp->day + (uint32_t)exp->min) % 36u + 1u;
        uint32_t iso_val = (exp && (exp->valid_mask & S5_PHOTO_EXP_VALID_ISO) && exp->iso > 0u) ? exp->iso : 400u;
        char top_mk[32], bot_mk[32];
        uint32_t p = 0u;
        pf_str_append(top_mk, &p, sizeof(top_mk), "LUMIX S5   ");
        pf_str_u32(top_mk, &p, sizeof(top_mk), iso_val);
        p = 0u;
        pf_str_u32(bot_mk, &p, sizeof(bot_mk), fnum);
        pf_str_ch(bot_mk, &p, sizeof(bot_mk), 'A');

        uint32_t top_my = sp_top_y + sp_h + (lo->top - (sp_top_y + sp_h) > mark_h
                          ? (lo->top - (sp_top_y + sp_h) - mark_h) / 2u : 0u);
        uint32_t bot_my = (lo->lh - lo->bot) + (sp_bot_y - (lo->lh - lo->bot) > mark_h
                          ? (sp_bot_y - (lo->lh - lo->bot) - mark_h) / 2u : 0u);
        uint32_t pad_m = (lo->lw * 6u) / 100u;
        uint32_t mx0 = pad_m;
        uint32_t mx1 = (lo->lw * 48u) / 100u;
        uint32_t film_w = pf_measure_text("35MM FILM", 1, mark_h);
        uint32_t mx2 = (lo->lw > pad_m + film_w) ? (lo->lw - pad_m - film_w) : (lo->lw / 2u);

        pf_draw_text(fr, top_mk, 1, mx0, top_my, mark_h, 162u, -54, 46, 175u);
        pf_draw_text(fr, bot_mk, 1, mx1, top_my, mark_h, 162u, -54, 46, 165u);
        pf_draw_text(fr, "35MM FILM", 1, mx2, bot_my, mark_h, 162u, -54, 46, 155u);
        pf_draw_text(fr, bot_mk, 1, mx0, bot_my, mark_h, 162u, -54, 46, 165u);
    }

    /* 4. Organic film-gate inner border feather + tiny rounded corners (eliminates harsh digital edge) */
    uint32_t ix0 = lo->left, iy0 = lo->top;
    uint32_t ix1 = lo->lw - lo->right, iy1 = lo->lh - lo->bot;
    uint32_t feath = (lo->lh >= 2000u) ? 4u : 2u;
    for (uint32_t k = 0u; k < feath; ++k) {
        uint32_t base_a = (180u * (feath - k)) / (feath + 1u);
        for (uint32_t x = ix0; x < ix1; ++x) {
            uint32_t jit = (pf_hash_xy(x >> 2, k, seed) & 31u);
            uint32_t a = (base_a > jit) ? (base_a - jit) : 0u;
            pf_blend_log_px(fr, x, iy0 + k,          14u, 0, 1, a);
            pf_blend_log_px(fr, x, iy1 - 1u - k,     14u, 0, 1, a);
        }
        for (uint32_t y = iy0; y < iy1; ++y) {
            uint32_t jit = (pf_hash_xy(k, y >> 2, seed ^ 7u) & 31u);
            uint32_t a = (base_a > jit) ? (base_a - jit) : 0u;
            pf_blend_log_px(fr, ix0 + k,          y, 14u, 0, 1, a);
            pf_blend_log_px(fr, ix1 - 1u - k,     y, 14u, 0, 1, a);
        }
    }
    /* Soft rounded inner film-gate corners */
    uint32_t cr = (lo->lh * 35u) / 10000u;
    if (cr < 4u) cr = 4u;
    if (cr > 20u) cr = 20u;
    int32_t icr = (int32_t)cr;
    int32_t cr2 = icr * icr;
    for (uint32_t dy = 0u; dy < cr; ++dy) {
        int32_t cy = icr - (int32_t)dy;
        for (uint32_t dx = 0u; dx < cr; ++dx) {
            int32_t cx = icr - (int32_t)dx;
            int32_t d2 = cx * cx + cy * cy;
            if (d2 <= cr2) continue;
            uint32_t a = (d2 >= cr2 + icr * 2) ? 255u : (uint32_t)(((d2 - cr2) * 255) / (icr * 2));
            pf_blend_log_px(fr, ix0 + dx,           iy0 + dy,           14u, 0, 1, a);
            pf_blend_log_px(fr, ix1 - 1u - dx,      iy0 + dy,           14u, 0, 1, a);
            pf_blend_log_px(fr, ix0 + dx,           iy1 - 1u - dy,      14u, 0, 1, a);
            pf_blend_log_px(fr, ix1 - 1u - dx,      iy1 - 1u - dy,      14u, 0, 1, a);
        }
    }
}

/* ----------------------------------------------------------------------------
 * Step 5: Migrated 35mm Quartz Red Date/Time Stamp (from lut17.c, Optical PSF + H-D Shoulder)
 * ---------------------------------------------------------------------------- */

typedef struct {
    int16_t gx0, gx1, gy0, gy1;
} PfStampSeg;

#define PF_STAMP_R_HALO   64u
#define PF_STAMP_TILE_W   256u

typedef struct {
    PfStampSeg segs[96];
    uint16_t   ec[2][PF_STAMP_TILE_W] __attribute__((aligned(16)));
    uint16_t   eh[2][PF_STAMP_TILE_W] __attribute__((aligned(16)));
} PfStampScratch;

static inline uint32_t pf_format_quartz_text(int32_t fmt, const S5PhotoExposure *exp,
                                             char *out, uint32_t cap) {
    uint32_t pos = 0u;
    if (cap == 0u) return 0u;
    out[0] = '\0';
    uint16_t yr  = (exp && (exp->valid_mask & S5_PHOTO_EXP_VALID_CLOCK)) ? exp->year  : 2026u;
    uint8_t  mon = (exp && (exp->valid_mask & S5_PHOTO_EXP_VALID_CLOCK)) ? exp->month : 1u;
    uint8_t  day = (exp && (exp->valid_mask & S5_PHOTO_EXP_VALID_CLOCK)) ? exp->day   : 19u;
    uint8_t  hr  = (exp && (exp->valid_mask & S5_PHOTO_EXP_VALID_CLOCK)) ? exp->hour  : 21u;
    uint8_t  mn  = (exp && (exp->valid_mask & S5_PHOTO_EXP_VALID_CLOCK)) ? exp->min   : 34u;
    uint32_t yy  = (uint32_t)(yr % 100u);

    switch (fmt) {
    case 1: /* '26  1 19 */
        pf_str_ch(out, &pos, cap, '\''); pf_str_pad2(out, &pos, cap, yy, '0');
        pf_str_ch(out, &pos, cap, ' ');  pf_str_pad2(out, &pos, cap, mon, ' ');
        pf_str_ch(out, &pos, cap, ' ');  pf_str_pad2(out, &pos, cap, day, ' ');
        break;
    case 2: /* 1 19 '26 */
        pf_str_pad2(out, &pos, cap, mon, '\0'); pf_str_ch(out, &pos, cap, ' ');
        pf_str_pad2(out, &pos, cap, day, ' ');  pf_str_ch(out, &pos, cap, ' ');
        pf_str_ch(out, &pos, cap, '\'');        pf_str_pad2(out, &pos, cap, yy, '0');
        break;
    case 3: /* 19 21:34 */
        pf_str_pad2(out, &pos, cap, day, ' '); pf_str_ch(out, &pos, cap, ' ');
        pf_str_pad2(out, &pos, cap, hr, '0');  pf_str_ch(out, &pos, cap, ':');
        pf_str_pad2(out, &pos, cap, mn, '0');
        break;
    case 4: /* '26 01 19 */
        pf_str_ch(out, &pos, cap, '\''); pf_str_pad2(out, &pos, cap, yy, '0');
        pf_str_ch(out, &pos, cap, ' ');  pf_str_pad2(out, &pos, cap, mon, '0');
        pf_str_ch(out, &pos, cap, ' ');  pf_str_pad2(out, &pos, cap, day, '0');
        break;
    case 5: /* 2026.01.19 */
        pf_str_pad2(out, &pos, cap, (uint32_t)(yr / 100u), '0');
        pf_str_pad2(out, &pos, cap, yy, '0');
        pf_str_ch(out, &pos, cap, '.'); pf_str_pad2(out, &pos, cap, mon, '0');
        pf_str_ch(out, &pos, cap, '.'); pf_str_pad2(out, &pos, cap, day, '0');
        break;
    case 6: /* '26 1 19 21:34 */
        pf_str_ch(out, &pos, cap, '\''); pf_str_pad2(out, &pos, cap, yy, '0');
        pf_str_ch(out, &pos, cap, ' ');  pf_str_pad2(out, &pos, cap, mon, '\0');
        pf_str_ch(out, &pos, cap, ' ');  pf_str_pad2(out, &pos, cap, day, '\0');
        pf_str_ch(out, &pos, cap, ' ');  pf_str_pad2(out, &pos, cap, hr, '0');
        pf_str_ch(out, &pos, cap, ':');  pf_str_pad2(out, &pos, cap, mn, '0');
        break;
    default:
        break;
    }
    return pos;
}

static inline uint32_t pf_build_stamp_segs(const char *text, uint32_t len,
                                           PfStampSeg *segs, uint32_t *out_adv256) {
    static const uint8_t SEG7[10] = {
        0x3Fu, 0x06u, 0x5Bu, 0x4Fu, 0x66u, 0x6Du, 0x7Du, 0x07u, 0x7Fu, 0x6Fu
    };
    uint32_t n = 0u;
    int32_t off = 0;
    for (uint32_t i = 0u; i < len; ++i) {
        char ch = text[i];
        if (ch >= '0' && ch <= '9') {
            uint8_t m = SEG7[ch - '0'];
            #define PF_EMIT(x0, x1, y0, y1) do { \
                if (n < 96u) { \
                    segs[n].gx0 = (int16_t)(off + (x0)); segs[n].gx1 = (int16_t)(off + (x1)); \
                    segs[n].gy0 = (int16_t)(y0);         segs[n].gy1 = (int16_t)(y1); \
                    ++n; \
                } \
            } while (0)
            if (m & 0x01u) PF_EMIT( 38, 114,  24,  24);
            if (m & 0x02u) PF_EMIT(130, 130,  50, 104);
            if (m & 0x04u) PF_EMIT(130, 130, 152, 206);
            if (m & 0x08u) PF_EMIT( 38, 114, 232, 232);
            if (m & 0x10u) PF_EMIT( 22,  22, 152, 206);
            if (m & 0x20u) PF_EMIT( 22,  22,  50, 104);
            if (m & 0x40u) PF_EMIT( 42, 110, 128, 128);
            #undef PF_EMIT
            off += 188;
        } else if (ch == '\'') {
            if (n < 96u) { segs[n].gx0 = (int16_t)(off + 34); segs[n].gx1 = (int16_t)(off + 34); segs[n].gy0 = 0; segs[n].gy1 = 26; ++n; }
            off += 96;
        } else if (ch == ':') {
            if (n + 1u < 96u) {
                segs[n].gx0 = (int16_t)(off + 50); segs[n].gx1 = (int16_t)(off + 50); segs[n].gy0 = 84;  segs[n].gy1 = 84;  ++n;
                segs[n].gx0 = (int16_t)(off + 50); segs[n].gx1 = (int16_t)(off + 50); segs[n].gy0 = 172; segs[n].gy1 = 172; ++n;
            }
            off += 104;
        } else if (ch == '.') {
            if (n < 96u) { segs[n].gx0 = (int16_t)(off + 50); segs[n].gx1 = (int16_t)(off + 50); segs[n].gy0 = 224; segs[n].gy1 = 224; ++n; }
            off += 96;
        } else if (ch == ' ') {
            off += 196;
        } else {
            off += 120;
        }
    }
    *out_adv256 = (uint32_t)off;
    return n;
}

/* Portable exact scalar equivalent of lut17's photographic H-D shoulder + Screen/DIR quartz pixel calc.
 * Pure computation (zero in-place chroma RMW) so 2x2 chroma pairs/quads average identically to NEON! */
static inline void pf_quartz_eval_px(int32_t y_in, int32_t cb_in, int32_t cr_in,
                                     uint32_t ec, uint32_t eh,
                                     uint8_t *out_y, int32_t *out_cb, int32_t *out_cr) {
    if ((ec | eh) == 0u) {
        *out_y  = (uint8_t)y_in;
        *out_cb = cb_in;
        *out_cr = cr_in;
        return;
    }

    uint32_t er = ec + (eh >> 2); if (er > 474u) er = 474u;
    uint32_t xr = (er * 138u) >> 8;
    uint32_t tr = 255u - xr;
    uint32_t tr2 = (tr * tr) >> 8;
    uint32_t tr4 = (tr2 * tr2) >> 8;
    uint32_t emr = ((255u - tr4) * 243u) >> 8;

    uint32_t eg = ec + (eh >> 4); if (eg > 296u) eg = 296u;
    uint32_t sg = (eg * 220u) >> 8;
    uint32_t ig = 255u - ((sg * sg) >> 8);
    uint32_t emg = ((255u - ((ig * ig) >> 8)) * 49u) >> 8;

    uint32_t eb = (ec > 314u) ? 314u : ec;
    uint32_t sb = (eb * 208u) >> 8;
    uint32_t sb3 = (((sb * sb) >> 8) * sb) >> 8;
    uint32_t ib = 255u - sb3;
    uint32_t emb = ((255u - ((ib * ib) >> 8)) * 26u) >> 8;

    int32_t r = y_in + ((180 * cr_in + 64) >> 7);
    int32_t g = y_in - ((44 * cb_in + 92 * cr_in + 64) >> 7);
    int32_t b = y_in + ((227 * cb_in + 64) >> 7);
    if (r < 0) r = 0; else if (r > 255) r = 255;
    if (g < 0) g = 0; else if (g > 255) g = 255;
    if (b < 0) b = 0; else if (b > 255) b = 255;

    uint32_t att = 256u - ((emr * 56u) >> 8);
    uint32_t ga  = ((uint32_t)g * att) >> 8;
    uint32_t ba  = ((uint32_t)b * att) >> 8;

    uint32_t nr = (uint32_t)r + (((255u - (uint32_t)r) * emr) >> 8);
    uint32_t ng = ga + (((255u - ga) * emg) >> 8);
    uint32_t nb = ba + (((255u - ba) * emb) >> 8);

    *out_y  = pf_clamp_u8((int32_t)((77u * nr + 150u * ng + 29u * nb + 128u) >> 8));
    *out_cb = (((int32_t)nb << 6) - 22 * (int32_t)nr - 42 * (int32_t)ng + 64) >> 7;
    *out_cr = (((int32_t)nr << 6) - 54 * (int32_t)ng - 10 * (int32_t)nb + 64) >> 7;
}

/* Blend an even-aligned 2x2 logical block (lx0..lx0+1, ly0..ly0+1) with zero chroma RMW feedback!
 * Because W, H, lx0, ly0 are all even, this maps to an EXACT 2x2 physical chroma-aligned block
 * in ALL 3 orientations (LAND, PORT_R, PORT_L) for both NV16 (2 horizontal pairs) and NV12 (1 quad). */
static inline void pf_quartz_blend_2x2_scalar(const PfFrame *fr, uint32_t lx0, uint32_t ly0,
                                              uint16_t ec00, uint16_t eh00,
                                              uint16_t ec10, uint16_t eh10,
                                              uint16_t ec01, uint16_t eh01,
                                              uint16_t ec11, uint16_t eh11) {
    if ((ec00 | eh00 | ec10 | eh10 | ec01 | eh01 | ec11 | eh11) == 0u)
        return;

    uint32_t px[4], py[4];
    pf_orient_to_phys(fr, lx0,      ly0,      &px[0], &py[0]);
    pf_orient_to_phys(fr, lx0 + 1u, ly0,      &px[1], &py[1]);
    pf_orient_to_phys(fr, lx0,      ly0 + 1u, &px[2], &py[2]);
    pf_orient_to_phys(fr, lx0 + 1u, ly0 + 1u, &px[3], &py[3]);
    uint32_t p_xmin = px[0], p_ymin = py[0];
    for (uint32_t i = 1u; i < 4u; ++i) {
        if (px[i] < p_xmin) p_xmin = px[i];
        if (py[i] < p_ymin) p_ymin = py[i];
    }
    if (p_xmin + 1u >= fr->w || p_ymin + 1u >= fr->h)
        return;

    const uint16_t ec_arr[4] = { ec00, ec10, ec01, ec11 };
    const uint16_t eh_arr[4] = { eh00, eh10, eh01, eh11 };
    uint8_t yo[4];
    int32_t cbo[4], cro[4];

    if (!fr->is_nv16) {
        int8_t *cp = fr->c_base + (p_ymin >> 1) * fr->cs + (p_xmin & ~1u);
        int32_t cb_in = (int32_t)cp[0];
        int32_t cr_in = (int32_t)cp[1];
        for (uint32_t i = 0u; i < 4u; ++i) {
            uint8_t *yp = fr->y_base + py[i] * fr->ys + px[i];
            pf_quartz_eval_px((int32_t)*yp, cb_in, cr_in, ec_arr[i], eh_arr[i], &yo[i], &cbo[i], &cro[i]);
            *yp = yo[i];
        }
        cp[0] = pf_clamp_s8((cbo[0] + cbo[1] + cbo[2] + cbo[3] + 2) >> 2);
        cp[1] = pf_clamp_s8((cro[0] + cro[1] + cro[2] + cro[3] + 2) >> 2);
    } else {
        /* 2 physical rows (p_ymin and p_ymin + 1), each sharing one NV16 chroma pair at p_xmin & ~1 */
        uint32_t cx = p_xmin & ~1u;
        int8_t *cp0 = fr->c_base + p_ymin * fr->cs + cx;
        int8_t *cp1 = fr->c_base + (p_ymin + 1u) * fr->cs + cx;
        int32_t cb0 = (int32_t)cp0[0], cr0 = (int32_t)cp0[1];
        int32_t cb1 = (int32_t)cp1[0], cr1 = (int32_t)cp1[1];
        int32_t s_cb0 = 0, s_cr0 = 0, s_cb1 = 0, s_cr1 = 0;
        for (uint32_t i = 0u; i < 4u; ++i) {
            uint8_t *yp = fr->y_base + py[i] * fr->ys + px[i];
            int row1 = (py[i] != p_ymin);
            pf_quartz_eval_px((int32_t)*yp, row1 ? cb1 : cb0, row1 ? cr1 : cr0,
                              ec_arr[i], eh_arr[i], &yo[i], &cbo[i], &cro[i]);
            *yp = yo[i];
            if (row1) { s_cb1 += cbo[i]; s_cr1 += cro[i]; }
            else      { s_cb0 += cbo[i]; s_cr0 += cro[i]; }
        }
        cp0[0] = pf_clamp_s8((s_cb0 + 1) >> 1);
        cp0[1] = pf_clamp_s8((s_cr0 + 1) >> 1);
        cp1[0] = pf_clamp_s8((s_cb1 + 1) >> 1);
        cp1[1] = pf_clamp_s8((s_cr1 + 1) >> 1);
    }
}

#if PF_HAS_NEON
static inline void pf_stamp_zero_tile_neon(uint16_t *ec_buf, uint16_t *eh_buf, uint32_t tw) {
    uint16x8_t vz = vdupq_n_u16(0u);
    for (uint32_t i = 0u; i < tw; i += 8u) {
        vst1q_u16(ec_buf + i, vz);
        vst1q_u16(eh_buf + i, vz);
    }
}

__attribute__((optimize("O3", "no-tree-loop-distribute-patterns")))
static int pf_stamp_accum_tile_neon(const PfStampSeg *segs, uint32_t n_segs, int32_t gy,
                                    int32_t shear_q16, uint32_t ox, uint32_t dh,
                                    uint32_t step_x_q16, uint32_t tx0, uint32_t tx1,
                                    uint16_t *ec_buf, uint16_t *eh_buf) {
    uint32_t tw = tx1 - tx0;
    int32_t shear = shear_q16 >> 16;
    int dirty = 0;

    const int16x8_t vzero_s16 = vdupq_n_s16(0);
    const int16x8_t v64_s16   = vdupq_n_s16(64);
    const int16x8_t v1023_s16 = vdupq_n_s16(1023);
    const int16x8_t v4095_s16 = vdupq_n_s16(4095);
    const int32_t   st        = (int32_t)step_x_q16;
    const int32x4_t vstep8    = vdupq_n_s32(st * 8);

    for (uint32_t si = 0u; si < n_segs; ++si) {
        const PfStampSeg *s = &segs[si];
        int32_t dy = (gy < s->gy0) ? (s->gy0 - gy) : ((gy > s->gy1) ? (gy - s->gy1) : 0);
        if ((uint32_t)dy >= PF_STAMP_R_HALO) continue;

        int32_t sx0 = (int32_t)s->gx0 + shear - (int32_t)PF_STAMP_R_HALO;
        int32_t sx1 = (int32_t)s->gx1 + shear + (int32_t)PF_STAMP_R_HALO;
        int32_t px0 = (int32_t)ox + ((sx0 * (int32_t)dh) >> 8) - 2;
        int32_t px1 = (int32_t)ox + (((sx1 * (int32_t)dh) + 255) >> 8) + 2;
        if (px0 < (int32_t)tx0) px0 = (int32_t)tx0;
        if (px1 > (int32_t)tx1) px1 = (int32_t)tx1;
        if (px0 >= px1) continue;

        if (!dirty) {
            pf_stamp_zero_tile_neon(ec_buf, eh_buf, tw);
            dirty = 1;
        }

        uint32_t lx0 = ((uint32_t)px0 - tx0) & ~7u;
        uint32_t lx1 = (((uint32_t)px1 - tx0) + 7u) & ~7u;
        if (lx1 > tw) lx1 = tw;

        const int16x8_t vdy2  = vdupq_n_s16((int16_t)(dy * dy));
        const int16x8_t vsgx0 = vdupq_n_s16(s->gx0);
        const int16x8_t vsgx1 = vdupq_n_s16(s->gx1);

        int32_t g0 = ((int32_t)(tx0 + lx0) - (int32_t)ox) * st + (int32_t)(step_x_q16 >> 1) - shear_q16;
        int32x4_t vg_lo = vdupq_n_s32(g0);
        vg_lo = vsetq_lane_s32(g0 + st,     vg_lo, 1);
        vg_lo = vsetq_lane_s32(g0 + st * 2, vg_lo, 2);
        vg_lo = vsetq_lane_s32(g0 + st * 3, vg_lo, 3);
        int32x4_t vg_hi = vaddq_s32(vg_lo, vdupq_n_s32(st * 4));

        for (uint32_t lx = lx0; lx < lx1; lx += 8u) {
            int16x8_t vg = vcombine_s16(vshrn_n_s32(vg_lo, 16), vshrn_n_s32(vg_hi, 16));
            vg_lo = vaddq_s32(vg_lo, vstep8);
            vg_hi = vaddq_s32(vg_hi, vstep8);

            int16x8_t vdx = vmaxq_s16(vmaxq_s16(vsubq_s16(vsgx0, vg), vsubq_s16(vg, vsgx1)), vzero_s16);
            vdx = vminq_s16(vdx, v64_s16);
            int16x8_t vd2 = vmlaq_s16(vdy2, vdx, vdx);

            uint16x8_t vuc  = vshrq_n_u16(vreinterpretq_u16_s16(vmaxq_s16(vsubq_s16(v1023_s16, vd2), vzero_s16)), 2);
            uint16x8_t vuc2 = vshrq_n_u16(vmulq_u16(vuc, vuc), 8);
            uint16x8_t vuc3 = vshrq_n_u16(vmulq_u16(vuc2, vuc), 8);

            uint16x8_t vuh  = vshrq_n_u16(vreinterpretq_u16_s16(vmaxq_s16(vsubq_s16(v4095_s16, vd2), vzero_s16)), 4);
            uint16x8_t vuh2 = vshrq_n_u16(vmulq_u16(vuh, vuh), 8);
            uint16x8_t vuh3 = vshrq_n_u16(vmulq_u16(vuh2, vuh), 8);

            vst1q_u16(ec_buf + lx, vaddq_u16(vld1q_u16(ec_buf + lx), vuc3));
            vst1q_u16(eh_buf + lx, vaddq_u16(vld1q_u16(eh_buf + lx), vuh3));
        }
    }
    return dirty;
}

static inline void pf_quartz_blend_8px_neon(uint8x8_t vy_orig, int8x8_t vcb_orig8, int8x8_t vcr_orig8,
                                            uint16x8_t vec, uint16x8_t veh,
                                            uint8x8_t *vy_out, int16x4_t *vcb_pair, int16x4_t *vcr_pair) {
    const uint16x8_t v255_u16 = vdupq_n_u16(255u);
    const uint16x8_t v256_u16 = vdupq_n_u16(256u);
    const int16x8_t  vzero_s  = vdupq_n_s16(0);
    const int16x8_t  v255_s   = vdupq_n_s16(255);

    static const int16_t  COEF_YUV[4] = { 180, 44, 92, 227 };
    static const int16_t  COEF_C[4]   = { -22, -42, -54, -10 };
    static const uint16_t COEF_Y[4]   = { 77u, 150u, 29u, 56u };
    const int16x4_t  vcyuv = vld1_s16(COEF_YUV);
    const int16x4_t  vcc   = vld1_s16(COEF_C);
    const uint16x4_t vcy   = vld1_u16(COEF_Y);

    uint16x8_t ver  = vminq_u16(vaddq_u16(vec, vshrq_n_u16(veh, 2)), vdupq_n_u16(474u));
    uint16x8_t vxr  = vshrq_n_u16(vmulq_n_u16(ver, 138u), 8);
    uint16x8_t vtr  = vsubq_u16(v255_u16, vxr);
    uint16x8_t vtr2 = vshrq_n_u16(vmulq_u16(vtr, vtr), 8);
    uint16x8_t vtr4 = vshrq_n_u16(vmulq_u16(vtr2, vtr2), 8);
    uint16x8_t vemr = vshrq_n_u16(vmulq_n_u16(vsubq_u16(v255_u16, vtr4), 243u), 8);

    uint16x8_t veg  = vminq_u16(vaddq_u16(vec, vshrq_n_u16(veh, 4)), vdupq_n_u16(296u));
    uint16x8_t vsg  = vshrq_n_u16(vmulq_n_u16(veg, 220u), 8);
    uint16x8_t vsg2 = vshrq_n_u16(vmulq_u16(vsg, vsg), 8);
    uint16x8_t vig  = vsubq_u16(v255_u16, vsg2);
    uint16x8_t vemg = vshrq_n_u16(vmulq_n_u16(vsubq_u16(v255_u16, vshrq_n_u16(vmulq_u16(vig, vig), 8)), 49u), 8);

    uint16x8_t veb  = vminq_u16(vec, vdupq_n_u16(314u));
    uint16x8_t vsb  = vshrq_n_u16(vmulq_n_u16(veb, 208u), 8);
    uint16x8_t vsb2 = vshrq_n_u16(vmulq_u16(vsb, vsb), 8);
    uint16x8_t vsb3 = vshrq_n_u16(vmulq_u16(vsb2, vsb), 8);
    uint16x8_t vib  = vsubq_u16(v255_u16, vsb3);
    uint16x8_t vemb = vshrq_n_u16(vmulq_n_u16(vsubq_u16(v255_u16, vshrq_n_u16(vmulq_u16(vib, vib), 8)), 26u), 8);

    int16x8_t vy_s  = vreinterpretq_s16_u16(vmovl_u8(vy_orig));
    int16x8_t vcb_s = vmovl_s8(vcb_orig8);
    int16x8_t vcr_s = vmovl_s8(vcr_orig8);

    int16x8_t vr_s = vaddq_s16(vy_s, vrshrq_n_s16(vmulq_lane_s16(vcr_s, vcyuv, 0), 7));
    int16x8_t vg_s = vsubq_s16(vy_s, vrshrq_n_s16(vmlaq_lane_s16(vmulq_lane_s16(vcb_s, vcyuv, 1), vcr_s, vcyuv, 2), 7));
    int16x8_t vb_s = vaddq_s16(vy_s, vrshrq_n_s16(vmulq_lane_s16(vcb_s, vcyuv, 3), 7));

    uint16x8_t vr = vreinterpretq_u16_s16(vminq_s16(vmaxq_s16(vr_s, vzero_s), v255_s));
    uint16x8_t vg = vreinterpretq_u16_s16(vminq_s16(vmaxq_s16(vg_s, vzero_s), v255_s));
    uint16x8_t vb = vreinterpretq_u16_s16(vminq_s16(vmaxq_s16(vb_s, vzero_s), v255_s));

    uint16x8_t vatt = vsubq_u16(v256_u16, vshrq_n_u16(vmulq_lane_u16(vemr, vcy, 3), 8));
    uint16x8_t vga  = vshrq_n_u16(vmulq_u16(vg, vatt), 8);
    uint16x8_t vba  = vshrq_n_u16(vmulq_u16(vb, vatt), 8);

    uint16x8_t vnr = vaddq_u16(vr,  vshrq_n_u16(vmulq_u16(vsubq_u16(v255_u16, vr),  vemr), 8));
    uint16x8_t vng = vaddq_u16(vga, vshrq_n_u16(vmulq_u16(vsubq_u16(v255_u16, vga), vemg), 8));
    uint16x8_t vnb = vaddq_u16(vba, vshrq_n_u16(vmulq_u16(vsubq_u16(v255_u16, vba), vemb), 8));

    uint16x8_t vy_sum = vmlaq_lane_u16(vmlaq_lane_u16(vmulq_lane_u16(vnr, vcy, 0), vng, vcy, 1), vnb, vcy, 2);
    uint8x8_t  vy_new = vqrshrn_n_u16(vy_sum, 8);

    int16x8_t nr_s = vreinterpretq_s16_u16(vnr);
    int16x8_t ng_s = vreinterpretq_s16_u16(vng);
    int16x8_t nb_s = vreinterpretq_s16_u16(vnb);
    int16x8_t vcb_sum = vmlaq_lane_s16(vmlaq_lane_s16(vshlq_n_s16(nb_s, 6), nr_s, vcc, 0), ng_s, vcc, 1);
    int16x8_t vcr_sum = vmlaq_lane_s16(vmlaq_lane_s16(vshlq_n_s16(nr_s, 6), ng_s, vcc, 2), nb_s, vcc, 3);
    int8x8_t  vcb_new = vqrshrn_n_s16(vcb_sum, 7);
    int8x8_t  vcr_new = vqrshrn_n_s16(vcr_sum, 7);

    uint16x8_t vor   = vorrq_u16(vec, veh);
    uint8x8_t  vmask = vmovn_u16(vtstq_u16(vor, vor));
    *vy_out   = vbsl_u8(vmask, vy_new, vy_orig);
    *vcb_pair = vpaddl_s8(vbsl_s8(vmask, vcb_new, vcb_orig8));
    *vcr_pair = vpaddl_s8(vbsl_s8(vmask, vcr_new, vcr_orig8));
}
#endif

/* Compute exact logical & tight physical bounding box for Quartz Date Stamp.
 * Uses short_s = min(iw, ih) so Portrait digits stay authentic (never 1.5x oversized)
 * and Portrait borderless margin_r stays anchored in the bottom-right corner! */
static inline int pf_compute_stamp_box(const PfFrame *fr, const PfLayout *lo,
                                       const S5PhotoExposure *exp,
                                       int32_t fmt, int32_t sz,
                                       PfStampScratch *sc,
                                       uint32_t *out_n_segs,
                                       PfStampBox *box) {
    box->valid = 0u;
    if (fmt <= 0 || !sc) return 0;
    char text[20];
    uint32_t len = pf_format_quartz_text(fmt, exp, text, (uint32_t)sizeof(text));
    if (len == 0u || len > 18u) return 0;

    uint32_t total_adv256 = 0u;
    uint32_t n_segs = pf_build_stamp_segs(text, len, sc->segs, &total_adv256);
    if (n_segs == 0u) return 0;

    static const uint32_t SIZE_PM[3] = { 25u, 32u, 42u };
    uint32_t sz_idx  = (sz >= 0 && sz <= 2) ? (uint32_t)sz : 1u;
    uint32_t iw      = lo->in_w;
    uint32_t ih      = lo->in_h;
    uint32_t short_s = (iw < ih) ? iw : ih;
    uint32_t dh      = (short_s * SIZE_PM[sz_idx]) / 1000u;
    if (dh < 20u)  dh = 20u;
    if (dh > 320u) dh = 320u;
    if (total_adv256 > 40u) total_adv256 -= 40u;

    uint32_t text_w = (total_adv256 * dh + 128u) >> 8;
    uint32_t pad_px = ((PF_STAMP_R_HALO * dh) >> 8) + 4u;
    /* Inside border: tuck into inner corner. Borderless landscape: exact classic 35mm lut17 margins.
     * Borderless portrait: keep cleanly in bottom-right corner (~8.5% of iw) instead of 48% left-shift! */
    int has_border = (lo->left > 0u || lo->bot > 0u);
    uint32_t margin_r;
    uint32_t margin_b;
    if (has_border) {
        margin_r = (iw * 65u) / 1000u;
        margin_b = (short_s * 58u) / 1000u;
    } else if (iw >= ih) {
        margin_r = (short_s * 322u) / 1000u;
        margin_b = (short_s * 87u)  / 1000u;
    } else {
        margin_r = (iw * 85u)       / 1000u;
        margin_b = (short_s * 87u)  / 1000u;
    }
    if (text_w + pad_px * 2u + 16u >= iw) return 0;
    if (dh + margin_b + pad_px * 2u + 8u >= ih) return 0;
    uint32_t max_mr = iw - text_w - pad_px * 2u - 16u;
    if (margin_r > max_mr) {
        uint32_t fb = iw / 12u;
        margin_r = (fb < max_mr) ? fb : max_mr;
    }

    uint32_t ox  = lo->left + iw - margin_r - text_w;
    uint32_t oy  = lo->top  + ih - margin_b - dh;
    uint32_t bx0 = (ox > lo->left + pad_px) ? (ox - pad_px) : lo->left;
    uint32_t bx1 = ox + text_w + pad_px + 2u;
    uint32_t by0 = (oy > lo->top + pad_px) ? (oy - pad_px) : lo->top;
    uint32_t by1 = oy + dh + pad_px + 2u;
    bx0 &= ~7u;
    bx1 = (bx1 + 7u) & ~7u;
    if (bx1 > lo->left + iw) bx1 = (lo->left + iw) & ~7u;
    by0 &= ~1u;
    by1 = (by1 + 1u) & ~1u;
    if (by1 > lo->top + ih) by1 = (lo->top + ih) & ~1u;
    if (bx0 >= bx1 || by0 >= by1) return 0;

    /* Map logical ROI [bx0..bx1) x [by0..by1) -> tight physical ROI (even-aligned) */
    uint32_t p0x, p0y, p1x, p1y;
    pf_orient_to_phys(fr, bx0,      by0,      &p0x, &p0y);
    pf_orient_to_phys(fr, bx1 - 1u, by1 - 1u, &p1x, &p1y);
    uint32_t px0 = (p0x < p1x) ? p0x : p1x;
    uint32_t px1 = ((p0x > p1x) ? p0x : p1x) + 1u;
    uint32_t py0 = (p0y < p1y) ? p0y : p1y;
    uint32_t py1 = ((p0y > p1y) ? p0y : p1y) + 1u;
    px0 &= ~1u; py0 &= ~1u;
    px1 = (px1 + 1u) & ~1u; if (px1 > fr->w) px1 = fr->w;
    py1 = (py1 + 1u) & ~1u; if (py1 > fr->h) py1 = fr->h;

    box->bx0 = bx0; box->by0 = by0; box->bx1 = bx1; box->by1 = by1;
    box->px0 = px0; box->py0 = py0; box->px1 = px1; box->py1 = py1;
    box->ox  = ox;  box->oy  = oy;  box->dh  = dh;
    box->valid = 1u;
    if (out_n_segs) *out_n_segs = n_segs;
    return 1;
}

/* Accumulate one logical scanline tile [tx0..tx1) in scalar (used by portrait/portable 2-row path) */
static inline int pf_stamp_accum_tile_scalar(const PfStampSeg *segs, uint32_t n_segs,
                                             int32_t gy, int32_t shear_q16,
                                             uint32_t ox, uint32_t dh, uint32_t step_x_q16,
                                             uint32_t tx0, uint32_t tx1,
                                             uint16_t *ec_buf, uint16_t *eh_buf) {
    uint32_t tw = tx1 - tx0;
    int32_t shear = shear_q16 >> 16;
    int dirty = 0;

    for (uint32_t si = 0u; si < n_segs; ++si) {
        const PfStampSeg *s = &segs[si];
        int32_t dy = (gy < s->gy0) ? (s->gy0 - gy) : ((gy > s->gy1) ? (gy - s->gy1) : 0);
        if ((uint32_t)dy >= PF_STAMP_R_HALO) continue;
        int32_t sx0 = (int32_t)s->gx0 + shear - (int32_t)PF_STAMP_R_HALO;
        int32_t sx1 = (int32_t)s->gx1 + shear + (int32_t)PF_STAMP_R_HALO;
        int32_t px0 = (int32_t)ox + ((sx0 * (int32_t)dh) >> 8) - 2;
        int32_t px1 = (int32_t)ox + (((sx1 * (int32_t)dh) + 255) >> 8) + 2;
        if (px0 < (int32_t)tx0) px0 = (int32_t)tx0;
        if (px1 > (int32_t)tx1) px1 = (int32_t)tx1;
        if (px0 >= px1) continue;

        if (!dirty) {
            for (uint32_t k = 0u; k < tw; ++k) { ec_buf[k] = 0u; eh_buf[k] = 0u; }
            dirty = 1;
        }
        int32_t dy2 = dy * dy;
        for (uint32_t lx = (uint32_t)px0; lx < (uint32_t)px1; ++lx) {
            int32_t g = ((((int32_t)lx - (int32_t)ox) * (int32_t)step_x_q16 +
                          (int32_t)(step_x_q16 >> 1) - shear_q16) >> 16);
            int32_t dx = (g < s->gx0) ? (s->gx0 - g) : ((g > s->gx1) ? (g - s->gx1) : 0);
            if (dx > 64) dx = 64;
            int32_t d2 = dx * dx + dy2;
            if (d2 < 1023) {
                uint32_t uc = (uint32_t)(1023 - d2) >> 2;
                ec_buf[lx - tx0] = (uint16_t)(ec_buf[lx - tx0] + ((((uc * uc) >> 8) * uc) >> 8));
            }
            if (d2 < 4095) {
                uint32_t uh = (uint32_t)(4095 - d2) >> 4;
                eh_buf[lx - tx0] = (uint16_t)(eh_buf[lx - tx0] + ((((uh * uh) >> 8) * uh) >> 8));
            }
        }
    }
    return dirty;
}

/* Apply Retro 35mm Quartz Red Date Stamp anchored inside the visible inner window [left..lw-right, top..lh-bot].
 * Returns 1 if rendered, 0 if skipped due to invalid format or tight bounds. */
static PF_NOINLINE int pf_render_quartz_stamp(const PfFrame *fr, const PfLayout *lo,
                                              const S5PhotoExposure *exp,
                                              int32_t fmt, int32_t sz,
                                              PfStampScratch *sc) {
    uint32_t n_segs = 0u;
    PfStampBox box;
    if (!pf_compute_stamp_box(fr, lo, exp, fmt, sz, sc, &n_segs, &box))
        return 0;

    uint32_t bx0 = box.bx0, by0 = box.by0, bx1 = box.bx1, by1 = box.by1;
    uint32_t ox  = box.ox,  oy  = box.oy,  dh  = box.dh;
    uint32_t step_x_q16 = (256u << 16) / dh;

#if PF_HAS_NEON
    if (fr->orient == PF_ORIENT_LAND) {
        if (fr->is_nv16) {
            for (uint32_t y = by0; y < by1; ++y) {
                int32_t gy        = (((int32_t)y - (int32_t)oy) * 2 + 1) * 128 / (int32_t)dh;
                int32_t shear_q16 = ((256 - gy) * 14) << 8;
                uint8_t *y_row    = fr->y_base + y * fr->ys;
                int8_t  *c_row    = fr->c_base + y * fr->cs;

                for (uint32_t tx0 = bx0; tx0 < bx1; tx0 += PF_STAMP_TILE_W) {
                    uint32_t tx1 = tx0 + PF_STAMP_TILE_W;
                    if (tx1 > bx1) tx1 = bx1;
                    if (!pf_stamp_accum_tile_neon(sc->segs, n_segs, gy, shear_q16, ox, dh, step_x_q16,
                                                  tx0, tx1, sc->ec[0], sc->eh[0]))
                        continue;
                    uint32_t tw = tx1 - tx0;
                    for (uint32_t lx = 0u; lx < tw; lx += 8u) {
                        uint16x8_t vec = vld1q_u16(sc->ec[0] + lx);
                        uint16x8_t veh = vld1q_u16(sc->eh[0] + lx);
                        uint16x8_t vor = vorrq_u16(vec, veh);
                        uint32x2_t v32 = vorr_u32(vreinterpret_u32_u16(vget_low_u16(vor)),
                                                  vreinterpret_u32_u16(vget_high_u16(vor)));
                        if ((vget_lane_u32(v32, 0) | vget_lane_u32(v32, 1)) == 0u) continue;

                        uint32_t x = tx0 + lx;
                        int8x8_t vc8 = vld1_s8(c_row + x);
                        int8x8x2_t vuzp = vuzp_s8(vc8, vc8);
                        int8x8_t vcb8 = vzip_s8(vuzp.val[0], vuzp.val[0]).val[0];
                        int8x8_t vcr8 = vzip_s8(vuzp.val[1], vuzp.val[1]).val[0];
                        uint8x8_t vy_out;
                        int16x4_t vcb_p, vcr_p;
                        pf_quartz_blend_8px_neon(vld1_u8(y_row + x), vcb8, vcr8, vec, veh,
                                                 &vy_out, &vcb_p, &vcr_p);
                        vst1_u8(y_row + x, vy_out);
                        int8x8_t vcb4 = vmovn_s16(vcombine_s16(vshr_n_s16(vcb_p, 1), vshr_n_s16(vcb_p, 1)));
                        int8x8_t vcr4 = vmovn_s16(vcombine_s16(vshr_n_s16(vcr_p, 1), vshr_n_s16(vcr_p, 1)));
                        vst1_s8(c_row + x, vzip_s8(vcb4, vcr4).val[0]);
                    }
                }
            }
        } else {
            for (uint32_t y = by0; y < by1; y += 2u) {
                int32_t gy0        = (((int32_t)y - (int32_t)oy) * 2 + 1) * 128 / (int32_t)dh;
                int32_t gy1        = (((int32_t)(y + 1u) - (int32_t)oy) * 2 + 1) * 128 / (int32_t)dh;
                int32_t shear0_q16 = ((256 - gy0) * 14) << 8;
                int32_t shear1_q16 = ((256 - gy1) * 14) << 8;
                uint8_t *y0_row    = fr->y_base + y * fr->ys;
                uint8_t *y1_row    = y0_row + fr->ys;
                int8_t  *c_row     = fr->c_base + (y >> 1) * fr->cs;

                for (uint32_t tx0 = bx0; tx0 < bx1; tx0 += PF_STAMP_TILE_W) {
                    uint32_t tx1 = tx0 + PF_STAMP_TILE_W;
                    if (tx1 > bx1) tx1 = bx1;
                    uint32_t tw = tx1 - tx0;
                    int d0 = pf_stamp_accum_tile_neon(sc->segs, n_segs, gy0, shear0_q16, ox, dh, step_x_q16,
                                                      tx0, tx1, sc->ec[0], sc->eh[0]);
                    int d1 = pf_stamp_accum_tile_neon(sc->segs, n_segs, gy1, shear1_q16, ox, dh, step_x_q16,
                                                      tx0, tx1, sc->ec[1], sc->eh[1]);
                    if (!d0 && !d1) continue;
                    if (!d0) pf_stamp_zero_tile_neon(sc->ec[0], sc->eh[0], tw);
                    if (!d1) pf_stamp_zero_tile_neon(sc->ec[1], sc->eh[1], tw);

                    for (uint32_t lx = 0u; lx < tw; lx += 8u) {
                        uint16x8_t vec0 = vld1q_u16(sc->ec[0] + lx);
                        uint16x8_t veh0 = vld1q_u16(sc->eh[0] + lx);
                        uint16x8_t vec1 = vld1q_u16(sc->ec[1] + lx);
                        uint16x8_t veh1 = vld1q_u16(sc->eh[1] + lx);
                        uint16x8_t vor  = vorrq_u16(vorrq_u16(vec0, veh0), vorrq_u16(vec1, veh1));
                        uint32x2_t v32  = vorr_u32(vreinterpret_u32_u16(vget_low_u16(vor)),
                                                   vreinterpret_u32_u16(vget_high_u16(vor)));
                        if ((vget_lane_u32(v32, 0) | vget_lane_u32(v32, 1)) == 0u) continue;

                        uint32_t x = tx0 + lx;
                        int8x8_t vc8 = vld1_s8(c_row + x);
                        int8x8x2_t vuzp = vuzp_s8(vc8, vc8);
                        int8x8_t vcb8 = vzip_s8(vuzp.val[0], vuzp.val[0]).val[0];
                        int8x8_t vcr8 = vzip_s8(vuzp.val[1], vuzp.val[1]).val[0];
                        uint8x8_t vy0_out, vy1_out;
                        int16x4_t vcb0_p, vcr0_p, vcb1_p, vcr1_p;
                        pf_quartz_blend_8px_neon(vld1_u8(y0_row + x), vcb8, vcr8, vec0, veh0,
                                                 &vy0_out, &vcb0_p, &vcr0_p);
                        pf_quartz_blend_8px_neon(vld1_u8(y1_row + x), vcb8, vcr8, vec1, veh1,
                                                 &vy1_out, &vcb1_p, &vcr1_p);
                        vst1_u8(y0_row + x, vy0_out);
                        vst1_u8(y1_row + x, vy1_out);
                        int16x4_t vcb_q = vrshr_n_s16(vadd_s16(vcb0_p, vcb1_p), 2);
                        int16x4_t vcr_q = vrshr_n_s16(vadd_s16(vcr0_p, vcr1_p), 2);
                        int8x8_t vcb4 = vmovn_s16(vcombine_s16(vcb_q, vcb_q));
                        int8x8_t vcr4 = vmovn_s16(vcombine_s16(vcr_q, vcr_q));
                        vst1_s8(c_row + x, vzip_s8(vcb4, vcr4).val[0]);
                    }
                }
            }
        }
        return 1;
    }
#endif

    /* Portable / Portrait optical PSF + H-D shoulder path:
     * Processes 2 even-aligned logical rows at a time into 2x2 physical chroma-aligned blocks
     * (zero chroma RMW feedback, mathematically bit-equivalent to NEON on NV16 and NV12!) */
    for (uint32_t ly = by0; ly < by1; ly += 2u) {
        int32_t gy0        = (((int32_t)ly - (int32_t)oy) * 2 + 1) * 128 / (int32_t)dh;
        int32_t gy1        = (((int32_t)(ly + 1u) - (int32_t)oy) * 2 + 1) * 128 / (int32_t)dh;
        int32_t shear0_q16 = ((256 - gy0) * 14) << 8;
        int32_t shear1_q16 = ((256 - gy1) * 14) << 8;

        for (uint32_t tx0 = bx0; tx0 < bx1; tx0 += PF_STAMP_TILE_W) {
            uint32_t tx1 = tx0 + PF_STAMP_TILE_W;
            if (tx1 > bx1) tx1 = bx1;
            uint32_t tw = tx1 - tx0;
#if PF_HAS_NEON
            int d0 = pf_stamp_accum_tile_neon(sc->segs, n_segs, gy0, shear0_q16, ox, dh, step_x_q16,
                                              tx0, tx1, sc->ec[0], sc->eh[0]);
            int d1 = pf_stamp_accum_tile_neon(sc->segs, n_segs, gy1, shear1_q16, ox, dh, step_x_q16,
                                              tx0, tx1, sc->ec[1], sc->eh[1]);
#else
            int d0 = pf_stamp_accum_tile_scalar(sc->segs, n_segs, gy0, shear0_q16, ox, dh, step_x_q16,
                                                tx0, tx1, sc->ec[0], sc->eh[0]);
            int d1 = pf_stamp_accum_tile_scalar(sc->segs, n_segs, gy1, shear1_q16, ox, dh, step_x_q16,
                                                tx0, tx1, sc->ec[1], sc->eh[1]);
#endif
            if (!d0 && !d1) continue;
            if (!d0) { for (uint32_t k = 0u; k < tw; ++k) { sc->ec[0][k] = 0u; sc->eh[0][k] = 0u; } }
            if (!d1) { for (uint32_t k = 0u; k < tw; ++k) { sc->ec[1][k] = 0u; sc->eh[1][k] = 0u; } }

            for (uint32_t k = 0u; k + 1u < tw; k += 2u) {
                pf_quartz_blend_2x2_scalar(
                    fr, tx0 + k, ly,
                    sc->ec[0][k], sc->eh[0][k], sc->ec[0][k + 1u], sc->eh[0][k + 1u],
                    sc->ec[1][k], sc->eh[1][k], sc->ec[1][k + 1u], sc->eh[1][k + 1u]);
            }
        }
    }
    return 1;
}

/* Single-thread complete frame renderer (used directly by S5_HOST_TEST & fallback path) */
static inline void pf_render_full_single(const PfFrame *fr, const PfConfig *cfg,
                                         const S5PhotoExposure *exp, const char *color_note,
                                         uint32_t seed, PfStampScratch *sc) {
    PfLayout lo;
    pf_compute_layout(fr->w, fr->h, cfg->style, cfg->orient, &lo);

    if (lo.shift > 0u) {
        if (fr->orient == PF_ORIENT_LAND)
            pf_shift_land_col_strip(fr, &lo, lo.left, fr->w - lo.right);
        else
            pf_shift_port_row_strip(fr, &lo,
                                    (fr->orient == PF_ORIENT_PORT_R) ? lo.right : lo.left,
                                    fr->h - ((fr->orient == PF_ORIENT_PORT_R) ? lo.left : lo.right));
    }

    if (cfg->dust > 0)
        pf_apply_dust_and_aging(fr, &lo, cfg->dust, seed);

    if (cfg->style == PF_STYLE_MODERN)
        pf_render_modern(fr, &lo, exp, color_note, cfg->show_filter);
    else if (cfg->style == PF_STYLE_POLAROID || cfg->style == PF_STYLE_INSTANT)
        pf_render_polaroid_minimal(fr, &lo, cfg->mat_shadow);
    else if (cfg->style == PF_STYLE_FILM)
        pf_render_film_border(fr, &lo, exp, seed);

    if (cfg->stamp_fmt > 0)
        (void)pf_render_quartz_stamp(fr, &lo, exp, cfg->stamp_fmt, cfg->stamp_size, sc);
}

#endif /* PDECO_RENDER_H */
