#ifndef SPKTR_ENGINE_H
#define SPKTR_ENGINE_H

#include "spktr_fmt.h"
#include "spktr_math.h"

/* ============================================================================
 * Portable 81-Wavelength Physical Spectral Simulation Core (spektrafilm v0.3.4)
 *
 * Evaluates the exact point-wise physical pipeline (lut_mode=True) in zero-alloc
 * streaming float32:
 *   Input RGB (V-Log / sRGB / Flat) -> Linear -> CAT16 XYZ_ref -> tri2quad
 *   -> 64x64x3 fp16 Hanatos2025 tc_lut -> EV -> log10 -> Film H&D + local DIR
 *   -> [Optional Enlarger 81-wl dichroic/preflash + Print s023 CDF morph]
 *   -> Scanner 81-wl CMFS -> CAT16 Linear sRGB -> Oklch / ACES-RGC -> sRGB OETF
 *
 * Shared verbatim between:
 *   1. ARMv7 Cortex-A7 DC-S5 plugin (plugins/spktr.c)
 *   2. Host golden-reference numerical verification test (tests/test_spktr_accuracy.c)
 * ============================================================================ */

#define SPK_GC_OKLCH    0u
#define SPK_GC_ACES_RGC 1u
#define SPK_GC_OFF      2u

#define SPK_OUT_SRGB    0u /* 8-bit JPEG / LiveView: Linear sRGB + sRGB OETF */
#define SPK_OUT_HLG_SDR 1u /* 10-bit .HSP HEVC: Linear BT.2020 + BT.2408 75% HLG OETF */
#define SPK_OUT_HLG_HDR 2u /* 10-bit .HSP HEVC: Linear BT.2020 + HDR specular roll-in HLG */

typedef struct {
    uint8_t input_cs;          /* 0=V-Log(V-Gamut), 1=sRGB/709, 2=HLG(Rec2020) */
    uint8_t scan_film;         /* 0=Neg->Print->Scan, 1=Direct film/slide scan */
    uint8_t gc_mode;           /* 0=Oklch, 1=ACES-RGC, 2=Off */
    uint8_t strength_pct;      /* 0..100 overall LUT blend strength */

    int16_t ev_x10;            /* Film exposure compensation EV * 10 (-30..+30) */
    int16_t film_gamma_x100;   /* Film push/pull gamma * 100 (50..200, default 100) */
    int16_t dir_pct;           /* DIR couplers strength % of stock default (0..200, def 100) */
    int16_t y_shift;           /* Enlarger yellow CC filter shift (-60..+60) */
    int16_t m_shift;           /* Enlarger magenta CC filter shift (-60..+60) */
    int16_t print_exp_x10;     /* Print exposure EV * 10 (-20..+20, default 0) */
    int16_t preflash_pct;      /* Print preflash exposure * 1000 (0..200 -> 0..0.20) */
    int16_t print_gamma_x100;  /* Print s023 morph gamma * 100 (50..200, default 100) */
    int16_t dev_exhaust_pct;   /* Print developer exhaustion % (0..100, default 0) */
    int16_t sdr_stops_x10;     /* SDR highlight headroom stops*10 (used when input_cs==1, def 0) */
    uint8_t out_mode;          /* 0=sRGB, 1=HLG_SDR(BT.2020), 2=HLG_HDR(BT.2020) */
    uint8_t pad_p[3];
} SpkBakeParams;

/* Compact precomputed per-bake context (~11.5 KB static BSS, zero heap!) */
typedef struct {
    float    in_mat[9];                      /* Input Linear RGB -> XYZ_ref */
    float    out_mat[9];                     /* XYZ_view -> Linear sRGB */
    float    out_mat_2020[9];                /* XYZ_view -> Linear BT.2020 (D65) */
    float    ev_gain;                        /* 2^(ev_x10 / 10) */
    float    sdr_gain;                       /* 1.0 for V-Log, 0.18*2^stops for SDR */
    float    inv_film_gamma;                 /* 1.0 / film_gamma */

    float    dc_film_0[SPK_CURVE_N][3];      /* Pre-DIR film H&D curves */
    float    dir_mat[9];                     /* Scaled 3x3 DIR matrix */
    uint8_t  dir_active;
    uint8_t  film_positive;
    uint8_t  scan_film;
    uint8_t  pad0;

    float    dc_print[SPK_CURVE_N][3];       /* Morphed print H&D curves */

    /* Compacted valid-wavelength integration tables (skip NaN/0 bins!) */
    uint32_t n_enl_wl;
    float    enl_d[SPK_WL_N][3];             /* Film -log2(10)*ch_dens */
    float    enl_w[SPK_WL_N][3];             /* base_trans * L_filt * print_sens * mid_factor * p_exp */
    float    preflash_raw[3];

    uint32_t n_scn_wl;
    float    scn_d[SPK_WL_N][3];             /* Media -log2(10)*ch_dens */
    float    scn_w[SPK_WL_N][3];             /* base_trans * L_view * CMFS / norm_y */
} SpkBakeCtx;

static inline void spk_default_params(SpkBakeParams *p) {
    p->input_cs         = 0u;    /* 0=V-Log(V-Gamut), 1=sRGB/709, 2=HLG(Rec2020) */
    p->scan_film        = 0u;
    p->gc_mode          = SPK_GC_OKLCH;
    p->strength_pct     = 100u;
    p->ev_x10           = 0;
    p->film_gamma_x100  = 100;
    p->dir_pct          = 100;
    p->y_shift          = 0;
    p->m_shift          = 0;
    p->print_exp_x10    = 0;
    p->preflash_pct     = 0;
    p->print_gamma_x100 = 100;
    p->dev_exhaust_pct  = 0;
    p->sdr_stops_x10    = 0;     /* 0 = exact 1:1 linear (0.18 -> 0.18, no artificial boost!) */
    p->out_mode         = SPK_OUT_SRGB;
    p->pad_p[0] = p->pad_p[1] = p->pad_p[2] = 0u;
}

/* ============================================================================
 * Input / Output Transfer Functions (V-Log, sRGB/Rec.709, Rec.2100 HLG)
 * ============================================================================ */

static inline float spk_decode_vlog(float v) {
    /* Official Panasonic V-Log EOTF (matches colour-science log_decoding_VLog) */
    if (v < 0.181f) {
        float lin = (v - 0.125f) * (1.0f / 5.6f);
        return (lin > 0.0f) ? lin : 0.0f;
    }
    float lin = spk_pow10f((v - 0.598206f) * (1.0f / 0.241514f)) - 0.00873f;
    return (lin > 0.0f) ? lin : 0.0f;
}

static inline float spk_decode_srgb(float v) {
    if (v <= 0.0f) return 0.0f;
    if (v <= 0.04045f) return v * (1.0f / 12.92f);
    return spk_powf((v + 0.055f) * (1.0f / 1.055f), 2.4f);
}

static inline float spk_decode_hlg(float v) {
    /* ARIB STD-B67 / ITU-R BT.2100 HLG inverse OETF, scaled so diffuse 75% HLG = 1.0 (0.18 -> 0.18) */
    if (v <= 0.0f) return 0.0f;
    float e;
    if (v <= 0.5f) {
        e = (v * v) * (1.0f / 3.0f);
    } else {
        e = (spk_expf((v - 0.55991073f) * (1.0f / 0.17883277f)) + 0.28466892f) * (1.0f / 12.0f);
    }
    /* Scale so 75% HLG (0.2649 linear in [0,1]) maps to ~1.0 diffuse white (3.77x) */
    return e * 3.775f;
}

static inline float spk_encode_srgb(float x) {
    if (x <= 0.0f) return 0.0f;
    if (x >= 1.0f) return 1.0f;
    if (x <= 0.0031308f) return x * 12.92f;
    return 1.055f * spk_powf(x, 1.0f / 2.4f) - 0.055f;
}

static inline float spk_encode_hlg(float lin_sdr) {
    /* Exact inverse of spk_decode_hlg():
     *   lin_sdr = 1.000 (SDR diffuse white) -> e = 0.2649 -> HLG = 0.750 (BT.2408!)
     *   lin_sdr = 3.775 (HDR peak white)    -> e = 1.0000 -> HLG = 1.000 */
    float e = lin_sdr * (1.0f / 3.775f);
    if (e <= 0.0f) return 0.0f;
    if (e >= 1.0f) return 1.0f;
    if (e <= (1.0f / 12.0f))
        return spk_sqrtf(3.0f * e);
    return 0.17883277f * spk_logf(12.0f * e - 0.28466892f) + 0.55991073f;
}

/* ============================================================================
 * Uniform-Grid 256-Point H&D Lookup & General Monotone 1D Interpolation
 * ============================================================================ */

/* Fast O(1) lookup on LOG_EXPOSURE = linspace(-3.0, 4.0, 256) */
static inline float spk_interp_hd256(float x, const float dc[SPK_CURVE_N][3], uint32_t ch) {
    /* pos = (x - (-3.0)) * (255.0 / 7.0) */
    float pos = (x + 3.0f) * 36.4285714286f;
    if (pos <= 0.0f) return dc[0][ch];
    if (pos >= 255.0f) return dc[255][ch];
    uint32_t i = (uint32_t)pos;
    float frac = pos - (float)i;
    float v0 = dc[i][ch];
    return v0 + (dc[i + 1u][ch] - v0) * frac;
}

/* ============================================================================
 * 2D Hanatos2025 log2(tc_lut) (64x64x3 fp16) Mitchell-Netravali 4x4 Bicubic Sampling
 * ============================================================================ */

static inline void spk_mitchell_weights(float t, float w[4]) {
    /* Mitchell-Netravali B=1/3, C=1/3 (exact match to spektrafilm apply_lut_cubic_2d) */
    float t2 = t * t;
    float t3 = t2 * t;
    w[0] = (1.0f / 18.0f) * (-7.0f * t3 + 15.0f * t2 - 9.0f * t + 1.0f);
    w[1] = (1.0f / 18.0f) * (21.0f * t3 - 36.0f * t2 + 16.0f);
    w[2] = (1.0f / 18.0f) * (-21.0f * t3 + 27.0f * t2 + 9.0f * t + 1.0f);
    w[3] = (1.0f / 18.0f) * (7.0f * t3 - 6.0f * t2);
}

static inline void spk_sample_tc64_cubic(const uint16_t *tc_fp16, float tx, float ty, float out[3]) {
    float fx = spk_clampf(tx, 0.0f, 1.0f) * (float)(SPK_TC_N - 1u);
    float fy = spk_clampf(ty, 0.0f, 1.0f) * (float)(SPK_TC_N - 1u);
    int32_t ix = (int32_t)fx;
    int32_t iy = (int32_t)fy;
    if (ix >= (int32_t)(SPK_TC_N - 1u)) ix = (int32_t)(SPK_TC_N - 2u);
    if (iy >= (int32_t)(SPK_TC_N - 1u)) iy = (int32_t)(SPK_TC_N - 2u);
    float wx[4], wy[4];
    spk_mitchell_weights(fx - (float)ix, wx);
    spk_mitchell_weights(fy - (float)iy, wy);

    float acc[3] = { 0.0f, 0.0f, 0.0f };
    for (int32_t j = 0; j < 4; ++j) {
        int32_t rx = ix + j - 1;
        if (rx < 0) rx = 0; else if (rx >= (int32_t)SPK_TC_N) rx = (int32_t)(SPK_TC_N - 1u);
        float w_row = wx[j];
        const uint16_t *row_p = tc_fp16 + ((uint32_t)rx * SPK_TC_N * 3u);
        for (int32_t k = 0; k < 4; ++k) {
            int32_t ry = iy + k - 1;
            if (ry < 0) ry = 0; else if (ry >= (int32_t)SPK_TC_N) ry = (int32_t)(SPK_TC_N - 1u);
            float w = w_row * wy[k];
            const uint16_t *p = row_p + ((uint32_t)ry * 3u);
            acc[0] += w * spk_fp16_to_f32(p[0]);
            acc[1] += w * spk_fp16_to_f32(p[1]);
            acc[2] += w * spk_fp16_to_f32(p[2]);
        }
    }
    for (uint32_t c = 0u; c < 3u; ++c) {
        float v = spk_exp2f(acc[c]) - 1e-7f;
        out[c] = (v > 0.0f) ? v : 0.0f;
    }
}

static inline void spk_rgb_to_film_raw(const float mat[9], const uint16_t *tc_fp16,
                                       float r, float g, float b, float out_raw[3]) {
    float X = mat[0] * r + mat[1] * g + mat[2] * b;
    float Y = mat[3] * r + mat[4] * g + mat[5] * b;
    float Z = mat[6] * r + mat[7] * g + mat[8] * b;
    float s = X + Y + Z;
    if (s <= 1e-9f) {
        out_raw[0] = 0.0f; out_raw[1] = 0.0f; out_raw[2] = 0.0f;
        return;
    }
    float inv_s = 1.0f / s;
    float cx = X * inv_s;
    float cy = Y * inv_s;
    float omx = 1.0f - cx;
    float tx = omx * omx;
    float ty = cy / ((omx > 1e-7f) ? omx : 1e-7f);
    float raw_u[3];
    spk_sample_tc64_cubic(tc_fp16, tx, ty, raw_u);
    out_raw[0] = raw_u[0] * s;
    out_raw[1] = raw_u[1] * s;
    out_raw[2] = raw_u[2] * s;
}

/* ============================================================================
 * s023 Print Density-Curve Morphing (Coupled Gamma + Gumbel Exhaustion)
 * ============================================================================ */

static float spk_eval_morph_ch(float x, const float ctr[3], const float amp[3],
                               const float sig[3], int is_pos, float gumbel_mix) {
    /* _GUMBEL_LOCATION = -ln(ln(2)) = 0.36651292, _GUMBEL_WIDTH = 0.5*ln(2)*sqrt(2*pi) = 0.86873116 */
    float tot = 0.0f;
    for (uint32_t i = 0u; i < 3u; ++i) {
        float z = (x - ctr[i]) / sig[i];
        float sz = is_pos ? -z : z;
        float cdf = spk_norm_cdf(sz);
        if (gumbel_mix > 0.0f) {
            float g = spk_expf(-spk_expf(-(sz * 1.15110410f + 0.36651292f)));
            cdf = (1.0f - gumbel_mix) * cdf + gumbel_mix * g;
        }
        tot += amp[i] * cdf;
    }
    return tot;
}

static void spk_build_print_curves(SpkBakeCtx *ctx, const SpkPrintFile *pr, const SpkBakeParams *p) {
    if (p->print_gamma_x100 == 100 && p->dev_exhaust_pct == 0) {
        for (uint32_t i = 0u; i < SPK_CURVE_N; ++i) {
            ctx->dc_print[i][0] = pr->density_curves[i][0];
            ctx->dc_print[i][1] = pr->density_curves[i][1];
            ctx->dc_print[i][2] = pr->density_curves[i][2];
        }
        return;
    }

    float gamma = spk_clampf((float)p->print_gamma_x100 * 0.01f, 0.25f, 4.0f);
    float gmix  = spk_clampf((float)p->dev_exhaust_pct * 0.01f, 0.0f, 1.0f);
    int is_pos  = (pr->flags & SPK_FLAG_POSITIVE) ? 1 : 0;

    for (uint32_t ch = 0u; ch < 3u; ++ch) {
        float ctr[3], amp[3], sig[3];
        for (uint32_t l = 0u; l < 3u; ++l) {
            ctr[l] = pr->model_centers[ch][l] / gamma;
            amp[l] = pr->model_amplitudes[ch][l];
            float s = pr->model_sigmas[ch][l] / gamma;
            sig[l] = (s < 0.05f) ? 0.05f : s;
        }
        /* Anchor D(0) when developer exhaustion > 0 via 24-step bisection */
        if (gmix > 0.0f) {
            float target = spk_eval_morph_ch(0.0f, ctr, amp, sig, is_pos, 0.0f);
            float lo = -1.5f, hi = 1.5f;
            float r_lo = spk_eval_morph_ch(-lo, ctr, amp, sig, is_pos, gmix) - target;
            for (uint32_t it = 0u; it < 24u; ++it) {
                float mid = 0.5f * (lo + hi);
                float r_m = spk_eval_morph_ch(-mid, ctr, amp, sig, is_pos, gmix) - target;
                if ((r_lo <= 0.0f && r_m <= 0.0f) || (r_lo > 0.0f && r_m > 0.0f)) {
                    lo = mid; r_lo = r_m;
                } else {
                    hi = mid;
                }
            }
            float off = 0.5f * (lo + hi);
            ctr[0] += off; ctr[1] += off; ctr[2] += off;
        }
        for (uint32_t i = 0u; i < SPK_CURVE_N; ++i) {
            float loge = -3.0f + (float)i * (7.0f / 255.0f);
            ctx->dc_print[i][ch] = spk_eval_morph_ch(loge, ctr, amp, sig, is_pos, gmix);
        }
    }
}

/* ============================================================================
 * Per-Bake Context Precomputation (< 1 ms, stack < 512 B)
 * ============================================================================ */

static void spk_prepare_dir_curves(SpkBakeCtx *ctx, const SpkFilmFile *film, const SpkBakeParams *p) {
    float scale = (float)p->dir_pct * 0.01f * film->dir_default_amount;
    ctx->film_positive = (film->flags & SPK_FLAG_POSITIVE) ? 1u : 0u;
    if (scale <= 1e-5f) {
        ctx->dir_active = 0u;
        return;
    }
    ctx->dir_active = 1u;
    for (uint32_t i = 0u; i < 9u; ++i)
        ctx->dir_mat[i] = film->dir_m_base[i] * scale;

    /* Invert 1D DIR curves: logE_0 = logE - d_silver @ M_dir
     * Reuse ctx->dc_print[:,0..1] as zero-stack scratch (built later by spk_build_print_curves!) */
    for (uint32_t ch = 0u; ch < 3u; ++ch) {
        for (uint32_t j = 0u; j < SPK_CURVE_N; ++j) {
            float loge = -3.0f + (float)j * (7.0f / 255.0f);
            float ds0 = ctx->film_positive ? (film->d_max[0] - film->density_curves[j][0]) : film->density_curves[j][0];
            float ds1 = ctx->film_positive ? (film->d_max[1] - film->density_curves[j][1]) : film->density_curves[j][1];
            float ds2 = ctx->film_positive ? (film->d_max[2] - film->density_curves[j][2]) : film->density_curves[j][2];
            float corr = ds0 * ctx->dir_mat[0u * 3u + ch]
                       + ds1 * ctx->dir_mat[1u * 3u + ch]
                       + ds2 * ctx->dir_mat[2u * 3u + ch];
            ctx->dc_print[j][0] = loge - corr;
            ctx->dc_print[j][1] = ctx->film_positive ? -film->density_curves[j][ch] : film->density_curves[j][ch];
        }
        /* Ensure xs (dc_print[:,0]) is non-decreasing */
        for (uint32_t j = 1u; j < SPK_CURVE_N; ++j) {
            if (ctx->dc_print[j][0] < ctx->dc_print[j - 1u][0])
                ctx->dc_print[j][0] = ctx->dc_print[j - 1u][0];
        }
        for (uint32_t j = 0u; j < SPK_CURVE_N; ++j) {
            float loge = -3.0f + (float)j * (7.0f / 255.0f);
            /* Binary search directly on ctx->dc_print[:,0] -> ctx->dc_print[:,1] */
            float v;
            if (loge <= ctx->dc_print[0][0]) {
                v = ctx->dc_print[0][1];
            } else if (loge >= ctx->dc_print[255][0]) {
                v = ctx->dc_print[255][1];
            } else {
                uint32_t lo = 0u, hi = 255u;
                while (lo + 1u < hi) {
                    uint32_t mid = (lo + hi) >> 1;
                    if (ctx->dc_print[mid][0] <= loge) lo = mid; else hi = mid;
                }
                float denom = ctx->dc_print[hi][0] - ctx->dc_print[lo][0];
                float t = (denom > 1e-12f) ? ((loge - ctx->dc_print[lo][0]) / denom) : 0.0f;
                v = ctx->dc_print[lo][1] + (ctx->dc_print[hi][1] - ctx->dc_print[lo][1]) * t;
            }
            ctx->dc_film_0[j][ch] = ctx->film_positive ? -v : v;
        }
    }
}

/* Helper: keep stack of spk_prepare_ctx well below 512 B (Gate 3 <= 1024 B!) */
static void spk_prepare_enlarger_weights(SpkBakeCtx *ctx, const SpkCoreFile *core,
                                         const SpkFilmFile *film, const SpkPrintFile *pr,
                                         const SpkBakeParams *p) {
    /* 1. Compute neutral + user shifted dichroic filtered illuminant (TH-KG3) */
    uint32_t fi = (film->film_id < SPK_MAX_FILMS) ? film->film_id : 0u;
    uint32_t pi = (pr->print_id < SPK_MAX_PRINTS) ? pr->print_id : 0u;
    float cc_c = core->neutral_cc[pi][fi][0];
    float cc_m = core->neutral_cc[pi][fi][1] + (float)p->m_shift;
    float cc_y = core->neutral_cc[pi][fi][2] + (float)p->y_shift;
    float tc = spk_pow10f(-cc_c * 0.01f);
    float tm = spk_pow10f(-cc_m * 0.01f);
    float ty = spk_pow10f(-cc_y * 0.01f);

    /* 2. Midgray film density for automatic print exposure normalization (matches FilmingStage) */
    float mid_scale = 0.184f * ctx->ev_gain;
    float mid_raw[3];
    /* FilmingStage._simple_rgb_to_density_spectral uses sRGB primaries (index 1) */
    spk_rgb_to_film_raw(core->in_to_xyz_ref[1][film->ref_illum & 1u], film->tc_lut_fp16,
                        mid_scale, mid_scale, mid_scale, mid_raw);
    float mid_d[3];
    for (uint32_t c = 0u; c < 3u; ++c) {
        float lr = spk_log10f(spk_maxf(mid_raw[c], 0.0f) + 1e-10f);
        mid_d[c] = spk_interp_hd256(lr * ctx->inv_film_gamma, film->density_curves, c);
    }

    /* 3. Integrate midgray print exposure + preflash, and build compacted active-wavelength table */
    float raw_mid[3] = { 0.0f, 0.0f, 0.0f };
    float preflash_exp = (float)p->preflash_pct * 0.001f;
    ctx->preflash_raw[0] = 0.0f;
    ctx->preflash_raw[1] = 0.0f;
    ctx->preflash_raw[2] = 0.0f;

    uint32_t n = 0u;
    for (uint32_t k = 0u; k < SPK_WL_N; ++k) {
        float bt = film->base_trans[k];
        if (bt <= 0.0f) continue;
        float f0 = 1.0f - (1.0f - core->dichroic[k][0]) * (1.0f - tc);
        float f1 = 1.0f - (1.0f - core->dichroic[k][1]) * (1.0f - tm);
        float f2 = 1.0f - (1.0f - core->dichroic[k][2]) * (1.0f - ty);
        float l_filt = core->illum[SPK_ILLUM_THKG3][k] * f0 * f1 * f2;
        float w_base = bt * l_filt;
        float t_mid = spk_exp2f(mid_d[0] * film->neg_ch_dens_log2[k][0]
                              + mid_d[1] * film->neg_ch_dens_log2[k][1]
                              + mid_d[2] * film->neg_ch_dens_log2[k][2]);
        for (uint32_t l = 0u; l < 3u; ++l) {
            float wl = w_base * pr->sens[k][l];
            ctx->enl_w[n][l] = wl;
            raw_mid[l] += t_mid * wl;
            if (preflash_exp > 0.0f)
                ctx->preflash_raw[l] += wl * preflash_exp;
        }
        ctx->enl_d[n][0] = film->neg_ch_dens_log2[k][0];
        ctx->enl_d[n][1] = film->neg_ch_dens_log2[k][1];
        ctx->enl_d[n][2] = film->neg_ch_dens_log2[k][2];
        n++;
    }
    ctx->n_enl_wl = n;

    float gm = spk_exp2f((spk_log2f(spk_maxf(raw_mid[0], 1e-10f))
                        + spk_log2f(spk_maxf(raw_mid[1], 1e-10f))
                        + spk_log2f(spk_maxf(raw_mid[2], 1e-10f))) * (1.0f / 3.0f));
    float p_gain = spk_exp2f((float)p->print_exp_x10 * 0.1f);
    float norm_scale = (1.0f / spk_maxf(gm, 1e-10f)) * p_gain;
    for (uint32_t k = 0u; k < n; ++k) {
        ctx->enl_w[k][0] *= norm_scale;
        ctx->enl_w[k][1] *= norm_scale;
        ctx->enl_w[k][2] *= norm_scale;
    }
    ctx->preflash_raw[0] *= p_gain;
    ctx->preflash_raw[1] *= p_gain;
    ctx->preflash_raw[2] *= p_gain;
}

static void spk_prepare_ctx(SpkBakeCtx *ctx, const SpkCoreFile *core,
                            const SpkFilmFile *film, const SpkPrintFile *pr,
                            const SpkBakeParams *p) {
    uint32_t cs_idx = (p->input_cs < SPK_NUM_INPUT_CS) ? p->input_cs : 0u;
    uint32_t ref_idx = film->ref_illum & 1u;
    for (uint32_t i = 0u; i < 9u; ++i)
        ctx->in_mat[i] = core->in_to_xyz_ref[cs_idx][ref_idx][i];

    ctx->ev_gain = spk_exp2f((float)p->ev_x10 * 0.1f);
    ctx->sdr_gain = (cs_idx == 1u && p->sdr_stops_x10 > 0)
                    ? (0.18f * spk_exp2f((float)p->sdr_stops_x10 * 0.1f))
                    : 1.0f;
    float fgamma = spk_clampf((float)p->film_gamma_x100 * 0.01f, 0.25f, 4.0f);
    ctx->inv_film_gamma = 1.0f / fgamma;
    ctx->scan_film = p->scan_film ? 1u : 0u;

    spk_prepare_dir_curves(ctx, film, p);

    if (!ctx->scan_film) {
        spk_prepare_enlarger_weights(ctx, core, film, pr, p);
        spk_build_print_curves(ctx, pr, p);
    } else {
        ctx->n_enl_wl = 0u;
    }

    /* Scanner compacted active-wavelength weights */
    uint32_t v_idx = ctx->scan_film ? (film->view_illum & 1u) : (pr->view_illum & 1u);
    uint32_t ill_id = (v_idx == 1u) ? SPK_ILLUM_K75P : SPK_ILLUM_D50;
    float inv_ny = 1.0f / spk_maxf(core->view_norm_y[v_idx], 1e-10f);
    for (uint32_t i = 0u; i < 9u; ++i)
        ctx->out_mat[i] = core->xyz_view_to_srgb[v_idx][i];

    /* Exact ITU-R BT.2087-0 Linear sRGB(D65) -> Linear BT.2020(D65) composed with out_mat:
     * mathematically identical to XYZ_view -> CAT16 -> BT.2020 with zero CORE.SPK format change! */
    static const float M2020[9] = {
        0.62740390f, 0.32928304f, 0.04331307f,
        0.06909729f, 0.91954040f, 0.01136232f,
        0.01639144f, 0.08801331f, 0.89559525f
    };
    for (uint32_t r = 0u; r < 3u; ++r) {
        for (uint32_t c = 0u; c < 3u; ++c) {
            ctx->out_mat_2020[r * 3u + c] =
                M2020[r * 3u + 0u] * ctx->out_mat[0u * 3u + c] +
                M2020[r * 3u + 1u] * ctx->out_mat[1u * 3u + c] +
                M2020[r * 3u + 2u] * ctx->out_mat[2u * 3u + c];
        }
    }

    const float (*m_d)[3] = ctx->scan_film ? film->neg_ch_dens_log2 : pr->neg_ch_dens_log2;
    const float *m_bt     = ctx->scan_film ? film->base_trans       : pr->base_trans;
    uint32_t ns = 0u;
    for (uint32_t k = 0u; k < SPK_WL_N; ++k) {
        if (m_bt[k] <= 0.0f) continue;
        float w = m_bt[k] * core->illum[ill_id][k] * inv_ny;
        ctx->scn_d[ns][0] = m_d[k][0];
        ctx->scn_d[ns][1] = m_d[k][1];
        ctx->scn_d[ns][2] = m_d[k][2];
        ctx->scn_w[ns][0] = w * core->cmfs[k][0];
        ctx->scn_w[ns][1] = w * core->cmfs[k][1];
        ctx->scn_w[ns][2] = w * core->cmfs[k][2];
        ns++;
    }
    ctx->n_scn_wl = ns;
}

/* ============================================================================
 * Output Gamut Compression (Zero-Table Oklch & ACES-RGC v1.3)
 * ============================================================================ */

static inline float spk_reinhard_knee(float d, float t, float lim, float p) {
    if (d <= t) return d;
    float s = lim - t;
    float n = (d - t) / s;
    float np = spk_powf(n, p);
    return t + s * n / spk_powf(1.0f + np, 1.0f / p);
}

static inline void spk_oklab_to_srgb(float L, float a, float b, float rgb[3]) {
    float l_ = L + 0.3963377774f * a + 0.2158037573f * b;
    float m_ = L - 0.1055613458f * a - 0.0638541728f * b;
    float s_ = L - 0.0894841775f * a - 1.2914855480f * b;
    float l = l_ * l_ * l_;
    float m = m_ * m_ * m_;
    float s = s_ * s_ * s_;
    rgb[0] =  4.0767416621f * l - 3.3077115913f * m + 0.2309699292f * s;
    rgb[1] = -1.2684380046f * l + 2.6097574011f * m - 0.3413193965f * s;
    rgb[2] = -0.0041960863f * l - 0.7034186147f * m + 1.7076147010f * s;
}

static void spk_gamut_compress_oklch(float rgb[3]) {
    /* Linear sRGB -> Oklab */
    float l = 0.4122214708f * rgb[0] + 0.5363325363f * rgb[1] + 0.0514459929f * rgb[2];
    float m = 0.2119034982f * rgb[0] + 0.6806995451f * rgb[1] + 0.1073969566f * rgb[2];
    float s = 0.0883024619f * rgb[0] + 0.2817188376f * rgb[1] + 0.6299787005f * rgb[2];
    float l_ = spk_cbrtf(l);
    float m_ = spk_cbrtf(m);
    float s_ = spk_cbrtf(s);
    float L = 0.2104542553f * l_ + 0.7936177850f * m_ - 0.0040720468f * s_;
    float a = 1.9779984951f * l_ - 2.4285922050f * m_ + 0.4505937099f * s_;
    float b = 0.0259040371f * l_ + 0.7827717662f * m_ - 0.8086757660f * s_;

    if (L <= 0.0f) { rgb[0] = 0.0f; rgb[1] = 0.0f; rgb[2] = 0.0f; return; }

    /* One-sided Reinhard lightness roll-off matching spektrafilm default (0.7, 1.0, 2.2) */
    float Lc = spk_reinhard_knee(L, 0.7f, 1.0f, 2.2f);
    if (Lc >= 0.9999f) { rgb[0] = 1.0f; rgb[1] = 1.0f; rgb[2] = 1.0f; return; }

    float C = spk_sqrtf(a * a + b * b);
    if (C > 1e-6f) {
        float da = a / C;
        float db = b / C;
        /* Exact sRGB cube boundary C_max(Lc, da, db) via 10-step bisection (zero lookup table!) */
        float lo = 0.0f, hi = 0.40f;
        for (uint32_t it = 0u; it < 10u; ++it) {
            float mid = 0.5f * (lo + hi);
            float t[3];
            spk_oklab_to_srgb(Lc, mid * da, mid * db, t);
            if (t[0] >= 0.0f && t[0] <= 1.0f &&
                t[1] >= 0.0f && t[1] <= 1.0f &&
                t[2] >= 0.0f && t[2] <= 1.0f) {
                lo = mid;
            } else {
                hi = mid;
            }
        }
        float c_max = lo;
        if (c_max > 1e-6f) {
            /* Exact spektrafilm Reinhard chroma knee (0.0, 1.0, 6.0): d' = d / (1 + d^6)^(1/6) */
            float d = C / c_max;
            float d2 = d * d;
            float d6 = d2 * d2 * d2;
            float dp = d / spk_powf(1.0f + d6, 1.0f / 6.0f);
            float Cc = dp * c_max;
            a = da * Cc;
            b = db * Cc;
        } else {
            a = 0.0f; b = 0.0f;
        }
    }
    spk_oklab_to_srgb(Lc, a, b, rgb);
    rgb[0] = spk_clampf(rgb[0], 0.0f, 1.0f);
    rgb[1] = spk_clampf(rgb[1], 0.0f, 1.0f);
    rgb[2] = spk_clampf(rgb[2], 0.0f, 1.0f);
}

static void spk_gamut_compress_aces_rgc(float rgb[3]) {
    float ach = spk_maxf(rgb[0], spk_maxf(rgb[1], rgb[2]));
    if (ach <= 1e-6f) {
        rgb[0] = 0.0f; rgb[1] = 0.0f; rgb[2] = 0.0f;
        return;
    }
    static const float THR[3] = { 0.815f, 0.803f, 0.880f };
    static const float LIM[3] = { 1.147f, 1.264f, 1.312f };
    for (uint32_t c = 0u; c < 3u; ++c) {
        float d = (ach - rgb[c]) / ach;
        if (d > THR[c]) {
            float dc = spk_reinhard_knee(d, THR[c], LIM[c], 1.2f);
            rgb[c] = ach * (1.0f - dc);
        }
    }
    rgb[0] = spk_clampf(rgb[0], 0.0f, 1.0f);
    rgb[1] = spk_clampf(rgb[1], 0.0f, 1.0f);
    rgb[2] = spk_clampf(rgb[2], 0.0f, 1.0f);
}

/* ============================================================================
 * Single-Pixel Full 81-Wavelength Spectral Evaluation (Zero Heap, <160 B Stack)
 * ============================================================================ */

static void spk_eval_rgb(const SpkBakeCtx *ctx, const SpkFilmFile *film,
                         const SpkBakeParams *p,
                         float r_enc, float g_enc, float b_enc, float out_rgb[3]) {
    /* 1. Decode camera input transfer function -> linear RGB */
    float rl, gl, bl;
    if (p->input_cs == 0u) {
        rl = spk_decode_vlog(r_enc);
        gl = spk_decode_vlog(g_enc);
        bl = spk_decode_vlog(b_enc);
    } else if (p->input_cs == 1u) {
        rl = spk_decode_srgb(r_enc) * ctx->sdr_gain;
        gl = spk_decode_srgb(g_enc) * ctx->sdr_gain;
        bl = spk_decode_srgb(b_enc) * ctx->sdr_gain;
    } else {
        rl = spk_decode_hlg(r_enc);
        gl = spk_decode_hlg(g_enc);
        bl = spk_decode_hlg(b_enc);
    }

    /* 2. Spectral upsampling via Hanatos2025 2D tc_lut + EV gain */
    float raw[3];
    spk_rgb_to_film_raw(ctx->in_mat, film->tc_lut_fp16, rl, gl, bl, raw);
    float lr0 = spk_log10f(spk_maxf(raw[0] * ctx->ev_gain, 0.0f) + 1e-10f);
    float lr1 = spk_log10f(spk_maxf(raw[1] * ctx->ev_gain, 0.0f) + 1e-10f);
    float lr2 = spk_log10f(spk_maxf(raw[2] * ctx->ev_gain, 0.0f) + 1e-10f);

    /* 3. Film H&D characteristic curve + local DIR couplers */
    float d0 = spk_interp_hd256(lr0 * ctx->inv_film_gamma, film->density_curves, 0u);
    float d1 = spk_interp_hd256(lr1 * ctx->inv_film_gamma, film->density_curves, 1u);
    float d2 = spk_interp_hd256(lr2 * ctx->inv_film_gamma, film->density_curves, 2u);

    if (ctx->dir_active) {
        float ds0 = ctx->film_positive ? (film->d_max[0] - d0) : d0;
        float ds1 = ctx->film_positive ? (film->d_max[1] - d1) : d1;
        float ds2 = ctx->film_positive ? (film->d_max[2] - d2) : d2;
        float c0 = ds0 * ctx->dir_mat[0] + ds1 * ctx->dir_mat[3] + ds2 * ctx->dir_mat[6];
        float c1 = ds0 * ctx->dir_mat[1] + ds1 * ctx->dir_mat[4] + ds2 * ctx->dir_mat[7];
        float c2 = ds0 * ctx->dir_mat[2] + ds1 * ctx->dir_mat[5] + ds2 * ctx->dir_mat[8];
        d0 = spk_interp_hd256((lr0 - c0) * ctx->inv_film_gamma, ctx->dc_film_0, 0u);
        d1 = spk_interp_hd256((lr1 - c1) * ctx->inv_film_gamma, ctx->dc_film_0, 1u);
        d2 = spk_interp_hd256((lr2 - c2) * ctx->inv_film_gamma, ctx->dc_film_0, 2u);
    }

    /* 4. Enlarger spectral projection & print paper development (unless scan_film=1) */
    if (!ctx->scan_film) {
        float rp0 = ctx->preflash_raw[0];
        float rp1 = ctx->preflash_raw[1];
        float rp2 = ctx->preflash_raw[2];
        uint32_t nw = ctx->n_enl_wl;
        for (uint32_t k = 0u; k < nw; ++k) {
            float t = spk_exp2f(d0 * ctx->enl_d[k][0]
                              + d1 * ctx->enl_d[k][1]
                              + d2 * ctx->enl_d[k][2]);
            rp0 += t * ctx->enl_w[k][0];
            rp1 += t * ctx->enl_w[k][1];
            rp2 += t * ctx->enl_w[k][2];
        }
        float lp0 = spk_log10f(spk_maxf(rp0, 0.0f) + 1e-10f);
        float lp1 = spk_log10f(spk_maxf(rp1, 0.0f) + 1e-10f);
        float lp2 = spk_log10f(spk_maxf(rp2, 0.0f) + 1e-10f);
        d0 = spk_interp_hd256(lp0, ctx->dc_print, 0u);
        d1 = spk_interp_hd256(lp1, ctx->dc_print, 1u);
        d2 = spk_interp_hd256(lp2, ctx->dc_print, 2u);
    }

    /* 5. Scanner 81-wavelength spectral integration -> XYZ_view */
    float X = 0.0f, Y = 0.0f, Z = 0.0f;
    uint32_t ns = ctx->n_scn_wl;
    for (uint32_t k = 0u; k < ns; ++k) {
        float t = spk_exp2f(d0 * ctx->scn_d[k][0]
                          + d1 * ctx->scn_d[k][1]
                          + d2 * ctx->scn_d[k][2]);
        X += t * ctx->scn_w[k][0];
        Y += t * ctx->scn_w[k][1];
        Z += t * ctx->scn_w[k][2];
    }

    /* 6. Output Colorimetry + Gamut Compression + Transfer OETF */
    float ro, go, bo;
    if (p->out_mode == SPK_OUT_SRGB) {
        /* Standard 8-bit JPEG / LiveView: XYZ_view -> Linear sRGB -> GC -> sRGB OETF */
        float rgb[3];
        rgb[0] = ctx->out_mat[0] * X + ctx->out_mat[1] * Y + ctx->out_mat[2] * Z;
        rgb[1] = ctx->out_mat[3] * X + ctx->out_mat[4] * Y + ctx->out_mat[5] * Z;
        rgb[2] = ctx->out_mat[6] * X + ctx->out_mat[7] * Y + ctx->out_mat[8] * Z;

        if (p->gc_mode == SPK_GC_OKLCH) {
            spk_gamut_compress_oklch(rgb);
        } else if (p->gc_mode == SPK_GC_ACES_RGC) {
            spk_gamut_compress_aces_rgc(rgb);
        } else {
            rgb[0] = spk_clampf(rgb[0], 0.0f, 1.0f);
            rgb[1] = spk_clampf(rgb[1], 0.0f, 1.0f);
            rgb[2] = spk_clampf(rgb[2], 0.0f, 1.0f);
        }

        ro = spk_encode_srgb(rgb[0]);
        go = spk_encode_srgb(rgb[1]);
        bo = spk_encode_srgb(rgb[2]);
    } else {
        /* 10-bit .HSP HEVC: XYZ_view -> Linear BT.2020 (preserves wide film dye gamut!) */
        float rgb[3];
        rgb[0] = ctx->out_mat_2020[0] * X + ctx->out_mat_2020[1] * Y + ctx->out_mat_2020[2] * Z;
        rgb[1] = ctx->out_mat_2020[3] * X + ctx->out_mat_2020[4] * Y + ctx->out_mat_2020[5] * Z;
        rgb[2] = ctx->out_mat_2020[6] * X + ctx->out_mat_2020[7] * Y + ctx->out_mat_2020[8] * Z;

        /* Hue-preserving negative-channel soft desaturation inside BT.2020 */
        float y2020 = 0.262700f * rgb[0] + 0.678000f * rgb[1] + 0.059300f * rgb[2];
        if (y2020 <= 0.0f) {
            rgb[0] = 0.0f; rgb[1] = 0.0f; rgb[2] = 0.0f;
        } else {
            float mn = spk_minf(rgb[0], spk_minf(rgb[1], rgb[2]));
            if (mn < 0.0f) {
                float s = y2020 / (y2020 - mn);
                rgb[0] = y2020 + (rgb[0] - y2020) * s;
                rgb[1] = y2020 + (rgb[1] - y2020) * s;
                rgb[2] = y2020 + (rgb[2] - y2020) * s;
            }
            if (p->out_mode == SPK_OUT_HLG_SDR) {
                /* SDR-in-HLG: Reinhard soft highlight knee matching spektrafilm (0.7..1.0),
                 * anchored at BT.2408 diffuse white (lin=1.0 -> 75% HLG)! */
                float mx = spk_maxf(rgb[0], spk_maxf(rgb[1], rgb[2]));
                if (mx > 0.7f && p->gc_mode != SPK_GC_OFF) {
                    float mxc = spk_reinhard_knee(mx, 0.7f, 1.0f, 2.2f);
                    float sc = mxc / mx;
                    rgb[0] *= sc; rgb[1] *= sc; rgb[2] *= sc;
                }
                rgb[0] = spk_clampf(rgb[0], 0.0f, 1.0f);
                rgb[1] = spk_clampf(rgb[1], 0.0f, 1.0f);
                rgb[2] = spk_clampf(rgb[2], 0.0f, 1.0f);
            } else {
                /* HDR-Film: Keep skin/midtones (Y <= 0.55) strictly anchored at BT.2408 diffuse,
                 * smoothly expand film speculars (> 0.55) into 75%..100% HLG HDR headroom! */
                if (y2020 > 0.55f) {
                    float ex = (y2020 - 0.55f) * (1.0f / 0.45f);
                    if (ex > 1.5f) ex = 1.5f;
                    float gain = 1.0f + 1.8f * ex * ex;
                    rgb[0] *= gain; rgb[1] *= gain; rgb[2] *= gain;
                }
                float mx = spk_maxf(rgb[0], spk_maxf(rgb[1], rgb[2]));
                if (mx > 3.775f) {
                    float sc = 3.775f / mx;
                    rgb[0] *= sc; rgb[1] *= sc; rgb[2] *= sc;
                }
            }
        }

        ro = spk_encode_hlg(rgb[0]);
        go = spk_encode_hlg(rgb[1]);
        bo = spk_encode_hlg(rgb[2]);
    }

    /* 8. Optional strength blend (0..100%) */
    if (p->strength_pct < 100u) {
        float a = (float)p->strength_pct * 0.01f;
        ro = r_enc + (ro - r_enc) * a;
        go = g_enc + (go - g_enc) * a;
        bo = b_enc + (bo - b_enc) * a;
    }

    out_rgb[0] = spk_clampf(ro, 0.0f, 1.0f);
    out_rgb[1] = spk_clampf(go, 0.0f, 1.0f);
    out_rgb[2] = spk_clampf(bo, 0.0f, 1.0f);
}

#endif /* SPKTR_ENGINE_H */
