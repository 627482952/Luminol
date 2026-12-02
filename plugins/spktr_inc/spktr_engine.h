#ifndef SPKTR_ENGINE_H
#define SPKTR_ENGINE_H

#include "spktr_fmt.h"
#include "spktr_math.h"

/* ============================================================================
 * Portable 81-Wavelength Physical Spectral Simulation Core (spektrafilm v2)
 *
 * Evaluates the exact point-wise physical pipeline (lut_mode=True) in zero-alloc
 * streaming float32 with full upstream andreavolpato/spektrafilm parity:
 *   Input RGB (V-Log / sRGB / HLG) -> Linear -> CAT16 XYZ_ref -> tri2quad
 *   -> 96x96x3 fp16 Hanatos2025 tc_lut (symmetric reflection) -> EV -> log10
 *   -> Film H&D (gamma_factor) + local DIR
 *   -> [Optional Enlarger 81-wl dichroic + independent Preflash + Print s023 CDF morph]
 *   -> Scanner 81-wl CMFS + Viewing Glare -> CAT16 Linear sRGB / BT.2020
 *   -> CIECAM16-UCS / Oklch / ACES-RGC / Off -> sRGB / BT.2408 HLG OETF
 *
 * Shared verbatim between:
 *   1. ARMv7 Cortex-A7 DC-S5 plugin (plugins/spktr.c)
 *   2. Host golden-reference numerical verification test (tests/test_spktr_accuracy.c)
 * ============================================================================ */

#if defined(__GNUC__) && !defined(__clang__)
#define SPK_NOINLINE     __attribute__((noinline))
#define SPK_HOT_NOINLINE __attribute__((optimize("O2"), noinline))
#elif defined(__clang__)
#define SPK_NOINLINE     __attribute__((noinline))
#define SPK_HOT_NOINLINE __attribute__((noinline))
#else
#define SPK_NOINLINE
#define SPK_HOT_NOINLINE
#endif

#define SPK_GC_CAM16UCS 0u
#define SPK_GC_OKLCH    1u
#define SPK_GC_ACES_RGC 2u
#define SPK_GC_OFF      3u

#define SPK_OUT_SRGB    0u /* 8-bit JPEG / LiveView: Linear sRGB + sRGB OETF */
#define SPK_OUT_HLG_SDR 1u /* 10-bit .HSP HEVC: Linear BT.2020 + BT.2408 75% HLG OETF */
#define SPK_OUT_HLG_HDR 2u /* 10-bit .HSP HEVC: Linear BT.2020 + HDR specular roll-in HLG */

#define SPK_CAM16_NJ    32u
#define SPK_CAM16_NH    64u
#define SPK_WL_PAD      ((SPK_WL_N + 3u) & ~3u) /* 84: 4-lane NEON aligned */

typedef struct {
    uint8_t  input_cs;              /* 0=V-Log(V-Gamut), 1=sRGB/709, 2=HLG(Rec2020) */
    uint8_t  scan_film;             /* 0=Neg->Print->Scan, 1=Direct film/slide scan */
    uint8_t  gc_mode;               /* 0=CAM16-UCS, 1=Oklch, 2=ACES-RGC, 3=Off */
    uint8_t  strength_pct;          /* 0..100 overall LUT blend strength */

    int16_t  ev_x10;                /* Film exposure compensation EV * 10 (-30..+30) */
    int16_t  film_gamma_x100;       /* Film push/pull gamma * 100 (50..200, default 100) */
    int16_t  dir_pct;               /* DIR couplers strength % of stock default (0..200, def 100) */
    int16_t  y_shift;               /* Enlarger yellow CC filter shift (-60..+60) */
    int16_t  m_shift;               /* Enlarger magenta CC filter shift (-60..+60) */
    int16_t  print_exp_x10;         /* Print exposure EV * 10 (-20..+20, default 0) */
    int16_t  preflash_pct;          /* Print preflash exposure * 1000 (0..200 -> 0..0.20) */
    int16_t  print_gamma_x100;      /* Print s023 morph global gamma * 100 (50..200, def 100) */
    int16_t  dev_exhaust_pct;       /* Print developer exhaustion % (0..100, default 0) */
    int16_t  sdr_stops_x10;         /* SDR highlight headroom stops*10 (when input_cs==1, def 0) */

    uint8_t  out_mode;              /* 0=sRGB, 1=HLG_SDR(BT.2020), 2=HLG_HDR(BT.2020) */
    uint8_t  print_exp_comp;        /* 1=compensate print exp for film EV (default 1), 0=off */
    int16_t  glare_x100;            /* Print viewing glare % * 100 (default 3 = 0.03%) */
    int16_t  print_gamma_fast_x100; /* Print s023 fast-layer gamma * 100 (default 100) */
    int16_t  print_gamma_slow_x100; /* Print s023 mid+slow-layer gamma * 100 (default 100) */
    int16_t  preflash_y_shift;      /* Preflash yellow CC filter shift (default 0) */
    int16_t  preflash_m_shift;      /* Preflash magenta CC filter shift (default 0) */
    uint16_t film_fmt_mm_x10;       /* Film format width mm * 10 (default 350 = 35.0mm) */
    uint16_t pad_p;
} SpkBakeParams;

/* Compact precomputed per-bake context (~15.1 KB static BSS, zero heap!) */
typedef struct {
    float    in_mat[9];                          /* Input Linear RGB -> XYZ_ref */
    float    out_mat[9];                         /* XYZ_view -> Linear sRGB (D65) */
    float    out_mat_2020[9];                    /* XYZ_view -> Linear BT.2020 (D65) */
    float    view_illum_xyz[3];                  /* Normalized viewing illuminant XYZ (Glare) */
    float    ev_gain;                            /* 2^(ev_x10 / 10) */
    float    sdr_gain;                           /* 1.0 for V-Log, 0.18*2^stops for SDR */
    float    film_gamma;                         /* Film push/pull gamma_factor (>1 = steeper) */
    float    cam16_jp_white;                     /* CAM16-UCS Jp of D65 white (~100.0) */

    float    dc_film_0[SPK_CURVE_N][3];          /* Pre-DIR film H&D curves */
    float    dir_mat[9];                         /* Scaled 3x3 DIR matrix */
    uint8_t  dir_active;
    uint8_t  film_positive;
    uint8_t  scan_film;
    uint8_t  pad0;

    float    dc_print[SPK_CURVE_N][3];           /* Morphed print H&D curves */

    /* Compacted SoA valid-wavelength integration tables (4-lane NEON aligned, tail zero-padded) */
    uint32_t n_enl_wl;
    float    enl_d[3][SPK_WL_PAD];               /* Film -log2(10)*ch_dens */
    float    enl_w[3][SPK_WL_PAD];               /* base_trans * L_filt * print_sens * mid_factor * p_exp */
    float    preflash_raw[3];

    uint32_t n_scn_wl;
    float    scn_d[3][SPK_WL_PAD];               /* Media -log2(10)*ch_dens */
    float    scn_w[3][SPK_WL_PAD];               /* base_trans * L_view * CMFS / norm_y */

    /* Precomputed CIECAM16-UCS Cp_max(Jp, h) gamut boundary table (Q8: Cp_max * 256) */
    uint16_t cam16_cmax[SPK_CAM16_NJ][SPK_CAM16_NH];

    /* Physical per-stock+print grain std dev LUTs indexed by output Y [0..255] (Q4: 16 = 1.0 level) */
    uint8_t  grain_y_sig[256];
    uint8_t  grain_cb_sig[256];
    uint8_t  grain_cr_sig[256];
    /* Scratch space for spk_build_grain_tables() (keeps CDU auto-rebake stack tiny!) */
    uint16_t grain_tmp[4][17];
} SpkBakeCtx;

static inline void spk_default_params(SpkBakeParams *p) {
    p->input_cs              = 0u;              /* 0=V-Log(V-Gamut), 1=sRGB/709, 2=HLG(Rec2020) */
    p->scan_film             = 0u;
    p->gc_mode               = SPK_GC_CAM16UCS; /* Upstream default: CIECAM16-UCS */
    p->strength_pct          = 100u;
    p->ev_x10                = 0;
    p->film_gamma_x100       = 100;
    p->dir_pct               = 100;
    p->y_shift               = 0;
    p->m_shift               = 0;
    p->print_exp_x10         = 0;
    p->preflash_pct          = 0;
    p->print_gamma_x100      = 100;
    p->dev_exhaust_pct       = 0;
    p->sdr_stops_x10         = 0;               /* 0 = exact 1:1 linear (0.18 -> 0.18) */
    p->out_mode              = SPK_OUT_SRGB;
    p->print_exp_comp        = 1u;              /* Upstream default: True */
    p->glare_x100            = 3;               /* Upstream default: 0.03% viewing glare */
    p->print_gamma_fast_x100 = 100;
    p->print_gamma_slow_x100 = 100;
    p->preflash_y_shift      = 0;
    p->preflash_m_shift      = 0;
    p->film_fmt_mm_x10       = 350u;            /* 35.0 mm full-frame */
    p->pad_p                 = 0u;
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
    /* Scale so 75% HLG (0.2649 linear in [0,1]) maps to ~1.0 diffuse white (3.775x) */
    return e * 3.775f;
}

static inline float spk_encode_vlog(float lin) {
    /* Exact inverse of spk_decode_vlog() (Panasonic V-Log OETF) */
    if (lin <= 0.0f) return 0.125f;
    if (lin < 0.01f) return 5.6f * lin + 0.125f;
    float v = 0.241514f * spk_log10f(lin + 0.00873f) + 0.598206f;
    return spk_clampf(v, 0.0f, 1.0f);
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
 * Uniform-Grid 256-Point H&D Lookup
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
 * 2D Hanatos2025 log2(tc_lut) (96x96x3 fp16) Mitchell-Netravali 4x4 Bicubic
 * with Symmetric Reflection Boundary (exact match to fast_interp_lut.py)
 * ============================================================================ */

static inline void spk_mitchell_weights(float t, float w[4]) {
    /* Mitchell-Netravali B=1/3, C=1/3 */
    float t2 = t * t;
    float t3 = t2 * t;
    w[0] = (1.0f / 18.0f) * (-7.0f * t3 + 15.0f * t2 - 9.0f * t + 1.0f);
    w[1] = (1.0f / 18.0f) * (21.0f * t3 - 36.0f * t2 + 16.0f);
    w[2] = (1.0f / 18.0f) * (-21.0f * t3 + 27.0f * t2 + 9.0f * t + 1.0f);
    w[3] = (1.0f / 18.0f) * (7.0f * t3 - 6.0f * t2);
}

static inline int32_t spk_reflect_idx(int32_t idx, int32_t n) {
    if (idx < 0) return -idx;
    if (idx >= n) return 2 * (n - 1) - idx;
    return idx;
}

static inline void spk_sample_tc_cubic(const uint16_t *tc_fp16, float tx, float ty, float out[3]) {
    const int32_t N = (int32_t)SPK_TC_N;
    float fx = spk_clampf(tx, 0.0f, 1.0f) * (float)(N - 1);
    float fy = spk_clampf(ty, 0.0f, 1.0f) * (float)(N - 1);
    int32_t ix = (int32_t)fx;
    int32_t iy = (int32_t)fy;
    if (ix >= N - 1) ix = N - 2;
    if (iy >= N - 1) iy = N - 2;
    float wx[4], wy[4];
    spk_mitchell_weights(fx - (float)ix, wx);
    spk_mitchell_weights(fy - (float)iy, wy);

    float acc[3] = { 0.0f, 0.0f, 0.0f };
    for (int32_t j = 0; j < 4; ++j) {
        int32_t rx = spk_reflect_idx(ix + j - 1, N);
        float w_row = wx[j];
        const uint16_t *row_p = tc_fp16 + ((uint32_t)rx * SPK_TC_N * 3u);
        for (int32_t k = 0; k < 4; ++k) {
            int32_t ry = spk_reflect_idx(iy + k - 1, N);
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
    spk_sample_tc_cubic(tc_fp16, tx, ty, raw_u);
    out_raw[0] = raw_u[0] * s;
    out_raw[1] = raw_u[1] * s;
    out_raw[2] = raw_u[2] * s;
}

/* ============================================================================
 * Standard D65 RGB <-> XYZ Matrices (sRGB & ITU-R BT.2020)
 * ============================================================================ */

static inline void spk_rgb_to_xyz_d65(const float rgb[3], float xyz[3], int is_2020) {
    if (!is_2020) {
        xyz[0] = 0.412390799f * rgb[0] + 0.357584339f * rgb[1] + 0.180480788f * rgb[2];
        xyz[1] = 0.212639006f * rgb[0] + 0.715168679f * rgb[1] + 0.072192315f * rgb[2];
        xyz[2] = 0.019330819f * rgb[0] + 0.119194780f * rgb[1] + 0.950532152f * rgb[2];
    } else {
        xyz[0] = 0.636958048f * rgb[0] + 0.144616904f * rgb[1] + 0.168880975f * rgb[2];
        xyz[1] = 0.262700212f * rgb[0] + 0.677998072f * rgb[1] + 0.059301716f * rgb[2];
        xyz[2] =                         0.028072693f * rgb[1] + 1.060985058f * rgb[2];
    }
}

static inline void spk_xyz_d65_to_rgb(const float xyz[3], float rgb[3], int is_2020) {
    if (!is_2020) {
        rgb[0] =  3.240969942f * xyz[0] - 1.537383178f * xyz[1] - 0.498610760f * xyz[2];
        rgb[1] = -0.969243636f * xyz[0] + 1.875967502f * xyz[1] + 0.041555057f * xyz[2];
        rgb[2] =  0.055630080f * xyz[0] - 0.203976959f * xyz[1] + 1.056971514f * xyz[2];
    } else {
        rgb[0] =  1.716651188f * xyz[0] - 0.355670784f * xyz[1] - 0.253366281f * xyz[2];
        rgb[1] = -0.666684352f * xyz[0] + 1.616481237f * xyz[1] + 0.015768546f * xyz[2];
        rgb[2] =  0.017639857f * xyz[0] - 0.042770613f * xyz[1] + 0.942103121f * xyz[2];
    }
}

/* ============================================================================
 * Exact Li & Luo (2017) CIECAM16-UCS Forward & Inverse
 * Viewing conditions (upstream utils/gamut_compression.py):
 *   L_A = 64.0 cd/m^2, Y_b = 20.0, c = 0.69, N_c = 1.0, F = 1.0,
 *   D65 XYZ_w = {0.950455927, 1.0, 1.08905775} scaled by 100 (Y_w = 100, n = 0.2)
 * ============================================================================ */

static inline float spk_cam16_pa_fwd(float vc) {
    /* F_L / 100 = 0.00683990385f */
    float av = (vc < 0.0f) ? -vc : vc;
    float t  = spk_powf(0.00683990385f * av, 0.42f);
    float r  = (400.0f * t) / (t + 27.13f);
    return ((vc < 0.0f) ? -r : r) + 0.1f;
}

static inline int spk_cam16_pa_inv(float va, float *out_vc) {
    /* 100 / F_L = 146.20088565f, 1 / 0.42 = 2.380952381f */
    float vm  = va - 0.1f;
    float avm = (vm < 0.0f) ? -vm : vm;
    if (avm >= 399.99f) return 0;
    float x = (27.13f * avm) / (400.0f - avm);
    float v = 146.20088565f * spk_powf(x, 2.380952381f);
    *out_vc = (vm < 0.0f) ? -v : v;
    return 1;
}

/* XYZ (Y=1 diffuse white) -> CAM16-UCS (Jp, ap, bp) */
static inline void spk_xyz_to_cam16ucs(const float xyz[3], float jab[3]) {
    /* Scale XYZ to Y_w = 100 */
    float X = xyz[0] * 100.0f;
    float Y = xyz[1] * 100.0f;
    float Z = xyz[2] * 100.0f;

    /* M16 * XYZ */
    float R =  0.401288f * X + 0.650173f * Y - 0.051461f * Z;
    float G = -0.250268f * X + 1.204414f * Y + 0.045854f * Z;
    float B = -0.002079f * X + 0.048952f * Y + 0.953127f * Z;

    /* Chromatic adaptation (D65, L_A=64, F=1.0 -> D=0.91223634) */
    float Rc = R * 1.022877028f;
    float Gc = G * 0.985207478f;
    float Bc = B * 0.928545059f;

    /* Post-adaptation nonlinear response compression */
    float Ra = spk_cam16_pa_fwd(Rc);
    float Ga = spk_cam16_pa_fwd(Gc);
    float Ba = spk_cam16_pa_fwd(Bc);

    /* Achromatic response A (N_bb = 1.000304005, A_w = 37.169075302) */
    float A = (2.0f * Ra + Ga + 0.05f * Ba - 0.305f) * 1.000304005f;
    if (A <= 0.0f) {
        jab[0] = 0.0f; jab[1] = 0.0f; jab[2] = 0.0f;
        return;
    }

    /* Lightness J = 100 * (A / A_w)^(c * z), c*z = 1.329777381 */
    float J  = 100.0f * spk_powf(A * (1.0f / 37.169075302f), 1.329777381f);
    float Jp = (1.7f * J) / (1.0f + 0.007f * J);

    /* Opponent responses (a, b) */
    float a = Ra - (12.0f / 11.0f) * Ga + (1.0f / 11.0f) * Ba;
    float b = (1.0f / 9.0f) * (Ra + Ga - 2.0f * Ba);
    float r = spk_sqrtf(a * a + b * b);
    float u = Ra + Ga + 1.05f * Ba;

    if (r <= 1e-10f || u <= 1e-6f) {
        jab[0] = Jp; jab[1] = 0.0f; jab[2] = 0.0f;
        return;
    }

    float cos_h = a / r;
    float sin_h = b / r;
    /* cos(h + 2.0 rad) = cos(h)*cos(2) - sin(h)*sin(2) */
    float e_t = 0.25f * (cos_h * (-0.4161468365f) - sin_h * 0.9092974268f + 3.8f);
    /* t_fac = (50000 / 13) * N_c * N_cb = 3847.323094459 */
    float t   = (3847.323094459f * e_t * r) / u;
    /* alpha_fac = (1.64 - 0.29^0.2)^0.73 = 0.895217885, F_L^0.25 = 0.909415808 */
    float alpha = spk_powf(t, 0.9f) * 0.895217885f;
    float C     = alpha * spk_sqrtf(J * 0.01f);
    float M     = C * 0.909415808f;
    float Mp    = spk_logf(1.0f + 0.0228f * M) * (1.0f / 0.0228f);

    jab[0] = Jp;
    jab[1] = Mp * cos_h;
    jab[2] = Mp * sin_h;
}

/* CAM16-UCS (Jp, ap, bp) -> XYZ (Y=1 diffuse white). Returns 1 on valid domain, 0 if pole/OOG. */
static inline int spk_cam16ucs_to_xyz(float Jp, float ap, float bp, float xyz[3]) {
    if (Jp <= 0.0f) {
        xyz[0] = 0.0f; xyz[1] = 0.0f; xyz[2] = 0.0f;
        return 1;
    }
    float j_den = 1.7f - 0.007f * Jp;
    if (j_den <= 1e-5f) return 0;
    float J = Jp / j_den;

    /* A = A_w * (J / 100)^(1 / (c * z)), inv_c_z = 0.752005572 */
    float A  = 37.169075302f * spk_powf(J * 0.01f, 0.752005572f);
    float p2 = A * (1.0f / 1.000304005f) + 0.305f;

    float Mp = spk_sqrtf(ap * ap + bp * bp);
    float a = 0.0f, b = 0.0f;
    if (Mp > 1e-10f) {
        float cos_h = ap / Mp;
        float sin_h = bp / Mp;
        float M = (spk_expf(0.0228f * Mp) - 1.0f) * (1.0f / 0.0228f);
        float C = M * (1.0f / 0.909415808f);
        float alpha = C / spk_sqrtf(J * 0.01f);
        float t = spk_powf(alpha * (1.0f / 0.895217885f), 1.0f / 0.9f);
        float e_t = 0.25f * (cos_h * (-0.4161468365f) - sin_h * 0.9092974268f + 3.8f);
        float p1  = 3847.323094459f * e_t;
        float denom = 23.0f * p1 + t * (11.0f * cos_h + 108.0f * sin_h);
        if (denom <= 1e-5f) return 0;
        float r = (23.0f * p2 * t) / denom;
        a = r * cos_h;
        b = r * sin_h;
    }

    float Ra = (460.0f * p2 + 451.0f * a + 288.0f * b) * (1.0f / 1403.0f);
    float Ga = (460.0f * p2 - 891.0f * a - 261.0f * b) * (1.0f / 1403.0f);
    float Ba = (460.0f * p2 - 220.0f * a - 6300.0f * b) * (1.0f / 1403.0f);

    float Rc, Gc, Bc;
    if (!spk_cam16_pa_inv(Ra, &Rc)) return 0;
    if (!spk_cam16_pa_inv(Ga, &Gc)) return 0;
    if (!spk_cam16_pa_inv(Ba, &Bc)) return 0;

    /* Un-adapt (1 / D_RGB) */
    float R = Rc * 0.977634626f;
    float G = Gc * 1.015014626f;
    float B = Bc * 1.076953661f;

    /* M16^{-1} * RGB, scaled back to Y=1 */
    xyz[0] = ( 1.862067855f * R - 1.011254631f * G + 0.149186775f * B) * 0.01f;
    xyz[1] = ( 0.387526543f * R + 0.621447442f * G - 0.008973985f * B) * 0.01f;
    xyz[2] = (-0.015841499f * R - 0.034122938f * G + 1.049964437f * B) * 0.01f;
    return 1;
}

/* ============================================================================
 * Output Gamut Compression (CIECAM16-UCS, Oklch, ACES-RGC v1.3)
 * ============================================================================ */

static inline float spk_reinhard_knee(float d, float t, float lim, float p) {
    if (d <= t) return d;
    float s = lim - t;
    float n = (d - t) / s;
    float np = spk_powf(n, p);
    return t + s * n / spk_powf(1.0f + np, 1.0f / p);
}

/* Precompute CIECAM16-UCS Cp_max[32][64] boundary table for sRGB or BT.2020 */
static SPK_NOINLINE void spk_build_cam16_table(SpkBakeCtx *ctx, int is_2020) {
    static const float D65_W[3] = { 0.950455927f, 1.0f, 1.08905775f };
    float jab_w[3];
    spk_xyz_to_cam16ucs(D65_W, jab_w);
    ctx->cam16_jp_white = jab_w[0];

    for (uint32_t ih = 0u; ih < SPK_CAM16_NH; ++ih) {
        ctx->cam16_cmax[0][ih] = 0u;
        float h = -SPK_PI + (float)ih * (SPK_TWO_PI / (float)SPK_CAM16_NH);
        float sin_h, cos_h;
        spk_sincosf(h, &sin_h, &cos_h);

        for (uint32_t ij = 1u; ij < SPK_CAM16_NJ; ++ij) {
            float jp = (float)ij * (105.0f / (float)(SPK_CAM16_NJ - 1u));
            float lo = 0.0f, hi = 150.0f;
            for (uint32_t it = 0u; it < 14u; ++it) {
                float mid = 0.5f * (lo + hi);
                float xyz[3], rgb[3];
                if (spk_cam16ucs_to_xyz(jp, mid * cos_h, mid * sin_h, xyz)) {
                    spk_xyz_d65_to_rgb(xyz, rgb, is_2020);
                    if (rgb[0] >= -1e-6f && rgb[0] <= 1.000001f &&
                        rgb[1] >= -1e-6f && rgb[1] <= 1.000001f &&
                        rgb[2] >= -1e-6f && rgb[2] <= 1.000001f) {
                        lo = mid;
                    } else {
                        hi = mid;
                    }
                } else {
                    hi = mid;
                }
            }
            uint32_t q = (uint32_t)(lo * 256.0f + 0.5f);
            if (q > 65535u) q = 65535u;
            ctx->cam16_cmax[ij][ih] = (uint16_t)q;
        }
    }
}

static SPK_NOINLINE void spk_gamut_compress_cam16ucs(const SpkBakeCtx *ctx, float rgb[3], int is_2020) {
    float xyz[3], jab[3];
    spk_rgb_to_xyz_d65(rgb, xyz, is_2020);
    spk_xyz_to_cam16ucs(xyz, jab);

    float jp = jab[0];
    float ap = jab[1];
    float bp = jab[2];

    if (jp <= 0.0f) {
        rgb[0] = 0.0f; rgb[1] = 0.0f; rgb[2] = 0.0f;
        return;
    }

    /* One-sided Reinhard lightness roll-off (0.7, 1.0, 2.2) normalized by cam16_jp_white */
    float jw = (ctx->cam16_jp_white > 1.0f) ? ctx->cam16_jp_white : 100.0f;
    float jn = spk_reinhard_knee(jp / jw, 0.7f, 1.0f, 2.2f);
    jp = jn * jw;

    float cp = spk_sqrtf(ap * ap + bp * bp);
    if (cp > 1e-6f) {
        /* Bilinear lookup of Cp_max(Jp, h) with smooth periodic wrap at +/-pi */
        float h   = spk_atan2f(bp, ap);
        float h_f = (h + SPK_PI) * ((float)SPK_CAM16_NH * SPK_INV_2PI);
        int32_t h_fl = (int32_t)h_f;
        if (h_f < (float)h_fl) h_fl -= 1;
        float h_frac = h_f - (float)h_fl;
        uint32_t h_lo = (uint32_t)(h_fl & (int32_t)(SPK_CAM16_NH - 1u));
        uint32_t h_hi = (h_lo + 1u) & (SPK_CAM16_NH - 1u);

        float jp_f = spk_clampf(jp, 0.0f, 105.0f) * ((float)(SPK_CAM16_NJ - 1u) / 105.0f);
        uint32_t j_lo = (uint32_t)jp_f;
        if (j_lo >= SPK_CAM16_NJ - 1u) {
            j_lo = SPK_CAM16_NJ - 2u;
            jp_f = (float)(SPK_CAM16_NJ - 1u);
        }
        uint32_t j_hi = j_lo + 1u;
        float j_frac = jp_f - (float)j_lo;

        float c00 = (float)ctx->cam16_cmax[j_lo][h_lo];
        float c01 = (float)ctx->cam16_cmax[j_lo][h_hi];
        float c10 = (float)ctx->cam16_cmax[j_hi][h_lo];
        float c11 = (float)ctx->cam16_cmax[j_hi][h_hi];
        float c0  = c00 + (c01 - c00) * h_frac;
        float c1  = c10 + (c11 - c10) * h_frac;
        float cp_max = (c0 + (c1 - c0) * j_frac) * (1.0f / 256.0f);

        if (cp_max > 1e-6f) {
            /* Reinhard chroma knee (0.0, 1.0, 6.0): d' = d / (1 + d^6)^(1/6) */
            float d  = cp / cp_max;
            float d2 = d * d;
            float d6 = d2 * d2 * d2;
            float dp = d / spk_powf(1.0f + d6, 1.0f / 6.0f);
            float sc = (dp * cp_max) / cp;
            ap *= sc;
            bp *= sc;
        } else {
            ap = 0.0f;
            bp = 0.0f;
        }
    }

    if (!spk_cam16ucs_to_xyz(jp, ap, bp, xyz)) {
        spk_cam16ucs_to_xyz(jp, 0.0f, 0.0f, xyz);
    }
    spk_xyz_d65_to_rgb(xyz, rgb, is_2020);
    rgb[0] = spk_clampf(rgb[0], 0.0f, 1.0f);
    rgb[1] = spk_clampf(rgb[1], 0.0f, 1.0f);
    rgb[2] = spk_clampf(rgb[2], 0.0f, 1.0f);
}

static inline void spk_oklab_to_rgb(float L, float a, float b, float rgb[3], int is_2020) {
    float l_ = L + 0.3963377922f * a + 0.2158037581f * b;
    float m_ = L - 0.1055613423f * a - 0.0638541748f * b;
    float s_ = L - 0.0894841821f * a - 1.2914855379f * b;
    float l  = l_ * l_ * l_;
    float m  = m_ * m_ * m_;
    float s  = s_ * s_ * s_;
    float xyz[3];
    xyz[0] =  1.2270138511f * l - 0.5577999807f * m + 0.2812561490f * s;
    xyz[1] = -0.0405801784f * l + 1.1122568696f * m - 0.0716766787f * s;
    xyz[2] = -0.0763812845f * l - 0.4214819784f * m + 1.5861632204f * s;
    spk_xyz_d65_to_rgb(xyz, rgb, is_2020);
}

static SPK_NOINLINE void spk_gamut_compress_oklch(float rgb[3], int is_2020) {
    /* Linear RGB (sRGB or BT.2020) -> XYZ -> Oklab */
    float xyz[3];
    spk_rgb_to_xyz_d65(rgb, xyz, is_2020);
    float l = 0.8189330101f * xyz[0] + 0.3618667424f * xyz[1] - 0.1288597137f * xyz[2];
    float m = 0.0329845436f * xyz[0] + 0.9293118715f * xyz[1] + 0.0361456387f * xyz[2];
    float s = 0.0482003018f * xyz[0] + 0.2643662691f * xyz[1] + 0.6338517070f * xyz[2];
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
        /* Exact sRGB/BT.2020 cube boundary C_max(Lc, da, db) via 12-step bisection */
        float lo = 0.0f, hi = 0.50f;
        for (uint32_t it = 0u; it < 12u; ++it) {
            float mid = 0.5f * (lo + hi);
            float t[3];
            spk_oklab_to_rgb(Lc, mid * da, mid * db, t, is_2020);
            if (t[0] >= -1e-6f && t[0] <= 1.000001f &&
                t[1] >= -1e-6f && t[1] <= 1.000001f &&
                t[2] >= -1e-6f && t[2] <= 1.000001f) {
                lo = mid;
            } else {
                hi = mid;
            }
        }
        float c_max = lo;
        if (c_max > 1e-6f) {
            /* Exact spektrafilm Reinhard chroma knee (0.0, 1.0, 6.0): d' = d / (1 + d^6)^(1/6) */
            float d  = C / c_max;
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
    spk_oklab_to_rgb(Lc, a, b, rgb, is_2020);
    rgb[0] = spk_clampf(rgb[0], 0.0f, 1.0f);
    rgb[1] = spk_clampf(rgb[1], 0.0f, 1.0f);
    rgb[2] = spk_clampf(rgb[2], 0.0f, 1.0f);
}

static SPK_NOINLINE void spk_gamut_compress_aces_rgc(float rgb[3]) {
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
 * s023 Print Density-Curve Morphing (Coupled Fast/Slow Gamma + Gumbel Exhaustion)
 * ============================================================================ */

static float spk_eval_morph_ch(float x, const float ctr[3], const float amp[3],
                               const float sig[3], int is_pos, float gumbel_mix) {
    /* _GUMBEL_LOCATION = -ln(ln(2)) = 0.36651292, 1/_GUMBEL_WIDTH = 1.15110410 */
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

static SPK_NOINLINE void spk_build_print_curves(SpkBakeCtx *ctx, const SpkPrintFile *pr,
                                                const SpkBakeParams *p) {
    if (p->print_gamma_x100 == 100 && p->print_gamma_fast_x100 == 100 &&
        p->print_gamma_slow_x100 == 100 && p->dev_exhaust_pct == 0) {
        for (uint32_t i = 0u; i < SPK_CURVE_N; ++i) {
            ctx->dc_print[i][0] = pr->density_curves[i][0];
            ctx->dc_print[i][1] = pr->density_curves[i][1];
            ctx->dc_print[i][2] = pr->density_curves[i][2];
        }
        return;
    }

    float gamma      = spk_clampf((float)p->print_gamma_x100 * 0.01f, 0.25f, 4.0f);
    float gamma_fast = spk_clampf((float)p->print_gamma_fast_x100 * 0.01f, 0.25f, 4.0f);
    float gamma_slow = spk_clampf((float)p->print_gamma_slow_x100 * 0.01f, 0.25f, 4.0f);
    float g_fast     = gamma * gamma_fast;
    float g_slow     = gamma * gamma_slow; /* g_mid = g_slow per morph_curves.py:217-218 */
    float gmix       = spk_clampf((float)p->dev_exhaust_pct * 0.01f, 0.0f, 1.0f);
    int is_pos       = (pr->flags & SPK_FLAG_POSITIVE) ? 1 : 0;

    for (uint32_t ch = 0u; ch < 3u; ++ch) {
        /* Sort (i_fast, i_mid, i_slow) by ascending model_centers[ch] */
        uint32_t ord[3] = { 0u, 1u, 2u };
        if (pr->model_centers[ch][ord[0]] > pr->model_centers[ch][ord[1]]) {
            uint32_t t = ord[0]; ord[0] = ord[1]; ord[1] = t;
        }
        if (pr->model_centers[ch][ord[1]] > pr->model_centers[ch][ord[2]]) {
            uint32_t t = ord[1]; ord[1] = ord[2]; ord[2] = t;
        }
        if (pr->model_centers[ch][ord[0]] > pr->model_centers[ch][ord[1]]) {
            uint32_t t = ord[0]; ord[0] = ord[1]; ord[1] = t;
        }
        uint32_t i_fast = ord[0];
        uint32_t i_mid  = ord[1];
        uint32_t i_slow = ord[2];

        float ctr[3], amp[3], sig[3];
        for (uint32_t l = 0u; l < 3u; ++l) {
            ctr[l] = pr->model_centers[ch][l];
            amp[l] = pr->model_amplitudes[ch][l];
            sig[l] = pr->model_sigmas[ch][l];
        }
        ctr[i_fast] /= g_fast; sig[i_fast] = spk_maxf(sig[i_fast] / g_fast, 0.05f);
        ctr[i_mid]  /= g_slow; sig[i_mid]  = spk_maxf(sig[i_mid]  / g_slow, 0.05f);
        ctr[i_slow] /= g_slow; sig[i_slow] = spk_maxf(sig[i_slow] / g_slow, 0.05f);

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
 * Post-Film-Density Spectral Evaluation (Print + Scanner + Glare + GC + OETF)
 * Shared by spk_eval_rgb() and spk_build_grain_tables()
 * ============================================================================ */

static SPK_HOT_NOINLINE void spk_eval_density_to_rgb(const SpkBakeCtx *ctx, const SpkBakeParams *p,
                                                 float d0, float d1, float d2, float out_rgb[3]) {
    /* 1. Enlarger spectral projection & print paper development (unless scan_film=1) */
    if (!ctx->scan_film) {
        float rp0 = ctx->preflash_raw[0];
        float rp1 = ctx->preflash_raw[1];
        float rp2 = ctx->preflash_raw[2];
        uint32_t nw = ctx->n_enl_wl;
#ifdef __ARM_NEON
        float32x4_t vr0 = vdupq_n_f32(0.0f), vr1 = vdupq_n_f32(0.0f), vr2 = vdupq_n_f32(0.0f);
        for (uint32_t k = 0u; k < nw; k += 4u) {
            float32x4_t e = vmulq_n_f32(vld1q_f32(&ctx->enl_d[0][k]), d0);
            e = vmlaq_n_f32(e, vld1q_f32(&ctx->enl_d[1][k]), d1);
            e = vmlaq_n_f32(e, vld1q_f32(&ctx->enl_d[2][k]), d2);
            float32x4_t t = spk_exp2q_f32(e);
            vr0 = vmlaq_f32(vr0, t, vld1q_f32(&ctx->enl_w[0][k]));
            vr1 = vmlaq_f32(vr1, t, vld1q_f32(&ctx->enl_w[1][k]));
            vr2 = vmlaq_f32(vr2, t, vld1q_f32(&ctx->enl_w[2][k]));
        }
        float32x2_t p0 = vpadd_f32(vget_low_f32(vr0), vget_high_f32(vr0));
        float32x2_t p1 = vpadd_f32(vget_low_f32(vr1), vget_high_f32(vr1));
        float32x2_t p2 = vpadd_f32(vget_low_f32(vr2), vget_high_f32(vr2));
        rp0 += vget_lane_f32(p0, 0) + vget_lane_f32(p0, 1);
        rp1 += vget_lane_f32(p1, 0) + vget_lane_f32(p1, 1);
        rp2 += vget_lane_f32(p2, 0) + vget_lane_f32(p2, 1);
#else
        for (uint32_t k = 0u; k < nw; ++k) {
            float t = spk_exp2f(d0 * ctx->enl_d[0][k]
                              + d1 * ctx->enl_d[1][k]
                              + d2 * ctx->enl_d[2][k]);
            rp0 += t * ctx->enl_w[0][k];
            rp1 += t * ctx->enl_w[1][k];
            rp2 += t * ctx->enl_w[2][k];
        }
#endif
        float lp0 = spk_log10f(spk_maxf(rp0, 0.0f) + 1e-10f);
        float lp1 = spk_log10f(spk_maxf(rp1, 0.0f) + 1e-10f);
        float lp2 = spk_log10f(spk_maxf(rp2, 0.0f) + 1e-10f);
        d0 = spk_interp_hd256(lp0, ctx->dc_print, 0u);
        d1 = spk_interp_hd256(lp1, ctx->dc_print, 1u);
        d2 = spk_interp_hd256(lp2, ctx->dc_print, 2u);
    }

    /* 2. Scanner 81-wavelength spectral integration -> XYZ_view */
    float X = 0.0f, Y = 0.0f, Z = 0.0f;
    uint32_t ns = ctx->n_scn_wl;
#ifdef __ARM_NEON
    float32x4_t vX = vdupq_n_f32(0.0f), vY = vdupq_n_f32(0.0f), vZ = vdupq_n_f32(0.0f);
    for (uint32_t k = 0u; k < ns; k += 4u) {
        float32x4_t e = vmulq_n_f32(vld1q_f32(&ctx->scn_d[0][k]), d0);
        e = vmlaq_n_f32(e, vld1q_f32(&ctx->scn_d[1][k]), d1);
        e = vmlaq_n_f32(e, vld1q_f32(&ctx->scn_d[2][k]), d2);
        float32x4_t t = spk_exp2q_f32(e);
        vX = vmlaq_f32(vX, t, vld1q_f32(&ctx->scn_w[0][k]));
        vY = vmlaq_f32(vY, t, vld1q_f32(&ctx->scn_w[1][k]));
        vZ = vmlaq_f32(vZ, t, vld1q_f32(&ctx->scn_w[2][k]));
    }
    float32x2_t px = vpadd_f32(vget_low_f32(vX), vget_high_f32(vX));
    float32x2_t py = vpadd_f32(vget_low_f32(vY), vget_high_f32(vY));
    float32x2_t pz = vpadd_f32(vget_low_f32(vZ), vget_high_f32(vZ));
    X = vget_lane_f32(px, 0) + vget_lane_f32(px, 1);
    Y = vget_lane_f32(py, 0) + vget_lane_f32(py, 1);
    Z = vget_lane_f32(pz, 0) + vget_lane_f32(pz, 1);
#else
    for (uint32_t k = 0u; k < ns; ++k) {
        float t = spk_exp2f(d0 * ctx->scn_d[0][k]
                          + d1 * ctx->scn_d[1][k]
                          + d2 * ctx->scn_d[2][k]);
        X += t * ctx->scn_w[0][k];
        Y += t * ctx->scn_w[1][k];
        Z += t * ctx->scn_w[2][k];
    }
#endif

    /* 3. Print viewing glare (model/glare.py, default 0.03% of viewing illuminant XYZ) */
    if (!ctx->scan_film && p->glare_x100 > 0) {
        float gl = (float)p->glare_x100 * 0.0001f;
        X += gl * ctx->view_illum_xyz[0];
        Y += gl * ctx->view_illum_xyz[1];
        Z += gl * ctx->view_illum_xyz[2];
    }

    /* 4. Output Colorimetry + Gamut Compression + Transfer OETF */
    if (p->out_mode == SPK_OUT_SRGB) {
        float rgb[3];
        rgb[0] = ctx->out_mat[0] * X + ctx->out_mat[1] * Y + ctx->out_mat[2] * Z;
        rgb[1] = ctx->out_mat[3] * X + ctx->out_mat[4] * Y + ctx->out_mat[5] * Z;
        rgb[2] = ctx->out_mat[6] * X + ctx->out_mat[7] * Y + ctx->out_mat[8] * Z;

        if (p->gc_mode == SPK_GC_CAM16UCS) {
            spk_gamut_compress_cam16ucs(ctx, rgb, 0);
        } else if (p->gc_mode == SPK_GC_OKLCH) {
            spk_gamut_compress_oklch(rgb, 0);
        } else if (p->gc_mode == SPK_GC_ACES_RGC) {
            spk_gamut_compress_aces_rgc(rgb);
        } else {
            rgb[0] = spk_clampf(rgb[0], 0.0f, 1.0f);
            rgb[1] = spk_clampf(rgb[1], 0.0f, 1.0f);
            rgb[2] = spk_clampf(rgb[2], 0.0f, 1.0f);
        }

        out_rgb[0] = spk_encode_srgb(rgb[0]);
        out_rgb[1] = spk_encode_srgb(rgb[1]);
        out_rgb[2] = spk_encode_srgb(rgb[2]);
    } else if (p->out_mode == SPK_OUT_HLG_SDR) {
        /* 10-bit .HSP SDR-in-HLG: XYZ_view -> Linear BT.2020 -> selected GC -> BT.2408 HLG */
        float rgb[3];
        rgb[0] = ctx->out_mat_2020[0] * X + ctx->out_mat_2020[1] * Y + ctx->out_mat_2020[2] * Z;
        rgb[1] = ctx->out_mat_2020[3] * X + ctx->out_mat_2020[4] * Y + ctx->out_mat_2020[5] * Z;
        rgb[2] = ctx->out_mat_2020[6] * X + ctx->out_mat_2020[7] * Y + ctx->out_mat_2020[8] * Z;

        if (p->gc_mode == SPK_GC_CAM16UCS) {
            spk_gamut_compress_cam16ucs(ctx, rgb, 1);
        } else if (p->gc_mode == SPK_GC_OKLCH) {
            spk_gamut_compress_oklch(rgb, 1);
        } else if (p->gc_mode == SPK_GC_ACES_RGC) {
            spk_gamut_compress_aces_rgc(rgb);
        } else {
            rgb[0] = spk_clampf(rgb[0], 0.0f, 1.0f);
            rgb[1] = spk_clampf(rgb[1], 0.0f, 1.0f);
            rgb[2] = spk_clampf(rgb[2], 0.0f, 1.0f);
        }

        out_rgb[0] = spk_encode_hlg(rgb[0]);
        out_rgb[1] = spk_encode_hlg(rgb[1]);
        out_rgb[2] = spk_encode_hlg(rgb[2]);
    } else {
        /* 10-bit .HSP HDR-Film: BT.2020 negative-channel soft desat + specular expansion 75%..100% HLG */
        float rgb[3];
        rgb[0] = ctx->out_mat_2020[0] * X + ctx->out_mat_2020[1] * Y + ctx->out_mat_2020[2] * Z;
        rgb[1] = ctx->out_mat_2020[3] * X + ctx->out_mat_2020[4] * Y + ctx->out_mat_2020[5] * Z;
        rgb[2] = ctx->out_mat_2020[6] * X + ctx->out_mat_2020[7] * Y + ctx->out_mat_2020[8] * Z;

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

        out_rgb[0] = spk_encode_hlg(rgb[0]);
        out_rgb[1] = spk_encode_hlg(rgb[1]);
        out_rgb[2] = spk_encode_hlg(rgb[2]);
    }
}

/* ============================================================================
 * Per-Bake Context Precomputation (< 15 ms, every function stack < 512 B)
 * ============================================================================ */

static SPK_NOINLINE void spk_prepare_dir_curves(SpkBakeCtx *ctx, const SpkFilmFile *film,
                                                const SpkBakeParams *p) {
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

static SPK_NOINLINE void spk_prepare_enlarger_weights(SpkBakeCtx *ctx, const SpkCoreFile *core,
                                                      const SpkFilmFile *film, const SpkPrintFile *pr,
                                                      const SpkBakeParams *p) {
    /* 1. Compute neutral + user shifted dichroic filtered illuminants (TH-KG3) */
    uint32_t fi = (film->film_id < SPK_MAX_FILMS) ? film->film_id : 0u;
    uint32_t pi = (pr->print_id < SPK_MAX_PRINTS) ? pr->print_id : 0u;
    float cc_c = core->neutral_cc[pi][fi][0];
    float cc_m = core->neutral_cc[pi][fi][1] + (float)p->m_shift;
    float cc_y = core->neutral_cc[pi][fi][2] + (float)p->y_shift;
    float tc = spk_pow10f(-cc_c * 0.01f);
    float tm = spk_pow10f(-cc_m * 0.01f);
    float ty = spk_pow10f(-cc_y * 0.01f);

    /* Independent preflash illuminant from neutral_cc + preflash_y/m_shift (printing.py:93-100) */
    float preflash_exp = (float)p->preflash_pct * 0.001f;
    float tm_pf = 1.0f, ty_pf = 1.0f;
    if (preflash_exp > 0.0f) {
        float pf_m = core->neutral_cc[pi][fi][1] + (float)p->preflash_m_shift;
        float pf_y = core->neutral_cc[pi][fi][2] + (float)p->preflash_y_shift;
        tm_pf = spk_pow10f(-pf_m * 0.01f);
        ty_pf = spk_pow10f(-pf_y * 0.01f);
    }

    /* 2. Midgray film density for automatic print exposure normalization (matches FilmingStage) */
    float mid_scale = p->print_exp_comp ? (0.184f * ctx->ev_gain) : 0.184f;
    float mid_raw[3];
    /* FilmingStage._simple_rgb_to_density_spectral uses sRGB primaries (index 1) */
    spk_rgb_to_film_raw(core->in_to_xyz_ref[1][film->ref_illum & 1u], film->tc_lut_fp16,
                        mid_scale, mid_scale, mid_scale, mid_raw);
    float mid_d[3];
    for (uint32_t c = 0u; c < 3u; ++c) {
        float lr = spk_log10f(spk_maxf(mid_raw[c], 0.0f) + 1e-10f);
        mid_d[c] = spk_interp_hd256(lr * ctx->film_gamma, film->density_curves, c);
    }

    /* 3. Integrate midgray print exposure + independent preflash, build compacted table */
    float raw_mid[3] = { 0.0f, 0.0f, 0.0f };
    ctx->preflash_raw[0] = 0.0f;
    ctx->preflash_raw[1] = 0.0f;
    ctx->preflash_raw[2] = 0.0f;

    uint32_t n = 0u;
    for (uint32_t k = 0u; k < SPK_WL_N; ++k) {
        float bt = film->base_trans[k];
        if (bt <= 0.0f) continue;
        float l_src = core->illum[SPK_ILLUM_THKG3][k];
        float f0 = 1.0f - (1.0f - core->dichroic[k][0]) * (1.0f - tc);
        float f1 = 1.0f - (1.0f - core->dichroic[k][1]) * (1.0f - tm);
        float f2 = 1.0f - (1.0f - core->dichroic[k][2]) * (1.0f - ty);
        float l_filt = l_src * f0 * f1 * f2;
        float w_base = bt * l_filt;
        float t_mid = spk_exp2f(mid_d[0] * film->neg_ch_dens_log2[k][0]
                              + mid_d[1] * film->neg_ch_dens_log2[k][1]
                              + mid_d[2] * film->neg_ch_dens_log2[k][2]);
        for (uint32_t l = 0u; l < 3u; ++l) {
            float wl = w_base * pr->sens[k][l];
            ctx->enl_w[l][n] = wl;
            raw_mid[l] += t_mid * wl;
        }
        if (preflash_exp > 0.0f) {
            float fp1 = 1.0f - (1.0f - core->dichroic[k][1]) * (1.0f - tm_pf);
            float fp2 = 1.0f - (1.0f - core->dichroic[k][2]) * (1.0f - ty_pf);
            float w_pf = bt * (l_src * f0 * fp1 * fp2) * preflash_exp;
            for (uint32_t l = 0u; l < 3u; ++l)
                ctx->preflash_raw[l] += w_pf * pr->sens[k][l];
        }
        ctx->enl_d[0][n] = film->neg_ch_dens_log2[k][0];
        ctx->enl_d[1][n] = film->neg_ch_dens_log2[k][1];
        ctx->enl_d[2][n] = film->neg_ch_dens_log2[k][2];
        n++;
    }
    ctx->n_enl_wl = n;
    for (uint32_t k = n; k < SPK_WL_PAD; ++k) {
        ctx->enl_d[0][k] = ctx->enl_d[1][k] = ctx->enl_d[2][k] = 0.0f;
        ctx->enl_w[0][k] = ctx->enl_w[1][k] = ctx->enl_w[2][k] = 0.0f;
    }

    float gm = spk_exp2f((spk_log2f(spk_maxf(raw_mid[0], 1e-10f))
                        + spk_log2f(spk_maxf(raw_mid[1], 1e-10f))
                        + spk_log2f(spk_maxf(raw_mid[2], 1e-10f))) * (1.0f / 3.0f));
    float p_gain = spk_exp2f((float)p->print_exp_x10 * 0.1f);
    float norm_scale = (1.0f / spk_maxf(gm, 1e-10f)) * p_gain;
    for (uint32_t k = 0u; k < n; ++k) {
        ctx->enl_w[0][k] *= norm_scale;
        ctx->enl_w[1][k] *= norm_scale;
        ctx->enl_w[2][k] *= norm_scale;
    }
    ctx->preflash_raw[0] *= p_gain;
    ctx->preflash_raw[1] *= p_gain;
    ctx->preflash_raw[2] *= p_gain;
}

/* Physical per-stock+print grain response tables in Q4 8-bit sigma units (stack < 200 B) */
static SPK_NOINLINE void spk_build_grain_tables(SpkBakeCtx *ctx, const SpkFilmFile *film,
                                                const SpkBakeParams *p) {
    uint16_t *s_y  = ctx->grain_tmp[0];
    uint16_t *s_sy = ctx->grain_tmp[1];
    uint16_t *s_cb = ctx->grain_tmp[2];
    uint16_t *s_cr = ctx->grain_tmp[3];

    float fmt_mm = (p->film_fmt_mm_x10 > 0u) ? ((float)p->film_fmt_mm_x10 * 0.1f) : 35.0f;
    fmt_mm = spk_clampf(fmt_mm, 8.0f, 120.0f);
    /* grain_curve_rms is packed at canonical DC-S5 24MP 35mm pitch (5.8333 um) with exact
     * upstream 2D dye-cloud + grain_blur attenuation; scale linearly with 35mm / fmt_mm. */
    float rms_scale = 35.0f / fmt_mm;

    /* YCbCr matrix coefficients matching active output colorimetry */
    int is_2020 = (p->out_mode != SPK_OUT_SRGB) ? 1 : 0;
    float ky_r  = is_2020 ?  0.262700f :  0.299000f;
    float ky_g  = is_2020 ?  0.678000f :  0.587000f;
    float ky_b  = is_2020 ?  0.059300f :  0.114000f;
    float kcb_r = is_2020 ? -0.139630f : -0.168736f;
    float kcb_g = is_2020 ? -0.360370f : -0.331264f;
    float kcr_g = is_2020 ? -0.459786f : -0.418688f;
    float kcr_b = is_2020 ? -0.040214f : -0.081312f;

    /* Unit neutral raw exposure (linear in exposure scale) */
    float raw_unit[3];
    spk_rgb_to_film_raw(ctx->in_mat, film->tc_lut_fp16, 1.0f, 1.0f, 1.0f, raw_unit);

    /* Sample 17 log-spaced neutral exposures from 0.0005 to 12.0 (14.550747 stops) */
    for (uint32_t i = 0u; i < 17u; ++i) {
        float lin_e = 0.0005f * spk_exp2f((float)i * (14.550747f / 16.0f)) * ctx->ev_gain;
        float lr[3];
        lr[0] = spk_log10f(spk_maxf(raw_unit[0] * lin_e, 0.0f) + 1e-10f);
        lr[1] = spk_log10f(spk_maxf(raw_unit[1] * lin_e, 0.0f) + 1e-10f);
        lr[2] = spk_log10f(spk_maxf(raw_unit[2] * lin_e, 0.0f) + 1e-10f);

        float d[3];
        d[0] = spk_interp_hd256(lr[0] * ctx->film_gamma, film->density_curves, 0u);
        d[1] = spk_interp_hd256(lr[1] * ctx->film_gamma, film->density_curves, 1u);
        d[2] = spk_interp_hd256(lr[2] * ctx->film_gamma, film->density_curves, 2u);
        if (ctx->dir_active) {
            float ds0 = ctx->film_positive ? (film->d_max[0] - d[0]) : d[0];
            float ds1 = ctx->film_positive ? (film->d_max[1] - d[1]) : d[1];
            float ds2 = ctx->film_positive ? (film->d_max[2] - d[2]) : d[2];
            float c0 = ds0 * ctx->dir_mat[0] + ds1 * ctx->dir_mat[3] + ds2 * ctx->dir_mat[6];
            float c1 = ds0 * ctx->dir_mat[1] + ds1 * ctx->dir_mat[4] + ds2 * ctx->dir_mat[7];
            float c2 = ds0 * ctx->dir_mat[2] + ds1 * ctx->dir_mat[5] + ds2 * ctx->dir_mat[8];
            d[0] = spk_interp_hd256((lr[0] - c0) * ctx->film_gamma, ctx->dc_film_0, 0u);
            d[1] = spk_interp_hd256((lr[1] - c1) * ctx->film_gamma, ctx->dc_film_0, 1u);
            d[2] = spk_interp_hd256((lr[2] - c2) * ctx->film_gamma, ctx->dc_film_0, 2u);
        }

        float rgb_p[3], rgb_m[3];
        spk_eval_density_to_rgb(ctx, p, d[0], d[1], d[2], rgb_p);
        float yf0 = spk_clampf((ky_r * rgb_p[0] + ky_g * rgb_p[1] + ky_b * rgb_p[2]) * 255.0f, 0.0f, 255.0f);
        s_y[i] = (uint16_t)(yf0 * 256.0f + 0.5f);

        float var_y = 0.0f, var_cb = 0.0f, var_cr = 0.0f;
        const float delta = 0.02f;
        const float scale_d = 255.0f / (2.0f * delta);
        for (uint32_t c = 0u; c < 3u; ++c) {
            float rms = spk_interp_hd256(lr[c] * ctx->film_gamma, film->grain_curve_rms, c) * rms_scale;
            if (rms <= 0.0f) continue;

            float dp0 = d[0] + ((c == 0u) ? delta : 0.0f);
            float dp1 = d[1] + ((c == 1u) ? delta : 0.0f);
            float dp2 = d[2] + ((c == 2u) ? delta : 0.0f);
            float dm0 = d[0] - ((c == 0u) ? delta : 0.0f);
            float dm1 = d[1] - ((c == 1u) ? delta : 0.0f);
            float dm2 = d[2] - ((c == 2u) ? delta : 0.0f);
            spk_eval_density_to_rgb(ctx, p, dp0, dp1, dp2, rgb_p);
            spk_eval_density_to_rgb(ctx, p, dm0, dm1, dm2, rgb_m);

            float dr = (rgb_p[0] - rgb_m[0]) * scale_d;
            float dg = (rgb_p[1] - rgb_m[1]) * scale_d;
            float db = (rgb_p[2] - rgb_m[2]) * scale_d;

            float dy  = (ky_r  * dr + ky_g  * dg + ky_b  * db) * rms;
            float dcb = (kcb_r * dr + kcb_g * dg + 0.5f  * db) * rms;
            float dcr = (0.5f  * dr + kcr_g * dg + kcr_b * db) * rms;
            var_y  += dy  * dy;
            var_cb += dcb * dcb;
            var_cr += dcr * dcr;
        }
        float qy  = spk_clampf(spk_sqrtf(var_y)  * 256.0f + 0.5f, 0.0f, 65535.0f);
        float qcb = spk_clampf(spk_sqrtf(var_cb) * 256.0f + 0.5f, 0.0f, 65535.0f);
        float qcr = spk_clampf(spk_sqrtf(var_cr) * 256.0f + 0.5f, 0.0f, 65535.0f);
        s_sy[i] = (uint16_t)qy;
        s_cb[i] = (uint16_t)qcb;
        s_cr[i] = (uint16_t)qcr;
    }

    /* Insertion sort the 17 samples by ascending output Y (handles negative direct scan too) */
    for (uint32_t i = 1u; i < 17u; ++i) {
        uint16_t ky = s_y[i], ksy = s_sy[i], kcb = s_cb[i], kcr = s_cr[i];
        int32_t j = (int32_t)i - 1;
        while (j >= 0 && s_y[j] > ky) {
            s_y[j + 1]  = s_y[j];
            s_sy[j + 1] = s_sy[j];
            s_cb[j + 1] = s_cb[j];
            s_cr[j + 1] = s_cr[j];
            --j;
        }
        s_y[j + 1]  = ky;
        s_sy[j + 1] = ksy;
        s_cb[j + 1] = kcb;
        s_cr[j + 1] = kcr;
    }

    /* Linearly interpolate into 256-entry Q4 LUTs indexed by output Y [0..255] */
    uint32_t seg = 0u;
    for (uint32_t yv = 0u; yv < 256u; ++yv) {
        uint32_t yq = yv << 8;
        uint32_t sy_q8, scb_q8, scr_q8;
        if (yq <= (uint32_t)s_y[0]) {
            sy_q8 = s_sy[0]; scb_q8 = s_cb[0]; scr_q8 = s_cr[0];
        } else if (yq >= (uint32_t)s_y[16]) {
            sy_q8 = s_sy[16]; scb_q8 = s_cb[16]; scr_q8 = s_cr[16];
        } else {
            while (seg < 15u && (uint32_t)s_y[seg + 1u] < yq) seg++;
            uint32_t y0 = (uint32_t)s_y[seg];
            uint32_t dy = (uint32_t)s_y[seg + 1u] - y0;
            if (dy == 0u) {
                sy_q8 = s_sy[seg]; scb_q8 = s_cb[seg]; scr_q8 = s_cr[seg];
            } else {
                float t = (float)(yq - y0) / (float)dy;
                sy_q8  = (uint32_t)((float)s_sy[seg] + ((float)s_sy[seg + 1u] - (float)s_sy[seg]) * t + 0.5f);
                scb_q8 = (uint32_t)((float)s_cb[seg] + ((float)s_cb[seg + 1u] - (float)s_cb[seg]) * t + 0.5f);
                scr_q8 = (uint32_t)((float)s_cr[seg] + ((float)s_cr[seg + 1u] - (float)s_cr[seg]) * t + 0.5f);
            }
        }
        /* Convert Q8 sigma -> Q4 sigma (round to nearest, clamp 0..255) */
        uint32_t qy  = (sy_q8  + 8u) >> 4;
        uint32_t qcb = (scb_q8 + 8u) >> 4;
        uint32_t qcr = (scr_q8 + 8u) >> 4;
        ctx->grain_y_sig[yv]  = (uint8_t)((qy  > 255u) ? 255u : qy);
        ctx->grain_cb_sig[yv] = (uint8_t)((qcb > 255u) ? 255u : qcb);
        ctx->grain_cr_sig[yv] = (uint8_t)((qcr > 255u) ? 255u : qcr);
    }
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
    ctx->film_gamma = spk_clampf((float)p->film_gamma_x100 * 0.01f, 0.25f, 4.0f);
    ctx->scan_film  = p->scan_film ? 1u : 0u;

    spk_prepare_dir_curves(ctx, film, p);

    if (!ctx->scan_film) {
        spk_prepare_enlarger_weights(ctx, core, film, pr, p);
        spk_build_print_curves(ctx, pr, p);
    } else {
        ctx->n_enl_wl = 0u;
    }

    /* Scanner compacted active-wavelength weights + viewing illuminant XYZ for glare */
    uint32_t v_idx  = ctx->scan_film ? (film->view_illum & 1u) : (pr->view_illum & 1u);
    uint32_t ill_id = (v_idx == 1u) ? SPK_ILLUM_K75P : SPK_ILLUM_D50;
    float inv_ny = 1.0f / spk_maxf(core->view_norm_y[v_idx], 1e-10f);
    for (uint32_t i = 0u; i < 9u; ++i) {
        ctx->out_mat[i]      = core->xyz_view_to_srgb[v_idx][i];
        ctx->out_mat_2020[i] = core->xyz_view_to_bt2020[v_idx][i];
    }
    ctx->view_illum_xyz[0] = core->view_illum_xyz[v_idx][0];
    ctx->view_illum_xyz[1] = core->view_illum_xyz[v_idx][1];
    ctx->view_illum_xyz[2] = core->view_illum_xyz[v_idx][2];

    const float (*m_d)[3] = ctx->scan_film ? film->neg_ch_dens_log2 : pr->neg_ch_dens_log2;
    const float *m_bt     = ctx->scan_film ? film->base_trans       : pr->base_trans;
    uint32_t ns = 0u;
    for (uint32_t k = 0u; k < SPK_WL_N; ++k) {
        if (m_bt[k] <= 0.0f) continue;
        float w = m_bt[k] * core->illum[ill_id][k] * inv_ny;
        ctx->scn_d[0][ns] = m_d[k][0];
        ctx->scn_d[1][ns] = m_d[k][1];
        ctx->scn_d[2][ns] = m_d[k][2];
        ctx->scn_w[0][ns] = w * core->cmfs[k][0];
        ctx->scn_w[1][ns] = w * core->cmfs[k][1];
        ctx->scn_w[2][ns] = w * core->cmfs[k][2];
        ns++;
    }
    ctx->n_scn_wl = ns;
    for (uint32_t k = ns; k < SPK_WL_PAD; ++k) {
        ctx->scn_d[0][k] = ctx->scn_d[1][k] = ctx->scn_d[2][k] = 0.0f;
        ctx->scn_w[0][k] = ctx->scn_w[1][k] = ctx->scn_w[2][k] = 0.0f;
    }

    /* Precompute CIECAM16-UCS gamut boundary table for active destination gamut */
    spk_build_cam16_table(ctx, (p->out_mode == SPK_OUT_SRGB) ? 0 : 1);

    /* Precompute physical per-stock+print Y/Cb/Cr grain std dev tables */
    spk_build_grain_tables(ctx, film, p);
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

    /* 3. Film H&D characteristic curve + local DIR couplers (lookup at log_raw * gamma_factor) */
    float d0 = spk_interp_hd256(lr0 * ctx->film_gamma, film->density_curves, 0u);
    float d1 = spk_interp_hd256(lr1 * ctx->film_gamma, film->density_curves, 1u);
    float d2 = spk_interp_hd256(lr2 * ctx->film_gamma, film->density_curves, 2u);

    if (ctx->dir_active) {
        float ds0 = ctx->film_positive ? (film->d_max[0] - d0) : d0;
        float ds1 = ctx->film_positive ? (film->d_max[1] - d1) : d1;
        float ds2 = ctx->film_positive ? (film->d_max[2] - d2) : d2;
        float c0 = ds0 * ctx->dir_mat[0] + ds1 * ctx->dir_mat[3] + ds2 * ctx->dir_mat[6];
        float c1 = ds0 * ctx->dir_mat[1] + ds1 * ctx->dir_mat[4] + ds2 * ctx->dir_mat[7];
        float c2 = ds0 * ctx->dir_mat[2] + ds1 * ctx->dir_mat[5] + ds2 * ctx->dir_mat[8];
        d0 = spk_interp_hd256((lr0 - c0) * ctx->film_gamma, ctx->dc_film_0, 0u);
        d1 = spk_interp_hd256((lr1 - c1) * ctx->film_gamma, ctx->dc_film_0, 1u);
        d2 = spk_interp_hd256((lr2 - c2) * ctx->film_gamma, ctx->dc_film_0, 2u);
    }

    /* 4-6. Enlarger + Print + Scanner + Glare + Gamut Compression + OETF */
    float rgb_out[3];
    spk_eval_density_to_rgb(ctx, p, d0, d1, d2, rgb_out);
    float ro = rgb_out[0];
    float go = rgb_out[1];
    float bo = rgb_out[2];

    /* 7. Optional strength blend (0..100%) */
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
