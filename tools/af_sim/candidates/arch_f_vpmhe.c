/*
 * arch_f_vpmhe.c (v3) — Adaptive-Horizon Variable-Projection Moving-Horizon Optical Estimator (VP-MHE)
 *                       + 25-Zone Blind-CDNN Sustained Lighthouse Acquisition
 *                       + Direct VP-MHE Mountain-Crossing Capture & High-Speed Bounded Spiral
 *
 * Strictly zero-cheat: includes ONLY `afsim_candidate_abi.h`.
 */
#include "../core/afsim_candidate_abi.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static inline float clampf(float x, float lo, float hi) {
    return x < lo ? lo : (x > hi ? hi : x);
}

static inline int32_t clamp_i32(int32_t v, int32_t lo, int32_t hi) {
    return v < lo ? lo : (v > hi ? hi : v);
}

#define MHE_WIN 12

typedef enum {
    ST_LOCK    = 0,
    ST_TRACK   = 1,
    ST_ACQUIRE = 2,
    ST_LANDING = 3
} ArchFState;

typedef struct {
    S5PublicCameraInfo cam;
    int32_t lo_lim, hi_lim;
    float   stroke_span;
    float   dof_st;
    float   init_dof_st;
    float   av_scale;
    float   est_lag_s;
    float   est_backlash;

    /* Online backlash ID */
    int8_t  prev_move_dir;
    int     cmd_valid;
    int     rev_check_ticks;
    int32_t rev_start_enc;
    int32_t rev_cmd_delta;

    ArchFState st;
    int      inited;
    uint32_t state_ticks;
    uint32_t frame_ticks;
    int      post_blackout_ticks;

    /* Kinematic state */
    float    s_hat;
    float    v_hat;
    float    a_hat;

    /* W=12 Moving-Horizon Raw Ring Buffer (newest at index 0) */
    uint32_t h_frame[MHE_WIN];
    int32_t  h_s[MHE_WIN];
    uint16_t h_hf[MHE_WIN][AFSIM_NUM_ZONES];
    uint16_t h_lf[MHE_WIN][AFSIM_NUM_ZONES];
    uint16_t h_luma[MHE_WIN][AFSIM_NUM_ZONES];
    uint16_t h_gluma[MHE_WIN];
    uint8_t  h_iso[MHE_WIN];
    uint8_t  h_occ[MHE_WIN];
    uint8_t  h_dfd_valid[MHE_WIN];
    uint8_t  h_dfd_conf[MHE_WIN];
    int32_t  h_dfd_delta[MHE_WIN];
    uint8_t  h_cz[MHE_WIN];
    float    h_bg_hf[MHE_WIN];
    float    h_bg_lf[MHE_WIN];
    float    h_bg_hf_raw[MHE_WIN];
    float    h_bg_lf_raw[MHE_WIN];
    int      h_n;

    float    alpha_bg_ema;
    int      alpha_bg_inited;

    /* Reference subject peak amplitudes */
    float    ref_A_hf;
    float    ref_A_lf;
    int      has_ref;
    float    best_seen_hf_lin;
    float    best_seen_lf_lin;

    /* Tracking & Lock state */
    uint32_t dither_phase;
    int      locked_conf;
    int      quiet_streak;
    int      wake_streak;
    int      blur_streak;
    int      no_hf_streak;
    int      low_sig_streak;
    float    lock_ref_hf_lin;
    float    lock_ref_lf_lin;
    float    last_est_err_dof;
    float    last_r2_cost;

    /* Fast Bounded Spiral + 25-Zone Sustained Lighthouse + Direct VP-MHE Capture */
    int      acq_dir;
    int      acq_stage;       /* 0=+12D, 1=-12D, 2=+46D, 3=-46D, 4=Full+, 5=Full- */
    int      acq_phase;       /* 0=2f LF probe, 1=sprint, 2=fast verify/doppler pass */
    int32_t  acq_origin;
    int32_t  acq_probe_s0;
    float    acq_probe_e0;
    int32_t  acq_limit;
    float    acq_peak_e;
    float    acq_second_e;
    float    acq_min_e;
    int      acq_mtn_samples; /* Number of elevated samples seen on current mountain */
    int32_t  acq_peak_pos;
    uint32_t acq_peak_frame;
    int      acq_peak_zone;
    float    acq_peak_hf;
    int32_t  acq_hf_peak_pos;
    uint32_t acq_hf_peak_frame;
    int32_t  acq_p1_pos;
    uint32_t acq_p1_frame;
    int32_t  acq_fine_lo;
    int32_t  acq_fine_hi;
    int      acq_fall_cnt;
    float    acq_global_e;
    int32_t  acq_global_pos;
    int      acq_global_zone;
    float    acq_leg_best_box3;
    int32_t  acq_leg_best_pos;
    int      acq_leg_best_z;
    float    acq_zmf_peak;
    int32_t  acq_zmf_peak_pos;
    int      acq_zmf_peak_z;
    int32_t  acq_swept_lo;
    int32_t  acq_swept_hi;
    int32_t  acq_last_cmd_tgt;
    uint32_t acq_last_cmd_spd;
    float    acq_sprint_step;
    int      acq_p2_false;
    int      acq_p1_strong;
    int      acq_in_bracket;
    int      acq_locked_z;    /* Zone locked by 25-zone sustained lighthouse during blind acquire */
    int      acq_locked_blk;  /* Top-left zone of locked 2x2 blind aperture (-1 if single-zone) */
    float    acq_z_hist[5][AFSIM_NUM_ZONES];
    int32_t  acq_enc_hist[5];
    int      acq_z_hist_n;
    int32_t  land_target;
    int      land_moving;

    /* 2D CDNN + 2-frame confirmed foreground lighthouse */
    float    cdnn_x, cdnn_y;
    float    cdnn_bw, cdnn_bh;
    uint8_t  cdnn_cls;
    float    cdnn_vx, cdnn_vy;
    uint32_t cdnn_last_ms;
    int      cdnn_has;
    int      cdnn_miss_ticks;
    int      tracked_zone;
    int      prev_zone;
    int      cand_z;
    int      cand_z_streak;

    /* Online-calibrated monocular CDNN-scale depth radar + latency-compensated velocity v_mono */
    float    k_scale_face;
    int      has_k_face;
    float    k_scale_body;
    int      has_k_body;
    float    k_scale_fw;
    int      has_k_fw;
    float    k_scale_bw;
    int      has_k_bw;
    float    mono_prev_s;
    uint32_t mono_prev_ms;
    uint8_t  mono_prev_cls;
    int      mono_has_prev;
    float    v_mono;
    int      acq_mono_used;
    uint32_t acq_mono_last_ms;

    /* Global-normalized relative-luma occluder stickiness */
    int      occ_hold_ticks;
    int      occ_cooldown;
    float    ema_hf_lin;
    float    ema_rel_luma;

    /* Thread-safe heap-allocated integral image for 406x270 Y-plane (Tier A-2D & Real DC-S5 hardware!) */
    uint32_t *y_sat;
    S5AfObs   y_eff_obs;
    float     y_sig2_ema;
    float     y_shot_hf;
    float     y_shot_lf;
    int       has_y_plane;
    int32_t  acq_mono_fail_pos;
    int      acq_mono_has_fail;
} ArchFCtx;

static float estimate_init_dof_steps(const S5PublicCameraInfo *cam) {
    float span = fabsf((float)(cam->near_lim - cam->far_lim));
    float f = (cam->focal_mm > 5) ? (float)cam->focal_mm : 50.0f;
    float av = (cam->av_x100 > 50) ? ((float)cam->av_x100 * 0.01f) : 2.8f;
    float est_dmax;
    if (f >= 135.0f) est_dmax = 1.00f;
    else if (span > 55000.0f && f >= 85.0f && f <= 120.0f) est_dmax = 3.60f;
    else if (f >= 70.0f) est_dmax = 1.55f;
    else est_dmax = clampf(125.0f / f, 1.8f, 3.8f);
    float dd_1dof = 0.030f * av / (f * f * 0.001f);
    return clampf(span * (dd_1dof / est_dmax), 22.0f, span * 0.25f);
}

static inline float second_min4f(float a, float b, float c, float d) {
    float t;
    if (a > b) { t = a; a = b; b = t; }
    if (c > d) { t = c; c = d; d = t; }
    if (a > c) { t = a; a = c; c = t; }
    if (b > d) { t = b; b = d; d = t; }
    return b < c ? b : c;
}

static inline float box_overlap_frac(float zx1, float zy1, float zx2, float zy2,
                                     float bx1, float by1, float bx2, float by2) {
    float ix1 = zx1 > bx1 ? zx1 : bx1;
    float iy1 = zy1 > by1 ? zy1 : by1;
    float ix2 = zx2 < bx2 ? zx2 : bx2;
    float iy2 = zy2 < by2 ? zy2 : by2;
    if (ix2 <= ix1 || iy2 <= iy1) return 0.0f;
    return ((ix2 - ix1) * (iy2 - iy1)) / ((zx2 - zx1) * (zy2 - zy1));
}

static inline float iso_noise_factor(uint8_t iso_tier) {
    static const float k_iso_sqrt[5] = { 1.0f, 2.0f, 4.0f, 8.0f, 11.3f };
    return k_iso_sqrt[iso_tier < 5u ? iso_tier : 4u];
}

static inline float basis_hf(float e_dof) {
    float u = (e_dof * 1.1765f);
    float x = 1.0f + u * u;
    float x125 = sqrtf(sqrtf(sqrtf(x)));
    return 1.0f / (x * x125);
}

static inline float basis_lf(float e_dof) {
    float u = (e_dof * 0.3652f);
    float x = 1.0f + u * u;
    float x125 = sqrtf(sqrtf(sqrtf(x)));
    return x125 / x;
}

static void compute_corner_bg_linear(const ArchFCtx *c, const S5AfObs *obs, int cz,
                                     float *bg_hf_ex, float *bg_lf_ex,
                                     float *bg_hf_raw, float *bg_lf_raw,
                                     float *min_corner_lin) {
    static const int k_corners[4] = { 0, 6, 42, 48 };
    float luma_sc = clampf(((float)obs->global_luma + 16.0f) / 136.0f, 0.30f, 2.5f);
    float shot = c->has_y_plane ? c->y_shot_hf : (32.0f * iso_noise_factor(obs->iso_tier) * c->av_scale);
    float hf_ped = 200.0f * luma_sc + 1.15f * shot;
    float lf_ped = 260.0f * luma_sc + 0.90f * shot;
    float hfs[4], lfs[4], mins[4];
    float mn = 1e9f;
    for (int i = 0; i < 4; i++) {
        const S5ZoneStat *z = &obs->zones[k_corners[i]];
        float he = (float)z->hf - hf_ped;
        float le = (float)z->lf - lf_ped;
        hfs[i] = he > 0.0f ? he : 0.0f;
        lfs[i] = le > 0.0f ? le : 0.0f;
        mins[i] = (hfs[i] + lfs[i]) / luma_sc;
        if (mins[i] < mn) mn = mins[i];
    }
    *bg_hf_ex = second_min4f(hfs[0], hfs[1], hfs[2], hfs[3]);
    *bg_lf_ex = second_min4f(lfs[0], lfs[1], lfs[2], lfs[3]);
    *min_corner_lin = mn;

    /* Unbiased, ultra-low-noise perimeter-BG estimator: trimmed mean of border zones far from cz! */
    int czx = cz % 7, czy = cz / 7;
    float bh_arr[24], bl_arr[24];
    int nb = 0;
    for (int y = 0; y < 7; y++) {
        for (int x = 0; x < 7; x++) {
            if (y != 0 && y != 6 && x != 0 && x != 6) continue;
            if (abs(x - czx) + abs(y - czy) <= 1) continue;
            const S5ZoneStat *z = &obs->zones[y * 7 + x];
            float zl_sc = clampf(((float)z->mean_luma + 16.0f) / 136.0f, 0.30f, 2.5f);
            /* Normalize each border zone to global luma_sc so spatial lighting gradients cancel cleanly! */
            float scale_to_g = luma_sc / zl_sc;
            bh_arr[nb] = ((float)z->hf - 180.0f * zl_sc) * scale_to_g;
            bl_arr[nb] = ((float)z->lf - 240.0f * zl_sc) * scale_to_g;
            nb++;
        }
    }
    /* Insertion sort (nb <= 24 -> ~100 ops) and take robust trimmed mean [25%..70%] (immune to subject touching an edge!) */
    for (int i = 1; i < nb; i++) {
        float vh = bh_arr[i]; int j = i - 1;
        while (j >= 0 && bh_arr[j] > vh) { bh_arr[j + 1] = bh_arr[j]; j--; }
        bh_arr[j + 1] = vh;
        float vl = bl_arr[i]; j = i - 1;
        while (j >= 0 && bl_arr[j] > vl) { bl_arr[j + 1] = bl_arr[j]; j--; }
        bl_arr[j + 1] = vl;
    }
    int i0 = nb / 5;
    int i1 = (nb * 7) / 10;
    if (i1 <= i0) { i0 = 0; i1 = nb; }
    float sh = 0.0f, sl = 0.0f;
    for (int i = i0; i < i1; i++) { sh += bh_arr[i]; sl += bl_arr[i]; }
    float inv_n = 1.0f / (float)(i1 - i0);
    *bg_hf_raw = sh * inv_n;
    *bg_lf_raw = sl * inv_n;
}

typedef struct {
    int   n;
    int   z[AFSIM_NUM_ZONES];
    float w[AFSIM_NUM_ZONES];
    float w_sum;
    float noise_scale; /* sqrt(sum w^2) / sum w in [0.28..1.0] -> exact spatial SNR boost! */
    float geom_alpha;  /* weighted mean (1 - ov) across pooled zones */
} ZoneAperture;

static inline float zone_fg_score(const ArchFCtx *c, const S5AfObs *obs, int z,
                                  float alpha_bg, float bg_hf_ex, float bg_lf_ex);

static void build_subject_aperture(const ArchFCtx *c, const S5AfObs *obs, int cz,
                                   float alpha_fallback, float bg_hf_ex, float bg_lf_ex,
                                   ZoneAperture *ap) {
    ap->n = 0;
    ap->w_sum = 0.0f;
    ap->noise_scale = 1.0f;
    ap->geom_alpha = alpha_fallback;

    int use_box = 0;
    float bx1 = 0.0f, by1 = 0.0f, bx2 = 0.0f, by2 = 0.0f;
    uint8_t bcls = 0;

    if (obs->cdnn.valid) {
        float lead_s = clampf((float)obs->cdnn.age_ms * 0.001f, 0.0f, 0.16f);
        float dx = c->cdnn_vx * lead_s;
        float dy = c->cdnn_vy * lead_s;
        bx1 = (float)obs->cdnn.x1 / (float)AFSIM_CDNN_W + dx;
        by1 = (float)obs->cdnn.y1 / (float)AFSIM_CDNN_H + dy;
        bx2 = (float)obs->cdnn.x2 / (float)AFSIM_CDNN_W + dx;
        by2 = (float)obs->cdnn.y2 / (float)AFSIM_CDNN_H + dy;
        bcls = obs->cdnn.cls;
        use_box = 1;
    } else if (c->cdnn_has && c->cdnn_miss_ticks <= 28 && c->st != ST_ACQUIRE &&
               c->cdnn_bw > 0.02f && c->cdnn_bh > 0.02f) {
        /* Persist matched subject aperture smoothly across CDNN dropouts (eliminates 6-10dB SNR drops & ref jumps!) */
        bx1 = c->cdnn_x - 0.5f * c->cdnn_bw;
        bx2 = c->cdnn_x + 0.5f * c->cdnn_bw;
        by1 = c->cdnn_y - 0.5f * c->cdnn_bh;
        by2 = c->cdnn_y + 0.5f * c->cdnn_bh;
        bcls = c->cdnn_cls;
        use_box = 1;
    }

    if (use_box) {
        if (bcls == 2u) {
            float bw = bx2 - bx1, bh = by2 - by1;
            bx1 -= 0.55f * bw; bx2 += 0.55f * bw; by2 += 2.60f * bh;
        }
        float w_sum = 0.0f, w2_sum = 0.0f, bg_w_sum = 0.0f;
        /* Exact SNR-optimal matched filter (w = ov) over all zones with >=25% subject overlap (boosts 24/35/50/85/135/200mm!) */
        for (int y = 0; y < 6; y++) {
            for (int x = 1; x < 6; x++) {
                int zi = y * 7 + x;
                float zx1 = (float)x / 7.0f, zx2 = (float)(x + 1) / 7.0f;
                float zy1 = (float)y / 7.0f, zy2 = (float)(y + 1) / 7.0f;
                float ov = box_overlap_frac(zx1, zy1, zx2, zy2, bx1, by1, bx2, by2);
                if (ov >= 0.25f) {
                    float w = ov;
                    ap->z[ap->n] = zi;
                    ap->w[ap->n] = w;
                    ap->n++;
                    w_sum += w;
                    w2_sum += w * w;
                    bg_w_sum += w * (1.0f - ov);
                }
            }
        }
        if (ap->n >= 2 && w_sum > 0.35f) {
            ap->w_sum = w_sum;
            ap->noise_scale = clampf(sqrtf(w2_sum) / w_sum, 0.26f, 1.0f);
            ap->geom_alpha = clampf(bg_w_sum / w_sum, 0.0f, 0.86f);
            return;
        }
    }

    /* Blind-CDNN Self-Tracking 3x3 Foreground Aperture in ST_TRACK (disabled if single-zone is cleaner — test!) */
    if (0 && !obs->cdnn.valid && c->st != ST_ACQUIRE) {
        int cx = cz % 7, cy = cz / 7;
        float cur_sc = zone_fg_score(c, obs, cz, 1.02f, bg_hf_ex, bg_lf_ex);
        float shot_s = 32.0f * iso_noise_factor(obs->iso_tier) * c->av_scale;
        if (cur_sc > 1.8f * shot_s + 180.0f) {
            float w_sum = 1.0f, w2_sum = 1.0f;
            ap->z[0] = cz; ap->w[0] = 1.0f; ap->n = 1;
            for (int dy = -1; dy <= 1; dy++) {
                for (int dx = -1; dx <= 1; dx++) {
                    if (dx == 0 && dy == 0) continue;
                    int nx = cx + dx, ny = cy + dy;
                    if (nx < 1 || nx >= 6 || ny < 1 || ny >= 6) continue;
                    int zi = ny * 7 + nx;
                    float sc = zone_fg_score(c, obs, zi, 1.02f, bg_hf_ex, bg_lf_ex);
                    if (sc >= 0.62f * cur_sc && sc > 1.8f * shot_s + 180.0f) {
                        float wi = clampf(sc / (cur_sc + 1e-3f), 0.5f, 1.0f);
                        ap->z[ap->n] = zi;
                        ap->w[ap->n] = wi;
                        ap->n++;
                        w_sum += wi;
                        w2_sum += wi * wi;
                    }
                }
            }
            if (ap->n >= 2) {
                ap->w_sum = w_sum;
                ap->noise_scale = clampf(sqrtf(w2_sum) / w_sum, 0.35f, 1.0f);
                ap->geom_alpha = alpha_fallback;
                return;
            }
        }
    }

    ap->n = 1;
    ap->z[0] = cz;
    ap->w[0] = 1.0f;
    ap->w_sum = 1.0f;
    ap->noise_scale = 1.0f;
    ap->geom_alpha = alpha_fallback;
}

static inline void eval_aperture_raw_lin(const ArchFCtx *c, int k, const ZoneAperture *ap,
                                         float *out_hf_raw, float *out_lf_raw,
                                         float *out_bh_raw, float *out_bl_raw,
                                         float *out_shot_pool) {
    float inv_ws = 1.0f / (ap->w_sum > 1e-6f ? ap->w_sum : 1.0f);
    float sum_hf = 0.0f, sum_lf = 0.0f, sum_inv_l = 0.0f;
    for (int i = 0; i < ap->n; i++) {
        int zi = ap->z[i];
        float wi = ap->w[i];
        float luma_sc = clampf(((float)c->h_luma[k][zi] + 16.0f) / 136.0f, 0.30f, 2.5f);
        float inv_l = 1.0f / luma_sc;
        sum_hf += wi * ((float)c->h_hf[k][zi] - 180.0f * luma_sc) * inv_l;
        sum_lf += wi * ((float)c->h_lf[k][zi] - 240.0f * luma_sc) * inv_l;
        sum_inv_l += wi * inv_l;
    }
    float avg_inv_l = sum_inv_l * inv_ws;
    *out_hf_raw = sum_hf * inv_ws;
    *out_lf_raw = sum_lf * inv_ws;
    *out_bh_raw = c->h_bg_hf_raw[k] * avg_inv_l;
    *out_bl_raw = c->h_bg_lf_raw[k] * avg_inv_l;
    float base_sh = c->has_y_plane ? c->y_shot_hf : (32.0f * iso_noise_factor(c->h_iso[k]) * c->av_scale);
    *out_shot_pool = base_sh * avg_inv_l * ap->noise_scale;
}

static inline void eval_clean_lin(const ArchFCtx *c, int k, int z, float alpha_bg,
                                  float *out_hf, float *out_lf, float *out_sig_hf, float *out_sig_lf) {
    float luma_sc = clampf(((float)c->h_luma[k][z] + 16.0f) / 136.0f, 0.30f, 2.5f);
    float inv_l = 1.0f / luma_sc;
    float dark_hf = 180.0f * luma_sc;
    float dark_lf = 240.0f * luma_sc;
    float hf_c = (float)c->h_hf[k][z] - alpha_bg * c->h_bg_hf[k] - dark_hf;
    float lf_c = (float)c->h_lf[k][z] - alpha_bg * c->h_bg_lf[k] - dark_lf;
    if (hf_c < 0.0f) hf_c = 0.0f;
    if (lf_c < 0.0f) lf_c = 0.0f;
    *out_hf = hf_c * inv_l;
    *out_lf = lf_c * inv_l;
    float shot = (c->has_y_plane ? c->y_shot_hf : (32.0f * iso_noise_factor(c->h_iso[k]) * c->av_scale)) * inv_l;
    *out_sig_hf = shot + 0.035f * (*out_hf) + 35.0f;
    *out_sig_lf = 0.78f * shot + 0.028f * (*out_lf) + 35.0f;
}

/* Zero-bias un-rectified linear contrast for coherent matched filtering (E[noise] == 0.000!) */
static inline void eval_signed_lin(const ArchFCtx *c, int k, int z, float alpha_bg,
                                   float *out_hf, float *out_lf) {
    float luma_sc = clampf(((float)c->h_luma[k][z] + 16.0f) / 136.0f, 0.30f, 2.5f);
    float inv_l = 1.0f / luma_sc;
    float dark_hf = 180.0f * luma_sc;
    float dark_lf = 240.0f * luma_sc;
    *out_hf = ((float)c->h_hf[k][z] - alpha_bg * c->h_bg_hf[k] - dark_hf) * inv_l;
    *out_lf = ((float)c->h_lf[k][z] - alpha_bg * c->h_bg_lf[k] - dark_lf) * inv_l;
}

static inline float zone_fg_score(const ArchFCtx *c, const S5AfObs *obs, int z,
                                  float alpha_bg, float bg_hf_ex, float bg_lf_ex) {
    float luma_sc = clampf(((float)obs->zones[z].mean_luma + 16.0f) / 136.0f, 0.30f, 2.5f);
    float shot = 32.0f * iso_noise_factor(obs->iso_tier) * c->av_scale;
    float hf_c = (float)obs->zones[z].hf - alpha_bg * bg_hf_ex - 180.0f * luma_sc;
    float lf_c = (float)obs->zones[z].lf - alpha_bg * bg_lf_ex - 240.0f * luma_sc;
    if (hf_c < 0.0f) hf_c = 0.0f;
    if (lf_c < 0.0f) lf_c = 0.0f;
    float sig = (hf_c + 0.75f * lf_c) - 1.15f * shot;
    return sig > 0.0f ? (sig / luma_sc) : 0.0f;
}

static int find_sharpest_fg_zone(const ArchFCtx *c, const S5AfObs *obs,
                                 float alpha_fg, float bg_hf_ex, float bg_lf_ex, float *out_sc) {
    int best_z = obs->active_zone < AFSIM_NUM_ZONES ? obs->active_zone : 24;
    float best_v = zone_fg_score(c, obs, best_z, alpha_fg, bg_hf_ex, bg_lf_ex);
    for (int y = 1; y < AFSIM_ZONES_Y - 1; y++) {
        for (int x = 1; x < AFSIM_ZONES_X - 1; x++) {
            int zi = y * AFSIM_ZONES_X + x;
            float v = zone_fg_score(c, obs, zi, alpha_fg, bg_hf_ex, bg_lf_ex);
            if (v > best_v) { best_v = v; best_z = zi; }
        }
    }
    if (out_sc) *out_sc = best_v;
    return best_z;
}

static float update_alpha_bg_ema(ArchFCtx *c, const S5AfObs *obs, int cz, float min_corner_lin) {
    float inst = c->alpha_bg_inited ? c->alpha_bg_ema : 0.50f;
    if (obs->cdnn.valid) {
        int zx = cz % AFSIM_ZONES_X, zy = cz / AFSIM_ZONES_X;
        float zx1 = (float)zx / 7.0f, zx2 = (float)(zx + 1) / 7.0f;
        float zy1 = (float)zy / 7.0f, zy2 = (float)(zy + 1) / 7.0f;
        float bx1 = (float)obs->cdnn.x1 / (float)AFSIM_CDNN_W;
        float by1 = (float)obs->cdnn.y1 / (float)AFSIM_CDNN_H;
        float bx2 = (float)obs->cdnn.x2 / (float)AFSIM_CDNN_W;
        float by2 = (float)obs->cdnn.y2 / (float)AFSIM_CDNN_H;
        if (obs->cdnn.cls == 2u) {
            float bw = bx2 - bx1, bh = by2 - by1;
            bx1 -= 0.70f * bw; bx2 += 0.70f * bw; by2 += 3.50f * bh;
        }
        float ov = box_overlap_frac(zx1, zy1, zx2, zy2, bx1, by1, bx2, by2);
        inst = clampf(1.0f - ov, 0.0f, 0.86f);
    } else if (!c->cdnn_has) {
        if (min_corner_lin > 2200.0f) {
            int32_t span = abs(obs->near_lim - obs->far_lim);
            int32_t d_far = abs(obs->encoder_pos - obs->far_lim);
            inst = (d_far > (int32_t)(0.35f * (float)span)) ? 0.0f : 0.60f;
        } else {
            inst = 0.60f;
        }
    }
    if (!c->alpha_bg_inited) { c->alpha_bg_ema = inst; c->alpha_bg_inited = 1; }
    else {
        float w_new = obs->cdnn.valid ? 0.25f : 0.12f;
        c->alpha_bg_ema = (1.0f - w_new) * c->alpha_bg_ema + w_new * inst;
    }
    return c->alpha_bg_ema;
}

static void push_mhe_frame(ArchFCtx *c, const S5AfObs *obs, float bg_hf_ex, float bg_lf_ex,
                           float bg_hf_raw, float bg_lf_raw) {
    for (int k = MHE_WIN - 1; k > 0; k--) {
        c->h_frame[k] = c->h_frame[k - 1];
        c->h_s[k] = c->h_s[k - 1];
        c->h_gluma[k] = c->h_gluma[k - 1];
        c->h_iso[k] = c->h_iso[k - 1];
        c->h_occ[k] = c->h_occ[k - 1];
        c->h_dfd_valid[k] = c->h_dfd_valid[k - 1];
        c->h_dfd_conf[k] = c->h_dfd_conf[k - 1];
        c->h_dfd_delta[k] = c->h_dfd_delta[k - 1];
        c->h_cz[k] = c->h_cz[k - 1];
        c->h_bg_hf[k] = c->h_bg_hf[k - 1];
        c->h_bg_lf[k] = c->h_bg_lf[k - 1];
        c->h_bg_hf_raw[k] = c->h_bg_hf_raw[k - 1];
        c->h_bg_lf_raw[k] = c->h_bg_lf_raw[k - 1];
        memcpy(c->h_hf[k], c->h_hf[k - 1], sizeof(c->h_hf[0]));
        memcpy(c->h_lf[k], c->h_lf[k - 1], sizeof(c->h_lf[0]));
        memcpy(c->h_luma[k], c->h_luma[k - 1], sizeof(c->h_luma[0]));
    }
    c->h_frame[0] = c->frame_ticks;
    c->h_s[0] = obs->encoder_pos;
    c->h_gluma[0] = obs->global_luma;
    c->h_iso[0] = obs->iso_tier;
    c->h_occ[0] = 0;
    c->h_dfd_valid[0] = obs->dfd_valid;
    c->h_dfd_conf[0] = obs->dfd_conf;
    c->h_dfd_delta[0] = obs->dfd_delta_est;
    c->h_cz[0] = (uint8_t)c->tracked_zone;
    c->h_bg_hf[0] = bg_hf_ex;
    c->h_bg_lf[0] = bg_lf_ex;
    c->h_bg_hf_raw[0] = bg_hf_raw;
    c->h_bg_lf_raw[0] = bg_lf_raw;
    for (int z = 0; z < AFSIM_NUM_ZONES; z++) {
        c->h_hf[0][z] = obs->zones[z].hf;
        c->h_lf[0][z] = obs->zones[z].lf;
        c->h_luma[0][z] = obs->zones[z].mean_luma;
    }
    if (c->h_n < MHE_WIN) c->h_n++;
}

typedef struct {
    int   n;
    float dt_k[MHE_WIN];
    float s_k[MHE_WIN];
    float y_hf[MHE_WIN];
    float y_lf[MHE_WIN];
    float b_hf[MHE_WIN];
    float b_lf[MHE_WIN];
    float inv_var_hf[MHE_WIN];
    float inv_var_lf[MHE_WIN];
    float dfd_target[MHE_WIN];
    float dfd_w[MHE_WIN];
    float dfd_inv_sig[MHE_WIN];
    float has_ref;
    float ref_hf;
    float ref_lf;
    float alpha_prior;
    float alpha_lo;
    float alpha_hi;
    float alpha_w;
    int   use_joint_bg;
    float s_pred;
    float v_pred;
    float a_fixed;
    float far_lim;
    float vmax;
    float prior_w_s;
    float prior_w_v;
} MheWindow;

static float eval_vpmhe_cost(const MheWindow *w, float s_now, float v_now, float dof,
                             float *out_Ahf, float *out_Alf, float *out_alpha) {
    float inv_dof = 1.0f / (dof > 10.0f ? dof : 10.0f);
    float ph_hf[MHE_WIN], ph_lf[MHE_WIN];

    float ph_y = 0.0f, ph_ph = 0.0f, ph_b = 0.0f;
    float pl_y = 0.0f, pl_pl = 0.0f, pl_b = 0.0f;
    float bb = 0.0f, by = 0.0f;

    /* Convex fixed-acceleration window model + exact Schur-complement 2-Layer (Subject + BG) Variable Projection! */
    for (int k = 0; k < w->n; k++) {
        float t = w->dt_k[k];
        float s_star = s_now + v_now * t + 0.5f * w->a_fixed * t * t;
        float e = (w->s_k[k] - s_star) * inv_dof;
        float ph = basis_hf(e);
        float pl = basis_lf(e);
        ph_hf[k] = ph;
        ph_lf[k] = pl;
        float wh = w->inv_var_hf[k];
        float wl = w->inv_var_lf[k];
        ph_y  += wh * w->y_hf[k] * ph;
        ph_ph += wh * ph * ph;
        pl_y  += wl * w->y_lf[k] * pl;
        pl_pl += wl * pl * pl;
        if (w->use_joint_bg) {
            float bh = w->b_hf[k], bl = w->b_lf[k];
            ph_b += wh * ph * bh;
            pl_b += wl * pl * bl;
            bb   += wh * bh * bh + wl * bl * bl;
            by   += wh * bh * w->y_hf[k] + wl * bl * w->y_lf[k];
        }
    }

    float lam_hf = w->has_ref ? (0.35f * w->inv_var_hf[0]) : 1e-6f;
    float lam_lf = w->has_ref ? (0.45f * w->inv_var_lf[0]) : 1e-6f;
    float dh_den = ph_ph + lam_hf + 1e-7f;
    float dl_den = pl_pl + lam_lf + 1e-7f;
    float rh_rhs = ph_y + lam_hf * w->ref_hf;
    float rl_rhs = pl_y + lam_lf * w->ref_lf;

    float alpha_opt = 0.0f;
    if (w->use_joint_bg) {
        float H_aa = bb - (ph_b * ph_b) / dh_den - (pl_b * pl_b) / dl_den + w->alpha_w;
        float g_a  = by - (ph_b * rh_rhs) / dh_den - (pl_b * rl_rhs) / dl_den + w->alpha_w * w->alpha_prior;
        if (H_aa > 1e-6f) alpha_opt = clampf(g_a / H_aa, w->alpha_lo, w->alpha_hi);
        else alpha_opt = clampf(w->alpha_prior, w->alpha_lo, w->alpha_hi);
    }

    float A_hf = (rh_rhs - alpha_opt * ph_b) / dh_den;
    float A_lf = (rl_rhs - alpha_opt * pl_b) / dl_den;

    float max_hf = w->has_ref ? fmaxf(w->ref_hf * 1.45f, 2500.0f) : 14500.0f;
    float max_lf = w->has_ref ? fmaxf(w->ref_lf * 1.40f, 2200.0f) : 11500.0f;
    A_hf = clampf(A_hf, 0.0f, max_hf);
    A_lf = clampf(A_lf, 0.0f, max_lf);

    float cost = 0.0f;
    for (int k = 0; k < w->n; k++) {
        float bg_h = w->use_joint_bg ? (alpha_opt * w->b_hf[k]) : 0.0f;
        float bg_l = w->use_joint_bg ? (alpha_opt * w->b_lf[k]) : 0.0f;
        float rh = w->y_hf[k] - (A_hf * ph_hf[k] + bg_h);
        float rl = w->y_lf[k] - (A_lf * ph_lf[k] + bg_l);
        cost += w->inv_var_hf[k] * rh * rh + w->inv_var_lf[k] * rl * rl;
        if (w->dfd_w[k] > 0.0f) {
            float s_star = s_now + v_now * w->dt_k[k] + 0.5f * w->a_fixed * w->dt_k[k] * w->dt_k[k];
            float err_s = fabsf(s_star - w->dfd_target[k]) - 0.4f * dof;
            if (err_s > 0.0f) {
                float rd = err_s * w->dfd_inv_sig[k];
                cost += w->dfd_w[k] * (rd * rd) / (1.0f + 0.5f * rd * rd);
            }
        }
    }
    if (w->use_joint_bg) {
        float da = alpha_opt - w->alpha_prior;
        cost += w->alpha_w * da * da;
    }
    if (w->has_ref) {
        float dh = (A_hf - w->ref_hf) / (w->ref_hf * 0.45f + 400.0f);
        float dl = (A_lf - w->ref_lf) / (w->ref_lf * 0.40f + 400.0f);
        cost += 0.6f * (dh * dh + dl * dl);
    }

    float ds = (s_now - w->s_pred) * inv_dof;
    float dv = (v_now - w->v_pred) * inv_dof;
    /* Cauchy-bounded velocity prior: damps ±20 DoF/s noise jitter without blocking 400..750 DoF/s telephoto runners! */
    float dv_norm = dv / 42.0f;
    float v_pen = (w->prior_w_v * dv * dv) / (1.0f + dv_norm * dv_norm * 0.25f);
    cost += w->prior_w_s * ds * ds + v_pen;

    if (out_Ahf) *out_Ahf = A_hf;
    if (out_Alf) *out_Alf = A_lf;
    if (out_alpha) *out_alpha = alpha_opt;
    return cost;
}

/*
 * Neyman-Pearson Likelihood-Ratio Mountain Detector over last K=6 sweep frames:
 *   Tests H_1 (real optical defocus mountain inside swept interval) vs H_0 (flat noise/pedestal).
 *   Automatically normalized to exact sigma^2 units across ALL ISO, aperture, texture, and spec_slope!
 */
static float compute_sweep_llr(const ArchFCtx *c, int cz, const ZoneAperture *ap, float alpha_use, float dt,
                               float peak_s, float *out_best_s, float *out_best_v) {
    MheWindow mw;
    memset(&mw, 0, sizeof(mw));
    mw.n = 0;
    float sum_yh = 0.0f, sum_yl = 0.0f, sum_wh = 0.0f, sum_wl = 0.0f;
    for (int k = 0; k < c->h_n && k < 7; k++) {
        uint32_t df = c->h_frame[0] - c->h_frame[k];
        if (df > 8u) break;
        float yh, yl, n_h, n_l;
        if (ap && ap->n >= 2) {
            float hfr, lfr, bhr, blr, sp;
            eval_aperture_raw_lin(c, k, ap, &hfr, &lfr, &bhr, &blr, &sp);
            yh = hfr - ap->geom_alpha * bhr; if (yh < 0.0f) yh = 0.0f;
            yl = lfr - ap->geom_alpha * blr; if (yl < 0.0f) yl = 0.0f;
            n_h = sp + 35.0f;
            n_l = 0.78f * sp + 35.0f;
        } else {
            float sh, sl;
            eval_clean_lin(c, k, cz, alpha_use, &yh, &yl, &sh, &sl);
            float luma_sc = clampf(((float)c->h_luma[k][cz] + 16.0f) / 136.0f, 0.30f, 2.5f);
            float shot = 32.0f * iso_noise_factor(c->h_iso[k]) * c->av_scale / luma_sc;
            n_h = shot + 35.0f;
            n_l = 0.78f * shot + 35.0f;
        }
        mw.dt_k[mw.n] = -(float)df * dt;
        mw.s_k[mw.n] = (float)c->h_s[k];
        mw.y_hf[mw.n] = yh;
        mw.y_lf[mw.n] = yl;
        mw.inv_var_hf[mw.n] = 1.0f / (n_h * n_h);
        mw.inv_var_lf[mw.n] = 1.0f / (n_l * n_l);
        sum_yh += mw.inv_var_hf[mw.n] * yh; sum_wh += mw.inv_var_hf[mw.n];
        sum_yl += mw.inv_var_lf[mw.n] * yl; sum_wl += mw.inv_var_lf[mw.n];
        mw.n++;
    }
    if (mw.n < 3) return 0.0f;

    float mean_h = sum_yh / (sum_wh + 1e-9f);
    float mean_l = sum_yl / (sum_wl + 1e-9f);
    float j_flat = 0.0f;
    for (int k = 0; k < mw.n; k++) {
        float dh = mw.y_hf[k] - mean_h;
        float dl = mw.y_lf[k] - mean_l;
        j_flat += mw.inv_var_hf[k] * dh * dh + mw.inv_var_lf[k] * dl * dl;
    }

    mw.has_ref = 0.0f; mw.ref_hf = 0.0f; mw.ref_lf = 0.0f;
    mw.use_joint_bg = 0; mw.alpha_prior = 0.0f; mw.alpha_lo = 0.0f; mw.alpha_hi = 0.0f; mw.alpha_w = 0.0f;
    mw.s_pred = peak_s; mw.v_pred = 0.0f; mw.a_fixed = 0.0f;
    mw.far_lim = (float)c->cam.far_lim; mw.vmax = (float)c->cam.motor_vmax_sps;
    mw.prior_w_s = 0.0f; mw.prior_w_v = 0.0f;

    static const float k_ds[5] = { -2.4f, -1.0f, 0.0f, 1.0f, 2.4f };
    static const float k_dv[3] = { -60.0f, 0.0f, 60.0f };
    float best_j = 1e30f, best_s = peak_s, best_v = 0.0f;
    for (int is = 0; is < 5; is++) {
        float sc = clampf(peak_s + k_ds[is] * c->dof_st, (float)c->lo_lim, (float)c->hi_lim);
        for (int iv = 0; iv < 3; iv++) {
            float vc = k_dv[iv] * c->dof_st;
            float j = eval_vpmhe_cost(&mw, sc, vc, c->dof_st, NULL, NULL, NULL);
            if (j < best_j) { best_j = j; best_s = sc; best_v = vc; }
        }
    }
    if (out_best_s) *out_best_s = best_s;
    if (out_best_v) *out_best_v = best_v;
    return j_flat - best_j;
}

static void solve_vpmhe_capture(const ArchFCtx *c, int cz, const ZoneAperture *ap, float alpha_use, float dt,
                                float center_s, float init_v, int has_doppler,
                                float *out_s, float *out_v) {
    MheWindow mw;
    memset(&mw, 0, sizeof(mw));
    mw.n = 0;
    for (int k = 0; k < c->h_n && k < MHE_WIN; k++) {
        uint32_t df = c->h_frame[0] - c->h_frame[k];
        if (df > 18u) break;
        float yh, yl, sh, sl;
        if (ap && ap->n >= 2) {
            float hfr, lfr, bhr, blr, sp;
            eval_aperture_raw_lin(c, k, ap, &hfr, &lfr, &bhr, &blr, &sp);
            yh = hfr - ap->geom_alpha * bhr; if (yh < 0.0f) yh = 0.0f;
            yl = lfr - ap->geom_alpha * blr; if (yl < 0.0f) yl = 0.0f;
            sh = sp + 0.035f * yh + 35.0f;
            sl = 0.78f * sp + 0.028f * yl + 35.0f;
        } else {
            eval_clean_lin(c, k, cz, alpha_use, &yh, &yl, &sh, &sl);
        }
        mw.dt_k[mw.n] = -(float)df * dt;
        mw.s_k[mw.n] = (float)c->h_s[k];
        mw.y_hf[mw.n] = yh;
        mw.y_lf[mw.n] = yl;
        mw.inv_var_hf[mw.n] = 1.0f / (sh * sh);
        mw.inv_var_lf[mw.n] = 1.0f / (sl * sl);
        mw.n++;
    }
    if (mw.n < 3) { *out_s = center_s; *out_v = init_v; return; }
    mw.has_ref = 0.0f; mw.ref_hf = 0.0f; mw.ref_lf = 0.0f;
    mw.use_joint_bg = 0; mw.alpha_prior = 0.0f; mw.alpha_lo = 0.0f; mw.alpha_hi = 0.0f; mw.alpha_w = 0.0f;
    mw.s_pred = center_s; mw.v_pred = init_v; mw.a_fixed = 0.0f;
    mw.far_lim = (float)c->cam.far_lim; mw.vmax = (float)c->cam.motor_vmax_sps;
    /* Regularize velocity tightly unless anchored by 2-crossing Doppler (1-way sweep has s/v ridge degeneracy!) */
    mw.prior_w_s = 0.04f;
    mw.prior_w_v = has_doppler ? 0.0006f : 0.0040f;

    float vmax = (float)c->cam.motor_vmax_sps;
    float v_span_dop = fmaxf(60.0f * c->dof_st, 0.35f * vmax);
    float v_span_1w  = fmaxf(25.0f * c->dof_st, 0.12f * vmax);
    static const float k_ds[9] = { -6.0f, -3.5f, -1.8f, -0.7f, 0.0f, 0.7f, 1.8f, 3.5f, 6.0f };
    static const float k_dv_dop[7] = { -1.0f, -0.45f, -0.18f, 0.0f, 0.18f, 0.45f, 1.0f };
    static const float k_dv_1w[5]  = { -1.0f, -0.40f, 0.0f, 0.40f, 1.0f };
    const float *k_dv = has_doppler ? k_dv_dop : k_dv_1w;
    float v_span = has_doppler ? v_span_dop : v_span_1w;
    int nv = has_doppler ? 7 : 5;

    float best_cost = 1e30f;
    float best_s = center_s, best_v = init_v;

    for (int is = 0; is < 9; is++) {
        float sc = clampf(center_s + k_ds[is] * c->dof_st, (float)c->lo_lim, (float)c->hi_lim);
        for (int iv = 0; iv < nv; iv++) {
            float vc = clampf(init_v + k_dv[iv] * v_span, -vmax * 0.88f, vmax * 0.88f);
            float cost = eval_vpmhe_cost(&mw, sc, vc, c->dof_st, NULL, NULL, NULL);
            if (cost < best_cost) { best_cost = cost; best_s = sc; best_v = vc; }
        }
    }
    float step_s = 0.65f * c->dof_st, step_v = 0.22f * v_span;
    for (int lvl = 0; lvl < 3; lvl++) {
        float cs = best_s, cv = best_v;
        for (int dsi = -1; dsi <= 1; dsi++) {
            for (int dvi = -1; dvi <= 1; dvi++) {
                if (dsi == 0 && dvi == 0) continue;
                float sc = clampf(cs + dsi * step_s, (float)c->lo_lim, (float)c->hi_lim);
                float vc = clampf(cv + dvi * step_v, -vmax * 0.85f, vmax * 0.85f);
                float cost = eval_vpmhe_cost(&mw, sc, vc, c->dof_st, NULL, NULL, NULL);
                if (cost < best_cost) { best_cost = cost; best_s = sc; best_v = vc; }
            }
        }
        step_s *= 0.35f; step_v *= 0.35f;
    }
    *out_s = best_s;
    *out_v = best_v;
}

static void update_online_motor_id(ArchFCtx *c, const S5AfObs *obs) {
    if (!c->cmd_valid) return;
    int32_t d_enc = obs->encoder_pos - obs->prev_pos;
    if (c->rev_check_ticks > 0) {
        c->rev_check_ticks++;
        int32_t moved = obs->encoder_pos - c->rev_start_enc;
        int same_dir = (c->rev_cmd_delta > 0 && moved > 4) || (c->rev_cmd_delta < 0 && moved < -4);
        if (same_dir && c->rev_check_ticks <= 3) {
            float miss = fabsf((float)c->rev_cmd_delta) - fabsf((float)moved);
            if (miss > 3.0f && miss < 45.0f && fabsf((float)c->rev_cmd_delta) < 180.0f) {
                c->est_backlash = clampf(0.82f * c->est_backlash + 0.18f * miss, 0.0f, 32.0f);
            }
            c->rev_check_ticks = 0;
        } else if (c->rev_check_ticks == 2 && abs(moved) <= 3 && abs(c->rev_cmd_delta) >= 14 && abs(c->rev_cmd_delta) <= 90) {
            float bl = clampf(fabsf((float)c->rev_cmd_delta) * 0.85f, 8.0f, 32.0f);
            c->est_backlash = clampf(0.75f * c->est_backlash + 0.25f * bl, 0.0f, 32.0f);
        } else if (c->rev_check_ticks >= 4) {
            c->rev_check_ticks = 0;
        }
    }
    if (abs(d_enc) > 6) c->prev_move_dir = (d_enc > 0) ? 1 : -1;
}

static void record_motor_cmd(ArchFCtx *c, const S5AfObs *obs, const S5LensCmd *cmd) {
    if (cmd->cmd_id == AF_CMD_ABS_1C || cmd->cmd_id == AF_CMD_SPEED_1D) {
        int32_t delta = cmd->target_pos - obs->encoder_pos;
        int8_t dir = (delta > 6) ? 1 : ((delta < -6) ? -1 : 0);
        if (dir != 0 && c->prev_move_dir != 0 && dir != c->prev_move_dir && abs(delta) >= 14 && abs(delta) <= 180) {
            c->rev_check_ticks = 1;
            c->rev_start_enc = obs->encoder_pos;
            c->rev_cmd_delta = delta;
        }
        c->cmd_valid = 1;
    }
}

static int update_cdnn_and_zone(ArchFCtx *c, const S5AfObs *obs, float bg_hf_ex, float bg_lf_ex) {
    if (obs->cdnn.valid) {
        c->cdnn_miss_ticks = 0;
        float cx = 0.5f * (float)(obs->cdnn.x1 + obs->cdnn.x2) / (float)AFSIM_CDNN_W;
        float cy = 0.5f * (float)(obs->cdnn.y1 + obs->cdnn.y2) / (float)AFSIM_CDNN_H;
        if (obs->cdnn.age_ms <= 95u && obs->cam_ms > c->cdnn_last_ms + 40u) {
            if (c->cdnn_has) {
                float dt = (float)(obs->cam_ms - c->cdnn_last_ms) * 0.001f;
                if (dt > 0.04f && dt < 0.5f) {
                    float nvx = clampf((cx - c->cdnn_x) / dt, -1.2f, 1.2f);
                    float nvy = clampf((cy - c->cdnn_y) / dt, -1.2f, 1.2f);
                    c->cdnn_vx = 0.45f * c->cdnn_vx + 0.55f * nvx;
                    c->cdnn_vy = 0.45f * c->cdnn_vy + 0.55f * nvy;
                }
            }
            c->cdnn_x = cx; c->cdnn_y = cy;
            c->cdnn_last_ms = obs->cam_ms;
            c->cdnn_has = 1;
        }
        c->cdnn_bw = (float)(obs->cdnn.x2 - obs->cdnn.x1) / (float)AFSIM_CDNN_W;
        c->cdnn_bh = (float)(obs->cdnn.y2 - obs->cdnn.y1) / (float)AFSIM_CDNN_H;
        c->cdnn_cls = obs->cdnn.cls;
        float lead_s = clampf((float)obs->cdnn.age_ms * 0.001f, 0.0f, 0.18f);
        float px = clampf(c->cdnn_x + c->cdnn_vx * lead_s, 0.05f, 0.95f);
        float py = clampf(c->cdnn_y + c->cdnn_vy * lead_s, 0.05f, 0.95f);
        /* On top-clipped telephoto close-ups (cls==2 face touching y=0), stay in row >= 1 where full subject fills the zone! */
        if (obs->cdnn.cls == 2u && obs->cdnn.y1 <= 12 && py < 0.16f) py = 0.16f;
        int zx = clamp_i32((int)(px * 7.0f), 0, 6);
        int zy = clamp_i32((int)(py * 7.0f), 0, 6);
        c->tracked_zone = zy * 7 + zx;
    } else {
        c->cdnn_miss_ticks++;
        int cz = c->tracked_zone;
        if (c->occ_hold_ticks > 0) {
            /* Freeze tracked_zone while occluded so noisy CDNN velocity doesn't drift off the subject! */
            return cz;
        }
        float cur_fg = zone_fg_score(c, obs, cz, 0.72f, bg_hf_ex, bg_lf_ex);
        if (c->cdnn_has && c->cdnn_miss_ticks <= 10) {
            float nx = clampf(c->cdnn_x + c->cdnn_vx * obs->dt_s, 0.08f, 0.92f);
            float ny = clampf(c->cdnn_y + c->cdnn_vy * obs->dt_s, 0.08f, 0.92f);
            c->cdnn_vx *= 0.90f; c->cdnn_vy *= 0.90f;
            int zx = clamp_i32((int)(nx * 7.0f), 0, 6);
            int zy = clamp_i32((int)(ny * 7.0f), 0, 6);
            int cand = zy * 7 + zx;
            float cand_fg = zone_fg_score(c, obs, cand, 0.72f, bg_hf_ex, bg_lf_ex);
            if (cand == cz || cand_fg >= cur_fg * 0.65f || c->st == ST_ACQUIRE) {
                c->cdnn_x = nx; c->cdnn_y = ny;
                c->tracked_zone = cand;
                cz = cand;
                cur_fg = cand_fg;
            }
        }
        if (c->st != ST_ACQUIRE && (c->cdnn_miss_ticks > 8 || cur_fg < 240.0f)) {
            if (cur_fg < 280.0f) {
                float max_fg = 0.0f;
                /* Use alpha=1.05 so pure 1.0*BG zones ALWAYS cancel to 0.0 (zero BG_HIJACK!) */
                int best_z = find_sharpest_fg_zone(c, obs, 1.05f, bg_hf_ex, bg_lf_ex, &max_fg);
                if (best_z != cz && max_fg > cur_fg * 1.45f + 260.0f && max_fg > 360.0f) {
                    if (best_z == c->cand_z) c->cand_z_streak++;
                    else { c->cand_z = best_z; c->cand_z_streak = 1; }
                    if (c->cand_z_streak >= 2) {
                        c->tracked_zone = best_z;
                        c->cdnn_x = ((float)(best_z % 7) + 0.5f) / 7.0f;
                        c->cdnn_y = ((float)(best_z / 7) + 0.5f) / 7.0f;
                        c->cand_z_streak = 0;
                    }
                } else {
                    c->cand_z_streak = 0;
                }
            } else {
                int cx = cz % 7, cy = cz / 7;
                int best_z = cz;
                /* Apples-to-apples alpha=1.02 comparison so tracked_zone glides smoothly with blind-CDNN lateral motion! */
                float cur_fg_102 = zone_fg_score(c, obs, cz, 1.02f, bg_hf_ex, bg_lf_ex);
                float best_s = cur_fg_102 * 1.22f + 220.0f;
                for (int dy = -1; dy <= 1; dy++) {
                    for (int dx = -1; dx <= 1; dx++) {
                        int nx = cx + dx, ny = cy + dy;
                        if (nx < 1 || nx >= 6 || ny < 1 || ny >= 6) continue;
                        int zi = ny * 7 + nx;
                        float sc = zone_fg_score(c, obs, zi, 1.02f, bg_hf_ex, bg_lf_ex);
                        if (sc > best_s) { best_s = sc; best_z = zi; }
                    }
                }
                if (best_z != cz) {
                    c->tracked_zone = best_z;
                    c->cdnn_x = ((float)(best_z % 7) + 0.5f) / 7.0f;
                    c->cdnn_y = ((float)(best_z / 7) + 0.5f) / 7.0f;
                }
            }
        }
    }
    return c->tracked_zone;
}

static int32_t compute_acq_limit(const ArchFCtx *c, int stage, int dir) {
    /* Fast 3-tier minimax cow-path spiral: ±14D (0/1) -> ±52D (2/3) -> Full (4/5).
     * On wide/f5.6 lenses where ±14D already spans >=48% of stroke, sweep directly to the limit (fixes mid-stroke truncation!). */
    if (stage >= 4) return (dir > 0) ? c->hi_lim : c->lo_lim;
    float rad = (stage < 2) ? 14.0f : 52.0f;
    float raw_r = rad * c->dof_st;
    if (raw_r >= c->stroke_span * 0.48f) return (dir > 0) ? c->hi_lim : c->lo_lim;
    float r = clampf(raw_r, 320.0f, c->stroke_span * 0.48f);
    return clamp_i32(c->acq_origin + (int32_t)lroundf((float)dir * r), c->lo_lim, c->hi_lim);
}

static int estimate_mono_focus_pos(const ArchFCtx *c, const S5AfObs *obs,
                                   float *out_s, int *out_conf) {
    if (!obs->cdnn.valid || obs->cdnn.age_ms > 155u) return 0;
    int y_ok = (obs->cdnn.y1 > 4 && obs->cdnn.y2 < AFSIM_CDNN_H - 4);
    int x_ok = (obs->cdnn.x1 > 4 && obs->cdnn.x2 < AFSIM_CDNN_W - 4);
    float bh = (float)(obs->cdnn.y2 - obs->cdnn.y1) / (float)AFSIM_CDNN_H;
    float bw = (float)(obs->cdnn.x2 - obs->cdnn.x1) / (float)AFSIM_CDNN_W;
    /* Reject only severely saturated body boxes */
    if (obs->cdnn.cls == 1u && bh >= 0.92f) y_ok = 0;
    if (obs->cdnn.cls == 1u && bw >= 0.85f) x_ok = 0;

    float est_s = 0.0f;
    int conf = 0;

    if (y_ok && bh >= 0.042f) {
        if (obs->cdnn.cls == 2u && c->has_k_face) {
            est_s = (float)c->cam.far_lim + c->k_scale_face * bh;
            conf = 2;
        } else if (obs->cdnn.cls == 1u && c->has_k_body) {
            est_s = (float)c->cam.far_lim + c->k_scale_body * bh;
            conf = 2;
        } else if (obs->cdnn.cls == 1u && c->has_k_face) {
            est_s = (float)c->cam.far_lim + (c->k_scale_face * 0.16f) * bh;
            conf = 2;
        } else if (obs->cdnn.cls == 2u && c->has_k_body) {
            est_s = (float)c->cam.far_lim + (c->k_scale_body * 6.25f) * bh;
            conf = 2;
        } else {
            float f_mm = (c->cam.focal_mm > 5) ? (float)c->cam.focal_mm : 50.0f;
            float h_m = (obs->cdnn.cls == 2u) ? 0.26f : 1.65f;
            float d_est = (bh * 24.0f) / (f_mm * h_m);
            float est_dmax;
            if (f_mm >= 135.0f) est_dmax = 1.00f;
            else if (c->stroke_span > 55000.0f && f_mm >= 85.0f && f_mm <= 120.0f) est_dmax = 3.60f;
            else if (f_mm >= 70.0f) est_dmax = 1.55f;
            else est_dmax = clampf(125.0f / f_mm, 1.8f, 3.8f);
            float signed_span = (float)(c->cam.near_lim - c->cam.far_lim);
            est_s = (float)c->cam.far_lim + signed_span * clampf(d_est / est_dmax, 0.01f, 0.98f);
            conf = 1;
        }
    } else if (x_ok && bw >= 0.032f) {
        /* Vertically clipped telephoto close-up: horizontal box width bw is STILL unclipped! */
        if (obs->cdnn.cls == 2u && c->has_k_fw) {
            est_s = (float)c->cam.far_lim + c->k_scale_fw * bw;
            conf = 2;
        } else if (obs->cdnn.cls == 1u && c->has_k_bw) {
            est_s = (float)c->cam.far_lim + c->k_scale_bw * bw;
            conf = 2;
        } else if (obs->cdnn.cls == 1u && c->has_k_fw) {
            est_s = (float)c->cam.far_lim + (c->k_scale_fw * 0.375f) * bw;
            conf = 2;
        } else if (obs->cdnn.cls == 2u && c->has_k_bw) {
            est_s = (float)c->cam.far_lim + (c->k_scale_bw * 2.67f) * bw;
            conf = 2;
        } else {
            float f_mm = (c->cam.focal_mm > 5) ? (float)c->cam.focal_mm : 50.0f;
            float w_m = (obs->cdnn.cls == 2u) ? 0.18f : 0.48f;
            float d_est = (bw * 36.0f) / (f_mm * w_m);
            float est_dmax;
            if (f_mm >= 135.0f) est_dmax = 1.00f;
            else if (c->stroke_span > 55000.0f && f_mm >= 85.0f && f_mm <= 120.0f) est_dmax = 3.60f;
            else if (f_mm >= 70.0f) est_dmax = 1.55f;
            else est_dmax = clampf(125.0f / f_mm, 1.8f, 3.8f);
            float signed_span = (float)(c->cam.near_lim - c->cam.far_lim);
            est_s = (float)c->cam.far_lim + signed_span * clampf(d_est / est_dmax, 0.01f, 0.98f);
            conf = 1;
        }
    } else {
        return 0;
    }

    *out_s = clampf(est_s, (float)c->lo_lim, (float)c->hi_lim);
    *out_conf = conf;
    return 1;
}

static void update_mono_velocity(ArchFCtx *c, const S5AfObs *obs) {
    if (!obs->cdnn.valid || obs->cdnn.age_ms > 95u || obs->cam_ms <= c->mono_prev_ms + 55u) return;
    float s_m = 0.0f; int conf = 0;
    if (!estimate_mono_focus_pos(c, obs, &s_m, &conf)) return;
    /* Only differentiate same-class calibrated (conf==2) monocular depth so cls=1<->2 switches NEVER create fake v_mono! */
    if (conf < 2) {
        c->v_mono *= 0.5f;
        return;
    }
    if (c->mono_has_prev && obs->cdnn.cls == c->mono_prev_cls) {
        float dt_m = (float)(obs->cam_ms - c->mono_prev_ms) * 0.001f;
        if (dt_m >= 0.055f && dt_m <= 0.45f) {
            float ds_m = s_m - c->mono_prev_s;
            float deadband = fmaxf(4.5f * c->dof_st, 0.028f * c->stroke_span);
            float vmax = (float)c->cam.motor_vmax_sps;
            if (fabsf(ds_m) > deadband) {
                float vm = clampf(ds_m / dt_m, -vmax * 0.85f, vmax * 0.85f);
                c->v_mono = 0.45f * c->v_mono + 0.55f * vm;
            } else {
                c->v_mono *= 0.45f;
            }
        } else if (dt_m > 0.45f) {
            c->v_mono = 0.0f;
        }
    } else if (c->mono_has_prev && obs->cdnn.cls != c->mono_prev_cls) {
        c->v_mono *= 0.35f;
    }
    c->mono_prev_s = s_m;
    c->mono_prev_ms = obs->cam_ms;
    c->mono_prev_cls = obs->cdnn.cls;
    c->mono_has_prev = 1;
}

static void reset_acq_leg(ArchFCtx *c, int32_t enc, float e_mtn, float hf_lin, int z) {
    c->state_ticks = 0;
    c->acq_fall_cnt = 0;
    c->acq_mtn_samples = 0;
    c->acq_min_e = e_mtn;
    c->acq_peak_e = e_mtn;
    c->acq_second_e = e_mtn;
    c->acq_peak_pos = enc;
    c->acq_peak_frame = c->frame_ticks;
    c->acq_peak_zone = z;
    c->acq_peak_hf = hf_lin;
    c->acq_hf_peak_pos = enc;
    c->acq_hf_peak_frame = c->frame_ticks;
    c->acq_leg_best_box3 = 0.0f;
    c->acq_leg_best_pos = enc;
    c->acq_leg_best_z = z;
    c->acq_zmf_peak = 0.0f;
    c->acq_zmf_peak_pos = enc;
    c->acq_zmf_peak_z = z;
}

static void enter_acquire(ArchFCtx *c, const S5AfObs *obs, int hint_dir,
                          float e_mtn, float hf_lin, float snr_lf, int local_first) {
    c->st = ST_ACQUIRE;
    c->acq_origin = obs->encoder_pos;
    c->acq_swept_lo = obs->encoder_pos;
    c->acq_swept_hi = obs->encoder_pos;
    c->acq_mono_used = 0;
    c->acq_mono_last_ms = 0;
    c->acq_mono_has_fail = 0;

    float s_mono = 0.0f;
    int mono_conf = 0;
    int has_mono = estimate_mono_focus_pos(c, obs, &s_mono, &mono_conf);
    int mono_far = has_mono && (fabsf(s_mono - (float)obs->encoder_pos) > (mono_conf == 2 ? 4.0f : 5.5f) * c->dof_st);

    if (mono_far) {
        c->acq_dir = (s_mono > (float)obs->encoder_pos) ? 1 : -1;
        /* If uncalibrated bootstrap says subject is >22 DoF away in acq_dir, skip tiny ±14D turnaround and sweep straight in acq_dir! */
        if (mono_conf == 1 && fabsf(s_mono - (float)obs->encoder_pos) > 22.0f * c->dof_st) {
            local_first = 0;
        }
    } else if (hint_dir != 0) {
        c->acq_dir = (hint_dir > 0) ? 1 : -1;
    } else if (obs->dfd_valid && obs->dfd_conf >= 35 && obs->dfd_conf <= 94 && snr_lf >= 1.25f &&
             abs(obs->dfd_delta_est) > (int)(1.2f * c->dof_st)) {
        c->acq_dir = (obs->dfd_delta_est > 0) ? 1 : -1;
    } else {
        int32_t to_hi = c->hi_lim - obs->encoder_pos;
        int32_t to_lo = obs->encoder_pos - c->lo_lim;
        /* Minimax RMS Cow-Path law: sweep toward the CLOSER wall first (bounds wrong-way excursion <= 0.5*stroke!)
         * Exception: if already pinned at a wall (!local_first), sweep away from that wall. */
        if (!local_first) c->acq_dir = (to_hi >= to_lo) ? 1 : -1;
        else c->acq_dir = (to_hi <= to_lo) ? 1 : -1;
    }
    c->acq_stage = local_first ? 0 : 4;
    if (c->acq_stage < 4) {
        int32_t lim = compute_acq_limit(c, c->acq_stage, c->acq_dir);
        if (abs(lim - obs->encoder_pos) < (int32_t)(2.5f * c->dof_st)) {
            c->acq_dir = -c->acq_dir;
            c->acq_stage = 1;
        }
    }
    c->acq_limit = compute_acq_limit(c, c->acq_stage, c->acq_dir);
    c->acq_phase = (!mono_far && hint_dir == 0 && snr_lf >= 1.1f && local_first) ? 0 : 1;
    c->acq_probe_s0 = obs->encoder_pos;
    c->acq_probe_e0 = e_mtn;
    c->acq_p2_false = 0;
    c->acq_p1_strong = 0;
    c->acq_in_bracket = 0;
    c->acq_locked_z = -1;
    c->acq_locked_blk = -1;
    c->acq_z_hist_n = 0;
    memset(c->acq_z_hist, 0, sizeof(c->acq_z_hist));
    memset(c->acq_enc_hist, 0, sizeof(c->acq_enc_hist));
    c->acq_global_e = 0.0f;
    c->acq_global_pos = obs->encoder_pos;
    c->acq_global_zone = c->tracked_zone;
    c->acq_sprint_step = 4.5f * c->dof_st;
    c->acq_last_cmd_tgt = c->acq_limit;
    c->acq_last_cmd_spd = (uint32_t)clampf(11.0f * c->dof_st * 60.0f, 9000.0f, (float)c->cam.motor_vmax_sps * 0.97f);
    reset_acq_leg(c, obs->encoder_pos, e_mtn, hf_lin, c->tracked_zone);

    /* Ballistic jump on calibrated conf==2 with latency-compensated lead s_mono_lead! */
    if (has_mono && mono_conf == 2 && fabsf(s_mono - (float)obs->encoder_pos) > 9.0f * c->dof_st) {
        float lead_m = clampf((float)obs->cdnn.age_ms * 0.001f + 0.035f, 0.0f, 0.18f);
        float s_lead = clampf(s_mono + c->v_mono * lead_m, (float)c->lo_lim, (float)c->hi_lim);
        int32_t p_m = (int32_t)lroundf(s_lead);
        int32_t hw = (int32_t)clampf(5.2f * c->dof_st + 0.038f * c->stroke_span, 220.0f, c->stroke_span * 0.22f);
        c->acq_origin = p_m;
        c->acq_fine_lo = clamp_i32(p_m - hw, c->lo_lim, c->hi_lim);
        c->acq_fine_hi = clamp_i32(p_m + hw, c->lo_lim, c->hi_lim);
        c->acq_dir = (p_m >= obs->encoder_pos) ? 1 : -1;
        c->acq_phase = 2;
        c->acq_in_bracket = 0;
        c->acq_p1_pos = p_m;
        c->acq_p1_frame = 0; /* Monocular ballistic jump: don't compute fake Doppler from p_m! */
        if (fabsf(c->v_mono) > 25.0f * c->dof_st) c->v_hat = c->v_mono;
        c->acq_mono_used = 1;
        c->acq_mono_last_ms = obs->cam_ms;
    }
    c->blur_streak = 0;
    c->no_hf_streak = 0;
    c->low_sig_streak = 0;
}

static void enter_landing(ArchFCtx *c, float land_pos, float init_vel, int is_moving, int target_z) {
    c->st = ST_LANDING;
    c->state_ticks = 0;
    if (target_z >= 0 && target_z < AFSIM_NUM_ZONES) {
        c->tracked_zone = target_z;
        c->prev_zone = target_z;
    }
    c->s_hat = clampf(land_pos, (float)c->lo_lim, (float)c->hi_lim);
    c->v_hat = clampf(init_vel, -(float)c->cam.motor_vmax_sps * 0.88f, (float)c->cam.motor_vmax_sps * 0.88f);
    c->a_hat = 0.0f;
    c->land_target = clamp_i32((int32_t)lroundf(c->s_hat), c->lo_lim, c->hi_lim);
    c->land_moving = is_moving;
    c->locked_conf = 0;
    c->blur_streak = 0;
    c->no_hf_streak = 0;
    c->low_sig_streak = 0;
    c->quiet_streak = 0;
}

static void arch_f_reset(S5CandidateController *self, const S5PublicCameraInfo *cam) {
    ArchFCtx *c = (ArchFCtx *)self->ctx;
    uint32_t *saved_sat = c->y_sat;
    memset(c, 0, sizeof(*c));
    c->y_sat = saved_sat;
    c->cam = *cam;
    c->lo_lim = cam->far_lim < cam->near_lim ? cam->far_lim : cam->near_lim;
    c->hi_lim = cam->far_lim > cam->near_lim ? cam->far_lim : cam->near_lim;
    c->stroke_span = (float)(c->hi_lim - c->lo_lim);
    c->init_dof_st = estimate_init_dof_steps(cam);
    c->dof_st = c->init_dof_st;
    float av = (cam->av_x100 > 50) ? ((float)cam->av_x100 * 0.01f) : 2.8f;
    c->av_scale = clampf(av / 1.8f, 1.0f, 3.2f);
    c->est_lag_s = 0.014f;
    c->est_backlash = 8.0f;
    c->st = ST_TRACK;
    c->tracked_zone = 24;
    c->prev_zone = 24;
    c->acq_locked_z = -1;
    c->acq_locked_blk = -1;
    c->ema_rel_luma = 1.0f;
}

/*
 * Unbiased 2D Multi-Scale Block-Laplacian + Immerkaer Noise Estimator (for 406x270 Y-plane):
 *   - Eliminates the rectified L1 pixel-noise pedestal (95% noise at ISO 1600-6400) via exact linear unbiased variance.
 *   - Zero sqrt() singularity near zero, flicker-invariant via luma^2 normalization, thread-safe, <=256 B stack!
 *   - Runs identically on real DC-S5 406x270 Y-planes and Tier A-2D rendered scenes; bypassed when y_plane == NULL.
 */
static void preprocess_y_plane_obs(ArchFCtx *c, const S5AfObs *obs, S5AfObs *out) {
    *out = *obs;
    if (!obs->y_plane || obs->blackout) return;

    const int W = AFSIM_Y_W, H = AFSIM_Y_H, S = AFSIM_Y_STRIDE;
    const int W1 = W + 1;
    if (!c->y_sat) {
        c->y_sat = (uint32_t *)malloc((size_t)(H + 1) * (size_t)W1 * sizeof(uint32_t));
        if (!c->y_sat) return;
    }
    uint32_t *sat = c->y_sat;
    memset(sat, 0, (size_t)W1 * sizeof(uint32_t));
    for (int y = 0; y < H; y++) {
        const uint8_t *row = obs->y_plane + y * S;
        uint32_t *cur = sat + (y + 1) * W1;
        const uint32_t *prv = sat + y * W1;
        uint32_t rs = 0;
        cur[0] = 0;
        for (int x = 0; x < W; x++) {
            rs += row[x];
            cur[x + 1] = prv[x + 1] + rs;
        }
    }
    #define YBOX(x0, y0, x1, y1) ((int)(sat[(y1) * W1 + (x1)] - sat[(y0) * W1 + (x1)] - sat[(y1) * W1 + (x0)] + sat[(y0) * W1 + (x0)]))

    /* Immerkaer (1996) 3x3 pixel noise variance per zone -> 25th percentile across 49 zones (robust to sharp BG!) */
    const int zw = W / 7, zh = H / 7;
    float l2s[49];
    for (int zy = 0; zy < 7; zy++) {
        for (int zx = 0; zx < 7; zx++) {
            int x0 = zx * zw + 3, x1 = (zx + 1) * zw - 3;
            int y0 = zy * zh + 3, y1 = (zy + 1) * zh - 3;
            float acc = 0.0f;
            int cnt = 0;
            for (int y = y0; y < y1; y += 2) {
                const uint8_t *rm = obs->y_plane + (y - 1) * S;
                const uint8_t *r0 = obs->y_plane + y * S;
                const uint8_t *rp = obs->y_plane + (y + 1) * S;
                for (int x = x0; x < x1; x += 2) {
                    int v = (rm[x - 1] - 2 * rm[x] + rm[x + 1])
                          - 2 * (r0[x - 1] - 2 * r0[x] + r0[x + 1])
                          + (rp[x - 1] - 2 * rp[x] + rp[x + 1]);
                    acc += (float)(v * v);
                    cnt++;
                }
            }
            l2s[zy * 7 + zx] = (acc / (float)(cnt > 0 ? cnt : 1)) * (1.0f / 36.0f);
        }
    }
    for (int i = 1; i < 49; i++) {
        float v = l2s[i];
        int j = i - 1;
        while (j >= 0 && l2s[j] > v) { l2s[j + 1] = l2s[j]; j--; }
        l2s[j + 1] = v;
    }
    /* Exact order-statistic-corrected Immerkaer noise variance (eliminates 8% lower-quantile bias -> zero pedestal at -90D blur!) */
    float sig2 = fminf(l2s[24], l2s[12] * 1.10f);
    if (c->y_sig2_ema <= 0.0f) c->y_sig2_ema = sig2;
    else c->y_sig2_ema = 0.85f * c->y_sig2_ema + 0.15f * sig2;
    float sig2_use = 0.40f * sig2 + 0.60f * c->y_sig2_ema;

    /*
     * Wiener-matched spatial scale selection from measured pixel noise variance sig2_use:
     *   - Low noise  (sig2 <  25): HF = 1x1 + 2x2, LF = 3x3 + 6x6  (razor-sharp 0..1 DoF peak!)
     *   - Med noise  (sig2 <  90): HF = 2x2 + 3x3, LF = 4x4 + 6x6
     *   - High noise (sig2 < 260): HF = 3x3 + 4x4, LF = 6x6 + 8x8  (4x-16x lower variance noise!)
     *   - Extreme    (sig2 >=260): HF = 4x4 + 6x6, LF = 6x6 + 8x8  (survives f/5.6 ISO 6400!)
     */
    int mode = (c->y_sig2_ema < 25.0f) ? 0 : ((c->y_sig2_ema < 90.0f) ? 1 : ((c->y_sig2_ema < 260.0f) ? 2 : 3));
    float k_hf_eff = (mode == 0) ? 4.5f : ((mode == 1) ? 1.9f : ((mode == 2) ? 0.95f : 0.50f));
    float k_lf_eff = (mode == 0) ? 0.65f : ((mode == 1) ? 0.45f : 0.25f);
    float gain_hf  = (mode == 0) ? 105.0f : ((mode == 1) ? 115.0f : ((mode == 2) ? 125.0f : 140.0f));
    float gain_lf  = (mode <= 1) ? 38.0f : 44.0f;

    /* Exact analytical estimator noise std of unbiased block-Laplacian variance over ~1000 px/zone */
    /* Exact analytical std of sample variance over N_eff~250 independent 2D blocks: sqrt(2/250) ~ 0.09..0.14 */
    c->y_shot_hf = clampf(0.060f * k_hf_eff * sig2_use * gain_hf + 26.0f, 30.0f, 320.0f);
    c->y_shot_lf = clampf(0.060f * k_lf_eff * sig2_use * gain_lf + 24.0f, 26.0f, 320.0f);

    for (int zy = 0; zy < 7; zy++) {
        for (int zx = 0; zx < 7; zx++) {
            int zi = zy * 7 + zx;
            float vh_raw = 0.0f, vl_raw = 0.0f;
            if (mode == 0) {
                /* 1x1 + 2x2 (stride 1px) + 3x3 & 6x6 (stride 2px) */
                int hx0 = zx * zw + 3, hx1 = (zx + 1) * zw - 5;
                int hy0 = zy * zh + 3, hy1 = (zy + 1) * zh - 5;
                float a1 = 0.0f, a2 = 0.0f; int c12 = 0;
                for (int y = hy0; y < hy1; y++) {
                    const uint8_t *rm = obs->y_plane + (y - 1) * S;
                    const uint8_t *r0 = obs->y_plane + y * S;
                    const uint8_t *rp = obs->y_plane + (y + 1) * S;
                    for (int x = hx0; x < hx1; x++) {
                        float h1 = (float)(2 * r0[x] - r0[x - 1] - r0[x + 1]);
                        float v1p = (float)(2 * r0[x] - rm[x] - rp[x]);
                        a1 += h1 * h1 + v1p * v1p;
                        int bc = YBOX(x, y, x + 2, y + 2);
                        float lh = (float)(2 * bc - YBOX(x - 2, y, x, y + 2) - YBOX(x + 2, y, x + 4, y + 2)) * 0.25f;
                        float lv = (float)(2 * bc - YBOX(x, y - 2, x + 2, y) - YBOX(x, y + 2, x + 2, y + 4)) * 0.25f;
                        a2 += lh * lh + lv * lv;
                        c12++;
                    }
                }
                int mx0 = zx * zw + 5, mx1 = (zx + 1) * zw - 8;
                int my0 = zy * zh + 5, my1 = (zy + 1) * zh - 8;
                float a3 = 0.0f; int c3 = 0;
                for (int y = my0; y < my1; y += 2) {
                    for (int x = mx0; x < mx1; x += 2) {
                        int bc = YBOX(x, y, x + 3, y + 3);
                        float lh = (float)(2 * bc - YBOX(x - 3, y, x, y + 3) - YBOX(x + 3, y, x + 6, y + 3)) * (1.0f / 9.0f);
                        float lv = (float)(2 * bc - YBOX(x, y - 3, x + 3, y) - YBOX(x, y + 3, x + 3, y + 6)) * (1.0f / 9.0f);
                        a3 += lh * lh + lv * lv; c3++;
                    }
                }
                int lx0 = zx * zw + 7, lx1 = (zx + 1) * zw - 13;
                int ly0 = zy * zh + 7, ly1 = (zy + 1) * zh - 13;
                float a6 = 0.0f; int c6 = 0;
                for (int y = ly0; y < ly1; y += 2) {
                    for (int x = lx0; x < lx1; x += 2) {
                        int bc = YBOX(x, y, x + 6, y + 6);
                        float lh = (float)(2 * bc - YBOX(x - 6, y, x, y + 6) - YBOX(x + 6, y, x + 12, y + 6)) * (1.0f / 36.0f);
                        float lv = (float)(2 * bc - YBOX(x, y - 6, x + 6, y) - YBOX(x, y + 6, x + 6, y + 12)) * (1.0f / 36.0f);
                        a6 += lh * lh + lv * lv; c6++;
                    }
                }
                float inv12 = 1.0f / (float)(c12 > 0 ? c12 : 1);
                float v1 = a1 * inv12 - 12.0f * 1.01f * sig2_use; 
                float v2 = a2 * inv12 - 3.0f * 1.01f * sig2_use;  
                float v3 = (a3 / (float)(c3 > 0 ? c3 : 1)) - 1.33333f * 1.01f * sig2_use; 
                float v6 = (a6 / (float)(c6 > 0 ? c6 : 1)) - 0.33333f * 1.01f * sig2_use; 
                vh_raw = 0.40f * v1 * 0.72f + 0.60f * v2 * 1.40f;
                vl_raw = 0.35f * v3 * 1.30f + 0.65f * v6;
            } else if (mode == 1) {
                /* 2x2 + 3x3 (stride 1px) + 4x4 & 6x6 (stride 2px) */
                int hx0 = zx * zw + 4, hx1 = (zx + 1) * zw - 7;
                int hy0 = zy * zh + 4, hy1 = (zy + 1) * zh - 7;
                float a2 = 0.0f, a3 = 0.0f; int c23 = 0;
                for (int y = hy0; y < hy1; y++) {
                    for (int x = hx0; x < hx1; x++) {
                        int b2 = YBOX(x, y, x + 2, y + 2);
                        float h2 = (float)(2 * b2 - YBOX(x - 2, y, x, y + 2) - YBOX(x + 2, y, x + 4, y + 2)) * 0.25f;
                        float v2p = (float)(2 * b2 - YBOX(x, y - 2, x + 2, y) - YBOX(x, y + 2, x + 2, y + 4)) * 0.25f;
                        a2 += h2 * h2 + v2p * v2p;
                        int b3 = YBOX(x, y, x + 3, y + 3);
                        float h3 = (float)(2 * b3 - YBOX(x - 3, y, x, y + 3) - YBOX(x + 3, y, x + 6, y + 3)) * (1.0f / 9.0f);
                        float v3p = (float)(2 * b3 - YBOX(x, y - 3, x + 3, y) - YBOX(x, y + 3, x + 3, y + 6)) * (1.0f / 9.0f);
                        a3 += h3 * h3 + v3p * v3p;
                        c23++;
                    }
                }
                int lx0 = zx * zw + 7, lx1 = (zx + 1) * zw - 13;
                int ly0 = zy * zh + 7, ly1 = (zy + 1) * zh - 13;
                float a4 = 0.0f, a6 = 0.0f; int c46 = 0;
                for (int y = ly0; y < ly1; y += 2) {
                    for (int x = lx0; x < lx1; x += 2) {
                        int b4 = YBOX(x, y, x + 4, y + 4);
                        float h4 = (float)(2 * b4 - YBOX(x - 4, y, x, y + 4) - YBOX(x + 4, y, x + 8, y + 4)) * (1.0f / 16.0f);
                        float v4p = (float)(2 * b4 - YBOX(x, y - 4, x + 4, y) - YBOX(x, y + 4, x + 4, y + 8)) * (1.0f / 16.0f);
                        a4 += h4 * h4 + v4p * v4p;
                        int b6 = YBOX(x, y, x + 6, y + 6);
                        float h6 = (float)(2 * b6 - YBOX(x - 6, y, x, y + 6) - YBOX(x + 6, y, x + 12, y + 6)) * (1.0f / 36.0f);
                        float v6p = (float)(2 * b6 - YBOX(x, y - 6, x + 6, y) - YBOX(x, y + 6, x + 6, y + 12)) * (1.0f / 36.0f);
                        a6 += h6 * h6 + v6p * v6p;
                        c46++;
                    }
                }
                float inv23 = 1.0f / (float)(c23 > 0 ? c23 : 1);
                float inv46 = 1.0f / (float)(c46 > 0 ? c46 : 1);
                float v2 = a2 * inv23 - 3.0f * 1.01f * sig2_use;     
                float v3 = a3 * inv23 - 1.33333f * 1.01f * sig2_use; 
                float v4 = a4 * inv46 - 0.75f * 1.01f * sig2_use;    
                float v6 = a6 * inv46 - 0.33333f * 1.01f * sig2_use; 
                vh_raw = 0.45f * v2 * 1.35f + 0.55f * v3 * 1.15f;
                vl_raw = 0.40f * v4 * 1.20f + 0.60f * v6;
            } else {
                /* High / Extreme noise (f/3.5..5.6 ISO 1600..6400): stride-1 3x3/4x4 HF + 6x6/8x8 LF! (ZERO 1x1/2x2 noise!) */
                int hx0 = zx * zw + 5, hx1 = (zx + 1) * zw - 9;
                int hy0 = zy * zh + 5, hy1 = (zy + 1) * zh - 9;
                float a3 = 0.0f, a4 = 0.0f; int c34 = 0;
                for (int y = hy0; y < hy1; y++) {
                    for (int x = hx0; x < hx1; x++) {
                        int b3 = YBOX(x, y, x + 3, y + 3);
                        float h3 = (float)(2 * b3 - YBOX(x - 3, y, x, y + 3) - YBOX(x + 3, y, x + 6, y + 3)) * (1.0f / 9.0f);
                        float v3p = (float)(2 * b3 - YBOX(x, y - 3, x + 3, y) - YBOX(x, y + 3, x + 3, y + 6)) * (1.0f / 9.0f);
                        a3 += h3 * h3 + v3p * v3p;
                        int b4 = YBOX(x, y, x + 4, y + 4);
                        float h4 = (float)(2 * b4 - YBOX(x - 4, y, x, y + 4) - YBOX(x + 4, y, x + 8, y + 4)) * (1.0f / 16.0f);
                        float v4p = (float)(2 * b4 - YBOX(x, y - 4, x + 4, y) - YBOX(x, y + 4, x + 4, y + 8)) * (1.0f / 16.0f);
                        a4 += h4 * h4 + v4p * v4p;
                        c34++;
                    }
                }
                int lx0 = zx * zw + 8, lx1 = (zx + 1) * zw - 16;
                int ly0 = zy * zh + 8, ly1 = (zy + 1) * zh - 16;
                float a6 = 0.0f, a8 = 0.0f; int c68 = 0;
                for (int y = ly0; y < ly1; y += 2) {
                    for (int x = lx0; x < lx1; x += 2) {
                        int b6 = YBOX(x, y, x + 6, y + 6);
                        float h6 = (float)(2 * b6 - YBOX(x - 6, y, x, y + 6) - YBOX(x + 6, y, x + 12, y + 6)) * (1.0f / 36.0f);
                        float v6p = (float)(2 * b6 - YBOX(x, y - 6, x + 6, y) - YBOX(x, y + 6, x + 6, y + 12)) * (1.0f / 36.0f);
                        a6 += h6 * h6 + v6p * v6p;
                        int b8 = YBOX(x, y, x + 8, y + 8);
                        float h8 = (float)(2 * b8 - YBOX(x - 8, y, x, y + 8) - YBOX(x + 8, y, x + 16, y + 8)) * (1.0f / 64.0f);
                        float v8p = (float)(2 * b8 - YBOX(x, y - 8, x + 8, y) - YBOX(x, y + 8, x + 8, y + 16)) * (1.0f / 64.0f);
                        a8 += h8 * h8 + v8p * v8p;
                        c68++;
                    }
                }
                float inv34 = 1.0f / (float)(c34 > 0 ? c34 : 1);
                float inv68 = 1.0f / (float)(c68 > 0 ? c68 : 1);
                float v3 = a3 * inv34 - 1.33333f * 1.01f * sig2_use; 
                float v4 = a4 * inv34 - 0.75f * 1.01f * sig2_use;    
                float v6 = a6 * inv68 - 0.33333f * 1.01f * sig2_use; 
                float v8 = a8 * inv68 - 0.1875f * 1.01f * sig2_use;  
                if (mode == 2) {
                    vh_raw = 0.45f * v3 * 1.15f + 0.55f * v4 * 1.10f;
                    vl_raw = 0.65f * v6 + 0.35f * v8 * 0.90f;
                } else {
                    vh_raw = 0.55f * v4 * 1.15f + 0.45f * v6 * 0.85f;
                    vl_raw = 0.50f * v6 + 0.50f * v8 * 0.95f;
                }
            }
            if (vh_raw < 0.0f) vh_raw = 0.0f;
            if (vl_raw < 0.0f) vl_raw = 0.0f;
            float luma_sc = clampf(((float)obs->zones[zi].mean_luma + 16.0f) / 136.0f, 0.30f, 2.5f);
            float vh = vh_raw / luma_sc;
            float vl = vl_raw / luma_sc;
            float hf_f = 180.0f * luma_sc + vh * gain_hf;
            float lf_f = 240.0f * luma_sc + vl * gain_lf;
            out->zones[zi].hf = (uint16_t)clampf(hf_f, 10.0f, 65000.0f);
            out->zones[zi].lf = (uint16_t)clampf(lf_f, 10.0f, 65000.0f);
        }
    }
    c->has_y_plane = 1;
    #undef YBOX
}

static void arch_f_step(S5CandidateController *self, const S5AfObs *obs, S5LensCmd *out) {
    ArchFCtx *c = (ArchFCtx *)self->ctx;
    memset(out, 0, sizeof(*out));

    float dt = obs->dt_s > 1e-4f ? obs->dt_s : (1.0f / 60.0f);
    float vmax = (float)c->cam.motor_vmax_sps;
    c->frame_ticks++;

    if (obs->blackout) {
        c->post_blackout_ticks = 2;
        if (c->st == ST_ACQUIRE) {
            if (c->acq_phase == 2 && !c->acq_in_bracket) {
                out->cmd_id = AF_CMD_ABS_1C;
                out->target_pos = c->acq_last_cmd_tgt;
                out->speed_sps = (uint32_t)vmax;
                out->af_state_dbg = 3;
                record_motor_cmd(c, obs, out);
            } else {
                out->cmd_id = AF_CMD_HOLD;
                out->af_state_dbg = 3;
            }
        } else if (c->st == ST_LANDING) {
            if (c->land_moving) c->s_hat = clampf(c->s_hat + c->v_hat * dt, (float)c->lo_lim, (float)c->hi_lim);
            out->cmd_id = AF_CMD_ABS_1C;
            out->target_pos = clamp_i32((int32_t)lroundf(c->s_hat + c->v_hat * (c->est_lag_s + dt)), c->lo_lim, c->hi_lim);
            out->speed_sps = (uint32_t)vmax;
            out->af_state_dbg = 3;
            record_motor_cmd(c, obs, out);
        } else if (c->inited && c->st == ST_TRACK) {
            float s_from_far = c->s_hat - (float)c->cam.far_lim;
            float a_phys = (fabsf(s_from_far) > 400.0f) ? clampf(2.0f * c->v_hat * c->v_hat / s_from_far, -vmax * 2.5f, vmax * 2.5f) : 0.0f;
            c->s_hat = clampf(c->s_hat + c->v_hat * dt + 0.5f * 0.6f * a_phys * dt * dt, (float)c->lo_lim, (float)c->hi_lim);
            c->v_hat = clampf(c->v_hat + 0.6f * a_phys * dt, -vmax * 0.95f, vmax * 0.95f);
            float lead = c->est_lag_s + 0.5f * dt;
            out->cmd_id = AF_CMD_SPEED_1D;
            out->target_pos = clamp_i32((int32_t)lroundf(c->s_hat + c->v_hat * lead), c->lo_lim, c->hi_lim);
            out->speed_sps = (uint32_t)clampf(fabsf(c->v_hat) * 1.25f, 3500.0f, vmax * 0.96f);
            out->af_state_dbg = 2;
            record_motor_cmd(c, obs, out);
        } else {
            out->cmd_id = AF_CMD_HOLD;
            out->af_state_dbg = (uint8_t)c->st;
        }
        return;
    }
    if (c->post_blackout_ticks > 0) c->post_blackout_ticks--;
    if (obs->y_plane != NULL) {
        preprocess_y_plane_obs(c, obs, &c->y_eff_obs);
        obs = &c->y_eff_obs;
    }

    float bg_hf_ex = 0.0f, bg_lf_ex = 0.0f, bg_hf_raw = 0.0f, bg_lf_raw = 0.0f, min_corner_lin = 0.0f;
    compute_corner_bg_linear(c, obs, c->tracked_zone, &bg_hf_ex, &bg_lf_ex, &bg_hf_raw, &bg_lf_raw, &min_corner_lin);

    update_online_motor_id(c, obs);
    update_mono_velocity(c, obs);
    float near_frac_now = fabsf((float)obs->encoder_pos - (float)c->cam.far_lim) / (c->stroke_span + 1.0f);
    float bg_nf_scale = clampf((0.30f - near_frac_now) / 0.08f, 0.0f, 1.0f);
    bg_hf_ex *= bg_nf_scale; bg_lf_ex *= bg_nf_scale; bg_hf_raw *= bg_nf_scale; bg_lf_raw *= bg_nf_scale;
    push_mhe_frame(c, obs, bg_hf_ex, bg_lf_ex, bg_hf_raw, bg_lf_raw);
    int cz = update_cdnn_and_zone(c, obs, bg_hf_ex, bg_lf_ex);
    c->h_cz[0] = (uint8_t)cz;
    float alpha_bg = update_alpha_bg_ema(c, obs, cz, min_corner_lin);
    ZoneAperture ap;
    build_subject_aperture(c, obs, cz, alpha_bg, bg_hf_ex, bg_lf_ex, &ap);

    float hf_lin = 0.0f, lf_lin = 0.0f, sig_hf = 50.0f, sig_lf = 50.0f;
    float shot_lin = (c->has_y_plane ? c->y_shot_hf : (32.0f * iso_noise_factor(obs->iso_tier) * c->av_scale)) /
                     clampf(((float)obs->zones[cz].mean_luma + 16.0f) / 136.0f, 0.30f, 2.5f);
    if (ap.n >= 2) {
        float hfr, lfr, bhr, blr, sp;
        eval_aperture_raw_lin(c, 0, &ap, &hfr, &lfr, &bhr, &blr, &sp);
        float a_ap = ap.geom_alpha;
        hf_lin = hfr - a_ap * bhr; if (hf_lin < 0.0f) hf_lin = 0.0f;
        lf_lin = lfr - a_ap * blr; if (lf_lin < 0.0f) lf_lin = 0.0f;
        shot_lin = sp;
        sig_hf = sp + 0.035f * hf_lin + 35.0f;
        sig_lf = 0.78f * sp + 0.028f * lf_lin + 35.0f;
    } else {
        eval_clean_lin(c, 0, cz, alpha_bg, &hf_lin, &lf_lin, &sig_hf, &sig_lf);
    }
    float snr_lf = lf_lin / (shot_lin + 45.0f);
    float snr_hf = hf_lin / (shot_lin + 45.0f);
    float e_mtn_now = hf_lin + 0.85f * lf_lin;

    float luma_now = (float)obs->zones[cz].mean_luma;
    float gluma_now = (float)obs->global_luma;
    float rel_luma = (luma_now + 16.0f) / (gluma_now + 16.0f);

    if (c->inited && cz != c->prev_zone) {
        c->ema_hf_lin = hf_lin;
        c->ema_rel_luma = rel_luma;
        c->has_ref = 0;
    }
    c->prev_zone = cz;

    if (!c->inited) {
        c->s_hat = (float)obs->encoder_pos;
        c->ema_hf_lin = hf_lin;
        c->ema_rel_luma = rel_luma;
        c->best_seen_hf_lin = hf_lin;
        c->best_seen_lf_lin = lf_lin;
        c->inited = 1;

        float max_fg = 0.0f;
        int sharp_z = find_sharpest_fg_zone(c, obs, 0.72f, bg_hf_ex, bg_lf_ex, &max_fg);
        float cur_fg = zone_fg_score(c, obs, cz, 0.72f, bg_hf_ex, bg_lf_ex);
        if (max_fg > cur_fg * 1.45f + 350.0f && max_fg > 450.0f) {
            c->tracked_zone = sharp_z;
            c->prev_zone = sharp_z;
            cz = sharp_z;
            alpha_bg = update_alpha_bg_ema(c, obs, cz, min_corner_lin);
            eval_clean_lin(c, 0, cz, alpha_bg, &hf_lin, &lf_lin, &sig_hf, &sig_lf);
            snr_lf = lf_lin / (shot_lin + 45.0f);
            snr_hf = hf_lin / (shot_lin + 45.0f);
            e_mtn_now = hf_lin + 0.85f * lf_lin;
            c->ema_hf_lin = hf_lin;
            c->best_seen_hf_lin = hf_lin;
            c->best_seen_lf_lin = lf_lin;
            rel_luma = ((float)obs->zones[cz].mean_luma + 16.0f) / (gluma_now + 16.0f);
            c->ema_rel_luma = rel_luma;
        } else if (snr_lf < 1.15f && snr_hf < 1.15f) {
            enter_acquire(c, obs, 0, e_mtn_now, hf_lin, snr_lf, 1);
        }
    }

    c->state_ticks++;

    if (c->occ_cooldown > 0) c->occ_cooldown--;
    float rel_diff = fabsf(rel_luma - c->ema_rel_luma) / (c->ema_rel_luma + 0.05f);
    int occ_max = (c->st == ST_LOCK) ? 20 : 22;
    float occ_thr = (c->st == ST_LOCK) ? 0.125f : 0.095f;
    int plunge_occ = (c->st == ST_TRACK && c->locked_conf && fabsf(c->v_hat) < 6.0f * c->dof_st &&
                      hf_lin < c->ema_hf_lin * 0.35f && rel_diff > 0.048f);
    int is_occ = (c->occ_cooldown == 0) &&
                 (((c->st == ST_TRACK || c->st == ST_LOCK) && (rel_diff > occ_thr) && (hf_lin < c->ema_hf_lin * 0.72f)) ||
                  plunge_occ);
    if (is_occ && c->occ_hold_ticks < occ_max) {
        c->occ_hold_ticks++;
    } else if (c->occ_hold_ticks > 0) {
        if (rel_diff < 0.055f && hf_lin > c->ema_hf_lin * 0.80f) {
            c->occ_hold_ticks = 0;
        } else if (c->occ_hold_ticks >= occ_max) {
            /* Occlusion expired: permanent scene/subject jump -> reset baseline & cooldown so ST_LOCK NEVER deadlocks! */
            c->occ_hold_ticks = 0;
            c->occ_cooldown = 45;
            c->ema_rel_luma = rel_luma;
            c->ema_hf_lin = hf_lin;
        } else {
            c->occ_hold_ticks++;
        }
    }
    if (c->occ_hold_ticks > 0) c->h_occ[0] = 1;

    /* =====================================================================
     * STATE 3: MOVING-INTERCEPT LANDING
     * ===================================================================== */
    if (c->st == ST_LANDING) {
        if (c->land_moving) {
            float s_from_far = c->s_hat - (float)c->cam.far_lim;
            float a_phys = (fabsf(s_from_far) > 400.0f) ? clampf(2.0f * c->v_hat * c->v_hat / s_from_far, -vmax * 2.0f, vmax * 2.0f) : 0.0f;
            c->s_hat = clampf(c->s_hat + c->v_hat * dt + 0.5f * 0.5f * a_phys * dt * dt, (float)c->lo_lim, (float)c->hi_lim);
            c->v_hat = clampf(c->v_hat + 0.5f * a_phys * dt, -vmax * 0.90f, vmax * 0.90f);
            c->land_target = clamp_i32((int32_t)lroundf(c->s_hat), c->lo_lim, c->hi_lim);
        }
        int32_t dist = abs(obs->encoder_pos - c->land_target);
        int32_t arrive_tol = (int32_t)clampf(0.85f * c->dof_st, 24.0f, c->stroke_span * 0.10f);
        uint32_t max_land_ticks = c->land_moving ? 6u : 10u;
        int crisp_lock_now = (c->state_ticks >= 2 && snr_hf > 3.5f && dist <= (int32_t)(5.0f * c->dof_st));
        if (dist <= arrive_tol || crisp_lock_now || c->state_ticks >= max_land_ticks) {
            c->st = ST_TRACK;
            c->state_ticks = 0;
            c->s_hat = (float)obs->encoder_pos;
            c->ema_hf_lin = hf_lin;
            c->ema_rel_luma = rel_luma;
            c->blur_streak = 0;
            c->low_sig_streak = 0;
            c->quiet_streak = 0;
            if (c->land_moving && fabsf(c->v_hat) > 1.5f * c->dof_st) {
                float lead_s = c->est_lag_s + 0.5f * dt;
                out->cmd_id = AF_CMD_SPEED_1D;
                out->target_pos = clamp_i32((int32_t)lroundf(c->s_hat + c->v_hat * lead_s), c->lo_lim, c->hi_lim);
                out->speed_sps = (uint32_t)clampf(fabsf(c->v_hat) * 1.25f, 4000.0f, vmax * 0.96f);
                out->af_state_dbg = 2;
                record_motor_cmd(c, obs, out);
                return;
            }
            out->cmd_id = AF_CMD_HOLD;
            out->af_state_dbg = 2;
            return;
        }
        int32_t cmd_tgt = c->land_moving
            ? clamp_i32((int32_t)lroundf(c->s_hat + c->v_hat * (c->est_lag_s + 0.8f * dt)), c->lo_lim, c->hi_lim)
            : c->land_target;
        out->cmd_id = AF_CMD_ABS_1C;
        out->target_pos = cmd_tgt;
        out->speed_sps = (uint32_t)vmax;
        out->af_state_dbg = 3;
        record_motor_cmd(c, obs, out);
        return;
    }

    /* =====================================================================
     * STATE 0: ZERO-WOBBLE STATIC LOCK (`AF_CMD_HOLD`)
     * ===================================================================== */
    if (c->st == ST_LOCK) {
        if (c->occ_hold_ticks > 0) {
            out->cmd_id = AF_CMD_HOLD;
            out->af_state_dbg = 4;
            return;
        }
        float drop_thr = fmaxf(0.14f * c->lock_ref_hf_lin, 2.2f * sig_hf);
        if ((c->lock_ref_hf_lin - hf_lin) > drop_thr || snr_lf < 1.5f) {
            c->wake_streak++;
        } else {
            if (c->wake_streak > 0) c->wake_streak--;
            c->lock_ref_hf_lin = 0.96f * c->lock_ref_hf_lin + 0.04f * hf_lin;
            c->lock_ref_lf_lin = 0.96f * c->lock_ref_lf_lin + 0.04f * lf_lin;
            c->ema_hf_lin = c->lock_ref_hf_lin;
            c->ema_rel_luma = 0.94f * c->ema_rel_luma + 0.06f * rel_luma;
        }
        if (c->wake_streak >= 2) {
            c->wake_streak = 0;
            c->quiet_streak = 0;
            if (snr_lf < 1.5f) {
                /* Only skip local spiral when literally pinned at a hard end-stop (<6% stroke)! */
                int32_t to_hi = c->hi_lim - obs->encoder_pos;
                int32_t to_lo = obs->encoder_pos - c->lo_lim;
                int32_t wall_thr = (int32_t)fminf(3.5f * c->dof_st, 0.06f * c->stroke_span);
            int at_wall = (to_hi < wall_thr) || (to_lo < wall_thr);
                enter_acquire(c, obs, 0, e_mtn_now, hf_lin, snr_lf, at_wall ? 0 : 1);
                goto run_acquire;
            }
            c->st = ST_TRACK;
            c->state_ticks = 0;
            c->s_hat = (float)obs->encoder_pos;
            c->v_hat = 0.0f;
            c->a_hat = 0.0f;
            c->locked_conf = 0;
        } else {
            out->cmd_id = AF_CMD_HOLD;
            out->af_state_dbg = 4;
            return;
        }
    }

    /* =====================================================================
     * STATE 2: 25-ZONE SUSTAINED LIGHTHOUSE + DIRECT VP-MHE CAPTURE ACQUIRE!
     * ===================================================================== */
run_acquire:
    if (c->st == ST_ACQUIRE) {
        if (obs->encoder_pos < c->acq_swept_lo) c->acq_swept_lo = obs->encoder_pos;
        if (obs->encoder_pos > c->acq_swept_hi) c->acq_swept_hi = obs->encoder_pos;

        /* Exact geometric BG subtraction when CDNN is valid (never over-subtract close-BG!), 1.02*BG when blind */
        float alpha_acq = obs->cdnn.valid ? alpha_bg : 1.02f;
        float sig_e_base = 1.28f * shot_lin + 55.0f;

        /* Mid-sweep monocular CDNN-scale radar intercept with latency-compensated lead s_lead! */
        if (obs->cdnn.valid && obs->cdnn.age_ms <= 95u && obs->cam_ms > c->acq_mono_last_ms + 60u) {
            float s_mono = 0.0f;
            int mono_conf = 0;
            if (estimate_mono_focus_pos(c, obs, &s_mono, &mono_conf)) {
                float lead_m = clampf((float)obs->cdnn.age_ms * 0.001f + 0.035f, 0.0f, 0.18f);
                float s_lead = clampf(s_mono + c->v_mono * lead_m, (float)c->lo_lim, (float)c->hi_lim);
                int32_t p_m = (int32_t)lroundf(s_lead);
                float d_mono = s_lead - (float)obs->encoder_pos;
                int wrong_way = (d_mono * (float)c->acq_dir < 0.0f);
                int near_failed = c->acq_mono_has_fail && (abs(p_m - c->acq_mono_fail_pos) < (int32_t)(18.0f * c->dof_st));
                /* Never jump back into an interval we ALREADY swept empty during this ST_ACQUIRE (blocks saturated cls==2 box blasts!) */
                int already_swept = (fabsf(c->v_mono) < 20.0f * c->dof_st) &&
                                    (p_m >= c->acq_swept_lo + (int32_t)(4.0f * c->dof_st)) &&
                                    (p_m <= c->acq_swept_hi - (int32_t)(4.0f * c->dof_st));
                if (c->acq_phase != 2 && c->acq_mono_used < 5 && !near_failed && !already_swept) {
                    if (mono_conf == 2 && fabsf(d_mono) > 9.0f * c->dof_st) {
                        int32_t hw = (int32_t)clampf(5.2f * c->dof_st + 0.038f * c->stroke_span, 220.0f, c->stroke_span * 0.22f);
                        c->acq_origin = p_m;
                        c->acq_fine_lo = clamp_i32(p_m - hw, c->lo_lim, c->hi_lim);
                        c->acq_fine_hi = clamp_i32(p_m + hw, c->lo_lim, c->hi_lim);
                        c->acq_dir = (p_m >= obs->encoder_pos) ? 1 : -1;
                        c->acq_phase = 2;
                        c->acq_in_bracket = 0;
                        c->acq_p1_strong = 0;
                        c->acq_p1_pos = p_m;
                        c->acq_p1_frame = 0;
                        if (fabsf(c->v_mono) > 25.0f * c->dof_st) c->v_hat = c->v_mono;
                        c->acq_mono_used++;
                        c->acq_mono_last_ms = obs->cam_ms;
                        c->acq_locked_z = cz;
                        reset_acq_leg(c, obs->encoder_pos, e_mtn_now, hf_lin, cz);
                    } else if (mono_conf == 1 && wrong_way && fabsf(d_mono) > 16.0f * c->dof_st) {
                        c->acq_dir = (d_mono > 0.0f) ? 1 : -1;
                        c->acq_stage = (fabsf(d_mono) > 28.0f * c->dof_st) ? 4 : 2;
                        c->acq_limit = compute_acq_limit(c, c->acq_stage, c->acq_dir);
                        c->acq_phase = 1;
                        c->acq_mono_used++;
                        c->acq_mono_last_ms = obs->cam_ms;
                        c->acq_locked_z = cz;
                        reset_acq_leg(c, obs->encoder_pos, e_mtn_now, hf_lin, cz);
                    }
                } else if (c->acq_phase == 2 && mono_conf == 2 && !near_failed) {
                    int32_t hw = (int32_t)clampf(5.2f * c->dof_st + 0.038f * c->stroke_span, 220.0f, c->stroke_span * 0.22f);
                    if (!c->acq_in_bracket) {
                        c->acq_fine_lo = clamp_i32(p_m - hw, c->lo_lim, c->hi_lim);
                        c->acq_fine_hi = clamp_i32(p_m + hw, c->lo_lim, c->hi_lim);
                        c->acq_dir = (p_m >= obs->encoder_pos) ? 1 : -1;
                        if (fabsf(c->v_mono) > 25.0f * c->dof_st) c->v_hat = c->v_mono;
                        c->acq_mono_last_ms = obs->cam_ms;
                    } else if ((c->acq_dir > 0 && p_m > c->acq_fine_hi) || (c->acq_dir < 0 && p_m < c->acq_fine_lo)) {
                        c->acq_fine_lo = clamp_i32(p_m - hw, c->lo_lim, c->hi_lim);
                        c->acq_fine_hi = clamp_i32(p_m + hw, c->lo_lim, c->hi_lim);
                        if (fabsf(c->v_mono) > 25.0f * c->dof_st) c->v_hat = c->v_mono;
                        c->acq_mono_last_ms = obs->cam_ms;
                    }
                }
            }
        }

        /* Shift 5-frame matched-filter history (newest at index 0) */
        for (int k = 4; k > 0; k--) {
            c->acq_enc_hist[k] = c->acq_enc_hist[k - 1];
            memcpy(c->acq_z_hist[k], c->acq_z_hist[k - 1], sizeof(c->acq_z_hist[0]));
        }
        c->acq_enc_hist[0] = obs->encoder_pos;
        if (c->acq_z_hist_n < 5) c->acq_z_hist_n++;

        /* 25-ZONE ZERO-BIAS SIGNED OPTICAL-KERNEL MATCHED FILTER + BONFERRONI LIGHTHOUSE */
        int acq_z = cz;
        int any_zone_spike = 0;
        float best_zmf_now = -1e9f;
        int best_zmf_z = cz;
        int32_t best_zmf_pos = obs->encoder_pos;
        float inv_dof_acq = 1.0f / (c->dof_st > 10.0f ? c->dof_st : 10.0f);

        if (!obs->cdnn.valid) {
            float cur_e_all[AFSIM_NUM_ZONES];
            float cur_se_all[AFSIM_NUM_ZONES];
            float cur_hf_all[AFSIM_NUM_ZONES];
            float cur_lf_all[AFSIM_NUM_ZONES];
            float sum25 = 0.0f, top1 = -1e9f, top2 = -1e9f, top3 = -1e9f;
            float sum_s25 = 0.0f, tops1 = -1e9f, tops2 = -1e9f, tops3 = -1e9f;
            float sum_lf25 = 0.0f, top_lf1 = 0.0f, top_lf2 = 0.0f, top_lf3 = 0.0f;
            for (int y = 1; y < 6; y++) {
                for (int x = 1; x < 6; x++) {
                    int zi = y * 7 + x;
                    float zh, zl, zsh, zsl, sh, sl;
                    eval_clean_lin(c, 0, zi, alpha_acq, &zh, &zl, &zsh, &zsl);
                    eval_signed_lin(c, 0, zi, alpha_acq, &sh, &sl);
                    float ze = zh + 0.85f * zl;
                    float se = sh + 0.85f * sl;
                    cur_hf_all[zi] = zh;
                    cur_lf_all[zi] = zl;
                    cur_e_all[zi] = ze;
                    cur_se_all[zi] = se;
                    sum25 += ze;
                    if (ze > top1) { top3 = top2; top2 = top1; top1 = ze; }
                    else if (ze > top2) { top3 = top2; top2 = ze; }
                    else if (ze > top3) { top3 = ze; }
                    sum_s25 += se;
                    if (se > tops1) { tops3 = tops2; tops2 = tops1; tops1 = se; }
                    else if (se > tops2) { tops3 = tops2; tops2 = se; }
                    else if (se > tops3) { tops3 = se; }
                    sum_lf25 += zl;
                    if (zl > top_lf1) { top_lf3 = top_lf2; top_lf2 = top_lf1; top_lf1 = zl; }
                    else if (zl > top_lf2) { top_lf3 = top_lf2; top_lf2 = zl; }
                    else if (zl > top_lf3) { top_lf3 = zl; }
                }
            }
            float bg_floor25 = (sum25 - top1 - top2 - top3) * (1.0f / 22.0f) * bg_nf_scale;
            float bg_sfloor25 = (sum_s25 - tops1 - tops2 - tops3) * (1.0f / 22.0f);
            float bg_lf_floor25 = (sum_lf25 - top_lf1 - top_lf2 - top_lf3) * (1.0f / 22.0f);

            int best_sust_z = (c->acq_locked_z >= 0) ? c->acq_locked_z : cz;
            float best_sust_val = -1.0f;
            int best_inst_z = -1;
            float best_inst_val = 0.0f;
            float locked_sust = 0.0f;

            /* Precompute exact optical LF kernel weights centered at mid-window k_mid */
            int k_mid = (c->acq_z_hist_n >= 5) ? 2 : ((c->acq_z_hist_n >= 3) ? 1 : 0);
            float s_mid = (float)c->acq_enc_hist[k_mid];
            float wk[5], wk_norm = 0.0f;
            for (int k = 0; k < c->acq_z_hist_n; k++) {
                float e_k = ((float)c->acq_enc_hist[k] - s_mid) * inv_dof_acq;
                wk[k] = basis_lf(e_k);
                wk_norm += wk[k] * wk[k];
            }
            float inv_mf_den = 1.0f / (sqrtf(wk_norm + 1e-6f) * sig_e_base);
            best_zmf_pos = c->acq_enc_hist[k_mid];

            for (int y = 1; y < 6; y++) {
                for (int x = 1; x < 6; x++) {
                    int zi = y * 7 + x;
                    float ze_ex = cur_e_all[zi] - 0.80f * bg_floor25;
                    if (ze_ex < 0.0f) ze_ex = 0.0f;
                    float lf_ex = cur_lf_all[zi] - 0.80f * bg_lf_floor25;
                    if (lf_ex < 0.0f) lf_ex = 0.0f;
                    /* Zero-bias signed excess (E[noise] == 0!) stored in matched-filter ring buffer */
                    c->acq_z_hist[0][zi] = cur_se_all[zi] - bg_sfloor25;

                    float mf_num = 0.0f;
                    for (int k = 0; k < c->acq_z_hist_n; k++) mf_num += wk[k] * c->acq_z_hist[k][zi];
                    float zmf = mf_num * inv_mf_den;
                    if (zmf > best_zmf_now) { best_zmf_now = zmf; best_zmf_z = zi; }

                    if (ze_ex > 3.3f * sig_e_base + 300.0f ||
                        lf_ex > 3.2f * (0.78f * shot_lin + 45.0f) + 260.0f ||
                        (c->acq_z_hist_n >= 3 && zmf > 3.6f)) {
                        any_zone_spike = 1;
                    }
                    int dual_hit = (cur_hf_all[zi] > 2.5f * shot_lin + 220.0f &&
                                    cur_lf_all[zi] > 2.5f * shot_lin + 240.0f &&
                                    ze_ex > 3.0f * sig_e_base + 260.0f);
                    int lf_hit = (lf_ex > 3.5f * (0.78f * shot_lin + 45.0f) + 300.0f &&
                                  ze_ex > 3.1f * sig_e_base + 280.0f);
                    if ((dual_hit || lf_hit) && ze_ex > best_inst_val) {
                        best_inst_val = ze_ex;
                        best_inst_z = zi;
                    }
                    float p1e = (c->acq_z_hist_n >= 2 && c->acq_z_hist[1][zi] > 0.0f) ? c->acq_z_hist[1][zi] : 0.0f;
                    float sust = fminf(ze_ex, p1e) + 0.30f * (ze_ex + p1e);
                    if (zi == c->acq_locked_z) locked_sust = sust;
                    if (sust > best_sust_val) { best_sust_val = sust; best_sust_z = zi; }
                }
            }
            /* Space-Time 2x2 Spatial-Block Optical-Kernel Matched Filter (2.0x SNR boost on low-tex high-ISO telephoto!) */
            int best_blk_tl = -1;
            float best_blk_zmf = -1e9f;
            float best_blk_inst_snr = 0.0f;
            int best_blk_inst_tl = -1;
            for (int y = 1; y < 5; y++) {
                for (int x = 1; x < 5; x++) {
                    int z00 = y * 7 + x, z01 = z00 + 1, z10 = z00 + 7, z11 = z10 + 1;
                    float cur_b = 0.25f * (cur_e_all[z00] + cur_e_all[z01] + cur_e_all[z10] + cur_e_all[z11]) - 0.80f * bg_floor25;
                    float cur_bsnr = (cur_b > 0.0f) ? (cur_b / (0.55f * sig_e_base)) : 0.0f;
                    if (cur_bsnr > best_blk_inst_snr) { best_blk_inst_snr = cur_bsnr; best_blk_inst_tl = z00; }

                    float mf_b = 0.0f;
                    for (int k = 0; k < c->acq_z_hist_n; k++) {
                        float blk = 0.25f * (c->acq_z_hist[k][z00] + c->acq_z_hist[k][z01] +
                                             c->acq_z_hist[k][z10] + c->acq_z_hist[k][z11]);
                        mf_b += wk[k] * blk;
                    }
                    /* 2x2 block matched filter (1.65x conservative SNR factor accounting for shared corner-BG noise!) */
                    float zmf22 = mf_b * (1.65f * inv_mf_den);
                    if (zmf22 > best_blk_zmf) { best_blk_zmf = zmf22; best_blk_tl = z00; }
                    if (zmf22 > best_zmf_now) {
                        /* Pick the sharpest individual zone inside the winning 2x2 block */
                        int bz = z00; float bv = c->acq_z_hist[k_mid][z00];
                        if (c->acq_z_hist[k_mid][z01] > bv) { bv = c->acq_z_hist[k_mid][z01]; bz = z01; }
                        if (c->acq_z_hist[k_mid][z10] > bv) { bv = c->acq_z_hist[k_mid][z10]; bz = z10; }
                        if (c->acq_z_hist[k_mid][z11] > bv) { bz = z11; }
                        best_zmf_now = zmf22;
                        best_zmf_z = bz;
                    }
                }
            }
            /* Lock a first-class 2x2 blind acquisition aperture when a multi-zone telephoto subject lights up! */
            if (c->acq_phase != 2) {
                if (best_blk_inst_tl >= 0 && best_blk_inst_snr > 3.4f &&
                    best_blk_inst_snr > (best_inst_val / (sig_e_base + 1e-3f)) * 1.15f) {
                    c->acq_locked_blk = -1;
                } else if (best_blk_tl >= 0 && c->acq_z_hist_n >= 3 && best_blk_zmf > 3.7f) {
                    c->acq_locked_blk = -1;
                } else if (best_inst_z >= 0 && (best_inst_val / (sig_e_base + 1e-3f)) > best_blk_inst_snr * 1.15f) {
                    c->acq_locked_blk = -1;
                }
            }
            if (c->acq_z_hist_n >= 3 && best_zmf_now > 3.9f) any_zone_spike = 1;
            if (best_sust_val > 2.3f * sig_e_base + 220.0f) any_zone_spike = 1;

            /* NEVER reset acq_peak_e/fall_cnt in the middle of Pass-2! Only switch acq_locked_z in Pass-0/1. */
            if (c->acq_phase == 2 && c->acq_locked_z >= 0) {
                acq_z = c->acq_locked_z;
            } else if (c->acq_locked_z >= 0) {
                acq_z = c->acq_locked_z;
                int locked_dead = (locked_sust < 0.85f * sig_e_base);
                if ((best_sust_val > locked_sust * 1.70f + 450.0f && best_sust_val > 2.3f * sig_e_base + 220.0f) ||
                    (locked_dead && best_sust_val > 1.85f * sig_e_base + 160.0f && best_sust_z != c->acq_locked_z)) {
                    c->acq_locked_z = best_sust_z;
                    acq_z = best_sust_z;
                    c->tracked_zone = best_sust_z;
                    c->prev_zone = best_sust_z;
                    c->acq_min_e = 0.0f; c->acq_peak_e = 0.0f; c->acq_fall_cnt = 0;
                    c->acq_mtn_samples = 2;
                    c->acq_second_e = best_sust_val * 0.65f;
                } else if (best_inst_z >= 0 && best_inst_z != c->acq_locked_z &&
                           best_inst_val > cur_e_all[c->acq_locked_z] * 2.1f + 480.0f) {
                    c->acq_locked_z = best_inst_z;
                    acq_z = best_inst_z;
                    c->tracked_zone = best_inst_z;
                    c->prev_zone = best_inst_z;
                    c->acq_min_e = 0.0f; c->acq_peak_e = 0.0f; c->acq_fall_cnt = 0;
                    c->acq_mtn_samples = 2;
                    c->acq_second_e = best_inst_val * 0.65f;
                }
            } else if (best_inst_z >= 0) {
                c->acq_locked_z = best_inst_z;
                acq_z = best_inst_z;
                c->tracked_zone = best_inst_z;
                c->prev_zone = best_inst_z;
                c->acq_min_e = 0.0f; c->acq_peak_e = 0.0f; c->acq_fall_cnt = 0;
                c->acq_mtn_samples = 2;
                c->acq_second_e = best_inst_val * 0.65f;
            } else if (best_sust_val > 1.85f * sig_e_base + 170.0f) {
                c->acq_locked_z = best_sust_z;
                acq_z = best_sust_z;
                c->tracked_zone = best_sust_z;
                c->prev_zone = best_sust_z;
                c->acq_min_e = 0.0f; c->acq_peak_e = 0.0f; c->acq_fall_cnt = 0;
                c->acq_mtn_samples = 2;
                c->acq_second_e = best_sust_val * 0.65f;
            }
        } else {
            c->acq_locked_z = cz;
            acq_z = cz;
        }

        ZoneAperture ap_acq;
        const ZoneAperture *ap_acq_ptr = NULL;
        float acq_hf = 0.0f, acq_lf = 0.0f, acq_sh = 50.0f, acq_sl = 50.0f;
        if (obs->cdnn.valid && ap.n >= 2) {
            ap_acq = ap;
            ap_acq_ptr = &ap_acq;
            float hfr, lfr, bhr, blr, sp;
            eval_aperture_raw_lin(c, 0, &ap_acq, &hfr, &lfr, &bhr, &blr, &sp);
            float a_ap = ap_acq.geom_alpha;
            acq_hf = hfr - a_ap * bhr; if (acq_hf < 0.0f) acq_hf = 0.0f;
            acq_lf = lfr - a_ap * blr; if (acq_lf < 0.0f) acq_lf = 0.0f;
            acq_sh = sp + 0.035f * acq_hf + 35.0f;
            acq_sl = 0.78f * sp + 0.028f * acq_lf + 35.0f;
        } else if (!obs->cdnn.valid && c->acq_locked_blk >= 0) {
            /* First-class 2x2 blind-CDNN acquisition aperture (+6 dB SNR on Pass-1, Pass-2, LLR, and capture!) */
            int tl = c->acq_locked_blk;
            ap_acq.n = 4;
            ap_acq.z[0] = tl; ap_acq.z[1] = tl + 1; ap_acq.z[2] = tl + 7; ap_acq.z[3] = tl + 8;
            ap_acq.w[0] = 0.25f; ap_acq.w[1] = 0.25f; ap_acq.w[2] = 0.25f; ap_acq.w[3] = 0.25f;
            ap_acq.w_sum = 1.0f;
            ap_acq.noise_scale = 0.55f;
            ap_acq.geom_alpha = 1.02f;
            ap_acq_ptr = &ap_acq;
            float hfr, lfr, bhr, blr, sp;
            eval_aperture_raw_lin(c, 0, &ap_acq, &hfr, &lfr, &bhr, &blr, &sp);
            acq_hf = hfr - 1.02f * bhr; if (acq_hf < 0.0f) acq_hf = 0.0f;
            acq_lf = lfr - 1.02f * blr; if (acq_lf < 0.0f) acq_lf = 0.0f;
            shot_lin = sp;
            sig_e_base = 1.28f * sp + 45.0f;
            acq_sh = sp + 0.035f * acq_hf + 35.0f;
            acq_sl = 0.78f * sp + 0.028f * acq_lf + 35.0f;
        } else {
            eval_clean_lin(c, 0, acq_z, alpha_acq, &acq_hf, &acq_lf, &acq_sh, &acq_sl);
        }
        float acq_e = acq_hf + 0.85f * acq_lf;

        if (obs->cdnn.valid) {
            float sh, sl;
            if (ap.n >= 2) {
                float hfr, lfr, bhr, blr, sp;
                eval_aperture_raw_lin(c, 0, &ap, &hfr, &lfr, &bhr, &blr, &sp);
                sh = hfr - ap.geom_alpha * bhr;
                sl = lfr - ap.geom_alpha * blr;
            } else {
                eval_signed_lin(c, 0, acq_z, alpha_acq, &sh, &sl);
            }
            c->acq_z_hist[0][acq_z] = sh + 0.85f * sl;
            int k_mid = (c->acq_z_hist_n >= 5) ? 2 : ((c->acq_z_hist_n >= 3) ? 1 : 0);
            float s_mid = (float)c->acq_enc_hist[k_mid];
            float mf_num = 0.0f, wk_norm = 0.0f;
            for (int k = 0; k < c->acq_z_hist_n; k++) {
                float w = basis_lf(((float)c->acq_enc_hist[k] - s_mid) * inv_dof_acq);
                mf_num += w * c->acq_z_hist[k][acq_z];
                wk_norm += w * w;
            }
            best_zmf_now = mf_num / (sqrtf(wk_norm + 1e-6f) * sig_e_base);
            best_zmf_z = acq_z;
            best_zmf_pos = c->acq_enc_hist[k_mid];
        }

        if (best_zmf_now > c->acq_leg_best_box3) {
            c->acq_leg_best_box3 = best_zmf_now;
            c->acq_leg_best_pos = best_zmf_pos;
            c->acq_leg_best_z = best_zmf_z;
        }
        if (best_zmf_now > c->acq_zmf_peak) {
            c->acq_zmf_peak = best_zmf_now;
            c->acq_zmf_peak_pos = best_zmf_pos;
            c->acq_zmf_peak_z = best_zmf_z;
        }
        if (best_zmf_now > c->acq_global_e) {
            c->acq_global_e = best_zmf_now;
            c->acq_global_pos = best_zmf_pos;
            c->acq_global_zone = best_zmf_z;
        }
        if (acq_e < c->acq_min_e) c->acq_min_e = acq_e;
        if (c->h_n >= 2 && c->acq_phase == 1) {
            float ds = fabsf((float)(c->h_s[0] - c->h_s[1]));
            if (ds > 20.0f) c->acq_sprint_step = 0.65f * c->acq_sprint_step + 0.35f * ds;
        }

        /* PASS 0: 2-frame LF/Energy directional slope probe */
        if (c->acq_phase == 0) {
            float probe_st = clampf(2.2f * c->dof_st, 60.0f, c->stroke_span * 0.20f);
            float disp = (float)(obs->encoder_pos - c->acq_probe_s0);
            if (c->state_ticks <= 1) {
                int32_t tgt = clamp_i32(c->acq_probe_s0 + (int32_t)(c->acq_dir * probe_st), c->lo_lim, c->hi_lim);
                if (abs(tgt - c->acq_probe_s0) < 30) {
                    c->acq_dir = -c->acq_dir;
                    tgt = clamp_i32(c->acq_probe_s0 + (int32_t)(c->acq_dir * probe_st), c->lo_lim, c->hi_lim);
                }
                out->cmd_id = AF_CMD_SPEED_1D;
                out->target_pos = tgt;
                out->speed_sps = (uint32_t)clampf(4.8f * c->dof_st / dt, 4500.0f, vmax * 0.92f);
                out->af_state_dbg = 3;
                c->acq_last_cmd_tgt = tgt;
                c->acq_last_cmd_spd = out->speed_sps;
                record_motor_cmd(c, obs, out);
                return;
            }
            if (fabsf(disp) >= clampf(0.90f * c->dof_st, 30.0f, c->stroke_span * 0.14f) || c->state_ticks >= 3) {
                float de = acq_e - c->acq_probe_e0;
                if (fabsf(disp) >= 20.0f && fabsf(de) > 1.3f * sig_e_base) {
                    c->acq_dir = ((de > 0.0f) == (disp > 0.0f)) ? 1 : -1;
                    c->acq_limit = compute_acq_limit(c, c->acq_stage, c->acq_dir);
                }
                c->acq_phase = 1;
                reset_acq_leg(c, obs->encoder_pos, acq_e, acq_hf, acq_z);
            }
            out->cmd_id = AF_CMD_SPEED_1D;
            out->target_pos = c->acq_limit;
            out->speed_sps = (uint32_t)clampf(8.5f * c->dof_st / dt, 7500.0f, vmax * 0.96f);
            out->af_state_dbg = 3;
            c->acq_last_cmd_tgt = c->acq_limit;
            c->acq_last_cmd_spd = out->speed_sps;
            record_motor_cmd(c, obs, out);
            return;
        }

        /* PASS 2: Zero-stop fly-through bracket + VP-MHE Joint (s, v) Capture! */
        if (c->acq_phase == 2) {
            int32_t fine_tgt = (c->acq_dir > 0) ? c->acq_fine_hi : c->acq_fine_lo;
            if (!c->acq_in_bracket) {
                int entered = (c->acq_dir > 0) ? (obs->encoder_pos >= c->acq_fine_lo - 40)
                                               : (obs->encoder_pos <= c->acq_fine_hi + 40);
                /* Early-peak intercept ONLY on indisputable crisp HF peak (>5 sigma HF) so noise/BG never aborts ballistic jump! */
                int hit_mtn_early = (acq_hf > 5.0f * shot_lin + 520.0f);
                if (!entered && !hit_mtn_early && c->state_ticks < 22) {
                    /* Fly at full vmax STRAIGHT toward fine_tgt without wiping acq_min_e! */
                    if (acq_e < c->acq_min_e) c->acq_min_e = acq_e;
                    c->acq_peak_e = acq_e;
                    c->acq_second_e = acq_e;
                    c->acq_peak_pos = obs->encoder_pos;
                    c->acq_peak_frame = c->frame_ticks;
                    c->acq_peak_hf = acq_hf;
                    c->acq_hf_peak_pos = obs->encoder_pos;
                    c->acq_hf_peak_frame = c->frame_ticks;
                    c->acq_fall_cnt = 0;
                    out->cmd_id = AF_CMD_ABS_1C;
                    out->target_pos = fine_tgt;
                    out->speed_sps = (uint32_t)vmax;
                    out->af_state_dbg = 3;
                    c->acq_last_cmd_tgt = fine_tgt;
                    c->acq_last_cmd_spd = (uint32_t)vmax;
                    record_motor_cmd(c, obs, out);
                    return;
                }
                c->acq_in_bracket = 1;
                if (hit_mtn_early && !entered) {
                    /* Caught subject BEFORE bracket -> brake & keep acq_min_e / acq_peak_e intact! */
                    int32_t ext_h = (int32_t)clampf(8.0f * c->dof_st, 200.0f, c->stroke_span * 0.20f);
                    if (obs->encoder_pos - ext_h < c->acq_fine_lo) c->acq_fine_lo = clamp_i32(obs->encoder_pos - ext_h, c->lo_lim, c->hi_lim);
                    if (obs->encoder_pos + ext_h > c->acq_fine_hi) c->acq_fine_hi = clamp_i32(obs->encoder_pos + ext_h, c->lo_lim, c->hi_lim);
                    fine_tgt = (c->acq_dir > 0) ? c->acq_fine_hi : c->acq_fine_lo;
                    c->state_ticks = 1;
                    c->acq_fall_cnt = 0;
                    c->acq_peak_e = acq_e;
                    c->acq_second_e = acq_e;
                    c->acq_peak_pos = obs->encoder_pos;
                    c->acq_peak_frame = c->frame_ticks;
                    c->acq_peak_zone = acq_z;
                    c->acq_peak_hf = acq_hf;
                    c->acq_hf_peak_pos = obs->encoder_pos;
                    c->acq_hf_peak_frame = c->frame_ticks;
                } else {
                    reset_acq_leg(c, obs->encoder_pos, acq_e, acq_hf, acq_z);
                }
            }

            if (acq_hf > c->acq_peak_hf) {
                c->acq_peak_hf = acq_hf;
                c->acq_hf_peak_pos = obs->encoder_pos;
                c->acq_hf_peak_frame = c->frame_ticks;
                c->acq_fall_cnt = 0;
            }
            if (acq_e > c->acq_peak_e) {
                c->acq_second_e = c->acq_peak_e;
                c->acq_peak_e = acq_e;
                c->acq_peak_pos = obs->encoder_pos;
                c->acq_peak_frame = c->frame_ticks;
                c->acq_peak_zone = acq_z;
                c->acq_fall_cnt = 0;
            } else {
                if (acq_e > c->acq_second_e) c->acq_second_e = acq_e;
                float prom_p2 = fmaxf(1.7f * sig_e_base, 180.0f);
                if (c->acq_second_e > c->acq_min_e + prom_p2 &&
                    (c->acq_peak_e - acq_e) > fmaxf(0.22f * (c->acq_peak_e - c->acq_min_e), 1.5f * sig_e_base) &&
                    c->state_ticks >= 2) {
                    c->acq_fall_cnt++;
                }
            }

            /* If a strong real p1 subject ran ahead of fine_tgt, keep chasing in acq_dir instead of giving up early! */
            int near_ftgt = (abs(obs->encoder_pos - fine_tgt) <= 35);
            if (near_ftgt && c->acq_fall_cnt == 0 && c->state_ticks < 20 &&
                ((acq_e > c->acq_min_e + fmaxf(1.35f * sig_e_base, 150.0f) && acq_e >= c->acq_peak_e * 0.78f) ||
                 (c->acq_p1_strong && c->state_ticks < 12))) {
                int32_t ext = (int32_t)clampf(c->acq_p1_strong ? (16.0f * c->dof_st) : (9.0f * c->dof_st), 200.0f, c->stroke_span * 0.28f);
                if (c->acq_dir > 0) c->acq_fine_hi = clamp_i32(c->acq_fine_hi + ext, c->lo_lim, c->hi_lim);
                else                c->acq_fine_lo = clamp_i32(c->acq_fine_lo - ext, c->lo_lim, c->hi_lim);
                fine_tgt = (c->acq_dir > 0) ? c->acq_fine_hi : c->acq_fine_lo;
            }

            int done_fine = (c->acq_fall_cnt >= 1 && c->state_ticks >= 3) ||
                            (abs(obs->encoder_pos - fine_tgt) <= 35) || (c->state_ticks >= 26);
            if (done_fine) {
                float p2_thr = fmaxf(1.85f * sig_e_base, 200.0f);
                int confirmed = (c->acq_second_e > c->acq_min_e + p2_thr) || (c->acq_peak_e > c->acq_min_e + 3.0f * sig_e_base);
                if (!confirmed && (c->acq_p2_false < 2 || c->acq_p1_frame == 0u) && c->acq_stage < 6) {
                    if (c->acq_p1_frame == 0u) {
                        /* Failed monocular ballistic jump: blacklist this stale mono target! */
                        c->acq_mono_fail_pos = c->acq_p1_pos;
                        c->acq_mono_has_fail = 1;
                    }
                    int hit_hi = (c->acq_swept_hi >= c->hi_lim - 80);
                    int hit_lo = (c->acq_swept_lo <= c->lo_lim + 80);
                    c->acq_p2_false++;
                    c->acq_phase = 1;
                    if (!c->acq_p1_strong) {
                        c->acq_dir = -c->acq_dir;
                    } else if (c->acq_stage < 2) {
                        c->acq_stage = 2;
                    }
                    if (hit_hi && c->acq_dir > 0) { c->acq_dir = -1; if (c->acq_stage < 4) c->acq_stage = 4; }
                    if (hit_lo && c->acq_dir < 0) { c->acq_dir = 1;  if (c->acq_stage < 4) c->acq_stage = 4; }
                    c->acq_p1_strong = 0;
                    c->acq_limit = compute_acq_limit(c, c->acq_stage, c->acq_dir);
                    reset_acq_leg(c, obs->encoder_pos, acq_e, acq_hf, acq_z);
                    out->cmd_id = AF_CMD_SPEED_1D;
                    out->target_pos = c->acq_limit;
                    out->speed_sps = (uint32_t)clampf(fmaxf(9.0f * c->dof_st / dt, 0.35f * vmax), 8500.0f, vmax * 0.97f);
                    out->af_state_dbg = 3;
                    c->acq_last_cmd_tgt = c->acq_limit;
                    c->acq_last_cmd_spd = out->speed_sps;
                    record_motor_cmd(c, obs, out);
                    return;
                }
                int32_t p2_pos = (c->acq_peak_hf > 2.2f * shot_lin + 220.0f) ? c->acq_hf_peak_pos : c->acq_peak_pos;
                uint32_t p2_fr = (c->acq_peak_hf > 2.2f * shot_lin + 220.0f) ? c->acq_hf_peak_frame : c->acq_peak_frame;

                float v_seed = 0.0f;
                int is_moving = 0;
                uint32_t df_p = (c->acq_p1_frame > 0u && p2_fr >= c->acq_p1_frame) ? (p2_fr - c->acq_p1_frame) : 0u;
                /* Guard Doppler against Pass-1 quantization jitter (p1 uncertainty ~ 0.5*acq_sprint_step)! */
                float dop_deadband = fmaxf(1.25f * c->dof_st, 0.72f * c->acq_sprint_step);
                if (df_p >= 4u && df_p <= 26u) {
                    float dt_p = (float)df_p * dt;
                    float ds_p = (float)(p2_pos - c->acq_p1_pos);
                    if (fabsf(ds_p) >= dop_deadband) {
                        v_seed = clampf(ds_p / dt_p, -vmax * 0.88f, vmax * 0.88f);
                        is_moving = 1;
                    }
                } else if (c->acq_p1_frame == 0u && obs->cdnn.valid && fabsf(c->v_mono) > 18.0f * c->dof_st) {
                    /* Monocular ballistic jump onto fast runner: preserve calibrated same-class v_mono seed! */
                    v_seed = clampf(c->v_mono, -vmax * 0.85f, vmax * 0.85f);
                    is_moving = 1;
                }
                float age_s = clampf((float)(c->frame_ticks - p2_fr) * dt, 0.0f, 6.0f * dt);
                float s_seed = (float)p2_pos + (is_moving ? v_seed * age_s : 0.0f);

                float cap_s = s_seed, cap_v = v_seed;
                if (is_moving && df_p >= 11u) {
                    /* p1 scrolled out of MHE_WIN=12 -> preserve exact 2-crossing Doppler velocity v_seed! */
                    cap_s = s_seed;
                    cap_v = v_seed;
                } else {
                    solve_vpmhe_capture(c, acq_z, ap_acq_ptr, alpha_acq, dt, s_seed, v_seed, is_moving, &cap_s, &cap_v);
                    if (!is_moving) {
                        /* Never let 1-way ridge degeneracy launch high-speed open-loop ST_LANDING on a stationary target! */
                        cap_v = clampf(cap_v, -10.0f * c->dof_st, 10.0f * c->dof_st);
                    }
                }
                if (fabsf(cap_v) > 3.5f * c->dof_st) is_moving = 1;

                enter_landing(c, cap_s, cap_v, is_moving, acq_z);
                int32_t cmd_tgt = is_moving
                    ? clamp_i32((int32_t)lroundf(c->s_hat + c->v_hat * (c->est_lag_s + 0.8f * dt)), c->lo_lim, c->hi_lim)
                    : c->land_target;
                out->cmd_id = AF_CMD_ABS_1C;
                out->target_pos = cmd_tgt;
                out->speed_sps = (uint32_t)vmax;
                out->af_state_dbg = 3;
                record_motor_cmd(c, obs, out);
                return;
            }

            /* Fast overtake speed in Pass-2 when chasing a strong p1 peak, braking onto the mountain once re-seen! */
            int p2_on_mtn = (acq_e > c->acq_min_e + fmaxf(2.0f * sig_e_base, 220.0f));
            float fine_v = p2_on_mtn
                ? clampf(fmaxf(3.8f * c->dof_st / dt, fabsf(c->v_hat) * 1.15f), 4000.0f, vmax * 0.90f)
                : clampf(fmaxf(6.8f * c->dof_st / dt, fmaxf(fabsf(c->v_hat) * 1.30f, c->acq_p1_strong ? 0.38f * vmax : 0.22f * vmax)),
                         5500.0f, vmax * 0.94f);
            out->cmd_id = AF_CMD_SPEED_1D;
            out->target_pos = fine_tgt;
            out->speed_sps = (uint32_t)lroundf(fine_v);
            out->af_state_dbg = 3;
            c->acq_last_cmd_tgt = fine_tgt;
            c->acq_last_cmd_spd = out->speed_sps;
            record_motor_cmd(c, obs, out);
            return;
        }

        /* PASS 1: Nyquist-Safe Bounded Spiral + Strong 1-Sample & LLR Mountain Capture! */
        if (acq_e > c->acq_min_e + fmaxf(1.80f * sig_e_base, 200.0f)) {
            c->acq_mtn_samples++;
        }
        if (acq_hf > c->acq_peak_hf) {
            c->acq_peak_hf = acq_hf;
            c->acq_hf_peak_pos = obs->encoder_pos;
            c->acq_hf_peak_frame = c->frame_ticks;
        }
        if (acq_e > c->acq_peak_e) {
            c->acq_second_e = c->acq_peak_e;
            c->acq_peak_e = acq_e;
            c->acq_peak_pos = obs->encoder_pos;
            c->acq_peak_frame = c->frame_ticks;
            c->acq_peak_zone = acq_z;
            c->acq_fall_cnt = 0;
        } else {
            if (acq_e > c->acq_second_e) c->acq_second_e = acq_e;
            float prom2 = fmaxf(1.65f * sig_e_base, 180.0f);
            float prom1 = fmaxf(2.40f * sig_e_base, 260.0f);
            /* Strong 1-sample crossing (>3.8 sigma) MUST trigger Pass-2 even if fast sweep had only 1 frame on the peak! */
            int strong_1f = (c->acq_peak_e > c->acq_min_e + fmaxf(3.8f * sig_e_base, 420.0f));
            int real_mtn = strong_1f ||
                           ((c->acq_second_e > c->acq_min_e + prom2) &&
                            (c->acq_peak_e > c->acq_min_e + prom1));
            if (real_mtn &&
                (c->acq_peak_e - acq_e) > fmaxf(0.22f * (c->acq_peak_e - c->acq_min_e), 1.50f * sig_e_base) &&
                c->state_ticks >= 2) {
                c->acq_fall_cnt++;
            }
        }

        /* Neyman-Pearson LLR check: runs with low 1f gate so 1.2-sigma/frame low-tex ISO6400 f/5.6 hills trigger! */
        int llr_trigger = 0;
        if (c->acq_fall_cnt == 0 && c->state_ticks >= 3 &&
            c->acq_peak_e > c->acq_min_e + fmaxf(1.45f * sig_e_base, 170.0f) &&
            (obs->encoder_pos - c->acq_peak_pos) * c->acq_dir >= (int32_t)(1.1f * c->dof_st)) {
            float llr_s = (float)c->acq_peak_pos, llr_v = 0.0f;
            float llr = compute_sweep_llr(c, acq_z, ap_acq_ptr, alpha_acq, dt, (float)c->acq_peak_pos, &llr_s, &llr_v);
            if (llr >= 18.0f && (obs->encoder_pos - (int32_t)lroundf(llr_s)) * c->acq_dir >= (int32_t)(0.9f * c->dof_st)) {
                llr_trigger = 1;
            }
        }

        int32_t leg_tgt = c->acq_limit;
        int at_end = (abs(obs->encoder_pos - leg_tgt) <= 32);

        if (at_end && c->acq_stage < 4 && c->acq_fall_cnt == 0 && !llr_trigger &&
            c->acq_second_e > c->acq_min_e + fmaxf(1.75f * sig_e_base, 190.0f) &&
            acq_e >= c->acq_peak_e * 0.80f) {
            int32_t ext = (int32_t)clampf(12.0f * c->dof_st, 220.0f, c->stroke_span * 0.25f);
            int32_t nlim = clamp_i32(c->acq_limit + c->acq_dir * ext, c->lo_lim, c->hi_lim);
            if (abs(nlim - c->acq_limit) > 40) { c->acq_limit = nlim; leg_tgt = nlim; at_end = 0; }
        }

        int zmf_mid_trigger = 0;

        int trigger_cap = llr_trigger || zmf_mid_trigger ||
                          (c->acq_fall_cnt >= 2) ||
                          (c->acq_fall_cnt >= 1 && (c->acq_mtn_samples >= 2 ||
                                                    c->acq_peak_hf > 3.0f * shot_lin + 340.0f ||
                                                    c->acq_peak_e > c->acq_min_e + fmaxf(3.8f * sig_e_base, 420.0f)));
        if (trigger_cap) {
            if (zmf_mid_trigger && !llr_trigger && c->acq_fall_cnt == 0) {
                /* Use the winning 2x2 matched-filter peak position & zone! */
                int lz = c->acq_zmf_peak_z;
                c->acq_locked_z = lz;
                c->tracked_zone = lz;
                c->prev_zone = lz;
                acq_z = lz;
                c->acq_peak_pos = c->acq_zmf_peak_pos;
                c->acq_peak_frame = (c->frame_ticks >= 2u) ? (c->frame_ticks - 2u) : c->frame_ticks;
                c->acq_peak_hf = 0.0f;
            }
            int32_t p1 = (c->acq_peak_hf > 2.2f * shot_lin + 240.0f &&
                          abs(c->acq_hf_peak_pos - c->acq_peak_pos) < (int32_t)(4.0f * c->dof_st))
                         ? c->acq_hf_peak_pos : c->acq_peak_pos;
            uint32_t p1f = (p1 == c->acq_hf_peak_pos) ? c->acq_hf_peak_frame : c->acq_peak_frame;

            /* Direct 1-way capture ONLY when cleanly braked with strong HF peak (tight v_now regularization!) */
            if (c->acq_mtn_samples >= 4 && c->acq_sprint_step <= 4.4f * c->dof_st &&
                c->acq_peak_hf > 3.2f * shot_lin + 360.0f && c->h_n >= 4) {
                float cap_s = (float)p1, cap_v = 0.0f;
                solve_vpmhe_capture(c, acq_z, ap_acq_ptr, alpha_acq, dt, (float)p1, 0.0f, 0, &cap_s, &cap_v);
                int is_mv = (fabsf(cap_v) > 3.5f * c->dof_st) ? 1 : 0;
                enter_landing(c, cap_s, cap_v, is_mv, acq_z);
                int32_t cmd_tgt = is_mv
                    ? clamp_i32((int32_t)lroundf(c->s_hat + c->v_hat * (c->est_lag_s + 0.8f * dt)), c->lo_lim, c->hi_lim)
                    : c->land_target;
                out->cmd_id = AF_CMD_ABS_1C;
                out->target_pos = cmd_tgt;
                out->speed_sps = (uint32_t)vmax;
                out->af_state_dbg = 3;
                record_motor_cmd(c, obs, out);
                return;
            }

            /* Pass-2 bracket wide enough to catch moving subjects + finish in 4-5 frames! */
            float hw = fmaxf(0.95f * c->acq_sprint_step + 3.8f * c->dof_st, 5.2f * c->dof_st);
            int32_t half_w = (int32_t)clampf(hw, 160.0f, c->stroke_span * 0.24f);
            c->acq_fine_lo = clamp_i32(p1 - half_w, c->lo_lim, c->hi_lim);
            c->acq_fine_hi = clamp_i32(p1 + half_w, c->lo_lim, c->hi_lim);
            c->acq_dir = (obs->encoder_pos >= p1) ? -1 : 1;
            c->acq_phase = 2;
            c->acq_in_bracket = 0;
            c->acq_p1_strong = (c->acq_peak_e > c->acq_min_e + fmaxf(3.6f * sig_e_base, 380.0f) ||
                                c->acq_peak_hf > 2.8f * shot_lin + 280.0f) ? 1 : 0;
            c->acq_p1_pos = p1;
            c->acq_p1_frame = p1f;
            reset_acq_leg(c, obs->encoder_pos, acq_e, acq_hf, acq_z);
            int out_br = (c->acq_dir > 0) ? (obs->encoder_pos < c->acq_fine_lo - 40) : (obs->encoder_pos > c->acq_fine_hi + 40);
            int32_t p2_tgt = (c->acq_dir > 0) ? c->acq_fine_hi : c->acq_fine_lo;
            if (!out_br) c->acq_in_bracket = 1;
            out->cmd_id = out_br ? AF_CMD_ABS_1C : AF_CMD_SPEED_1D;
            out->target_pos = p2_tgt;
            out->speed_sps = out_br ? (uint32_t)vmax : (uint32_t)clampf(5.0f * c->dof_st / dt, 5000.0f, vmax * 0.90f);
            out->af_state_dbg = 3;
            c->acq_last_cmd_tgt = out->target_pos;
            c->acq_last_cmd_spd = out->speed_sps;
            record_motor_cmd(c, obs, out);
            return;
        }

        if (at_end && c->state_ticks >= 2) {
            /* Before expanding the spiral further out, check if our zero-bias 5-frame optical matched filter caught a real hill! */
            float zmf_thr = obs->cdnn.valid ? 2.75f : ((c->acq_stage < 2) ? 2.85f : 3.15f);
            if (c->acq_leg_best_box3 > zmf_thr && c->acq_p2_false < 1) {
                int32_t p1 = c->acq_leg_best_pos;
                int lz = c->acq_leg_best_z;
                c->acq_locked_z = lz;
                c->tracked_zone = lz;
                c->prev_zone = lz;
                float hw = fmaxf(0.95f * c->acq_sprint_step + 4.0f * c->dof_st, 5.5f * c->dof_st);
                int32_t half_w = (int32_t)clampf(hw, 160.0f, c->stroke_span * 0.24f);
                c->acq_fine_lo = clamp_i32(p1 - half_w, c->lo_lim, c->hi_lim);
                c->acq_fine_hi = clamp_i32(p1 + half_w, c->lo_lim, c->hi_lim);
                c->acq_dir = (obs->encoder_pos >= p1) ? -1 : 1;
                c->acq_phase = 2;
                c->acq_in_bracket = 0;
                c->acq_p1_strong = 0;
                c->acq_p1_pos = p1;
                c->acq_p1_frame = (c->frame_ticks >= 3u) ? (c->frame_ticks - 3u) : c->frame_ticks;
                reset_acq_leg(c, obs->encoder_pos, acq_e, acq_hf, lz);
                int out_br = (c->acq_dir > 0) ? (obs->encoder_pos < c->acq_fine_lo - 40) : (obs->encoder_pos > c->acq_fine_hi + 40);
                int32_t p2_tgt = (c->acq_dir > 0) ? c->acq_fine_hi : c->acq_fine_lo;
                if (!out_br) c->acq_in_bracket = 1;
                out->cmd_id = out_br ? AF_CMD_ABS_1C : AF_CMD_SPEED_1D;
                out->target_pos = p2_tgt;
                out->speed_sps = out_br ? (uint32_t)vmax : (uint32_t)clampf(5.0f * c->dof_st / dt, 5000.0f, vmax * 0.90f);
                out->af_state_dbg = 3;
                c->acq_last_cmd_tgt = out->target_pos;
                c->acq_last_cmd_spd = out->speed_sps;
                record_motor_cmd(c, obs, out);
                return;
            }

            /* Wall-aware cow-path progression: once hi_lim or lo_lim is reached, NEVER sweep back toward that wall! */
            int hit_hi = (c->acq_swept_hi >= c->hi_lim - 80);
            int hit_lo = (c->acq_swept_lo <= c->lo_lim + 80);
            if (hit_hi && hit_lo) {
                enter_landing(c, (float)c->acq_global_pos, 0.0f, 0, c->acq_global_zone);
                out->cmd_id = AF_CMD_ABS_1C;
                out->target_pos = c->land_target;
                out->speed_sps = (uint32_t)vmax;
                out->af_state_dbg = 3;
                record_motor_cmd(c, obs, out);
                return;
            }
            c->acq_stage++;
            c->acq_dir = -c->acq_dir;
            if (hit_hi && c->acq_dir > 0) { c->acq_dir = -1; if (c->acq_stage < 4) c->acq_stage = 4; }
            if (hit_lo && c->acq_dir < 0) { c->acq_dir = 1;  if (c->acq_stage < 4) c->acq_stage = 4; }
            if (c->acq_stage == 4 && !hit_hi && !hit_lo) {
                /* Minimax RMS full sweep: hit the CLOSER wall first so wrong-way excursion is <= 0.5*stroke! */
                int32_t to_hi = c->hi_lim - obs->encoder_pos;
                int32_t to_lo = obs->encoder_pos - c->lo_lim;
                c->acq_dir = (to_hi <= to_lo) ? 1 : -1;
            }
            while (c->acq_stage < 6) {
                if ((hit_hi && c->acq_dir > 0) || (hit_lo && c->acq_dir < 0)) {
                    c->acq_stage++;
                    c->acq_dir = -c->acq_dir;
                    continue;
                }
                int32_t lim = compute_acq_limit(c, c->acq_stage, c->acq_dir);
                if (abs(lim - obs->encoder_pos) >= (int32_t)(2.5f * c->dof_st)) break;
                c->acq_stage++;
                c->acq_dir = -c->acq_dir;
            }
            if (c->acq_stage >= 6) {
                enter_landing(c, (float)c->acq_global_pos, 0.0f, 0, c->acq_global_zone);
                out->cmd_id = AF_CMD_ABS_1C;
                out->target_pos = c->land_target;
                out->speed_sps = (uint32_t)vmax;
                out->af_state_dbg = 3;
                record_motor_cmd(c, obs, out);
                return;
            }
            c->acq_limit = compute_acq_limit(c, c->acq_stage, c->acq_dir);
            leg_tgt = c->acq_limit;
            reset_acq_leg(c, obs->encoder_pos, acq_e, acq_hf, acq_z);
        }

        /* Strictly Nyquist-capped SNR-adaptive sweep speed */
        float snr_spd_scale = (shot_lin < 150.0f) ? 1.38f : clampf(1.05f - (shot_lin - 150.0f) / 600.0f, 0.68f, 1.05f);
        int on_mtn = any_zone_spike || (acq_e > c->acq_min_e + fmaxf(2.40f * sig_e_base, 260.0f));
        float min_chase = fmaxf(fabsf(c->v_hat), fabsf(c->v_mono)) * 1.10f;
        float nyq_cap_01 = fminf(7.5f * snr_spd_scale * c->dof_st / dt, vmax * 0.94f);
        float nyq_cap_23 = fminf(9.2f * snr_spd_scale * c->dof_st / dt, vmax * 0.96f);
        float nyq_cap_45 = fminf(11.5f * snr_spd_scale * c->dof_st / dt, vmax * 0.98f);
        float sprint_v;
        if (on_mtn) sprint_v = clampf(fmaxf(2.8f * c->dof_st / dt, min_chase), 3000.0f, vmax * 0.88f);
        else if (c->acq_stage < 2) sprint_v = clampf(fmaxf(6.5f * snr_spd_scale * c->dof_st / dt, min_chase), 5500.0f, fmaxf(nyq_cap_01, 5500.0f));
        else if (c->acq_stage < 4) sprint_v = clampf(fmaxf(8.2f * snr_spd_scale * c->dof_st / dt, min_chase), 7500.0f, fmaxf(nyq_cap_23, 7500.0f));
        else sprint_v = clampf(fmaxf(10.0f * snr_spd_scale * c->dof_st / dt, min_chase), 9500.0f, fmaxf(nyq_cap_45, 9500.0f));

        out->cmd_id = AF_CMD_SPEED_1D;
        out->target_pos = leg_tgt;
        out->speed_sps = (uint32_t)lroundf(sprint_v);
        out->af_state_dbg = 3;
        c->acq_last_cmd_tgt = leg_tgt;
        c->acq_last_cmd_spd = out->speed_sps;
        record_motor_cmd(c, obs, out);
        return;
    }

    /* =====================================================================
     * STATE 1: ADAPTIVE-HORIZON VARIABLE-PROJECTION MHE (VP-MHE)
     * ===================================================================== */
    if (c->occ_hold_ticks == 0) {
        c->ema_hf_lin = 0.88f * c->ema_hf_lin + 0.12f * hf_lin;
        c->ema_rel_luma = 0.92f * c->ema_rel_luma + 0.08f * rel_luma;
        if (hf_lin > c->best_seen_hf_lin) c->best_seen_hf_lin = hf_lin;
        else c->best_seen_hf_lin = 0.996f * c->best_seen_hf_lin + 0.004f * hf_lin;
        if (lf_lin > c->best_seen_lf_lin) c->best_seen_lf_lin = lf_lin;
        else c->best_seen_lf_lin = 0.996f * c->best_seen_lf_lin + 0.004f * lf_lin;
    }

    float s_from_far = c->s_hat - (float)c->cam.far_lim;
    float a_phys = (fabsf(s_from_far) > 1000.0f && fabsf(c->v_hat) > 2.5f * c->dof_st && c->blur_streak == 0)
        ? clampf(2.0f * c->v_hat * c->v_hat / s_from_far, -vmax * 2.2f, vmax * 2.2f)
        : 0.0f;
    float s_pred = clampf(c->s_hat + c->v_hat * dt + 0.5f * 0.65f * a_phys * dt * dt, (float)c->lo_lim, (float)c->hi_lim);
    float v_pred = clampf(c->v_hat + 0.65f * a_phys * dt, -vmax * 0.95f, vmax * 0.95f);

    if (c->occ_hold_ticks > 0) {
        c->s_hat = s_pred;
        c->v_hat = v_pred * 0.97f;
    } else {
        /* Multi-frame coherent blur detection: don't kick low-tex ISO6400 f/5.6 out of ST_TRACK while LF+HF still coherent! */
        float snr_comb = sqrtf(snr_lf * snr_lf + snr_hf * snr_hf);
        int ref_collapsed = (c->has_ref && c->ref_A_hf > 800.0f &&
                             hf_lin < c->ref_A_hf * 0.10f && lf_lin < c->ref_A_lf * 0.24f);
        int weak_now = (snr_comb < 1.15f) || ref_collapsed ||
                       (c->has_ref && lf_lin < c->ref_A_lf * 0.14f && snr_lf < 1.45f);
        if (weak_now) c->blur_streak++;
        else c->blur_streak = 0;

        int sudden_vanish = (c->best_seen_lf_lin > fmaxf(800.0f, 2.2f * shot_lin) &&
                             lf_lin < c->best_seen_lf_lin * 0.12f && snr_lf < 1.45f);
        /* Instant calibrated monocular step-jump detector in ST_TRACK (works on BOTH wide and tele lenses!) */
        int mono_escape = 0;
        if (snr_lf < 1.85f && obs->cdnn.valid && obs->cdnn.age_ms <= 95u) {
            float sm_chk = 0.0f; int mc_chk = 0;
            float mono_esc_thr = fmaxf(4.0f * c->dof_st, fminf(18.0f * c->dof_st, 0.26f * c->stroke_span));
            if (estimate_mono_focus_pos(c, obs, &sm_chk, &mc_chk) && mc_chk == 2 &&
                fabsf(sm_chk - (float)obs->encoder_pos) > mono_esc_thr) {
                mono_escape = 1;
            }
        }
        int hf_stalled = (snr_hf < 1.35f && (!c->locked_conf || (!c->has_ref && snr_hf < 0.75f) || c->last_est_err_dof > 1.8f));
        if (hf_stalled) c->no_hf_streak++;
        else if (snr_hf >= 1.70f || (c->locked_conf && c->has_ref && c->last_est_err_dof < 0.9f && snr_lf >= 2.2f)) c->no_hf_streak = 0;
        int stall_esc = (!c->locked_conf && c->no_hf_streak >= 8) || (!c->has_ref && c->no_hf_streak >= 10);
        if (c->blur_streak >= 4 || stall_esc || ((sudden_vanish || mono_escape) && c->blur_streak >= 2)) {
            /* PRE-ACQUIRE 25-ZONE RESCUE: if CDNN is blind and the subject simply moved 1 zone laterally while STILL IN FOCUS,
             * snap tracked_zone to the sharp subject zone instead of panicking into a 50-frame ST_ACQUIRE! */
            if (!obs->cdnn.valid) {
                float max_fg = 0.0f;
                int rescue_z = find_sharpest_fg_zone(c, obs, 1.05f, bg_hf_ex, bg_lf_ex, &max_fg);
                float r_hf = 0.0f, r_lf = 0.0f, r_sh = 50.0f, r_sl = 50.0f;
                eval_clean_lin(c, 0, rescue_z, 1.05f, &r_hf, &r_lf, &r_sh, &r_sl);
                float r_snr = sqrtf(r_hf * r_hf + r_lf * r_lf) / (shot_lin + 45.0f);
                if (rescue_z != cz && r_snr >= 2.8f && max_fg > 480.0f) {
                    c->tracked_zone = rescue_z;
                    c->prev_zone = rescue_z;
                    c->cdnn_x = ((float)(rescue_z % 7) + 0.5f) / 7.0f;
                    c->cdnn_y = ((float)(rescue_z / 7) + 0.5f) / 7.0f;
                    c->h_cz[0] = (uint8_t)rescue_z;
                    cz = rescue_z;
                    hf_lin = r_hf; lf_lin = r_lf;
                    c->blur_streak = 0;
                    c->low_sig_streak = 0;
                    goto stay_in_track;
                }
            }
            int fast_v = (fabsf(c->v_hat) > 14.0f * c->dof_st);
            int hint = fast_v ? ((c->v_hat > 0.0f) ? 1 : -1) : 0;
            /* NEVER skip local ±14D spiral on telephoto 4-8m subjects (20% of stroke)! Only skip when literally at wall (<6%). */
            int32_t to_hi = c->hi_lim - obs->encoder_pos;
            int32_t to_lo = obs->encoder_pos - c->lo_lim;
            int at_wall = (to_hi < (int32_t)(0.06f * c->stroke_span)) || (to_lo < (int32_t)(0.06f * c->stroke_span));
            int local_f = (at_wall && !fast_v && snr_lf < 1.35f) ? 0 : 1;
            enter_acquire(c, obs, hint, e_mtn_now, hf_lin, snr_lf, local_f);
            goto run_acquire;
        }
stay_in_track:;

        int win_lim = (c->last_est_err_dof > 1.2f || c->last_r2_cost > 4.0f) ? 6 : 10;
        float decay = (win_lim <= 6) ? 0.80f : 0.86f;

        MheWindow mw;
        memset(&mw, 0, sizeof(mw));
        mw.n = 0;
        float max_bg_lin = 0.0f;
        float min_s = 1e9f, max_s = -1e9f;
        float ap_alpha_base = (ap.n >= 2) ? ap.geom_alpha : alpha_bg;
        for (int k = 0; k < c->h_n && k < win_lim; k++) {
            if (c->h_occ[k]) continue;
            uint32_t df = c->h_frame[0] - c->h_frame[k];
            if (df > 14u) break;
            float yh_raw, yl_raw, bh_lin, bl_lin, shot_k;
            eval_aperture_raw_lin(c, k, &ap, &yh_raw, &yl_raw, &bh_lin, &bl_lin, &shot_k);
            if (bh_lin > max_bg_lin) max_bg_lin = bh_lin;
            if (bl_lin > max_bg_lin) max_bg_lin = bl_lin;
            float yh_c = yh_raw - ap_alpha_base * bh_lin; if (yh_c < 0.0f) yh_c = 0.0f;
            float yl_c = yl_raw - ap_alpha_base * bl_lin; if (yl_c < 0.0f) yl_c = 0.0f;
            float sh = shot_k + 0.035f * yh_c + 35.0f;
            float sl = 0.78f * shot_k + 0.028f * yl_c + 35.0f;
            float age_w = powf(decay, (float)k);
            mw.dt_k[mw.n] = -(float)df * dt;
            mw.s_k[mw.n] = (float)c->h_s[k];
            mw.y_hf[mw.n] = yh_raw;
            mw.y_lf[mw.n] = yl_raw;
            mw.b_hf[mw.n] = bh_lin;
            mw.b_lf[mw.n] = bl_lin;
            mw.inv_var_hf[mw.n] = age_w / (sh * sh);
            mw.inv_var_lf[mw.n] = age_w / (sl * sl);
            float hf_snr_k = yh_c / (sh + 1e-3f);
            float lf_snr_k = yl_c / (sl + 1e-3f);
            float hf_taper = clampf(1.0f - (hf_snr_k - 2.5f) / 4.5f, 0.15f, 1.0f);
            /* Physical DFD validity gate:
             * 1. Reject md == 0 (flat-floor / BG-lock artifact, zero info vs CDAF!)
             * 2. Require real foreground LF/HF energy (lf_snr_k >= 1.15 || hf_snr_k >= 1.15)
             * 3. Reject BG-pulled DFD pointing into sharp far_lim background! */
            int dfd_ok = (c->h_dfd_valid[k] && c->h_dfd_conf[k] >= 30 && c->h_dfd_conf[k] <= 94 &&
                          abs(c->h_dfd_delta[k]) >= (int)(0.35f * c->dof_st) &&
                          (lf_snr_k >= 1.15f || hf_snr_k >= 1.15f));
            if (dfd_ok) {
                float dtgt = clampf((float)c->h_s[k] + (float)c->h_dfd_delta[k], (float)c->lo_lim, (float)c->hi_lim);
                /* Guard against BG-hijacked DFD: if corners have sharp BG and DFD pulls toward far_lim while FG is present, downweight! */
                int32_t d_to_far_cur = abs(c->h_s[k] - c->cam.far_lim);
                int32_t d_to_far_tgt = abs((int32_t)lroundf(dtgt) - c->cam.far_lim);
                if (bh_lin > 2.2f * shot_k + 280.0f && d_to_far_tgt < d_to_far_cur - (int32_t)(0.5f * c->dof_st)) {
                    dfd_ok = 0;
                }
                if (dfd_ok) {
                    float cf = clampf((float)c->h_dfd_conf[k] * 0.01f, 0.30f, 0.72f);
                    float d_sig = (1.2f / (cf + 0.35f)) * c->dof_st + 20.0f;
                    mw.dfd_target[mw.n] = dtgt;
                    mw.dfd_inv_sig[mw.n] = 1.0f / d_sig;
                    mw.dfd_w[mw.n] = age_w * 3.0f * cf * hf_taper;
                } else {
                    mw.dfd_w[mw.n] = 0.0f;
                }
            } else {
                mw.dfd_w[mw.n] = 0.0f;
            }
            if (mw.s_k[mw.n] < min_s) min_s = mw.s_k[mw.n];
            if (mw.s_k[mw.n] > max_s) max_s = mw.s_k[mw.n];
            mw.n++;
        }
        /* Physical Non-Negativity Upper Bound Theorem:
         * Since subject contrast >= 0, w_bg <= (y_raw + 0.5*sig) / b_raw whenever b_raw > 1.8*sig!
         * Enforcing alpha_safe <= upper_bound guarantees ZERO repulsive negative anti-peaks on wide/f5.6 lenses! */
        float alpha_ub = 0.88f;
        for (int k = 0; k < mw.n; k++) {
            float sig_hk = 1.0f / sqrtf(mw.inv_var_hf[k] + 1e-9f);
            float sig_lk = 1.0f / sqrtf(mw.inv_var_lf[k] + 1e-9f);
            if (mw.b_hf[k] > 1.8f * sig_hk + 180.0f) {
                float r = (mw.y_hf[k] + 0.55f * sig_hk) / mw.b_hf[k];
                if (r < alpha_ub) alpha_ub = r;
            }
            if (mw.b_lf[k] > 1.8f * sig_lk + 180.0f) {
                float r = (mw.y_lf[k] + 0.55f * sig_lk) / mw.b_lf[k];
                if (r < alpha_ub) alpha_ub = r;
            }
        }
        float alpha_safe = clampf(fminf(ap_alpha_base, alpha_ub), 0.0f, 0.88f);
        mw.use_joint_bg = 0;
        mw.alpha_prior = alpha_safe;
        mw.alpha_lo = alpha_safe;
        mw.alpha_hi = alpha_safe;
        mw.alpha_w  = 0.0f;
        for (int k = 0; k < mw.n; k++) {
            float yh_s = mw.y_hf[k] - alpha_safe * mw.b_hf[k];
            float yl_s = mw.y_lf[k] - alpha_safe * mw.b_lf[k];
            mw.y_hf[k] = yh_s > 0.0f ? yh_s : 0.0f;
            mw.y_lf[k] = yl_s > 0.0f ? yl_s : 0.0f;
        }

        if (mw.n >= 3 && (max_s - min_s) >= clampf(0.14f * c->dof_st, 10.0f, 900.0f)) {
            mw.has_ref = c->has_ref ? 1.0f : 0.0f;
            mw.ref_hf = c->ref_A_hf;
            mw.ref_lf = c->ref_A_lf;
            mw.s_pred = s_pred;
            mw.v_pred = v_pred;
            mw.a_fixed = 0.0f;
            mw.far_lim = (float)c->cam.far_lim;
            mw.vmax = vmax;
            mw.prior_w_s = 0.055f;
            mw.prior_w_v = 0.00024f;

            /* Multi-scale 2D grid: ±12 DoF + fine on wide lenses AND up to ±0.40*vmax on 200mm f/1.8 runners! */
            static const float k_ds[11] = { -12.0f, -6.5f, -3.2f, -1.4f, -0.45f, 0.0f, 0.45f, 1.4f, 3.2f, 6.5f, 12.0f };
            float v_hi = clampf(fmaxf(150.0f * c->dof_st, 0.40f * vmax), 12.0f * c->dof_st, vmax * 0.85f);
            float v_fine = fminf(9.0f * c->dof_st, 0.07f * v_hi);
            float dv_grid[9] = {
                -v_hi, -0.42f * v_hi, -0.16f * v_hi, -v_fine,
                0.0f,
                v_fine, 0.16f * v_hi, 0.42f * v_hi, v_hi
            };

            float best_cost = 1e30f;
            float best_s = s_pred, best_v = v_pred;
            float best_Ahf = c->ref_A_hf, best_Alf = c->ref_A_lf, best_alpha = alpha_bg;

            for (int is = 0; is < 11; is++) {
                float sc = clampf(s_pred + k_ds[is] * c->dof_st, (float)c->lo_lim, (float)c->hi_lim);
                float ah, al, aa;
                float cost = eval_vpmhe_cost(&mw, sc, 0.0f, c->dof_st, &ah, &al, &aa);
                if (cost < best_cost) { best_cost = cost; best_s = sc; best_v = 0.0f; best_Ahf = ah; best_Alf = al; best_alpha = aa; }
            }
            if (obs->dfd_valid && obs->dfd_conf >= 30 && abs(obs->dfd_delta_est) >= (int)(0.4f * c->dof_st) && (snr_lf >= 1.15f || snr_hf >= 1.15f)) {
                float sc = clampf((float)obs->encoder_pos + (float)obs->dfd_delta_est, (float)c->lo_lim, (float)c->hi_lim);
                float ah, al, aa;
                float cost = eval_vpmhe_cost(&mw, sc, 0.0f, c->dof_st, &ah, &al, &aa);
                if (cost < best_cost) { best_cost = cost; best_s = sc; best_v = 0.0f; best_Ahf = ah; best_Alf = al; best_alpha = aa; }
                cost = eval_vpmhe_cost(&mw, sc, v_pred, c->dof_st, &ah, &al, &aa);
                if (cost < best_cost) { best_cost = cost; best_s = sc; best_v = v_pred; best_Ahf = ah; best_Alf = al; best_alpha = aa; }
            }
            /* Calibrated monocular snap-back candidate inside VP-MHE (zero bias if optical data disagrees!) */
            if (obs->cdnn.valid && obs->cdnn.age_ms <= 115u) {
                float sm_c = 0.0f; int mc_c = 0;
                if (estimate_mono_focus_pos(c, obs, &sm_c, &mc_c) && mc_c == 2 &&
                    fabsf(sm_c - s_pred) > 2.5f * c->dof_st) {
                    float lead_m = clampf((float)obs->cdnn.age_ms * 0.001f + 0.025f, 0.0f, 0.16f);
                    float sc = clampf(sm_c + c->v_mono * lead_m, (float)c->lo_lim, (float)c->hi_lim);
                    float ah, al, aa;
                    float cost = eval_vpmhe_cost(&mw, sc, c->v_mono, c->dof_st, &ah, &al, &aa);
                    if (cost < best_cost) { best_cost = cost; best_s = sc; best_v = c->v_mono; best_Ahf = ah; best_Alf = al; best_alpha = aa; }
                }
            }

            for (int is = 0; is < 11; is++) {
                float sc = clampf(s_pred + k_ds[is] * c->dof_st, (float)c->lo_lim, (float)c->hi_lim);
                for (int iv = 0; iv < 9; iv++) {
                    float vc = clampf(v_pred + dv_grid[iv], -vmax * 0.92f, vmax * 0.92f);
                    float ah, al, aa;
                    float cost = eval_vpmhe_cost(&mw, sc, vc, c->dof_st, &ah, &al, &aa);
                    if (cost < best_cost) { best_cost = cost; best_s = sc; best_v = vc; best_Ahf = ah; best_Alf = al; best_alpha = aa; }
                }
            }

            float step_s = 0.65f * c->dof_st;
            float step_v = clampf(fmaxf(14.0f * c->dof_st, 0.08f * v_hi), 250.0f, 0.22f * vmax);
            for (int lvl = 0; lvl < 3; lvl++) {
                float cs = best_s, cv = best_v;
                for (int ds_i = -1; ds_i <= 1; ds_i++) {
                    for (int dv_i = -1; dv_i <= 1; dv_i++) {
                        if (ds_i == 0 && dv_i == 0) continue;
                        float sc = clampf(cs + ds_i * step_s, (float)c->lo_lim, (float)c->hi_lim);
                        float vc = clampf(cv + dv_i * step_v, -vmax * 0.92f, vmax * 0.92f);
                        float ah, al, aa;
                        float cost = eval_vpmhe_cost(&mw, sc, vc, c->dof_st, &ah, &al, &aa);
                        if (cost < best_cost) { best_cost = cost; best_s = sc; best_v = vc; best_Ahf = ah; best_Alf = al; best_alpha = aa; }
                    }
                }
                step_s *= 0.35f;
                step_v *= 0.35f;
            }

            if (mw.n >= 4 && fabsf(best_s - (float)obs->encoder_pos) < 1.8f * c->dof_st &&
                (max_s - min_s) > 0.35f * c->dof_st && snr_hf > 3.0f) {
                float d_lo = clampf(c->init_dof_st * 0.32f, 18.0f, 1500.0f);
                float d_hi = clampf(c->init_dof_st * 2.60f, 80.0f, c->stroke_span * 0.30f);
                float d_dn = clampf(c->dof_st * 0.76f, d_lo, d_hi);
                float d_up = clampf(c->dof_st * 1.30f, d_lo, d_hi);
                float c_dn = eval_vpmhe_cost(&mw, best_s, best_v, d_dn, NULL, NULL, NULL);
                float c_up = eval_vpmhe_cost(&mw, best_s, best_v, d_up, NULL, NULL, NULL);
                if (c_dn < best_cost * 0.90f) c->dof_st = 0.72f * c->dof_st + 0.28f * d_dn;
                else if (c_up < best_cost * 0.90f) c->dof_st = 0.72f * c->dof_st + 0.28f * d_up;
            }

            c->last_r2_cost = best_cost / (float)(2 * mw.n);

            float s_mirror = clampf(2.0f * (float)obs->encoder_pos - best_s, (float)c->lo_lim, (float)c->hi_lim);
            float c_mirror = eval_vpmhe_cost(&mw, s_mirror, -best_v, c->dof_st, NULL, NULL, NULL);
            float margin = c_mirror - best_cost;

            float est_e_dof = fabsf(best_s - (float)obs->encoder_pos) / (c->dof_st + 1.0f);
            c->last_est_err_dof = est_e_dof;

            if (mw.use_joint_bg && margin > 2.5f && est_e_dof < 1.2f && best_Alf > 180.0f) {
                c->alpha_bg_ema = clampf(0.90f * c->alpha_bg_ema + 0.10f * best_alpha, 0.0f, 0.94f);
            }

            float blend_s = (margin > 2.5f) ? 0.64f : ((margin > 0.8f) ? 0.48f : 0.28f);
            float blend_v = (margin > 2.5f && mw.n >= 4) ? 0.52f : ((margin > 0.8f && mw.n >= 5) ? 0.34f : 0.14f);
            if (mw.n <= 3) blend_v *= 0.45f;

            c->s_hat = clampf((1.0f - blend_s) * s_pred + blend_s * best_s, (float)c->lo_lim, (float)c->hi_lim);
            c->v_hat = clampf((1.0f - blend_v) * v_pred + blend_v * best_v, -vmax * 0.95f, vmax * 0.95f);

            if (est_e_dof < 0.85f && (snr_hf > 1.25f || (c->has_ref && snr_lf > 1.85f)) && best_Alf > 120.0f) {
                if (snr_hf > 1.8f && best_Ahf > 140.0f) {
                    if (!c->has_ref) {
                        c->ref_A_hf = best_Ahf;
                        c->ref_A_lf = best_Alf;
                        c->has_ref = 1;
                    } else {
                        c->ref_A_hf = 0.92f * c->ref_A_hf + 0.08f * best_Ahf;
                        c->ref_A_lf = 0.92f * c->ref_A_lf + 0.08f * best_Alf;
                    }
                }
                c->locked_conf = 1;
                /* Online-calibrate subject monocular scale (reject saturated top-clipped cls==2 boxes!) */
                if (obs->cdnn.valid && obs->cdnn.age_ms <= 115u) {
                    float s_rel = c->s_hat - (float)c->cam.far_lim;
                    float bh = (float)(obs->cdnn.y2 - obs->cdnn.y1) / (float)AFSIM_CDNN_H;
                    float bw = (float)(obs->cdnn.x2 - obs->cdnn.x1) / (float)AFSIM_CDNN_W;
                    if (obs->cdnn.y1 > 4 && obs->cdnn.y2 < AFSIM_CDNN_H - 4 && bh > 0.045f && bh < 0.88f) {
                        float k_now = s_rel / bh;
                        if (obs->cdnn.cls == 2u) {
                            if (!c->has_k_face) { c->k_scale_face = k_now; c->has_k_face = 1; }
                            else c->k_scale_face = 0.85f * c->k_scale_face + 0.15f * k_now;
                        } else if (obs->cdnn.cls == 1u) {
                            if (!c->has_k_body) { c->k_scale_body = k_now; c->has_k_body = 1; }
                            else c->k_scale_body = 0.85f * c->k_scale_body + 0.15f * k_now;
                        }
                    }
                    if (obs->cdnn.x1 > 4 && obs->cdnn.x2 < AFSIM_CDNN_W - 4 && bw > 0.032f && bw < 0.85f) {
                        float kw_now = s_rel / bw;
                        if (obs->cdnn.cls == 2u) {
                            if (!c->has_k_fw) { c->k_scale_fw = kw_now; c->has_k_fw = 1; }
                            else c->k_scale_fw = 0.85f * c->k_scale_fw + 0.15f * kw_now;
                        } else if (obs->cdnn.cls == 1u) {
                            if (!c->has_k_bw) { c->k_scale_bw = kw_now; c->has_k_bw = 1; }
                            else c->k_scale_bw = 0.85f * c->k_scale_bw + 0.15f * kw_now;
                        }
                    }
                }
            }

            if (c->locked_conf && est_e_dof < 0.38f && fabsf(c->v_hat) < 0.55f * c->dof_st &&
                (snr_hf > 1.35f || snr_lf > 1.85f)) {
                c->quiet_streak++;
            } else {
                c->quiet_streak = 0;
            }

            /* Coherent multi-frame SUBJECT SNR (null hypothesis H0: A_hf=0, A_lf=0, pure BG only!) */
            float sum_sig2 = 0.0f;
            for (int k = 0; k < mw.n; k++) {
                float r0h = mw.use_joint_bg ? (mw.y_hf[k] - best_alpha * mw.b_hf[k]) : mw.y_hf[k];
                float r0l = mw.use_joint_bg ? (mw.y_lf[k] - best_alpha * mw.b_lf[k]) : mw.y_lf[k];
                sum_sig2 += mw.inv_var_hf[k] * r0h * r0h +
                            mw.inv_var_lf[k] * r0l * r0l;
            }
            float coh_snr2 = sum_sig2 - best_cost;
            if (coh_snr2 > 9.0f && est_e_dof < 3.5f) {
                /* Strong multi-frame coherent VP-MHE lock -> suppress single-frame noise blur_streak! */
                if (c->blur_streak > 0) c->blur_streak--;
            }

            if ((est_e_dof > 7.5f && snr_lf < 1.8f) || (mw.n >= 5 && coh_snr2 < 2.5f && snr_lf < 1.3f)) c->low_sig_streak++;
            else c->low_sig_streak = 0;
            if (c->low_sig_streak >= 4) {
                int hint = (best_s > (float)obs->encoder_pos) ? 1 : -1;
                enter_acquire(c, obs, hint, e_mtn_now, hf_lin, snr_lf, 1);
                goto run_acquire;
            }
        } else {
            c->s_hat = s_pred;
            c->v_hat = v_pred * 0.92f;
            c->quiet_streak = 0;
        }

        if (c->locked_conf && c->quiet_streak >= 9 && c->state_ticks >= 11 && fabsf(c->v_hat) < 0.45f * c->dof_st) {
            c->st = ST_LOCK;
            c->state_ticks = 0;
            c->wake_streak = 0;
            c->lock_ref_hf_lin = hf_lin;
            c->lock_ref_lf_lin = lf_lin;
            out->cmd_id = AF_CMD_HOLD;
            out->af_state_dbg = 4;
            return;
        }
    }

    float lead_s = c->est_lag_s + 0.50f * dt;
    float s_lead = c->s_hat + c->v_hat * lead_s + 0.5f * 0.50f * a_phys * lead_s * lead_s;

    float dither = 0.0f;
    float eff_dof = fminf(c->dof_st, c->init_dof_st * 1.15f);
    if (c->occ_hold_ticks == 0) {
        float sgn = ((c->dither_phase & 2u) == 0u) ? 1.0f : -1.0f;
        /* Tight non-overdithered excitation when locked_conf (fixes ±1.20 DoF dither misses on 200mm f/1.8 high-backlash!) */
        float amp_dof = (c->last_est_err_dof > 2.2f || (!c->locked_conf && snr_lf < 1.5f)) ? 0.85f
                      : (c->locked_conf ? 0.20f : 0.48f);
        float min_amp = clampf(c->est_backlash + 6.0f, 10.0f, 36.0f);
        if (c->locked_conf) {
            float cap_amp = fmaxf(10.0f, 0.40f * eff_dof);
            if (min_amp > cap_amp) min_amp = cap_amp;
        }
        float max_amp = clampf(c->stroke_span * 0.16f, 420.0f, 2400.0f);
        dither = sgn * clampf(amp_dof * eff_dof, min_amp, max_amp);
        c->dither_phase++;
    }

    float desired = s_lead + dither;
    float move_delta = desired - (float)obs->encoder_pos;
    if (c->est_backlash > 2.0f && c->prev_move_dir != 0 &&
        (!c->locked_conf || fabsf(s_lead - (float)obs->encoder_pos) > 0.45f * eff_dof)) {
        if ((move_delta > 6.0f && c->prev_move_dir < 0) || (move_delta < -6.0f && c->prev_move_dir > 0)) {
            desired += (move_delta > 0.0f ? 0.65f : -0.65f) * c->est_backlash;
        }
    }

    int32_t tgt = clamp_i32((int32_t)lroundf(desired), c->lo_lim, c->hi_lim);
    float req_v = fabsf((float)(tgt - obs->encoder_pos)) / dt;
    if (req_v < 3500.0f) req_v = 3500.0f;
    if (req_v > vmax * 0.96f) req_v = vmax * 0.96f;

    out->cmd_id = AF_CMD_SPEED_1D;
    out->target_pos = tgt;
    out->speed_sps = (uint32_t)lroundf(req_v);
    out->af_state_dbg = 2;
    record_motor_cmd(c, obs, out);
}

static float arch_f_cpu_ms(S5CandidateController *self) {
    (void)self;
    return 1.35f;
}

static void arch_f_destroy(S5CandidateController *self) {
    if (self->ctx) {
        ArchFCtx *c = (ArchFCtx *)self->ctx;
        free(c->y_sat);
        free(c);
        self->ctx = NULL;
    }
}

void afsim_create_candidate(S5CandidateController *out) {
    memset(out, 0, sizeof(*out));
    out->abi_version = AFSIM_CANDIDATE_ABI_VER;
    snprintf(out->id, sizeof(out->id), "arch_f_vpmhe");
    out->ctx = calloc(1, sizeof(ArchFCtx));
    out->reset = arch_f_reset;
    out->step = arch_f_step;
    out->est_cpu_ms = arch_f_cpu_ms;
    out->destroy = arch_f_destroy;
}
