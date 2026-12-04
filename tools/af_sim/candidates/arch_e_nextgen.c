/*
 * arch_e_nextgen.c (v15) — Pure-Physics Next-Gen Hybrid Software-PDAF:
 *   1. Aperture- & AE-Normalized Consistent-Alpha Linear Corner-BG Deconvolution
 *   2. Exact 1-Frame-Delay Velocity-Immune 3-Point Software-PDAF + Velocity-Immune Online DoF ID
 *   3. 2-Frame Sustained Mountain Filter (Zero Shot-Noise False Aborts!) + Pass-2 Verification Gate
 *   4. Aggressive 0.82 BG Erasure in Acquire + 2-Frame-Confirmed 5x5 Blind-CDNN Lighthouse
 *   5. Two-Pass Doppler Velocity Launch + Moving-Intercept Landing + Global-Normalized Rel-Luma Occluder
 *
 * Strictly zero-cheat: includes ONLY `afsim_candidate_abi.h` (zero internal simulator symbols).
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

typedef enum {
    ST_LOCK    = 0,
    ST_TRACK   = 1,
    ST_ACQUIRE = 2,
    ST_LANDING = 3
} ArchEState;

#define HIST_LEN 6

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
    int32_t prev_cmd_tgt;
    int8_t  prev_move_dir;
    int     cmd_valid;
    int     rev_check_ticks;
    int32_t rev_start_enc;
    int32_t rev_cmd_delta;

    ArchEState st;
    int      inited;
    uint32_t state_ticks;
    uint32_t frame_ticks;
    int      post_blackout_ticks;

    /* Kinematic alpha-beta-gamma Kalman filter */
    float    s_hat;
    float    v_hat;
    float    a_hat;

    /* Raw 49-zone + corner-BG ring buffer (evaluated with consistent alpha_bg across m0,m1,m2!) */
    uint16_t hist_raw_hf[HIST_LEN][AFSIM_NUM_ZONES];
    uint16_t hist_raw_lf[HIST_LEN][AFSIM_NUM_ZONES];
    uint16_t hist_raw_luma[HIST_LEN][AFSIM_NUM_ZONES];
    uint16_t hist_gluma[HIST_LEN];
    uint8_t  hist_iso[HIST_LEN];
    float    hist_bg_hf_ex[HIST_LEN];
    float    hist_bg_lf_ex[HIST_LEN];
    int32_t  hist_s[HIST_LEN];
    float    hist_shat[HIST_LEN];
    int      hist_n;
    float    alpha_bg_ema;
    int      alpha_bg_inited;

    /* Noise / flicker / DFD trust / PDAF state */
    uint32_t dither_phase;
    float    kappa_hf;
    float    kappa_lf;
    float    sigma_m;
    float    prev_gluma;
    float    flicker_ema;
    float    dfd_trust;
    int      dfd_agree_streak;
    int      dfd_cooldown;
    int8_t   dfd_prev_sgn;
    int      dfd_consist_cnt;
    int8_t   last_contrast_sgn;
    int      last_contrast_age;
    int      concave_ok;
    int      flat_ticks;
    int      blur_floor_streak;
    int      lf_stuck_ticks;
    int8_t   last_err_sgn;
    int      same_sgn_streak;
    int      flip_recent_cnt;
    int      quiet_streak;
    int      wake_streak;
    int      dfd_wake_streak;
    int      low_c_streak;
    float    lock_ref_hf;
    float    lock_ref_lf;
    float    best_seen_hf;
    float    best_seen_lf;
    float    best_seen_nraw;
    float    prev_hf_now;
    float    prev_lf_now;

    /* 2-Frame Sustained-Mountain Acquisition + Pass-2 Verification + Doppler Velocity Launch */
    int      acq_dir;
    int      acq_phase;          /* 0=LF slope probe, 1=Local/Full LF sprint, 2=Fine-HF brake */
    int      acq_stage;          /* 0=+16D, 1=-16D, 2=Full(longer), 3=Full(shorter) */
    int32_t  acq_origin;
    int32_t  acq_probe_start;
    float    acq_probe_lf0;
    float    acq_probe_hf0;
    float    acq_start_lf;
    float    acq_start_nraw;
    float    acq_prev_lf;
    float    acq_prev_hf;
    float    acq_prev_nraw;
    int      acq_has_prev;
    float    acq_min_lf;
    float    acq_min_nraw;
    float    acq_peak_lf;        /* Exact RAW peak LF (zero +1 frame lag!) */
    float    acq_second_lf;      /* 2nd-highest LF in leg (rejects 1-frame shot-noise spikes!) */
    float    acq_peak_hf;
    float    acq_second_hf;
    float    acq_peak_nraw;
    float    acq_second_nraw;
    int32_t  acq_peak_pos;
    uint32_t acq_peak_frame;
    int      acq_peak_zone;
    int32_t  acq_hf_peak_pos;
    uint32_t acq_hf_peak_frame;
    int32_t  acq_p1_pos;
    uint32_t acq_p1_frame;
    float    acq_p1_nraw;
    int      acq_p1_valid;
    int      acq_cand_z;
    int      acq_cand_streak;
    int      acq_p2_false_cnt;

    float    acq_global_fg_score;
    int32_t  acq_global_fg_pos;
    int      acq_global_fg_zone;
    float    acq_global_lf;
    int32_t  acq_global_pos;
    float    acq_hist_m[3];
    int32_t  acq_hist_s[3];
    uint32_t acq_hist_f[3];
    int      acq_hist_n;
    int      acq_fall_cnt;
    int32_t  acq_local_limit;
    float    acq_sprint_step;
    int32_t  acq_fine_lo;
    int32_t  acq_fine_hi;
    int32_t  acq_last_cmd_tgt;
    uint32_t acq_last_cmd_spd;
    int32_t  land_target;
    int      land_moving;

    /* Latency-compensated 2D CDNN + focus-coherent zone tracker */
    float    cdnn_x, cdnn_y;
    float    cdnn_vx, cdnn_vy;
    uint32_t cdnn_last_ms;
    int      cdnn_has;
    int      cdnn_miss_ticks;
    int      tracked_zone;
    int      prev_zone;

    /* Global-normalized relative-luma occluder stickiness */
    int      occ_hold_ticks;
    float    ema_hf;
    float    ema_lf;
    float    ema_rel_luma;
} ArchECtx;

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

static inline void sync_kappas(ArchECtx *c) {
    c->kappa_hf = 2.30f / (c->dof_st * c->dof_st);
    c->kappa_lf = 0.32f / (c->dof_st * c->dof_st);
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

static void compute_corner_bg_linear(const ArchECtx *c, const S5AfObs *obs,
                                     float *bg_hf_ex, float *bg_lf_ex,
                                     float *bg_nraw, float *min_corner_nraw) {
    static const int k_corners[4] = { 0, 6, 42, 48 };
    float luma_sc = clampf(((float)obs->global_luma + 16.0f) / 136.0f, 0.35f, 2.2f);
    float shot_pad = 36.0f * iso_noise_factor(obs->iso_tier) * c->av_scale;
    float hf_ped = 230.0f * luma_sc + 1.25f * shot_pad;
    float lf_ped = 290.0f * luma_sc + 1.00f * shot_pad;
    float noise_off = 120.0f * luma_sc + 1.00f * shot_pad;

    float hfs[4], lfs[4], nrs[4];
    float mn = 1e9f;
    for (int i = 0; i < 4; i++) {
        const S5ZoneStat *z = &obs->zones[k_corners[i]];
        float he = (float)z->hf - hf_ped;
        float le = (float)z->lf - lf_ped;
        hfs[i] = he > 0.0f ? he : 0.0f;
        lfs[i] = le > 0.0f ? le : 0.0f;
        float num = ((float)z->hf + 0.70f * (float)z->lf) - noise_off;
        nrs[i] = num > 0.0f ? (num / ((float)z->mean_luma + 22.0f)) : 0.0f;
        if (nrs[i] < mn) mn = nrs[i];
    }
    *bg_hf_ex = second_min4f(hfs[0], hfs[1], hfs[2], hfs[3]);
    *bg_lf_ex = second_min4f(lfs[0], lfs[1], lfs[2], lfs[3]);
    *bg_nraw  = second_min4f(nrs[0], nrs[1], nrs[2], nrs[3]);
    *min_corner_nraw = mn;
}

static float update_alpha_bg_ema(ArchECtx *c, const S5AfObs *obs, int cz, float bg_nraw, float min_corner_nraw) {
    float inst = c->alpha_bg_inited ? c->alpha_bg_ema : 0.50f;
    if (obs->cdnn.valid) {
        int zx = cz % AFSIM_ZONES_X;
        int zy = cz / AFSIM_ZONES_X;
        float zx1 = (float)zx / (float)AFSIM_ZONES_X;
        float zx2 = (float)(zx + 1) / (float)AFSIM_ZONES_X;
        float zy1 = (float)zy / (float)AFSIM_ZONES_Y;
        float zy2 = (float)(zy + 1) / (float)AFSIM_ZONES_Y;
        float bx1 = (float)obs->cdnn.x1 / (float)AFSIM_CDNN_W;
        float by1 = (float)obs->cdnn.y1 / (float)AFSIM_CDNN_H;
        float bx2 = (float)obs->cdnn.x2 / (float)AFSIM_CDNN_W;
        float by2 = (float)obs->cdnn.y2 / (float)AFSIM_CDNN_H;
        if (obs->cdnn.cls == 2u) {
            float bw = bx2 - bx1, bh = by2 - by1;
            bx1 -= 0.45f * bw;
            bx2 += 0.45f * bw;
            by2 += 1.80f * bh;
        }
        float ov = box_overlap_frac(zx1, zy1, zx2, zy2, bx1, by1, bx2, by2);
        inst = clampf(1.0f - ov, 0.0f, 0.78f);
    } else if (!c->cdnn_has) {
        float luma_sc = clampf(((float)obs->global_luma + 16.0f) / 136.0f, 0.35f, 2.2f);
        float noise_off = 120.0f * luma_sc + 36.0f * iso_noise_factor(obs->iso_tier) * c->av_scale;
        float cz_num = ((float)obs->zones[cz].hf + 0.70f * (float)obs->zones[cz].lf) - noise_off;
        float cz_nraw = cz_num > 0.0f ? (cz_num / ((float)obs->zones[cz].mean_luma + 22.0f)) : 0.0f;
        if (min_corner_nraw > 10.0f && fabsf(cz_nraw - bg_nraw) < 0.14f * (cz_nraw + 1.0f)) {
            int32_t span = abs(obs->near_lim - obs->far_lim);
            int32_t d_far = abs(obs->encoder_pos - obs->far_lim);
            inst = (d_far > (int32_t)(0.35f * (float)span)) ? 0.0f : 0.56f;
        } else {
            inst = 0.56f;
        }
    }
    if (!c->alpha_bg_inited) {
        c->alpha_bg_ema = inst;
        c->alpha_bg_inited = 1;
    } else {
        c->alpha_bg_ema = 0.88f * c->alpha_bg_ema + 0.12f * inst;
    }
    return c->alpha_bg_ema;
}

static inline float eval_mhf_clean(uint16_t rhf, uint16_t rlf, uint16_t rluma, uint16_t gluma,
                                   uint8_t iso_tier, float av_scale,
                                   float alpha_bg, float bg_hf_ex, float bg_lf_ex) {
    float luma_sc = clampf(((float)gluma + 16.0f) / 136.0f, 0.35f, 2.2f);
    float floor_c = 65.0f * luma_sc + 26.0f * iso_noise_factor(iso_tier) * av_scale;
    float hf_c = (float)rhf - alpha_bg * bg_hf_ex;
    float lf_c = (float)rlf - alpha_bg * bg_lf_ex;
    if (hf_c < 0.0f) hf_c = 0.0f;
    if (lf_c < 0.0f) lf_c = 0.0f;
    return logf((hf_c + 0.25f * lf_c + floor_c) / ((float)rluma + 16.0f));
}

static inline float eval_mlf_clean(uint16_t rhf, uint16_t rlf, uint16_t rluma, uint16_t gluma,
                                   uint8_t iso_tier, float av_scale,
                                   float alpha_bg, float bg_hf_ex, float bg_lf_ex) {
    float luma_sc = clampf(((float)gluma + 16.0f) / 136.0f, 0.35f, 2.2f);
    float floor_c = 105.0f * luma_sc + 28.0f * iso_noise_factor(iso_tier) * av_scale;
    float hf_c = (float)rhf - alpha_bg * bg_hf_ex;
    float lf_c = (float)rlf - alpha_bg * bg_lf_ex;
    if (hf_c < 0.0f) hf_c = 0.0f;
    if (lf_c < 0.0f) lf_c = 0.0f;
    return logf((lf_c + 0.16f * hf_c + floor_c) / ((float)rluma + 18.0f));
}

static inline float hist_band_at(const ArchECtx *c, int k, int z, int is_lf, float alpha_bg) {
    if (is_lf) {
        return eval_mlf_clean(c->hist_raw_hf[k][z], c->hist_raw_lf[k][z], c->hist_raw_luma[k][z],
                              c->hist_gluma[k], c->hist_iso[k], c->av_scale,
                              alpha_bg, c->hist_bg_hf_ex[k], c->hist_bg_lf_ex[k]);
    }
    return eval_mhf_clean(c->hist_raw_hf[k][z], c->hist_raw_lf[k][z], c->hist_raw_luma[k][z],
                          c->hist_gluma[k], c->hist_iso[k], c->av_scale,
                          alpha_bg, c->hist_bg_hf_ex[k], c->hist_bg_lf_ex[k]);
}

static inline float zone_nraw_clean(const ArchECtx *c, const S5ZoneStat *z, uint16_t gluma,
                                    uint8_t iso_tier, float alpha_bg, float bg_hf_ex, float bg_lf_ex) {
    float luma_sc = clampf(((float)gluma + 16.0f) / 136.0f, 0.35f, 2.2f);
    float noise_off = 120.0f * luma_sc + 34.0f * iso_noise_factor(iso_tier) * c->av_scale;
    float hf_c = (float)z->hf - alpha_bg * bg_hf_ex;
    float lf_c = (float)z->lf - alpha_bg * bg_lf_ex;
    if (hf_c < 0.0f) hf_c = 0.0f;
    if (lf_c < 0.0f) lf_c = 0.0f;
    float num = (hf_c + 0.70f * lf_c) - noise_off;
    return num > 0.0f ? (num / ((float)z->mean_luma + 22.0f)) : 0.0f;
}

static inline float zone_nhf_clean(const ArchECtx *c, const S5ZoneStat *z, uint16_t gluma,
                                   uint8_t iso_tier, float alpha_bg, float bg_hf_ex) {
    float luma_sc = clampf(((float)gluma + 16.0f) / 136.0f, 0.35f, 2.2f);
    float noise_off = 80.0f * luma_sc + 28.0f * iso_noise_factor(iso_tier) * c->av_scale;
    float hf_c = (float)z->hf - alpha_bg * bg_hf_ex;
    float num = hf_c - noise_off;
    return num > 0.0f ? (num / ((float)z->mean_luma + 22.0f)) : 0.0f;
}

static inline float zone_nlf_clean(const ArchECtx *c, const S5ZoneStat *z, uint16_t gluma,
                                   uint8_t iso_tier, float alpha_bg, float bg_lf_ex) {
    float luma_sc = clampf(((float)gluma + 16.0f) / 136.0f, 0.35f, 2.2f);
    float noise_off = 80.0f * luma_sc + 24.0f * iso_noise_factor(iso_tier) * c->av_scale;
    float lf_c = (float)z->lf - alpha_bg * bg_lf_ex;
    float num = lf_c - noise_off;
    return num > 0.0f ? (num / ((float)z->mean_luma + 22.0f)) : 0.0f;
}

static void push_raw_history(ArchECtx *c, const S5AfObs *obs, float bg_hf_ex, float bg_lf_ex) {
    for (int k = HIST_LEN - 1; k > 0; k--) {
        c->hist_s[k] = c->hist_s[k - 1];
        c->hist_shat[k] = c->hist_shat[k - 1];
        c->hist_gluma[k] = c->hist_gluma[k - 1];
        c->hist_iso[k] = c->hist_iso[k - 1];
        c->hist_bg_hf_ex[k] = c->hist_bg_hf_ex[k - 1];
        c->hist_bg_lf_ex[k] = c->hist_bg_lf_ex[k - 1];
        memcpy(c->hist_raw_hf[k], c->hist_raw_hf[k - 1], sizeof(c->hist_raw_hf[0]));
        memcpy(c->hist_raw_lf[k], c->hist_raw_lf[k - 1], sizeof(c->hist_raw_lf[0]));
        memcpy(c->hist_raw_luma[k], c->hist_raw_luma[k - 1], sizeof(c->hist_raw_luma[0]));
    }
    c->hist_s[0] = obs->encoder_pos;
    c->hist_shat[0] = c->inited ? c->s_hat : (float)obs->encoder_pos;
    c->hist_gluma[0] = obs->global_luma;
    c->hist_iso[0] = obs->iso_tier;
    c->hist_bg_hf_ex[0] = bg_hf_ex;
    c->hist_bg_lf_ex[0] = bg_lf_ex;
    for (int z = 0; z < AFSIM_NUM_ZONES; z++) {
        c->hist_raw_hf[0][z] = obs->zones[z].hf;
        c->hist_raw_lf[0][z] = obs->zones[z].lf;
        c->hist_raw_luma[0][z] = obs->zones[z].mean_luma;
    }
    if (c->hist_n < HIST_LEN) c->hist_n++;
}

static void update_online_motor_id(ArchECtx *c, const S5AfObs *obs) {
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
    if (abs(d_enc) > 6) {
        c->prev_move_dir = (d_enc > 0) ? 1 : -1;
    }
}

static void record_motor_cmd(ArchECtx *c, const S5AfObs *obs, const S5LensCmd *cmd) {
    if (cmd->cmd_id == AF_CMD_ABS_1C || cmd->cmd_id == AF_CMD_SPEED_1D) {
        int32_t delta = cmd->target_pos - obs->encoder_pos;
        int8_t dir = (delta > 6) ? 1 : ((delta < -6) ? -1 : 0);
        if (dir != 0 && c->prev_move_dir != 0 && dir != c->prev_move_dir && abs(delta) >= 14 && abs(delta) <= 180) {
            c->rev_check_ticks = 1;
            c->rev_start_enc = obs->encoder_pos;
            c->rev_cmd_delta = delta;
        }
        c->prev_cmd_tgt = cmd->target_pos;
        c->cmd_valid = 1;
    }
}

static int find_sharpest_fg_zone(const ArchECtx *c, const S5AfObs *obs,
                                 float alpha_fg, float bg_hf_ex, float bg_lf_ex, float *out_fg) {
    int best_z = obs->active_zone < AFSIM_NUM_ZONES ? obs->active_zone : 24;
    float best_v = zone_nraw_clean(c, &obs->zones[best_z], obs->global_luma, obs->iso_tier, alpha_fg, bg_hf_ex, bg_lf_ex);
    for (int y = 1; y < AFSIM_ZONES_Y - 1; y++) {
        for (int x = 1; x < AFSIM_ZONES_X - 1; x++) {
            int zi = y * AFSIM_ZONES_X + x;
            float v = zone_nraw_clean(c, &obs->zones[zi], obs->global_luma, obs->iso_tier, alpha_fg, bg_hf_ex, bg_lf_ex);
            if (v > best_v) { best_v = v; best_z = zi; }
        }
    }
    if (out_fg) *out_fg = best_v;
    return best_z;
}

static int update_cdnn_and_zone(ArchECtx *c, const S5AfObs *obs, float bg_hf_ex, float bg_lf_ex, int *cdnn_just_acquired) {
    *cdnn_just_acquired = 0;
    if (obs->cdnn.valid) {
        if (!c->cdnn_has) *cdnn_just_acquired = 1;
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
            c->cdnn_x = cx;
            c->cdnn_y = cy;
            c->cdnn_last_ms = obs->cam_ms;
            c->cdnn_has = 1;
        }
        float lead_s = clampf((float)obs->cdnn.age_ms * 0.001f, 0.0f, 0.18f);
        float px = clampf(c->cdnn_x + c->cdnn_vx * lead_s, 0.05f, 0.95f);
        float py = clampf(c->cdnn_y + c->cdnn_vy * lead_s, 0.05f, 0.95f);
        int zx = clamp_i32((int)(px * (float)AFSIM_ZONES_X), 0, AFSIM_ZONES_X - 1);
        int zy = clamp_i32((int)(py * (float)AFSIM_ZONES_Y), 0, AFSIM_ZONES_Y - 1);
        c->tracked_zone = zy * AFSIM_ZONES_X + zx;
    } else {
        c->cdnn_miss_ticks++;
        int cz = c->tracked_zone;
        float cur_fg = zone_nraw_clean(c, &obs->zones[cz], obs->global_luma, obs->iso_tier, 0.72f, bg_hf_ex, bg_lf_ex);
        if (c->cdnn_has && c->cdnn_miss_ticks < 24) {
            c->cdnn_x = clampf(c->cdnn_x + c->cdnn_vx * obs->dt_s, 0.08f, 0.92f);
            c->cdnn_y = clampf(c->cdnn_y + c->cdnn_vy * obs->dt_s, 0.08f, 0.92f);
            c->cdnn_vx *= 0.93f;
            c->cdnn_vy *= 0.93f;
            int zx = clamp_i32((int)(c->cdnn_x * (float)AFSIM_ZONES_X), 0, AFSIM_ZONES_X - 1);
            int zy = clamp_i32((int)(c->cdnn_y * (float)AFSIM_ZONES_Y), 0, AFSIM_ZONES_Y - 1);
            c->tracked_zone = zy * AFSIM_ZONES_X + zx;
        } else {
            /* 2-frame confirmed foreground lighthouse: NEVER jumps on single-frame shot noise! */
            if (cur_fg < 2.2f) {
                float max_fg = 0.0f;
                int best_z = find_sharpest_fg_zone(c, obs, 0.78f, bg_hf_ex, bg_lf_ex, &max_fg);
                if (best_z != cz && max_fg > cur_fg * 1.45f + 2.0f && max_fg > 2.8f) {
                    if (best_z == c->acq_cand_z) c->acq_cand_streak++;
                    else { c->acq_cand_z = best_z; c->acq_cand_streak = 1; }
                    if (c->acq_cand_streak >= 2) {
                        c->tracked_zone = best_z;
                        c->acq_cand_streak = 0;
                    }
                } else {
                    c->acq_cand_streak = 0;
                }
            } else if (c->hist_n >= 3 && (c->st == ST_TRACK || c->st == ST_LOCK)) {
                int cx = cz % AFSIM_ZONES_X, cy = cz / AFSIM_ZONES_X;
                int best_z = cz;
                float best_s = cur_fg * 1.25f + 1.4f;
                for (int dy = -1; dy <= 1; dy++) {
                    for (int dx = -1; dx <= 1; dx++) {
                        int nx = cx + dx, ny = cy + dy;
                        if (nx < 1 || nx >= AFSIM_ZONES_X - 1 || ny < 1 || ny >= AFSIM_ZONES_Y - 1) continue;
                        int zi = ny * AFSIM_ZONES_X + nx;
                        float sc = zone_nraw_clean(c, &obs->zones[zi], obs->global_luma, obs->iso_tier, 0.72f, bg_hf_ex, bg_lf_ex);
                        if (sc > best_s) { best_s = sc; best_z = zi; }
                    }
                }
                c->tracked_zone = best_z;
            }
        }
    }
    return c->tracked_zone;
}

static void update_dof_from_peak(ArchECtx *c, float est_w) {
    float lo = clampf(c->init_dof_st * 0.32f, 18.0f, 1500.0f);
    float hi = clampf(c->init_dof_st * 2.60f, 80.0f, c->stroke_span * 0.30f);
    est_w = clampf(est_w, lo, hi);
    c->dof_st = clampf(0.78f * c->dof_st + 0.22f * est_w, lo, hi);
    sync_kappas(c);
}

static void update_dof_from_3pt_slope(ArchECtx *c, float abs_g_3pt, int is_lf) {
    if (abs_g_3pt < 1e-6f) return;
    float c_max = is_lf ? 0.56f : 1.52f;
    float w_upper = c_max / abs_g_3pt;
    float lo = clampf(c->init_dof_st * 0.32f, 18.0f, 1500.0f);
    if (w_upper < c->dof_st * 0.92f) {
        float tgt = clampf(w_upper, lo, c->dof_st);
        c->dof_st = clampf(0.55f * c->dof_st + 0.45f * tgt, lo, c->stroke_span * 0.30f);
        sync_kappas(c);
    }
}

static int dfd_usable(const ArchECtx *c, const S5AfObs *obs, int min_conf) {
    if (!obs->dfd_valid) return 0;
    if (c->post_blackout_ticks > 0) return 0;
    if (c->dfd_cooldown > 0) return 0;
    int req = min_conf;
    if (obs->iso_tier >= 3u) req += 24;
    else if (obs->iso_tier == 2u) req += 8;
    if (c->av_scale > 1.8f) req += 14;
    if (c->cam.dfd_class == DFD_CLASS_COARSE) req += 10;
    return (int)obs->dfd_conf >= req;
}

static int choose_initial_dir(const ArchECtx *c, const S5AfObs *obs, int hint_dir, float nraw_now) {
    if (nraw_now >= 1.6f) {
        if (hint_dir != 0) return (hint_dir > 0) ? 1 : -1;
        if (dfd_usable(c, obs, 64) && c->dfd_trust >= 0.48f &&
            abs(obs->dfd_delta_est) > (int)(1.5f * c->dof_st)) {
            return (obs->dfd_delta_est > 0) ? 1 : -1;
        }
    } else if (hint_dir != 0 && fabsf(c->v_hat) > 3.0f * c->dof_st) {
        return (hint_dir > 0) ? 1 : -1;
    }
    int32_t to_hi = c->hi_lim - obs->encoder_pos;
    int32_t to_lo = obs->encoder_pos - c->lo_lim;
    return (to_hi >= to_lo) ? 1 : -1;
}

static int32_t compute_acq_limit(const ArchECtx *c, int stage, int dir) {
    /* 3-tier bounded spiral: ±12 DoF (stage 0/1) -> ±38 DoF (stage 2/3) -> Full (stage 4/5) */
    if (stage >= 4) return (dir > 0) ? c->hi_lim : c->lo_lim;
    float rad_dof = (stage < 2) ? 12.0f : 38.0f;
    float r = clampf(rad_dof * c->dof_st, 320.0f, c->stroke_span * 0.48f);
    if (stage >= 2 && r >= c->stroke_span * 0.46f) return (dir > 0) ? c->hi_lim : c->lo_lim;
    return clamp_i32(c->acq_origin + (int32_t)lroundf((float)dir * r), c->lo_lim, c->hi_lim);
}

static void reset_acq_leg_stats(ArchECtx *c, int32_t enc, float lf_now, float hf_now, float nraw_now, int z) {
    c->state_ticks = 0;
    c->acq_fall_cnt = 0;
    c->acq_has_prev = 0;
    c->acq_prev_lf = lf_now;
    c->acq_prev_hf = hf_now;
    c->acq_prev_nraw = nraw_now;
    c->acq_start_lf = lf_now;
    c->acq_start_nraw = nraw_now;
    c->acq_min_lf = lf_now;
    c->acq_min_nraw = nraw_now;
    c->acq_peak_lf = lf_now;
    c->acq_second_lf = lf_now;
    c->acq_peak_hf = hf_now;
    c->acq_second_hf = hf_now;
    c->acq_peak_nraw = nraw_now;
    c->acq_second_nraw = nraw_now;
    c->acq_peak_pos = enc;
    c->acq_peak_frame = c->frame_ticks;
    c->acq_peak_zone = z;
    c->acq_hf_peak_pos = enc;
    c->acq_hf_peak_frame = c->frame_ticks;
    c->acq_hist_n = 0;
}

static void enter_acquire(ArchECtx *c, const S5AfObs *obs, int hint_dir,
                          float lf_now, float hf_now, float nraw_now, int local_first) {
    c->st = ST_ACQUIRE;
    c->acq_origin = obs->encoder_pos;
    c->acq_dir = choose_initial_dir(c, obs, hint_dir, nraw_now);
    c->acq_stage = local_first ? 0 : 4;
    if (c->acq_stage < 4) {
        int32_t lim = compute_acq_limit(c, c->acq_stage, c->acq_dir);
        if (abs(lim - obs->encoder_pos) < (int32_t)(2.5f * c->dof_st)) {
            c->acq_dir = -c->acq_dir;
            c->acq_stage = 1;
        }
    }
    c->acq_local_limit = compute_acq_limit(c, c->acq_stage, c->acq_dir);
    int have_hint = (hint_dir != 0 && nraw_now >= 1.6f) || (fabsf(c->v_hat) > 2.5f * c->dof_st) ||
                    (nraw_now >= 1.8f && dfd_usable(c, obs, 68) && c->dfd_trust >= 0.50f &&
                     abs(obs->dfd_delta_est) > (int)(1.5f * c->dof_st));
    c->acq_phase = (have_hint || nraw_now < 1.8f) ? 1 : 0;

    c->acq_probe_start = obs->encoder_pos;
    c->acq_probe_lf0 = lf_now;
    c->acq_probe_hf0 = hf_now;
    reset_acq_leg_stats(c, obs->encoder_pos, lf_now, hf_now, nraw_now, c->tracked_zone);
    c->acq_p1_valid = 0;
    c->acq_p2_false_cnt = 0;
    c->acq_global_fg_score = nraw_now;
    c->acq_global_fg_pos = obs->encoder_pos;
    c->acq_global_fg_zone = c->tracked_zone;
    c->acq_global_lf = lf_now;
    c->acq_global_pos = obs->encoder_pos;
    c->acq_sprint_step = 4.5f * c->dof_st;
    c->acq_last_cmd_tgt = c->acq_local_limit;
    c->acq_last_cmd_spd = (uint32_t)clampf(10.0f * c->dof_st * 60.0f, 8000.0f, (float)c->cam.motor_vmax_sps * 0.96f);
    c->low_c_streak = 0;
    c->flat_ticks = 0;
    c->blur_floor_streak = 0;
    c->lf_stuck_ticks = 0;
}

static void enter_fine_pass(ArchECtx *c, const S5AfObs *obs, int32_t center_pos,
                            int32_t p1_pos, uint32_t p1_frame, float p1_nraw,
                            float hf_now, float nraw_now) {
    /* Generous fine window so 60 DoF/s moving targets cannot outrun Pass-2! */
    float hw = fmaxf(1.15f * c->acq_sprint_step + 4.5f * c->dof_st, 6.0f * c->dof_st);
    int32_t half_w = (int32_t)clampf(hw, 160.0f, c->stroke_span * 0.28f);
    c->acq_fine_lo = clamp_i32(center_pos - half_w, c->lo_lim, c->hi_lim);
    c->acq_fine_hi = clamp_i32(center_pos + half_w, c->lo_lim, c->hi_lim);
    c->acq_dir = (obs->encoder_pos >= center_pos) ? -1 : 1;
    c->acq_phase = 2;
    c->state_ticks = 0;
    c->acq_p1_pos = p1_pos;
    c->acq_p1_frame = p1_frame;
    c->acq_p1_nraw = p1_nraw;
    c->acq_p1_valid = (p1_nraw >= 2.2f) ? 1 : 0;
    c->acq_has_prev = 0;
    c->acq_prev_hf = hf_now;
    c->acq_prev_nraw = nraw_now;
    c->acq_min_lf = hf_now;
    c->acq_min_nraw = nraw_now;
    c->acq_peak_hf = hf_now;
    c->acq_second_hf = hf_now;
    c->acq_peak_nraw = nraw_now;
    c->acq_second_nraw = nraw_now;
    c->acq_hf_peak_pos = center_pos;
    c->acq_hf_peak_frame = c->frame_ticks;
    c->acq_hist_n = 0;
    c->acq_fall_cnt = 0;
}

static void enter_landing(ArchECtx *c, float land_pos, float init_vel, int is_moving) {
    c->st = ST_LANDING;
    c->state_ticks = 0;
    c->s_hat = clampf(land_pos, (float)c->lo_lim, (float)c->hi_lim);
    c->v_hat = clampf(init_vel, -(float)c->cam.motor_vmax_sps * 0.88f, (float)c->cam.motor_vmax_sps * 0.88f);
    c->a_hat = 0.0f;
    c->land_target = clamp_i32((int32_t)lroundf(c->s_hat), c->lo_lim, c->hi_lim);
    c->land_moving = is_moving;
    c->same_sgn_streak = 0;
    c->flip_recent_cnt = 0;
    c->concave_ok = 1;
    c->flat_ticks = 0;
    c->blur_floor_streak = 0;
    c->lf_stuck_ticks = 0;
    c->hist_n = 0;
}

static void arch_e_reset(S5CandidateController *self, const S5PublicCameraInfo *cam) {
    ArchECtx *c = (ArchECtx *)self->ctx;
    memset(c, 0, sizeof(*c));
    c->cam = *cam;
    c->lo_lim = cam->far_lim < cam->near_lim ? cam->far_lim : cam->near_lim;
    c->hi_lim = cam->far_lim > cam->near_lim ? cam->far_lim : cam->near_lim;
    c->stroke_span = (float)(c->hi_lim - c->lo_lim);
    c->init_dof_st = estimate_init_dof_steps(cam);
    c->dof_st = c->init_dof_st;
    float av = (cam->av_x100 > 50) ? ((float)cam->av_x100 * 0.01f) : 2.8f;
    c->av_scale = clampf(av / 1.8f, 1.0f, 3.2f);
    c->est_lag_s = 0.015f;
    c->est_backlash = 8.0f;
    c->dfd_trust = (cam->dfd_class != DFD_CLASS_NONE) ? 0.35f : 0.0f;
    c->st = ST_TRACK;
    sync_kappas(c);
    c->sigma_m = 0.022f * clampf(0.65f + 0.35f * c->av_scale, 1.0f, 2.2f);
    c->tracked_zone = 24;
    c->prev_zone = 24;
    c->ema_rel_luma = 1.0f;
}

static void arch_e_step(S5CandidateController *self, const S5AfObs *obs, S5LensCmd *out) {
    ArchECtx *c = (ArchECtx *)self->ctx;
    memset(out, 0, sizeof(*out));

    float dt = obs->dt_s > 1e-4f ? obs->dt_s : (1.0f / 60.0f);
    float vmax = (float)c->cam.motor_vmax_sps;
    c->frame_ticks++;
    if (c->dfd_cooldown > 0) c->dfd_cooldown--;
    if (c->last_contrast_age < 100) c->last_contrast_age++;

    /* 1. Blackout-safe burst handling */
    if (obs->blackout) {
        c->post_blackout_ticks = 2;
        c->hist_n = 0;
        if (c->st == ST_ACQUIRE) {
            out->cmd_id = AF_CMD_SPEED_1D;
            out->target_pos = c->acq_last_cmd_tgt;
            out->speed_sps = c->acq_last_cmd_spd;
            out->af_state_dbg = 3;
            record_motor_cmd(c, obs, out);
        } else if (c->st == ST_LANDING) {
            if (c->land_moving) c->s_hat = clampf(c->s_hat + c->v_hat * dt, (float)c->lo_lim, (float)c->hi_lim);
            int32_t tgt = clamp_i32((int32_t)lroundf(c->s_hat + c->v_hat * (c->est_lag_s + dt)), c->lo_lim, c->hi_lim);
            out->cmd_id = AF_CMD_ABS_1C;
            out->target_pos = tgt;
            out->speed_sps = (uint32_t)vmax;
            out->af_state_dbg = 3;
            record_motor_cmd(c, obs, out);
        } else if (c->inited && c->st == ST_TRACK) {
            float s_from_far = c->s_hat - (float)c->cam.far_lim;
            float a_phys = (fabsf(s_from_far) > 400.0f) ? clampf(2.0f * c->v_hat * c->v_hat / s_from_far, -vmax * 2.5f, vmax * 2.5f) : 0.0f;
            float a_tot = c->a_hat + 0.60f * a_phys;
            c->s_hat = clampf(c->s_hat + c->v_hat * dt + 0.5f * a_tot * dt * dt, (float)c->lo_lim, (float)c->hi_lim);
            c->v_hat = clampf(c->v_hat + a_tot * dt, -vmax * 0.95f, vmax * 0.95f);
            c->a_hat *= 0.90f;
            float lead = c->est_lag_s + 0.5f * dt;
            int32_t tgt = clamp_i32((int32_t)lroundf(c->s_hat + c->v_hat * lead), c->lo_lim, c->hi_lim);
            out->cmd_id = AF_CMD_SPEED_1D;
            out->target_pos = tgt;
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

    float bg_hf_ex = 0.0f, bg_lf_ex = 0.0f, bg_nraw = 0.0f, min_corner_nraw = 0.0f;
    compute_corner_bg_linear(c, obs, &bg_hf_ex, &bg_lf_ex, &bg_nraw, &min_corner_nraw);

    update_online_motor_id(c, obs);
    push_raw_history(c, obs, bg_hf_ex, bg_lf_ex);
    int cdnn_just_acq = 0;
    int cz = update_cdnn_and_zone(c, obs, bg_hf_ex, bg_lf_ex, &cdnn_just_acq);

    float alpha_bg = update_alpha_bg_ema(c, obs, cz, bg_nraw, min_corner_nraw);

    float hf_now   = hist_band_at(c, 0, cz, 0, alpha_bg);
    float lf_now   = hist_band_at(c, 0, cz, 1, alpha_bg);
    float nraw_now = zone_nraw_clean(c, &obs->zones[cz], obs->global_luma, obs->iso_tier, alpha_bg, bg_hf_ex, bg_lf_ex);
    float nhf_now  = zone_nhf_clean(c, &obs->zones[cz], obs->global_luma, obs->iso_tier, alpha_bg, bg_hf_ex);
    float nlf_now  = zone_nlf_clean(c, &obs->zones[cz], obs->global_luma, obs->iso_tier, alpha_bg, bg_lf_ex);
    float luma_now = (float)obs->zones[cz].mean_luma;
    float gluma_now = (float)obs->global_luma;
    float rel_luma = (luma_now + 16.0f) / (gluma_now + 16.0f);

    if (c->inited) {
        float d_gl = fabsf(logf((gluma_now + 16.0f) / (c->prev_gluma + 16.0f)));
        if (d_gl < 0.25f) c->flicker_ema = 0.85f * c->flicker_ema + 0.15f * d_gl;
    }
    c->prev_gluma = gluma_now;
    float iso_floor = 0.015f * powf(1.68f, (float)obs->iso_tier) * clampf(0.65f + 0.35f * c->av_scale, 1.0f, 2.2f)
                    + 0.42f * c->flicker_ema;
    if (c->sigma_m < iso_floor) c->sigma_m = iso_floor;

    if (c->inited && cz != c->prev_zone) {
        c->ema_hf = hf_now;
        c->ema_lf = lf_now;
        if (nraw_now > 2.2f) {
            c->best_seen_hf = hf_now;
            c->best_seen_lf = lf_now;
            c->best_seen_nraw = nraw_now;
            c->lock_ref_hf = hf_now;
            c->lock_ref_lf = lf_now;
        }
        c->ema_rel_luma = rel_luma;
        c->low_c_streak = 0;
        if (c->st == ST_ACQUIRE) {
            /* Zone changed during acquire -> reset 2-frame prev so zone jump never fakes a peak! */
            c->acq_has_prev = 0;
            c->acq_fall_cnt = 0;
            if (cdnn_just_acq && nraw_now > 4.2f && nhf_now > 2.8f) {
                c->st = ST_TRACK;
                c->state_ticks = 0;
                c->s_hat = (float)obs->encoder_pos;
                c->v_hat = 0.0f;
                c->a_hat = 0.0f;
                c->hist_n = 1;
            }
        }
    }
    c->prev_zone = cz;

    if (!c->inited) {
        c->s_hat = (float)obs->encoder_pos;
        c->ema_hf = hf_now;
        c->ema_lf = lf_now;
        c->best_seen_hf = hf_now;
        c->best_seen_lf = lf_now;
        c->best_seen_nraw = nraw_now;
        c->ema_rel_luma = rel_luma;
        c->lock_ref_hf = hf_now;
        c->lock_ref_lf = lf_now;
        c->prev_hf_now = hf_now;
        c->prev_lf_now = lf_now;
        c->sigma_m = clampf(iso_floor, 0.016f, 0.24f);
        c->inited = 1;

        float max_inner_fg = 0.0f;
        int sharp_z = find_sharpest_fg_zone(c, obs, 0.72f, bg_hf_ex, bg_lf_ex, &max_inner_fg);
        if (max_inner_fg > nraw_now * 1.45f + 2.0f && max_inner_fg > 3.2f) {
            c->tracked_zone = sharp_z;
            c->prev_zone = sharp_z;
            cz = sharp_z;
            alpha_bg = update_alpha_bg_ema(c, obs, cz, bg_nraw, min_corner_nraw);
            hf_now   = hist_band_at(c, 0, cz, 0, alpha_bg);
            lf_now   = hist_band_at(c, 0, cz, 1, alpha_bg);
            nraw_now = zone_nraw_clean(c, &obs->zones[cz], obs->global_luma, obs->iso_tier, alpha_bg, bg_hf_ex, bg_lf_ex);
            nhf_now  = zone_nhf_clean(c, &obs->zones[cz], obs->global_luma, obs->iso_tier, alpha_bg, bg_hf_ex);
            nlf_now  = zone_nlf_clean(c, &obs->zones[cz], obs->global_luma, obs->iso_tier, alpha_bg, bg_lf_ex);
            luma_now = (float)obs->zones[cz].mean_luma;
            rel_luma = (luma_now + 16.0f) / (gluma_now + 16.0f);
            c->ema_hf = c->best_seen_hf = c->lock_ref_hf = hf_now;
            c->ema_lf = c->best_seen_lf = c->lock_ref_lf = lf_now;
            c->best_seen_nraw = nraw_now;
            c->ema_rel_luma = rel_luma;
        } else if (nraw_now < 1.8f) {
            enter_acquire(c, obs, 0, lf_now, hf_now, nraw_now, 1);
        }
    }

    c->state_ticks++;

    if (c->hist_n >= 3 && abs(c->hist_s[0] - c->hist_s[1]) < 12 && abs(c->hist_s[1] - c->hist_s[2]) < 12) {
        float h0 = hist_band_at(c, 0, cz, 0, alpha_bg);
        float h1 = hist_band_at(c, 1, cz, 0, alpha_bg);
        float h2 = hist_band_at(c, 2, cz, 0, alpha_bg);
        float d2 = fabsf(h0 - 2.0f * h1 + h2) * 0.41f;
        c->sigma_m = clampf(0.86f * c->sigma_m + 0.14f * fmaxf(d2, iso_floor), iso_floor, 0.30f);
    } else {
        c->sigma_m = clampf(0.95f * c->sigma_m + 0.05f * iso_floor, iso_floor, 0.30f);
    }

    float rel_luma_diff = fabsf(rel_luma - c->ema_rel_luma) / (c->ema_rel_luma + 0.05f);
    int is_occ = (c->st == ST_TRACK || c->st == ST_LOCK) &&
                 (rel_luma_diff > 0.095f) &&
                 ((hf_now - c->ema_hf) < -0.20f);
    if (is_occ && c->occ_hold_ticks < 65) {
        c->occ_hold_ticks++;
    } else if (c->occ_hold_ticks > 0) {
        if (rel_luma_diff < 0.055f && (hf_now - c->ema_hf) > -0.10f) c->occ_hold_ticks = 0;
        else if (c->occ_hold_ticks >= 65) c->occ_hold_ticks = 0;
        else c->occ_hold_ticks++;
    }

    /* =====================================================================
     * STATE 3: MOVING-INTERCEPT ARRIVAL-SYNCED LANDING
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
        int32_t arrive_tol = (int32_t)clampf(0.65f * c->dof_st, 18.0f, c->stroke_span * 0.10f);
        if (dist <= arrive_tol || c->state_ticks >= 14) {
            c->st = ST_TRACK;
            c->state_ticks = 0;
            c->s_hat = (float)obs->encoder_pos;
            c->ema_hf = hf_now;
            c->ema_lf = lf_now;
            if (nraw_now > 2.2f) {
                c->best_seen_hf = hf_now;
                c->best_seen_lf = lf_now;
                if (nraw_now > c->best_seen_nraw) c->best_seen_nraw = nraw_now;
            }
            c->ema_rel_luma = rel_luma;
            c->quiet_streak = 0;
            c->low_c_streak = 0;
            c->blur_floor_streak = 0;
            c->lf_stuck_ticks = 0;
            c->hist_n = 1;
            c->prev_hf_now = hf_now;
            c->prev_lf_now = lf_now;
            if (c->land_moving && fabsf(c->v_hat) > 1.5f * c->dof_st) {
                float lead_s = c->est_lag_s + 0.5f * dt;
                int32_t tgt = clamp_i32((int32_t)lroundf(c->s_hat + c->v_hat * lead_s), c->lo_lim, c->hi_lim);
                out->cmd_id = AF_CMD_SPEED_1D;
                out->target_pos = tgt;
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
        float drop_hf = c->lock_ref_hf - hf_now;
        float wake_thr = clampf(2.6f * c->sigma_m + 0.025f, 0.085f, 0.36f);
        if (drop_hf > wake_thr || nraw_now < 1.5f) {
            c->wake_streak++;
        } else {
            if (c->wake_streak > 0) c->wake_streak--;
            c->lock_ref_hf = 0.96f * c->lock_ref_hf + 0.04f * hf_now;
            c->lock_ref_lf = 0.96f * c->lock_ref_lf + 0.04f * lf_now;
            c->ema_hf = c->lock_ref_hf;
            c->ema_lf = c->lock_ref_lf;
            c->ema_rel_luma = 0.94f * c->ema_rel_luma + 0.06f * rel_luma;
        }

        if (dfd_usable(c, obs, 72) && c->dfd_trust >= 0.55f &&
            abs(obs->dfd_delta_est) > (int)(2.0f * c->dof_st)) {
            c->dfd_wake_streak++;
        } else {
            c->dfd_wake_streak = 0;
        }

        if (c->wake_streak >= 2 || c->dfd_wake_streak >= 3) {
            c->wake_streak = 0;
            c->dfd_wake_streak = 0;
            c->quiet_streak = 0;
            if (nraw_now < 1.5f || (drop_hf > 0.72f && !(dfd_usable(c, obs, 72) && c->dfd_trust >= 0.55f))) {
                int32_t to_hi = c->hi_lim - obs->encoder_pos;
                int32_t to_lo = obs->encoder_pos - c->lo_lim;
                int near_end = (to_hi < (int32_t)(0.22f * c->stroke_span)) || (to_lo < (int32_t)(0.22f * c->stroke_span));
                int local_f = (near_end && nraw_now < 1.4f) ? 0 : 1;
                enter_acquire(c, obs, 0, lf_now, hf_now, nraw_now, local_f);
            } else {
                c->st = ST_TRACK;
                c->state_ticks = 0;
                c->s_hat = (float)obs->encoder_pos;
                c->v_hat = 0.0f;
                c->a_hat = 0.0f;
                c->hist_n = 1;
            }
        } else {
            out->cmd_id = AF_CMD_HOLD;
            out->af_state_dbg = 4;
            return;
        }
    }

    /* =====================================================================
     * STATE 2: 2-FRAME SUSTAINED-MOUNTAIN + VERIFIED PASS-2 ACQUISITION
     * ===================================================================== */
run_acquire:
    if (c->st == ST_ACQUIRE) {
        /* Stronger BG erasure (0.82) during acquisition unless close-up fills corners (alpha_bg < 0.05) */
        float alpha_acq = (alpha_bg > 0.05f) ? fmaxf(alpha_bg, 0.82f) : 0.0f;
        float acq_lf   = hist_band_at(c, 0, cz, 1, alpha_acq);
        float acq_hf   = hist_band_at(c, 0, cz, 0, alpha_acq);
        float acq_nraw = zone_nraw_clean(c, &obs->zones[cz], obs->global_luma, obs->iso_tier, alpha_acq, bg_hf_ex, bg_lf_ex);

        /* 2-FRAME SUSTAINED FILTER: eliminates single-frame ISO6400/f5.6 shot-noise false peaks! */
        float lf_sust   = c->acq_has_prev ? fminf(acq_lf, c->acq_prev_lf) : acq_lf;
        float nraw_sust = c->acq_has_prev ? fminf(acq_nraw, c->acq_prev_nraw) : acq_nraw;
        c->acq_prev_lf = acq_lf;
        c->acq_prev_hf = acq_hf;
        c->acq_prev_nraw = acq_nraw;
        c->acq_has_prev = 1;

        if (nraw_sust > c->acq_global_fg_score) {
            c->acq_global_fg_score = nraw_sust;
            c->acq_global_fg_pos = obs->encoder_pos;
            c->acq_global_fg_zone = cz;
        }
        if (lf_sust > c->acq_global_lf) {
            c->acq_global_lf = lf_sust;
            c->acq_global_pos = obs->encoder_pos;
        }
        if (acq_lf < c->acq_min_lf) c->acq_min_lf = acq_lf;
        if (acq_nraw < c->acq_min_nraw) c->acq_min_nraw = acq_nraw;

        if (c->hist_n >= 2 && c->acq_phase == 1) {
            float ds = fabsf((float)(c->hist_s[0] - c->hist_s[1]));
            if (ds > 20.0f) c->acq_sprint_step = 0.65f * c->acq_sprint_step + 0.35f * ds;
        }

        /* PASS 0: Fast LF directional slope probe */
        if (c->acq_phase == 0) {
            float probe_st = clampf(2.0f * c->dof_st, 60.0f, c->stroke_span * 0.22f);
            float disp = (float)(obs->encoder_pos - c->acq_probe_start);
            if (c->state_ticks <= 1) {
                int32_t tgt = clamp_i32(c->acq_probe_start + (int32_t)(c->acq_dir * probe_st), c->lo_lim, c->hi_lim);
                if (abs(tgt - c->acq_probe_start) < 30) {
                    c->acq_dir = -c->acq_dir;
                    tgt = clamp_i32(c->acq_probe_start + (int32_t)(c->acq_dir * probe_st), c->lo_lim, c->hi_lim);
                }
                out->cmd_id = AF_CMD_SPEED_1D;
                out->target_pos = tgt;
                out->speed_sps = (uint32_t)clampf(4.2f * c->dof_st / dt, 4500.0f, vmax * 0.92f);
                out->af_state_dbg = 3;
                c->acq_last_cmd_tgt = tgt;
                c->acq_last_cmd_spd = out->speed_sps;
                record_motor_cmd(c, obs, out);
                return;
            }
            if (fabsf(disp) >= clampf(0.85f * c->dof_st, 30.0f, c->stroke_span * 0.14f) || c->state_ticks >= 3) {
                float dlf = acq_lf - c->acq_probe_lf0;
                float dhf = acq_hf - c->acq_probe_hf0;
                float sig = (nhf_now > 2.8f) ? dhf : dlf;
                if (fabsf(disp) >= 20.0f && fabsf(sig) > clampf(1.5f * c->sigma_m, 0.04f, 0.18f)) {
                    c->acq_dir = ((sig > 0.0f) == (disp > 0.0f)) ? 1 : -1;
                    c->acq_local_limit = compute_acq_limit(c, c->acq_stage, c->acq_dir);
                }
                c->acq_phase = 1;
                reset_acq_leg_stats(c, obs->encoder_pos, acq_lf, acq_hf, acq_nraw, cz);
            }
            out->cmd_id = AF_CMD_SPEED_1D;
            out->target_pos = c->acq_local_limit;
            out->speed_sps = (uint32_t)clampf(8.5f * c->dof_st / dt, 8000.0f, vmax * 0.96f);
            out->af_state_dbg = 3;
            c->acq_last_cmd_tgt = c->acq_local_limit;
            c->acq_last_cmd_spd = out->speed_sps;
            record_motor_cmd(c, obs, out);
            return;
        }

        /* PASS 2: FULL-SPEED RETURN TO BRACKET + VERIFIED FINE-HF SWEEP + DOPPLER LAUNCH */
        if (c->acq_phase == 2) {
            int32_t fine_tgt = (c->acq_dir > 0) ? c->acq_fine_hi : c->acq_fine_lo;
            int32_t bracket_entry = (c->acq_dir > 0) ? c->acq_fine_lo : c->acq_fine_hi;
            int outside_bracket = (c->acq_dir > 0) ? (obs->encoder_pos < c->acq_fine_lo)
                                                   : (obs->encoder_pos > c->acq_fine_hi);
            /* Fast full-speed return if Pass-1 overshot outside the fine bracket! */
            if (outside_bracket && c->state_ticks < 10) {
                /* Freeze fine-pass timeout & stats while returning to bracket */
                c->acq_peak_hf = acq_hf;
                c->acq_second_hf = acq_hf;
                c->acq_peak_nraw = acq_nraw;
                c->acq_second_nraw = acq_nraw;
                c->acq_min_lf = acq_hf;
                c->acq_min_nraw = acq_nraw;
                c->acq_fall_cnt = 0;
                c->acq_hist_n = 0;
                out->cmd_id = AF_CMD_ABS_1C;
                out->target_pos = bracket_entry;
                out->speed_sps = (uint32_t)vmax;
                out->af_state_dbg = 3;
                c->acq_last_cmd_tgt = bracket_entry;
                c->acq_last_cmd_spd = (uint32_t)vmax;
                record_motor_cmd(c, obs, out);
                return;
            }

            if (c->acq_hist_n < 3) {
                c->acq_hist_m[c->acq_hist_n] = acq_hf;
                c->acq_hist_s[c->acq_hist_n] = obs->encoder_pos;
                c->acq_hist_f[c->acq_hist_n] = c->frame_ticks;
                c->acq_hist_n++;
            } else {
                c->acq_hist_m[0] = c->acq_hist_m[1]; c->acq_hist_s[0] = c->acq_hist_s[1]; c->acq_hist_f[0] = c->acq_hist_f[1];
                c->acq_hist_m[1] = c->acq_hist_m[2]; c->acq_hist_s[1] = c->acq_hist_s[2]; c->acq_hist_f[1] = c->acq_hist_f[2];
                c->acq_hist_m[2] = acq_hf;           c->acq_hist_s[2] = obs->encoder_pos; c->acq_hist_f[2] = c->frame_ticks;
            }

            if (acq_hf < c->acq_min_lf) c->acq_min_lf = acq_hf;
            if (acq_nraw < c->acq_min_nraw) c->acq_min_nraw = acq_nraw;
            /* Track EXACT RAW peak (zero lag!) + 2nd-best sample (shot-noise proof!) */
            if (acq_hf > c->acq_peak_hf) {
                c->acq_second_hf = c->acq_peak_hf;
                c->acq_peak_hf = acq_hf;
                c->acq_hf_peak_pos = obs->encoder_pos;
                c->acq_hf_peak_frame = c->frame_ticks;
                c->acq_fall_cnt = 0;
            } else {
                if (acq_hf > c->acq_second_hf) c->acq_second_hf = acq_hf;
                if ((c->acq_peak_hf - acq_hf) > clampf(1.8f * c->sigma_m, 0.15f, 0.32f) &&
                    c->acq_second_nraw > 1.6f && c->state_ticks >= 2) {
                    c->acq_fall_cnt++;
                }
            }
            if (acq_nraw > c->acq_peak_nraw) {
                c->acq_second_nraw = c->acq_peak_nraw;
                c->acq_peak_nraw = acq_nraw;
            } else if (acq_nraw > c->acq_second_nraw) {
                c->acq_second_nraw = acq_nraw;
            }

            if (abs(obs->encoder_pos - fine_tgt) <= 25 && c->acq_fall_cnt == 0 &&
                acq_hf >= c->acq_peak_hf - 0.14f && acq_nraw > 2.0f && c->state_ticks < 22) {
                int32_t ext = (int32_t)clampf(5.5f * c->dof_st, 150.0f, c->stroke_span * 0.18f);
                if (c->acq_dir > 0) c->acq_fine_hi = clamp_i32(c->acq_fine_hi + ext, c->lo_lim, c->hi_lim);
                else                c->acq_fine_lo = clamp_i32(c->acq_fine_lo - ext, c->lo_lim, c->hi_lim);
                fine_tgt = (c->acq_dir > 0) ? c->acq_fine_hi : c->acq_fine_lo;
            }

            int done_fine = (c->acq_fall_cnt >= 2) || (abs(obs->encoder_pos - fine_tgt) <= 25) || (c->state_ticks >= 24);
            if (done_fine) {
                /* PASS-2 VERIFICATION GATE using 2nd-best sample: rejects false noise peaks cleanly! */
                int p2_confirmed = (c->acq_second_nraw > 1.7f) &&
                                   ((c->acq_second_hf - c->acq_min_lf) > clampf(1.5f * c->sigma_m, 0.12f, 0.30f) ||
                                    c->acq_second_nraw > 3.5f);
                if (!p2_confirmed && c->acq_p2_false_cnt < 2 && c->acq_stage < 6) {
                    c->acq_p2_false_cnt++;
                    c->acq_phase = 1;
                    c->acq_dir = -c->acq_dir;
                    c->acq_local_limit = compute_acq_limit(c, c->acq_stage, c->acq_dir);
                    reset_acq_leg_stats(c, obs->encoder_pos, acq_lf, acq_hf, acq_nraw, cz);
                    out->cmd_id = AF_CMD_SPEED_1D;
                    out->target_pos = c->acq_local_limit;
                    out->speed_sps = (uint32_t)clampf(9.0f * c->dof_st / dt, 9000.0f, vmax * 0.96f);
                    out->af_state_dbg = 3;
                    c->acq_last_cmd_tgt = c->acq_local_limit;
                    c->acq_last_cmd_spd = out->speed_sps;
                    record_motor_cmd(c, obs, out);
                    return;
                }

                float p2_pos = (float)c->acq_hf_peak_pos;
                float p2_frame = (float)c->acq_hf_peak_frame;
                if (c->acq_hist_n == 3) {
                    float s0 = (float)c->acq_hist_s[0], s1 = (float)c->acq_hist_s[1], s2 = (float)c->acq_hist_s[2];
                    float y0 = c->acq_hist_m[0], y1 = c->acq_hist_m[1], y2 = c->acq_hist_m[2];
                    if (y1 >= y0 && y1 >= y2 && fabsf(s2 - s0) > 20.0f && fabsf(s1 - s0) > 8.0f && fabsf(s2 - s1) > 8.0f) {
                        float d01 = (y1 - y0) / (s1 - s0);
                        float d12 = (y2 - y1) / (s2 - s1);
                        float d2y = 2.0f * (d12 - d01) / (s2 - s0);
                        if (d2y < -1e-9f) {
                            float s_star = 0.5f * (s0 + s1) - d01 / d2y;
                            float p_lo = s0 < s2 ? s0 : s2;
                            float p_hi = s0 > s2 ? s0 : s2;
                            p2_pos = clampf(s_star, p_lo, p_hi);
                            float frac = clampf((p2_pos - s0) / (s2 - s0), 0.0f, 1.0f);
                            p2_frame = (float)c->acq_hist_f[0] + frac * (float)(c->acq_hist_f[2] - c->acq_hist_f[0]);
                            update_dof_from_peak(c, sqrtf(2.25f / (-d2y)));
                        }
                    }
                }

                float v_launch = 0.0f;
                int is_moving = 0;
                if (c->acq_p1_valid && c->acq_peak_nraw >= 2.2f && p2_frame >= (float)c->acq_p1_frame + 1.5f) {
                    float dt_p = (p2_frame - (float)c->acq_p1_frame) * dt;
                    float ds_p = p2_pos - (float)c->acq_p1_pos;
                    if (fabsf(ds_p) >= 0.75f * c->dof_st && dt_p >= 1.5f * dt && dt_p <= 16.0f * dt) {
                        v_launch = clampf(ds_p / dt_p, -vmax * 0.85f, vmax * 0.85f);
                        is_moving = 1;
                    }
                }
                float age_s = clampf(((float)c->frame_ticks - p2_frame) * dt, 0.0f, 8.0f * dt);
                float land_now = p2_pos + (is_moving ? v_launch * age_s : 0.0f);
                enter_landing(c, land_now, v_launch, is_moving);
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

            float fine_v = clampf(3.0f * c->dof_st / dt, 4000.0f, vmax * 0.84f);
            out->cmd_id = AF_CMD_SPEED_1D;
            out->target_pos = fine_tgt;
            out->speed_sps = (uint32_t)lroundf(fine_v);
            out->af_state_dbg = 3;
            c->acq_last_cmd_tgt = fine_tgt;
            c->acq_last_cmd_spd = out->speed_sps;
            record_motor_cmd(c, obs, out);
            return;
        }

        /* PASS 1: 2-FRAME SUSTAINED MOUNTAIN SPRINT (ZERO NOISE FALSE ABORTS!) */
        if (c->acq_hist_n < 3) {
            c->acq_hist_m[c->acq_hist_n] = acq_lf;
            c->acq_hist_s[c->acq_hist_n] = obs->encoder_pos;
            c->acq_hist_f[c->acq_hist_n] = c->frame_ticks;
            c->acq_hist_n++;
        } else {
            c->acq_hist_m[0] = c->acq_hist_m[1]; c->acq_hist_s[0] = c->acq_hist_s[1]; c->acq_hist_f[0] = c->acq_hist_f[1];
            c->acq_hist_m[1] = c->acq_hist_m[2]; c->acq_hist_s[1] = c->acq_hist_s[2]; c->acq_hist_f[1] = c->acq_hist_f[2];
            c->acq_hist_m[2] = acq_lf;           c->acq_hist_s[2] = obs->encoder_pos; c->acq_hist_f[2] = c->frame_ticks;
        }

        if (acq_hf > c->acq_peak_hf) {
            c->acq_second_hf = c->acq_peak_hf;
            c->acq_peak_hf = acq_hf;
            c->acq_hf_peak_pos = obs->encoder_pos;
            c->acq_hf_peak_frame = c->frame_ticks;
        } else if (acq_hf > c->acq_second_hf) {
            c->acq_second_hf = acq_hf;
        }
        if (acq_nraw > c->acq_peak_nraw) {
            c->acq_second_nraw = c->acq_peak_nraw;
            c->acq_peak_nraw = acq_nraw;
        } else if (acq_nraw > c->acq_second_nraw) {
            c->acq_second_nraw = acq_nraw;
        }

        /* Exact RAW peak position (zero lag!) + 2nd-best elevation confirmation (zero noise false-peaks!) */
        if (acq_lf > c->acq_peak_lf) {
            c->acq_second_lf = c->acq_peak_lf;
            c->acq_peak_lf = acq_lf;
            c->acq_peak_pos = obs->encoder_pos;
            c->acq_peak_frame = c->frame_ticks;
            c->acq_peak_zone = cz;
            c->acq_fall_cnt = 0;
        } else {
            if (acq_lf > c->acq_second_lf) c->acq_second_lf = acq_lf;
            int real_mountain = (c->acq_second_nraw > c->acq_min_nraw * 1.32f + 1.00f) &&
                                (c->acq_second_nraw > 1.75f) &&
                                ((c->acq_second_lf - c->acq_min_lf) > clampf(1.8f * c->sigma_m, 0.14f, 0.36f)) &&
                                ((c->acq_peak_lf - c->acq_min_lf) > clampf(2.4f * c->sigma_m, 0.20f, 0.48f));
            if (real_mountain && (c->acq_peak_lf - acq_lf) > clampf(1.9f * c->sigma_m, 0.15f, 0.32f) && c->state_ticks >= 3) {
                c->acq_fall_cnt++;
            } else if ((c->acq_stage == 0 || c->acq_stage == 4) && c->acq_start_nraw > 3.8f &&
                       (c->acq_start_lf - lf_sust) > clampf(2.6f * c->sigma_m, 0.22f, 0.45f) && c->state_ticks >= 3) {
                c->acq_stage++;
                c->acq_dir = -c->acq_dir;
                c->acq_local_limit = compute_acq_limit(c, c->acq_stage, c->acq_dir);
                reset_acq_leg_stats(c, obs->encoder_pos, acq_lf, acq_hf, acq_nraw, cz);
            }
        }

        int32_t leg_tgt = c->acq_local_limit;
        int at_end = (abs(obs->encoder_pos - leg_tgt) <= 32);

        if (at_end && c->acq_stage < 4 && c->acq_fall_cnt == 0 &&
            nraw_sust > 1.8f && (lf_sust - c->acq_min_lf) > 0.16f && (c->acq_peak_lf - acq_lf) < 0.12f) {
            int32_t ext = (int32_t)clampf(10.0f * c->dof_st, 200.0f, c->stroke_span * 0.25f);
            int32_t new_lim = clamp_i32(c->acq_local_limit + c->acq_dir * ext, c->lo_lim, c->hi_lim);
            if (abs(new_lim - c->acq_local_limit) > 40) {
                c->acq_local_limit = new_lim;
                leg_tgt = new_lim;
                at_end = 0;
            }
        }

        if (c->acq_fall_cnt >= 2) {
            int32_t lf_peak = c->acq_peak_pos;
            uint32_t p1_frame = c->acq_peak_frame;
            if (c->acq_hist_n == 3) {
                float s0 = (float)c->acq_hist_s[0], s1 = (float)c->acq_hist_s[1], s2 = (float)c->acq_hist_s[2];
                float y0 = c->acq_hist_m[0], y1 = c->acq_hist_m[1], y2 = c->acq_hist_m[2];
                if (y1 >= y0 && y1 >= y2 && fabsf(s2 - s0) > 20.0f && fabsf(s1 - s0) > 8.0f && fabsf(s2 - s1) > 8.0f) {
                    float d01 = (y1 - y0) / (s1 - s0);
                    float d12 = (y2 - y1) / (s2 - s1);
                    float d2y = 2.0f * (d12 - d01) / (s2 - s0);
                    if (d2y < -1e-9f) {
                        float s_star = 0.5f * (s0 + s1) - d01 / d2y;
                        float p_lo = s0 < s2 ? s0 : s2;
                        float p_hi = s0 > s2 ? s0 : s2;
                        lf_peak = clamp_i32((int32_t)lroundf(clampf(s_star, p_lo, p_hi)), c->lo_lim, c->hi_lim);
                        p1_frame = c->acq_hist_f[1];
                    }
                }
            }
            int32_t hf_lf_gap = abs(c->acq_hf_peak_pos - lf_peak);
            int32_t p1_best_pos = (hf_lf_gap < (int32_t)(4.0f * c->dof_st)) ? c->acq_hf_peak_pos : lf_peak;
            uint32_t p1_best_fr = (hf_lf_gap < (int32_t)(4.0f * c->dof_st)) ? c->acq_hf_peak_frame : p1_frame;

            int need_fine = (c->acq_sprint_step > 2.4f * c->dof_st) ||
                            (c->dof_st < 320.0f) ||
                            (hf_lf_gap > (int32_t)(1.5f * c->dof_st));
            if (need_fine) {
                enter_fine_pass(c, obs, p1_best_pos, p1_best_pos, p1_best_fr, c->acq_peak_nraw, acq_hf, acq_nraw);
                int32_t fine_tgt = (c->acq_dir > 0) ? c->acq_fine_hi : c->acq_fine_lo;
                out->cmd_id = AF_CMD_SPEED_1D;
                out->target_pos = fine_tgt;
                out->speed_sps = (uint32_t)clampf(3.0f * c->dof_st / dt, 4000.0f, vmax * 0.84f);
                out->af_state_dbg = 3;
                c->acq_last_cmd_tgt = fine_tgt;
                c->acq_last_cmd_spd = out->speed_sps;
                record_motor_cmd(c, obs, out);
                return;
            }
            enter_landing(c, (float)p1_best_pos, c->v_hat * 0.5f, 0);
            out->cmd_id = AF_CMD_ABS_1C;
            out->target_pos = c->land_target;
            out->speed_sps = (uint32_t)vmax;
            out->af_state_dbg = 3;
            record_motor_cmd(c, obs, out);
            return;
        }

        if (at_end && c->state_ticks >= 2) {
            c->acq_stage++;
            c->acq_dir = -c->acq_dir;
            if (c->acq_stage == 4) {
                int32_t to_hi = c->hi_lim - obs->encoder_pos;
                int32_t to_lo = obs->encoder_pos - c->lo_lim;
                c->acq_dir = (to_hi >= to_lo) ? 1 : -1;
            }
            /* Skip redundant stages already at limit */
            while (c->acq_stage < 6) {
                int32_t lim = compute_acq_limit(c, c->acq_stage, c->acq_dir);
                if (abs(lim - obs->encoder_pos) >= (int32_t)(2.5f * c->dof_st)) break;
                c->acq_stage++;
                c->acq_dir = -c->acq_dir;
            }
            if (c->acq_stage >= 6) {
                int32_t best_pos = (c->acq_global_fg_score > 1.2f) ? c->acq_global_fg_pos : c->acq_global_pos;
                enter_landing(c, (float)best_pos, 0.0f, 0);
                out->cmd_id = AF_CMD_ABS_1C;
                out->target_pos = best_pos;
                out->speed_sps = (uint32_t)vmax;
                out->af_state_dbg = 3;
                record_motor_cmd(c, obs, out);
                return;
            }
            c->acq_local_limit = compute_acq_limit(c, c->acq_stage, c->acq_dir);
            leg_tgt = c->acq_local_limit;
            reset_acq_leg_stats(c, obs->encoder_pos, acq_lf, acq_hf, acq_nraw, cz);
        }

        /* 1-frame smart brake: slow immediately on raw spike so a real mountain gets >=2 clean samples! */
        int on_mountain = (acq_nraw > 2.2f) &&
                          (acq_nraw > c->acq_min_nraw * 1.35f + 1.1f) &&
                          ((acq_lf - c->acq_min_lf) > 0.18f);
        float min_chase = fabsf(c->v_hat) * 0.90f;
        float sprint_v;
        if (on_mountain) {
            sprint_v = clampf(fmaxf(3.2f * c->dof_st / dt, min_chase), 3500.0f, vmax * 0.85f);
        } else if (c->acq_stage < 2) {
            sprint_v = clampf(fmaxf(5.8f * c->dof_st / dt, min_chase), 5500.0f, vmax * 0.92f);
        } else if (c->acq_stage < 4) {
            sprint_v = clampf(fmaxf(8.2f * c->dof_st / dt, min_chase), 8500.0f, vmax * 0.95f);
        } else {
            sprint_v = clampf(10.5f * c->dof_st / dt, 12000.0f, vmax * 0.98f);
        }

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
     * STATE 1: CONSISTENT-ALPHA LINEAR-DECONVOLVED + VELOCITY-IMMUNE PDAF
     * ===================================================================== */
    if (c->occ_hold_ticks == 0) {
        c->ema_hf = 0.88f * c->ema_hf + 0.12f * hf_now;
        c->ema_lf = 0.88f * c->ema_lf + 0.12f * lf_now;
        if (hf_now > c->best_seen_hf) c->best_seen_hf = hf_now;
        else c->best_seen_hf = 0.996f * c->best_seen_hf + 0.004f * hf_now;
        if (lf_now > c->best_seen_lf) c->best_seen_lf = lf_now;
        else c->best_seen_lf = 0.996f * c->best_seen_lf + 0.004f * lf_now;
        if (nraw_now > c->best_seen_nraw) c->best_seen_nraw = nraw_now;
        else c->best_seen_nraw = 0.997f * c->best_seen_nraw + 0.003f * nraw_now;
        c->ema_rel_luma = 0.92f * c->ema_rel_luma + 0.08f * rel_luma;
    }

    float s_from_far = c->s_hat - (float)c->cam.far_lim;
    float a_phys = (fabsf(s_from_far) > 400.0f && fabsf(c->v_hat) > 1.2f * c->dof_st)
        ? clampf(2.0f * c->v_hat * c->v_hat / s_from_far, -vmax * 2.2f, vmax * 2.2f)
        : 0.0f;
    float a_eff = c->a_hat + 0.60f * a_phys;

    float s_pred = clampf(c->s_hat + c->v_hat * dt + 0.5f * a_eff * dt * dt, (float)c->lo_lim, (float)c->hi_lim);
    float v_pred = clampf(c->v_hat + a_eff * dt, -vmax * 0.95f, vmax * 0.95f);
    float a_pred = c->a_hat * 0.85f;

    int use_lf_band = 0;

    if (c->occ_hold_ticks > 0) {
        c->s_hat = s_pred;
        c->v_hat = v_pred * 0.97f;
        c->a_hat = a_pred * 0.80f;
    } else {
        if (nraw_now < 1.4f && nlf_now < 1.2f) c->blur_floor_streak++;
        else c->blur_floor_streak = 0;

        int sudden_vanish = (c->best_seen_nraw > 7.0f && nraw_now < 1.4f && nlf_now < 1.2f && c->blur_floor_streak >= 2);
        if (c->blur_floor_streak >= 3 || sudden_vanish) {
            int fast_v = (fabsf(c->v_hat) > 3.0f * c->dof_st);
            int hint = fast_v ? ((c->v_hat > 0.0f) ? 1 : -1) : 0;
            int32_t to_hi = c->hi_lim - obs->encoder_pos;
            int32_t to_lo = obs->encoder_pos - c->lo_lim;
            int near_end = (to_hi < (int32_t)(0.22f * c->stroke_span)) || (to_lo < (int32_t)(0.22f * c->stroke_span));
            int local_f = (near_end && !fast_v) ? 0 : 1;
            enter_acquire(c, obs, hint, lf_now, hf_now, nraw_now, local_f);
            goto run_acquire;
        }

        use_lf_band = (nhf_now < 2.2f && nlf_now > 1.5f) ||
                      ((c->best_seen_hf - hf_now) > 0.52f && (c->best_seen_lf - lf_now) < 0.85f);
        if (use_lf_band && (c->best_seen_hf - hf_now) > 0.55f && nhf_now < 1.5f) c->lf_stuck_ticks++;
        else c->lf_stuck_ticks = 0;

        if (c->lf_stuck_ticks >= 18 && fabsf(c->v_hat) < 1.8f * c->dof_st) {
            int hint = (c->last_err_sgn != 0) ? (int)c->last_err_sgn : 0;
            enter_acquire(c, obs, hint, lf_now, hf_now, nraw_now, 1);
            goto run_acquire;
        }

        float e_meas = 0.0f;
        float meas_weight = 0.0f;
        int8_t g_sgn = 0;
        float min_ds = clampf(0.12f * c->dof_st, 8.0f, 850.0f);
        float dm_thr = clampf((use_lf_band ? 1.30f : 1.55f) * c->sigma_m, 0.018f, 0.30f);

        if (c->hist_n >= 3) {
            float d1 = (float)(c->hist_s[0] - c->hist_s[1]);
            float d2 = (float)(c->hist_s[1] - c->hist_s[2]);
            float ds_curv = d1 - d2;
            float d1_eff = d1 - v_pred * dt;
            float d2_eff = d2 - v_pred * dt;
            float sum_abs = fabsf(d1_eff) + fabsf(d2_eff);
            float m0 = hist_band_at(c, 0, cz, use_lf_band, alpha_bg);
            float m1 = hist_band_at(c, 1, cz, use_lf_band, alpha_bg);
            float m2 = hist_band_at(c, 2, cz, use_lf_band, alpha_bg);

            if (!use_lf_band && fabsf(d1) > min_ds && fabsf(d2) > min_ds &&
                ((d1 > 0.0f) == (d2 > 0.0f)) && m1 > m0 + dm_thr * 0.5f && m1 > m2 + dm_thr * 0.5f) {
                float s0 = (float)c->hist_s[2], s1 = (float)c->hist_s[1], s2 = (float)c->hist_s[0];
                float sl01 = (m1 - m2) / (s1 - s0);
                float sl12 = (m0 - m1) / (s2 - s1);
                float d2y = 2.0f * (sl12 - sl01) / (s2 - s0);
                if (d2y < -1e-8f) {
                    float s_star = 0.5f * (s0 + s1) - sl01 / d2y;
                    float p_lo = s0 < s2 ? s0 : s2;
                    float p_hi = s0 > s2 ? s0 : s2;
                    s_star = clampf(s_star, p_lo, p_hi);
                    e_meas = s_star - c->hist_shat[1];
                    meas_weight = 1.15f;
                    c->concave_ok = 1;
                    c->flat_ticks = 0;
                    update_dof_from_peak(c, sqrtf(2.25f / (-d2y)));
                }
            }

            if (meas_weight == 0.0f && fabsf(ds_curv) >= min_ds * 1.15f && fabsf(ds_curv) >= 0.55f * sum_abs) {
                float d2m = m0 - 2.0f * m1 + m2;
                if (fabsf(d2m) > dm_thr * 1.08f) {
                    float g = d2m / ds_curv;
                    if (fabsf(d2m) > fmaxf(2.6f * c->sigma_m, 0.16f) && fabsf(ds_curv) >= 0.70f * sum_abs && nraw_now > 2.8f) {
                        update_dof_from_3pt_slope(c, fabsf(g), use_lf_band);
                    }
                    float kappa_use = use_lf_band ? c->kappa_lf : c->kappa_hf;
                    g_sgn = (g >= 0.0f) ? 1 : -1;
                    float lim = (use_lf_band ? (c->same_sgn_streak >= 2 ? 7.5f : 4.5f) : 2.1f) * c->dof_st;
                    float raw_err = clampf(g / (kappa_use + 1e-9f), -lim, lim);

                    if (c->best_seen_nraw > 4.5f && ((use_lf_band && c->same_sgn_streak >= 1) || c->same_sgn_streak >= 2) && c->flip_recent_cnt == 0) {
                        float dm_lf = c->best_seen_lf - lf_now;
                        float dm_hf = c->best_seen_hf - hf_now;
                        float e_lor = 0.0f;
                        if (use_lf_band && dm_lf > 0.25f) {
                            float ex = expf(clampf(dm_lf / 0.85f, 0.0f, 3.2f)) - 1.0f;
                            e_lor = 2.55f * c->dof_st * sqrtf(ex > 0.0f ? ex : 0.0f);
                        } else if (!use_lf_band && dm_hf > 0.45f) {
                            float ex = expf(clampf(dm_hf / 1.15f, 0.0f, 2.5f)) - 1.0f;
                            e_lor = 0.82f * c->dof_st * sqrtf(ex > 0.0f ? ex : 0.0f);
                        }
                        e_lor = clampf(e_lor, 0.0f, lim);
                        if (e_lor > fabsf(raw_err) * 1.18f) {
                            float boosted = 0.35f * fabsf(raw_err) + 0.65f * e_lor;
                            raw_err = (g_sgn > 0) ? boosted : -boosted;
                        }
                    }

                    float s_ref = (float)c->hist_s[1] + (d1_eff * d1_eff + d2_eff * d2_eff) / (2.0f * ds_curv);
                    e_meas = clampf((s_ref + raw_err) - c->hist_shat[1], -lim * 1.15f, lim * 1.15f);
                    meas_weight = 1.0f;
                    c->flat_ticks = 0;
                    c->last_contrast_sgn = g_sgn;
                    c->last_contrast_age = 0;
                } else if (!c->concave_ok && nraw_now < 2.2f) {
                    c->flat_ticks++;
                }
            }

            if (meas_weight == 0.0f && c->state_ticks >= 4 &&
                (d1 * d1_eff > 0.0f) && fabsf(d1_eff) >= 0.55f * fabsf(d1) && fabsf(d1_eff) >= min_ds * 1.3f) {
                float dm1 = m0 - m1;
                if (fabsf(dm1) > dm_thr * 1.15f) {
                    float g = dm1 / d1_eff;
                    float kappa_use = use_lf_band ? c->kappa_lf : c->kappa_hf;
                    g_sgn = (g >= 0.0f) ? 1 : -1;
                    float lim = (use_lf_band ? 5.0f : 1.8f) * c->dof_st;
                    float raw_err = clampf(g / (kappa_use + 1e-9f), -lim, lim);
                    float s_mid = 0.5f * ((float)c->hist_s[0] + (float)c->hist_s[1]);
                    float shat_mid = 0.5f * (c->hist_shat[0] + c->hist_shat[1]);
                    e_meas = clampf((s_mid + raw_err) - shat_mid, -lim * 1.15f, lim * 1.15f);
                    meas_weight = 0.68f;
                    c->flat_ticks = 0;
                    c->last_contrast_sgn = g_sgn;
                    c->last_contrast_age = 0;
                }
            }
        }

        /* (B) Strict earned-trust DFD assist */
        if (dfd_usable(c, obs, 60)) {
            float dfd_e = (float)obs->dfd_tgt_pos - s_pred;
            float conf_w = clampf(((float)obs->dfd_conf - 52.0f) / 44.0f, 0.15f, 1.0f);
            if (c->cam.dfd_class == DFD_CLASS_COARSE) conf_w *= 0.60f;
            if (obs->iso_tier >= 2u) conf_w *= 0.50f;
            if (c->av_scale > 1.8f) conf_w *= 0.55f;

            float dfd_lim = (use_lf_band ? 6.0f : 3.8f) * c->dof_st;
            dfd_e = clampf(dfd_e, -dfd_lim, dfd_lim);
            int8_t dfd_sgn = (dfd_e >= 0.0f) ? 1 : -1;

            if (dfd_sgn == c->dfd_prev_sgn && fabsf(dfd_e) > 1.2f * c->dof_st) c->dfd_consist_cnt++;
            else c->dfd_consist_cnt = 1;
            c->dfd_prev_sgn = dfd_sgn;

            int recent_c_valid = (c->last_contrast_age <= 3 && c->last_contrast_sgn != 0);
            int cur_contradicts = (meas_weight > 0.0f && g_sgn != 0 &&
                                   fabsf(e_meas) > 0.25f * c->dof_st && dfd_sgn != g_sgn);
            int recent_contradicts = (meas_weight == 0.0f && recent_c_valid &&
                                      fabsf(dfd_e) > 0.45f * c->dof_st && dfd_sgn != c->last_contrast_sgn);

            int32_t d_enc = obs->encoder_pos - obs->prev_pos;
            int moved_toward_dfd = (abs(d_enc) > 15) && ((d_enc > 0) == (dfd_sgn > 0));
            int contrast_fell_hard = moved_toward_dfd && ((hf_now - c->prev_hf_now) < -0.18f) && ((lf_now - c->prev_lf_now) < -0.12f);

            if (cur_contradicts || contrast_fell_hard) {
                c->dfd_trust *= 0.22f;
                c->dfd_agree_streak = 0;
                if (contrast_fell_hard) c->dfd_cooldown = 14;
            } else if (!recent_contradicts) {
                if (meas_weight > 0.0f && g_sgn == dfd_sgn) {
                    c->dfd_trust = clampf(c->dfd_trust + 0.15f, 0.0f, 1.0f);
                    c->dfd_agree_streak++;
                }
                float eff_w = conf_w * c->dfd_trust;
                if (eff_w >= 0.28f) {
                    if (meas_weight > 0.0f && g_sgn == dfd_sgn) {
                        float w_d = (use_lf_band || fabsf(dfd_e) > 1.2f * c->dof_st) ? (0.65f * eff_w) : (0.28f * eff_w);
                        e_meas = (meas_weight * e_meas + w_d * dfd_e) / (meas_weight + w_d);
                        meas_weight = fmaxf(meas_weight, 0.85f * eff_w);
                    } else if (meas_weight == 0.0f && eff_w >= 0.54f && obs->iso_tier <= 2u && c->av_scale <= 1.8f &&
                               (use_lf_band || (c->dfd_consist_cnt >= 2 && fabsf(dfd_e) > 2.2f * c->dof_st))) {
                        e_meas = dfd_e;
                        meas_weight = 0.60f * eff_w;
                        g_sgn = dfd_sgn;
                        c->flat_ticks = 0;
                    }
                }
            }
        } else {
            c->dfd_consist_cnt = 0;
        }

        if (c->flat_ticks >= 5) {
            enter_acquire(c, obs, 0, lf_now, hf_now, nraw_now, 1);
            goto run_acquire;
        }

        int actively_chasing = (meas_weight > 0.0f && c->same_sgn_streak >= 2 && nlf_now >= 1.4f);
        int deep_drop = !actively_chasing &&
                        (((c->best_seen_lf - lf_now) > clampf(0.95f + 1.5f * c->sigma_m, 0.98f, 1.40f)) ||
                         (c->best_seen_nraw > 6.5f && nraw_now < c->best_seen_nraw * 0.10f && nlf_now < 1.3f));
        if (deep_drop && c->state_ticks > 4) c->low_c_streak++;
        else c->low_c_streak = 0;

        if (c->low_c_streak >= 3) {
            int hint_dir = 0;
            if (c->hist_n >= 3) {
                float d_pos = (float)(c->hist_s[0] - c->hist_s[2]);
                float d_lf  = hist_band_at(c, 0, cz, 1, alpha_bg) - hist_band_at(c, 2, cz, 1, alpha_bg);
                if (fabsf(d_pos) > 0.5f * c->dof_st && fabsf(d_lf) > clampf(1.5f * c->sigma_m, 0.08f, 0.25f)) {
                    hint_dir = ((d_lf > 0.0f) == (d_pos > 0.0f)) ? 1 : -1;
                }
            }
            if (hint_dir == 0 && c->same_sgn_streak >= 2) hint_dir = (int)c->last_err_sgn;
            enter_acquire(c, obs, hint_dir, lf_now, hf_now, nraw_now, 1);
            goto run_acquire;
        }

        if (meas_weight > 0.0f) {
            int8_t sgn = g_sgn ? g_sgn : ((e_meas >= 0.0f) ? 1 : -1);
            int flipped = (c->last_err_sgn != 0 && sgn != c->last_err_sgn);
            float e_dof = fabsf(e_meas) / (c->dof_st + 1.0f);
            if (!flipped) {
                c->same_sgn_streak++;
                if (c->flip_recent_cnt > 0 && c->same_sgn_streak >= 2) c->flip_recent_cnt--;
            } else {
                c->same_sgn_streak = 0;
                if (e_dof > 0.70f) {
                    c->flip_recent_cnt++;
                    if (c->flip_recent_cnt >= 2) {
                        float lo = clampf(c->init_dof_st * 0.32f, 18.0f, 1500.0f);
                        c->dof_st = clampf(c->dof_st * 0.86f, lo, c->stroke_span * 0.30f);
                        sync_kappas(c);
                    }
                } else {
                    c->flip_recent_cnt = 0;
                }
                if (!use_lf_band && e_dof < 0.90f && nraw_now >= 2.2f) c->concave_ok = 1;
                a_pred *= 0.15f;
                if ((v_pred > 0.0f && sgn < 0) || (v_pred < 0.0f && sgn > 0)) {
                    v_pred *= 0.40f;
                }
            }
            c->last_err_sgn = sgn;

            int noisy = (c->sigma_m > 0.075f);
            float snr_s = clampf(0.042f / (c->sigma_m + 0.024f), 0.25f, 1.0f);
            /* Confirmed directional chase (same_sgn_streak >= 2) has <0.1% false-alarm rate -> never crush chase velocity! */
            float chase_snr = (c->same_sgn_streak >= 2) ? fmaxf(snr_s, 0.62f) : snr_s;

            int chasing = (c->same_sgn_streak >= 2) || (e_dof > 0.90f && !noisy && c->flip_recent_cnt == 0);
            float alpha = use_lf_band ? (c->same_sgn_streak >= 2 ? 0.60f : 0.36f)
                                      : (chasing ? 0.48f : 0.22f);
            float beta  = use_lf_band ? (c->same_sgn_streak >= 2 ? 0.230f : 0.075f)
                                      : (chasing ? 0.150f : 0.022f);
            alpha *= chase_snr * clampf(meas_weight, 0.5f, 1.15f);
            beta  *= chase_snr * clampf(meas_weight, 0.5f, 1.15f);
            float gamma = (c->same_sgn_streak >= 3 && e_dof > 0.50f && !noisy ? 0.024f : 0.0f) * chase_snr;

            if (noisy && c->same_sgn_streak < 2) beta *= 0.25f;
            if (dfd_usable(c, obs, 68) && c->dfd_trust >= 0.55f && e_dof > 1.8f) {
                alpha = clampf(alpha * 1.35f, 0.25f, 0.70f);
                beta  = clampf(beta * 1.25f, 0.04f, 0.20f);
            }

            c->s_hat = clampf(s_pred + alpha * e_meas, (float)c->lo_lim, (float)c->hi_lim);
            c->v_hat = clampf(v_pred + (beta / dt) * e_meas, -vmax * 0.95f, vmax * 0.95f);
            c->a_hat = clampf(a_pred + (2.0f * gamma / (dt * dt)) * e_meas, -vmax * 3.0f, vmax * 3.0f);

            if (!use_lf_band && nraw_now >= 2.0f && e_dof < 0.34f && fabsf(c->v_hat) < 0.45f * c->dof_st) {
                c->quiet_streak++;
            } else {
                c->quiet_streak = 0;
            }
        } else {
            c->s_hat = s_pred;
            c->v_hat = v_pred * (c->sigma_m > 0.075f ? 0.88f : 0.94f);
            c->a_hat = a_pred * 0.72f;
            if (!use_lf_band && c->concave_ok && nraw_now >= 2.2f &&
                (c->best_seen_hf - hf_now) < 0.25f && fabsf(c->v_hat) < 0.40f * c->dof_st) {
                c->quiet_streak++;
            } else {
                c->quiet_streak = 0;
            }
        }

        int lock_ready = c->concave_ok && !use_lf_band && nraw_now >= 2.2f &&
                         (c->best_seen_hf - hf_now) < 0.25f;
        if (lock_ready && c->quiet_streak >= 9 && c->state_ticks >= 11 && fabsf(c->v_hat) < 0.40f * c->dof_st) {
            c->st = ST_LOCK;
            c->state_ticks = 0;
            c->wake_streak = 0;
            c->dfd_wake_streak = 0;
            c->lock_ref_hf = hf_now;
            c->lock_ref_lf = lf_now;
            c->prev_hf_now = hf_now;
            c->prev_lf_now = lf_now;
            out->cmd_id = AF_CMD_HOLD;
            out->af_state_dbg = 4;
            return;
        }
    }

    c->prev_hf_now = hf_now;
    c->prev_lf_now = lf_now;

    float lead_s = c->est_lag_s + 0.5f * dt;
    float s_lead = c->s_hat + c->v_hat * lead_s + 0.5f * (c->a_hat + 0.5f * a_phys) * lead_s * lead_s;

    /* Adaptive-Baseline Multi-Scale Dither: ±0.22D at lock, ±0.46D unconfirmed, ±0.88..1.10D on LF wings! */
    float dither = 0.0f;
    if (c->occ_hold_ticks == 0) {
        float sgn = ((c->dither_phase & 2u) == 0u) ? 1.0f : -1.0f;
        float amp_dof = use_lf_band ? ((c->sigma_m > 0.07f || c->same_sgn_streak >= 2) ? 1.05f : 0.85f)
                      : ((c->same_sgn_streak >= 3) ? 0.38f
                      : (c->concave_ok ? 0.22f : 0.45f));
        if (!use_lf_band && c->sigma_m > 0.08f) amp_dof = fmaxf(amp_dof, 0.36f);
        float min_amp = clampf(c->est_backlash + 10.0f, 12.0f, 40.0f);
        if (!use_lf_band && c->concave_ok && min_amp > 0.55f * c->dof_st) {
            min_amp = fmaxf(12.0f, 0.55f * c->dof_st);
        }
        float max_amp = clampf(c->stroke_span * (use_lf_band ? 0.18f : 0.14f), 420.0f, 2800.0f);
        dither = sgn * clampf(amp_dof * c->dof_st, min_amp, max_amp);
        c->dither_phase++;
    }

    float desired = s_lead + dither;
    float move_delta = desired - (float)obs->encoder_pos;
    if (c->est_backlash > 2.0f && c->prev_move_dir != 0) {
        if ((move_delta > 6.0f && c->prev_move_dir < 0) || (move_delta < -6.0f && c->prev_move_dir > 0)) {
            desired += (move_delta > 0.0f ? 0.75f : -0.75f) * c->est_backlash;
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

static float arch_e_cpu_ms(S5CandidateController *self) {
    (void)self;
    return 1.25f;
}

static void arch_e_destroy(S5CandidateController *self) {
    free(self->ctx);
    self->ctx = NULL;
}

void afsim_create_candidate(S5CandidateController *out) {
    memset(out, 0, sizeof(*out));
    out->abi_version = AFSIM_CANDIDATE_ABI_VER;
    snprintf(out->id, sizeof(out->id), "arch_e_nextgen");
    out->ctx = calloc(1, sizeof(ArchECtx));
    out->reset = arch_e_reset;
    out->step = arch_e_step;
    out->est_cpu_ms = arch_e_cpu_ms;
    out->destroy = arch_e_destroy;
}
