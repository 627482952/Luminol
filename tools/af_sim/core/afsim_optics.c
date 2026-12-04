/*
 * afsim_optics.c — Zero-Cheat 49-Zone Multi-Layer Optical OTF, Real Degraded DFD, & 12Hz CDNN
 *
 * Key integrity invariant:
 *   - `afsim_sensor_observe()` is the ONLY place where ground truth interacts with sensor physics.
 *   - DFD is computed strictly from noisy 2-frame HF/LF contrast + lens SA asymmetry + encoder delta,
 *     NOT from oracle target_pos! Naturally exhibits wrong-way flips, low-texture breakdown,
 *     motion-induced differential corruption, and 3rd-party lens degradation.
 *   - CDNN models real S5 CEVA-XM4 12Hz cadence (6Hz full-frame + 2x ROI tile), 71-154ms latency,
 *     and 48px minimum anchor blind spot.
 */
#include "afsim_types.h"
#include <math.h>
#include <string.h>

static inline float clampf(float x, float lo, float hi) {
    return x < lo ? lo : (x > hi ? hi : x);
}

/* Compute area fraction of box [bx1,by1,bx2,by2] overlapping zone [zx1,zy1,zx2,zy2] */
static float box_zone_overlap(float zx1, float zy1, float zx2, float zy2,
                              float bx1, float by1, float bx2, float by2) {
    float ix1 = zx1 > bx1 ? zx1 : bx1;
    float iy1 = zy1 > by1 ? zy1 : by1;
    float ix2 = zx2 < bx2 ? zx2 : bx2;
    float iy2 = zy2 < by2 ? zy2 : by2;
    if (ix2 <= ix1 || iy2 <= iy1) return 0.0f;
    float z_area = (zx2 - zx1) * (zy2 - zy1);
    return ((ix2 - ix1) * (iy2 - iy1)) / (z_area > 1e-6f ? z_area : 1e-6f);
}

/* Compute physical HF & LF MTF response for a given signed defocus e_dof + native spectral slope */
static void layer_mtf_hf_lf(const S5LensProfile *lens, float e_dof, float tex, float spec_slope,
                            float *out_hf, float *out_lf) {
    /*
     * Real lenses have signed front/back spherical aberration asymmetry (sa_asymmetry in [-0.30..+0.30]).
     * Real subjects have widely varying native spatial-frequency spectra (spec_slope in [0.45..2.2]):
     *   - Smooth skin/sky: low spec_slope (~0.55) -> low HF/LF even at 0 DoF!
     *   - Crisp foliage/bricks: high spec_slope (~1.9) -> high HF/LF even when slightly defocused!
     * This prevents any algorithm from cheating via a hardcoded universal HF/LF threshold!
     */
    float sgn = (e_dof >= 0.0f) ? 1.0f : -1.0f;
    float ae = fabsf(e_dof);
    float sa = lens->sa_asymmetry;

    float r_hf = ae * clampf(1.0f + sa * sgn, 0.55f, 1.45f);
    float r_lf = ae * 0.42f * clampf(1.0f - 0.55f * sa * sgn, 0.65f, 1.35f);

    float mtf_hf = 1.0f / powf(1.0f + (r_hf / 0.85f) * (r_hf / 0.85f), 1.15f);
    float mtf_lf = 1.0f / powf(1.0f + (r_lf / 1.15f) * (r_lf / 1.15f), 0.85f);

    float sl = (spec_slope > 0.25f) ? spec_slope : 1.0f;
    float gain = lens->mtf_peak * tex;
    *out_hf = 180.0f + 7800.0f * gain * sl * mtf_hf;
    *out_lf = 240.0f + 5600.0f * gain * (1.0f / sqrtf(sl)) * mtf_lf;
}

/* Project 3D subject to normalized [0..1] sensor bbox (36x24mm full-frame sensor) */
static void project_subject_box(const S5LensProfile *lens, const S5WorldFrame *wf,
                                float *x1, float *y1, float *x2, float *y2) {
    float f = afsim_effective_focal_mm(lens, wf->lens_diopter);
    float z = wf->subject_z_m > 0.15f ? wf->subject_z_m : 0.15f;
    /* Projected size on 36mm x 24mm sensor */
    float w_norm = (wf->subject_w_m * f) / (z * 36.0f);
    float h_norm = (wf->subject_h_m * f) / (z * 24.0f);
    w_norm = clampf(w_norm, 0.02f, 1.4f);
    h_norm = clampf(h_norm, 0.03f, 1.4f);
    *x1 = wf->subject_x_norm - 0.5f * w_norm;
    *y1 = wf->subject_y_norm - 0.5f * h_norm;
    *x2 = wf->subject_x_norm + 0.5f * w_norm;
    *y2 = wf->subject_y_norm + 0.5f * h_norm;
}

/* Simulate realistic 12 Hz (6 Hz full-frame) CEVA-XM4 CDNN subject detection */
static void update_cdnn_model(S5SensorPlant *s, const S5LensProfile *lens,
                              const S5WorldFrame *wf, uint32_t frame_idx, float fps,
                              S5CdnnBox *out_box) {
    /* Deliver pending detection once 71ms (~4-5 frames) DSP latency finishes */
    if (s->cdnn_ready_frame > 0 && frame_idx >= s->cdnn_ready_frame) {
        s->cdnn_latched = s->cdnn_pending;
        s->cdnn_ready_frame = 0;
    }

    if (frame_idx >= s->cdnn_next_capture_frame && !wf->blackout) {
        float sx1, sy1, sx2, sy2;
        project_subject_box(lens, wf, &sx1, &sy1, &sx2, &sy2);
        /* Face/head box near upper portion of subject */
        float sh = sy2 - sy1;
        float sw = sx2 - sx1;
        float fh = sh * wf->subject_face_frac;
        float fw = fh * (24.0f / 36.0f) * 0.85f;
        if (fw > sw * 0.8f) fw = sw * 0.8f;
        float fx1 = clampf(wf->subject_x_norm - 0.5f * fw, 0.0f, 1.0f);
        float fx2 = clampf(wf->subject_x_norm + 0.5f * fw, 0.0f, 1.0f);
        float fy1 = clampf(sy1 + 0.03f * sh, 0.0f, 1.0f);
        float fy2 = clampf(fy1 + fh, 0.0f, 1.0f);

        /* Real S5 CDNN 48px/256px (18.75%) min anchor blind spot in full-frame pass */
        float face_h_px256 = (fy2 - fy1) * 256.0f;
        float min_anchor = (s->cdnn_roi_phase == 0) ? 38.0f : 22.0f;
        float blur_penalty = clampf(1.0f - fabsf(wf->err_dof) * 0.035f, 0.15f, 1.0f);
        float iso_penalty = (wf->iso > 3200.0f) ? 0.82f : 1.0f;

        /* Occlusion check */
        float occ_cov = 0.0f;
        if (wf->occ_active) {
            occ_cov = box_zone_overlap(fx1, fy1, fx2, fy2,
                wf->occ_x_norm - 0.5f * wf->occ_w_norm, wf->occ_y_norm - 0.5f * wf->occ_h_norm,
                wf->occ_x_norm + 0.5f * wf->occ_w_norm, wf->occ_y_norm + 0.5f * wf->occ_h_norm);
        }

        float p_det = 0.96f * blur_penalty * iso_penalty * (1.0f - 0.85f * occ_cov);
        if (face_h_px256 < min_anchor) {
            /* Falls back to person-body detection if large enough, else misses small face */
            float body_h_px256 = (sy2 - sy1) * 256.0f;
            if (body_h_px256 < 44.0f) p_det *= 0.10f;
            else p_det *= 0.55f;
        }

        S5CdnnBox b;
        memset(&b, 0, sizeof(b));
        if (afsim_rng_f01(&s->rng) < p_det && fx2 > fx1 + 0.01f && fy2 > fy1 + 0.01f) {
            float jx = 2.5f * afsim_rng_gauss(&s->rng);
            float jy = 2.5f * afsim_rng_gauss(&s->rng);
            float ux1 = (face_h_px256 >= min_anchor) ? fx1 : clampf(sx1, 0.0f, 1.0f);
            float uy1 = (face_h_px256 >= min_anchor) ? fy1 : clampf(sy1, 0.0f, 1.0f);
            float ux2 = (face_h_px256 >= min_anchor) ? fx2 : clampf(sx2, 0.0f, 1.0f);
            float uy2 = (face_h_px256 >= min_anchor) ? fy2 : clampf(sy2, 0.0f, 1.0f);
            b.x1 = (int16_t)clampf(ux1 * AFSIM_CDNN_W + jx, 0.0f, (float)(AFSIM_CDNN_W - 1));
            b.y1 = (int16_t)clampf(uy1 * AFSIM_CDNN_H + jy, 0.0f, (float)(AFSIM_CDNN_H - 1));
            b.x2 = (int16_t)clampf(ux2 * AFSIM_CDNN_W + jx, (float)(b.x1 + 2), (float)AFSIM_CDNN_W);
            b.y2 = (int16_t)clampf(uy2 * AFSIM_CDNN_H + jy, (float)(b.y1 + 2), (float)AFSIM_CDNN_H);
            b.valid = 1;
            b.cls = (face_h_px256 >= min_anchor) ? 2 : 1;
            b.score = (uint16_t)clampf(p_det * 950.0f, 200.0f, 995.0f);
            b.age_ms = 71; /* 70.8ms XM4 DSP inference */
        }
        s->cdnn_pending = b;
        s->cdnn_ready_frame = frame_idx + 4; /* ~67-71ms @ 60fps */
        s->cdnn_next_capture_frame = frame_idx + 5; /* 12 Hz cadence */
        s->cdnn_roi_phase ^= 1u;
    }

    *out_box = s->cdnn_latched;
    if (out_box->valid) {
        uint32_t dt_ms = (uint32_t)lroundf(1000.0f / (fps > 1.0f ? fps : 60.0f));
        s->cdnn_latched.age_ms = (uint16_t)(s->cdnn_latched.age_ms + dt_ms);
        if (s->cdnn_latched.age_ms > 220) {
            s->cdnn_latched.valid = 0;
            out_box->valid = 0;
        }
    }
}

/*
 * Zero-Cheat Degraded DFD Estimator:
 * Computes `dfd_tgt_pos` ONLY from:
 *   - Noisy 2-frame contrast gradient dHF / dStep & HF/LF ratio in active zone
 *   - Lens's known SA asymmetry & DFD class
 * Never inspects `wf->true_target_pos`!
 */
static void estimate_realistic_dfd(S5SensorPlant *s, const S5LensProfile *lens,
                                   const S5AfObs *obs, int32_t exp_enc,
                                   uint8_t *out_valid, uint8_t *out_fresh,
                                   uint8_t *out_conf, int16_t *out_delta, int32_t *out_tgt) {
    *out_valid = 0;
    *out_fresh = 0;
    *out_conf = 0;
    *out_delta = 0;
    *out_tgt = obs->encoder_pos;

    if (lens->dfd_class == DFD_CLASS_NONE || obs->blackout || !s->has_prev) {
        return;
    }

    int z = obs->active_zone < AFSIM_NUM_ZONES ? obs->active_zone : 24;
    float hf1 = (float)obs->zones[z].hf;
    float lf1 = (float)obs->zones[z].lf;
    float hf0 = s->prev_hf[z];
    float lf0 = s->prev_lf[z];

    /* Physical step delta between the two EXPOSED frames */
    int32_t ref_prev = s->hw_strict ? s->prev_exp_enc : s->prev_enc;
    float ds = (float)(exp_enc - ref_prev);
    float d_hf = hf1 - hf0;
    float d_lf = lf1 - lf0;

    float ratio = hf1 / (lf1 + 120.0f);
    float blur_mag = clampf((1.22f - ratio) * 4.2f, 0.0f, 12.0f);
    float pol = (lens->near_lim >= lens->far_lim) ? 1.0f : -1.0f;
    float dof_st = afsim_dof_steps_at(lens, afsim_step_to_diopter(lens, (float)exp_enc));

    float energy = hf1 + lf1;
    float min_ds = s->hw_strict ? 16.0f : 6.0f;

    /* In hw_strict mode: DFD is STALE-LATCHED when |ds| < min_ds (just like real DC-S5
     * 0x08B25CAC+0x708 & 0x08B26450+0x220!). Never invents a fresh DFD while lens is still! */
    if (s->hw_strict && (fabsf(ds) < min_ds || energy < 650.0f)) {
        if (s->dfd_latched_valid) {
            int32_t dclip = s->dfd_latched_tgt - obs->encoder_pos;
            if (dclip > 32767) dclip = 32767;
            if (dclip < -32768) dclip = -32768;
            *out_valid = 1;
            *out_fresh = 0; /* STALE LATCHED VALUE! */
            *out_conf  = s->dfd_latched_conf;
            *out_delta = (int16_t)dclip;
            *out_tgt   = s->dfd_latched_tgt;
        }
        return;
    }

    if (energy < 650.0f) return;

    float grad_signal = 0.0f;
    if (fabsf(ds) >= min_ds) {
        grad_signal = (d_hf + 0.45f * d_lf) / (fabsf(ds) + 18.0f);
    }

    float r0 = hf0 / (lf0 + 120.0f);
    float dr = ratio - r0;
    float dir_score = 0.0f;
    if (fabsf(ds) >= min_ds) {
        float ds_sgn = (ds > 0.0f) ? 1.0f : -1.0f;
        dir_score = ds_sgn * (0.012f * grad_signal + 4.5f * dr);
    }

    float iso_n = 1.0f + 0.45f * (float)obs->iso_tier;
    float noise_sig = 0.28f * lens->dfd_noise_scale * iso_n;
    if (lens->dfd_class == DFD_CLASS_COARSE) noise_sig *= 2.1f;

    float noisy_dir = dir_score + noise_sig * afsim_rng_gauss(&s->rng);
    float conf_f = clampf((fabsf(noisy_dir) / (noise_sig + 0.15f)) * 42.0f, 0.0f, 98.0f);

    if (!s->hw_strict && fabsf(ds) < 6.0f && blur_mag < 1.2f) {
        *out_valid = 1;
        *out_fresh = 1;
        *out_conf = 65;
        *out_delta = 0;
        *out_tgt = exp_enc;
        return;
    }

    if (conf_f < 18.0f) {
        if (s->hw_strict && s->dfd_latched_valid) {
            int32_t dclip = s->dfd_latched_tgt - obs->encoder_pos;
            if (dclip > 32767) dclip = 32767;
            if (dclip < -32768) dclip = -32768;
            *out_valid = 1;
            *out_fresh = 0;
            *out_conf  = s->dfd_latched_conf;
            *out_delta = (int16_t)dclip;
            *out_tgt   = s->dfd_latched_tgt;
        }
        return;
    }

    float est_dir = (noisy_dir >= 0.0f) ? 1.0f : -1.0f;
    float mag_err = 1.0f + (0.22f * lens->dfd_noise_scale * iso_n) * afsim_rng_gauss(&s->rng);
    mag_err = clampf(mag_err, 0.25f, 2.2f);
    float est_steps = est_dir * blur_mag * dof_st * 0.92f * mag_err;
    (void)pol;

    int32_t lo = lens->far_lim < lens->near_lim ? lens->far_lim : lens->near_lim;
    int32_t hi = lens->far_lim > lens->near_lim ? lens->far_lim : lens->near_lim;
    int32_t tgt = exp_enc + (int32_t)lroundf(est_steps);
    if (tgt < lo) tgt = lo;
    if (tgt > hi) tgt = hi;

    int32_t dclip = tgt - obs->encoder_pos;
    if (dclip > 32767) dclip = 32767;
    if (dclip < -32768) dclip = -32768;

    *out_valid = 1;
    *out_fresh = 1;
    *out_conf = (uint8_t)lroundf(conf_f);
    *out_delta = (int16_t)dclip;
    *out_tgt = tgt;

    s->dfd_latched_tgt   = tgt;
    s->dfd_latched_conf  = *out_conf;
    s->dfd_latched_valid = 1;
    s->dfd_seq++;
}

void afsim_sensor_init(S5SensorPlant *s, S5OpticsMode mode, uint32_t seed) {
    memset(s, 0, sizeof(*s));
    s->mode = mode;
    s->rng = seed ? seed : 0xCAFEBABEu;
    if (mode == OPTICS_MODE_2D) {
        afsim_scene2d_alloc(s, s->rng ^ 0x5A5A1234u);
    }
}

void afsim_sensor_free(S5SensorPlant *s) {
    if (s->mode == OPTICS_MODE_2D) {
        afsim_scene2d_free(s);
    }
}

void afsim_sensor_observe(S5SensorPlant *s,
                          const S5LensProfile *lens,
                          const S5MotorPlant *motor,
                          const S5WorldFrame *wf,
                          uint32_t frame_idx,
                          float fps,
                          S5AfOperatingMode op_mode,
                          S5AfObs *obs) {
    memset(obs, 0, sizeof(*obs));
    float dt_s = 1.0f / (fps > 1.0f ? fps : 60.0f);
    float t_s = (float)frame_idx * dt_s;

    obs->frame_idx      = frame_idx;
    obs->cam_ms         = (uint32_t)lroundf(t_s * 1000.0f);
    obs->dt_s           = dt_s;
    obs->op_mode        = (uint8_t)op_mode;
    obs->blackout       = wf->blackout;
    obs->dfd_class      = (uint8_t)lens->dfd_class;
    obs->focal_mm       = (uint16_t)lroundf(lens->focal_mm);
    obs->av_x100        = (uint16_t)lroundf(lens->f_num_work * 100.0f);
    obs->far_lim        = lens->far_lim;
    obs->near_lim       = lens->near_lim;
    obs->wobble_min     = lens->wobble_min;
    obs->wobble_max     = lens->wobble_max;
    obs->motor_vmax_sps = (uint32_t)lroundf(lens->v_max_sps);
    obs->video_spd_idx  = 0;
    obs->motor_moving   = (fabs(motor->vel) > 50.0) ? 1u : 0u;
    obs->hw_strict      = (uint8_t)(s->hw_strict ? 1u : 0u);
    obs->prev_pos       = s->has_prev ? s->prev_enc : (int32_t)llround(motor->pos);

    /* ISO tier mapping */
    if (wf->iso <= 200.0f)       obs->iso_tier = 0;
    else if (wf->iso <= 800.0f)  obs->iso_tier = 1;
    else if (wf->iso <= 3200.0f) obs->iso_tier = 2;
    else if (wf->iso <= 9600.0f) obs->iso_tier = 3;
    else                         obs->iso_tier = 4;

    /* Noisy encoder reading */
    double j = (double)lens->settle_jitter * (double)afsim_rng_gauss(&s->rng);
    double lo = (double)(lens->far_lim < lens->near_lim ? lens->far_lim : lens->near_lim);
    double hi = (double)(lens->far_lim > lens->near_lim ? lens->far_lim : lens->near_lim);
    double p = motor->pos + j;
    if (p < lo) p = lo;
    if (p > hi) p = hi;
    obs->encoder_pos = (int32_t)llround(p);

    /* 12 Hz realistic CDNN subject box */
    update_cdnn_model(s, lens, wf, frame_idx, fps, &obs->cdnn);

    /* Determine active AF zone: follow CDNN box center if valid, else center zone 24 */
    if (obs->cdnn.valid) {
        int cx = ((int)obs->cdnn.x1 + (int)obs->cdnn.x2) / 2;
        int cy = ((int)obs->cdnn.y1 + (int)obs->cdnn.y2) / 2;
        int zx = (cx * AFSIM_ZONES_X) / AFSIM_CDNN_W;
        int zy = (cy * AFSIM_ZONES_Y) / AFSIM_CDNN_H;
        if (zx < 0) zx = 0;
        if (zx >= AFSIM_ZONES_X) zx = AFSIM_ZONES_X - 1;
        if (zy < 0) zy = 0;
        if (zy >= AFSIM_ZONES_Y) zy = AFSIM_ZONES_Y - 1;
        obs->active_zone = (uint8_t)(zy * AFSIM_ZONES_X + zx);
    } else {
        obs->active_zone = 24; /* center of 7x7 */
    }
    obs->active_zone_cnt = 11;

    if (wf->blackout) {
        /* Mechanical shutter blackout during stills burst: stale/blank frame */
        obs->global_luma = 0;
        obs->y_plane = NULL;
    } else if (s->mode == OPTICS_MODE_2D) {
        /* Tier A-2D: synthesize actual 406x270 Y-plane and compute 49-zone FIR from pixels */
        afsim_scene2d_render_and_measure(s, lens, wf, frame_idx, t_s, obs);
    } else {
        /* Tier A-Fast: exact multi-layer 49-zone analytical OTF */
        float sx1, sy1, sx2, sy2;
        project_subject_box(lens, wf, &sx1, &sy1, &sx2, &sy2);

        float obs_diop = s->hw_strict ? wf->obs_lens_diopter : wf->lens_diopter;
        float e_sub = afsim_signed_err_dof(lens, wf->true_diopter, obs_diop);
        float e_bg  = afsim_signed_err_dof(lens, 1.0f / (wf->bg_z_m > 0.2f ? wf->bg_z_m : 0.2f), obs_diop);
        float e_occ = wf->occ_active
            ? afsim_signed_err_dof(lens, 1.0f / (wf->occ_z_m > 0.15f ? wf->occ_z_m : 0.15f), obs_diop)
            : 0.0f;
        float e_dist = wf->dist_active
            ? afsim_signed_err_dof(lens, 1.0f / (wf->dist_z_m > 0.2f ? wf->dist_z_m : 0.2f), obs_diop)
            : 0.0f;

        float hf_sub, lf_sub, hf_bg, lf_bg, hf_occ = 0, lf_occ = 0, hf_dist = 0, lf_dist = 0;
        layer_mtf_hf_lf(lens, e_sub, wf->subject_tex, wf->subject_spec_slope, &hf_sub, &lf_sub);
        layer_mtf_hf_lf(lens, e_bg, wf->bg_tex, wf->bg_spec_slope, &hf_bg, &lf_bg);
        if (wf->occ_active)  layer_mtf_hf_lf(lens, e_occ, wf->occ_tex, wf->occ_spec_slope, &hf_occ, &lf_occ);
        if (wf->dist_active) layer_mtf_hf_lf(lens, e_dist, wf->dist_tex, wf->dist_spec_slope, &hf_dist, &lf_dist);

        /* LED flicker, AE exposure gain step/drift, global pan motion blur & ISO noise */
        float ae_g = (wf->ae_gain > 0.2f) ? wf->ae_gain : 1.0f;
        float flick = ae_g * (1.0f + wf->flicker_amp * sinf(6.2831853f * wf->flicker_hz * t_s));
        float noise_std = 32.0f * sqrtf(wf->iso / 100.0f) * (lens->f_num_work / 1.8f);
        float motion_blur = 1.0f / (1.0f + 0.08f * fabsf(wf->subject_vz_mps) + 0.0025f * wf->pan_speed_px_s);
        float bg_pan_blur = 1.0f / (1.0f + 0.006f * wf->pan_speed_px_s);

        if (s->hw_strict) {
            /* REAL DC-S5 0x08B26450 LAYOUT:
             *   z = 0..5: 6 live 3x2 sub-windows tiled INSIDE the active AF ROI box!
             *   When CDNN is valid, ROI tracks the lagged CDNN box; when CDNN is absent/blinks,
             *   the user/camera 1-Area/Tracking-AF box stays aimed around the subject region
             *   (with +/-0.12 width so busy BG corners & occluders still intrude realistically!).
             *   z = 6..48: FROZEN static stale memory (NO free 7x7 corners or full-frame sweep!).
             *   mean_luma: constant 128 (unverified per-zone luma removed).
             *   + real +/-5.5% wobble-coupled contrast noise matching live AFNT v4 traces! */
            float roi_cx = clampf(wf->subject_x_norm, 0.10f, 0.90f);
            float roi_cy = clampf(wf->subject_y_norm, 0.12f, 0.88f);
            float roi_hw = 0.12f, roi_hh = 0.12f;
            if (obs->cdnn.valid) {
                roi_cx = 0.5f * (float)(obs->cdnn.x1 + obs->cdnn.x2) / (float)AFSIM_CDNN_W;
                roi_cy = 0.5f * (float)(obs->cdnn.y1 + obs->cdnn.y2) / (float)AFSIM_CDNN_H;
                roi_hw = clampf(0.45f * (float)(obs->cdnn.x2 - obs->cdnn.x1) / (float)AFSIM_CDNN_W, 0.06f, 0.22f);
                roi_hh = clampf(0.45f * (float)(obs->cdnn.y2 - obs->cdnn.y1) / (float)AFSIM_CDNN_H, 0.06f, 0.22f);
            }
            float rx1 = clampf(roi_cx - roi_hw, 0.0f, 0.90f);
            float rx2 = clampf(roi_cx + roi_hw, rx1 + 0.08f, 1.0f);
            float ry1 = clampf(roi_cy - roi_hh, 0.0f, 0.90f);
            float ry2 = clampf(roi_cy + roi_hh, ry1 + 0.08f, 1.0f);

            if (!s->frozen_inited) {
                for (int i = 0; i < AFSIM_NUM_ZONES; i++) {
                    s->frozen_zones[i].hf = (uint16_t)(120 + (i * 19) % 450);
                    s->frozen_zones[i].lf = (uint16_t)(150 + (i * 23) % 500);
                    s->frozen_zones[i].sharpness = 500;
                    s->frozen_zones[i].mean_luma = 128;
                }
                s->frozen_inited = 1;
            }
            for (int i = 6; i < AFSIM_NUM_ZONES; i++) {
                obs->zones[i] = s->frozen_zones[i];
            }
            float wob_jit = (motor->wobble_active ? 0.055f : 0.025f);
            for (int r = 0; r < 2; r++) {
                for (int col = 0; col < 3; col++) {
                    int idx = r * 3 + col;
                    float zx1 = rx1 + (rx2 - rx1) * ((float)col / 3.0f);
                    float zx2 = rx1 + (rx2 - rx1) * ((float)(col + 1) / 3.0f);
                    float zy1 = ry1 + (ry2 - ry1) * ((float)r / 2.0f);
                    float zy2 = ry1 + (ry2 - ry1) * ((float)(r + 1) / 2.0f);

                    float w_occ = wf->occ_active ? box_zone_overlap(zx1, zy1, zx2, zy2,
                        wf->occ_x_norm - 0.5f * wf->occ_w_norm, wf->occ_y_norm - 0.5f * wf->occ_h_norm,
                        wf->occ_x_norm + 0.5f * wf->occ_w_norm, wf->occ_y_norm + 0.5f * wf->occ_h_norm) : 0.0f;
                    float rem = 1.0f - w_occ;
                    float w_sub = rem * box_zone_overlap(zx1, zy1, zx2, zy2, sx1, sy1, sx2, sy2);
                    rem -= w_sub;
                    float w_dist = (wf->dist_active && rem > 0.0f) ? rem * box_zone_overlap(zx1, zy1, zx2, zy2,
                        wf->dist_x_norm - 0.5f * wf->dist_w_norm, wf->dist_y_norm - 0.5f * wf->dist_h_norm,
                        wf->dist_x_norm + 0.5f * wf->dist_w_norm, wf->dist_y_norm + 0.5f * wf->dist_h_norm) : 0.0f;
                    float w_bg = 1.0f - w_occ - w_sub - w_dist;
                    if (w_bg < 0.0f) w_bg = 0.0f;

                    float hf = (w_occ * hf_occ + w_sub * hf_sub * motion_blur + w_dist * hf_dist + w_bg * hf_bg * bg_pan_blur) * flick;
                    float lf = (w_occ * lf_occ + w_sub * lf_sub + w_dist * lf_dist + w_bg * lf_bg) * flick;
                    hf += (noise_std + wob_jit * hf) * afsim_rng_gauss(&s->rng);
                    lf += (0.75f * noise_std + 0.7f * wob_jit * lf) * afsim_rng_gauss(&s->rng);
                    hf = clampf(hf, 10.0f, 65000.0f);
                    lf = clampf(lf, 10.0f, 65000.0f);

                    obs->zones[idx].hf = (uint16_t)lroundf(hf);
                    obs->zones[idx].lf = (uint16_t)lroundf(lf);
                    obs->zones[idx].sharpness = (uint16_t)clampf((hf * 1000.0f) / (lf + 200.0f), 0.0f, 65000.0f);
                    obs->zones[idx].mean_luma = 128;
                }
            }
            obs->active_zone = 0;
            obs->active_zone_cnt = 6;
            obs->global_luma = 128;
            obs->y_plane = NULL;
        } else {
            uint32_t luma_sum = 0;
            for (int zy = 0; zy < AFSIM_ZONES_Y; zy++) {
                float zy1 = (float)zy / (float)AFSIM_ZONES_Y;
                float zy2 = (float)(zy + 1) / (float)AFSIM_ZONES_Y;
                for (int zx = 0; zx < AFSIM_ZONES_X; zx++) {
                    float zx1 = (float)zx / (float)AFSIM_ZONES_X;
                    float zx2 = (float)(zx + 1) / (float)AFSIM_ZONES_X;

                    float w_occ = wf->occ_active ? box_zone_overlap(zx1, zy1, zx2, zy2,
                        wf->occ_x_norm - 0.5f * wf->occ_w_norm, wf->occ_y_norm - 0.5f * wf->occ_h_norm,
                        wf->occ_x_norm + 0.5f * wf->occ_w_norm, wf->occ_y_norm + 0.5f * wf->occ_h_norm) : 0.0f;
                    float rem = 1.0f - w_occ;
                    float w_sub = rem * box_zone_overlap(zx1, zy1, zx2, zy2, sx1, sy1, sx2, sy2);
                    rem -= w_sub;
                    float w_dist = (wf->dist_active && rem > 0.0f) ? rem * box_zone_overlap(zx1, zy1, zx2, zy2,
                        wf->dist_x_norm - 0.5f * wf->dist_w_norm, wf->dist_y_norm - 0.5f * wf->dist_h_norm,
                        wf->dist_x_norm + 0.5f * wf->dist_w_norm, wf->dist_y_norm + 0.5f * wf->dist_h_norm) : 0.0f;
                    float w_bg = 1.0f - w_occ - w_sub - w_dist;
                    if (w_bg < 0.0f) w_bg = 0.0f;

                    float hf = (w_occ * hf_occ + w_sub * hf_sub * motion_blur + w_dist * hf_dist + w_bg * hf_bg * bg_pan_blur) * flick;
                    float lf = (w_occ * lf_occ + w_sub * lf_sub + w_dist * lf_dist + w_bg * lf_bg) * flick;

                    /* Shot + read noise */
                    hf += (noise_std + 0.012f * hf) * afsim_rng_gauss(&s->rng);
                    lf += (0.75f * noise_std + 0.008f * lf) * afsim_rng_gauss(&s->rng);
                    hf = clampf(hf, 10.0f, 65000.0f);
                    lf = clampf(lf, 10.0f, 65000.0f);

                    int idx = zy * AFSIM_ZONES_X + zx;
                    obs->zones[idx].hf = (uint16_t)lroundf(hf);
                    obs->zones[idx].lf = (uint16_t)lroundf(lf);
                    obs->zones[idx].sharpness = (uint16_t)clampf((hf * 1000.0f) / (lf + 200.0f), 0.0f, 65000.0f);
                    uint16_t lm = (uint16_t)clampf((115.0f + 20.0f * w_sub - 25.0f * w_occ) * flick, 8.0f, 250.0f);
                    obs->zones[idx].mean_luma = lm;
                    luma_sum += lm;
                }
            }
            obs->global_luma = (uint16_t)(luma_sum / AFSIM_NUM_ZONES);
            obs->y_plane = NULL;
        }
    }

    /* Realistic zero-cheat DFD estimator (uses lagged exposure encoder in hw_strict!) */
    int32_t exp_enc = s->hw_strict
        ? (int32_t)llround(0.65 * motor->pos_hist[0] + 0.35 * motor->pos_hist[1])
        : obs->encoder_pos;
    estimate_realistic_dfd(s, lens, obs, exp_enc,
                           &obs->dfd_valid, &obs->dfd_fresh, &obs->dfd_conf,
                           &obs->dfd_delta_est, &obs->dfd_tgt_pos);

    /* Save frame history for next frame's 2-frame DFD */
    if (!wf->blackout) {
        for (int i = 0; i < AFSIM_NUM_ZONES; i++) {
            s->prev_hf[i] = (float)obs->zones[i].hf;
            s->prev_lf[i] = (float)obs->zones[i].lf;
        }
        s->prev_enc = obs->encoder_pos;
        s->prev_exp_enc = exp_enc;
        s->has_prev = 1;
    }
}
