/*
 * afsim_ood.c — 64-Scenario Blind Out-Of-Distribution (OOD) Anti-Overfitting Holdout Suite
 *
 * Procedurally generates 64 unseen randomized episodes with:
 *   - Randomized unseen lenses (focal 20..200mm, f/1.4..f/5.6, random SA sign + / - / 0,
 *     random normal/inverted encoder polarity, random latency 6..24ms, random backlash 0..28 steps,
 *     random DFD class NATIVE/COARSE/NONE)
 *   - Blind out-of-focus starts (initial focus offset up to +-10 DoF away from target!)
 *   - Random per-object spectral slopes [0.45..2.2] (defeats absolute HF/LF ratio cheats)
 *   - Random AE exposure step jumps, LED flicker, global camera pan/tilt, & foreground occluders
 *   - Piecewise-accelerating / reversing / step Z-trajectories & adversarial strong-BG traps
 */
#include "afsim_types.h"
#include <math.h>
#include <stdio.h>
#include <string.h>

static inline float clampf(float x, float lo, float hi) {
    return x < lo ? lo : (x > hi ? hi : x);
}

static float rng_range(uint32_t *st, float lo, float hi) {
    return lo + (hi - lo) * afsim_rng_f01(st);
}

static void ood_gen_frame(uint32_t f, float t, const S5LensProfile *lens, const void *ud, S5WorldFrame *w) {
    (void)lens;
    const S5OodEpisode *ep = (const S5OodEpisode *)ud;
    memset(w, 0, sizeof(*w));

    float z = ep->z0, vz = 0.0f;
    if (ep->is_step_mode) {
        if (f < ep->step_f1) {
            z = ep->z0;
            w->is_static_eval = (f > 15) ? 1u : 0u;
        } else if (f < ep->step_f2) {
            z = ep->z1;
            w->is_step_event = (f == ep->step_f1) ? 1u : 0u;
        } else {
            z = ep->z2;
            w->is_step_event = (f == ep->step_f2) ? 1u : 0u;
        }
    } else {
        /* 3-segment piecewise continuous dynamic trajectory */
        if (t < ep->t1) {
            float u = t / (ep->t1 > 0.1f ? ep->t1 : 0.1f);
            z = ep->z0 + (ep->z1 - ep->z0) * u;
            vz = (ep->z1 - ep->z0) / (ep->t1 > 0.1f ? ep->t1 : 0.1f);
        } else if (t < ep->t2) {
            float dt2 = ep->t2 - ep->t1;
            float u = (t - ep->t1) / (dt2 > 0.1f ? dt2 : 0.1f);
            z = ep->z1 + (ep->z2 - ep->z1) * u;
            vz = (ep->z2 - ep->z1) / (dt2 > 0.1f ? dt2 : 0.1f);
        } else {
            float dt3 = 5.0f - ep->t2;
            float u = (t - ep->t2) / (dt3 > 0.1f ? dt3 : 0.1f);
            z = ep->z2 + (ep->z3 - ep->z2) * u;
            vz = (ep->z3 - ep->z2) / (dt3 > 0.1f ? dt3 : 0.1f);
        }
        w->is_motion_eval = (fabsf(vz) > 0.08f) ? 1u : 0u;
        w->is_static_eval = (fabsf(vz) <= 0.08f) ? 1u : 0u;
    }

    w->subject_z_m        = clampf(z, ep->lens.mfd_m + 0.08f, 25.0f);
    w->subject_vz_mps     = vz;
    w->subject_x_norm     = clampf(ep->x0 + ep->vx * sinf(1.3f * t), 0.18f, 0.82f);
    w->subject_y_norm     = clampf(ep->y0 + ep->vy * cosf(1.7f * t), 0.25f, 0.75f);
    w->subject_w_m        = ep->sub_w;
    w->subject_h_m        = ep->sub_h;
    w->subject_tex        = ep->sub_tex;
    w->subject_spec_slope = ep->sub_spec;
    w->subject_face_frac  = 0.20f;

    w->bg_z_m             = ep->bg_z;
    w->bg_tex             = ep->bg_tex;
    w->bg_spec_slope      = ep->bg_spec;

    w->iso                = ep->iso;
    w->flicker_amp        = ep->flick_amp;
    w->flicker_hz         = ep->flick_hz;
    w->ae_gain            = (t >= ep->ae_step_t) ? ep->ae_step_val : 1.0f;
    w->pan_x_px           = ep->pan_vx * t;
    w->pan_y_px           = ep->pan_vy * t;
    w->pan_speed_px_s     = sqrtf(ep->pan_vx * ep->pan_vx + ep->pan_vy * ep->pan_vy);

    if (ep->has_occ && t >= ep->occ_t0 && t <= ep->occ_t1) {
        float u = (t - ep->occ_t0) / ((ep->occ_t1 - ep->occ_t0) > 0.05f ? (ep->occ_t1 - ep->occ_t0) : 0.05f);
        w->occ_active     = 1;
        w->occ_z_m        = ep->occ_z;
        w->occ_x_norm     = 0.15f + 0.70f * u;
        w->occ_y_norm     = w->subject_y_norm;
        w->occ_w_norm     = 0.30f;
        w->occ_h_norm     = 0.66f;
        w->occ_tex        = ep->occ_tex;
        w->occ_spec_slope = ep->occ_spec;
    }

    if (ep->sc.op_mode == AF_MODE_STILLS_AFC) {
        w->blackout = (f >= 18 && ((f % 8) == 0 || (f % 8) == 1)) ? 1u : 0u;
    }
}

int afsim_ood_get_count(void) { return AFSIM_OOD_COUNT; }

void afsim_ood_build_episode(int idx, S5OodEpisode *out) {
    memset(out, 0, sizeof(*out));
    /* Independent holdout master seed — completely disjoint from Dev seeds 101..501 */
    uint32_t rng = 0xB11D00D1u ^ ((uint32_t)(idx + 1) * 2246822519u);

    /* 1. Synthesize unseen randomized L-Mount lens */
    S5LensProfile *L = &out->lens;
    snprintf(L->id, sizeof(L->id), "ood_lens_%02d", idx);
    snprintf(L->name, sizeof(L->name), "Blind OOD Lens #%02d", idx);

    static const float k_focals[6] = { 24.0f, 35.0f, 50.0f, 85.0f, 135.0f, 200.0f };
    static const float k_fnums[5]  = { 1.4f, 1.8f, 2.8f, 4.0f, 5.6f };
    L->focal_mm      = k_focals[afsim_rng_u32(&rng) % 6u];
    L->f_num_open    = k_fnums[afsim_rng_u32(&rng) % 5u];
    L->f_num_work    = L->f_num_open;
    L->mfd_m         = (L->focal_mm >= 135.0f) ? rng_range(&rng, 0.80f, 1.20f)
                     : (L->focal_mm >= 70.0f)  ? rng_range(&rng, 0.45f, 0.85f)
                                               : rng_range(&rng, 0.25f, 0.50f);
    L->breathing_pct = rng_range(&rng, 0.02f, 0.16f);

    /* Random SA asymmetry sign: positive, negative, OR near-zero! */
    uint32_t sa_kind = afsim_rng_u32(&rng) % 3u;
    if (sa_kind == 0)      L->sa_asymmetry = rng_range(&rng, +0.10f, +0.26f);
    else if (sa_kind == 1) L->sa_asymmetry = rng_range(&rng, -0.26f, -0.10f);
    else                   L->sa_asymmetry = rng_range(&rng, -0.03f, +0.03f);

    L->mtf_peak      = rng_range(&rng, 0.82f, 0.98f);
    int inverted     = (afsim_rng_u32(&rng) % 4u == 0u) ? 1 : 0; /* 25% inverted encoders! */
    int32_t lo_lim   = 3000 + (int32_t)(afsim_rng_u32(&rng) % 8000u);
    int32_t span     = 22000 + (int32_t)(afsim_rng_u32(&rng) % 42000u);
    L->far_lim       = inverted ? (lo_lim + span) : lo_lim;
    L->near_lim      = inverted ? lo_lim : (lo_lim + span);
    L->curve_gamma   = rng_range(&rng, 0.05f, 0.34f);

    L->v_max_sps      = rng_range(&rng, 58000.0f, 155000.0f);
    L->vid_vmax_sps   = L->v_max_sps * rng_range(&rng, 0.48f, 0.65f);
    L->a_max_sps2     = rng_range(&rng, 650000.0f, 2800000.0f);
    L->cmd_latency_ms = rng_range(&rng, 7.0f, 23.0f);
    L->backlash_steps = rng_range(&rng, 0.0f, 26.0f);
    L->settle_jitter  = rng_range(&rng, 1.5f, 5.0f);
    L->wobble_min     = (uint16_t)(18 + (afsim_rng_u32(&rng) % 20u));
    L->wobble_max     = (uint16_t)(650 + (afsim_rng_u32(&rng) % 400u));

    uint32_t dfd_r = afsim_rng_u32(&rng) % 3u; /* 1/3 Native, 1/3 Coarse, 1/3 NO-DFD! */
    L->dfd_class       = (dfd_r == 0) ? DFD_CLASS_NATIVE_FULL : (dfd_r == 1 ? DFD_CLASS_COARSE : DFD_CLASS_NONE);
    L->dfd_noise_scale = (dfd_r == 0) ? rng_range(&rng, 0.9f, 1.4f) : rng_range(&rng, 2.0f, 3.2f);

    /* 2. Synthesize unseen randomized trajectory & adversarial traps */
    float z_min = L->mfd_m + 0.35f;
    float z_max = (L->focal_mm >= 135.0f) ? 14.0f : 9.0f;
    out->z0 = rng_range(&rng, z_min, z_max);
    out->z1 = rng_range(&rng, z_min, z_max);
    out->z2 = rng_range(&rng, z_min, z_max);
    out->z3 = rng_range(&rng, z_min, z_max);
    out->t1 = rng_range(&rng, 1.1f, 2.2f);
    out->t2 = rng_range(&rng, out->t1 + 0.8f, 4.1f);

    out->is_step_mode = (idx % 4 == 1) ? 1 : 0;
    out->step_f1 = 45 + (afsim_rng_u32(&rng) % 60u);
    out->step_f2 = out->step_f1 + 75 + (afsim_rng_u32(&rng) % 75u);

    out->x0 = rng_range(&rng, 0.32f, 0.68f);
    out->y0 = rng_range(&rng, 0.38f, 0.60f);
    out->vx = rng_range(&rng, 0.0f, 0.16f);
    out->vy = rng_range(&rng, 0.0f, 0.08f);
    out->sub_w = rng_range(&rng, 0.36f, 0.55f);
    out->sub_h = rng_range(&rng, 0.90f, 1.65f);
    out->sub_tex = rng_range(&rng, 0.22f, 0.92f);
    out->sub_spec = rng_range(&rng, 0.48f, 2.15f); /* Wildly varying native HF/LF spectrum! */

    out->bg_z = clampf(out->z0 + rng_range(&rng, 3.5f, 18.0f), 5.0f, 35.0f);
    out->bg_tex = rng_range(&rng, 0.45f, 0.98f);
    out->bg_spec = rng_range(&rng, 0.55f, 2.10f);

    static const float k_isos[5] = { 100.0f, 400.0f, 1600.0f, 3200.0f, 6400.0f };
    out->iso = k_isos[afsim_rng_u32(&rng) % 5u];
    out->flick_amp = (afsim_rng_u32(&rng) % 3u == 0u) ? rng_range(&rng, 0.08f, 0.22f) : 0.0f;
    out->flick_hz  = (afsim_rng_u32(&rng) & 1u) ? 100.0f : 120.0f;

    /* 40% chance of abrupt AE exposure step mid-episode */
    out->ae_step_t = rng_range(&rng, 0.8f, 3.8f);
    out->ae_step_val = (afsim_rng_u32(&rng) % 5u < 2u) ? rng_range(&rng, 0.68f, 1.45f) : 1.0f;

    /* 50% chance of global camera pan/tilt */
    if (afsim_rng_u32(&rng) & 1u) {
        out->pan_vx = rng_range(&rng, -45.0f, 45.0f);
        out->pan_vy = rng_range(&rng, -18.0f, 18.0f);
    }

    /* 35% chance of foreground passing occluder */
    out->has_occ = (afsim_rng_u32(&rng) % 3u == 0u) ? 1 : 0;
    out->occ_t0 = rng_range(&rng, 0.9f, 2.8f);
    out->occ_t1 = out->occ_t0 + rng_range(&rng, 0.35f, 0.85f);
    out->occ_z = clampf(out->z0 * 0.40f, L->mfd_m + 0.15f, 1.8f);
    out->occ_tex = rng_range(&rng, 0.65f, 0.96f);
    out->occ_spec = rng_range(&rng, 0.80f, 1.90f);

    /* 50% blind out-of-focus starts (+-3..10 DoF away from target at t=0!) */
    float init_z = out->z0;
    if (idx % 2 == 1) {
        float d0 = 1.0f / out->z0;
        float f_eff = afsim_effective_focal_mm(L, d0);
        float dd_1dof = AFSIM_COC_1DOF_MM * L->f_num_work / (f_eff * f_eff * 0.001f);
        float sign = (afsim_rng_u32(&rng) & 1u) ? 1.0f : -1.0f;
        float off_dof = rng_range(&rng, 3.0f, 10.0f);
        float d_init = clampf(d0 + sign * off_dof * dd_1dof, 0.05f, 1.0f / (L->mfd_m + 0.05f));
        init_z = 1.0f / d_init;
    }

    /* 3. Populate ScenarioSpec pointing to this OOD episode */
    S5ScenarioSpec *S = &out->sc;
    snprintf(S->id, sizeof(S->id), "OOD_%02d", idx);
    snprintf(S->name, sizeof(S->name), "Blind OOD #%02d", idx);
    snprintf(S->track, sizeof(S->track), "%s", "OOD");
    S->op_mode        = (idx % 8 == 7) ? AF_MODE_STILLS_AFC : AF_MODE_VIDEO_AFC; /* 7/8 Video, 1/8 Stills */
    S->num_frames     = 300;
    S->fps            = 60.0f;
    S->init_focus_z_m = init_z;
    S->seed           = rng ^ 0xA5A55A5Au;
    S->user_data      = out;
    S->gen_frame      = ood_gen_frame;
}
