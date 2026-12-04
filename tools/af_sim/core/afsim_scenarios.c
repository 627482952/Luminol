/*
 * afsim_scenarios.c — 16 Standardized Video AF-C (Primary) & Stills Burst AF-C Scenarios
 *
 * Tracks:
 *   DYNAMIC (D1..D4): Approach walk, fast run, erratic zigzag, fast recede
 *   RACK    (R1..R4): Near->Far pull, Far->Near pull, passing occluder, sudden close entry
 *   TRACK   (T1..T3): Distant small face (<10% height), lateral pan busy BG, multi-person cross
 *   STATIC  (S1..S4): Static noisy BG, ISO 6400 + 100Hz flicker, low-texture skin, handheld sway
 *   BURST   (B1):     Stills AF-C 7fps approach burst with mechanical shutter blackout
 */
#include "afsim_types.h"
#include <math.h>
#include <string.h>

static void init_default_world(S5WorldFrame *w) {
    memset(w, 0, sizeof(*w));
    w->subject_z_m       = 2.0f;
    w->subject_vz_mps    = 0.0f;
    w->subject_x_norm    = 0.50f;
    w->subject_y_norm    = 0.48f;
    w->subject_w_m       = 0.46f; /* human torso width */
    w->subject_h_m       = 1.15f; /* upper body + head */
    w->subject_tex       = 0.78f;
    w->subject_face_frac = 0.24f;
    w->bg_z_m            = 12.0f;
    w->bg_tex            = 0.65f;
    w->iso               = 400.0f;
    w->flicker_amp       = 0.0f;
    w->flicker_hz        = 100.0f;
}

/* ---- Track DYNAMIC: Z-axis continuous tracking (Sony PDAF vs DFD main battleground) ---- */

static void sc_d1_approach_walk(uint32_t f, float t, const S5LensProfile *lens, S5WorldFrame *w) {
    (void)f; (void)lens;
    init_default_world(w);
    /* Person walks steadily toward camera: 5.0m -> 1.1m over 4.0s, holds 1.0s */
    float z = 5.0f - 0.975f * t;
    float vz = -0.975f;
    if (z < 1.1f) { z = 1.1f; vz = 0.0f; }
    w->subject_z_m = z;
    w->subject_vz_mps = vz;
    w->subject_x_norm = 0.50f + 0.03f * sinf(3.0f * t);
    w->is_motion_eval = (vz != 0.0f) ? 1u : 0u;
    w->bg_z_m = 18.0f;
    w->bg_tex = 0.80f;
}

static void sc_d2_approach_run(uint32_t f, float t, const S5LensProfile *lens, S5WorldFrame *w) {
    (void)f; (void)lens;
    init_default_world(w);
    /* Jogger/cyclist approaching fast: 11.0m -> 1.5m @ ~3.2 m/s (brutal 1/Z acceleration!) */
    float z = 11.0f - 3.2f * t;
    float vz = -3.2f;
    if (z < 1.5f) { z = 1.5f; vz = 0.0f; }
    w->subject_z_m = z;
    w->subject_vz_mps = vz;
    w->subject_x_norm = 0.48f + 0.05f * sinf(5.5f * t);
    w->subject_y_norm = 0.47f + 0.02f * fabsf(sinf(7.5f * t));
    w->is_motion_eval = (vz != 0.0f) ? 1u : 0u;
    w->bg_z_m = 30.0f;
    w->bg_tex = 0.85f;
}

static void sc_d3_erratic_zigzag(uint32_t f, float t, const S5LensProfile *lens, S5WorldFrame *w) {
    (void)f; (void)lens;
    init_default_world(w);
    /* Advance -> abrupt stop -> rapid recede -> rapid lunge */
    float z, vz;
    if (t < 1.4f) {
        z = 4.2f - 1.6f * t; vz = -1.6f;
    } else if (t < 2.2f) {
        z = 4.2f - 1.6f * 1.4f; vz = 0.0f; /* abrupt stop @ 1.96m */
    } else if (t < 3.6f) {
        z = 1.96f + 1.8f * (t - 2.2f); vz = +1.8f; /* recede to 4.48m */
    } else {
        z = 4.48f - 2.2f * (t - 3.6f); vz = -2.2f; /* fast lunge to 1.4m */
        if (z < 1.25f) { z = 1.25f; vz = 0.0f; }
    }
    w->subject_z_m = z;
    w->subject_vz_mps = vz;
    w->subject_x_norm = 0.50f + 0.08f * sinf(2.2f * t);
    w->is_motion_eval = (fabsf(vz) > 0.1f) ? 1u : 0u;
    w->is_static_eval = (fabsf(vz) < 0.05f) ? 1u : 0u;
}

static void sc_d4_recede_fast(uint32_t f, float t, const S5LensProfile *lens, S5WorldFrame *w) {
    (void)f; (void)lens;
    init_default_world(w);
    /* Fast backward walk/skate away from camera: 1.1m -> 6.5m (classic S5 slow-crawl weak spot) */
    float z = 1.1f + 1.35f * t;
    float vz = +1.35f;
    if (z > 6.5f) { z = 6.5f; vz = 0.0f; }
    w->subject_z_m = z;
    w->subject_vz_mps = vz;
    w->is_motion_eval = (vz != 0.0f) ? 1u : 0u;
    w->bg_z_m = 20.0f;
    w->bg_tex = 0.75f;
}

/* ---- Track RACK: Step focus pulls, occluders, sudden entries ---- */

static void sc_r1_near_to_far(uint32_t f, float t, const S5LensProfile *lens, S5WorldFrame *w) {
    (void)lens;
    init_default_world(w);
    /* Locked at 1.05m for 1.0s, steps abruptly to 5.5m at t=1.0s, steps back to 1.2m at t=3.2s */
    if (t < 1.0f) {
        w->subject_z_m = 1.05f;
        w->is_static_eval = (t > 0.3f) ? 1u : 0u;
    } else if (t < 3.2f) {
        w->subject_z_m = 5.5f;
        w->is_step_event = (f == 60) ? 1u : 0u;
    } else {
        w->subject_z_m = 1.20f;
        w->is_step_event = (f == 192) ? 1u : 0u;
    }
    w->bg_z_m = 16.0f;
}

static void sc_r2_far_to_near(uint32_t f, float t, const S5LensProfile *lens, S5WorldFrame *w) {
    (void)lens;
    init_default_world(w);
    /* Locked at 6.5m -> sudden near product/face at 0.95m at t=1.0s -> back to 4.5m at t=3.0s */
    if (t < 1.0f) {
        w->subject_z_m = 6.5f;
        w->is_static_eval = (t > 0.3f) ? 1u : 0u;
    } else if (t < 3.0f) {
        w->subject_z_m = 0.95f;
        w->is_step_event = (f == 60) ? 1u : 0u;
    } else {
        w->subject_z_m = 4.5f;
        w->is_step_event = (f == 180) ? 1u : 0u;
    }
    w->bg_z_m = 22.0f;
}

static void sc_r3_occluder_pass(uint32_t f, float t, const S5LensProfile *lens, S5WorldFrame *w) {
    (void)f; (void)lens;
    init_default_world(w);
    /* Subject walking slowly at 2.8m->2.2m; foreground hand/pole sweeps across at 0.75m (t=1.2..1.9s & 3.0..3.5s) */
    w->subject_z_m = 2.8f - 0.12f * t;
    w->subject_vz_mps = -0.12f;
    w->is_motion_eval = 1;
    if (t >= 1.2f && t <= 1.9f) {
        w->occ_active = 1;
        w->occ_z_m = 0.75f;
        w->occ_x_norm = 0.15f + (t - 1.2f) / 0.7f * 0.70f;
        w->occ_y_norm = 0.48f;
        w->occ_w_norm = 0.34f;
        w->occ_h_norm = 0.65f;
        w->occ_tex = 0.92f;
    } else if (t >= 3.0f && t <= 3.55f) {
        w->occ_active = 1;
        w->occ_z_m = 0.85f;
        w->occ_x_norm = 0.82f - (t - 3.0f) / 0.55f * 0.65f;
        w->occ_y_norm = 0.50f;
        w->occ_w_norm = 0.28f;
        w->occ_h_norm = 0.70f;
        w->occ_tex = 0.88f;
    }
}

static void sc_r4_sudden_entry(uint32_t f, float t, const S5LensProfile *lens, S5WorldFrame *w) {
    (void)lens;
    init_default_world(w);
    /* Camera locked on 9.0m background; at t=1.2s subject pops in at 1.35m from edge & walks closer */
    if (t < 1.2f) {
        w->subject_z_m = 9.0f;
        w->subject_tex = 0.70f;
        w->is_static_eval = (t > 0.3f) ? 1u : 0u;
    } else {
        w->subject_z_m = 1.35f - 0.10f * (t - 1.2f);
        if (w->subject_z_m < 0.95f) w->subject_z_m = 0.95f;
        w->subject_vz_mps = -0.10f;
        w->subject_x_norm = (t < 1.6f) ? (0.18f + (t - 1.2f) * 0.80f) : 0.50f;
        w->is_step_event = (f == 72) ? 1u : 0u;
    }
    w->bg_z_m = 9.0f;
    w->bg_tex = 0.82f;
}

/* ---- Track TRACK: Small face, lateral pan, multi-person cross ---- */

static void sc_t1_small_face_dist(uint32_t f, float t, const S5LensProfile *lens, S5WorldFrame *w) {
    (void)f; (void)lens;
    init_default_world(w);
    /* Distant person at 7.5m -> 4.2m: face < 8% frame height (stock CDNN 48px blind spot!) */
    w->subject_z_m = 7.5f - 0.66f * t;
    w->subject_vz_mps = -0.66f;
    w->subject_w_m = 0.42f;
    w->subject_h_m = 1.65f;
    w->subject_face_frac = 0.13f;
    w->subject_x_norm = 0.35f + 0.06f * t;
    w->is_motion_eval = 1;
    w->bg_z_m = 25.0f;
    w->bg_tex = 0.92f; /* very busy background competing for focus */
}

static void sc_t2_lateral_pan_busy_bg(uint32_t f, float t, const S5LensProfile *lens, S5WorldFrame *w) {
    (void)f; (void)lens;
    init_default_world(w);
    /* Subject moves rapidly across frame horizontally while subtly changing depth */
    w->subject_z_m = 2.6f + 0.55f * sinf(1.4f * t);
    w->subject_vz_mps = 0.55f * 1.4f * cosf(1.4f * t);
    w->subject_x_norm = 0.22f + 0.56f * (0.5f - 0.5f * cosf(1.1f * t));
    w->subject_y_norm = 0.48f + 0.06f * sinf(2.0f * t);
    w->bg_z_m = 9.0f;
    w->bg_tex = 0.95f; /* high-contrast fence/trees background */
    w->is_motion_eval = 1;
}

static void sc_t3_multi_person_cross(uint32_t f, float t, const S5LensProfile *lens, S5WorldFrame *w) {
    (void)f; (void)lens;
    init_default_world(w);
    /* Primary person walking gently 3.2m -> 2.1m; second person crosses in front at 1.4m */
    w->subject_z_m = 3.2f - 0.22f * t;
    w->subject_vz_mps = -0.22f;
    w->subject_x_norm = 0.48f;
    w->is_motion_eval = 1;

    /* Distractor person visible throughout, crosses primary at t=1.6..2.6s */
    w->dist_active = 1;
    w->dist_z_m = 1.45f;
    w->dist_x_norm = 0.10f + 0.18f * t;
    w->dist_y_norm = 0.50f;
    w->dist_w_norm = 0.22f;
    w->dist_h_norm = 0.62f;
    w->dist_tex = 0.90f;
    if (w->dist_x_norm > 0.34f && w->dist_x_norm < 0.62f) {
        w->occ_active = 1;
        w->occ_z_m = w->dist_z_m;
        w->occ_x_norm = w->dist_x_norm;
        w->occ_y_norm = w->dist_y_norm;
        w->occ_w_norm = w->dist_w_norm;
        w->occ_h_norm = w->dist_h_norm;
        w->occ_tex = w->dist_tex;
    }
}

/* ---- Track STATIC: Zero hunting / low-light / flicker / low-texture / sway ---- */

static void sc_s1_static_noisy_bg(uint32_t f, float t, const S5LensProfile *lens, S5WorldFrame *w) {
    (void)f; (void)t; (void)lens;
    init_default_world(w);
    /* Talking head at 1.8m with high-contrast noisy background at 6m (stock S5 pulsing trap!) */
    w->subject_z_m = 1.80f;
    w->subject_tex = 0.55f;
    w->bg_z_m = 6.0f;
    w->bg_tex = 0.98f;
    w->iso = 1600.0f;
    w->is_static_eval = 1;
}

static void sc_s2_lowlight_flicker(uint32_t f, float t, const S5LensProfile *lens, S5WorldFrame *w) {
    (void)f; (void)lens;
    init_default_world(w);
    /* ISO 6400 dim room + 100Hz LED flicker + gentle walk 2.5m -> 1.6m after t=1.8s */
    w->iso = 6400.0f;
    w->flicker_amp = 0.18f;
    w->flicker_hz = 100.0f;
    w->subject_tex = 0.48f;
    w->bg_tex = 0.72f;
    if (t < 1.8f) {
        w->subject_z_m = 2.50f;
        w->is_static_eval = 1;
    } else {
        w->subject_z_m = 2.50f - 0.30f * (t - 1.8f);
        w->subject_vz_mps = -0.30f;
        w->is_motion_eval = 1;
    }
}

static void sc_s3_low_texture_target(uint32_t f, float t, const S5LensProfile *lens, S5WorldFrame *w) {
    (void)lens;
    init_default_world(w);
    /* Smooth low-texture subject (skin / plain coat, tex=0.22) moving 3.0m -> 1.4m */
    w->subject_tex = 0.22f;
    w->bg_tex = 0.90f;
    w->iso = 1600.0f;
    if (t < 1.0f) {
        w->subject_z_m = 3.0f;
        w->is_static_eval = 1;
    } else {
        w->subject_z_m = 3.0f - 0.50f * (t - 1.0f);
        if (w->subject_z_m < 1.35f) w->subject_z_m = 1.35f;
        w->subject_vz_mps = (w->subject_z_m > 1.35f) ? -0.50f : 0.0f;
        w->is_motion_eval = (w->subject_vz_mps != 0.0f) ? 1u : 0u;
        w->is_step_event = (f == 60) ? 1u : 0u;
    }
}

static void sc_s4_handheld_micro_sway(uint32_t f, float t, const S5LensProfile *lens, S5WorldFrame *w) {
    (void)f; (void)lens;
    init_default_world(w);
    /* Macro/portrait handheld breathing sway +-3.5cm @ 0.45Hz + subtle shake */
    w->subject_z_m = 1.35f + 0.045f * sinf(2.8f * t) + 0.015f * sinf(7.1f * t);
    w->subject_vz_mps = 0.045f * 2.8f * cosf(2.8f * t) + 0.015f * 7.1f * cosf(7.1f * t);
    w->subject_x_norm = 0.50f + 0.025f * sinf(3.7f * t);
    w->subject_y_norm = 0.48f + 0.020f * cosf(4.3f * t);
    w->is_motion_eval = 1;
    w->iso = 800.0f;
}

/* ---- Track BURST: Stills AF-C 7fps approach burst with mechanical blackout ---- */

static void sc_b1_stills_burst_7fps(uint32_t f, float t, const S5LensProfile *lens, S5WorldFrame *w) {
    (void)lens;
    init_default_world(w);
    /* Subject running toward camera 8.0m -> 1.8m while firing 7fps burst (blackout 2 of every 8 frames) */
    float z = 8.0f - 1.85f * t;
    float vz = -1.85f;
    if (z < 1.8f) { z = 1.8f; vz = 0.0f; }
    w->subject_z_m = z;
    w->subject_vz_mps = vz;
    w->is_motion_eval = (vz != 0.0f) ? 1u : 0u;
    /* 60fps / 8 ~= 7.5 fps burst; 2 blackout frames (~33ms) per exposure */
    w->blackout = (f >= 16 && ((f % 8) == 0 || (f % 8) == 1)) ? 1u : 0u;
    w->bg_z_m = 24.0f;
    w->bg_tex = 0.85f;
}

static const S5ScenarioSpec k_scenarios[] = {
    { "D1_APPROACH_WALK",     "Dynamic: Approach Walk 5->1.1m",     "DYNAMIC", AF_MODE_VIDEO_AFC,  300, 60.0f, 5.0f, 101, sc_d1_approach_walk },
    { "D2_APPROACH_RUN",      "Dynamic: Fast Run 11->1.5m",         "DYNAMIC", AF_MODE_VIDEO_AFC,  300, 60.0f, 11.0f,102, sc_d2_approach_run },
    { "D3_ERRATIC_ZIGZAG",    "Dynamic: Erratic Stop & Reverse",    "DYNAMIC", AF_MODE_VIDEO_AFC,  300, 60.0f, 4.2f, 103, sc_d3_erratic_zigzag },
    { "D4_RECEDE_FAST",       "Dynamic: Fast Recede 1.1->6.5m",     "DYNAMIC", AF_MODE_VIDEO_AFC,  300, 60.0f, 1.1f, 104, sc_d4_recede_fast },

    { "R1_NEAR_TO_FAR",       "Rack: Near->Far->Near Step Pull",    "RACK",    AF_MODE_VIDEO_AFC,  300, 60.0f, 1.05f,201, sc_r1_near_to_far },
    { "R2_FAR_TO_NEAR",       "Rack: Far->Near->Mid Step Pull",     "RACK",    AF_MODE_VIDEO_AFC,  300, 60.0f, 6.5f, 202, sc_r2_far_to_near },
    { "R3_OCCLUDER_PASS",     "Rack: Passing Foreground Occluder",  "RACK",    AF_MODE_VIDEO_AFC,  300, 60.0f, 2.8f, 203, sc_r3_occluder_pass },
    { "R4_SUDDEN_ENTRY",      "Rack: Sudden Close Subject Entry",   "RACK",    AF_MODE_VIDEO_AFC,  300, 60.0f, 9.0f, 204, sc_r4_sudden_entry },

    { "T1_SMALL_FACE_DIST",   "Track: Distant Small Face (<10%)",   "TRACK",   AF_MODE_VIDEO_AFC,  300, 60.0f, 7.5f, 301, sc_t1_small_face_dist },
    { "T2_LATERAL_BUSY_BG",   "Track: Lateral Pan Over Busy BG",    "TRACK",   AF_MODE_VIDEO_AFC,  300, 60.0f, 2.6f, 302, sc_t2_lateral_pan_busy_bg },
    { "T3_MULTI_CROSS",       "Track: Multi-Person Crossing",       "TRACK",   AF_MODE_VIDEO_AFC,  300, 60.0f, 3.2f, 303, sc_t3_multi_person_cross },

    { "S1_STATIC_NOISY_BG",   "Static: Talking Head + Busy BG",     "STATIC",  AF_MODE_VIDEO_AFC,  300, 60.0f, 1.8f, 401, sc_s1_static_noisy_bg },
    { "S2_LOWLIGHT_FLICKER",  "Static/Slow: ISO6400 + 100Hz LED",   "STATIC",  AF_MODE_VIDEO_AFC,  300, 60.0f, 2.5f, 402, sc_s2_lowlight_flicker },
    { "S3_LOW_TEXTURE",       "Static/Move: Low-Texture Subject",   "STATIC",  AF_MODE_VIDEO_AFC,  300, 60.0f, 3.0f, 403, sc_s3_low_texture_target },
    { "S4_HANDHELD_SWAY",     "Static: Handheld Micro-Sway",        "STATIC",  AF_MODE_VIDEO_AFC,  300, 60.0f, 1.35f,404, sc_s4_handheld_micro_sway },

    { "B1_STILLS_BURST_7FPS", "Burst: Stills AF-C 7fps Approach",   "BURST",   AF_MODE_STILLS_AFC, 300, 60.0f, 8.0f, 501, sc_b1_stills_burst_7fps }
};

static const int k_num_scenarios = (int)(sizeof(k_scenarios) / sizeof(k_scenarios[0]));

int afsim_get_scenario_count(void) { return k_num_scenarios; }

const S5ScenarioSpec *afsim_get_scenario(int idx) {
    if (idx < 0 || idx >= k_num_scenarios) return NULL;
    return &k_scenarios[idx];
}

const S5ScenarioSpec *afsim_find_scenario(const char *id) {
    if (!id) return NULL;
    for (int i = 0; i < k_num_scenarios; i++) {
        if (strcmp(k_scenarios[i].id, id) == 0) return &k_scenarios[i];
    }
    return NULL;
}
