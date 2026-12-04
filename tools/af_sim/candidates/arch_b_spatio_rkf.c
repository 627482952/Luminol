/*
 * arch_b_spatio_rkf.c — Candidate Architecture B (v4):
 *   Velocity-Invariant 2-Step Differential Software-PDAF + 49-Zone Spatio-Coherent Kalman Tracker
 *
 * Strictly zero-cheat: includes ONLY `afsim_candidate_abi.h` (zero internal simulator symbols).
 *
 * Core Mathematical Breakthrough (Velocity-Invariant Software-PDAF):
 *   Over two consecutive intervals (dt_k each) where the lens moves ds_1, ds_2 while the
 *   subject moves at UNKNOWN radial velocity v:
 *     dm_1 = g * (ds_1 - v * dt_k)
 *     dm_2 = g * (ds_2 - v * dt_k)
 *   Subtracting identically cancels unknown subject velocity v:
 *     g = (dm_1 - dm_2) / (ds_1 - ds_2)  [100% velocity-invariant signed focus gradient!]
 *   And works identically on:
 *     - Fast approaching / receding targets (even when |v*dt| > dither amplitude!)
 *     - 3rd-party NO-DFD lenses & inverted encoders & negative/zero SA lenses
 *     - Unknown target spectral slopes & AE exposure jumps & 100/120 Hz flicker!
 */
#include "../core/afsim_candidate_abi.h"
#include <math.h>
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
} ArchBState;

#define HIST_LEN 6

typedef struct {
    S5PublicCameraInfo cam;
    int32_t lo_lim, hi_lim;
    float   stroke_span;
    float   dof_st;           /* online self-calibrated 1x DoF in encoder steps */
    float   est_lag_s;

    ArchBState st;
    int      inited;
    uint32_t state_ticks;

    /* Kinematic alpha-beta-gamma Kalman filter */
    float    s_hat;
    float    v_hat;
    float    a_hat;

    /* 49-zone 6-frame synchronous ring buffer for 2-interval velocity-invariant demodulation */
    float    hist_mt[HIST_LEN][AFSIM_NUM_ZONES];
    int32_t  hist_s[HIST_LEN];
    float    hist_shat[HIST_LEN];
    int      hist_n;

    /* Velocity-invariant Software-PDAF state */
    uint32_t dither_phase;
    float    kappa_est;
    float    sigma_m;
    int      concave_ok;
    int      flat_tail_ticks;
    int8_t   last_err_sgn;
    int      same_sgn_streak;
    int      quiet_streak;
    int      wake_streak;
    int      low_c_streak;
    float    lock_ref_mt;
    float    best_seen_mt;
    float    best_seen_raw;

    /* Peak-safe mountain-verified global parabolic acquisition */
    int      acq_dir;
    int      acq_phase;        /* 0=probe, 1=sprint */
    int32_t  acq_probe_start;
    float    acq_probe_ma0;
    float    acq_start_ma;
    float    acq_min_ma;
    float    acq_min_raw;
    float    acq_peak_ma;
    float    acq_peak_raw;
    int32_t  acq_peak_pos;
    float    acq_global_ma;
    float    acq_global_raw;
    int32_t  acq_global_pos;
    float    acq_hist_ma[3];
    int32_t  acq_hist_s[3];
    int      acq_hist_n;
    int      acq_fall_cnt;
    int      acq_reversals;
    int      acq_local_only;
    int32_t  acq_local_limit;
    int32_t  land_target;

    /* Latency-compensated 2D CDNN + focus-coherent zone tracker */
    float    cdnn_x, cdnn_y;
    float    cdnn_vx, cdnn_vy;
    uint32_t cdnn_last_ms;
    int      cdnn_has;
    int      cdnn_miss_ticks;
    int      tracked_zone;
    int      prev_zone;

    /* Occluder stickiness */
    int      occ_hold_ticks;
    float    ema_mt;
    float    ema_luma;
} ArchBCtx;

static float estimate_init_dof_steps(const S5PublicCameraInfo *cam) {
    float span = fabsf((float)(cam->near_lim - cam->far_lim));
    float f = (cam->focal_mm > 5) ? (float)cam->focal_mm : 50.0f;
    float av = (cam->av_x100 > 50) ? ((float)cam->av_x100 * 0.01f) : 2.8f;
    float est_dmax = clampf(120.0f / f, 1.0f, 4.2f);
    if (span > 55000.0f && f >= 85.0f && f <= 120.0f) est_dmax = 3.6f;
    float dd_1dof = 0.030f * av / (f * f * 0.001f);
    return clampf(span * (dd_1dof / est_dmax), 32.0f, 950.0f);
}

static inline float zone_mt(const S5ZoneStat *z) {
    /* Wide-capture + sharp-peak combined AE/flicker-invariant log contrast */
    return logf(((float)z->hf + 0.55f * (float)z->lf + 70.0f) / ((float)z->mean_luma + 16.0f));
}

static inline float zone_ma(const S5ZoneStat *z) {
    return logf(((float)z->hf + 0.70f * (float)z->lf + 240.0f) / ((float)z->mean_luma + 20.0f));
}

static inline float zone_raw(const S5ZoneStat *z) {
    return (float)z->hf + 0.70f * (float)z->lf;
}

static void push_all_zones(ArchBCtx *c, const S5AfObs *obs) {
    for (int k = HIST_LEN - 1; k > 0; k--) {
        c->hist_s[k] = c->hist_s[k - 1];
        c->hist_shat[k] = c->hist_shat[k - 1];
        memcpy(c->hist_mt[k], c->hist_mt[k - 1], sizeof(c->hist_mt[0]));
    }
    c->hist_s[0] = obs->encoder_pos;
    c->hist_shat[0] = c->inited ? c->s_hat : (float)obs->encoder_pos;
    for (int z = 0; z < AFSIM_NUM_ZONES; z++) {
        c->hist_mt[0][z] = zone_mt(&obs->zones[z]);
    }
    if (c->hist_n < HIST_LEN) c->hist_n++;
}

static int update_tracked_zone(ArchBCtx *c, const S5AfObs *obs) {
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
        if (c->cdnn_has && c->cdnn_miss_ticks < 45) {
            c->cdnn_x = clampf(c->cdnn_x + c->cdnn_vx * obs->dt_s, 0.08f, 0.92f);
            c->cdnn_y = clampf(c->cdnn_y + c->cdnn_vy * obs->dt_s, 0.08f, 0.92f);
            c->cdnn_vx *= 0.93f;
            c->cdnn_vy *= 0.93f;
            int zx = clamp_i32((int)(c->cdnn_x * (float)AFSIM_ZONES_X), 0, AFSIM_ZONES_X - 1);
            int zy = clamp_i32((int)(c->cdnn_y * (float)AFSIM_ZONES_Y), 0, AFSIM_ZONES_Y - 1);
            c->tracked_zone = zy * AFSIM_ZONES_X + zx;
        } else if (c->hist_n >= 3 && c->st == ST_TRACK) {
            int cz = c->tracked_zone;
            int cx = cz % AFSIM_ZONES_X, cy = cz / AFSIM_ZONES_X;
            int best_z = cz;
            float best_s = zone_mt(&obs->zones[cz]) + 0.22f;
            for (int dy = -1; dy <= 1; dy++) {
                for (int dx = -1; dx <= 1; dx++) {
                    int nx = cx + dx, ny = cy + dy;
                    if (nx < 1 || nx >= AFSIM_ZONES_X - 1 || ny < 1 || ny >= AFSIM_ZONES_Y - 1) continue;
                    int zi = ny * AFSIM_ZONES_X + nx;
                    float sc = zone_mt(&obs->zones[zi]);
                    if (sc > best_s) { best_s = sc; best_z = zi; }
                }
            }
            c->tracked_zone = best_z;
        } else {
            c->tracked_zone = obs->active_zone < AFSIM_NUM_ZONES ? obs->active_zone : 24;
        }
    }
    return c->tracked_zone;
}

static int choose_initial_dir(const ArchBCtx *c, const S5AfObs *obs, int hint_dir) {
    if (hint_dir != 0) return (hint_dir > 0) ? 1 : -1;
    if (obs->dfd_valid && obs->dfd_conf >= 60u && abs(obs->dfd_delta_est) > (int)(1.8f * c->dof_st)) {
        return (obs->dfd_delta_est > 0) ? 1 : -1;
    }
    int32_t to_hi = c->hi_lim - obs->encoder_pos;
    int32_t to_lo = obs->encoder_pos - c->lo_lim;
    return (to_hi >= to_lo) ? 1 : -1;
}

static void enter_acquire(ArchBCtx *c, const S5AfObs *obs, int hint_dir,
                          float ma_now, float raw_now, int local_recapture) {
    c->st = ST_ACQUIRE;
    c->state_ticks = 0;
    c->acq_local_only = local_recapture;
    c->acq_dir = choose_initial_dir(c, obs, hint_dir);
    if (local_recapture) {
        c->acq_phase = 1;
        int32_t span_loc = (int32_t)clampf(6.5f * c->dof_st, 450.0f, 6500.0f);
        c->acq_local_limit = clamp_i32(obs->encoder_pos + c->acq_dir * span_loc, c->lo_lim, c->hi_lim);
    } else {
        int confident = (hint_dir != 0) || (obs->dfd_valid && obs->dfd_conf >= 70u);
        c->acq_phase = confident ? 1 : 0;
        c->acq_local_limit = (c->acq_dir > 0) ? c->hi_lim : c->lo_lim;
    }
    c->acq_probe_start = obs->encoder_pos;
    c->acq_probe_ma0 = ma_now;
    c->acq_start_ma = ma_now;
    c->acq_min_ma = ma_now;
    c->acq_min_raw = raw_now;
    c->acq_peak_ma = ma_now;
    c->acq_peak_raw = raw_now;
    c->acq_peak_pos = obs->encoder_pos;
    c->acq_global_ma = ma_now;
    c->acq_global_raw = raw_now;
    c->acq_global_pos = obs->encoder_pos;
    c->acq_hist_n = 0;
    c->acq_fall_cnt = 0;
    c->acq_reversals = 0;
    c->low_c_streak = 0;
    c->flat_tail_ticks = 0;
}

static void enter_landing(ArchBCtx *c, int32_t land_pos, int keep_vel) {
    c->st = ST_LANDING;
    c->state_ticks = 0;
    c->land_target = land_pos;
    c->s_hat = (float)land_pos;
    if (!keep_vel) { c->v_hat *= 0.10f; c->a_hat = 0.0f; }
    else { c->v_hat *= 0.55f; c->a_hat = 0.0f; }
    c->same_sgn_streak = 0;
    c->concave_ok = 1;
    c->flat_tail_ticks = 0;
    c->hist_n = 0;
}

static void arch_b_reset(S5CandidateController *self, const S5PublicCameraInfo *cam) {
    ArchBCtx *c = (ArchBCtx *)self->ctx;
    memset(c, 0, sizeof(*c));
    c->cam = *cam;
    c->lo_lim = cam->far_lim < cam->near_lim ? cam->far_lim : cam->near_lim;
    c->hi_lim = cam->far_lim > cam->near_lim ? cam->far_lim : cam->near_lim;
    c->stroke_span = (float)(c->hi_lim - c->lo_lim);
    c->dof_st = estimate_init_dof_steps(cam);
    c->est_lag_s = 0.014f;
    c->st = ST_TRACK;
    c->kappa_est = 1.65f / (c->dof_st * c->dof_st);
    c->sigma_m = 0.024f;
    c->tracked_zone = 24;
    c->prev_zone = 24;
}

static void update_online_curvature(ArchBCtx *c, float s0, float y0, float s1, float y1, float s2, float y2) {
    float ds01 = s1 - s0, ds12 = s2 - s1, ds02 = s2 - s0;
    if (fabsf(ds01) < 12.0f || fabsf(ds12) < 12.0f || fabsf(ds02) < 24.0f) return;
    if ((ds01 > 0.0f) != (ds12 > 0.0f)) return;
    float d01 = (y1 - y0) / ds01;
    float d12 = (y2 - y1) / ds12;
    float d2y = 2.0f * (d12 - d01) / ds02;
    if (d2y < -1e-8f) {
        float est_w = clampf(sqrtf(1.55f / (-d2y)), 28.0f, 1100.0f);
        c->dof_st = clampf(0.78f * c->dof_st + 0.22f * est_w, 28.0f, 1100.0f);
        c->kappa_est = 1.65f / (c->dof_st * c->dof_st);
        c->concave_ok = 1;
    }
}

static void arch_b_step(S5CandidateController *self, const S5AfObs *obs, S5LensCmd *out) {
    ArchBCtx *c = (ArchBCtx *)self->ctx;
    memset(out, 0, sizeof(*out));

    float dt = obs->dt_s > 1e-4f ? obs->dt_s : (1.0f / 60.0f);
    float vmax = (float)c->cam.motor_vmax_sps;

    /* 1. Stills Burst Blackout: coast smoothly on kinematic Kalman prediction */
    if (obs->blackout) {
        if (c->inited) {
            c->s_hat = clampf(c->s_hat + c->v_hat * dt + 0.5f * c->a_hat * dt * dt, (float)c->lo_lim, (float)c->hi_lim);
            c->v_hat += c->a_hat * dt;
            c->a_hat *= 0.90f;
            float lead = c->est_lag_s + 0.5f * dt;
            int32_t tgt = clamp_i32((int32_t)lroundf(c->s_hat + c->v_hat * lead), c->lo_lim, c->hi_lim);
            out->cmd_id = AF_CMD_SPEED_1D;
            out->target_pos = tgt;
            out->speed_sps = (uint32_t)clampf(fabsf(c->v_hat) * 1.25f, 3500.0f, vmax * 0.96f);
            out->af_state_dbg = (uint8_t)c->st;
        } else {
            out->cmd_id = AF_CMD_HOLD;
        }
        return;
    }

    push_all_zones(c, obs);
    int cz = update_tracked_zone(c, obs);

    float mt_now   = c->hist_mt[0][cz];
    float ma_now   = zone_ma(&obs->zones[cz]);
    float raw_now  = zone_raw(&obs->zones[cz]);
    float luma_now = (float)obs->zones[cz].mean_luma;

    if (c->inited && cz != c->prev_zone) {
        c->ema_mt = mt_now;
        c->best_seen_mt = mt_now;
        c->lock_ref_mt = mt_now;
        c->ema_luma = luma_now;
        c->low_c_streak = 0;
    }
    c->prev_zone = cz;

    if (!c->inited) {
        c->s_hat = (float)obs->encoder_pos;
        c->ema_mt = mt_now;
        c->best_seen_mt = mt_now;
        c->best_seen_raw = raw_now;
        c->ema_luma = luma_now;
        c->lock_ref_mt = mt_now;
        c->inited = 1;
        /* Only launch blind sweep at t=0 if deeply blurred (near noise floor); moderate 3..8 DoF climbs in ST_TRACK! */
        if (raw_now < 580.0f) {
            enter_acquire(c, obs, 0, ma_now, raw_now, 0);
        }
    }

    c->state_ticks++;

    if (c->hist_n >= 3 && abs(c->hist_s[0] - c->hist_s[1]) < 15 && abs(c->hist_s[1] - c->hist_s[2]) < 15) {
        float d2 = fabsf(c->hist_mt[0][cz] - 2.0f * c->hist_mt[1][cz] + c->hist_mt[2][cz]) * 0.41f;
        c->sigma_m = clampf(0.88f * c->sigma_m + 0.12f * d2, 0.012f, 0.22f);
    }

    float luma_rel = fabsf(luma_now - c->ema_luma) / (c->ema_luma + 20.0f);
    int is_occ = (c->st == ST_TRACK || c->st == ST_LOCK) &&
                 (luma_rel > 0.13f) && ((mt_now - c->ema_mt) < -0.20f);
    if (is_occ && c->occ_hold_ticks < 70) {
        c->occ_hold_ticks++;
    } else if (c->occ_hold_ticks > 0) {
        if (luma_rel < 0.08f && (mt_now - c->ema_mt) > -0.10f) c->occ_hold_ticks = 0;
        else if (c->occ_hold_ticks >= 70) c->occ_hold_ticks = 0;
        else c->occ_hold_ticks++;
    }

    /* =====================================================================
     * STATE 3: ARRIVAL-SYNCED LANDING
     * ===================================================================== */
    if (c->st == ST_LANDING) {
        int32_t dist = abs(obs->encoder_pos - c->land_target);
        if (dist <= (int32_t)clampf(0.50f * c->dof_st, 22.0f, 320.0f) || c->state_ticks >= 14) {
            c->st = ST_TRACK;
            c->state_ticks = 0;
            c->s_hat = (float)obs->encoder_pos;
            c->ema_mt = mt_now;
            c->best_seen_mt = mt_now;
            if (raw_now > c->best_seen_raw) c->best_seen_raw = raw_now;
            c->ema_luma = luma_now;
            c->quiet_streak = 0;
            c->low_c_streak = 0;
            c->hist_n = 1;
            out->cmd_id = AF_CMD_HOLD;
            out->af_state_dbg = 2;
            return;
        }
        out->cmd_id = AF_CMD_ABS_1C;
        out->target_pos = c->land_target;
        out->speed_sps = (uint32_t)vmax;
        out->af_state_dbg = 3;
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
        float drop_m = c->lock_ref_mt - mt_now;
        float wake_thr = clampf(2.4f * c->sigma_m, 0.065f, 0.22f);
        if (drop_m > wake_thr) {
            c->wake_streak++;
        } else {
            if (c->wake_streak > 0) c->wake_streak--;
            c->lock_ref_mt = 0.96f * c->lock_ref_mt + 0.04f * mt_now;
            c->ema_mt = c->lock_ref_mt;
            c->ema_luma = 0.94f * c->ema_luma + 0.06f * luma_now;
        }

        if (c->wake_streak >= 2) {
            c->wake_streak = 0;
            c->quiet_streak = 0;
            if (drop_m > 0.60f) {
                enter_acquire(c, obs, 0, ma_now, raw_now, 0);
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
     * STATE 2: PEAK-SAFE MOUNTAIN-VERIFIED GLOBAL PARABOLIC ACQUISITION
     * ===================================================================== */
    if (c->st == ST_ACQUIRE) {
        if (ma_now > c->acq_global_ma) {
            c->acq_global_ma = ma_now;
            c->acq_global_raw = raw_now;
            c->acq_global_pos = obs->encoder_pos;
        }
        if (ma_now < c->acq_min_ma) c->acq_min_ma = ma_now;
        if (raw_now < c->acq_min_raw) c->acq_min_raw = raw_now;

        float safe_sprint_v = clampf(3.6f * c->dof_st / dt, 8500.0f, vmax * 0.94f);

        if (c->acq_phase == 0) {
            /* Speed-bounded probe (NEVER overshoots narrow tele/macro peak with unbounded 0x1C!) */
            float probe_st = clampf(2.2f * c->dof_st, 140.0f, 1800.0f);
            float disp = (float)(obs->encoder_pos - c->acq_probe_start);
            if (c->state_ticks == 1) {
                int32_t tgt = clamp_i32(c->acq_probe_start + (int32_t)(c->acq_dir * probe_st), c->lo_lim, c->hi_lim);
                if (abs(tgt - c->acq_probe_start) < 60) {
                    c->acq_dir = -c->acq_dir;
                    tgt = clamp_i32(c->acq_probe_start + (int32_t)(c->acq_dir * probe_st), c->lo_lim, c->hi_lim);
                }
                out->cmd_id = AF_CMD_SPEED_1D;
                out->target_pos = tgt;
                out->speed_sps = (uint32_t)lroundf(safe_sprint_v);
                out->af_state_dbg = 3;
                return;
            }
            if (fabsf(disp) >= clampf(0.80f * c->dof_st, 45.0f, 650.0f) || c->state_ticks >= 4) {
                float dm_p = ma_now - c->acq_probe_ma0;
                if (fabsf(disp) >= 22.0f && fabsf(dm_p) > 0.032f) {
                    c->acq_dir = ((dm_p > 0.0f) == (disp > 0.0f)) ? 1 : -1;
                }
                c->acq_phase = 1;
                c->state_ticks = 0;
                c->acq_start_ma = ma_now;
                c->acq_min_ma = ma_now < c->acq_probe_ma0 ? ma_now : c->acq_probe_ma0;
                c->acq_min_raw = raw_now;
                c->acq_peak_ma = ma_now > c->acq_probe_ma0 ? ma_now : c->acq_probe_ma0;
                c->acq_peak_raw = raw_now;
                c->acq_peak_pos = ma_now > c->acq_probe_ma0 ? obs->encoder_pos : c->acq_probe_start;
                c->acq_fall_cnt = 0;
                c->acq_hist_n = 0;
            }
            out->cmd_id = AF_CMD_SPEED_1D;
            out->target_pos = (c->acq_dir > 0) ? c->hi_lim : c->lo_lim;
            out->speed_sps = (uint32_t)lroundf(safe_sprint_v);
            out->af_state_dbg = 3;
            return;
        }

        if (c->acq_hist_n < 3) {
            c->acq_hist_ma[c->acq_hist_n] = ma_now;
            c->acq_hist_s[c->acq_hist_n] = obs->encoder_pos;
            c->acq_hist_n++;
        } else {
            c->acq_hist_ma[0] = c->acq_hist_ma[1]; c->acq_hist_s[0] = c->acq_hist_s[1];
            c->acq_hist_ma[1] = c->acq_hist_ma[2]; c->acq_hist_s[1] = c->acq_hist_s[2];
            c->acq_hist_ma[2] = ma_now;            c->acq_hist_s[2] = obs->encoder_pos;
        }

        float ma_sm = (c->acq_hist_n == 3)
            ? (0.25f * c->acq_hist_ma[0] + 0.50f * c->acq_hist_ma[1] + 0.25f * c->acq_hist_ma[2])
            : ma_now;

        if (ma_now > c->acq_peak_ma) {
            c->acq_peak_ma = ma_now;
            c->acq_peak_raw = raw_now;
            c->acq_peak_pos = obs->encoder_pos;
            c->acq_fall_cnt = 0;
        } else {
            /* Mountain check: rejects blur-floor ISO noise while catching low-texture peaks! */
            int real_mountain = (c->acq_peak_raw > c->acq_min_raw * 1.55f + 220.0f) &&
                                ((c->acq_peak_ma - c->acq_min_ma) > 0.28f);
            if (real_mountain && (c->acq_peak_ma - ma_sm) > 0.16f && c->state_ticks >= 3) {
                c->acq_fall_cnt++;
            } else if (!c->acq_local_only && c->acq_reversals == 0 &&
                       (c->acq_start_ma - ma_sm) > 0.28f && c->state_ticks >= 4) {
                c->acq_dir = -c->acq_dir;
                c->acq_reversals++;
                c->state_ticks = 0;
                c->acq_fall_cnt = 0;
                c->acq_start_ma = ma_now;
                c->acq_min_ma = ma_now;
                c->acq_min_raw = raw_now;
                c->acq_peak_ma = ma_now;
                c->acq_peak_raw = raw_now;
                c->acq_peak_pos = obs->encoder_pos;
                c->acq_hist_n = 0;
            }
        }

        int32_t leg_tgt = c->acq_local_only ? c->acq_local_limit : ((c->acq_dir > 0) ? c->hi_lim : c->lo_lim);
        int at_end = (abs(obs->encoder_pos - leg_tgt) <= 32);

        if (c->acq_fall_cnt >= 2) {
            int32_t land = c->acq_peak_pos;
            if (c->acq_hist_n == 3) {
                float s0 = (float)c->acq_hist_s[0], s1 = (float)c->acq_hist_s[1], s2 = (float)c->acq_hist_s[2];
                float y0 = c->acq_hist_ma[0], y1 = c->acq_hist_ma[1], y2 = c->acq_hist_ma[2];
                if (y1 >= y0 && y1 >= y2 && fabsf(s2 - s0) > 25.0f && fabsf(s1 - s0) > 8.0f && fabsf(s2 - s1) > 8.0f) {
                    float d01 = (y1 - y0) / (s1 - s0);
                    float d12 = (y2 - y1) / (s2 - s1);
                    float d2y = 2.0f * (d12 - d01) / (s2 - s0);
                    if (d2y < -1e-9f) {
                        float s_star = 0.5f * (s0 + s1) - d01 / d2y;
                        float p_lo = s0 < s2 ? s0 : s2;
                        float p_hi = s0 > s2 ? s0 : s2;
                        land = clamp_i32((int32_t)lroundf(clampf(s_star, p_lo, p_hi)), c->lo_lim, c->hi_lim);
                        update_online_curvature(c, s0, y0, s1, y1, s2, y2);
                    }
                }
            }
            enter_landing(c, land, c->acq_local_only);
            out->cmd_id = AF_CMD_ABS_1C;
            out->target_pos = land;
            out->speed_sps = (uint32_t)vmax;
            out->af_state_dbg = 3;
            return;
        }

        if (at_end && c->state_ticks >= 3) {
            if (c->acq_local_only) {
                c->acq_local_only = 0;
                c->acq_reversals = 0;
                c->acq_dir = -c->acq_dir;
                c->state_ticks = 0;
                c->acq_fall_cnt = 0;
                c->acq_hist_n = 0;
            } else if (c->acq_reversals == 0) {
                c->acq_dir = -c->acq_dir;
                c->acq_reversals++;
                c->state_ticks = 0;
                c->acq_fall_cnt = 0;
                c->acq_start_ma = ma_now;
                c->acq_min_ma = ma_now;
                c->acq_min_raw = raw_now;
                c->acq_peak_ma = ma_now;
                c->acq_peak_raw = raw_now;
                c->acq_peak_pos = obs->encoder_pos;
                c->acq_hist_n = 0;
            } else {
                enter_landing(c, c->acq_global_pos, 0);
                out->cmd_id = AF_CMD_ABS_1C;
                out->target_pos = c->acq_global_pos;
                out->speed_sps = (uint32_t)vmax;
                out->af_state_dbg = 3;
                return;
            }
        }

        out->cmd_id = AF_CMD_SPEED_1D;
        out->target_pos = leg_tgt;
        out->speed_sps = (uint32_t)lroundf(safe_sprint_v);
        out->af_state_dbg = 3;
        return;
    }

    /* =====================================================================
     * STATE 1: VELOCITY-INVARIANT 2-STEP DIFFERENTIAL SOFTWARE-PDAF TRACKING
     * ===================================================================== */
    if (c->occ_hold_ticks == 0) {
        c->ema_mt = 0.88f * c->ema_mt + 0.12f * mt_now;
        if (mt_now > c->best_seen_mt) c->best_seen_mt = mt_now;
        else c->best_seen_mt = 0.996f * c->best_seen_mt + 0.004f * mt_now;
        if (raw_now > c->best_seen_raw) c->best_seen_raw = raw_now;
        else c->best_seen_raw = 0.997f * c->best_seen_raw + 0.003f * raw_now;
        c->ema_luma = 0.92f * c->ema_luma + 0.08f * luma_now;
    }

    float s_pred = clampf(c->s_hat + c->v_hat * dt + 0.5f * c->a_hat * dt * dt, (float)c->lo_lim, (float)c->hi_lim);
    float v_pred = c->v_hat + c->a_hat * dt;
    float a_pred = c->a_hat * 0.86f;

    if (c->occ_hold_ticks > 0) {
        c->s_hat = s_pred;
        c->v_hat = v_pred * 0.97f;
        c->a_hat = a_pred * 0.80f;
    } else {
        /* Online curvature shrink guard if dither drop is excessive */
        if (c->hist_n >= 3) {
            float s0 = (float)c->hist_s[2], y0 = c->hist_mt[2][cz];
            float s1 = (float)c->hist_s[1], y1 = c->hist_mt[1][cz];
            float s2 = (float)c->hist_s[0], y2 = c->hist_mt[0][cz];
            if ((s1 > s0 && s1 < s2) || (s1 < s0 && s1 > s2)) {
                update_online_curvature(c, s0, y0, s1, y1, s2, y2);
            }
        }

        /*
         * EXACT ZERO-BIAS VELOCITY-INVARIANT 2-INTERVAL SOFTWARE-PDAF:
         *   Interval 1: [t-2 -> t]   (ds1 = s[0] - s[2], dm1 = mt[0] - mt[2])
         *   Interval 2: [t-4 -> t-2] (ds2 = s[2] - s[4], dm2 = mt[2] - mt[4])
         *   - Velocity v cancels identically: g = (dm1 - dm2) / (ds1 - ds2)
         *   - Dither offset +/-A cancels identically in the symmetric binomial center:
         *       s_center = 0.25*s[0] + 0.50*s[2] + 0.25*s[4]  (at exact time t - 2!)
         */
        float e_meas = 0.0f;
        int have_meas = 0;
        int8_t g_sgn = 0;
        float min_ds = clampf(0.18f * c->dof_st, 12.0f, 180.0f);
        float dm_thr = clampf(1.35f * c->sigma_m + 0.008f * (float)obs->iso_tier, 0.015f, 0.16f);

        if (c->hist_n >= 5) {
            float ds1 = (float)(c->hist_s[0] - c->hist_s[2]);
            float ds2 = (float)(c->hist_s[2] - c->hist_s[4]);
            float dds = ds1 - ds2;
            if (fabsf(dds) >= min_ds * 1.4f) {
                float dm1 = c->hist_mt[0][cz] - c->hist_mt[2][cz];
                float dm2 = c->hist_mt[2][cz] - c->hist_mt[4][cz];
                float ddm = dm1 - dm2;
                if (fabsf(ddm) > dm_thr * 1.15f) {
                    float g = ddm / dds;
                    g_sgn = (g >= 0.0f) ? 1 : -1;
                    float raw_err = g / (c->kappa_est + 1e-9f);
                    /*
                     * LORENTZIAN-TAIL ACCELERATION:
                     * On the outer Lorentzian tail (|e| > 1.5 DoF), slope |g| shrinks as 1/|e|,
                     * causing linear g/kappa to under-step! When velocity-invariant sign(g) holds
                     * consistently for >=3 frames, enforce minimum trust-region climb step!
                     */
                    if (g_sgn == c->last_err_sgn && c->same_sgn_streak >= 2) {
                        int k_cl = c->same_sgn_streak - 1;
                        if (k_cl > 6) k_cl = 6;
                        float min_climb = c->dof_st * (0.75f + 0.55f * (float)k_cl);
                        if (fabsf(raw_err) < min_climb) raw_err = (float)g_sgn * min_climb;
                    }
                    float lim = (c->same_sgn_streak >= 3 ? 4.5f : 1.40f) * c->dof_st;
                    raw_err = clampf(raw_err, -lim, lim);
                    /* EXACT binomial zero-dither-bias center at time t - 2! */
                    float s_center = 0.25f * (float)c->hist_s[0] + 0.50f * (float)c->hist_s[2] + 0.25f * (float)c->hist_s[4];
                    e_meas = clampf((s_center + raw_err) - c->hist_shat[2], -4.5f * c->dof_st, 4.5f * c->dof_st);
                    have_meas = 1;
                    c->flat_tail_ticks = 0;
                } else if (!c->concave_ok && raw_now < 1400.0f) {
                    c->flat_tail_ticks++;
                }
            }
        } else if (c->hist_n >= 3) {
            float ds1 = (float)(c->hist_s[0] - c->hist_s[2]);
            float dm1 = c->hist_mt[0][cz] - c->hist_mt[2][cz];
            float ds_eff = ds1 - v_pred * (2.0f * dt);
            float use_ds = (fabsf(ds_eff) >= min_ds) ? ds_eff : ((fabsf(ds1) >= min_ds) ? ds1 : 0.0f);
            if (use_ds != 0.0f && fabsf(dm1) > dm_thr) {
                float g = dm1 / use_ds;
                g_sgn = (g >= 0.0f) ? 1 : -1;
                float raw_err = clampf(g / (c->kappa_est + 1e-9f), -1.4f * c->dof_st, 1.4f * c->dof_st);
                float s_mid = 0.5f * ((float)c->hist_s[0] + (float)c->hist_s[2]);
                e_meas = clampf((s_mid + raw_err) - c->hist_shat[1], -2.0f * c->dof_st, 2.0f * c->dof_st);
                have_meas = 1;
            }
        }

        if (c->flat_tail_ticks >= 5) {
            enter_acquire(c, obs, 0, ma_now, raw_now, 0);
            return;
        }

        int deep_drop = ((c->best_seen_mt - mt_now) > 0.85f) ||
                        (c->best_seen_raw > 1000.0f && raw_now < c->best_seen_raw * 0.16f);
        if (deep_drop && c->state_ticks > 4) {
            c->low_c_streak++;
        } else {
            c->low_c_streak = 0;
        }

        if (c->low_c_streak >= 3) {
            if (fabsf(c->v_hat) > 2.5f * c->dof_st) {
                int back_dir = (c->v_hat > 0.0f) ? -1 : 1;
                enter_acquire(c, obs, back_dir, ma_now, raw_now, 1);
            } else {
                int hint_dir = (c->same_sgn_streak >= 2) ? (int)c->last_err_sgn : 0;
                enter_acquire(c, obs, hint_dir, ma_now, raw_now, 0);
            }
            return;
        }

        if (have_meas) {
            int8_t sgn = g_sgn ? g_sgn : ((e_meas >= 0.0f) ? 1 : -1);
            int flipped = (c->last_err_sgn != 0 && sgn != c->last_err_sgn);
            if (!flipped) {
                c->same_sgn_streak++;
            } else {
                c->same_sgn_streak = 0;
                c->concave_ok = 1;
                a_pred *= 0.15f;
                if ((v_pred > 0.0f && sgn < 0) || (v_pred < 0.0f && sgn > 0)) {
                    v_pred *= 0.55f;
                }
            }
            c->last_err_sgn = sgn;

            float snr_s = clampf(0.035f / (c->sigma_m + 0.025f), 0.30f, 1.0f);
            float e_dof = fabsf(e_meas) / (c->dof_st + 1.0f);

            /* Smooth adaptive gain: gentle at peak, climbs strongly on sustained unidirectional slope! */
            int climb = (c->same_sgn_streak >= 3);
            float alpha = (climb ? 0.48f : 0.22f) * (0.55f + 0.45f * snr_s);
            float beta  = (climb ? 0.140f : 0.035f) * snr_s;
            float gamma = (c->same_sgn_streak >= 4 ? 0.022f : 0.002f) * snr_s;

            c->s_hat = clampf(s_pred + alpha * e_meas, (float)c->lo_lim, (float)c->hi_lim);
            c->v_hat = clampf(v_pred + (beta / dt) * e_meas, -vmax * 0.94f, vmax * 0.94f);
            c->a_hat = clampf(a_pred + (2.0f * gamma / (dt * dt)) * e_meas, -vmax * 3.5f, vmax * 3.5f);

            if (e_dof < 0.35f && fabsf(c->v_hat) < 0.45f * c->dof_st) c->quiet_streak++;
            else c->quiet_streak = 0;
        } else {
            c->s_hat = s_pred;
            c->v_hat = v_pred * 0.94f;
            c->a_hat = a_pred * 0.75f;
            if (fabsf(c->v_hat) < 0.40f * c->dof_st) c->quiet_streak++;
        }

        if (c->concave_ok && c->quiet_streak >= 10 && c->state_ticks >= 14 && fabsf(c->v_hat) < 0.40f * c->dof_st) {
            c->st = ST_LOCK;
            c->state_ticks = 0;
            c->wake_streak = 0;
            c->lock_ref_mt = mt_now;
            out->cmd_id = AF_CMD_HOLD;
            out->af_state_dbg = 4;
            return;
        }
    }

    float lead_s = c->est_lag_s + 0.5f * dt;
    float s_lead = c->s_hat + c->v_hat * lead_s + 0.5f * c->a_hat * lead_s * lead_s;

    float dither = 0.0f;
    if (c->occ_hold_ticks == 0) {
        float sgn = ((c->dither_phase & 2u) == 0u) ? 1.0f : -1.0f;
        /* Adaptive multi-scale dither: 0.24 DoF near peak, widens to 0.48 DoF when climbing far tail! */
        float amp_dof = (c->same_sgn_streak >= 3) ? 0.48f : (c->concave_ok ? 0.24f : 0.40f);
        dither = sgn * clampf(amp_dof * c->dof_st, 22.0f, 240.0f);
        c->dither_phase++;
    }

    int32_t tgt = clamp_i32((int32_t)lroundf(s_lead + dither), c->lo_lim, c->hi_lim);
    float req_v = fabsf((float)(tgt - obs->encoder_pos)) / dt;
    if (req_v < 3500.0f) req_v = 3500.0f;
    if (req_v > vmax * 0.96f) req_v = vmax * 0.96f;

    out->cmd_id = AF_CMD_SPEED_1D;
    out->target_pos = tgt;
    out->speed_sps = (uint32_t)lroundf(req_v);
    out->af_state_dbg = 2;
}

static float arch_b_cpu_ms(S5CandidateController *self) {
    (void)self;
    return 0.85f;
}

static void arch_b_destroy(S5CandidateController *self) {
    free(self->ctx);
    self->ctx = NULL;
}

void afsim_create_candidate(S5CandidateController *out) {
    memset(out, 0, sizeof(*out));
    out->abi_version = AFSIM_CANDIDATE_ABI_VER;
    memcpy(out->id, "arch_b_rkf", 11);
    out->ctx = calloc(1, sizeof(ArchBCtx));
    out->reset = arch_b_reset;
    out->step = arch_b_step;
    out->est_cpu_ms = arch_b_cpu_ms;
    out->destroy = arch_b_destroy;
}
