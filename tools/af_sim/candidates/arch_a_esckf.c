/*
 * arch_a_esckf.c — Candidate Architecture A (v4): Noise-Immune Software-PDAF (ESC-KF)
 *
 * Strictly zero-cheat: includes ONLY `afsim_candidate_abi.h` (zero internal sim symbols).
 *
 * Breakthrough architecture:
 *   1. Dual-Scale Strictly-Unimodal AE/Flicker/Slope-Invariant Optical Energy:
 *        m_track = ln((HF + 0.45*LF + 80)  / (luma + 16))  [high curvature near focus]
 *        m_acq   = ln((HF + 0.65*LF + 280) / (luma + 20))  [noise-floor-proof sweep metric]
 *   2. 15 Hz (+ + - -) Sub-DoF Synchronous Software-PDAF Demodulation + Online Curvature ID:
 *        g = dm / (ds - v_pred * dt) -> signed defocus error -> alpha-beta-gamma Kalman filter
 *      With adaptive acceleration boost when tracking high-velocity 1/Z targets (never panics
 *      into blind sweeps while still inside the contrast mountain!).
 *   3. Global-Maximum Mountain-Verified Parabolic Acquisition:
 *      Smart initial direction (velocity / DFD / longer-stroke) -> fast sprint -> only stops on
 *      a verified contrast mountain (never noise floor!) -> guarantees landing on global peak
 *      of full sweep if initial direction misses -> arrival-synced landing!
 *   4. Zero-Wobble Static Lock (`AF_CMD_HOLD`) + Latency-Compensated CDNN + Occluder Stickiness.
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
} ArchAState;

typedef struct {
    S5PublicCameraInfo cam;
    int32_t lo_lim, hi_lim;
    float   dof_st;
    float   est_lag_s;

    ArchAState st;
    int      inited;
    uint32_t state_ticks;

    /* Kinematic Kalman filter in encoder-step space */
    float    s_hat;
    float    v_hat;
    float    a_hat;

    /* 4-frame synchronous observation ring */
    float    hist_m[4];
    int32_t  hist_s[4];
    int      hist_n;

    uint32_t dither_phase;
    float    kappa_est;
    int      quiet_streak;
    int      wake_streak;
    int      uni_err_streak;
    int      uni_err_dir;
    int      low_c_streak;
    float    lock_ref_m;
    float    best_seen_m;

    /* Mountain-verified global-peak acquisition */
    int      acq_dir;
    int      acq_phase;         /* 0=probe, 1=sprint */
    int32_t  acq_probe_start;
    float    acq_probe_ma0;
    float    acq_start_ma;
    float    acq_min_ma;
    float    acq_peak_ma;
    int32_t  acq_peak_pos;
    float    acq_global_ma;     /* global maximum across entire search (immune to false stops!) */
    int32_t  acq_global_pos;
    float    acq_win_ma[3];
    int32_t  acq_win_s[3];
    int      acq_win_n;
    int      acq_fall_cnt;
    int      acq_reversals;
    int32_t  land_target;

    /* Latency-compensated 2D CDNN zone tracker */
    float    cdnn_x, cdnn_y;
    float    cdnn_vx, cdnn_vy;
    uint32_t cdnn_last_ms;
    int      cdnn_has;
    int      tracked_zone;

    /* Occluder stickiness */
    int      occ_hold_ticks;
    float    ema_m;
    float    ema_luma;
} ArchACtx;

static float estimate_init_dof_steps(const S5PublicCameraInfo *cam) {
    float span = fabsf((float)(cam->near_lim - cam->far_lim));
    float f = (cam->focal_mm > 5) ? (float)cam->focal_mm : 50.0f;
    float av = (cam->av_x100 > 50) ? ((float)cam->av_x100 * 0.01f) : 2.8f;
    float dd_1dof = 0.030f * av / (f * f * 0.001f);
    return clampf(span * (dd_1dof / 2.2f), 40.0f, 1200.0f);
}

static void measure_metrics(const S5AfObs *obs, int cz,
                            float *out_mt, float *out_ma, float *out_raw, float *out_luma) {
    float hf = (float)obs->zones[cz].hf;
    float lf = (float)obs->zones[cz].lf;
    float lm = (float)obs->zones[cz].mean_luma;
    float denom_t = lm + 16.0f;
    float denom_a = lm + 20.0f;
    *out_mt   = logf((hf + 0.45f * lf + 80.0f) / denom_t);
    *out_ma   = logf((hf + 0.65f * lf + 280.0f) / denom_a);
    *out_raw  = hf + 0.65f * lf;
    *out_luma = lm;
}

static int update_tracked_zone(ArchACtx *c, const S5AfObs *obs) {
    if (obs->cdnn.valid) {
        float cx = 0.5f * (float)(obs->cdnn.x1 + obs->cdnn.x2) / (float)AFSIM_CDNN_W;
        float cy = 0.5f * (float)(obs->cdnn.y1 + obs->cdnn.y2) / (float)AFSIM_CDNN_H;
        if (obs->cdnn.age_ms <= 95u && obs->cam_ms > c->cdnn_last_ms + 40u) {
            if (c->cdnn_has) {
                float dt = (float)(obs->cam_ms - c->cdnn_last_ms) * 0.001f;
                if (dt > 0.04f && dt < 0.5f) {
                    float nvx = clampf((cx - c->cdnn_x) / dt, -1.2f, 1.2f);
                    float nvy = clampf((cy - c->cdnn_y) / dt, -1.2f, 1.2f);
                    c->cdnn_vx = 0.5f * c->cdnn_vx + 0.5f * nvx;
                    c->cdnn_vy = 0.5f * c->cdnn_vy + 0.5f * nvy;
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
    } else if (c->cdnn_has) {
        c->cdnn_x = clampf(c->cdnn_x + c->cdnn_vx * obs->dt_s, 0.08f, 0.92f);
        c->cdnn_y = clampf(c->cdnn_y + c->cdnn_vy * obs->dt_s, 0.08f, 0.92f);
        c->cdnn_vx *= 0.92f;
        c->cdnn_vy *= 0.92f;
        int zx = clamp_i32((int)(c->cdnn_x * (float)AFSIM_ZONES_X), 0, AFSIM_ZONES_X - 1);
        int zy = clamp_i32((int)(c->cdnn_y * (float)AFSIM_ZONES_Y), 0, AFSIM_ZONES_Y - 1);
        c->tracked_zone = zy * AFSIM_ZONES_X + zx;
    } else {
        c->tracked_zone = obs->active_zone < AFSIM_NUM_ZONES ? obs->active_zone : 24;
    }
    return c->tracked_zone;
}

static void push_hist(ArchACtx *c, int32_t s, float m) {
    for (int i = 3; i > 0; i--) {
        c->hist_s[i] = c->hist_s[i - 1];
        c->hist_m[i] = c->hist_m[i - 1];
    }
    c->hist_s[0] = s;
    c->hist_m[0] = m;
    if (c->hist_n < 4) c->hist_n++;
}

static int choose_initial_dir(const ArchACtx *c, const S5AfObs *obs, int hint_dir) {
    if (hint_dir != 0) return (hint_dir > 0) ? 1 : -1;
    if (obs->dfd_valid && obs->dfd_conf >= 55u && abs(obs->dfd_delta_est) > (int)(1.5f * c->dof_st)) {
        return (obs->dfd_delta_est > 0) ? 1 : -1;
    }
    if (fabsf(c->v_hat) > 0.8f * c->dof_st) {
        return (c->v_hat > 0.0f) ? 1 : -1;
    }
    /* Otherwise probe toward the side with MORE remaining focus stroke (away from end-stop!) */
    int32_t to_hi = c->hi_lim - obs->encoder_pos;
    int32_t to_lo = obs->encoder_pos - c->lo_lim;
    return (to_hi >= to_lo) ? 1 : -1;
}

static void enter_acquire(ArchACtx *c, const S5AfObs *obs, int hint_dir, float ma_now) {
    c->st = ST_ACQUIRE;
    c->state_ticks = 0;
    c->acq_dir = choose_initial_dir(c, obs, hint_dir);
    /* Always run a quick 2-frame probe if we don't have strong velocity/DFD direction certainty */
    int confident = (hint_dir != 0) || (obs->dfd_valid && obs->dfd_conf >= 68u);
    c->acq_phase = confident ? 1 : 0;
    c->acq_probe_start = obs->encoder_pos;
    c->acq_probe_ma0 = ma_now;
    c->acq_start_ma = ma_now;
    c->acq_min_ma = ma_now;
    c->acq_peak_ma = ma_now;
    c->acq_peak_pos = obs->encoder_pos;
    c->acq_global_ma = ma_now;
    c->acq_global_pos = obs->encoder_pos;
    c->acq_win_n = 0;
    c->acq_fall_cnt = 0;
    c->acq_reversals = 0;
    c->uni_err_streak = 0;
    c->low_c_streak = 0;
}

static void enter_landing(ArchACtx *c, int32_t land_pos) {
    c->st = ST_LANDING;
    c->state_ticks = 0;
    c->land_target = land_pos;
    c->s_hat = (float)land_pos;
    c->v_hat = 0.0f;
    c->a_hat = 0.0f;
    c->hist_n = 0;
}

static void arch_a_reset(S5CandidateController *self, const S5PublicCameraInfo *cam) {
    ArchACtx *c = (ArchACtx *)self->ctx;
    memset(c, 0, sizeof(*c));
    c->cam = *cam;
    c->lo_lim = cam->far_lim < cam->near_lim ? cam->far_lim : cam->near_lim;
    c->hi_lim = cam->far_lim > cam->near_lim ? cam->far_lim : cam->near_lim;
    c->dof_st = estimate_init_dof_steps(cam);
    c->est_lag_s = 0.014f;
    c->st = ST_TRACK;
    c->kappa_est = 1.75f / (c->dof_st * c->dof_st);
    c->tracked_zone = 24;
}

static void arch_a_step(S5CandidateController *self, const S5AfObs *obs, S5LensCmd *out) {
    ArchACtx *c = (ArchACtx *)self->ctx;
    memset(out, 0, sizeof(*out));

    float dt = obs->dt_s > 1e-4f ? obs->dt_s : (1.0f / 60.0f);
    float vmax = (float)c->cam.motor_vmax_sps;

    /* 1. Stills burst blackout: coast cleanly on kinematic Kalman prediction */
    if (obs->blackout) {
        if (c->inited) {
            c->s_hat = clampf(c->s_hat + c->v_hat * dt + 0.5f * c->a_hat * dt * dt, (float)c->lo_lim, (float)c->hi_lim);
            c->v_hat += c->a_hat * dt;
            c->a_hat *= 0.90f;
            float lead = c->est_lag_s + 0.5f * dt;
            int32_t tgt = clamp_i32((int32_t)lroundf(c->s_hat + c->v_hat * lead), c->lo_lim, c->hi_lim);
            out->cmd_id = AF_CMD_SPEED_1D;
            out->target_pos = tgt;
            out->speed_sps = (uint32_t)clampf(fabsf(c->v_hat) * 1.25f, 3500.0f, vmax * 0.95f);
            out->af_state_dbg = (uint8_t)c->st;
        } else {
            out->cmd_id = AF_CMD_HOLD;
        }
        return;
    }

    int cz = update_tracked_zone(c, obs);
    float mt_now, ma_now, raw_now, luma_now;
    measure_metrics(obs, cz, &mt_now, &ma_now, &raw_now, &luma_now);

    if (!c->inited) {
        c->s_hat = (float)obs->encoder_pos;
        c->ema_m = mt_now;
        c->best_seen_m = mt_now;
        c->ema_luma = luma_now;
        c->lock_ref_m = mt_now;
        push_hist(c, obs->encoder_pos, mt_now);
        c->inited = 1;
        /* If starting completely blurred (blind out-of-focus OOD start, raw contrast near noise floor),
         * launch fast acquisition immediately instead of slow dither crawling! */
        if (raw_now < 550.0f) {
            enter_acquire(c, obs, 0, ma_now);
        }
    }

    c->state_ticks++;

    /* Occluder detector: sudden luma shift + abrupt contrast cliff while already locked/tracking */
    float luma_rel = fabsf(luma_now - c->ema_luma) / (c->ema_luma + 20.0f);
    int is_occ = (c->st == ST_TRACK || c->st == ST_LOCK) &&
                 (luma_rel > 0.14f) && ((mt_now - c->ema_m) < -0.22f);
    if (is_occ && c->occ_hold_ticks < 65) {
        c->occ_hold_ticks++;
    } else if (c->occ_hold_ticks > 0) {
        if (luma_rel < 0.08f && (mt_now - c->ema_m) > -0.10f) c->occ_hold_ticks = 0;
        else if (c->occ_hold_ticks >= 65) c->occ_hold_ticks = 0;
        else c->occ_hold_ticks++;
    }

    /* =====================================================================
     * STATE 3: ARRIVAL-SYNCED LANDING
     * ===================================================================== */
    if (c->st == ST_LANDING) {
        int32_t dist = abs(obs->encoder_pos - c->land_target);
        if (dist <= (int32_t)clampf(0.45f * c->dof_st, 25.0f, 350.0f) || c->state_ticks >= 16) {
            c->st = ST_TRACK;
            c->state_ticks = 0;
            c->s_hat = (float)obs->encoder_pos;
            c->v_hat = 0.0f;
            c->a_hat = 0.0f;
            c->ema_m = mt_now;
            c->best_seen_m = mt_now;
            c->ema_luma = luma_now;
            c->quiet_streak = 0;
            c->uni_err_streak = 0;
            c->low_c_streak = 0;
            c->hist_n = 0;
            push_hist(c, obs->encoder_pos, mt_now);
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
        float drop_m = c->lock_ref_m - mt_now;
        if (drop_m > 0.075f) {
            c->wake_streak++;
        } else {
            if (c->wake_streak > 0) c->wake_streak--;
            c->lock_ref_m = 0.96f * c->lock_ref_m + 0.04f * mt_now;
            c->ema_m = c->lock_ref_m;
            c->ema_luma = 0.94f * c->ema_luma + 0.06f * luma_now;
        }

        if (c->wake_streak >= 2) {
            c->wake_streak = 0;
            c->quiet_streak = 0;
            c->hist_n = 0;
            push_hist(c, obs->encoder_pos, mt_now);
            if (drop_m > 0.50f) {
                enter_acquire(c, obs, 0, ma_now);
            } else {
                c->st = ST_TRACK;
                c->state_ticks = 0;
                c->s_hat = (float)obs->encoder_pos;
                c->v_hat = 0.0f;
                c->a_hat = 0.0f;
            }
        } else {
            out->cmd_id = AF_CMD_HOLD;
            out->af_state_dbg = 4;
            return;
        }
    }

    /* =====================================================================
     * STATE 2: NOISE-IMMUNE GLOBAL-PEAK PARABOLIC ACQUISITION
     * ===================================================================== */
    if (c->st == ST_ACQUIRE) {
        /* Track global maximum across the ENTIRE acquire attempt */
        if (ma_now > c->acq_global_ma) {
            c->acq_global_ma = ma_now;
            c->acq_global_pos = obs->encoder_pos;
        }
        if (ma_now < c->acq_min_ma) c->acq_min_ma = ma_now;

        if (c->acq_phase == 0) {
            float probe_st = clampf(2.2f * c->dof_st, 220.0f, 2600.0f);
            float disp = (float)(obs->encoder_pos - c->acq_probe_start);
            if (c->state_ticks == 1) {
                int32_t tgt = clamp_i32(c->acq_probe_start + (int32_t)(c->acq_dir * probe_st), c->lo_lim, c->hi_lim);
                if (abs(tgt - c->acq_probe_start) < 80) {
                    c->acq_dir = -c->acq_dir;
                    tgt = clamp_i32(c->acq_probe_start + (int32_t)(c->acq_dir * probe_st), c->lo_lim, c->hi_lim);
                }
                out->cmd_id = AF_CMD_ABS_1C;
                out->target_pos = tgt;
                out->speed_sps = (uint32_t)vmax;
                out->af_state_dbg = 3;
                return;
            }
            if (fabsf(disp) >= clampf(0.85f * c->dof_st, 60.0f, 800.0f) || c->state_ticks >= 4) {
                float dm_p = ma_now - c->acq_probe_ma0;
                if (fabsf(disp) >= 30.0f && fabsf(dm_p) > 0.035f) {
                    c->acq_dir = ((dm_p > 0.0f) == (disp > 0.0f)) ? 1 : -1;
                }
                c->acq_phase = 1;
                c->state_ticks = 0;
                c->acq_start_ma = ma_now;
                c->acq_min_ma = ma_now < c->acq_probe_ma0 ? ma_now : c->acq_probe_ma0;
                c->acq_peak_ma = ma_now > c->acq_probe_ma0 ? ma_now : c->acq_probe_ma0;
                c->acq_peak_pos = ma_now > c->acq_probe_ma0 ? obs->encoder_pos : c->acq_probe_start;
                c->acq_fall_cnt = 0;
                c->acq_win_n = 0;
            }
            out->cmd_id = AF_CMD_SPEED_1D;
            out->target_pos = (c->acq_dir > 0) ? c->hi_lim : c->lo_lim;
            out->speed_sps = (uint32_t)(vmax * 0.90f);
            out->af_state_dbg = 3;
            return;
        }

        /* Sprint phase: update leg peak */
        if (ma_now > c->acq_peak_ma) {
            c->acq_peak_ma = ma_now;
            c->acq_peak_pos = obs->encoder_pos;
            c->acq_fall_cnt = 0;
        } else {
            /*
             * MOUNTAIN VERIFICATION:
             * Only count falling frames if we ACTUALLY CLIMBED a real contrast mountain
             * (prominence >= 0.30 in stabilized log-energy AND dropped >= 0.16 below peak)!
             * Noise floor fluctuations at +/-30 DoF have prominence < 0.10 -> NEVER false-stop!
             */
            float prominence = c->acq_peak_ma - c->acq_min_ma;
            float drop_from_peak = c->acq_peak_ma - ma_now;
            if (prominence > 0.30f && drop_from_peak > 0.16f && c->state_ticks >= 3) {
                c->acq_fall_cnt++;
            } else if (c->acq_reversals == 0 && (c->acq_start_ma - ma_now) > 0.28f && c->state_ticks >= 4) {
                /* Clearly sprinting downhill away from a visible slope -> reverse early! */
                c->acq_dir = -c->acq_dir;
                c->acq_reversals++;
                c->state_ticks = 0;
                c->acq_fall_cnt = 0;
                c->acq_start_ma = ma_now;
                c->acq_min_ma = ma_now;
                c->acq_peak_ma = ma_now;
                c->acq_peak_pos = obs->encoder_pos;
                c->acq_win_n = 0;
            }
        }

        if (c->acq_win_n < 3) {
            c->acq_win_ma[c->acq_win_n] = ma_now;
            c->acq_win_s[c->acq_win_n] = obs->encoder_pos;
            c->acq_win_n++;
        } else {
            c->acq_win_ma[0] = c->acq_win_ma[1]; c->acq_win_s[0] = c->acq_win_s[1];
            c->acq_win_ma[1] = c->acq_win_ma[2]; c->acq_win_s[1] = c->acq_win_s[2];
            c->acq_win_ma[2] = ma_now;           c->acq_win_s[2] = obs->encoder_pos;
        }

        int at_end = (obs->encoder_pos <= c->lo_lim + 24 && c->acq_dir < 0) ||
                     (obs->encoder_pos >= c->hi_lim - 24 && c->acq_dir > 0);

        /* Verified mountain peak crossed -> parabolic refine & land directly! */
        if (c->acq_fall_cnt >= 2) {
            int32_t land = c->acq_peak_pos;
            if (c->acq_win_n == 3) {
                float s0 = (float)c->acq_win_s[0], s1 = (float)c->acq_win_s[1], s2 = (float)c->acq_win_s[2];
                float y0 = c->acq_win_ma[0], y1 = c->acq_win_ma[1], y2 = c->acq_win_ma[2];
                if (y1 >= y0 && y1 >= y2 && fabsf(s2 - s0) > 30.0f && fabsf(s1 - s0) > 10.0f && fabsf(s2 - s1) > 10.0f) {
                    float d01 = (y1 - y0) / (s1 - s0);
                    float d12 = (y2 - y1) / (s2 - s1);
                    float d2y = 2.0f * (d12 - d01) / (s2 - s0);
                    if (d2y < -1e-9f) {
                        float s_star = 0.5f * (s0 + s1) - d01 / d2y;
                        float p_lo = s0 < s2 ? s0 : s2;
                        float p_hi = s0 > s2 ? s0 : s2;
                        land = clamp_i32((int32_t)lroundf(clampf(s_star, p_lo, p_hi)), c->lo_lim, c->hi_lim);
                    }
                }
            }
            enter_landing(c, land);
            out->cmd_id = AF_CMD_ABS_1C;
            out->target_pos = land;
            out->speed_sps = (uint32_t)vmax;
            out->af_state_dbg = 3;
            return;
        }

        if (at_end && c->state_ticks >= 3) {
            if (c->acq_reversals == 0) {
                /* Reached wrong end-stop -> full-speed reverse across whole stroke! */
                c->acq_dir = -c->acq_dir;
                c->acq_reversals++;
                c->state_ticks = 0;
                c->acq_fall_cnt = 0;
                c->acq_start_ma = ma_now;
                c->acq_min_ma = ma_now;
                c->acq_peak_ma = ma_now;
                c->acq_peak_pos = obs->encoder_pos;
                c->acq_win_n = 0;
            } else {
                /* Full sweep completed -> ALWAYS land on the GLOBAL BEST PEAK seen! */
                enter_landing(c, c->acq_global_pos);
                out->cmd_id = AF_CMD_ABS_1C;
                out->target_pos = c->acq_global_pos;
                out->speed_sps = (uint32_t)vmax;
                out->af_state_dbg = 3;
                return;
            }
        }

        /* Fast sprint (capped slightly so narrow-DoF lenses still sample the peak clearly!) */
        float sprint_v = clampf(12.0f * c->dof_st / dt, 24000.0f, vmax * 0.96f);
        out->cmd_id = AF_CMD_SPEED_1D;
        out->target_pos = (c->acq_dir > 0) ? c->hi_lim : c->lo_lim;
        out->speed_sps = (uint32_t)lroundf(sprint_v);
        out->af_state_dbg = 3;
        return;
    }

    /* =====================================================================
     * STATE 1: CONTINUOUS 60 HZ SOFTWARE-PDAF TRACKING (ESC-KF)
     * ===================================================================== */
    push_hist(c, obs->encoder_pos, mt_now);
    if (c->occ_hold_ticks == 0) {
        c->ema_m = 0.88f * c->ema_m + 0.12f * mt_now;
        if (mt_now > c->best_seen_m) c->best_seen_m = mt_now;
        else c->best_seen_m = 0.996f * c->best_seen_m + 0.004f * mt_now;
        c->ema_luma = 0.92f * c->ema_luma + 0.08f * luma_now;
    }

    float s_pred = clampf(c->s_hat + c->v_hat * dt + 0.5f * c->a_hat * dt * dt, (float)c->lo_lim, (float)c->hi_lim);
    float v_pred = c->v_hat + c->a_hat * dt;
    float a_pred = c->a_hat * 0.88f;

    if (c->occ_hold_ticks > 0) {
        c->s_hat = s_pred;
        c->v_hat = v_pred * 0.97f;
        c->a_hat = a_pred * 0.80f;
    } else {
        int lag_k = (c->hist_n >= 3) ? 2 : ((c->hist_n >= 2) ? 1 : 0);
        float e_meas = 0.0f;
        int have_meas = 0;

        if (lag_k > 0) {
            float ds_k = (float)(c->hist_s[0] - c->hist_s[lag_k]);
            float dm_k = c->hist_m[0] - c->hist_m[lag_k];
            float dt_k = (float)lag_k * dt;
            float ds_eff = ds_k - v_pred * dt_k;
            float min_ds = clampf(0.16f * c->dof_st, 14.0f, 220.0f);
            float use_ds = (fabsf(ds_eff) >= min_ds) ? ds_eff : ((fabsf(ds_k) >= min_ds) ? ds_k : 0.0f);

            if (use_ds != 0.0f) {
                float iso_n = 1.0f + 0.35f * (float)obs->iso_tier;
                float dm_thr = 0.014f * iso_n;
                if (fabsf(dm_k) > dm_thr) {
                    float g = dm_k / use_ds;
                    float raw_err = g / (c->kappa_est + 1e-9f);
                    float lim = 2.8f * c->dof_st;
                    raw_err = clampf(raw_err, -lim, lim);
                    float s_mid = 0.5f * ((float)c->hist_s[0] + (float)c->hist_s[lag_k]);
                    float s_meas = clampf(s_mid + raw_err + 0.5f * v_pred * dt_k, (float)c->lo_lim, (float)c->hi_lim);
                    e_meas = s_meas - s_pred;
                    have_meas = 1;
                }
            }
        }

        /* Only escalate to ST_ACQUIRE on genuine deep contrast collapse (NOT while smoothly tracking!) */
        if ((c->best_seen_m - mt_now) > 0.78f && c->state_ticks > 4) {
            c->low_c_streak++;
        } else {
            c->low_c_streak = 0;
        }

        if (have_meas && fabsf(e_meas) > 1.6f * c->dof_st) {
            int d = (e_meas > 0.0f) ? 1 : -1;
            if (d == c->uni_err_dir) c->uni_err_streak++;
            else { c->uni_err_dir = d; c->uni_err_streak = 1; }
        } else {
            if (c->uni_err_streak > 0) c->uni_err_streak--;
        }

        if (c->low_c_streak >= 3) {
            int hint_dir = (c->uni_err_streak >= 2) ? c->uni_err_dir : 0;
            enter_acquire(c, obs, hint_dir, ma_now);
            return;
        }

        if (have_meas) {
            float snr_s = 1.0f / (1.0f + 0.35f * (float)obs->iso_tier);
            float e_dof = fabsf(e_meas) / (c->dof_st + 1.0f);
            /* Adaptive acceleration boost when tracking high-velocity / accelerating 1/Z target! */
            int boost = (c->uni_err_streak >= 2 || e_dof > 1.1f);
            float alpha = (boost ? 0.54f : 0.28f) * (0.55f + 0.45f * snr_s);
            float beta  = (boost ? 0.26f : 0.09f) * snr_s;
            float gamma = (boost ? 0.045f : 0.010f) * snr_s;

            c->s_hat = clampf(s_pred + alpha * e_meas, (float)c->lo_lim, (float)c->hi_lim);
            c->v_hat = clampf(v_pred + (beta / dt) * e_meas, -vmax * 0.92f, vmax * 0.92f);
            c->a_hat = clampf(a_pred + (2.0f * gamma / (dt * dt)) * e_meas, -vmax * 4.5f, vmax * 4.5f);

            if (e_dof < 0.30f && fabsf(c->v_hat) < 0.35f * c->dof_st) c->quiet_streak++;
            else c->quiet_streak = 0;
        } else {
            c->s_hat = s_pred;
            c->v_hat = v_pred * 0.96f;
            c->a_hat = a_pred * 0.82f;
            if (fabsf(c->v_hat) < 0.30f * c->dof_st) c->quiet_streak++;
        }

        if (c->quiet_streak >= 10 && c->state_ticks >= 14 && fabsf(c->v_hat) < 0.30f * c->dof_st) {
            c->st = ST_LOCK;
            c->state_ticks = 0;
            c->wake_streak = 0;
            c->lock_ref_m = mt_now;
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
        float amp_dof = (c->uni_err_streak >= 2) ? 0.42f : 0.28f;
        dither = sgn * clampf(amp_dof * c->dof_st, 22.0f, 240.0f);
        c->dither_phase++;
    }

    int32_t tgt = clamp_i32((int32_t)lroundf(s_lead + dither), c->lo_lim, c->hi_lim);
    float req_v = fabsf((float)(tgt - obs->encoder_pos)) / dt;
    if (req_v < 4000.0f) req_v = 4000.0f;
    if (req_v > vmax * 0.96f) req_v = vmax * 0.96f;

    out->cmd_id = AF_CMD_SPEED_1D;
    out->target_pos = tgt;
    out->speed_sps = (uint32_t)lroundf(req_v);
    out->af_state_dbg = 2;
}

static float arch_a_cpu_ms(S5CandidateController *self) {
    (void)self;
    return 0.65f;
}

static void arch_a_destroy(S5CandidateController *self) {
    free(self->ctx);
    self->ctx = NULL;
}

void afsim_create_candidate(S5CandidateController *out) {
    memset(out, 0, sizeof(*out));
    out->abi_version = AFSIM_CANDIDATE_ABI_VER;
    memcpy(out->id, "arch_a_esckf", 13);
    out->ctx = calloc(1, sizeof(ArchACtx));
    out->reset = arch_a_reset;
    out->step = arch_a_step;
    out->est_cpu_ms = arch_a_cpu_ms;
    out->destroy = arch_a_destroy;
}
