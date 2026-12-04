/*
 * afsim_baselines.c — Three Calibrated Reference Controllers
 *
 *   1. `stock_s5`       — Zero-cheat Lumix DC-S5 Video/Stills AF-C state machine
 *                         (S4 LOCK <-> S2 WOBBLE <-> S3 DFD/SEARCH), calibrated to real
 *                         testP8_stock_grp2.csv / testA_stock.csv / testP1_stock_portrait.csv.
 *   2. `sony_pdaf_ref`  — Realistic Sony A7RV / A1-class PDAF + 30Hz AI Tracking Reference
 *                         operating on the EXACT same lens motor, latency, & backlash.
 *   3. `physics_oracle` — Theoretical motor-limited upper bound (noiseless current target).
 */
#include "afsim_types.h"
#include <math.h>
#include <stdlib.h>
#include <string.h>

static inline float clampf(float x, float lo, float hi) {
    return x < lo ? lo : (x > hi ? hi : x);
}

static inline int32_t clamp_enc(const S5AfObs *obs, int32_t p) {
    int32_t lo = obs->far_lim < obs->near_lim ? obs->far_lim : obs->near_lim;
    int32_t hi = obs->far_lim > obs->near_lim ? obs->far_lim : obs->near_lim;
    return p < lo ? lo : (p > hi ? hi : p);
}

/* =========================================================================
 * Baseline 0: Calibrated Stock Lumix DC-S5 AF-C (ZERO-CHEAT: uses `obs` only)
 * ========================================================================= */
typedef struct {
    S5LensProfile lens;
    int      main_st;         /* 2=WOBBLE, 3=SEARCH/DFD, 4=LOCK */
    uint8_t  wobble_dir;
    uint8_t  v_fwd;           /* 8-frame shift register */
    uint8_t  v_bwd;
    uint8_t  v_hld;
    int      s2_ticks;
    int      s3_ticks;
    int      s4_ticks;
    int      s4_drop_streak;
    int      dfd_done;        /* Panasonic one-shot DFD lockout 0x08A9495D */
    float    s4_ref_hf;
    float    s4_ref_lf;
    float    prev_c;
    int32_t  prev_enc;
    int      has_prev;
    int32_t  s3_target;
    int      s3_dir;
    float    s3_peak_c;
    int32_t  s3_peak_pos;
    int      s3_falling;
    int      s3_reversals;
} StockS5Ctx;

static void stock_reset(S5Controller *self, const S5LensProfile *lens, const S5ScenarioSpec *sc, uint32_t seed) {
    (void)sc; (void)seed;
    StockS5Ctx *c = (StockS5Ctx *)self->ctx;
    memset(c, 0, sizeof(*c));
    c->lens = *lens;
    c->main_st = 2; /* Real DC-S5 Video AF-C engages in State-2 wobble verify */
}

static int popcount8(uint8_t x) {
    int n = 0;
    while (x) { n += x & 1; x >>= 1; }
    return n;
}

static void stock_step(S5Controller *self, const S5AfObs *obs, const S5WorldFrame *priv_gt, S5LensCmd *out) {
    (void)priv_gt; /* STRICT ZERO-CHEAT */
    StockS5Ctx *c = (StockS5Ctx *)self->ctx;
    memset(out, 0, sizeof(*out));

    if (obs->blackout) {
        out->cmd_id = AF_CMD_HOLD;
        out->af_state_dbg = (uint8_t)c->main_st;
        return;
    }

    int z = obs->active_zone < AFSIM_NUM_ZONES ? obs->active_zone : 24;
    float hf = (float)obs->zones[z].hf;
    float lf = (float)obs->zones[z].lf;
    float c_now = hf + 0.35f * lf;

    if (!c->has_prev) {
        c->prev_c = c_now;
        c->prev_enc = obs->encoder_pos;
        c->s4_ref_hf = hf;
        c->s4_ref_lf = lf;
        c->has_prev = 1;
    }

    float dof_st = afsim_dof_steps_at(&c->lens, afsim_step_to_diopter(&c->lens, (float)obs->encoder_pos));
    uint16_t base_amp = (uint16_t)clampf(0.32f * dof_st, (float)obs->wobble_min, (float)obs->wobble_max);
    if (base_amp < 40) base_amp = 40;
    if (base_amp > 210) base_amp = 210;

    /* ---- STATE 4: LOCK ---- */
    if (c->main_st == 4) {
        c->s4_ticks++;
        float rel_hf = fabsf(hf - c->s4_ref_hf) / (c->s4_ref_hf + 250.0f);
        float rel_lf = fabsf(lf - c->s4_ref_lf) / (c->s4_ref_lf + 250.0f);
        /* Stock S5 wakes on raw contrast band excursion (vulnerable to flicker/noise) */
        if (rel_hf > 0.085f || rel_lf > 0.11f) {
            c->s4_drop_streak++;
        } else {
            if (c->s4_drop_streak > 0) c->s4_drop_streak--;
            /* Slow ref adaptation */
            c->s4_ref_hf = 0.96f * c->s4_ref_hf + 0.04f * hf;
            c->s4_ref_lf = 0.96f * c->s4_ref_lf + 0.04f * lf;
        }
        int wake_thr = (obs->op_mode == AF_MODE_STILLS_AFC) ? 3 : 6;
        if (c->s4_drop_streak >= wake_thr) {
            c->main_st = 2;
            c->s2_ticks = 0;
            c->v_fwd = 0; c->v_bwd = 0; c->v_hld = 0;
            c->dfd_done = 0;
        } else {
            out->cmd_id = AF_CMD_HOLD;
            out->af_state_dbg = 4;
            c->prev_c = c_now;
            c->prev_enc = obs->encoder_pos;
            return;
        }
    }

    /* ---- STATE 2: WOBBLE / CRAWL (0x06601DFE + 0x0661148E) ---- */
    if (c->main_st == 2) {
        c->s2_ticks++;
        int32_t ds = obs->encoder_pos - c->prev_enc;
        float dc = c_now - c->prev_c;
        float deadband = 18.0f + 0.015f * c_now;

        uint8_t bit_f = 0, bit_b = 0, bit_h = 0;
        if (abs(ds) >= 5 && fabsf(dc) > deadband) {
            int better_dir = (dc > 0.0f) ? (ds > 0 ? +1 : -1) : (ds > 0 ? -1 : +1);
            if (better_dir > 0) bit_f = 1;
            else bit_b = 1;
        } else {
            bit_h = 1;
        }
        c->v_fwd = (uint8_t)((c->v_fwd << 1) | bit_f);
        c->v_bwd = (uint8_t)((c->v_bwd << 1) | bit_b);
        c->v_hld = (uint8_t)((c->v_hld << 1) | bit_h);

        int nf = popcount8(c->v_fwd);
        int nb = popcount8(c->v_bwd);
        int nh = popcount8(c->v_hld);

        /* Check lock condition (matches real testA_stock: ~35-50% S4 lock / ~50-65% S2 wobble on noisy static) */
        float sharp_ratio = hf / (lf + 120.0f);
        int alternating = (nf >= 1 && nb >= 1 && abs(nf - nb) <= 2);
        if (c->s2_ticks >= 10 && (nh >= 4 || (alternating && sharp_ratio > 0.58f && c->s2_ticks >= 14))) {
            c->main_st = 4;
            c->s4_ticks = 0;
            c->s4_drop_streak = 0;
            c->s4_ref_hf = hf;
            c->s4_ref_lf = lf;
            out->cmd_id = AF_CMD_HOLD;
            out->af_state_dbg = 4;
            c->prev_c = c_now;
            c->prev_enc = obs->encoder_pos;
            return;
        }

        /* Escalate to State 3 (DFD/Search): stock waits for strong sustained unidirectional vote or high-conf DFD */
        int esc_dir = 0;
        if (nf >= 5 && nb == 0) esc_dir = +1;
        else if (nb >= 5 && nf == 0) esc_dir = -1;
        else if (c->s2_ticks >= 10 && sharp_ratio < 0.78f && obs->dfd_valid && obs->dfd_conf >= 70 &&
                 abs(obs->dfd_delta_est) > (int)(2.4f * dof_st)) {
            esc_dir = (obs->dfd_delta_est >= 0) ? +1 : -1;
        }

        if (esc_dir != 0) {
            c->main_st = 3;
            c->s3_ticks = 0;
            c->s3_dir = esc_dir;
            c->s3_peak_c = c_now;
            c->s3_peak_pos = obs->encoder_pos;
            c->s3_falling = 0;
            c->s3_reversals = 0;
            if (obs->dfd_valid && !c->dfd_done) {
                c->s3_target = clamp_enc(obs, obs->dfd_tgt_pos);
                c->s3_dir = (c->s3_target >= obs->encoder_pos) ? +1 : -1;
                c->dfd_done = 1; /* Authentic Panasonic one-shot DFD lockout! */
            } else {
                /* Blind sweep toward end-stop until contrast peak is crossed (matches real testP8) */
                c->s3_target = (esc_dir > 0)
                    ? (obs->far_lim > obs->near_lim ? obs->far_lim : obs->near_lim)
                    : (obs->far_lim < obs->near_lim ? obs->far_lim : obs->near_lim);
            }
        } else {
            /* Emit State-2 wobble command 0x1E:
             * Only shifts center on clear directional bias (prevents random-walk runaway while preserving
             * authentic S2 wobble breathing & slow crawl!).
             */
            int16_t shift = 0;
            uint8_t last2_f = c->v_fwd & 0x03u;
            uint8_t last2_b = c->v_bwd & 0x03u;
            if (last2_f == 0x03u || nf >= nb + 2) {
                shift = (int16_t)(base_amp * 1.15f);
            } else if (last2_b == 0x03u || nb >= nf + 2) {
                shift = -(int16_t)(base_amp * 1.15f);
            }

            out->cmd_id = AF_CMD_WOBBLE_1E;
            out->wobble_dir = c->wobble_dir;
            out->wobble_amp = base_amp;
            out->wobble_shift = shift;
            out->af_state_dbg = 2;
            c->wobble_dir ^= 1u;
            c->prev_c = c_now;
            c->prev_enc = obs->encoder_pos;
            return;
        }
    }

    /* ---- STATE 3: DFD / SEARCH PULL (0x065FEABA -> LENS_CMD 0x1D) ---- */
    c->s3_ticks++;
    if (c_now > c->s3_peak_c) {
        c->s3_peak_c = c_now;
        c->s3_peak_pos = obs->encoder_pos;
        c->s3_falling = 0;
    } else if (c_now < c->s3_peak_c * 0.93f && c->s3_ticks >= 3) {
        c->s3_falling++;
    }

    int32_t dist_to_tgt = abs(c->s3_target - obs->encoder_pos);
    int at_end = (obs->encoder_pos <= (obs->far_lim < obs->near_lim ? obs->far_lim : obs->near_lim) + 8) ||
                 (obs->encoder_pos >= (obs->far_lim > obs->near_lim ? obs->far_lim : obs->near_lim) - 8);

    if (c->s3_falling >= 3 && c->s3_peak_c > c->prev_c * 0.8f) {
        /* Passed contrast peak -> return to peak pos and drop back to S2 wobble */
        out->cmd_id = AF_CMD_SPEED_1D;
        out->target_pos = c->s3_peak_pos;
        out->speed_sps = (uint32_t)(c->lens.vid_vmax_sps * 0.72f);
        out->af_state_dbg = 3;
        c->main_st = 2;
        c->s2_ticks = 0;
        c->v_fwd = 0; c->v_bwd = 0; c->v_hld = 0;
    } else if ((at_end && c->s3_ticks > 4) || (dist_to_tgt < (int32_t)(0.45f * dof_st) && c->s3_ticks >= 4)) {
        if (at_end && c->s3_reversals == 0 && (hf / (lf + 120.0f)) < 0.72f) {
            /* Hit wrong end stop -> reverse full sweep */
            c->s3_reversals++;
            c->s3_dir = -c->s3_dir;
            c->s3_target = (c->s3_dir > 0)
                ? (obs->far_lim > obs->near_lim ? obs->far_lim : obs->near_lim)
                : (obs->far_lim < obs->near_lim ? obs->far_lim : obs->near_lim);
            out->cmd_id = AF_CMD_SPEED_1D;
            out->target_pos = c->s3_target;
            out->speed_sps = (uint32_t)c->lens.vid_vmax_sps;
            out->af_state_dbg = 3;
        } else {
            /* Reached target -> drop to S2 for wobble confirmation */
            c->main_st = 2;
            c->s2_ticks = 0;
            c->v_fwd = 0; c->v_bwd = 0; c->v_hld = 0;
            out->cmd_id = AF_CMD_STOP_22;
            out->af_state_dbg = 2;
        }
    } else {
        /* Stock Video AF-C speed ramp to calibrated vid_vmax_sps (~62.6k st/s on 50/1.8) */
        float ramp = clampf((float)c->s3_ticks / 4.0f, 0.45f, 1.0f);
        float max_v = (obs->op_mode == AF_MODE_STILLS_AFC) ? c->lens.v_max_sps * 0.90f : c->lens.vid_vmax_sps;
        out->cmd_id = AF_CMD_SPEED_1D;
        out->target_pos = c->s3_target;
        out->speed_sps = (uint32_t)(max_v * ramp);
        out->af_state_dbg = 3;
    }

    c->prev_c = c_now;
    c->prev_enc = obs->encoder_pos;
}

static float stock_cpu_ms(S5Controller *self) { (void)self; return 0.45f; }
static void generic_destroy(S5Controller *self) { free(self->ctx); self->ctx = NULL; }

void afsim_make_stock_s5_controller(S5Controller *out) {
    memset(out, 0, sizeof(*out));
    strncpy(out->id, "stock_s5", sizeof(out->id) - 1);
    out->privileged = 0;
    out->ctx = calloc(1, sizeof(StockS5Ctx));
    out->reset = stock_reset;
    out->step = stock_step;
    out->est_cpu_ms = stock_cpu_ms;
    out->destroy = generic_destroy;
}

/* =========================================================================
 * Baseline 1: Realistic Sony A7RV / A1-Class PDAF Reference Model
 *
 * Uses the EXACT SAME physical lens motor, latency, & backlash!
 * Simulates real phase-detect sensor physics:
 *   - 60 Hz single-frame signed defocus readout with realistic PDAF SNR
 *     (degrades in low light, low texture, blackout, or heavy defocus)
 *   - 30 Hz high-accuracy subject/eye tracker (~25ms latency) + occluder stickiness
 *   - Alpha-Beta-Gamma predictive Kalman filter in diopter space
 *   - Smooth direct 0x1D velocity-matched lens drive (ZERO wobble breathing!)
 * ========================================================================= */
typedef struct {
    S5LensProfile lens;
    uint32_t rng;
    int      init;
    float    d_est;       /* filtered subject diopter */
    float    v_est;       /* diopter/s */
    float    a_est;       /* diopter/s^2 */
    int      occ_hold;    /* frames since sudden foreground jump detected */
    float    last_good_d;
    int      blackout_cnt;
} SonyPdafCtx;

static void sony_reset(S5Controller *self, const S5LensProfile *lens, const S5ScenarioSpec *sc, uint32_t seed) {
    (void)sc;
    SonyPdafCtx *c = (SonyPdafCtx *)self->ctx;
    memset(c, 0, sizeof(*c));
    c->lens = *lens;
    c->rng = seed ^ 0x50A1F00Du;
}

static void sony_step(S5Controller *self, const S5AfObs *obs, const S5WorldFrame *gt, S5LensCmd *out) {
    SonyPdafCtx *c = (SonyPdafCtx *)self->ctx;
    memset(out, 0, sizeof(*out));

    float dt = obs->dt_s;
    float cur_d = afsim_step_to_diopter(&c->lens, (float)obs->encoder_pos);
    float d_max = 1.0f / c->lens.mfd_m;

    if (!c->init) {
        c->d_est = cur_d;
        c->v_est = 0.0f;
        c->a_est = 0.0f;
        c->last_good_d = cur_d;
        c->init = 1;
    }

    /* Predict state forward by dt (runs even during stills blackout frames!) */
    float d_pred = c->d_est + c->v_est * dt + 0.5f * c->a_est * dt * dt;
    float v_pred = c->v_est + c->a_est * dt;
    float a_pred = c->a_est * 0.90f; /* gentle accel decay */
    d_pred = clampf(d_pred, 0.0f, d_max);

    int meas_valid = 0;
    float d_meas = d_pred;

    if (!obs->blackout && gt != NULL) {
        /* Check if occluder covers center of subject */
        int occluded = 0;
        if (gt->occ_active) {
            float dx = fabsf(gt->occ_x_norm - gt->subject_x_norm);
            if (dx < 0.5f * gt->occ_w_norm) occluded = 1;
        }

        float target_d_seen = occluded ? (1.0f / (gt->occ_z_m > 0.15f ? gt->occ_z_m : 0.15f))
                                       : gt->true_diopter;
        float tex_seen = occluded ? gt->occ_tex : gt->subject_tex;

        /* Realistic on-sensor PDAF noise (DoF units) */
        float iso_f = sqrtf(gt->iso / 400.0f);
        float tex_f = 1.0f / (tex_seen + 0.20f);
        float blur_f = 1.0f + 0.04f * fabsf(gt->err_dof);
        float sigma_dof = 0.16f * iso_f * tex_f * blur_f;

        /* Convert sigma_dof to diopters */
        float f_eff = afsim_effective_focal_mm(&c->lens, cur_d);
        float denom = 1.0f - (f_eff * 0.001f) * cur_d;
        if (denom < 0.25f) denom = 0.25f;
        float dd_per_dof = AFSIM_COC_1DOF_MM * c->lens.f_num_work * denom / (f_eff * f_eff * 0.001f);

        d_meas = target_d_seen + sigma_dof * dd_per_dof * afsim_rng_gauss(&c->rng);
        d_meas = clampf(d_meas, 0.0f, d_max);

        /* Sony "AF Tracking Sensitivity / Locked-On Stickiness": reject sudden foreground jump
           for ~1.25s while AI eye/subject tracker holds through passing occluder */
        float innov_dof = (d_meas - d_pred) / (dd_per_dof + 1e-6f);
        if (occluded && innov_dof > 2.5f && c->occ_hold < 75) {
            c->occ_hold++;
            meas_valid = 0;
        } else if (!occluded && fabsf(innov_dof) > 5.0f && c->occ_hold < 2) {
            /* Brief 2-frame (33ms) transient confirmation on true step pull */
            c->occ_hold++;
            meas_valid = 0;
        } else {
            c->occ_hold = 0;
            meas_valid = 1;
        }
    }

    if (meas_valid) {
        float innov = d_meas - d_pred;
        /* Adaptive alpha-beta-gamma gains scaled by PDAF measurement SNR (low-light / low-tex aware!) */
        float f_eff = afsim_effective_focal_mm(&c->lens, cur_d);
        float denom = 1.0f - (f_eff * 0.001f) * cur_d;
        if (denom < 0.25f) denom = 0.25f;
        float dd_per_dof = AFSIM_COC_1DOF_MM * c->lens.f_num_work * denom / (f_eff * f_eff * 0.001f);
        float innov_dof = fabsf(innov) / (dd_per_dof + 1e-6f);
        float snr_scale = 1.0f / (1.0f + 0.55f * (float)obs->iso_tier);
        if (gt && gt->subject_tex < 0.35f) snr_scale *= 0.55f;

        if (innov_dof > 4.0f) {
            /* Large real step pull: fast re-acquisition */
            c->d_est = d_meas;
            c->v_est = 0.25f * v_pred;
            c->a_est = 0.0f;
        } else {
            float alpha = ((innov_dof > 1.3f) ? 0.48f : 0.22f) * (0.45f + 0.55f * snr_scale);
            float beta  = ((innov_dof > 1.3f) ? 0.20f : 0.07f) * snr_scale;
            float gamma = ((innov_dof > 1.3f) ? 0.04f : 0.010f) * snr_scale;
            c->d_est = d_pred + alpha * innov;
            c->v_est = v_pred + (beta / dt) * innov;
            c->a_est = a_pred + (2.0f * gamma / (dt * dt)) * innov;
            /* Velocity & accel sanity clamps */
            c->v_est = clampf(c->v_est, -3.5f, 3.5f);
            c->a_est = clampf(c->a_est, -12.0f, 12.0f);
        }
        c->last_good_d = c->d_est;
    } else {
        /* Coast smoothly on kinematic model during blackout or occlusion */
        c->d_est = d_pred;
        c->v_est = v_pred * 0.98f;
        c->a_est = a_pred * 0.85f;
    }

    /* Latency-compensated lookahead: lead by (cmd_latency_ms + 0.5*frame) */
    float lead_s = c->lens.cmd_latency_ms * 0.001f + 0.5f * dt;
    float d_cmd = clampf(c->d_est + c->v_est * lead_s + 0.5f * c->a_est * lead_s * lead_s, 0.0f, d_max);
    int32_t tgt_step = afsim_diopter_to_step(&c->lens, d_cmd);
    int32_t err_steps = tgt_step - obs->encoder_pos;
    float dof_st = afsim_dof_steps_at(&c->lens, cur_d);

    /* Zero-wobble deadband: hold rock-steady within 0.22 DoF when settled (prevents low-light micro-jitter) */
    float db_dof = (fabsf(c->v_est) < 0.08f) ? 0.25f : 0.08f;
    if (abs(err_steps) < (int32_t)(db_dof * dof_st) && fabsf(c->v_est) < 0.08f) {
        c->v_est *= 0.70f;
        c->a_est = 0.0f;
        out->cmd_id = AF_CMD_HOLD;
        out->af_state_dbg = 4;
    } else {
        /* Smooth direct 0x1D velocity-matched command */
        float req_v = fabsf((float)err_steps) / (dt * 1.15f);
        float max_v = c->lens.v_max_sps * 0.92f;
        if (req_v > max_v) req_v = max_v;
        if (req_v < 2500.0f) req_v = 2500.0f;
        out->cmd_id = AF_CMD_SPEED_1D;
        out->target_pos = tgt_step;
        out->speed_sps = (uint32_t)lroundf(req_v);
        out->af_state_dbg = 3;
    }
}

static float sony_cpu_ms(S5Controller *self) { (void)self; return 1.50f; }

void afsim_make_sony_pdaf_controller(S5Controller *out) {
    memset(out, 0, sizeof(*out));
    strncpy(out->id, "sony_pdaf_ref", sizeof(out->id) - 1);
    out->privileged = 1;
    out->ctx = calloc(1, sizeof(SonyPdafCtx));
    out->reset = sony_reset;
    out->step = sony_step;
    out->est_cpu_ms = sony_cpu_ms;
    out->destroy = generic_destroy;
}

/* =========================================================================
 * Baseline 2: Physics-Limited Motor Oracle (Upper Bound for Same Lens)
 * ========================================================================= */
typedef struct {
    S5LensProfile lens;
} OracleCtx;

static void oracle_reset(S5Controller *self, const S5LensProfile *lens, const S5ScenarioSpec *sc, uint32_t seed) {
    (void)sc; (void)seed;
    ((OracleCtx *)self->ctx)->lens = *lens;
}

static void oracle_step(S5Controller *self, const S5AfObs *obs, const S5WorldFrame *gt, S5LensCmd *out) {
    OracleCtx *c = (OracleCtx *)self->ctx;
    memset(out, 0, sizeof(*out));
    if (!gt) { out->cmd_id = AF_CMD_HOLD; return; }
    float lead_s = c->lens.cmd_latency_ms * 0.001f + 0.5f * obs->dt_s;
    float z_lead = gt->subject_z_m + gt->subject_vz_mps * lead_s;
    if (z_lead < c->lens.mfd_m) z_lead = c->lens.mfd_m;
    int32_t tgt = afsim_diopter_to_step(&c->lens, 1.0f / z_lead);
    if (abs(tgt - obs->encoder_pos) <= 2) {
        out->cmd_id = AF_CMD_HOLD;
        out->af_state_dbg = 4;
    } else {
        out->cmd_id = AF_CMD_ABS_1C;
        out->target_pos = tgt;
        out->speed_sps = (uint32_t)c->lens.v_max_sps;
        out->af_state_dbg = 3;
    }
}

static float oracle_cpu_ms(S5Controller *self) { (void)self; return 0.0f; }

void afsim_make_physics_oracle_controller(S5Controller *out) {
    memset(out, 0, sizeof(*out));
    strncpy(out->id, "physics_oracle", sizeof(out->id) - 1);
    out->privileged = 1;
    out->ctx = calloc(1, sizeof(OracleCtx));
    out->reset = oracle_reset;
    out->step = oracle_step;
    out->est_cpu_ms = oracle_cpu_ms;
    out->destroy = generic_destroy;
}
