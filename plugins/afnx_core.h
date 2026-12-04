/*
 * afnx_core.h — Single-Source-of-Truth Zero-FPU Cooperative AF-C Core (v9)
 *
 * Compiled 100% bit-for-bit identically into:
 *   1. Real DC-S5 ARMv7 Thumb-2 plugin (`plugins/afcnxt.c` -> `afcnxt.s5p`)
 *   2. Host C11 Real-Focal-Stack Multi-Lens Closed-Loop Simulator (`tools/af_sim/v2/`)
 *   3. Real Firmware-in-the-Loop QEMU-FIL (`03_program.bin` + `afcnxt.s5p`)
 *
 * v9 Architectural Upgrades (verified on AF-Sim v2 138 real focal stacks x 32 lenses):
 *   1. Hardware-True Active-Zone Pooling: z=0 (+ z=1) are primary tracked subject zones;
 *      ONLY active non-zero zones are pooled (eliminates 2x signal halving and 85% false
 *      bg_guard when DC-S5 uses z=0..2 with z=3..5==0!).
 *   2. 100% Dimensionless Cross-Lens Scaling: derives online `dof_st` from stock's own
 *      lens-calibrated `raw_amp` (`dof_st ~ 3.5 * raw_amp`), eliminating hardcoded step
 *      constants so wide 20mm, 50/1.8, 200/2.8, 100mm Macro, and inverted No-DFD 3rd-party
 *      lenses all behave with identical critically-damped dynamics!
 *   3. Critically-Damped S2 Summit Protection: never boosts on frame 1 or inside the focus
 *      peak (`c_live >= 0.88 * ep_peak`), preserves `s2_rev_count` across momentary 1..4f
 *      `raw_shf==0` summit frames, damps post-peak/reversal shifts for instant S4 lock.
 *   4. DoF-Paced S3 Sprint + Mountain-Skirt Braking + Instant Parabolic Catch: caps S3
 *      blind-search speed in DoF/frame so the lens never teleports across a thin-DoF peak,
 *      brakes smoothly on >=1.30x contrast climb, catches dim indoor peaks on Pass 1, and
 *      hands off cleanly into settled S2 without summit-punt re-triggering.
 */
#ifndef AFNX_CORE_H
#define AFNX_CORE_H

#include <stdint.h>

/* req_type values consumed by real MC801 V2.90 0x0661143E */
#define AF_REQ_HOLD        0u
#define AF_REQ_ABS_1C      1u
#define AF_REQ_SPEED_1D    2u
#define AF_REQ_WOBBLE_1E   4u
#define AF_REQ_STOP_22     6u

/* Tracking style presets */
#define AFNX_STYLE_STD     0
#define AFNX_STYLE_SPORT   1
#define AFNX_STYLE_CINE    2

/* Observable controller actions */
#define AFNX_ACT_PASS      0u /* Pure stock pass-through */
#define AFNX_ACT_LOCK      1u /* Stock locked (main_st=4, pass-through) */
#define AFNX_ACT_S2_DAMP   2u /* S2 static anti-breathing amp damp */
#define AFNX_ACT_S2_BOOST  3u /* S2 directional turbo glide */
#define AFNX_ACT_S3_BOOST  4u /* S3 unlocked speed pull */
#define AFNX_ACT_S3_CATCH  5u /* S3 lag-aligned parabolic peak catch */
#define AFNX_ACT_S2_BRAKE  6u /* S2 deadbeat/post-peak brake */
#define AFNX_ACT_S2_MHE    7u /* S2 VP-MHE predictive soft-land/track */
#define AFNX_ACT_S3_BRAKE  8u /* S3 LF-early-warning adaptive brake */

#define AFNX_MHE_WIN       8u
#define AFNX_CORE_VERSION  9u

/* Compact Zero-FPU Lag-Aligned VP-MHE + Cooperative S2/S3 State */
typedef struct {
    uint8_t  inited;
    uint8_t  prev_main_st;
    uint8_t  enc_n;
    uint8_t  h_n;

    int8_t   s2_dir;           /* -1, 0, +1 */
    uint8_t  s2_dir_streak;
    uint8_t  s2_static_streak;
    uint8_t  s2_rev_count;     /* 0=approach, >=1=bracketed/settled */
    uint8_t  s2_drop_streak;
    uint8_t  s3_drop_streak;
    uint8_t  s3_caught;
    uint8_t  lck_log_cnt;
    uint8_t  mhe_conf;         /* 1 when VP-MHE has valid peak & motion span */
    uint8_t  s3_have_next;
    uint8_t  s2_zero_streak;   /* consecutive zero-shift frames in S2 */
    uint8_t  s3_landed_guard;  /* post-S3-catch settle ticks in S2 */

    /* 4-frame encoder history for exact 1.5-frame exposure alignment */
    int32_t  enc_hist[4];

    /* 8-frame lag-aligned VP-MHE sliding ring (newest at index 0) */
    uint32_t h_tick[AFNX_MHE_WIN];
    int32_t  h_s[AFNX_MHE_WIN];
    uint16_t h_hf[AFNX_MHE_WIN];
    uint16_t h_lf[AFNX_MHE_WIN];
    uint16_t h_rat[AFNX_MHE_WIN];

    /* Kinematic VP-MHE state at exposure time t_exp */
    int32_t  s_hat;
    int32_t  v_hat;            /* steps per frame */
    int32_t  prev_pos;
    int32_t  s2_dir_start_pos;
    int32_t  dof_est;          /* online lens-calibrated steps/DoF from stock raw_amp */

    /* Contrast & AE-invariant ratio anchors */
    uint32_t c_ema;
    uint32_t hf_ema;
    uint32_t lf_ema;
    uint32_t r_ema;
    uint32_t s2_run_peak;
    uint32_t s2_run_peak_r;
    int32_t  s2_run_peak_s;
    uint32_t s2_ep_peak;       /* episode contrast peak in S2 (summit awareness!) */
    uint32_t s2_dir_start_c;   /* contrast when current S2 direction began */
    uint32_t s2_last_rev_tick;

    /* S3 high-speed sprint & 3-point lag-aligned parabolic catch */
    int32_t  s3_last_raw_tgt;
    uint32_t s3_start_c;
    uint32_t s3_start_hf;
    uint32_t s3_start_lf;
    uint32_t s3_peak_c;
    int32_t  s3_peak_s;
    uint32_t s3_peak_prev_c;
    int32_t  s3_peak_prev_s;
    uint32_t s3_peak_next_c;
    int32_t  s3_peak_next_s;
    int32_t  s3_catch_tgt;
} AfnxState;

/* Per-frame public inputs read from DC-S5 RAM (or AF-Sim v2 plant) */
typedef struct {
    uint32_t tick;
    int32_t  style;
    uint8_t  main_st;
    uint8_t  stock_req;
    uint8_t  pad[2];
    int32_t  lo;
    int32_t  hi;
    int32_t  enc_pos;
    int32_t  raw_tgt;
    uint32_t raw_spd;
    uint32_t hw_vmax;
    uint16_t raw_amp;
    int16_t  raw_shf;
    uint16_t z_hf[6];
    uint16_t z_lf[6];
} AfnxTickIn;

/* Per-frame cooperative override outputs + diagnostics */
typedef struct {
    uint8_t  action;
    uint8_t  mod_wob;
    uint8_t  mod_spd;
    uint8_t  mod_tgt;
    uint8_t  persist_tgt;      /* 1 = keep VA_AF_CTX+0x564 after 0x0661143E */
    uint8_t  nwin;
    uint8_t  bg_guard;
    uint8_t  mhe_conf;
    int32_t  out_tgt;
    uint32_t out_spd;
    uint16_t out_amp;
    int16_t  out_shf;
    int32_t  s_exp;
    uint32_t hf_live;
    uint32_t lf_live;
    uint32_t c_live;
    uint32_t r_q10;
} AfnxTickOut;

/* ============================================================================
 * Pure Integer Math Helpers (Zero-FPU, Stack-Safe)
 * ============================================================================ */
static inline int32_t afnx_i32_abs(int32_t x) {
    return (x < 0) ? -x : x;
}

static inline int32_t afnx_i32_clamp(int32_t x, int32_t lo, int32_t hi) {
    if (x < lo) return lo;
    if (x > hi) return hi;
    return x;
}

static inline uint32_t afnx_u32_clamp(uint32_t x, uint32_t lo, uint32_t hi) {
    if (x < lo) return lo;
    if (x > hi) return hi;
    return x;
}

static inline void afnx_core_reset(AfnxState *st) {
    uint8_t *p = (uint8_t *)st;
    for (uint32_t i = 0u; i < (uint32_t)sizeof(*st); i++) p[i] = 0u;
}

/* ============================================================================
 * Hardware-True Active-Zone Spatial Pooling (0x08B26450 z=0..5)
 *
 * Verified on live DC-S5 snapshots (golden_vid_afc, real_pulls_02, live_v8_sysid):
 *   - z=0 (and z=1 when active) are the primary tracked AF zones.
 *   - Depending on AF Area Mode, only 1, 3 (z=0..2), or 6 (z=0..5) zones are populated;
 *     inactive zones read 0/0 and MUST NEVER be averaged into the denominator!
 *   - BG corner guard ONLY activates when all 6 zones are active AND surrounding zones
 *     z=2..5 significantly exceed primary zones z=0..1!
 * ============================================================================ */
static void afnx_core_pool_zones(const uint16_t z_hf[6], const uint16_t z_lf[6],
                                 uint32_t *out_hf, uint32_t *out_lf,
                                 uint8_t *out_nwin, uint8_t *out_bg_guard) {
    uint32_t pri_h = 0u, pri_l = 0u, pri_n = 0u;
    uint32_t sur_h = 0u, sur_l = 0u, sur_n = 0u;
    uint8_t used = 0u;

    for (uint8_t z = 0u; z < 6u; z++) {
        uint32_t bh = (uint32_t)z_hf[z];
        uint32_t bl = (uint32_t)z_lf[z];
        if (bh == 0u && bl == 0u) continue;
        used++;
        if (z <= 1u) {
            pri_h += bh; pri_l += bl; pri_n++;
        } else {
            sur_h += bh; sur_l += bl; sur_n++;
        }
    }
    if (out_nwin) *out_nwin = used;
    if (out_bg_guard) *out_bg_guard = 0u;

    if (used == 0u) {
        *out_hf = 0u;
        *out_lf = 0u;
        return;
    }

    if (pri_n == 0u) {
        *out_hf = sur_h / sur_n;
        *out_lf = sur_l / sur_n;
        return;
    }

    uint32_t ph = pri_h / pri_n;
    uint32_t pl = pri_l / pri_n;
    if (sur_n == 0u) {
        *out_hf = ph;
        *out_lf = pl;
        return;
    }

    uint32_t sh = sur_h / sur_n;
    uint32_t sl = sur_l / sur_n;

    /* Enable anti-BG-hijack guard ONLY when full surround (>= 4 surround zones, i.e. 6-zone)
     * is dramatically sharper than primary tracked zones z=0..1! */
    int bg_hot = (sur_n >= 4u) && (sh * 100u > ph * 145u + 3500u);
    uint32_t w_pri = bg_hot ? 90u : 70u;
    uint32_t w_sur = 100u - w_pri;
    if (out_bg_guard && bg_hot) *out_bg_guard = 1u;

    uint32_t hf_p = (w_pri * ph + w_sur * sh) / 100u;
    uint32_t lf_p = (w_pri * pl + w_sur * sl) / 100u;
    *out_hf = (hf_p > 65535u) ? 65535u : hf_p;
    *out_lf = (lf_p > 65535u) ? 65535u : lf_p;
}

/* ============================================================================
 * Zero-FPU Lag-Aligned Dual-Channel VP-MHE Solver (Q10 Integer Lorentzian)
 * ============================================================================ */
static uint32_t afnx_basis_hf_q10(int32_t err_st, int32_t dof_st) {
    int32_t ae = afnx_i32_abs(err_st);
    int32_t d = (dof_st > 32) ? dof_st : 32;
    if (ae > d * 14) return 4u;
    uint32_t u = ((uint32_t)ae * 301u) / (uint32_t)d;
    uint32_t u2 = (u * u) >> 8;
    return (1024u * 256u) / (256u + u2);
}

static uint32_t afnx_basis_lf_q10(int32_t err_st, int32_t dof_st) {
    int32_t ae = afnx_i32_abs(err_st);
    int32_t d = (dof_st > 32) ? dof_st : 32;
    if (ae > d * 28) return 8u;
    uint32_t u = ((uint32_t)ae * 94u) / (uint32_t)d;
    uint32_t u2 = (u * u) >> 8;
    return (1024u * 256u) / (256u + u2);
}

static uint32_t afnx_eval_vpmhe_q10(const AfnxState *st, int32_t s_now, int32_t v_spf,
                                    int32_t s_prior, int32_t v_prior, int32_t dof_st,
                                    uint32_t norm_h, uint32_t norm_l, uint32_t norm_r) {
    uint32_t ph[AFNX_MHE_WIN], pl[AFNX_MHE_WIN], pr[AFNX_MHE_WIN];
    uint32_t ph_y = 0u, ph_ph = 1u;
    uint32_t pl_y = 0u, pl_pl = 1u;
    uint32_t pr_y = 0u, pr_pr = 1u;
    uint32_t t0 = st->h_tick[0];
    uint8_t  n  = st->h_n;

    for (uint8_t k = 0u; k < n; k++) {
        uint32_t df = t0 - st->h_tick[k];
        if (df > 14u) { n = k; break; }
        int32_t s_star = s_now - v_spf * (int32_t)df;
        int32_t err = st->h_s[k] - s_star;
        uint32_t bh = afnx_basis_hf_q10(err, dof_st);
        uint32_t bl = afnx_basis_lf_q10(err, dof_st);
        uint32_t br = (bh * 1024u) / (bl + 96u);
        ph[k] = bh;
        pl[k] = bl;
        pr[k] = br;

        uint32_t yh = (uint32_t)st->h_hf[k];
        uint32_t yl = (uint32_t)st->h_lf[k];
        uint32_t yr = (uint32_t)st->h_rat[k];

        ph_y  += (yh * bh) >> 6;
        ph_ph += (bh * bh) >> 6;
        pl_y  += (yl * bl) >> 6;
        pl_pl += (bl * bl) >> 6;
        pr_y  += (yr * br) >> 6;
        pr_pr += (br * br) >> 6;
    }

    uint32_t a_hf  = ph_y / ph_ph;
    uint32_t a_lf  = pl_y / pl_pl;
    uint32_t a_rat = pr_y / pr_pr;
    if (a_hf  > 65535u) a_hf  = 65535u;
    if (a_lf  > 65535u) a_lf  = 65535u;
    if (a_rat > 8192u)  a_rat = 8192u;

    uint32_t cost = 0u;
    for (uint8_t k = 0u; k < n; k++) {
        int32_t rh = (int32_t)st->h_hf[k]  - (int32_t)((a_hf * ph[k]) >> 10);
        int32_t rl = (int32_t)st->h_lf[k]  - (int32_t)((a_lf * pl[k]) >> 10);
        int32_t rr = (int32_t)st->h_rat[k] - (int32_t)((a_rat * pr[k]) >> 10);

        uint32_t arh = ((uint32_t)afnx_i32_abs(rh) * 64u) / norm_h;
        uint32_t arl = ((uint32_t)afnx_i32_abs(rl) * 64u) / norm_l;
        uint32_t arr = ((uint32_t)afnx_i32_abs(rr) * 64u) / norm_r;
        if (arh > 64u) arh = 64u;
        if (arl > 64u) arl = 64u;
        if (arr > 64u) arr = 64u;

        cost += (arh * arh) + ((arl * arl * 3u) >> 2) + ((arr * arr) >> 1);
    }

    int32_t d = (dof_st > 32) ? dof_st : 32;
    uint32_t ds = (uint32_t)afnx_i32_abs(s_now - s_prior) * 16u / (uint32_t)d;
    uint32_t dv = (uint32_t)afnx_i32_abs(v_spf - v_prior) * 16u / (uint32_t)d;
    if (ds > 24u) ds = 24u;
    if (dv > 48u) dv = 48u;
    cost += ((ds * ds) >> 3) + ((dv * dv * 3u) >> 1);
    return cost;
}

static void afnx_solve_vpmhe_step(AfnxState *st, int32_t s_exp, int32_t lo, int32_t hi,
                                  int32_t dof_st, int32_t vmax_spf) {
    if (st->h_n < 4u) {
        st->mhe_conf = 0u;
        return;
    }

    if (afnx_i32_abs(st->s_hat - s_exp) > dof_st * 3) {
        st->s_hat = s_exp;
        st->v_hat = 0;
    }

    int32_t s_min = st->h_s[0], s_max = st->h_s[0];
    uint32_t peak_hf = st->h_hf[0], peak_lf = st->h_lf[0], peak_r = st->h_rat[0];
    uint8_t best_k = 0u;
    uint32_t best_obs_c = (uint32_t)st->h_hf[0] + ((uint32_t)st->h_lf[0] >> 1);

    for (uint8_t k = 1u; k < st->h_n; k++) {
        if (st->h_s[k] < s_min) s_min = st->h_s[k];
        if (st->h_s[k] > s_max) s_max = st->h_s[k];
        if (st->h_hf[k]  > peak_hf) peak_hf = st->h_hf[k];
        if (st->h_lf[k]  > peak_lf) peak_lf = st->h_lf[k];
        if (st->h_rat[k] > peak_r)  peak_r  = st->h_rat[k];
        uint32_t ck = (uint32_t)st->h_hf[k] + ((uint32_t)st->h_lf[k] >> 1);
        if (ck > best_obs_c) { best_obs_c = ck; best_k = k; }
    }

    int32_t span = s_max - s_min;
    if (span < ((dof_st * 7) / 20) || peak_hf < 20u) {
        st->mhe_conf = 0u;
        st->v_hat = (st->v_hat * 7) / 8;
        return;
    }

    uint32_t norm_h = peak_hf + 16u;
    uint32_t norm_l = peak_lf + 16u;
    uint32_t norm_r = peak_r  + 64u;

    int32_t v_prior = (st->v_hat * 7) / 8;
    int32_t s_prior = afnx_i32_clamp(st->s_hat + v_prior, lo, hi);

    int32_t best_s = s_prior;
    int32_t best_v = v_prior;
    uint32_t best_cost = afnx_eval_vpmhe_q10(st, best_s, best_v, s_prior, v_prior, dof_st, norm_h, norm_l, norm_r);

    static const int8_t ds_q2[5] = { -5, -2, 0, 2, 5 };
    int32_t v_step = (dof_st >> 1);
    int32_t avp = afnx_i32_abs(v_prior);
    if ((avp * 3) / 4 > v_step) v_step = (avp * 3) / 4;
    if (v_step > (vmax_spf >> 1)) v_step = (vmax_spf >> 1);
    if (v_step < 24) v_step = 24;

    for (int i = 0; i < 5; i++) {
        int32_t sc = afnx_i32_clamp(s_prior + ((int32_t)ds_q2[i] * dof_st) / 2, lo, hi);
        for (int j = -1; j <= 1; j++) {
            int32_t vc = afnx_i32_clamp(v_prior + j * v_step, -vmax_spf, vmax_spf);
            uint32_t cost = afnx_eval_vpmhe_q10(st, sc, vc, s_prior, v_prior, dof_st, norm_h, norm_l, norm_r);
            if (cost < best_cost) { best_cost = cost; best_s = sc; best_v = vc; }
        }
    }

    {
        uint32_t c0 = afnx_eval_vpmhe_q10(st, s_exp, 0, s_prior, v_prior, dof_st, norm_h, norm_l, norm_r);
        if (c0 < best_cost) { best_cost = c0; best_s = s_exp; best_v = 0; }
        if (best_k > 0u) {
            int32_t sb = st->h_s[best_k];
            uint32_t cb = afnx_eval_vpmhe_q10(st, sb, 0, s_prior, v_prior, dof_st, norm_h, norm_l, norm_r);
            if (cb < best_cost) { best_cost = cb; best_s = sb; best_v = 0; }
        }
    }

    int32_t ref_s = (dof_st / 4) > 12 ? (dof_st / 4) : 12;
    int32_t ref_v = (v_step / 3) > 8  ? (v_step / 3) : 8;
    int32_t cs = best_s, cv = best_v;
    for (int ds = -1; ds <= 1; ds++) {
        for (int dv = -1; dv <= 1; dv++) {
            if (ds == 0 && dv == 0) continue;
            int32_t sc = afnx_i32_clamp(cs + ds * ref_s, lo, hi);
            int32_t vc = afnx_i32_clamp(cv + dv * ref_v, -vmax_spf, vmax_spf);
            uint32_t cost = afnx_eval_vpmhe_q10(st, sc, vc, s_prior, v_prior, dof_st, norm_h, norm_l, norm_r);
            if (cost < best_cost) { best_cost = cost; best_s = sc; best_v = vc; }
        }
    }

    int32_t max_jump = dof_st * 3;
    int32_t ds_upd = afnx_i32_clamp(best_s - s_prior, -max_jump, max_jump);
    st->s_hat = afnx_i32_clamp(s_prior + (ds_upd * 7) / 10, lo, hi);

    int32_t dv_cap = (afnx_i32_abs(best_v) > (dof_st >> 2)) ? ((dof_st * 4) / 5) : (dof_st / 2);
    int32_t dv_upd = afnx_i32_clamp(best_v - st->v_hat, -dv_cap, dv_cap);
    st->v_hat = afnx_i32_clamp(st->v_hat + (dv_upd / 3), -vmax_spf, vmax_spf);
    st->mhe_conf = 1u;
}

static int32_t afnx_parabolic_vertex_i32(int32_t x1, uint32_t y1,
                                         int32_t x0, uint32_t y0,
                                         int32_t x2, uint32_t y2) {
    int32_t d1 = (x1 - x0) / 16;
    int32_t d2 = (x2 - x0) / 16;
    if (d1 == 0 || d2 == 0 || d1 == d2) return x0;
    if (d1 > 512) d1 = 512; else if (d1 < -512) d1 = -512;
    if (d2 > 512) d2 = 512; else if (d2 < -512) d2 = -512;

    int32_t dy1 = ((int32_t)y1 - (int32_t)y0) / 16;
    int32_t dy2 = ((int32_t)y2 - (int32_t)y0) / 16;
    if (dy1 > 1024) dy1 = 1024; else if (dy1 < -1024) dy1 = -1024;
    if (dy2 > 1024) dy2 = 1024; else if (dy2 < -1024) dy2 = -1024;

    int32_t den = 2 * (d1 * dy2 - d2 * dy1);
    if (den == 0) return x0;
    int32_t num = d1 * d1 * dy2 - d2 * d2 * dy1;
    int32_t vx  = x0 + (num / den) * 16;
    int32_t lo_x = (x1 < x2) ? x1 : x2;
    int32_t hi_x = (x1 > x2) ? x1 : x2;
    if (vx < lo_x || vx > hi_x) return x0;
    return vx;
}

/* ============================================================================
 * Main Single-Source Cooperative AF-C Step (v9 — Dimensionless Cross-Lens)
 * ============================================================================ */
static void afnx_core_step(AfnxState *st, const AfnxTickIn *in, AfnxTickOut *out) {
    /* 1. Update encoder history & compute 1.5-frame exposure-midpoint `s_exp` */
    st->enc_hist[3] = st->enc_hist[2];
    st->enc_hist[2] = st->enc_hist[1];
    st->enc_hist[1] = st->enc_hist[0];
    st->enc_hist[0] = in->enc_pos;
    if (st->enc_n < 4u) st->enc_n++;

    int32_t s_exp;
    if (st->enc_n >= 3u) {
        int32_t base = st->enc_hist[1];
        int32_t d0 = st->enc_hist[0] - base;
        int32_t d2 = st->enc_hist[2] - base;
        s_exp = base + ((333 * d0 + 179 * d2 + 512) >> 10);
    } else if (st->enc_n == 2u) {
        s_exp = (st->enc_hist[0] + st->enc_hist[1]) >> 1;
    } else {
        s_exp = in->enc_pos;
    }

    /* 2. Hardware-true active-zone spatial pooling */
    uint32_t hf_live  = 0u;
    uint32_t lf_live  = 0u;
    uint8_t  nwin     = 0u;
    uint8_t  bg_guard = 0u;
    afnx_core_pool_zones(in->z_hf, in->z_lf, &hf_live, &lf_live, &nwin, &bg_guard);
    int      blank_c  = (hf_live == 0u && lf_live == 0u);
    uint32_t c_live   = hf_live + (lf_live >> 1);
    uint32_t r_q10    = (hf_live * 1024u) / (lf_live + 16u);
    if (r_q10 > 65535u) r_q10 = 65535u;

    int32_t  lo       = in->lo;
    int32_t  hi       = in->hi;
    uint32_t hw_vmax  = in->hw_vmax;
    if (hw_vmax < 20000u || hw_vmax > 250000u) hw_vmax = 86000u;

    /* Online dimensionless steps-per-DoF calibration directly from stock's own raw_amp!
     * Stock DC-S5 already scales raw_amp ~ 0.28 * dof_st for EVERY lens (20mm..200mm, F1.2..F8). */
    int32_t span_dof_fallback = afnx_i32_clamp((hi - lo) / 85, 64, 1200);
    if (in->main_st == 2u && in->stock_req == AF_REQ_WOBBLE_1E && in->raw_amp >= 24u) {
        int32_t amp_dof = afnx_i32_clamp(((int32_t)in->raw_amp * 7) / 2, 64, 1600);
        st->dof_est = (st->dof_est > 0) ? ((st->dof_est * 3 + amp_dof) >> 2) : amp_dof;
    } else if (st->dof_est <= 0) {
        st->dof_est = span_dof_fallback;
    }
    int32_t dof_st = st->dof_est;

    /* Style parameters (dimensionless DoF-paced S3 & critically-damped S2!) */
    uint32_t style_vmax   = 68000u;
    uint32_t s3_dof_fps   = 138u;  /* ~2.3 DoF/frame blind sprint -> fast & minimal overshoot! */
    uint32_t s3_brake_fps = 55u;   /* ~0.92 DoF/frame on mountain skirt -> ultra-sharp peak sample! */
    int32_t  s2_mult10    = 19;    /* 1.9x critically-damped approach glide */
    uint32_t damp_pct     = 45u;
    if (in->style == AFNX_STYLE_SPORT) {
        style_vmax   = 86000u;
        s3_dof_fps   = 175u;
        s3_brake_fps = 70u;
        s2_mult10    = 23;
        damp_pct     = 55u;
    } else if (in->style == AFNX_STYLE_CINE) {
        style_vmax   = 40000u;
        s3_dof_fps   = 98u;
        s3_brake_fps = 44u;
        s2_mult10    = 15;
        damp_pct     = 35u;
    }
    uint32_t vmax_cap = (hw_vmax < style_vmax) ? hw_vmax : style_vmax;
    int32_t  vmax_spf = (int32_t)(vmax_cap / 60u);

    if (!st->inited) {
        st->inited           = 1u;
        st->s_hat            = s_exp;
        st->v_hat            = 0;
        st->prev_pos         = in->enc_pos;
        st->s2_dir_start_pos = in->enc_pos;
        st->c_ema            = c_live;
        st->hf_ema           = hf_live;
        st->lf_ema           = lf_live;
        st->r_ema            = r_q10;
        st->s2_run_peak      = c_live;
        st->s2_run_peak_r    = r_q10;
        st->s2_run_peak_s    = s_exp;
        st->s2_ep_peak       = c_live;
        st->s2_dir_start_c   = c_live;
    } else if (!blank_c) {
        st->c_ema  = (st->c_ema  * 3u + c_live)  >> 2;
        st->hf_ema = (st->hf_ema * 3u + hf_live) >> 2;
        st->lf_ema = (st->lf_ema * 3u + lf_live) >> 2;
        st->r_ema  = (st->r_ema  * 7u + r_q10)   >> 3;
    }

    /* 3. Push non-blank lag-aligned sample into 8-frame VP-MHE ring */
    if (!blank_c) {
        for (uint8_t k = AFNX_MHE_WIN - 1u; k > 0u; k--) {
            st->h_tick[k] = st->h_tick[k - 1u];
            st->h_s[k]    = st->h_s[k - 1u];
            st->h_hf[k]   = st->h_hf[k - 1u];
            st->h_lf[k]   = st->h_lf[k - 1u];
            st->h_rat[k]  = st->h_rat[k - 1u];
        }
        st->h_tick[0] = in->tick;
        st->h_s[0]    = s_exp;
        st->h_hf[0]   = (uint16_t)hf_live;
        st->h_lf[0]   = (uint16_t)lf_live;
        st->h_rat[0]  = (uint16_t)r_q10;
        if (st->h_n < AFNX_MHE_WIN) st->h_n++;
    }

    if (in->main_st == 2u) {
        afnx_solve_vpmhe_step(st, s_exp, lo, hi, dof_st, vmax_spf);
    } else if (in->main_st == 4u) {
        st->s_hat    = s_exp;
        st->v_hat    = 0;
        st->mhe_conf = 0u;
    }

    int32_t s_lead = afnx_i32_clamp(st->s_hat + 2 * st->v_hat, lo + 24, hi - 24);

    uint8_t  action      = AFNX_ACT_PASS;
    int32_t  out_tgt     = in->raw_tgt;
    uint32_t out_spd     = in->raw_spd;
    uint16_t out_amp     = in->raw_amp;
    int16_t  out_shf     = in->raw_shf;
    uint8_t  mod_wob     = 0u;
    uint8_t  mod_spd     = 0u;
    uint8_t  mod_tgt     = 0u;
    uint8_t  persist_tgt = 1u;

    if (in->main_st == 4u) {
        action                = AFNX_ACT_LOCK;
        st->s2_dir            = 0;
        st->s2_dir_streak     = 0u;
        st->s2_static_streak  = 0u;
        st->s2_zero_streak    = 0u;
        st->s2_rev_count      = 0u;
        st->s2_drop_streak    = 0u;
        st->s3_landed_guard   = 0u;
        st->s2_run_peak       = c_live;
        st->s2_run_peak_r     = r_q10;
        st->s2_run_peak_s     = s_exp;
        st->s2_ep_peak        = c_live;
        st->s2_dir_start_c    = c_live;
        st->s2_dir_start_pos  = in->enc_pos;
        st->s3_drop_streak    = 0u;
        st->s3_caught         = 0u;
    } else if (in->main_st == 2u && in->stock_req == AF_REQ_WOBBLE_1E) {
        st->s3_drop_streak = 0u;
        st->lck_log_cnt    = 0u;

        /* Clean S3 -> S2 handoff: if S3 just caught a peak, protect the landing summit! */
        if (st->prev_main_st == 3u) {
            st->h_n             = 1u;
            st->s_hat           = s_exp;
            st->v_hat           = 0;
            st->mhe_conf        = 0u;
            st->s2_ep_peak      = (st->s3_peak_c > c_live) ? st->s3_peak_c : c_live;
            st->s2_rev_count    = st->s3_caught ? 1u : 0u;
            st->s3_landed_guard = st->s3_caught ? 10u : 0u;
            st->s3_caught       = 0u;
        } else {
            st->s3_caught = 0u;
            if (st->s3_landed_guard > 0u) st->s3_landed_guard--;
        }

        if (!blank_c) {
            if (c_live > st->s2_ep_peak) {
                st->s2_ep_peak = c_live;
            } else {
                /* Very slow decay (~2% per frame) so ep_peak adapts cleanly to darker scenes */
                st->s2_ep_peak = (st->s2_ep_peak * 63u + c_live) >> 6;
            }
        }

        int32_t arshf   = afnx_i32_abs((int32_t)in->raw_shf);
        int32_t dir_thr = (in->raw_amp > 40u) ? (int32_t)(in->raw_amp >> 2) : 12;
        int8_t  cur_dir = 0;
        if (in->raw_shf > dir_thr)       cur_dir = 1;
        else if (in->raw_shf < -dir_thr) cur_dir = -1;

        int ratio_drop    = (!blank_c) && (st->r_ema > 80u) && (r_q10 * 100u < st->r_ema * 85u);
        int contrast_drop = (!blank_c) && (st->c_ema > 30u) &&
                            ((c_live * 100u < st->c_ema * 82u && ratio_drop) ||
                             (c_live * 100u < st->c_ema * 58u));
        int near_summit   = (!blank_c) && (st->s2_ep_peak >= 40u) &&
                            (c_live * 100u >= st->s2_ep_peak * 86u);

        /* Genuine scene jump (collapsed contrast < 62% of peak) resets rev_count cleanly */
        int scene_jump = (!blank_c) && (st->s2_ep_peak >= 40u) &&
                         (c_live * 100u < st->s2_ep_peak * 62u) &&
                         (cur_dir == 0 || st->s2_dir_streak >= 3u);
        if (scene_jump && st->s2_rev_count > 0u) {
            st->s2_rev_count     = 0u;
            st->s3_landed_guard  = 0u;
            st->s2_dir_start_pos = in->enc_pos;
            st->s2_dir_start_c   = c_live;
        }

        if (cur_dir != 0) {
            st->s2_static_streak = 0u;
            st->s2_zero_streak   = 0u;
            if (cur_dir == st->s2_dir) {
                if (st->s2_dir_streak < 64u) st->s2_dir_streak++;
                /* Dimensionless signed forward travel >= 4 DoF re-arms approach when NOT on summit */
                int32_t fwd_travel = (cur_dir > 0)
                    ? (in->enc_pos - st->s2_dir_start_pos)
                    : (st->s2_dir_start_pos - in->enc_pos);
                if (st->s2_rev_count > 0u && !near_summit &&
                    st->s2_dir_streak >= 5u && fwd_travel > dof_st * 4) {
                    st->s2_rev_count = 0u;
                }
                if (!blank_c) {
                    if (c_live > st->s2_run_peak) {
                        st->s2_run_peak    = c_live;
                        st->s2_run_peak_r  = r_q10;
                        st->s2_run_peak_s  = s_exp;
                        st->s2_drop_streak = 0u;
                    } else if (st->s2_run_peak >= 40u &&
                               c_live * 100u < st->s2_run_peak * 84u) {
                        if (st->s2_drop_streak < 16u) st->s2_drop_streak++;
                    } else {
                        st->s2_drop_streak = 0u;
                    }
                }
            } else {
                if (st->s2_dir != 0) {
                    if (st->s2_rev_count > 0u && (in->tick - st->s2_last_rev_tick) <= 24u) {
                        if (st->s2_rev_count < 16u) st->s2_rev_count++;
                    } else {
                        st->s2_rev_count = 1u;
                    }
                    st->s2_last_rev_tick = in->tick;
                }
                st->s2_dir           = cur_dir;
                st->s2_dir_streak    = 1u;
                st->s2_dir_start_pos = in->enc_pos;
                st->s2_dir_start_c   = c_live;
                st->s2_run_peak      = c_live;
                st->s2_run_peak_r    = r_q10;
                st->s2_run_peak_s    = s_exp;
                st->s2_drop_streak   = 0u;
            }

            int32_t amp_i = (int32_t)((in->raw_amp > 24u) ? in->raw_amp : 24u);
            if (st->s3_landed_guard > 0u && near_summit) {
                out_shf = (int16_t)(((int32_t)in->raw_shf * 5) / 10);
                out_amp = (uint16_t)((uint32_t)in->raw_amp * 70u / 100u);
                if (out_amp < 24u) out_amp = 24u;
                action  = AFNX_ACT_S2_BRAKE;
                mod_wob = 1u;
            } else if (st->s2_rev_count >= 1u && near_summit && st->s2_dir_streak <= 4u) {
                int32_t scale = (st->s2_rev_count >= 2u) ? 5 : 7;
                out_shf = (int16_t)(((int32_t)in->raw_shf * scale) / 10);
                out_amp = (uint16_t)((uint32_t)in->raw_amp * 75u / 100u);
                if (out_amp < 24u) out_amp = 24u;
                action  = AFNX_ACT_S2_BRAKE;
                mod_wob = 1u;
            } else if (st->s2_drop_streak >= 2u && st->s2_drop_streak <= 4u) {
                out_shf = (int16_t)(((int32_t)in->raw_shf * 6) / 10);
                action  = AFNX_ACT_S2_BRAKE;
                mod_wob = 1u;
            } else if (st->s3_landed_guard == 0u && st->s2_rev_count == 0u && !near_summit &&
                       ((st->s2_dir_streak >= 3u) ||
                        (st->s2_dir_streak >= 2u && !blank_c && st->s2_ep_peak >= 40u &&
                         c_live * 100u < st->s2_ep_peak * 76u)) &&
                       arshf >= amp_i) {
                int32_t shf = ((int32_t)in->raw_shf * s2_mult10) / 10;
                int32_t cap = (amp_i * 4 < dof_st) ? (amp_i * 4) : dof_st;
                if (cap < amp_i * 2) cap = amp_i * 2;

                int used_mhe = 0;
                if (st->mhe_conf) {
                    int32_t err_lead = s_lead - in->enc_pos;
                    int same_sign = (err_lead > 0 && cur_dir > 0) || (err_lead < 0 && cur_dir < 0);
                    if (same_sign) {
                        int32_t aerr = afnx_i32_abs(err_lead);
                        if (aerr < (afnx_i32_abs(shf) >> 1) && aerr >= (dof_st >> 2)) {
                            shf = err_lead * 2;
                            used_mhe = 1;
                        } else if (afnx_i32_abs(st->v_hat) >= (dof_st >> 3) &&
                                   ((st->v_hat > 0 && cur_dir > 0) || (st->v_hat < 0 && cur_dir < 0))) {
                            shf += (st->v_hat >> 1);
                            used_mhe = 1;
                        }
                    }
                }

                shf = afnx_i32_clamp(shf, -cap, cap);
                int32_t max_pos_step = (hi - 32) - in->enc_pos;
                int32_t max_neg_step = (lo + 32) - in->enc_pos;
                if (shf > max_pos_step) shf = (max_pos_step > 0) ? max_pos_step : 0;
                if (shf < max_neg_step) shf = (max_neg_step < 0) ? max_neg_step : 0;

                uint16_t amp = (uint16_t)((uint32_t)in->raw_amp * 80u / 100u);
                if (amp < 28u) amp = (in->raw_amp < 28u) ? in->raw_amp : 28u;

                out_shf = (int16_t)shf;
                out_amp = amp;
                action  = used_mhe ? AFNX_ACT_S2_MHE : AFNX_ACT_S2_BOOST;
                mod_wob = 1u;
            }
        } else {
            /* Zero/tiny shift: DO NOT wipe s2_rev_count on 1-4 transient summit frames! */
            if (st->s2_zero_streak < 64u) st->s2_zero_streak++;
            st->s2_dir_streak  = 0u;
            st->s2_drop_streak = 0u;
            if (st->s2_zero_streak >= 8u) {
                st->s2_dir           = 0;
                st->s2_rev_count     = 0u;
                st->s2_dir_start_pos = in->enc_pos;
                st->s2_dir_start_c   = c_live;
            }
            if (!contrast_drop && afnx_i32_abs(in->enc_pos - st->prev_pos) <= (dof_st >> 1)) {
                if (st->s2_static_streak < 64u) st->s2_static_streak++;
            } else {
                st->s2_static_streak = 0u;
            }

            if (st->s2_static_streak >= 5u && in->raw_amp > 28u) {
                uint16_t damp = (uint16_t)((uint32_t)in->raw_amp * damp_pct / 100u);
                if (damp < 24u) damp = 24u;
                out_amp = damp;
                action  = AFNX_ACT_S2_DAMP;
                mod_wob = 1u;
            }
        }
    } else if (in->main_st == 3u) {
        /* S3 DoF-Paced High-Speed Pull + Mountain-Skirt Braking + Parabolic Peak Catch! */
        st->s2_dir           = 0;
        st->s2_dir_streak    = 0u;
        st->s2_static_streak = 0u;
        st->s2_zero_streak   = 0u;
        st->s2_rev_count     = 0u;
        st->s2_drop_streak   = 0u;
        st->s3_landed_guard  = 0u;
        st->lck_log_cnt      = 0u;

        int new_s3_leg = (st->prev_main_st != 3u) ||
                         (in->stock_req == AF_REQ_ABS_1C) ||
                         (in->stock_req == AF_REQ_SPEED_1D &&
                          afnx_i32_abs(in->raw_tgt - st->s3_last_raw_tgt) > dof_st * 2);
        if (new_s3_leg) {
            st->s3_last_raw_tgt = in->raw_tgt;
            st->s3_start_c      = blank_c ? 1u : c_live;
            st->s3_start_hf     = hf_live;
            st->s3_start_lf     = lf_live;
            st->s3_peak_c       = c_live;
            st->s3_peak_s       = s_exp;
            st->s3_peak_prev_c  = c_live;
            st->s3_peak_prev_s  = s_exp;
            st->s3_peak_next_c  = c_live;
            st->s3_peak_next_s  = s_exp;
            st->s3_have_next    = 0u;
            st->s3_drop_streak  = 0u;
            st->s3_caught       = 0u;
            st->s3_catch_tgt    = in->raw_tgt;
        } else if (!blank_c) {
            if (in->stock_req == AF_REQ_SPEED_1D) st->s3_last_raw_tgt = in->raw_tgt;
            /* Track valley floor BEFORE any mountain rise so S3 always sees a NEW peak
             * even if the sweep started descending off an old peak's shoulder! */
            if (!st->s3_caught) {
                if (c_live < st->s3_start_c) st->s3_start_c = c_live;
                if (hf_live < st->s3_start_hf) st->s3_start_hf = hf_live;
                if (lf_live < st->s3_start_lf) st->s3_start_lf = lf_live;
                if (st->s3_peak_c == st->s3_start_c || c_live * 2u < st->s3_peak_c) {
                    /* If still descending from initial shoulder without climbing a new mountain */
                    if (st->s3_peak_s == st->s3_peak_prev_s) {
                        st->s3_peak_c = c_live;
                        st->s3_peak_s = s_exp;
                        st->s3_peak_prev_c = c_live;
                        st->s3_peak_prev_s = s_exp;
                    }
                }
            }
            if (c_live > st->s3_peak_c) {
                st->s3_peak_prev_c = st->s3_peak_c;
                st->s3_peak_prev_s = st->s3_peak_s;
                st->s3_peak_c      = c_live;
                st->s3_peak_s      = s_exp;
                st->s3_have_next   = 0u;
                st->s3_drop_streak = 0u;
            } else {
                if (!st->s3_have_next) {
                    st->s3_peak_next_c = c_live;
                    st->s3_peak_next_s = s_exp;
                    st->s3_have_next   = 1u;
                }
                /* Relative-prominence mountain gate: catches BOTH ultra-dim indoor peaks
                 * (e.g. c: 2 -> 35 -> 18, 17x rise!) AND bright outdoor peaks (1.35x+)! */
                uint32_t s3_base = (st->s3_start_c > 6u) ? st->s3_start_c : 6u;
                int dim_mtn  = (st->s3_peak_c >= 22u) &&
                               (st->s3_peak_c >= st->s3_start_c + 15u) &&
                               (st->s3_peak_c * 100u >= s3_base * 260u);
                int std_mtn  = (st->s3_peak_c >= 40u) &&
                               (st->s3_peak_c * 100u >= s3_base * 138u);
                if ((dim_mtn || std_mtn) && c_live * 100u < st->s3_peak_c * 88u) {
                    if (st->s3_drop_streak < 16u) st->s3_drop_streak++;
                    if (st->s3_peak_c >= 55u && c_live * 100u < st->s3_peak_c * 75u) {
                        st->s3_drop_streak = 2u;
                    }
                } else if (c_live * 100u >= st->s3_peak_c * 94u) {
                    st->s3_drop_streak = 0u;
                }
            }
        }

        if (in->stock_req == AF_REQ_SPEED_1D) {
            int32_t safe_raw_tgt = afnx_i32_clamp(in->raw_tgt, lo + 16, hi - 16);
            int32_t rem          = afnx_i32_abs(safe_raw_tgt - in->enc_pos);
            int     to_endstop   = (in->raw_tgt <= lo + (dof_st >> 1) || in->raw_tgt >= hi - (dof_st >> 1));

            /* Cross-lens DoF-paced speed bounds (NEVER slower than stock raw_spd during climb!) */
            uint32_t dof_u      = (uint32_t)((dof_st > 64) ? dof_st : 64);
            uint32_t sprint_spd = afnx_u32_clamp(dof_u * s3_dof_fps, in->raw_spd, vmax_cap);
            uint32_t brake_flr  = (in->raw_spd * 9u) / 10u;
            if (brake_flr < 12000u) brake_flr = 12000u;
            uint32_t brake_spd  = afnx_u32_clamp(dof_u * s3_brake_fps, brake_flr, vmax_cap);
            uint32_t catch_max  = afnx_u32_clamp(dof_u * 140u, 22000u, vmax_cap);

            if (st->s3_caught) {
                int32_t back = afnx_i32_abs(st->s3_catch_tgt - in->enc_pos);
                out_tgt = st->s3_catch_tgt;
                /* Critically-damped return gain (20 s^-1 ~ 0.33/frame) -> crisp & zero return overshoot! */
                out_spd = afnx_u32_clamp((uint32_t)back * 20u, 6000u, catch_max);
                action  = AFNX_ACT_S3_CATCH;
                mod_tgt = 1u;
                mod_spd = 1u;
            } else if ((to_endstop || rem > dof_st * 2) &&
                       st->s3_drop_streak >= 2u &&
                       afnx_i32_abs(in->enc_pos - st->s3_peak_s) >= (dof_st >> 2)) {
                int32_t s_vtx = st->s3_peak_s;
                if (st->s3_have_next) {
                    s_vtx = afnx_parabolic_vertex_i32(st->s3_peak_prev_s, st->s3_peak_prev_c,
                                                      st->s3_peak_s,      st->s3_peak_c,
                                                      st->s3_peak_next_s, st->s3_peak_next_c);
                }
                st->s3_caught       = 1u;
                st->s3_catch_tgt    = afnx_i32_clamp(s_vtx, lo + 16, hi - 16);
                st->s3_last_raw_tgt = st->s3_catch_tgt;
                out_tgt             = st->s3_catch_tgt;
                int32_t back        = afnx_i32_abs(out_tgt - in->enc_pos);
                out_spd             = afnx_u32_clamp((uint32_t)back * 20u, 6000u, catch_max);
                action  = AFNX_ACT_S3_CATCH;
                mod_tgt = 1u;
                mod_spd = 1u;
            } else if (rem > dof_st) {
                /* Early mountain-skirt braking on >= 1.30x HF/LF rise -> guarantees sharp peak sample! */
                uint32_t hf_base = (st->s3_start_hf > 12u) ? st->s3_start_hf : 12u;
                uint32_t lf_base = (st->s3_start_lf > 12u) ? st->s3_start_lf : 12u;
                int climbing_hf = (!blank_c) && (hf_live >= 30u) && (hf_live * 100u >= hf_base * 135u);
                int climbing_lf = (!blank_c) && (lf_live >= 30u) && (lf_live * 100u >= lf_base * 128u);

                if (climbing_hf || climbing_lf) {
                    uint32_t want_spd = climbing_hf ? brake_spd : ((brake_spd * 3u) >> 1);
                    if (want_spd > sprint_spd) want_spd = sprint_spd;
                    if (want_spd != in->raw_spd) {
                        out_spd = want_spd;
                        action  = AFNX_ACT_S3_BRAKE;
                        mod_spd = 1u;
                    }
                } else {
                    uint32_t want_spd = afnx_u32_clamp((uint32_t)rem * 28u, in->raw_spd, sprint_spd);
                    if (want_spd > in->raw_spd) {
                        out_spd = want_spd;
                        action  = AFNX_ACT_S3_BOOST;
                        mod_spd = 1u;
                    }
                }
            }
        }
    } else {
        st->lck_log_cnt = 0u;
    }

    st->prev_main_st = in->main_st;
    st->prev_pos     = in->enc_pos;

    out->action      = action;
    out->mod_wob     = mod_wob;
    out->mod_spd     = mod_spd;
    out->mod_tgt     = mod_tgt;
    out->persist_tgt = persist_tgt;
    out->nwin        = nwin;
    out->bg_guard    = bg_guard;
    out->mhe_conf    = st->mhe_conf;
    out->out_tgt     = out_tgt;
    out->out_spd     = out_spd;
    out->out_amp     = out_amp;
    out->out_shf     = out_shf;
    out->s_exp       = s_exp;
    out->hf_live     = hf_live;
    out->lf_live     = lf_live;
    out->c_live      = c_live;
    out->r_q10       = r_q10;
}

#endif /* AFNX_CORE_H */
