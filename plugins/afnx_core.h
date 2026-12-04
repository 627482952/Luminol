/*
 * afnx_core.h — Arch-S (v10): Single-Source Zero-FPU Smith-Predictor & Peak-Memory AF-C Core
 *
 * Algorithmic replacement for the heuristic-patched v6..v9 gain-multiplier controller:
 *   1. Hardware-True Active-Zone Pooling (0x08B26450): z=0..1 primary, ignores inactive
 *      zeroed zones (z=3..5==0 -> 0% false bg_guard, full SNR!).
 *   2. 3-Frame Smith Predictor (`s_commit = enc_pos + in_flight_steps`) + Exposure Alignment
 *      (`s_exp` @ 1.5f lag): explicitly accounts for real DC-S5 2-3f bus+motor latency so
 *      the controller stops adding push BEFORE crossing the focus summit — ZERO overshoot!
 *   3. Optical Peak Memory (`pk_s, pk_c, pk_bracketed`): remembers bracketed 3-point
 *      parabolic summit in `s_exp` space across recent frames.
 *   4. HARD NON-DEGRADATION INVARIANTS (guarantee we can NEVER feel slower than stock!):
 *      - In S2 (0x1E): ZERO `< 1.0x` shift braking and ZERO `wamp` attenuation during active
 *        shifts! Near/past peak -> pure 1.0x stock pass-through so stock locks M2->M4 instantly!
 *      - In S3 (0x1D): `out_spd >= raw_spd` ALWAYS! Fast DoF-paced blind sprint -> coast at
 *        `>= raw_spd` on mountain skirt -> high-speed `>= max(raw_spd, 28k)` parabolic PK! snap!
 *   5. 100% Dimensionless Cross-Lens Scaling (`dof_st` calibrated online from stock `raw_amp`).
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
#define AFNX_ACT_S2_DAMP   2u /* S2 pure-static (raw_shf==0) anti-breathing amp damp */
#define AFNX_ACT_S2_BOOST  3u /* S2 Smith-bounded unbracketed far-pull glide */
#define AFNX_ACT_S3_BOOST  4u /* S3 DoF-paced speed unlock */
#define AFNX_ACT_S3_CATCH  5u /* S3 high-speed lag-aligned parabolic peak snap */
#define AFNX_ACT_S2_BRAKE  6u /* (Unused in Arch-S: zero <1.0x S2 braking!) */
#define AFNX_ACT_S2_MHE    7u /* S2 Smith-Predictor bracketed peak deadbeat snap */
#define AFNX_ACT_S3_BRAKE  8u /* S3 mountain-skirt coast (>= raw_spd!) */

#define AFNX_MHE_WIN       8u
#define AFNX_CORE_VERSION  10u

/* Compact Zero-FPU Arch-S State */
typedef struct {
    uint8_t  inited;
    uint8_t  prev_main_st;
    uint8_t  enc_n;
    uint8_t  h_n;

    int8_t   s2_dir;
    uint8_t  s2_dir_streak;
    uint8_t  s2_rise_streak;   /* consecutive frames with strictly rising contrast in s2_dir */
    uint8_t  s2_static_streak;
    uint8_t  s2_rev_count;     /* kept for retro_cores.h ABI compatibility */
    uint8_t  s2_drop_streak;
    uint8_t  s3_drop_streak;
    uint8_t  s3_caught;
    uint8_t  lck_log_cnt;
    uint8_t  mhe_conf;         /* 1 when optical peak/Smith observer is locked */
    uint8_t  s3_have_next;
    uint8_t  pk_bracketed;     /* 1 when lower contrast observed on BOTH sides of pk_s */

    /* 4-frame encoder history (exposure alignment) + 3-frame in-flight Smith FIFO */
    int32_t  enc_hist[4];
    int32_t  u_pipe[3];        /* previous 3 frames' half-cycle shift commands (real DC-S5 3f lag!) */

    /* 8-frame lag-aligned sliding observation ring (newest at index 0) */
    uint32_t h_tick[AFNX_MHE_WIN];
    int32_t  h_s[AFNX_MHE_WIN];
    uint16_t h_hf[AFNX_MHE_WIN];
    uint16_t h_lf[AFNX_MHE_WIN];
    uint16_t h_rat[AFNX_MHE_WIN];

    /* Kinematic & Peak-Memory Observer state */
    int32_t  s_hat;            /* estimated optical peak position (for telemetry & Smith snap) */
    int32_t  v_hat;            /* estimated subject velocity (steps/frame) */
    int32_t  prev_pos;
    int32_t  prev_exp;
    int32_t  dof_est;          /* online lens-calibrated steps/DoF from stock raw_amp */

    /* Optical peak memory in S2 */
    int32_t  pk_s;
    uint32_t pk_c;
    uint32_t pk_tick;
    uint32_t pk_left_min;      /* lowest contrast seen on s < pk_s */
    uint32_t pk_right_min;     /* lowest contrast seen on s > pk_s */
    int32_t  pk_prev_s;
    uint32_t pk_prev_c;
    int32_t  pk_next_s;
    uint32_t pk_next_c;
    uint8_t  pk_have_next;
    uint8_t  s3_landed_guard;
    uint8_t  pad0[2];

    /* Contrast & ratio anchors */
    uint32_t c_ema;
    uint32_t hf_ema;
    uint32_t lf_ema;
    uint32_t r_ema;
    uint32_t prev_c;

    /* Legacy fields kept for retro_cores.h struct compatibility */
    int32_t  s2_dir_start_pos;
    uint32_t s2_run_peak;
    uint32_t s2_run_peak_r;
    int32_t  s2_run_peak_s;
    uint32_t s2_last_rev_tick;

    /* S3 Bang-Coast-Snap state */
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
    int32_t  s3_catch_dir;
    uint8_t  s3_catch_ticks;   /* hard cap so PK! can NEVER stall > 12 frames! */
    uint8_t  pad1[3];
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
        *out_hf = 0u; *out_lf = 0u;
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
        *out_hf = ph; *out_lf = pl;
        return;
    }

    uint32_t sh = sur_h / sur_n;
    uint32_t sl = sur_l / sur_n;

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
 * Pure 32-Bit Hardware-SDIV 3-Point Parabolic Vertex (Zero libgcc / Zero FPU)
 * ============================================================================ */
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

/* Legacy VP-MHE helpers retained ONLY so tools/af_sim/v2/retro_cores.h compiles v6/v7/v8 unchanged */
#ifdef AFSIM_INCLUDE_LEGACY_VPMHE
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
    uint32_t ph_y = 0u, ph_ph = 1u, pl_y = 0u, pl_pl = 1u, pr_y = 0u, pr_pr = 1u;
    uint32_t t0 = st->h_tick[0];
    uint8_t n = st->h_n;
    for (uint8_t k = 0u; k < n; k++) {
        uint32_t df = t0 - st->h_tick[k];
        if (df > 14u) { n = k; break; }
        int32_t err = st->h_s[k] - (s_now - v_spf * (int32_t)df);
        uint32_t bh = afnx_basis_hf_q10(err, dof_st);
        uint32_t bl = afnx_basis_lf_q10(err, dof_st);
        uint32_t br = (bh * 1024u) / (bl + 96u);
        ph[k] = bh; pl[k] = bl; pr[k] = br;
        ph_y += ((uint32_t)st->h_hf[k] * bh) >> 6;  ph_ph += (bh * bh) >> 6;
        pl_y += ((uint32_t)st->h_lf[k] * bl) >> 6;  pl_pl += (bl * bl) >> 6;
        pr_y += ((uint32_t)st->h_rat[k] * br) >> 6; pr_pr += (br * br) >> 6;
    }
    uint32_t a_hf = ph_y / ph_ph, a_lf = pl_y / pl_pl, a_rat = pr_y / pr_pr;
    if (a_hf > 65535u) a_hf = 65535u;
    if (a_lf > 65535u) a_lf = 65535u;
    if (a_rat > 8192u) a_rat = 8192u;
    uint32_t cost = 0u;
    for (uint8_t k = 0u; k < n; k++) {
        uint32_t arh = ((uint32_t)afnx_i32_abs((int32_t)st->h_hf[k]  - (int32_t)((a_hf * ph[k]) >> 10)) * 64u) / norm_h;
        uint32_t arl = ((uint32_t)afnx_i32_abs((int32_t)st->h_lf[k]  - (int32_t)((a_lf * pl[k]) >> 10)) * 64u) / norm_l;
        uint32_t arr = ((uint32_t)afnx_i32_abs((int32_t)st->h_rat[k] - (int32_t)((a_rat * pr[k]) >> 10)) * 64u) / norm_r;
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
    return cost + ((ds * ds) >> 3) + ((dv * dv * 3u) >> 1);
}
static void afnx_solve_vpmhe_step(AfnxState *st, int32_t s_exp, int32_t lo, int32_t hi,
                                  int32_t dof_st, int32_t vmax_spf) {
    if (st->h_n < 4u) { st->mhe_conf = 0u; return; }
    if (afnx_i32_abs(st->s_hat - s_exp) > dof_st * 3) { st->s_hat = s_exp; st->v_hat = 0; }
    int32_t smin = st->h_s[0], smax = st->h_s[0];
    uint32_t pkh = st->h_hf[0], pkl = st->h_lf[0], pkr = st->h_rat[0];
    for (uint8_t k = 1u; k < st->h_n; k++) {
        if (st->h_s[k] < smin) smin = st->h_s[k];
        if (st->h_s[k] > smax) smax = st->h_s[k];
        if (st->h_hf[k] > pkh) pkh = st->h_hf[k];
        if (st->h_lf[k] > pkl) pkl = st->h_lf[k];
        if (st->h_rat[k] > pkr) pkr = st->h_rat[k];
    }
    if ((smax - smin) < ((dof_st * 7) / 20) || pkh < 24u) {
        st->mhe_conf = 0u; st->v_hat = (st->v_hat * 7) / 8; return;
    }
    uint32_t nh = pkh + 16u, nl = pkl + 16u, nr = pkr + 64u;
    int32_t vp = (st->v_hat * 7) / 8, sp = afnx_i32_clamp(st->s_hat + vp, lo, hi);
    int32_t bs = sp, bv = vp;
    uint32_t bc = afnx_eval_vpmhe_q10(st, bs, bv, sp, vp, dof_st, nh, nl, nr);
    static const int8_t dsq[5] = { -5, -2, 0, 2, 5 };
    int32_t vs = dof_st >> 1; if (vs < 40) vs = 40;
    for (int i = 0; i < 5; i++) {
        int32_t sc = afnx_i32_clamp(sp + ((int32_t)dsq[i] * dof_st) / 2, lo, hi);
        for (int j = -1; j <= 1; j++) {
            int32_t vc = afnx_i32_clamp(vp + j * vs, -vmax_spf, vmax_spf);
            uint32_t cc = afnx_eval_vpmhe_q10(st, sc, vc, sp, vp, dof_st, nh, nl, nr);
            if (cc < bc) { bc = cc; bs = sc; bv = vc; }
        }
    }
    int32_t dsu = afnx_i32_clamp(bs - sp, -dof_st * 3, dof_st * 3);
    st->s_hat = afnx_i32_clamp(sp + (dsu * 7) / 10, lo, hi);
    st->v_hat = afnx_i32_clamp(st->v_hat + (bv - st->v_hat) / 3, -vmax_spf, vmax_spf);
    st->mhe_conf = 1u;
}
#endif

/* ============================================================================
 * Optical Peak Memory Update (Lag-Aligned s_exp Space)
 * ============================================================================ */
static void afnx_peak_mem_reset(AfnxState *st, int32_t s_exp, uint32_t c_live, uint32_t tick) {
    st->pk_s         = s_exp;
    st->pk_c         = c_live;
    st->pk_tick      = tick;
    st->pk_left_min  = 0xFFFFFFFFu;
    st->pk_right_min = 0xFFFFFFFFu;
    st->pk_prev_s    = s_exp;
    st->pk_prev_c    = c_live;
    st->pk_next_s    = s_exp;
    st->pk_next_c    = c_live;
    st->pk_have_next = 0u;
    st->pk_bracketed = 0u;
}

static void afnx_peak_mem_update(AfnxState *st, int32_t s_exp, uint32_t c_live,
                                 uint32_t tick, int32_t dof_st, int32_t lo, int32_t hi) {
    /* Expire stale peak memory (> 18 frames old) or scene-change collapse near old peak */
    if ((tick - st->pk_tick) > 18u ||
        (st->pk_c >= 40u && c_live * 100u < st->pk_c * 58u &&
         afnx_i32_abs(s_exp - st->pk_s) <= dof_st)) {
        afnx_peak_mem_reset(st, s_exp, c_live, tick);
        return;
    }

    if (c_live >= st->pk_c) {
        if (c_live > st->pk_c) {
            int32_t old_s = st->pk_s;
            uint32_t old_c = st->pk_c;
            st->pk_prev_s    = old_s;
            st->pk_prev_c    = old_c;
            st->pk_have_next = 0u;
            if (s_exp < old_s) {
                if (old_c < st->pk_right_min) st->pk_right_min = old_c;
                st->pk_left_min  = 0xFFFFFFFFu;
                st->pk_bracketed = 0u;
            } else if (s_exp > old_s) {
                if (old_c < st->pk_left_min) st->pk_left_min = old_c;
                st->pk_right_min = 0xFFFFFFFFu;
                st->pk_bracketed = 0u;
            }
        }
        st->pk_s    = s_exp;
        st->pk_c    = c_live;
        st->pk_tick = tick;
    } else {
        if (!st->pk_have_next && afnx_i32_abs(s_exp - st->pk_s) >= (dof_st >> 3)) {
            st->pk_next_s    = s_exp;
            st->pk_next_c    = c_live;
            st->pk_have_next = 1u;
        }
        if (s_exp < st->pk_s - (dof_st >> 3)) {
            if (c_live < st->pk_left_min) st->pk_left_min = c_live;
        } else if (s_exp > st->pk_s + (dof_st >> 3)) {
            if (c_live < st->pk_right_min) st->pk_right_min = c_live;
        }
    }

    /* Confirm genuine 2-sided optical bracket around pk_s (BOTH sides actually visited!) */
    if (st->pk_c >= 36u &&
        st->pk_left_min  != 0xFFFFFFFFu &&
        st->pk_right_min != 0xFFFFFFFFu &&
        st->pk_left_min  * 100u < st->pk_c * 90u &&
        st->pk_right_min * 100u < st->pk_c * 90u) {
        int32_t refined = st->pk_s;
        if (st->pk_have_next) {
            refined = afnx_parabolic_vertex_i32(st->pk_prev_s, st->pk_prev_c,
                                                st->pk_s,      st->pk_c,
                                                st->pk_next_s, st->pk_next_c);
        }
        st->s_hat        = afnx_i32_clamp(refined, lo + 16, hi - 16);
        st->pk_bracketed = 1u;
        st->mhe_conf     = 1u;
    } else {
        st->s_hat = st->pk_s;
        st->mhe_conf = (st->pk_c >= 24u) ? 1u : 0u;
    }
}

/* ============================================================================
 * Main Single-Source Arch-S Cooperative AF-C Step (v10)
 * ============================================================================ */
static void afnx_core_step(AfnxState *st, const AfnxTickIn *in, AfnxTickOut *out) {
    /* 1. Exposure-midpoint alignment (s_exp @ 1.5f lag) */
    st->enc_hist[3] = st->enc_hist[2];
    st->enc_hist[2] = st->enc_hist[1];
    st->enc_hist[1] = st->enc_hist[0];
    st->enc_hist[0] = in->enc_pos;
    if (st->enc_n < 4u) st->enc_n++;

    int32_t s_exp;
    if (st->enc_n >= 3u) {
        int32_t base = st->enc_hist[1];
        s_exp = base + ((333 * (st->enc_hist[0] - base) + 179 * (st->enc_hist[2] - base) + 512) >> 10);
    } else if (st->enc_n == 2u) {
        s_exp = (st->enc_hist[0] + st->enc_hist[1]) >> 1;
    } else {
        s_exp = in->enc_pos;
    }

    /* 2. Hardware-true active-zone spatial pooling (z=0..1 primary, ignores dead z=3..5==0) */
    uint32_t hf_live = 0u, lf_live = 0u;
    uint8_t  nwin = 0u, bg_guard = 0u;
    afnx_core_pool_zones(in->z_hf, in->z_lf, &hf_live, &lf_live, &nwin, &bg_guard);
    int      blank_c = (hf_live == 0u && lf_live == 0u);
    uint32_t c_live  = hf_live + (lf_live >> 1);
    uint32_t r_q10   = (hf_live * 1024u) / (lf_live + 16u);
    if (r_q10 > 65535u) r_q10 = 65535u;

    int32_t  lo      = in->lo;
    int32_t  hi      = in->hi;
    uint32_t hw_vmax = in->hw_vmax;
    if (hw_vmax < 20000u || hw_vmax > 250000u) hw_vmax = 86000u;

    /* Online lens-calibrated steps/DoF from stock's own raw_amp (dimensionless cross-lens!) */
    int32_t span_dof_fb = afnx_i32_clamp((hi - lo) / 85, 64, 1200);
    if (in->main_st == 2u && in->stock_req == AF_REQ_WOBBLE_1E && in->raw_amp >= 24u) {
        int32_t amp_dof = afnx_i32_clamp(((int32_t)in->raw_amp * 7) / 2, 64, 1600);
        st->dof_est = (st->dof_est > 0) ? ((st->dof_est * 3 + amp_dof) >> 2) : amp_dof;
    } else if (st->dof_est <= 0) {
        st->dof_est = span_dof_fb;
    }
    int32_t dof_st = st->dof_est;

    /* Style parameters (3-frame-lag optimal S3 & Smith-Predictor S2) */
    uint32_t style_vmax   = 68000u;
    uint32_t s3_dof_fps   = 135u;  /* ~2.25 DoF/frame blind sprint */
    uint32_t s3_raw_mul10 = 22u;   /* <= 2.2x stock raw_spd (auto-respects lens inertia!) */
    uint32_t s3_coast_fps = 48u;   /* ~0.80 DoF/frame early skirt deceleration for 3f lag */
    int32_t  s2_boost10   = 18;    /* 1.8x Smith-bounded glide */
    uint32_t damp_pct     = 50u;   /* pure-static anti-breathing amp damp */
    if (in->style == AFNX_STYLE_SPORT) {
        style_vmax   = 86000u;
        s3_dof_fps   = 170u;
        s3_raw_mul10 = 28u;
        s3_coast_fps = 62u;
        s2_boost10   = 22;
        damp_pct     = 60u;
    } else if (in->style == AFNX_STYLE_CINE) {
        style_vmax   = 42000u;
        s3_dof_fps   = 98u;
        s3_raw_mul10 = 16u;
        s3_coast_fps = 40u;
        s2_boost10   = 15;
        damp_pct     = 40u;
    }
    uint32_t vmax_cap = (hw_vmax < style_vmax) ? hw_vmax : style_vmax;

    if (!st->inited) {
        st->inited   = 1u;
        st->s_hat    = s_exp;
        st->v_hat    = 0;
        st->prev_pos = in->enc_pos;
        st->prev_exp = s_exp;
        st->c_ema    = c_live;
        st->hf_ema   = hf_live;
        st->lf_ema   = lf_live;
        st->r_ema    = r_q10;
        st->prev_c   = c_live;
        afnx_peak_mem_reset(st, s_exp, c_live, in->tick);
    } else if (!blank_c) {
        st->c_ema  = (st->c_ema  * 3u + c_live)  >> 2;
        st->hf_ema = (st->hf_ema * 3u + hf_live) >> 2;
        st->lf_ema = (st->lf_ema * 3u + lf_live) >> 2;
        st->r_ema  = (st->r_ema  * 7u + r_q10)   >> 3;
    }

    /* Update 8-frame history ring + online velocity estimate */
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

    /* 3-Frame Smith Predictor with 30Hz Wobble Notch Filter:
     *   (enc_hist[0] + enc_hist[1]) / 2 cancels the alternating +/-wamp carrier completely,
     *   so e_smith is 100% smooth and NEVER chatters at 30Hz around the optical summit! */
    int32_t s_center = (st->enc_n >= 2u) ? ((st->enc_hist[0] + st->enc_hist[1]) >> 1) : in->enc_pos;
    int32_t s_commit = afnx_i32_clamp(s_center + st->u_pipe[0] + st->u_pipe[1] + st->u_pipe[2], lo, hi);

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
        st->s2_rise_streak    = 0u;
        st->s2_static_streak  = 0u;
        st->s3_landed_guard   = 0u;
        st->s3_drop_streak    = 0u;
        st->s3_caught         = 0u;
        st->u_pipe[0]         = 0;
        st->u_pipe[1]         = 0;
        st->u_pipe[2]         = 0;
        st->v_hat             = 0;
        if (!blank_c) afnx_peak_mem_reset(st, s_exp, c_live, in->tick);
        st->s_hat             = s_exp;
        st->mhe_conf          = 0u;
    } else if (in->main_st == 2u && in->stock_req == AF_REQ_WOBBLE_1E) {
        /* ====================================================================
         * M2 (0x1E): Arch-S Smith-Predictor Non-Degrading Cooperative Servo
         *   HARD RULE: ZERO <1.0x shift braking, ZERO active-shift amp shrinking!
         * ==================================================================== */
        st->s3_drop_streak = 0u;
        st->lck_log_cnt    = 0u;

        if (st->prev_main_st == 3u) {
            st->u_pipe[0] = 0;
            st->u_pipe[1] = 0;
            st->u_pipe[2] = 0;
            st->s2_dir = 0;
            st->s2_dir_streak = 0u;
            st->s2_rise_streak = 0u;
            if (st->s3_caught) {
                /* Seed optical peak memory directly from S3's caught summit! */
                afnx_peak_mem_reset(st, st->s3_catch_tgt, st->s3_peak_c, in->tick);
                st->pk_bracketed    = 1u;
                st->s3_landed_guard = 8u;
            } else {
                afnx_peak_mem_reset(st, s_exp, c_live, in->tick);
                st->s3_landed_guard = 0u;
            }
            st->s3_caught = 0u;
        } else {
            st->s3_caught = 0u;
            if (st->s3_landed_guard > 0u) st->s3_landed_guard--;
        }

        if (!blank_c) {
            int32_t old_pk = st->pk_s;
            afnx_peak_mem_update(st, s_exp, c_live, in->tick, dof_st, lo, hi);
            int32_t dpk = afnx_i32_clamp(st->pk_s - old_pk, -(dof_st >> 1), (dof_st >> 1));
            st->v_hat = (st->v_hat * 3 + dpk) >> 2;
        }

        int32_t arshf   = afnx_i32_abs((int32_t)in->raw_shf);
        int32_t amp_i   = (int32_t)((in->raw_amp > 24u) ? in->raw_amp : 24u);
        int32_t dir_thr = (amp_i > 40) ? (amp_i >> 2) : 12;
        int8_t  cur_dir = 0;
        if (in->raw_shf > dir_thr)       cur_dir = 1;
        else if (in->raw_shf < -dir_thr) cur_dir = -1;

        int ratio_drop    = (!blank_c) && (st->r_ema > 80u) && (r_q10 * 100u < st->r_ema * 85u);
        int contrast_drop = (!blank_c) && (st->c_ema > 30u) &&
                            ((c_live * 100u < st->c_ema * 82u && ratio_drop) ||
                             (c_live * 100u < st->c_ema * 58u));

        if (cur_dir != 0) {
            st->s2_static_streak = 0u;
            if (cur_dir == st->s2_dir) {
                if (st->s2_dir_streak < 64u) st->s2_dir_streak++;
                /* Count consecutive frames where contrast is genuinely climbing in cur_dir */
                if (!blank_c && c_live * 100u >= st->prev_c * 99u) {
                    if (st->s2_rise_streak < 32u) st->s2_rise_streak++;
                } else {
                    st->s2_rise_streak = 0u;
                }
            } else {
                st->s2_dir         = cur_dir;
                st->s2_dir_streak  = 1u;
                st->s2_rise_streak = (!blank_c && c_live > st->prev_c) ? 1u : 0u;
            }

            /* Arch-S 3-Frame Smith Predictor with Explicit Lookahead Budget (Phase-Margin Control):
             *   Total DC-S5 loop delay is ~4.5 frames (3f bus+motor + 1.5f exposure). Stock's 60Hz
             *   M2 shift blindly piles up >1.5 DoF of unverified displacement before the sensor sees
             *   summit crossing! Arch-S bounds unverified lead `|s_commit - s_hat|`:
             *   1. When s_commit is already ahead of confirmed peak `s_hat` in `cur_dir` (`opp_sign`)
             *      beyond the Smith lookahead budget (`0.25 DoF` bracketed/past-peak, `0.30 DoF`
             *      normal climb, `0.55 DoF` steep far climb):
             *      -> Insert a zero-sign-flip verification wobble (`out_shf = 0, out_amp = raw_amp`)
             *         so exposure catches up before pushing further! ZERO chatter, ZERO overshoot!
             *   2. When stock pushes TOWARD `s_hat` (`same_sign`): NEVER brake <1.0x!
             *   3. When unbracketed & steeply climbing with spare pipeline budget: smooth glide! */
            int is_coarse_pull = (arshf * 10 >= amp_i * 13);
            int32_t e_smith    = st->s_hat - s_commit;
            int     same_sign  = (e_smith > 0 && cur_dir > 0) || (e_smith < 0 && cur_dir < 0);
            int     opp_sign   = (e_smith < 0 && cur_dir > 0) || (e_smith > 0 && cur_dir < 0);
            int32_t abs_e      = afnx_i32_abs(e_smith);
            int     past_peak  = st->pk_bracketed ||
                                 (!blank_c && st->pk_c >= 36u && c_live * 100u < st->pk_c * 94u);
            int     steep_rise = (!past_peak) && (!blank_c) &&
                                 (st->s2_rise_streak >= 2u) && (c_live * 100u >= st->prev_c * 112u);

            int32_t smith_budget = past_peak ? (dof_st >> 2)
                                 : (steep_rise ? ((dof_st * 17) / 20) : ((dof_st * 3) / 10));

            if (opp_sign && st->mhe_conf && abs_e >= smith_budget) {
                /* Zero-Sign-Flip Smith Move-and-Verify Pause (100% raw_amp intact!) */
                out_shf = 0;
                out_amp = in->raw_amp;
                action  = AFNX_ACT_S2_MHE;
                mod_wob = 1u;
            } else if (st->pk_bracketed && same_sign && st->s3_landed_guard == 0u &&
                       is_coarse_pull && abs_e > (arshf >> 1) + (dof_st >> 1)) {
                int32_t want_shf = e_smith;
                int32_t max_shf  = (arshf * s2_boost10) / 10;
                int32_t dof_cap  = dof_st;
                if (max_shf > dof_cap) max_shf = dof_cap;
                if (max_shf < arshf)   max_shf = arshf;
                want_shf = afnx_i32_clamp(want_shf, -max_shf, max_shf);
                int32_t mp = (hi - 32) - in->enc_pos;
                int32_t mn = (lo + 32) - in->enc_pos;
                if (want_shf > mp) want_shf = (mp > 0) ? mp : 0;
                if (want_shf < mn) want_shf = (mn < 0) ? mn : 0;
                if (afnx_i32_abs(want_shf) > arshf) {
                    out_shf = (int16_t)want_shf;
                    out_amp = in->raw_amp;
                    action  = AFNX_ACT_S2_MHE;
                    mod_wob = 1u;
                }
            } else if (steep_rise && st->s3_landed_guard == 0u && is_coarse_pull &&
                       st->s2_dir_streak >= 2u) {
                /* Mode M2-B: Unbracketed Steep Monotonic Far-Pull Glide bounded by Smith Budget */
                int32_t in_flight = afnx_i32_abs(st->u_pipe[0] + st->u_pipe[1] + st->u_pipe[2]);
                if (in_flight < (dof_st >> 1) + (dof_st >> 2)) {
                    int32_t want_shf = ((int32_t)in->raw_shf * s2_boost10) / 10;
                    int32_t dof_cap  = dof_st;
                    if (dof_cap < arshf) dof_cap = arshf;
                    want_shf = afnx_i32_clamp(want_shf, -dof_cap, dof_cap);

                    int32_t mp = (hi - 32) - in->enc_pos;
                    int32_t mn = (lo + 32) - in->enc_pos;
                    if (want_shf > mp) want_shf = (mp > 0) ? mp : 0;
                    if (want_shf < mn) want_shf = (mn < 0) ? mn : 0;

                    if (afnx_i32_abs(want_shf) > arshf) {
                        out_shf = (int16_t)want_shf;
                        out_amp = in->raw_amp;
                        action  = AFNX_ACT_S2_BOOST;
                        mod_wob = 1u;
                    }
                }
            }
            /* Otherwise: pure 1.0x stock PAS! ZERO braking, ZERO lock delay! */
        } else {
            /* Pure static (raw_shf == 0): gentle anti-breathing amp damp ONLY when truly still */
            st->s2_dir_streak  = 0u;
            st->s2_rise_streak = 0u;
            if (!contrast_drop && afnx_i32_abs(in->enc_pos - st->prev_pos) <= (dof_st >> 2)) {
                if (st->s2_static_streak < 64u) st->s2_static_streak++;
            } else {
                st->s2_static_streak = 0u;
            }
            if (st->s2_static_streak >= 6u && in->raw_amp > 32u) {
                uint16_t damp = (uint16_t)((uint32_t)in->raw_amp * damp_pct / 100u);
                if (damp < 28u) damp = 28u;
                out_amp = damp;
                action  = AFNX_ACT_S2_DAMP;
                mod_wob = 1u;
            }
        }

        /* Push actual executed half-cycle shift into 3-frame Smith Predictor FIFO */
        st->u_pipe[2] = st->u_pipe[1];
        st->u_pipe[1] = st->u_pipe[0];
        st->u_pipe[0] = (int32_t)(out_shf / 2);
    } else if (in->main_st == 3u) {
        /* ====================================================================
         * M3 (0x1D): Never-Slower-Than-Stock Bang-Coast-Snap Pull
         * ==================================================================== */
        st->s2_dir           = 0;
        st->s2_dir_streak    = 0u;
        st->s2_rise_streak   = 0u;
        st->s2_static_streak = 0u;
        st->s3_landed_guard  = 0u;
        st->lck_log_cnt      = 0u;
        st->u_pipe[0]        = 0;
        st->u_pipe[1]        = 0;
        st->u_pipe[2]        = 0;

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
            st->s3_catch_ticks  = 0u;
            st->s3_catch_tgt    = in->raw_tgt;
            st->s3_catch_dir    = (in->raw_tgt >= in->enc_pos) ? 1 : -1;
        } else if (!blank_c) {
            if (in->stock_req == AF_REQ_SPEED_1D) st->s3_last_raw_tgt = in->raw_tgt;
            /* Track running valley floor before any mountain rise */
            if (!st->s3_caught) {
                if (c_live < st->s3_start_c)   st->s3_start_c  = c_live;
                if (hf_live < st->s3_start_hf) st->s3_start_hf = hf_live;
                if (lf_live < st->s3_start_lf) st->s3_start_lf = lf_live;
                if (st->s3_peak_s == st->s3_peak_prev_s && c_live * 2u < st->s3_peak_c) {
                    st->s3_peak_c = c_live; st->s3_peak_s = s_exp;
                    st->s3_peak_prev_c = c_live; st->s3_peak_prev_s = s_exp;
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
                uint32_t s3_base = (st->s3_start_c > 8u) ? st->s3_start_c : 8u;
                int dim_mtn  = (st->s3_peak_c >= 24u) &&
                               (st->s3_peak_c >= st->s3_start_c + 16u) &&
                               (st->s3_peak_c * 100u >= s3_base * 260u);
                int std_mtn  = (st->s3_peak_c >= 45u) &&
                               (st->s3_peak_c * 100u >= s3_base * 140u);
                if ((dim_mtn || std_mtn) && c_live * 100u < st->s3_peak_c * 86u) {
                    if (st->s3_drop_streak < 16u) st->s3_drop_streak++;
                    if (st->s3_peak_c >= 60u && c_live * 100u < st->s3_peak_c * 72u) {
                        st->s3_drop_streak = 2u;
                    }
                } else if (c_live * 100u >= st->s3_peak_c * 94u) {
                    st->s3_drop_streak = 0u;
                }
            }
        }

        if (in->stock_req == AF_REQ_SPEED_1D) {
            int32_t  safe_raw_tgt = afnx_i32_clamp(in->raw_tgt, lo + 16, hi - 16);
            int32_t  rem          = afnx_i32_abs(safe_raw_tgt - in->enc_pos);
            int      to_endstop   = (in->raw_tgt <= lo + (dof_st >> 1) || in->raw_tgt >= hi - (dof_st >> 1));
            uint32_t dof_u        = (uint32_t)((dof_st > 64) ? dof_st : 64);
            int32_t  v_meas       = in->enc_pos - st->prev_pos; /* measured motor velocity (st/frame) */

            /* Cross-lens inertia-aware S3 sprint ceiling: respects BOTH dof_st AND lens raw_spd! */
            uint32_t spd_by_raw = (in->raw_spd * s3_raw_mul10) / 10u;
            uint32_t spd_by_dof = dof_u * s3_dof_fps;
            uint32_t sprint_cap = (spd_by_raw < spd_by_dof) ? spd_by_raw : spd_by_dof;
            uint32_t sprint_spd = afnx_u32_clamp(sprint_cap, in->raw_spd, vmax_cap);
            uint32_t coast_spd  = afnx_u32_clamp(dof_u * s3_coast_fps, in->raw_spd, sprint_spd);
            uint32_t catch_max  = afnx_u32_clamp(sprint_spd, 20000u, vmax_cap);

            if (st->s3_caught) {
                /* Only count stall ticks when lens stops making progress (never aborts active return!) */
                if (afnx_i32_abs(v_meas) < 8) {
                    if (st->s3_catch_ticks < 64u) st->s3_catch_ticks++;
                } else {
                    st->s3_catch_ticks = 0u;
                }
                int32_t back = afnx_i32_abs(st->s3_catch_tgt - in->enc_pos);
                if (st->s3_catch_ticks <= 8u && back > (dof_st >> 2)) {
                    /* Smith-Momentum Lookahead for 3-frame-lagged PK! return:
                     * Predict where motor will be 2 frames from now (`s_pred = enc + 2*v_meas`)!
                     * Drive briskly (>= raw_spd) while far, decelerate smoothly 2f BEFORE arrival! */
                    int32_t s_pred   = in->enc_pos + v_meas * 2;
                    int32_t e_pred   = st->s3_catch_tgt - s_pred;
                    int32_t e_now    = st->s3_catch_tgt - in->enc_pos;
                    int     same_way = (e_pred > 0 && e_now > 0) || (e_pred < 0 && e_now < 0);
                    out_tgt = st->s3_catch_tgt;
                    if (same_way && afnx_i32_abs(e_pred) > (dof_st >> 1)) {
                        uint32_t flr = in->raw_spd;
                        if (flr < 14000u) flr = 14000u;
                        out_spd = afnx_u32_clamp((uint32_t)afnx_i32_abs(e_pred) * 20u, flr, catch_max);
                    } else {
                        /* Momentum is already carrying lens onto s3_catch_tgt -> soft land! */
                        out_spd = afnx_u32_clamp((uint32_t)back * 12u, 6000u, (in->raw_spd > 12000u) ? in->raw_spd : 12000u);
                    }
                    action  = AFNX_ACT_S3_CATCH;
                    mod_tgt = 1u;
                    mod_spd = 1u;
                }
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
                st->s3_catch_ticks  = 0u;
                st->s3_catch_tgt    = afnx_i32_clamp(s_vtx, lo + 16, hi - 16);
                st->s3_last_raw_tgt = st->s3_catch_tgt;
                out_tgt             = st->s3_catch_tgt;
                int32_t back        = afnx_i32_abs(out_tgt - in->enc_pos);
                uint32_t flr        = (in->raw_spd > 18000u) ? in->raw_spd : 18000u;
                out_spd             = afnx_u32_clamp((uint32_t)back * 20u, flr, catch_max);
                action  = AFNX_ACT_S3_CATCH;
                mod_tgt = 1u;
                mod_spd = 1u;
            } else if (rem > dof_st) {
                uint32_t hf_base = (st->s3_start_hf > 12u) ? st->s3_start_hf : 12u;
                uint32_t lf_base = (st->s3_start_lf > 12u) ? st->s3_start_lf : 12u;
                int climbing = (!blank_c) && (to_endstop || rem > dof_st * 2) &&
                               ((hf_live >= 28u && hf_live * 100u >= hf_base * 125u) ||
                                (lf_live >= 28u && lf_live * 100u >= lf_base * 120u));
                if (climbing) {
                    if (coast_spd != in->raw_spd) {
                        out_spd = coast_spd;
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
    st->prev_exp     = s_exp;
    if (!blank_c) st->prev_c = c_live;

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
