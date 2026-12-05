/* afnx_core.h — Single-Source-of-Truth Zero-FPU Arch-H AF-C Control Core (v11)
 *
 * Cooperative DFD-Kalman Velocity Predictor + Lag-Compensated Parabolic-ESC Controller
 *
 * Strict constraints:
 *   - 100% Zero-FPU (integer-only C11, NO float/double, NO libc, NO heap)
 *   - Compact stack (< 384 B worst-case, well below S5 1024 B RTOS limit)
 *   - Lens-agnostic: reads live dof_st (from 0x0661329A), vid_vmax, [lo, hi],
 *     and hardware DFD capability bit at runtime; works identically for native
 *     DFD lenses and 3rd-party No-DFD / inverted-encoder lenses.
 *   - Automatic DFD-blackout fallback: if hardware DFD stops updating for > 6 frames,
 *     seamlessly drops into pure optical Parabolic-ESC + Nyquist online peak-abort scan.
 */
#ifndef AFNX_CORE_H
#define AFNX_CORE_H

#include <stdint.h>

#define AFNX_CORE_VERSION     11u

/* User style presets */
#define AFNX_STYLE_STD        0  /* Balanced high-speed tracking (default) */
#define AFNX_STYLE_SPORT      1  /* Aggressive speed / rapid lock */
#define AFNX_STYLE_CINE       2  /* Cinematic damped rack speed (0.60x vid_vmax) */

/* Internal Arch-H states */
#define AFNX_ST_PROBE         0u /* 2..6f bidirectional micro-probe (DFD baseline + OLS gradient) */
#define AFNX_ST_JUMP          1u /* High-speed 0x1C ballistic hop */
#define AFNX_ST_SCAN          2u /* Nyquist-optimal 0x1D online peak-abort scan */
#define AFNX_ST_TRACK         3u /* Kalman + Parabolic-ESC predictive servo */
#define AFNX_ST_LOCK          4u /* Zero-hunt anti-breathing lock */

/* IPC command emitted via native 0x0661143E */
#define AFNX_CMD_PASSTHRU     0u /* Do not touch stock command */
#define AFNX_CMD_NONE         1u /* stock_req=0 (idle / hold) */
#define AFNX_CMD_ABS          2u /* stock_req=1 (0x1C high-speed absolute move) */
#define AFNX_CMD_SCAN         3u /* stock_req=2 (0x1D speed-controlled scan) */

/* Telemetry / HUD action codes */
#define AFNX_ACT_PASS         0u
#define AFNX_ACT_PROBE        1u
#define AFNX_ACT_JUMP         2u
#define AFNX_ACT_SCAN         3u
#define AFNX_ACT_TRACK_DFD    4u
#define AFNX_ACT_TRACK_ESC    5u
#define AFNX_ACT_LOCK         6u

#define AFNX_RING_SAMPLES     20u
#define AFNX_CDAF_HIST_LEN    8u

typedef struct {
    int32_t  pos;   /* exposure-integrated focus position (steps) */
    uint16_t hf;
    uint16_t lf;
} AfnxSample;

typedef struct {
    uint32_t frame;
    int32_t  pos;
} AfnxCdafPt;

typedef struct {
    uint32_t tick;
    int32_t  style;
    uint8_t  main_st;
    uint8_t  stock_req;
    uint8_t  has_dfd;
    uint8_t  dfd_valid;
    uint8_t  motor_busy;
    uint8_t  pad[3];
    int32_t  lo;
    int32_t  hi;
    int32_t  enc_pos;
    int32_t  exp_pos;
    int32_t  dfd_pos;
    int32_t  dof_st;      /* optical steps per 1.0 DoF (>= 40) */
    uint32_t vid_vmax;    /* video max motor speed (steps/sec) */
    uint16_t hf;
    uint16_t lf;
} AfnxTickIn;

typedef struct {
    uint8_t  cmd_kind;    /* AFNX_CMD_* */
    uint8_t  action;      /* AFNX_ACT_* */
    uint8_t  want_main_st;/* 2 (active) or 4 (locked) */
    uint8_t  dfd_live;    /* 1 if DFD fusion active, 0 if optical ESC fallback */
    int32_t  out_tgt;
    uint32_t out_spd;
} AfnxTickOut;

typedef struct {
    uint8_t    inited;
    uint8_t    st;
    uint8_t    jump_started;
    uint8_t    scan_reversed;
    uint8_t    dither_phase;
    uint8_t    calm_frames;
    uint8_t    esc_dir_streak;
    int8_t     esc_last_dir;
    uint8_t    dfd_track_cnt;
    uint8_t    frames_since_dfd;
    uint8_t    lock_settle;
    uint8_t    drop_mild_cnt;
    uint8_t    drop_cliff_cnt;
    uint8_t    rise_cnt;
    uint8_t    scan_drop_cnt;
    uint8_t    lck_log_cnt;

    uint32_t   frame_cnt;
    uint32_t   st_f;
    uint32_t   last_cmd_f;

    /* Kalman / Alpha-Beta state in Q8 (steps * 256) for sub-step accuracy */
    int32_t    p_hat_q8;
    int32_t    v_hat_q8;  /* steps/frame * 256 */
    int32_t    jump_tgt;

    /* Ring buffer of recent (exp_pos, hf, lf) */
    AfnxSample ring[AFNX_RING_SAMPLES];
    uint8_t    ring_head;
    uint8_t    ring_cnt;
    uint16_t   hf_pk;
    int32_t    p_pk;

    /* Nyquist scan state (No-DFD / DFD blackout) */
    int8_t     scan_dir;
    uint8_t    scan_pts_cnt;
    uint16_t   scan_start_hf;
    uint16_t   scan_start_lf;
    uint16_t   scan_pk_hf;
    int32_t    scan_pk_p;
    AfnxSample scan_pts[12];

    /* Pure optical measurement peak history for self-excitation-free No-DFD velocity */
    AfnxCdafPt cdaf_hist[AFNX_CDAF_HIST_LEN];
    uint8_t    cdaf_cnt;
    uint8_t    pad2[3];

    /* Lock anti-breathing baseline */
    uint16_t   lock_entry_hf;
    uint16_t   last_lock_hf_ref;
    uint16_t   hf_ref;
    uint16_t   lf_ref;
    uint16_t   lock_hfs[4];
    uint16_t   lock_lfs[4];
    uint8_t    scan_done;
    uint8_t    pad_lk[3];

    /* Read-only DFD freshness & 60Hz ISP lag/baseline tracker (used by platform shell) */
    int32_t    prev_raw_dfd;
    int32_t    prev_enc_pos;
    int32_t    prev_enc2_pos;
    int32_t    prev_exp_pos;
    int32_t    prev_exp2_pos;
    uint8_t    dfd_same_cnt;
    uint8_t    pad3[3];
} AfnxState;

/* ---- Integer helpers (100% Zero-FPU, Zero-libgcc: no __aeabi_ldivmod!) ---- */
static inline int32_t afnx_i32_abs(int32_t x) { return (x < 0) ? -x : x; }
static inline int64_t afnx_i64_abs(int64_t x) { return (x < 0) ? -x : x; }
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

/* Pure shift-subtract 64-bit signed division (no libgcc __aeabi_ldivmod needed!) */
static int64_t afnx_sdiv64(int64_t num, int64_t den) {
    if (den == 0) return 0;
    int neg = 0;
    uint64_t un, ud;
    if (num < 0) { neg ^= 1; un = (uint64_t)(-(num + 1)) + 1u; } else { un = (uint64_t)num; }
    if (den < 0) { neg ^= 1; ud = (uint64_t)(-(den + 1)) + 1u; } else { ud = (uint64_t)den; }
    if (un < ud) return 0;
    /* Fast path: fits in 32-bit hardware UDIV! */
    if ((un >> 32) == 0u && (ud >> 32) == 0u) {
        uint32_t q32 = (uint32_t)un / (uint32_t)ud;
        return neg ? -(int64_t)q32 : (int64_t)q32;
    }
    uint64_t q = 0u, r = 0u;
    int shift = 63 - __builtin_clzll(un);
    for (int i = shift; i >= 0; --i) {
        r = (r << 1) | ((un >> i) & 1u);
        if (r >= ud) {
            r -= ud;
            q |= (1ull << i);
        }
    }
    return neg ? -(int64_t)q : (int64_t)q;
}

static inline void afnx_core_reset(AfnxState *s) {
    uint8_t *p = (uint8_t *)s;
    for (uint32_t i = 0u; i < (uint32_t)sizeof(AfnxState); ++i) p[i] = 0u;
    s->frames_since_dfd = 99u;
}

static inline void afnx_ring_push(AfnxState *s, int32_t pos, uint16_t hf, uint16_t lf) {
    s->ring[s->ring_head].pos = pos;
    s->ring[s->ring_head].hf  = hf;
    s->ring[s->ring_head].lf  = lf;
    s->ring_head = (uint8_t)((s->ring_head + 1u) % AFNX_RING_SAMPLES);
    if (s->ring_cnt < AFNX_RING_SAMPLES) s->ring_cnt++;
}

/* idx_from_oldest: 0 = oldest in current ring (or last_n window), ring_cnt-1 = newest */
static inline const AfnxSample *afnx_ring_at(const AfnxState *s, uint32_t idx_from_oldest) {
    uint32_t start = (s->ring_head + AFNX_RING_SAMPLES - s->ring_cnt) % AFNX_RING_SAMPLES;
    return &s->ring[(start + idx_from_oldest) % AFNX_RING_SAMPLES];
}

static inline void afnx_enter_state(AfnxState *s, uint8_t new_st, int32_t pos) {
    s->st   = new_st;
    s->st_f = 0u;
    if (new_st == AFNX_ST_PROBE) {
        s->ring_head = 0u;
        s->ring_cnt  = 0u;
        s->hf_pk     = 0u;
        s->p_pk      = pos;
        s->p_hat_q8  = pos << 8;
        s->v_hat_q8  = 0;
    } else if (new_st == AFNX_ST_JUMP) {
        s->jump_started = 0u;
        s->ring_head    = 0u;
        s->ring_cnt     = 0u;
    } else if (new_st == AFNX_ST_SCAN) {
        uint16_t cur_hf = (s->ring_cnt > 0u) ? afnx_ring_at(s, (uint32_t)(s->ring_cnt - 1u))->hf : 0u;
        uint16_t cur_lf = (s->ring_cnt > 0u) ? afnx_ring_at(s, (uint32_t)(s->ring_cnt - 1u))->lf : 0u;
        s->scan_start_hf = cur_hf;
        s->scan_start_lf = cur_lf;
        s->scan_pk_hf    = cur_hf;
        s->scan_pk_p     = pos;
        s->scan_drop_cnt = 0u;
        s->scan_reversed = 0u;
        s->scan_pts_cnt  = 0u;
    } else if (new_st == AFNX_ST_TRACK) {
        s->dither_phase   = 0u;
        s->calm_frames    = 0u;
        s->dfd_track_cnt  = 0u;
        s->esc_dir_streak = 0u;
        s->esc_last_dir   = 0;
        s->ring_head      = 0u;
        s->ring_cnt       = 0u;
        s->cdaf_cnt       = 0u;
        s->hf_pk          = 0u;
        s->p_pk           = s->p_hat_q8 >> 8;
    } else if (new_st == AFNX_ST_LOCK) {
        s->lock_settle    = 0u;
        s->lock_entry_hf  = s->hf_pk;
        s->hf_ref         = 0u;
        s->lf_ref         = 0u;
        s->drop_mild_cnt  = 0u;
        s->drop_cliff_cnt = 0u;
        s->rise_cnt       = 0u;
        s->lck_log_cnt    = 0u;
    }
}

/* Zero-FPU Weighted Quadratic Peak Vertex (int64 Q6 Cramer's Rule + centroid fallback) */
static int32_t afnx_weighted_parabolic_vertex(
    const AfnxSample *pts, uint32_t n, int32_t dof_st, int32_t fallback
) {
    if (n == 0u || dof_st < 10) return fallback;
    uint32_t pk_i = 0u;
    uint16_t h_pk = pts[0].hf;
    for (uint32_t i = 1u; i < n; ++i) {
        if (pts[i].hf > h_pk) {
            h_pk = pts[i].hf;
            pk_i = i;
        }
    }
    int32_t p_pk = pts[pk_i].pos;

    /* Pass 1: find min HF among samples within +-1.0 DoF of p_pk */
    uint32_t near_cnt = 0u;
    uint16_t h_min = h_pk;
    for (uint32_t i = 0u; i < n; ++i) {
        if (afnx_i32_abs(pts[i].pos - p_pk) <= dof_st) {
            near_cnt++;
            if (pts[i].hf < h_min) h_min = pts[i].hf;
        }
    }
    if (near_cnt < 3u) return p_pk;

    int32_t h_span = (int32_t)h_pk - (int32_t)h_min;
    if (h_span < 1) h_span = 1;

    /* Pass 2: 3x3 normal equations in homogeneous Q6 normalized DoF (ALL s0..s4, sy0..sy2 scaled by 64!) */
    int64_t s0 = 0, s1 = 0, s2 = 0, s3 = 0, s4 = 0;
    int64_t sy0 = 0, sy1 = 0, sy2 = 0;
    int64_t c_num = 0, c_den = 0;

    for (uint32_t i = 0u; i < n; ++i) {
        int32_t dp = pts[i].pos - p_pk;
        if (afnx_i32_abs(dp) > dof_st) continue;
        int32_t x = (dp * 64) / dof_st; /* 64 * u, u in [-1, +1] */
        int32_t dh = (int32_t)pts[i].hf - (int32_t)h_min;
        if (dh < 0) dh = 0;
        int64_t w = 4 + (int64_t)((dh * 4) / h_span); /* [4, 8] -> 45x int64 headroom */
        int64_t x2 = ((int64_t)x * (int64_t)x) >> 6; /* 64 * u^2 */
        int64_t x3 = (x2 * (int64_t)x) >> 6;         /* 64 * u^3 */
        int64_t x4 = (x2 * x2) >> 6;                 /* 64 * u^4 */
        int64_t y  = (int64_t)pts[i].hf;

        s0  += w << 6;
        s1  += w * (int64_t)x;
        s2  += w * x2;
        s3  += w * x3;
        s4  += w * x4;
        sy0 += (w * y) << 6;
        sy1 += w * (int64_t)x * y;
        sy2 += w * x2 * y;

        int64_t w2 = (int64_t)dh * (int64_t)dh;
        c_num += (int64_t)dp * w2;
        c_den += w2;
    }

    int64_t m00 = s2 * s0 - s1 * s1;
    int64_t m01 = s3 * s0 - s1 * s2;
    int64_t m02 = s3 * s1 - s2 * s2;
    int64_t det = s4 * m00 - s3 * m01 + s2 * m02;

    if (afnx_i64_abs(det) > 256) {
        int64_t num_a = sy2 * m00 - s3 * (sy1 * s0 - s1 * sy0) + s2 * (sy1 * s1 - s2 * sy0);
        int64_t num_b = s4 * (sy1 * s0 - s1 * sy0) - sy2 * m01 + s2 * (s3 * sy0 - sy1 * s2);

        /* Because ALL s_k and sy_k share exact factor 64, a_dof = num_a/det and b_dof = num_b/det!
         * Concave peak check: a_dof < -0.02 * h_pk => opp signs & |num_a|*50 > h_pk*|det| */
        int concave = ((num_a < 0 && det > 0) || (num_a > 0 && det < 0)) &&
                      (afnx_i64_abs(num_a) * 50 > (int64_t)h_pk * afnx_i64_abs(det));
        if (concave && num_a != 0) {
            /* u* = -b_dof / (2 * a_dof) => x_star_q8 = 256 * u* = -(128 * num_b) / num_a */
            int64_t x_star_q8 = afnx_sdiv64(-(num_b * 128), num_a);
            if (afnx_i64_abs(x_star_q8) <= 166) { /* <= 0.65 DoF */
                return p_pk + (int32_t)(((int32_t)x_star_q8 * dof_st) / 256);
            }
        }
    }

    if (c_den > 0) {
        return p_pk + (int32_t)afnx_sdiv64(c_num, c_den);
    }
    return p_pk;
}

/* Zero-FPU Normalized Multi-Band OLS Slope (returns rel_slope_per_dof * 1024) */
static int32_t afnx_ols_slope_q10(const AfnxSample *pts, uint32_t n, int32_t dof_st) {
    if (n < 4u || dof_st < 10) return 0;
    int32_t p_min = pts[0].pos, p_max = pts[0].pos;
    int32_t sum_x = 0, sum_h = 0, sum_l = 0;
    for (uint32_t i = 0u; i < n; ++i) {
        if (pts[i].pos < p_min) p_min = pts[i].pos;
        if (pts[i].pos > p_max) p_max = pts[i].pos;
        sum_x += pts[i].pos;
        sum_h += (int32_t)pts[i].hf;
        sum_l += (int32_t)pts[i].lf;
    }
    /* Require >= 0.16 DoF baseline span */
    if ((p_max - p_min) * 100 < dof_st * 16) return 0;

    int32_t ni = (int32_t)n;
    int32_t xm = sum_x / ni;
    int32_t hm = sum_h / ni;
    int32_t lm = sum_l / ni;
    if (hm < 15) hm = 15;
    if (lm < 15) lm = 15;

    int32_t ys[AFNX_RING_SAMPLES];
    int32_t sum_y = 0;
    for (uint32_t i = 0u; i < n; ++i) {
        int32_t y = ((int32_t)pts[i].hf * 1024) / hm + ((int32_t)pts[i].lf * 512) / lm;
        ys[i] = y;
        sum_y += y;
    }
    int32_t ym = sum_y / ni;

    int64_t sxx = 0, sxy = 0;
    for (uint32_t i = 0u; i < n; ++i) {
        int64_t dx = (int64_t)(pts[i].pos - xm);
        int64_t dy = (int64_t)(ys[i] - ym);
        sxx += dx * dx;
        sxy += dx * dy;
    }
    if (sxx < 16) return 0;
    return (int32_t)afnx_sdiv64(sxy * (int64_t)dof_st, sxx);
}

static inline uint16_t afnx_median4_u16(const uint16_t a[4]) {
    uint16_t v[4] = { a[0], a[1], a[2], a[3] };
    for (int i = 0; i < 3; ++i) {
        for (int j = i + 1; j < 4; ++j) {
            if (v[j] < v[i]) { uint16_t t = v[i]; v[i] = v[j]; v[j] = t; }
        }
    }
    return (uint16_t)(((uint32_t)v[1] + (uint32_t)v[2]) >> 1);
}

static inline uint32_t afnx_eff_vmax(uint32_t vid_vmax, int32_t style) {
    uint32_t v = (vid_vmax < 12000u) ? 48000u : vid_vmax;
    if (style == AFNX_STYLE_CINE) {
        v = (v * 60u) / 100u;
        if (v < 16000u) v = 16000u;
    }
    return v;
}

static inline uint32_t afnx_nyquist_spd(int32_t dof_st, uint32_t eff_vmax, int32_t style) {
    uint32_t mul_q8 = (style == AFNX_STYLE_SPORT) ? 666u : 563u; /* 2.60 or 2.20 DoF/f */
    uint32_t nyq = (uint32_t)(((uint64_t)(uint32_t)dof_st * (uint64_t)mul_q8 * 60u) >> 8);
    return afnx_u32_clamp(nyq, 14000u, eff_vmax);
}

/* ============================================================================
 * Main 60Hz Arch-H Step Function
 * ============================================================================ */
static void afnx_core_step(AfnxState *s, const AfnxTickIn *in, AfnxTickOut *out) {
    int32_t dof = (in->dof_st < 40) ? 40 : in->dof_st;
    int32_t lo = in->lo;
    int32_t hi = in->hi;
    uint32_t vmax = afnx_eff_vmax(in->vid_vmax, in->style);
    int32_t enc = in->enc_pos;
    int32_t exp_p = in->exp_pos;
    uint16_t hf = in->hf;
    uint16_t lf = in->lf;

    if (!s->inited) {
        afnx_core_reset(s);
        s->inited = 1u;
        s->p_hat_q8 = enc << 8;
        s->p_pk = enc;
        s->last_cmd_f = 0u;
        afnx_enter_state(s, (in->main_st == 4u) ? AFNX_ST_LOCK : AFNX_ST_PROBE, enc);
    }

    s->frame_cnt++;
    s->st_f++;

    if (in->has_dfd && in->dfd_valid) {
        s->frames_since_dfd = 0u;
    } else if (s->frames_since_dfd < 99u) {
        s->frames_since_dfd++;
    }
    uint8_t dfd_live = (in->has_dfd && s->frames_since_dfd <= 6u) ? 1u : 0u;

    afnx_ring_push(s, exp_p, hf, lf);
    if (hf > s->hf_pk) {
        s->hf_pk = hf;
        s->p_pk  = exp_p;
    }

    int is_far_bokeh = (lf >= 150u) && ((uint32_t)hf * 100u < (uint32_t)lf * 58u) && (hf < 2200u);

    out->cmd_kind     = AFNX_CMD_NONE;
    out->action       = AFNX_ACT_PASS;
    out->want_main_st = (s->st == AFNX_ST_LOCK) ? 4u : 2u;
    out->dfd_live     = dfd_live;
    out->out_tgt      = enc;
    out->out_spd      = vmax;

    /* ---------------- STATE 4: LOCKED (zero-hunt M4) ---------------- */
    if (s->st == AFNX_ST_LOCK) {
        out->action = AFNX_ACT_LOCK;
        if (s->lock_settle < 4u) {
            /* Guard against target jump during the 4-frame lock settle window */
            if (s->lock_entry_hf >= 500u && (uint32_t)hf * 100u < (uint32_t)s->lock_entry_hf * 70u) {
                s->drop_cliff_cnt++;
                if (s->drop_cliff_cnt >= 2u) {
                    afnx_enter_state(s, AFNX_ST_PROBE, enc);
                    out->cmd_kind     = AFNX_CMD_ABS;
                    out->action       = AFNX_ACT_PROBE;
                    out->want_main_st = 2u;
                    out->out_tgt      = afnx_i32_clamp(enc + (dof * 28) / 100, lo, hi);
                    out->out_spd      = vmax;
                    return;
                }
            } else {
                s->drop_cliff_cnt = 0u;
            }
            if (!in->motor_busy) {
                s->lock_hfs[s->lock_settle] = hf;
                s->lock_lfs[s->lock_settle] = lf;
                s->lock_settle++;
                if (s->lock_settle == 4u) {
                    uint16_t mh = afnx_median4_u16(s->lock_hfs);
                    uint16_t ml = afnx_median4_u16(s->lock_lfs);
                    s->hf_ref = (mh < 20u) ? 20u : mh;
                    s->lf_ref = (ml < 20u) ? 20u : ml;
                }
            }
            return;
        }

        int32_t drop_h_pct = ((int32_t)s->hf_ref - (int32_t)hf) * 100 / (int32_t)s->hf_ref;
        int32_t drop_l_pct = ((int32_t)s->lf_ref - (int32_t)lf) * 100 / (int32_t)s->lf_ref;
        int32_t rise_h_pct = ((int32_t)hf - (int32_t)s->hf_ref) * 100 / (int32_t)s->hf_ref;

        /* 2f cliff wake (>=24% HF or >=28% LF) */
        if (drop_h_pct >= 24 || drop_l_pct >= 28) s->drop_cliff_cnt++;
        else s->drop_cliff_cnt = 0u;
        /* 3f monotonic mild defocus wake (>=11% HF) */
        if (drop_h_pct >= 11) s->drop_mild_cnt++;
        else s->drop_mild_cnt = 0u;
        /* 5f large positive scene shift (>=42% HF) */
        if (rise_h_pct >= 42) s->rise_cnt++;
        else s->rise_cnt = 0u;

        if (s->drop_cliff_cnt >= 2u || s->drop_mild_cnt >= 3u || s->rise_cnt >= 5u) {
            s->last_lock_hf_ref = s->hf_ref;
            s->scan_done        = 0u;
            afnx_enter_state(s, AFNX_ST_PROBE, enc);
            out->cmd_kind     = AFNX_CMD_ABS;
            out->action       = AFNX_ACT_PROBE;
            out->want_main_st = 2u;
            out->out_tgt      = afnx_i32_clamp(enc + (dof * 30) / 100, lo, hi);
            out->out_spd      = vmax;
        }
        return;
    }

    /* ---------------- STATE 0: ACQUIRE_PROBE (2..6 frames) ---------------- */
    if (s->st == AFNX_ST_PROBE) {
        out->action = AFNX_ACT_PROBE;
        if (in->has_dfd && in->dfd_valid) {
            int32_t est = afnx_i32_clamp(in->dfd_pos, lo, hi);
            s->p_hat_q8 = est << 8;
            s->v_hat_q8 = 0;
            if (afnx_i32_abs(est - enc) * 10 >= dof * 18) { /* >= 1.8 DoF -> ballistic hop */
                s->jump_tgt = est;
                afnx_enter_state(s, AFNX_ST_JUMP, enc);
                out->cmd_kind = AFNX_CMD_ABS;
                out->action   = AFNX_ACT_JUMP;
                out->out_tgt  = est;
                out->out_spd  = vmax;
                return;
            } else {
                afnx_enter_state(s, AFNX_ST_TRACK, enc);
                s->p_hat_q8   = est << 8;
                out->cmd_kind = AFNX_CMD_ABS;
                out->action   = AFNX_ACT_TRACK_DFD;
                out->out_tgt  = est;
                out->out_spd  = vmax;
                return;
            }
        }

        if (s->st_f == 1u) {
            out->cmd_kind = AFNX_CMD_ABS;
            out->out_tgt  = afnx_i32_clamp(enc + (dof * 32) / 100, lo, hi);
            return;
        }
        if (s->st_f == 3u) {
            out->cmd_kind = AFNX_CMD_ABS;
            out->out_tgt  = afnx_i32_clamp(enc - (dof * 32) / 100, lo, hi);
            return;
        }
        if (s->st_f == 5u) {
            out->cmd_kind = AFNX_CMD_ABS;
            out->out_tgt  = afnx_i32_clamp(enc + (dof * 16) / 100, lo, hi);
            return;
        }
        if (s->st_f >= 6u && (!in->has_dfd || s->st_f >= 8u)) {
            AfnxSample tmp[AFNX_RING_SAMPLES];
            uint32_t rn = s->ring_cnt;
            uint16_t p_hmin = 65535u, p_hmax = 0u;
            for (uint32_t i = 0u; i < rn; ++i) {
                tmp[i] = *afnx_ring_at(s, i);
                if (tmp[i].hf < p_hmin) p_hmin = tmp[i].hf;
                if (tmp[i].hf > p_hmax) p_hmax = tmp[i].hf;
            }
            int32_t slope_q10 = afnx_ols_slope_q10(tmp, rn, dof);
            int woke_blurred  = (s->last_lock_hf_ref >= 800u) &&
                                ((uint32_t)p_hmax * 100u < (uint32_t)s->last_lock_hf_ref * 72u);
            int flat_blur     = (p_hmax < 2000u) &&
                                ((uint32_t)(p_hmax - p_hmin) * 100u < (uint32_t)(p_hmax > 0u ? p_hmax : 1u) * 10u);

            if (is_far_bokeh || woke_blurred || flat_blur) {
                int8_t dir = (slope_q10 >= 0) ? 1 : -1;
                if (afnx_i32_abs(slope_q10) < 26) { /* < 0.025 -> scan toward farther limit */
                    dir = ((hi - enc) >= (enc - lo)) ? 1 : -1;
                }
                s->scan_dir = dir;
                afnx_enter_state(s, AFNX_ST_SCAN, enc);
                out->cmd_kind = AFNX_CMD_SCAN;
                out->action   = AFNX_ACT_SCAN;
                out->out_tgt  = (dir > 0) ? hi : lo;
                out->out_spd  = afnx_nyquist_spd(dof, vmax, in->style);
                return;
            } else {
                int32_t p_est;
                if (afnx_i32_abs(slope_q10) > 82) { /* > 0.08 */
                    int32_t sdir = (slope_q10 > 0) ? 1 : -1;
                    p_est = enc + sdir * ((dof * 85) / 100);
                } else {
                    p_est = afnx_weighted_parabolic_vertex(tmp, rn, dof, enc);
                }
                p_est = afnx_i32_clamp(p_est, lo, hi);
                afnx_enter_state(s, AFNX_ST_TRACK, enc);
                s->p_hat_q8   = p_est << 8;
                out->cmd_kind = AFNX_CMD_ABS;
                out->action   = AFNX_ACT_TRACK_ESC;
                out->out_tgt  = p_est;
                out->out_spd  = vmax;
                return;
            }
        }
        return;
    }

    /* ---------------- STATE 1: BALLISTIC_JUMP (high-speed 0x1C hop) ---------------- */
    if (s->st == AFNX_ST_JUMP) {
        out->action = AFNX_ACT_JUMP;
        if (in->motor_busy) s->jump_started = 1u;

        /* Mid-flight DFD refinement on long jumps */
        if (in->has_dfd && in->dfd_valid && s->st_f >= 3u) {
            int32_t d_err = afnx_i32_abs(in->dfd_pos - s->jump_tgt);
            if (d_err * 10 > dof * 12 && d_err * 10 < dof * 45) {
                s->jump_tgt   = afnx_i32_clamp((s->jump_tgt + in->dfd_pos) >> 1, lo, hi);
                out->cmd_kind = AFNX_CMD_ABS;
                out->out_tgt  = s->jump_tgt;
                out->out_spd  = vmax;
                return;
            }
        }
        if ((s->jump_started && !in->motor_busy) ||
            (s->st_f >= 3u && afnx_i32_abs(enc - s->jump_tgt) * 100 <= dof * 35) ||
            s->st_f >= 18u) {
            int32_t tgt_p = s->jump_tgt;
            afnx_enter_state(s, AFNX_ST_TRACK, enc);
            s->p_hat_q8   = tgt_p << 8;
            out->cmd_kind = AFNX_CMD_ABS;
            out->action   = dfd_live ? AFNX_ACT_TRACK_DFD : AFNX_ACT_TRACK_ESC;
            out->out_tgt  = afnx_i32_clamp(tgt_p + (dof * 18) / 100, lo, hi);
            out->out_spd  = vmax;
        }
        return;
    }

    /* ---------------- STATE 2: NYQUIST_SCAN (No-DFD online peak-abort) ---------------- */
    if (s->st == AFNX_ST_SCAN) {
        out->action = AFNX_ACT_SCAN;

        /* Mid-scan hardware DFD ballistic abort: if Venus Engine DFD locks during scan, jump immediately! */
        if (in->has_dfd && in->dfd_valid && s->st_f >= 2u) {
            int32_t est = afnx_i32_clamp(in->dfd_pos, lo, hi);
            s->p_hat_q8         = est << 8;
            s->v_hat_q8         = 0;
            s->scan_done        = 1u;
            s->last_lock_hf_ref = 0u;
            if (afnx_i32_abs(est - enc) * 10 >= dof * 15) {
                s->jump_tgt = est;
                afnx_enter_state(s, AFNX_ST_JUMP, enc);
                out->cmd_kind = AFNX_CMD_ABS;
                out->action   = AFNX_ACT_JUMP;
                out->out_tgt  = est;
                out->out_spd  = vmax;
            } else {
                afnx_enter_state(s, AFNX_ST_TRACK, enc);
                s->p_hat_q8   = est << 8;
                out->cmd_kind = AFNX_CMD_ABS;
                out->action   = AFNX_ACT_TRACK_DFD;
                out->out_tgt  = est;
                out->out_spd  = vmax;
            }
            return;
        }

        if (s->scan_pts_cnt < 12u) {
            s->scan_pts[s->scan_pts_cnt].pos = exp_p;
            s->scan_pts[s->scan_pts_cnt].hf  = hf;
            s->scan_pts[s->scan_pts_cnt].lf  = lf;
            s->scan_pts_cnt++;
        } else {
            for (uint32_t i = 0u; i < 11u; ++i) s->scan_pts[i] = s->scan_pts[i + 1u];
            s->scan_pts[11].pos = exp_p;
            s->scan_pts[11].hf  = hf;
            s->scan_pts[11].lf  = lf;
        }

        if (hf > s->scan_pk_hf) {
            s->scan_pk_hf    = hf;
            s->scan_pk_p     = exp_p;
            s->scan_drop_cnt = 0u;
        } else {
            uint32_t rise_thr = ((uint32_t)s->scan_start_hf * 112u) / 100u;
            uint32_t rise_add = (uint32_t)s->scan_start_hf + 120u;
            if (rise_add > rise_thr) rise_thr = rise_add;
            int rose_ok   = ((uint32_t)s->scan_pk_hf >= rise_thr) && (s->scan_pk_hf >= 450u);
            int tall_drop = ((uint32_t)s->scan_pk_hf * 100u >= (uint32_t)s->scan_start_hf * 104u) &&
                            (s->scan_pk_hf >= 800u) &&
                            ((uint32_t)hf * 100u <= (uint32_t)s->scan_pk_hf * 75u);
            if ((rose_ok && (uint32_t)hf * 100u <= (uint32_t)s->scan_pk_hf * 88u) || tall_drop) {
                s->scan_drop_cnt++;
            } else {
                s->scan_drop_cnt = 0u;
            }
        }

        if (s->scan_drop_cnt >= 2u) {
            int32_t p_star = afnx_weighted_parabolic_vertex(s->scan_pts, s->scan_pts_cnt, dof * 3, s->scan_pk_p);
            p_star = afnx_i32_clamp(p_star, lo, hi);
            s->p_hat_q8         = p_star << 8;
            s->v_hat_q8         = 0;
            s->jump_tgt         = p_star;
            s->scan_done        = 1u;
            s->last_lock_hf_ref = 0u;
            afnx_enter_state(s, AFNX_ST_JUMP, enc);
            out->cmd_kind = AFNX_CMD_ABS;
            out->action   = AFNX_ACT_JUMP;
            out->out_tgt  = p_star;
            out->out_spd  = vmax;
            return;
        }

        if (!s->scan_reversed && s->st_f >= 5u) {
            int near_end  = (s->scan_dir > 0 && enc >= hi - (dof >> 1)) ||
                            (s->scan_dir < 0 && enc <= lo + (dof >> 1));
            int wrong_way = ((uint32_t)s->scan_pk_hf * 100u <= (uint32_t)s->scan_start_hf * 106u) &&
                            ((uint32_t)hf * 100u < (uint32_t)s->scan_start_hf * 82u);
            int lf_wrong  = (s->scan_start_lf >= 200u) &&
                            ((uint32_t)s->scan_pk_hf * 100u <= (uint32_t)s->scan_start_hf * 106u) &&
                            ((uint32_t)lf * 100u <= (uint32_t)s->scan_start_lf * 92u);
            if (near_end || wrong_way || lf_wrong) {
                s->scan_dir      = (int8_t)(-s->scan_dir);
                s->scan_reversed = 1u;
                s->scan_start_hf = hf;
                s->scan_start_lf = lf;
                s->scan_pk_hf    = hf;
                s->scan_pk_p     = exp_p;
                s->scan_pts_cnt  = 0u;
                out->cmd_kind    = AFNX_CMD_SCAN;
                out->out_tgt     = (s->scan_dir > 0) ? hi : lo;
                out->out_spd     = afnx_nyquist_spd(dof, vmax, in->style);
                return;
            }
        }

        if (s->st_f >= 90u || (s->scan_reversed && !in->motor_busy && s->st_f >= 12u)) {
            int32_t p_star = afnx_weighted_parabolic_vertex(s->scan_pts, s->scan_pts_cnt, dof * 3, s->scan_pk_p);
            p_star = afnx_i32_clamp(p_star, lo, hi);
            s->p_hat_q8         = p_star << 8;
            s->v_hat_q8         = 0;
            s->jump_tgt         = p_star;
            s->scan_done        = 1u;
            s->last_lock_hf_ref = 0u;
            afnx_enter_state(s, AFNX_ST_JUMP, enc);
            out->cmd_kind = AFNX_CMD_ABS;
            out->action   = AFNX_ACT_JUMP;
            out->out_tgt  = p_star;
            out->out_spd  = vmax;
        }
        return;
    }

    /* ---------------- STATE 3: FINE_CONVERGE_AND_TRACK ---------------- */
    out->action = dfd_live ? AFNX_ACT_TRACK_DFD : AFNX_ACT_TRACK_ESC;

    /* Detect sudden target jump during tracking (e.g. med_pull f57) */
    if (s->ring_cnt >= 5u) {
        uint16_t pk5 = 0u;
        for (uint32_t k = 2u; k <= 5u; ++k) {
            uint16_t h_prev = afnx_ring_at(s, (uint32_t)(s->ring_cnt - k))->hf;
            if (h_prev > pk5) pk5 = h_prev;
        }
        if (pk5 >= 600u && (uint32_t)hf * 100u < (uint32_t)pk5 * 62u) {
            afnx_enter_state(s, AFNX_ST_PROBE, enc);
            out->cmd_kind = AFNX_CMD_ABS;
            out->action   = AFNX_ACT_PROBE;
            out->out_tgt  = afnx_i32_clamp(enc + (dof * 25) / 100, lo, hi);
            out->out_spd  = vmax;
            return;
        }
    }

    /* 1) DFD-fused Alpha-Beta velocity observer (when hardware DFD is valid) */
    int32_t v_lim_dfd = (dof * 51) ; /* 0.20 DoF/f in Q8 (~0.20*256 = 51.2) */
    int32_t v_lim_esc = (dof * 46) ; /* 0.18 DoF/f in Q8 */

    if (in->has_dfd && in->dfd_valid) {
        int32_t p_pred_m2_q8 = s->p_hat_q8 - 2 * s->v_hat_q8;
        int32_t innov_q8     = (in->dfd_pos << 8) - p_pred_m2_q8;
        int32_t abs_innov    = afnx_i32_abs(innov_q8) >> 8;

        /* Face-background safety veto: ignore >2.5 DoF outlier while optical HF is sharp! */
        int far_outlier = (abs_innov * 10 > dof * 25) &&
                          (s->hf_pk >= 500u && (uint32_t)hf * 100u >= (uint32_t)s->hf_pk * 78u);
        if (!far_outlier) {
            if (abs_innov * 10 > dof * 32 &&
                (uint32_t)hf * 100u < (uint32_t)(s->hf_pk > 0u ? s->hf_pk : 1u) * 75u) {
                int32_t tgt = afnx_i32_clamp(in->dfd_pos, lo, hi);
                s->jump_tgt = tgt;
                s->p_hat_q8 = tgt << 8;
                s->v_hat_q8 = 0;
                afnx_enter_state(s, AFNX_ST_JUMP, enc);
                out->cmd_kind = AFNX_CMD_ABS;
                out->action   = AFNX_ACT_JUMP;
                out->out_tgt  = tgt;
                out->out_spd  = vmax;
                return;
            }
            if (s->dfd_track_cnt < 250u) s->dfd_track_cnt++;
            int32_t alpha_q8 = (s->dfd_track_cnt >= 3u) ? 102 : 141; /* 0.40 or 0.55 */
            int32_t beta_q10 = (s->dfd_track_cnt >= 3u) ? 67  : 31;  /* 0.065 or 0.030 */
            s->p_hat_q8 = s->p_hat_q8 + s->v_hat_q8 + (int32_t)(((int64_t)innov_q8 * alpha_q8) >> 8);
            s->v_hat_q8 = afnx_i32_clamp(
                s->v_hat_q8 + (int32_t)(((int64_t)innov_q8 * beta_q10) >> 10),
                -v_lim_dfd, v_lim_dfd
            );
            if (abs_innov * 100 < dof * 25 && afnx_i32_abs(s->v_hat_q8) < (dof * 4)) {
                s->v_hat_q8 = (s->v_hat_q8 * 80) / 100;
            }
        }
    } else {
        s->p_hat_q8 += s->v_hat_q8;
    }

    /* 2) Optical CDAF Parabolic Anchor (runs on BOTH DFD and No-DFD — cancels SA & DFD bias!) */
    if (s->ring_cnt >= 6u && (s->st_f & 1u) == 0u) {
        uint32_t wn = (s->ring_cnt > 10u) ? 10u : (uint32_t)s->ring_cnt;
        AfnxSample win[10];
        int32_t p_min = 0, p_max = 0, p_at_max = 0;
        uint16_t h_max = 0u;
        for (uint32_t i = 0u; i < wn; ++i) {
            win[i] = *afnx_ring_at(s, (uint32_t)s->ring_cnt - wn + i);
            if (i == 0u || win[i].pos < p_min) p_min = win[i].pos;
            if (i == 0u || win[i].pos > p_max) p_max = win[i].pos;
            if (win[i].hf > h_max) { h_max = win[i].hf; p_at_max = win[i].pos; }
        }
        int32_t span = p_max - p_min;
        if (span * 100 >= dof * 22 && h_max >= 350u) {
            int32_t p_hat_now = s->p_hat_q8 >> 8;
            int32_t p_cdaf = afnx_weighted_parabolic_vertex(win, wn, dof, p_hat_now);
            int32_t margin = (dof * (dfd_live ? 6 : 12)) / 100;
            int is_interior = (p_at_max > p_min + margin) && (p_at_max < p_max - margin);

            if (is_interior) {
                int32_t err_c_q8 = (p_cdaf << 8) - (s->p_hat_q8 - ((s->v_hat_q8 * 3) >> 1));
                if ((afnx_i32_abs(err_c_q8) >> 8) * 10 <= dof * 12) {
                    int32_t w_c = dfd_live ? 45 : 65;
                    s->p_hat_q8 += (int32_t)afnx_sdiv64((int64_t)err_c_q8 * w_c, 100);
                }
                if (!dfd_live) {
                    /* Pure optical measurement velocity (ZERO self-excitation loop!) */
                    if (s->cdaf_cnt < AFNX_CDAF_HIST_LEN) {
                        s->cdaf_hist[s->cdaf_cnt].frame = s->frame_cnt;
                        s->cdaf_hist[s->cdaf_cnt].pos   = p_cdaf;
                        s->cdaf_cnt++;
                    } else {
                        for (uint32_t i = 0u; i < AFNX_CDAF_HIST_LEN - 1u; ++i) {
                            s->cdaf_hist[i] = s->cdaf_hist[i + 1u];
                        }
                        s->cdaf_hist[AFNX_CDAF_HIST_LEN - 1u].frame = s->frame_cnt;
                        s->cdaf_hist[AFNX_CDAF_HIST_LEN - 1u].pos   = p_cdaf;
                    }
                    int found_old = 0;
                    for (uint32_t i = 0u; i < s->cdaf_cnt; ++i) {
                        uint32_t dt = s->frame_cnt - s->cdaf_hist[i].frame;
                        if (dt >= 6u) {
                            int32_t v_meas_q8 = ((p_cdaf - s->cdaf_hist[i].pos) << 8) / (int32_t)dt;
                            s->v_hat_q8 = afnx_i32_clamp((s->v_hat_q8 + v_meas_q8) >> 1, -v_lim_esc, v_lim_esc);
                            found_old = 1;
                            break;
                        }
                    }
                    if (!found_old) s->v_hat_q8 = (s->v_hat_q8 * 75) / 100;
                    s->esc_dir_streak = 0u;
                }
            } else if (!dfd_live) {
                int32_t slope_q10 = afnx_ols_slope_q10(win, wn, dof);
                if (afnx_i32_abs(slope_q10) > 61) { /* > 0.06 */
                    int8_t sdir = (slope_q10 > 0) ? 1 : -1;
                    if (sdir == s->esc_last_dir) {
                        if (s->esc_dir_streak < 250u) s->esc_dir_streak++;
                    } else {
                        s->esc_last_dir   = sdir;
                        s->esc_dir_streak = 1u;
                    }
                    int32_t step_pct = (s->esc_dir_streak >= 2u) ? 40 : 25;
                    s->p_hat_q8 += (int32_t)sdir * (((dof * step_pct) << 8) / 100);
                    /* Gentle uphill velocity nudge: 0.70*v + 0.30*(sdir*0.045*dof) */
                    int32_t v_nudge_q8 = (int32_t)sdir * ((dof * 115) / 10); /* ~0.045*256 = 11.52 */
                    s->v_hat_q8 = afnx_i32_clamp(
                        (s->v_hat_q8 * 70 + v_nudge_q8 * 30) / 100,
                        -v_lim_esc, v_lim_esc
                    );
                    if (is_far_bokeh && s->esc_dir_streak >= 2u) {
                        s->scan_dir = sdir;
                        afnx_enter_state(s, AFNX_ST_SCAN, enc);
                        out->cmd_kind = AFNX_CMD_SCAN;
                        out->action   = AFNX_ACT_SCAN;
                        out->out_tgt  = (sdir > 0) ? hi : lo;
                        out->out_spd  = afnx_nyquist_spd(dof, vmax, in->style);
                        return;
                    }
                }
            }
        }
    }

    /* Clamp p_hat_q8 safely inside lens limits */
    s->p_hat_q8 = afnx_i32_clamp(s->p_hat_q8, lo << 8, hi << 8);

    /* 3) Stationary vs Moving Lock Decision */
    int32_t p_hat_st = s->p_hat_q8 >> 8;
    int32_t v_abs_q8 = afnx_i32_abs(s->v_hat_q8);
    int32_t v_thr_q8 = (dof * 56) / 10; /* 0.022 DoF/f * 256 = 5.63 */
    uint32_t min_tr_f = dfd_live ? 8u : 10u;
    uint8_t need_calm = dfd_live ? 5u : 6u;
    if (in->style == AFNX_STYLE_SPORT && need_calm > 4u) need_calm--;

    if (s->st_f >= min_tr_f &&
        v_abs_q8 < v_thr_q8 &&
        afnx_i32_abs(p_hat_st - enc) * 100 <= dof * 55 &&
        (uint32_t)hf * 100u >= (uint32_t)(s->hf_pk > 0u ? s->hf_pk : 1u) * 88u) {
        if (s->calm_frames < 250u) s->calm_frames++;
    } else {
        s->calm_frames = 0u;
    }

    if (s->calm_frames >= need_calm && s->ring_cnt >= 8u) {
        uint32_t wn = (s->ring_cnt > 10u) ? 10u : (uint32_t)s->ring_cnt;
        AfnxSample win[10];
        for (uint32_t i = 0u; i < wn; ++i) win[i] = *afnx_ring_at(s, (uint32_t)s->ring_cnt - wn + i);
        int32_t p_final = afnx_weighted_parabolic_vertex(win, wn, dof, p_hat_st);
        if (afnx_i32_abs(p_final - p_hat_st) * 100 > dof * 55) {
            p_final = (p_final + p_hat_st) >> 1;
        }
        p_final = afnx_i32_clamp(p_final, lo, hi);
        afnx_enter_state(s, AFNX_ST_LOCK, p_final);
        out->cmd_kind     = AFNX_CMD_ABS;
        out->action       = AFNX_ACT_LOCK;
        out->want_main_st = 4u;
        out->out_tgt      = p_final;
        out->out_spd      = vmax;
        return;
    }

    /* 4) 30Hz (every 2 frames) smooth lag-compensated 0x1C command + minimal micro-dither */
    if ((s->frame_cnt - s->last_cmd_f) >= 2u) {
        s->last_cmd_f   = s->frame_cnt;
        s->dither_phase = (uint8_t)(1u - s->dither_phase);
        int32_t amp_pct = dfd_live ? 16 : 24;
        int32_t dith    = (s->dither_phase ? amp_pct : -amp_pct) * dof / 100;
        /* Lag lead: 3.0f (DFD) or 2.5f (No-DFD) */
        int32_t lead_st = dfd_live ? ((s->v_hat_q8 * 3) >> 8) : ((s->v_hat_q8 * 5) >> 9);
        out->cmd_kind   = AFNX_CMD_ABS;
        out->out_tgt    = afnx_i32_clamp(p_hat_st + lead_st + dith, lo, hi);
        out->out_spd    = vmax;
    }
}

#endif /* AFNX_CORE_H */
