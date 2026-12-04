/* AF-C Next-Gen Controller Plugin v6: afcnxt.s5p (strict FAT32 8.3)
 *
 * Hardware-Native Lag-Aligned Dual-Channel VP-MHE + Cooperative Protocol-Native
 * AF-C Engine for Panasonic LUMIX DC-S5 (MC801 V2.90, ARMv7 Cortex-A7, Zero-FPU).
 *
 * Direct 1:1 Zero-FPU integer port of the `--hw-strict` verified `arch_g_reals5`
 * physics core into Panasonic's sole lens-staging choke point (0x06612DEE -> 0x0661143E):
 *
 *   1. Exact 1.5-Frame Sensor Exposure Alignment (Q10):
 *      s_exp(f) = (333*enc[0] + 512*enc[1] + 179*enc[2] + 512) >> 10
 *      Fixes the ~1.5f optical readout phase lag that caused v1..v5 S3 peak catches
 *      to land ~1,500-2,000 steps past the true focus summit and S2 to hunt.
 *   2. Center-Weighted 3x2 ROI Spatial Pooling (0x08B26450 zones[0..5]):
 *      Separates HF (+0x22) and LF (+0xB6), pools center core [1,4] at 65% (85% when
 *      corner sub-windows [0,2,3,5] > 1.45x core -> blocks busy background hijacking!)
 *      while cutting +/-5.5% wobble contrast jitter ~2.1x. Computes AE/flicker-invariant
 *      sharpness ratio R_q10 = (HF * 1024) / (LF + 140).
 *   3. Zero-FPU Lag-Aligned Dual-Channel VP-MHE (8-frame ring, Q10):
 *      Analytically projects out (A_hf, A_lf, A_rat) over (s_exp, HF, LF, R) to estimate
 *      true optical summit `s_hat` and subject velocity `v_hat` (st/frame) at t_exp,
 *      predicting lead target `s_lead = s_hat + 2*v_hat`.
 *   4. Protocol-Safe S2 Predictive Glide (0x1E preserved + post-call restore):
 *      - Unidirectional approach: full turbo glide + VP-MHE soft-landing taper as lens
 *        approaches `s_lead` (eliminates overshoot while keeping snappy response!).
 *      - Bracketed peak (rev_count >= 1): VP-MHE precision steer / deadbeat anti-hunt.
 *      - Static lock hold: anti-breathing amp damp (floor >= 24 keeps HW DFD alive) +
 *        AE-jump-immune wake-up via ratio R_q10.
 *   5. S3 Adaptive-Braking LF-Early-Warning Sprint + Lag-Aligned Parabolic Peak Catch (0x1D):
 *      - Full unlocked motor sprint (68k/86k) in deep blur.
 *      - Smooth LF-skirt early-warning braking when climbing into a new focus mountain.
 *      - 3-point parabolic vertex interpolation in exact `s_exp` space on confirmed
 *        post-peak drop -> snaps cleanly onto the true optical summit!
 *   6. Extended Non-Idle Telemetry Ring ("AFNT" v6):
 *      Records enc_pos, s_exp, s_hat, v_hat, hf, lf, action for live USB DevLink analysis.
 */
#include <stddef.h>
#include "s5_plugin_abi.h"
#include "common/s5_common.h"

#define FOURCC_AFNX               0x584E4641u /* "AFNX" */
#define AFNX_RING_MAGIC           0x544E4641u /* "AFNT" */
#define VA_POWER_OFF_DRAM_SLEEP   0x0644F9BEu

/* Verified MC801 V2.90 03_program.bin hook site & stock opcode fingerprint */
#define VA_AF_STAGE_BL            0x06612DEEu /* sole caller of 0x0661143E */
#define AF_STAGE_BL_STOCK         0xFB26F7FEu /* Thumb-2: bl #0x0661143E */

/* Verified MC801 V2.90 AF / DFD / L-mount RAM base addresses */
#define VA_AF_MAIN_SM             0x08A94940u /* +0x00 u8 main_st (0..15) */
#define VA_AF_CTX                 0x08B25CACu /* +0x0C spd, +0x10 vmax, +0x20/24 lim, +0x54B req, +0x564 tgt, +0x6DE flags */
#define VA_AF_49ZONE              0x08B26450u /* Dynamic active AF sub-windows z=0..N-1, stride 0x248 */
#define AF_ZONE_STRIDE            0x248u
#define VA_AF_WOBBLE_MODE         0x08B30D20u /* +0x07 u8 active_win_count */
#define VA_AF_WOBBLE              0x08B30E10u /* +0x00 u16 amp, +0x04 i16 shift, +0x0A u16 sync, +0x10 u8 dir */
#define VA_AF_BUS                 0x090C5D30u /* +0x364 afc_cont, +0x400 lmode, +0x49C inhibit, +0x4B0 enc_pos, +0x5B0 mode5b0, +0x614 af_mode */
#define VA_REC_MODE               0x090C9408u /* +0x67 r0_mode, +0x162 rec_type */
#define VA_LV_DISP_MODE           0x08AA0CA7u /* u8: 2 = playback / auto-review */

/* req_type values consumed by real 0x0661143E */
#define AF_REQ_HOLD               0u
#define AF_REQ_ABS_1C             1u
#define AF_REQ_SPEED_1D           2u
#define AF_REQ_WOBBLE_1E          4u
#define AF_REQ_STOP_22            6u

/* Operating modes (UI enum) */
#define AFNX_MODE_VID_ONLY        0 /* Video AF-C only (default) */
#define AFNX_MODE_ALL_AFC         1 /* Video + Stills AF-C */
#define AFNX_MODE_TELEMETRY       2 /* Dry-run telemetry only (never modifies motor) */

/* Tracking style presets (UI enum) */
#define AFNX_STYLE_STD            0 /* Standard: S2 2.6x / S3 68k st/s */
#define AFNX_STYLE_SPORT          1 /* Sport:    S2 3.4x / S3 86k st/s */
#define AFNX_STYLE_CINE           2 /* Cinema:   S2 1.7x / S3 40k st/s */

/* Observable controller actions */
#define AFNX_ACT_PASS             0u /* Pure stock pass-through */
#define AFNX_ACT_LOCK             1u /* Stock locked (main_st=4, pass-through) */
#define AFNX_ACT_S2_DAMP          2u /* S2 static anti-breathing amp damp */
#define AFNX_ACT_S2_BOOST         3u /* S2 directional turbo glide */
#define AFNX_ACT_S3_BOOST         4u /* S3 unlocked speed pull */
#define AFNX_ACT_S3_CATCH         5u /* S3 lag-aligned parabolic peak catch */
#define AFNX_ACT_S2_BRAKE         6u /* S2 deadbeat/post-peak brake */
#define AFNX_ACT_S2_MHE           7u /* S2 VP-MHE predictive soft-land/track */
#define AFNX_ACT_S3_BRAKE         8u /* S3 LF-early-warning adaptive brake */

#define AFNX_RING_LEN             128u
#define AFNX_MHE_WIN              8u

typedef int  (*af_stage_fn)(uint32_t r0_rec_mode);
typedef void (*power_off_fn)(void);

/* 48-byte telemetry record readable live over DevLink MEM_READ ("AFNT" v6) */
typedef struct {
    uint32_t tick;
    int32_t  enc_pos;
    int32_t  s_exp;
    int32_t  tgt_pos;
    int32_t  s_hat;
    int16_t  v_hat;
    uint16_t hf_live;
    uint16_t lf_live;
    uint16_t raw_amp;
    uint16_t out_amp;
    int16_t  raw_shf;
    int16_t  out_shf;
    uint16_t raw_spd_k10;      /* raw_spd / 10 (fits u16 up to 655k st/s) */
    uint16_t out_spd_k10;      /* out_spd / 10 */
    uint8_t  main_st;
    uint8_t  action;
    uint8_t  stock_req;
    uint8_t  flags;            /* bit0=did_ovr, bit1=dry_run, bit2=mhe_conf, bit3=bg_guard */
    uint32_t r_q10;
} AfnxTraceRec;

typedef struct {
    uint32_t     magic;        /* AFNX_RING_MAGIC ("AFNT") */
    uint32_t     version;      /* 6 */
    uint32_t     write_idx;    /* monotonic logged frame counter */
    uint32_t     capacity;     /* AFNX_RING_LEN */
    AfnxTraceRec recs[AFNX_RING_LEN];
} AfnxTraceRing;

/* Compact Zero-FPU Lag-Aligned VP-MHE + S2/S3 State (.bss) */
typedef struct {
    uint8_t  inited;
    uint8_t  prev_main_st;
    uint8_t  enc_n;
    uint8_t  h_n;

    int8_t   s2_dir;           /* -1, 0, +1 */
    uint8_t  s2_dir_streak;
    uint8_t  s2_static_streak;
    uint8_t  s2_rev_count;     /* 0=turbo, 1=bracketed settle, >=2=deadbeat damp */
    uint8_t  s2_drop_streak;
    uint8_t  s3_drop_streak;
    uint8_t  s3_caught;
    uint8_t  lck_log_cnt;
    uint8_t  mhe_conf;         /* 1 when VP-MHE has valid peak & motion span */
    uint8_t  s3_have_next;
    uint8_t  pad0[2];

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

    /* Contrast & AE-invariant ratio anchors */
    uint32_t c_ema;
    uint32_t hf_ema;
    uint32_t lf_ema;
    uint32_t r_ema;
    uint32_t s2_run_peak;
    uint32_t s2_run_peak_r;
    int32_t  s2_run_peak_s;

    /* S3 lag-aligned 3-point parabolic peak hunter */
    uint32_t s2_last_rev_tick;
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

/* ============================================================================
 * Relocatable Plugin State (.bss)
 * ============================================================================ */
static const S5CoreApi *s_api         = 0;
static S5HookId         s_hk_stage    = S5_HOOK_INVALID_ID;
static af_stage_fn      s_next_stage  = 0;
static S5HookId         s_hk_pwr      = S5_HOOK_INVALID_ID;
static power_off_fn     s_next_pwr    = 0;
static S5UiHandle       s_hud_handle  = S5_UI_INVALID_HANDLE;

static uint8_t          s_deinited    = 0u;
static uint8_t          s_hooked      = 0u;

/* User settings (persisted in Luminol A/B KV) */
static int32_t          s_enable      = 1;
static int32_t          s_mode        = AFNX_MODE_VID_ONLY;
static int32_t          s_style       = AFNX_STYLE_STD;
static int32_t          s_show_hud    = 1;

/* Controller state & live telemetry */
static AfnxState        s_st;
static AfnxTraceRing    s_ring;

static uint32_t         s_total_ticks = 0u;
static uint32_t         s_ctrl_ticks  = 0u;
static uint32_t         s_ovr_ticks   = 0u;
static uint32_t         s_s2_boosts   = 0u;
static uint32_t         s_s2_mhe_hits = 0u;
static uint32_t         s_s2_brakes   = 0u;
static uint32_t         s_s2_damps    = 0u;
static uint32_t         s_s3_boosts   = 0u;
static uint32_t         s_s3_brakes   = 0u;
static uint32_t         s_s3_catches  = 0u;

static uint8_t          s_last_act    = AFNX_ACT_PASS;
static uint8_t          s_last_mst    = 0u;
static uint8_t          s_last_req    = 0u;
static uint8_t          s_last_nwin   = 0u;
static int32_t          s_last_enc    = 0;
static int32_t          s_last_tgt    = 0;
static int32_t          s_last_vhat   = 0;
static uint32_t         s_last_spd    = 0u;
static uint32_t         s_last_c      = 0u;
static uint16_t         s_last_amp    = 0u;
static int16_t          s_last_shf    = 0;

/* ============================================================================
 * Pure Integer Math & MMIO Helpers (Zero-FPU, Stack-Safe)
 * ============================================================================ */
static inline uint8_t afnx_rd8(uint32_t addr) {
    return *(volatile const uint8_t *)(uintptr_t)addr;
}

static inline int32_t i32_abs(int32_t x) {
    return (x < 0) ? -x : x;
}

static inline int32_t i32_clamp(int32_t x, int32_t lo, int32_t hi) {
    if (x < lo) return lo;
    if (x > hi) return hi;
    return x;
}

static inline uint32_t u32_clamp(uint32_t x, uint32_t lo, uint32_t hi) {
    if (x < lo) return lo;
    if (x > hi) return hi;
    return x;
}

static void afnx_reset_state(void) {
    uint8_t *p = (uint8_t *)&s_st;
    for (uint32_t i = 0u; i < (uint32_t)sizeof(s_st); i++) p[i] = 0u;
}

/*
 * Center-Weighted Spatial Pooling of REAL DC-S5 0x08B26450 3x2 ROI sub-windows (z=0..5):
 *   [0] [1*] [2]
 *   [3] [4*] [5]
 *   - Hardware-verified on live DC-S5: +0x22 (HF) & +0xB6 (LF) are already ISP-cored
 *     and span ~20..5000 across dim indoor to bright outdoor scenes.
 *   - Core [1,4] carries 65% weight (85% when corners > 1.45x core -> anti-BG hijack!).
 */
static void afnx_read_roi_hf_lf(uint32_t *out_hf, uint32_t *out_lf,
                                uint8_t *out_nwin, uint8_t *out_bg_guard) {
    uint32_t h[6], l[6];
    uint8_t used = 0u;
    for (uint8_t z = 0u; z < 6u; z++) {
        uint32_t zb = VA_AF_49ZONE + (uint32_t)z * AF_ZONE_STRIDE;
        uint32_t bh = (uint32_t)s5_mmio_rd16(zb + 0x22u);
        uint32_t bl = (uint32_t)s5_mmio_rd16(zb + 0xB6u);
        h[z] = bh;
        l[z] = bl;
        if (bh > 0u || bl > 0u) used++;
    }
    if (out_nwin) *out_nwin = used;
    if (out_bg_guard) *out_bg_guard = 0u;

    if (used == 0u) {
        *out_hf = 0u;
        *out_lf = 0u;
        return;
    }

    uint32_t ctr_h = (h[1] + h[4]) >> 1;
    uint32_t ctr_l = (l[1] + l[4]) >> 1;
    uint32_t crn_h = (h[0] + h[2] + h[3] + h[5]) >> 2;
    uint32_t crn_l = (l[0] + l[2] + l[3] + l[5]) >> 2;

    /* Scale-invariant BG corner guard (+35 HF units works from HF=40 indoors to HF=4000!) */
    int bg_hot = (crn_h * 100u > ctr_h * 145u + 3500u);
    uint32_t w_ctr = bg_hot ? 85u : 65u;
    uint32_t w_crn = 100u - w_ctr;
    if (out_bg_guard && bg_hot) *out_bg_guard = 1u;

    uint32_t hf_p = (w_ctr * ctr_h + w_crn * crn_h) / 100u;
    uint32_t lf_p = (w_ctr * ctr_l + w_crn * crn_l) / 100u;
    *out_hf = (hf_p > 65535u) ? 65535u : hf_p;
    *out_lf = (lf_p > 65535u) ? 65535u : lf_p;
}

/* ============================================================================
 * Zero-FPU Lag-Aligned Dual-Channel VP-MHE Solver (Q10 Integer Lorentzian)
 * ============================================================================ */
static uint32_t basis_hf_q10(int32_t err_st, int32_t dof_st) {
    int32_t ae = i32_abs(err_st);
    int32_t d = (dof_st > 32) ? dof_st : 32;
    if (ae > d * 14) return 4u;
    /* u_q8 = (ae * 301) / d  (~1.176 * err/dof in Q8) */
    uint32_t u = ((uint32_t)ae * 301u) / (uint32_t)d;
    uint32_t u2 = (u * u) >> 8;
    return (1024u * 256u) / (256u + u2);
}

static uint32_t basis_lf_q10(int32_t err_st, int32_t dof_st) {
    int32_t ae = i32_abs(err_st);
    int32_t d = (dof_st > 32) ? dof_st : 32;
    if (ae > d * 28) return 8u;
    /* u_q8 = (ae * 94) / d  (~0.365 * err/dof in Q8) */
    uint32_t u = ((uint32_t)ae * 94u) / (uint32_t)d;
    uint32_t u2 = (u * u) >> 8;
    return (1024u * 256u) / (256u + u2);
}

static uint32_t eval_vpmhe_q10(const AfnxState *st, int32_t s_now, int32_t v_spf,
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
        uint32_t bh = basis_hf_q10(err, dof_st);
        uint32_t bl = basis_lf_q10(err, dof_st);
        /* Scale-invariant AE-proof ratio basis in Q10 */
        uint32_t br = (bh * 1024u) / (bl + 96u);
        ph[k] = bh;
        pl[k] = bl;
        pr[k] = br;

        /* Hardware +0x22/+0xB6 are ALREADY ISP-cored (no bogus -180/-240 subtraction!) */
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

    /* Peak-normalized residuals -> 100% scale-invariant from HF=30 (dim) to HF=5000 (bright)! */
    uint32_t cost = 0u;
    for (uint8_t k = 0u; k < n; k++) {
        int32_t rh = (int32_t)st->h_hf[k]  - (int32_t)((a_hf * ph[k]) >> 10);
        int32_t rl = (int32_t)st->h_lf[k]  - (int32_t)((a_lf * pl[k]) >> 10);
        int32_t rr = (int32_t)st->h_rat[k] - (int32_t)((a_rat * pr[k]) >> 10);

        uint32_t arh = ((uint32_t)i32_abs(rh) * 64u) / norm_h;
        uint32_t arl = ((uint32_t)i32_abs(rl) * 64u) / norm_l;
        uint32_t arr = ((uint32_t)i32_abs(rr) * 64u) / norm_r;
        if (arh > 64u) arh = 64u;
        if (arl > 64u) arl = 64u;
        if (arr > 64u) arr = 64u;

        cost += (arh * arh) + ((arl * arl * 3u) >> 2) + ((arr * arr) >> 1);
    }

    /* Gentle kinematic prior in DoF units (capped so real peaks always beat a stale prior!) */
    int32_t d = (dof_st > 32) ? dof_st : 32;
    uint32_t ds = (uint32_t)i32_abs(s_now - s_prior) * 16u / (uint32_t)d;
    uint32_t dv = (uint32_t)i32_abs(v_spf - v_prior) * 16u / (uint32_t)d;
    if (ds > 24u) ds = 24u;
    if (dv > 48u) dv = 48u;
    cost += ((ds * ds) >> 3) + ((dv * dv * 3u) >> 1);
    return cost;
}

static void solve_vpmhe_step(AfnxState *st, int32_t s_exp, int32_t lo, int32_t hi,
                             int32_t dof_st, int32_t vmax_spf) {
    if (st->h_n < 4u) {
        st->mhe_conf = 0u;
        return;
    }

    /* Never let s_hat decouple > 3 DoF away from the actual exposure trajectory! */
    if (i32_abs(st->s_hat - s_exp) > dof_st * 3) {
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

    /* Works across ALL real DC-S5 indoor/outdoor light levels (peak_hf >= 24, span >= 0.35 DoF) */
    int32_t span = s_max - s_min;
    if (span < ((dof_st * 7) / 20) || peak_hf < 24u) {
        st->mhe_conf = 0u;
        st->v_hat = (st->v_hat * 7) / 8;
        return;
    }

    uint32_t norm_h = peak_hf + 16u;
    uint32_t norm_l = peak_lf + 16u;
    uint32_t norm_r = peak_r  + 64u;

    int32_t v_prior = (st->v_hat * 7) / 8;
    int32_t s_prior = i32_clamp(st->s_hat + v_prior, lo, hi);

    int32_t best_s = s_prior;
    int32_t best_v = v_prior;
    uint32_t best_cost = eval_vpmhe_q10(st, best_s, best_v, s_prior, v_prior, dof_st, norm_h, norm_l, norm_r);

    static const int8_t ds_q2[5] = { -5, -2, 0, 2, 5 };
    int32_t v_step = (dof_st >> 1);
    int32_t avp = i32_abs(v_prior);
    if ((avp * 3) / 4 > v_step) v_step = (avp * 3) / 4;
    if (v_step > (vmax_spf >> 1)) v_step = (vmax_spf >> 1);
    if (v_step < 40) v_step = 40;

    for (int i = 0; i < 5; i++) {
        int32_t sc = i32_clamp(s_prior + ((int32_t)ds_q2[i] * dof_st) / 2, lo, hi);
        for (int j = -1; j <= 1; j++) {
            int32_t vc = i32_clamp(v_prior + j * v_step, -vmax_spf, vmax_spf);
            uint32_t cost = eval_vpmhe_q10(st, sc, vc, s_prior, v_prior, dof_st, norm_h, norm_l, norm_r);
            if (cost < best_cost) { best_cost = cost; best_s = sc; best_v = vc; }
        }
    }

    {
        uint32_t c0 = eval_vpmhe_q10(st, s_exp, 0, s_prior, v_prior, dof_st, norm_h, norm_l, norm_r);
        if (c0 < best_cost) { best_cost = c0; best_s = s_exp; best_v = 0; }
        if (best_k > 0u) {
            int32_t sb = st->h_s[best_k];
            uint32_t cb = eval_vpmhe_q10(st, sb, 0, s_prior, v_prior, dof_st, norm_h, norm_l, norm_r);
            if (cb < best_cost) { best_cost = cb; best_s = sb; best_v = 0; }
        }
    }

    int32_t ref_s = (dof_st / 4) > 16 ? (dof_st / 4) : 16;
    int32_t ref_v = (v_step / 3) > 12 ? (v_step / 3) : 12;
    int32_t cs = best_s, cv = best_v;
    for (int ds = -1; ds <= 1; ds++) {
        for (int dv = -1; dv <= 1; dv++) {
            if (ds == 0 && dv == 0) continue;
            int32_t sc = i32_clamp(cs + ds * ref_s, lo, hi);
            int32_t vc = i32_clamp(cv + dv * ref_v, -vmax_spf, vmax_spf);
            uint32_t cost = eval_vpmhe_q10(st, sc, vc, s_prior, v_prior, dof_st, norm_h, norm_l, norm_r);
            if (cost < best_cost) { best_cost = cost; best_s = sc; best_v = vc; }
        }
    }

    int32_t max_jump = dof_st * 3;
    int32_t ds_upd = i32_clamp(best_s - s_prior, -max_jump, max_jump);
    st->s_hat = i32_clamp(s_prior + (ds_upd * 7) / 10, lo, hi);

    int32_t dv_cap = (i32_abs(best_v) > (dof_st >> 2)) ? ((dof_st * 4) / 5) : (dof_st / 2);
    int32_t dv_upd = i32_clamp(best_v - st->v_hat, -dv_cap, dv_cap);
    st->v_hat = i32_clamp(st->v_hat + (dv_upd / 3), -vmax_spf, vmax_spf);
    st->mhe_conf = 1u;
}

/* Pure 32-bit hardware-SDIV 3-point parabolic vertex in lag-aligned s_exp space (zero libgcc!) */
static int32_t parabolic_vertex_i32(int32_t x1, uint32_t y1,
                                    int32_t x0, uint32_t y0,
                                    int32_t x2, uint32_t y2) {
    /* Scale deltas down to keep all 32-bit products strictly within +/-1.0e9 (zero overflow!) */
    int32_t d1 = (x1 - x0) / 16;
    int32_t d2 = (x2 - x0) / 16;
    if (d1 == 0 || d2 == 0 || d1 == d2) return x0;
    if (d1 > 512) d1 = 512; else if (d1 < -512) d1 = -512;
    if (d2 > 512) d2 = 512; else if (d2 < -512) d2 = -512;

    int32_t dy1 = ((int32_t)y1 - (int32_t)y0) / 16;
    int32_t dy2 = ((int32_t)y2 - (int32_t)y0) / 16;
    if (dy1 > 1024) dy1 = 1024; else if (dy1 < -1024) dy1 = -1024;
    if (dy2 > 1024) dy2 = 1024; else if (dy2 < -1024) dy2 = -1024;

    /* Vertex offset dx = 0.5 * (d1^2*dy2 - d2^2*dy1) / (d1*dy2 - d2*dy1) in 16-step units */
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
 * Hook Handler @ 0x06612DEE (BL 0x0661143E)
 * ============================================================================ */
static int afcnxt_stage_hook(uint32_t r0_rec_mode) {
    s_total_ticks++;

    if (s_deinited || !s_enable) {
        s_last_act = AFNX_ACT_PASS;
        return s_next_stage ? s_next_stage(r0_rec_mode) : 0;
    }

    if ((s_api && s_api->ui_is_open && s_api->ui_is_open()) ||
        afnx_rd8(VA_LV_DISP_MODE) == 2u) {
        afnx_reset_state();
        s_last_act = AFNX_ACT_PASS;
        return s_next_stage ? s_next_stage(r0_rec_mode) : 0;
    }

    /* Hardware readiness & strict AF-S / MF isolation gates */
    uint32_t inhibit = s5_mmio_rd32(VA_AF_BUS + 0x49Cu);
    uint8_t  lmode   = afnx_rd8(VA_AF_BUS + 0x400u);
    uint16_t flg6de  = s5_mmio_rd16(VA_AF_CTX + 0x6DEu);
    uint8_t  main_st = afnx_rd8(VA_AF_MAIN_SM);

    if (inhibit != 0u || lmode < 5u || lmode > 8u || (flg6de & 0x0010u) != 0u ||
        main_st == 0u || main_st > 4u) {
        afnx_reset_state();
        s_last_act = AFNX_ACT_PASS;
        s_last_mst = main_st;
        return s_next_stage ? s_next_stage(r0_rec_mode) : 0;
    }

    /* Mode filter: Video AF-C only vs Video+Stills AF-C vs Dry-Run Telemetry */
    uint32_t mode5b0  = s5_mmio_rd32(VA_AF_BUS + 0x5B0u);
    uint32_t afc_cont = s5_mmio_rd32(VA_AF_BUS + 0x364u);
    uint32_t af_m614  = s5_mmio_rd32(VA_AF_BUS + 0x614u);
    uint8_t  rec162   = afnx_rd8(VA_REC_MODE + 0x162u);

    int is_vid_afc = (mode5b0 == 5u || r0_rec_mode == 5u || rec162 != 0u);
    int is_any_afc = is_vid_afc || ((flg6de & 0x0001u) != 0u) || (afc_cont != 0u) || (af_m614 == 2u);

    int dry_run = (s_mode == AFNX_MODE_TELEMETRY);
    int active  = dry_run ? is_any_afc : ((s_mode == AFNX_MODE_VID_ONLY) ? is_vid_afc : is_any_afc);

    if (!active) {
        afnx_reset_state();
        s_last_act = AFNX_ACT_PASS;
        s_last_mst = main_st;
        return s_next_stage ? s_next_stage(r0_rec_mode) : 0;
    }

    /* Validate lens mechanical encoder limits */
    int32_t lim_a   = (int32_t)s5_mmio_rd32(VA_AF_CTX + 0x20u);
    int32_t lim_b   = (int32_t)s5_mmio_rd32(VA_AF_CTX + 0x24u);
    int32_t lo      = (lim_a < lim_b) ? lim_a : lim_b;
    int32_t hi      = (lim_a > lim_b) ? lim_a : lim_b;
    int32_t enc_pos = (int32_t)s5_mmio_rd32(VA_AF_BUS + 0x4B0u);

    if (hi - lo < 500 || enc_pos < lo - 2000 || enc_pos > hi + 2000) {
        afnx_reset_state();
        s_last_act = AFNX_ACT_PASS;
        return s_next_stage ? s_next_stage(r0_rec_mode) : 0;
    }

    /* 1. Update encoder history & compute exact 1.5-frame exposure-midpoint `s_exp` */
    s_st.enc_hist[3] = s_st.enc_hist[2];
    s_st.enc_hist[2] = s_st.enc_hist[1];
    s_st.enc_hist[1] = s_st.enc_hist[0];
    s_st.enc_hist[0] = enc_pos;
    if (s_st.enc_n < 4u) s_st.enc_n++;

    int32_t s_exp;
    if (s_st.enc_n >= 3u) {
        int32_t base = s_st.enc_hist[1];
        int32_t d0 = s_st.enc_hist[0] - base;
        int32_t d2 = s_st.enc_hist[2] - base;
        s_exp = base + ((333 * d0 + 179 * d2 + 512) >> 10);
    } else if (s_st.enc_n == 2u) {
        s_exp = (s_st.enc_hist[0] + s_st.enc_hist[1]) >> 1;
    } else {
        s_exp = enc_pos;
    }

    /* 2. Center-weighted 3x2 ROI spatial pooling (immune to sharp BG corners!) */
    uint32_t hf_live  = 0u;
    uint32_t lf_live  = 0u;
    uint8_t  nwin     = 0u;
    uint8_t  bg_guard = 0u;
    afnx_read_roi_hf_lf(&hf_live, &lf_live, &nwin, &bg_guard);
    int      blank_c  = (hf_live == 0u && lf_live == 0u);
    uint32_t c_live   = hf_live + (lf_live >> 1);
    /* Scale-invariant ratio across real DC-S5 indoor (40..200) to outdoor (500..5000)! */
    uint32_t r_q10    = (hf_live * 1024u) / (lf_live + 16u);
    if (r_q10 > 65535u) r_q10 = 65535u;

    /* Read stock's proposed command */
    uint8_t  stock_req = afnx_rd8(VA_AF_CTX + 0x54Bu);
    int32_t  raw_tgt   = (int32_t)s5_mmio_rd32(VA_AF_CTX + 0x564u);
    uint32_t raw_spd   = s5_mmio_rd32(VA_AF_CTX + 0x0Cu);
    uint32_t hw_vmax   = s5_mmio_rd32(VA_AF_CTX + 0x10u);
    uint16_t raw_amp   = s5_mmio_rd16(VA_AF_WOBBLE + 0x00u);
    int16_t  raw_shf   = (int16_t)s5_mmio_rd16(VA_AF_WOBBLE + 0x04u);

    if (hw_vmax < 20000u || hw_vmax > 250000u) hw_vmax = 86000u;

    /* Style parameters (true single-pass gains with post-call restore!) */
    uint32_t style_vmax = 68000u;
    uint32_t s3_gain    = 34u;
    int32_t  s2_mult10  = 26;   /* 2.6x coarse shift boost */
    int32_t  s2_med10   = 15;   /* 1.5x medium shift boost */
    int32_t  s2_max_shf = 950;
    int32_t  s2_med_lo  = 75;
    int32_t  s2_crs_lo  = 120;
    uint32_t damp_pct   = 40u;
    if (s_style == AFNX_STYLE_SPORT) {
        style_vmax = 86000u;
        s3_gain    = 44u;
        s2_mult10  = 34;
        s2_med10   = 18;
        s2_max_shf = 1300;
        s2_med_lo  = 65;
        s2_crs_lo  = 110;
        damp_pct   = 50u;
    } else if (s_style == AFNX_STYLE_CINE) {
        style_vmax = 40000u;
        s3_gain    = 20u;
        s2_mult10  = 17;
        s2_med10   = 12;
        s2_max_shf = 580;
        s2_med_lo  = 90;
        s2_crs_lo  = 130;
        damp_pct   = 30u;
    }
    uint32_t vmax_cap = (hw_vmax < style_vmax) ? hw_vmax : style_vmax;
    int32_t  dof_st   = i32_clamp((hi - lo) / 85, 120, 900);
    int32_t  vmax_spf = (int32_t)(vmax_cap / 60u);

    if (!s_st.inited) {
        s_st.inited           = 1u;
        s_st.s_hat            = s_exp;
        s_st.v_hat            = 0;
        s_st.prev_pos         = enc_pos;
        s_st.s2_dir_start_pos = enc_pos;
        s_st.c_ema            = c_live;
        s_st.hf_ema           = hf_live;
        s_st.lf_ema           = lf_live;
        s_st.r_ema            = r_q10;
        s_st.s2_run_peak      = c_live;
        s_st.s2_run_peak_r    = r_q10;
        s_st.s2_run_peak_s    = s_exp;
    } else if (!blank_c) {
        s_st.c_ema  = (s_st.c_ema  * 3u + c_live)  >> 2;
        s_st.hf_ema = (s_st.hf_ema * 3u + hf_live) >> 2;
        s_st.lf_ema = (s_st.lf_ema * 3u + lf_live) >> 2;
        s_st.r_ema  = (s_st.r_ema  * 7u + r_q10)   >> 3;
    }

    /* 3. Push non-blank lag-aligned sample into 8-frame VP-MHE ring */
    if (!blank_c) {
        for (uint8_t k = AFNX_MHE_WIN - 1u; k > 0u; k--) {
            s_st.h_tick[k] = s_st.h_tick[k - 1u];
            s_st.h_s[k]    = s_st.h_s[k - 1u];
            s_st.h_hf[k]   = s_st.h_hf[k - 1u];
            s_st.h_lf[k]   = s_st.h_lf[k - 1u];
            s_st.h_rat[k]  = s_st.h_rat[k - 1u];
        }
        s_st.h_tick[0] = s_total_ticks;
        s_st.h_s[0]    = s_exp;
        s_st.h_hf[0]   = (uint16_t)hf_live;
        s_st.h_lf[0]   = (uint16_t)lf_live;
        s_st.h_rat[0]  = (uint16_t)r_q10;
        if (s_st.h_n < AFNX_MHE_WIN) s_st.h_n++;
    }

    /* Run lag-aligned VP-MHE solver during active tracking (main_st == 2) */
    if (main_st == 2u) {
        solve_vpmhe_step(&s_st, s_exp, lo, hi, dof_st, vmax_spf);
    } else if (main_st == 4u) {
        s_st.s_hat    = s_exp;
        s_st.v_hat    = 0;
        s_st.mhe_conf = 0u;
    }

    /* Predictive lead target at current motor time (compensates ~2f exposure+bus lag) */
    int32_t s_lead = i32_clamp(s_st.s_hat + 2 * s_st.v_hat, lo + 24, hi - 24);

    uint8_t  action    = AFNX_ACT_PASS;
    int32_t  out_tgt   = raw_tgt;
    uint32_t out_spd   = raw_spd;
    uint16_t out_amp   = raw_amp;
    int16_t  out_shf   = raw_shf;
    uint8_t  mod_wob   = 0u;
    uint8_t  mod_spd   = 0u;
    uint8_t  mod_tgt   = 0u;

    /* ========================================================================
     * State-Specific Hardware-Native Control (100% Protocol-Safe)
     * ======================================================================== */
    if (main_st == 4u) {
        /* Stock Locked (req=0): 100% untouched pass-through while keeping ring warm */
        action                = AFNX_ACT_LOCK;
        s_st.s2_dir           = 0;
        s_st.s2_dir_streak    = 0u;
        s_st.s2_static_streak = 0u;
        s_st.s2_rev_count     = 0u;
        s_st.s2_drop_streak   = 0u;
        s_st.s2_run_peak      = c_live;
        s_st.s2_run_peak_r    = r_q10;
        s_st.s2_run_peak_s    = s_exp;
        s_st.s2_dir_start_pos = enc_pos;
        s_st.s3_drop_streak   = 0u;
        s_st.s3_caught        = 0u;
    } else if (main_st == 2u && stock_req == AF_REQ_WOBBLE_1E) {
        /* S2 Wobble/Tracking (0x1E): Lag-Aligned VP-MHE Predictive Glide +
         * Bracket-Lock Critically-Damped Settle + AE-Jump-Immune Anti-Breathing! */
        s_st.s3_drop_streak = 0u;
        s_st.s3_caught      = 0u;
        s_st.lck_log_cnt    = 0u;

        /* Flush MHE velocity memory on fresh S3 -> S2 landing so slew speed never leaks! */
        if (s_st.prev_main_st == 3u) {
            s_st.h_n      = 1u;
            s_st.s_hat    = s_exp;
            s_st.v_hat    = 0;
            s_st.mhe_conf = 0u;
        }

        int32_t arshf = i32_abs((int32_t)raw_shf);
        int8_t  cur_dir = 0;
        if (raw_shf > 25)       cur_dir = 1;
        else if (raw_shf < -25) cur_dir = -1;

        /* Scale-invariant AE-jump-immune defocus wake-up (works from indoor c=40 to outdoor c=5000!) */
        int ratio_drop    = (!blank_c) && (s_st.r_ema > 80u) && (r_q10 * 100u < s_st.r_ema * 86u);
        int contrast_drop = (!blank_c) && (s_st.c_ema > 30u) &&
                            ((c_live * 100u < s_st.c_ema * 82u && ratio_drop) ||
                             (c_live * 100u < s_st.c_ema * 55u));
        /* Only treat contrast collapse as a NEW scene jump when settled/steady (streak >= 4 or static),
         * NEVER right after an overshoot reversal (which caused idx 19..33 ping-pong in v7!) */
        int scene_jump    = (!blank_c) && (s_st.c_ema > 40u) && (c_live * 100u < s_st.c_ema * 58u) &&
                            (cur_dir == 0 || s_st.s2_dir_streak >= 4u);
        if (scene_jump && s_st.s2_rev_count > 0u) {
            s_st.s2_rev_count     = 0u;
            s_st.s2_dir_start_pos = enc_pos;
        }

        if (cur_dir != 0) {
            s_st.s2_static_streak = 0u;
            if (cur_dir == s_st.s2_dir) {
                if (s_st.s2_dir_streak < 64u) s_st.s2_dir_streak++;
                /* Re-arm full turbo ONLY on SIGNED forward travel > 500 steps in cur_dir
                 * (NEVER from lagged backward travel of the previous opposite-sign burst!) */
                int32_t fwd_travel = (cur_dir > 0)
                    ? (enc_pos - s_st.s2_dir_start_pos)
                    : (s_st.s2_dir_start_pos - enc_pos);
                if (s_st.s2_rev_count > 0u && s_st.s2_dir_streak >= 4u && fwd_travel > 500) {
                    s_st.s2_rev_count = 0u;
                }
                if (!blank_c) {
                    if (c_live > s_st.s2_run_peak) {
                        s_st.s2_run_peak    = c_live;
                        s_st.s2_run_peak_r  = r_q10;
                        s_st.s2_run_peak_s  = s_exp;
                        s_st.s2_drop_streak = 0u;
                    } else if (s_st.s2_run_peak >= 45u &&
                               c_live * 100u < s_st.s2_run_peak * 82u &&
                               (r_q10 * 100u < s_st.s2_run_peak_r * 90u ||
                                c_live * 100u < s_st.s2_run_peak * 64u)) {
                        if (s_st.s2_drop_streak < 16u) s_st.s2_drop_streak++;
                    } else {
                        s_st.s2_drop_streak = 0u;
                    }
                }
            } else {
                if (s_st.s2_dir != 0) {
                    /* Short-window anti-hunt: only escalate rev_count on rapid reversals (<= 18f) */
                    if (s_st.s2_rev_count > 0u && (s_total_ticks - s_st.s2_last_rev_tick) <= 18u) {
                        if (s_st.s2_rev_count < 16u) s_st.s2_rev_count++;
                    } else {
                        s_st.s2_rev_count = 1u;
                    }
                    s_st.s2_last_rev_tick = s_total_ticks;
                }
                s_st.s2_dir           = cur_dir;
                s_st.s2_dir_streak    = 1u;
                s_st.s2_dir_start_pos = enc_pos;
                s_st.s2_run_peak      = c_live;
                s_st.s2_run_peak_r    = r_q10;
                s_st.s2_run_peak_s    = s_exp;
                s_st.s2_drop_streak   = 0u;
            }

            if (s_st.s2_rev_count >= 2u && s_st.s2_dir_streak <= 3u && arshf >= 150) {
                /* Brief 3-frame deadbeat anti-hunt damp on rapid 2nd reversal (NEVER latches forever!) */
                out_shf = (int16_t)(((int32_t)raw_shf * 7) / 10);
                action  = AFNX_ACT_S2_BRAKE;
                mod_wob = 1u;
            } else if (s_st.s2_drop_streak >= 2u && s_st.s2_drop_streak <= 4u) {
                /* Brief lag-aligned post-peak brake (3 frames max, never stalls a receding pull!) */
                out_shf = (int16_t)(((int32_t)raw_shf * 7) / 10);
                action  = AFNX_ACT_S2_BRAKE;
                mod_wob = 1u;
            } else if (s_st.s2_rev_count == 0u &&
                       ((arshf >= 160) || (s_st.s2_dir_streak >= 2u && arshf >= s2_med_lo))) {
                /* Unidirectional approach: FULL TURBO + VP-MHE Soft-Landing Taper! */
                int32_t mult = (arshf >= s2_crs_lo) ? s2_mult10 : s2_med10;
                int32_t cap  = (arshf >= s2_crs_lo) ? s2_max_shf : 320;
                int32_t shf  = ((int32_t)raw_shf * mult) / 10;

                /* VP-MHE predictive refinement when high confidence & same sign */
                int used_mhe = 0;
                if (s_st.mhe_conf) {
                    int32_t err_lead = s_lead - enc_pos;
                    int same_sign = (err_lead > 0 && cur_dir > 0) || (err_lead < 0 && cur_dir < 0);
                    if (same_sign) {
                        int32_t aerr = i32_abs(err_lead);
                        /* Remember 0x0661143E divides shift by 2 on half-cycle -> target 2*err_lead */
                        int32_t mhe_shf = err_lead * 2;
                        if (aerr < (i32_abs(shf) >> 1) && aerr >= (dof_st >> 2)) {
                            /* Approaching optical peak: soft-land onto s_lead (zero overshoot!) */
                            shf = mhe_shf;
                            used_mhe = 1;
                        } else if (i32_abs(s_st.v_hat) >= 45 &&
                                   ((s_st.v_hat > 0 && cur_dir > 0) || (s_st.v_hat < 0 && cur_dir < 0))) {
                            /* Steady moving subject: add velocity feedforward */
                            shf += s_st.v_hat;
                            used_mhe = 1;
                        }
                    }
                }

                shf = i32_clamp(shf, -cap, cap);
                int32_t max_pos_step = (hi - 32) - enc_pos;
                int32_t max_neg_step = (lo + 32) - enc_pos;
                if (shf > max_pos_step) shf = (max_pos_step > 0) ? max_pos_step : 0;
                if (shf < max_neg_step) shf = (max_neg_step < 0) ? max_neg_step : 0;

                uint16_t amp = (uint16_t)((uint32_t)raw_amp * 75u / 100u);
                if (amp < 40u) amp = (raw_amp < 40u) ? raw_amp : 40u;

                out_shf = (int16_t)shf;
                out_amp = amp;
                action  = used_mhe ? AFNX_ACT_S2_MHE : AFNX_ACT_S2_BOOST;
                mod_wob = 1u;
            }
        } else {
            /* Zero/tiny shift: static scene -> anti-breathing damp (DFD-safe floor >= 24) */
            s_st.s2_dir           = 0;
            s_st.s2_dir_streak    = 0u;
            s_st.s2_rev_count     = 0u;
            s_st.s2_drop_streak   = 0u;
            s_st.s2_run_peak      = c_live;
            s_st.s2_run_peak_r    = r_q10;
            s_st.s2_run_peak_s    = s_exp;
            s_st.s2_dir_start_pos = enc_pos;
            if (!contrast_drop && i32_abs(enc_pos - s_st.prev_pos) <= (dof_st >> 1)) {
                if (s_st.s2_static_streak < 64u) s_st.s2_static_streak++;
            } else {
                s_st.s2_static_streak = 0u;
            }

            if (s_st.s2_static_streak >= 6u && raw_amp > 28u) {
                uint16_t damp = (uint16_t)((uint32_t)raw_amp * damp_pct / 100u);
                if (damp < 24u) damp = 24u;
                out_amp = damp;
                action  = AFNX_ACT_S2_DAMP;
                mod_wob = 1u;
            }
        }
    } else if (main_st == 3u) {
        /* S3 High-Speed Pull (0x1D): Track peak across ALL S3 frames (req=0/1/2),
         * reset cleanly on new leg (req=1 or tgt jump > 400), NEVER restore tgt on PK!
         * so stock's arrival detector exits M=3 immediately instead of hanging 1.8s! */
        s_st.s2_dir           = 0;
        s_st.s2_dir_streak    = 0u;
        s_st.s2_static_streak = 0u;
        s_st.s2_rev_count     = 0u;
        s_st.s2_drop_streak   = 0u;
        s_st.lck_log_cnt      = 0u;

        int new_s3_leg = (s_st.prev_main_st != 3u) ||
                         (stock_req == AF_REQ_ABS_1C) ||
                         (stock_req == AF_REQ_SPEED_1D &&
                          i32_abs(raw_tgt - s_st.s3_last_raw_tgt) > 400);
        if (new_s3_leg) {
            s_st.s3_last_raw_tgt = raw_tgt;
            s_st.s3_start_c      = blank_c ? 1u : c_live;
            s_st.s3_start_hf     = hf_live;
            s_st.s3_start_lf     = lf_live;
            s_st.s3_peak_c       = c_live;
            s_st.s3_peak_s       = s_exp;
            s_st.s3_peak_prev_c  = c_live;
            s_st.s3_peak_prev_s  = s_exp;
            s_st.s3_peak_next_c  = c_live;
            s_st.s3_peak_next_s  = s_exp;
            s_st.s3_have_next    = 0u;
            s_st.s3_drop_streak  = 0u;
            s_st.s3_caught       = 0u;
            s_st.s3_catch_tgt    = raw_tgt;
        } else if (!blank_c) {
            if (stock_req == AF_REQ_SPEED_1D) s_st.s3_last_raw_tgt = raw_tgt;
            if (c_live > s_st.s3_peak_c) {
                s_st.s3_peak_prev_c = s_st.s3_peak_c;
                s_st.s3_peak_prev_s = s_st.s3_peak_s;
                s_st.s3_peak_c      = c_live;
                s_st.s3_peak_s      = s_exp;
                s_st.s3_have_next   = 0u;
                s_st.s3_drop_streak = 0u;
            } else {
                if (!s_st.s3_have_next) {
                    s_st.s3_peak_next_c = c_live;
                    s_st.s3_peak_next_s = s_exp;
                    s_st.s3_have_next   = 1u;
                }
                /* Scale-invariant genuine mountain gate (works from indoor c=60 to outdoor c=5000!) */
                uint32_t s3_base = (s_st.s3_start_c > 20u) ? s_st.s3_start_c : 20u;
                int genuine_mtn = (s_st.s3_peak_c >= 60u) &&
                                  (s_st.s3_peak_c * 10u >= s3_base * 16u);
                if (genuine_mtn && c_live * 100u < s_st.s3_peak_c * 78u) {
                    if (s_st.s3_drop_streak < 16u) s_st.s3_drop_streak++;
                    if (s_st.s3_peak_c >= 160u && c_live * 100u < s_st.s3_peak_c * 66u) {
                        s_st.s3_drop_streak = 2u;
                    }
                } else if (c_live * 100u >= s_st.s3_peak_c * 90u) {
                    s_st.s3_drop_streak = 0u;
                }
            }
        }

        if (stock_req == AF_REQ_SPEED_1D) {
            int32_t safe_raw_tgt = i32_clamp(raw_tgt, lo + 16, hi - 16);
            int32_t rem          = i32_abs(safe_raw_tgt - enc_pos);
            int     to_endstop   = (raw_tgt <= lo + 250 || raw_tgt >= hi - 250);

            if (s_st.s3_caught) {
                int32_t back = i32_abs(s_st.s3_catch_tgt - enc_pos);
                if (back > (dof_st >> 2)) {
                    out_tgt = s_st.s3_catch_tgt;
                    out_spd = u32_clamp((uint32_t)back * 28u, 18000u, 48000u);
                    if (out_spd > vmax_cap) out_spd = vmax_cap;
                    action  = AFNX_ACT_S3_CATCH;
                    mod_tgt = 1u;
                    mod_spd = 1u;
                }
            } else if ((to_endstop || rem > dof_st * 3) &&
                       s_st.s3_drop_streak >= 2u &&
                       i32_abs(enc_pos - s_st.s3_peak_s) >= (dof_st >> 1)) {
                int32_t s_vtx = s_st.s3_peak_s;
                if (s_st.s3_have_next) {
                    s_vtx = parabolic_vertex_i32(s_st.s3_peak_prev_s, s_st.s3_peak_prev_c,
                                                 s_st.s3_peak_s,      s_st.s3_peak_c,
                                                 s_st.s3_peak_next_s, s_st.s3_peak_next_c);
                }
                s_st.s3_caught       = 1u;
                s_st.s3_catch_tgt    = i32_clamp(s_vtx, lo + 16, hi - 16);
                s_st.s3_last_raw_tgt = s_st.s3_catch_tgt;
                out_tgt              = s_st.s3_catch_tgt;
                int32_t back         = i32_abs(out_tgt - enc_pos);
                out_spd              = u32_clamp((uint32_t)back * 28u, 18000u, 48000u);
                if (out_spd > vmax_cap) out_spd = vmax_cap;
                action  = AFNX_ACT_S3_CATCH;
                mod_tgt = 1u;
                mod_spd = 1u;
            } else if (rem > dof_st) {
                /* Scale-invariant LF-Early-Warning Adaptive Braking on NEW mountain rise */
                uint32_t hf_base = (s_st.s3_start_hf > 20u) ? s_st.s3_start_hf : 20u;
                uint32_t lf_base = (s_st.s3_start_lf > 20u) ? s_st.s3_start_lf : 20u;
                int climbing_hf = (!blank_c) && (hf_live >= 80u) && (hf_live * 10u >= hf_base * 20u);
                int climbing_lf = (!blank_c) && (lf_live >= 80u) && (lf_live * 10u >= lf_base * 18u);
                uint32_t spd_ceil = vmax_cap;
                if (climbing_hf)      spd_ceil = (vmax_cap < 22000u) ? vmax_cap : 22000u;
                else if (climbing_lf) spd_ceil = (vmax_cap < 36000u) ? vmax_cap : 36000u;

                uint32_t want_spd = u32_clamp((uint32_t)rem * s3_gain, 28000u, spd_ceil);
                if (climbing_hf || climbing_lf) {
                    if (want_spd > spd_ceil) want_spd = spd_ceil;
                    if (want_spd != raw_spd) {
                        out_spd = want_spd;
                        action  = AFNX_ACT_S3_BRAKE;
                        mod_spd = 1u;
                    }
                } else if (want_spd > raw_spd) {
                    out_spd = want_spd;
                    action  = AFNX_ACT_S3_BOOST;
                    mod_spd = 1u;
                }
            }
        }
    } else {
        s_st.lck_log_cnt = 0u;
    }

    s_st.prev_main_st = main_st;
    s_st.prev_pos     = enc_pos;
    s_ctrl_ticks++;

    uint8_t did_ovr = (!dry_run && (mod_wob || mod_spd || mod_tgt)) ? 1u : 0u;
    if (did_ovr) {
        s_ovr_ticks++;
        if (action == AFNX_ACT_S2_BOOST)      s_s2_boosts++;
        else if (action == AFNX_ACT_S2_MHE)   s_s2_mhe_hits++;
        else if (action == AFNX_ACT_S2_BRAKE) s_s2_brakes++;
        else if (action == AFNX_ACT_S2_DAMP)  s_s2_damps++;
        else if (action == AFNX_ACT_S3_BOOST) s_s3_boosts++;
        else if (action == AFNX_ACT_S3_BRAKE) s_s3_brakes++;
        else if (action == AFNX_ACT_S3_CATCH) s_s3_catches++;
    }

    /* Update live UI/HUD snapshot */
    s_last_act  = dry_run ? AFNX_ACT_PASS : action;
    s_last_mst  = main_st;
    s_last_req  = stock_req;
    s_last_nwin = nwin;
    s_last_enc  = enc_pos;
    s_last_tgt  = out_tgt;
    s_last_vhat = s_st.v_hat;
    s_last_spd  = out_spd;
    s_last_c    = c_live;
    s_last_amp  = out_amp;
    s_last_shf  = out_shf;

    /* Smart non-idle telemetry ring: log all active frames + first 4 LCK frames */
    int log_rec = 1;
    if (main_st == 4u) {
        if (s_st.lck_log_cnt < 4u) s_st.lck_log_cnt++;
        else log_rec = 0;
    }
    if (log_rec) {
        uint32_t idx = s_ring.write_idx & (AFNX_RING_LEN - 1u);
        AfnxTraceRec *r = &s_ring.recs[idx];
        r->tick        = s_total_ticks;
        r->enc_pos     = enc_pos;
        r->s_exp       = s_exp;
        r->tgt_pos     = out_tgt;
        r->s_hat       = s_st.s_hat;
        r->v_hat       = (int16_t)i32_clamp(s_st.v_hat, -32767, 32767);
        r->hf_live     = (uint16_t)(hf_live > 65535u ? 65535u : hf_live);
        r->lf_live     = (uint16_t)(lf_live > 65535u ? 65535u : lf_live);
        r->raw_amp     = raw_amp;
        r->out_amp     = out_amp;
        r->raw_shf     = raw_shf;
        r->out_shf     = out_shf;
        r->raw_spd_k10 = (uint16_t)((raw_spd / 10u) > 65535u ? 65535u : (raw_spd / 10u));
        r->out_spd_k10 = (uint16_t)((out_spd / 10u) > 65535u ? 65535u : (out_spd / 10u));
        r->main_st     = main_st;
        r->action      = action;
        r->stock_req   = stock_req;
        r->flags       = (uint8_t)((did_ovr ? 1u : 0u) |
                                   (dry_run ? 2u : 0u) |
                                   (s_st.mhe_conf ? 4u : 0u) |
                                   (bg_guard ? 8u : 0u));
        r->r_q10       = r_q10;
        s_ring.write_idx++;
    }

    /* Apply overrides right before 0x0661143E, then restore wob & spd after call!
     * IMPORTANT (verified on real DC-S5): DO NOT restore VA_AF_CTX+0x564 (tgt) after PK!
     * Stock's main_st=3 arrival loop waits for enc_pos == *(0x08B25CAC+0x564); keeping
     * out_tgt lets stock confirm arrival in ~0.1s instead of hanging 1.8s until timeout! */
    if (!dry_run) {
        if (mod_wob) {
            s5_mmio_wr16(VA_AF_WOBBLE + 0x00u, out_amp);
            s5_mmio_wr16(VA_AF_WOBBLE + 0x04u, (uint16_t)out_shf);
        }
        if (mod_tgt) {
            s5_mmio_wr32(VA_AF_CTX + 0x564u, (uint32_t)out_tgt);
        }
        if (mod_spd) {
            s5_mmio_wr32(VA_AF_CTX + 0x0Cu, out_spd);
        }
    }

    int rc = s_next_stage ? s_next_stage(r0_rec_mode) : 0;

    if (!dry_run) {
        if (mod_wob) {
            s5_mmio_wr16(VA_AF_WOBBLE + 0x00u, raw_amp);
            s5_mmio_wr16(VA_AF_WOBBLE + 0x04u, (uint16_t)raw_shf);
        }
        if (mod_spd) {
            s5_mmio_wr32(VA_AF_CTX + 0x0Cu, raw_spd);
        }
    }

    return rc;
}

/* ============================================================================
 * Clean Teardown & Power-Off Restoration
 * ============================================================================ */
static void afcnxt_deinit(void) {
    s_deinited = 1u;
    s_enable   = 0;
    if (s_api && s_api->hook_remove) {
        if (s_hk_stage != S5_HOOK_INVALID_ID) {
            (void)s_api->hook_remove(s_hk_stage);
            s_hk_stage = S5_HOOK_INVALID_ID;
        }
        if (s_hk_pwr != S5_HOOK_INVALID_ID) {
            (void)s_api->hook_remove(s_hk_pwr);
            s_hk_pwr = S5_HOOK_INVALID_ID;
        }
    }
    s_hooked = 0u;
}

static void afcnxt_power_off(void) {
    power_off_fn next_fn = s_next_pwr;
    afcnxt_deinit();
    if (next_fn) next_fn();
}

/* ============================================================================
 * Compact Live View HUD Overlay (Bottom-Center Pill, Zero-FPU)
 * ============================================================================ */
static const char *act_tag(uint8_t act, int dry_run) {
    if (dry_run) return "OBS";
    switch (act) {
        case AFNX_ACT_LOCK:     return "LCK";
        case AFNX_ACT_S2_DAMP:  return "DMP";
        case AFNX_ACT_S2_BOOST: return "S2+";
        case AFNX_ACT_S2_MHE:   return "MHE";
        case AFNX_ACT_S2_BRAKE: return "BRK";
        case AFNX_ACT_S3_BOOST: return "S3!";
        case AFNX_ACT_S3_BRAKE: return "S3B";
        case AFNX_ACT_S3_CATCH: return "PK!";
        default:                return "PAS";
    }
}

static uint8_t act_color(uint8_t act, int dry_run) {
    if (dry_run) return S5_UI_COL_WHITE;
    switch (act) {
        case AFNX_ACT_LOCK:     return S5_UI_COL_GREEN;
        case AFNX_ACT_S2_DAMP:  return S5_UI_COL_GREEN;
        case AFNX_ACT_S2_MHE:   return S5_UI_COL_CYAN;
        case AFNX_ACT_S2_BOOST: return S5_UI_COL_CYAN;
        case AFNX_ACT_S2_BRAKE: return S5_UI_COL_GREEN;
        case AFNX_ACT_S3_BOOST: return S5_UI_COL_AMBER;
        case AFNX_ACT_S3_BRAKE: return S5_UI_COL_AMBER;
        case AFNX_ACT_S3_CATCH: return S5_UI_COL_AMBER;
        default:                return S5_UI_COL_MUTED;
    }
}

static void afcnxt_hud_render(void *ctx, int32_t surf_w, int32_t surf_h) {
    (void)ctx;
    if (!s_api || !s_show_hud || !s_enable || s_deinited) return;
    if (s_api->ui_is_open && s_api->ui_is_open()) return;
    if (s_api->is_live_shooting_view && !s_api->is_live_shooting_view()) return;

    char line[80];
    uint32_t pos = 0u;
    int dry = (s_mode == AFNX_MODE_TELEMETRY);
    line[0] = '\0';

    s5_str_append(line, &pos, (uint32_t)sizeof(line), "AF-G8 [");
    s5_str_append(line, &pos, (uint32_t)sizeof(line), act_tag(s_last_act, dry));
    s5_str_append(line, &pos, (uint32_t)sizeof(line), "] P:");
    s5_str_append_i32(line, &pos, (uint32_t)sizeof(line), s_last_enc);
    if (s_last_mst == 2u) {
        s5_str_append(line, &pos, (uint32_t)sizeof(line), " S:");
        s5_str_append_i32(line, &pos, (uint32_t)sizeof(line), (int32_t)s_last_shf);
        s5_str_append(line, &pos, (uint32_t)sizeof(line), " V:");
        s5_str_append_i32(line, &pos, (uint32_t)sizeof(line), s_last_vhat);
    } else if (s_last_mst == 3u) {
        s5_str_append(line, &pos, (uint32_t)sizeof(line), " T:");
        s5_str_append_i32(line, &pos, (uint32_t)sizeof(line), s_last_tgt);
        s5_str_append(line, &pos, (uint32_t)sizeof(line), " V:");
        s5_str_append_u32(line, &pos, (uint32_t)sizeof(line), s_last_spd / 1000u);
        s5_str_append(line, &pos, (uint32_t)sizeof(line), "k");
    }
    s5_str_append(line, &pos, (uint32_t)sizeof(line), " C:");
    s5_str_append_u32(line, &pos, (uint32_t)sizeof(line), s_last_c);

    int32_t tw = s_api->gfx_measure_text ? s_api->gfx_measure_text(1u, line) : 320;
    int32_t bw = tw + 24;
    int32_t bh = 30;
    int32_t bx = (surf_w - bw) / 2;
    int32_t by = surf_h - 46;
    if (bx < 8) bx = 8;
    if (by < 8) by = 8;

    s_api->gfx_fill_rrect(bx, by, bw, bh, 6, 0x000000B8u);
    s_api->gfx_draw_text(bx + 12, by + 6, 1u, act_color(s_last_act, dry), line);
}

/* ============================================================================
 * Luminol Declarative UI Callbacks
 * ============================================================================ */
static int32_t ui_get_i32(void *ctx) { return *(int32_t *)ctx; }

static void ui_set_enable(void *ctx, int32_t v) {
    *(int32_t *)ctx = v ? 1 : 0;
    if (!v) afnx_reset_state();
    if (s_api && s_hud_handle >= 0)
        (void)s_api->ui_set_hud_visible(s_hud_handle, (s_enable && s_show_hud) ? 1 : 0);
}

static void ui_set_mode(void *ctx, int32_t v) {
    if (v < 0) v = 0;
    if (v > 2) v = 2;
    *(int32_t *)ctx = v;
    afnx_reset_state();
}

static void ui_set_style(void *ctx, int32_t v) {
    if (v < 0) v = 0;
    if (v > 2) v = 2;
    *(int32_t *)ctx = v;
}

static void ui_set_hud(void *ctx, int32_t v) {
    *(int32_t *)ctx = v ? 1 : 0;
    if (s_api && s_hud_handle >= 0)
        (void)s_api->ui_set_hud_visible(s_hud_handle, (s_enable && s_show_hud) ? 1 : 0);
}

static void ui_fmt_status(void *ctx, char *buf, uint32_t cap) {
    (void)ctx;
    uint32_t pos = 0u;
    if (!buf || cap < 8u) return;
    buf[0] = '\0';
    if (!s_hooked) {
        s5_str_append(buf, &pos, cap, "未挂载");
        return;
    }
    s5_str_append(buf, &pos, cap, act_tag(s_last_act, s_mode == AFNX_MODE_TELEMETRY));
    s5_str_append(buf, &pos, cap, " M");
    s5_str_append_u32(buf, &pos, cap, s_last_mst);
    s5_str_append(buf, &pos, cap, " P:");
    s5_str_append_i32(buf, &pos, cap, s_last_enc);
    s5_str_append(buf, &pos, cap, " C:");
    s5_str_append_u32(buf, &pos, cap, s_last_c);
}

static void ui_fmt_stats(void *ctx, char *buf, uint32_t cap) {
    (void)ctx;
    uint32_t pos = 0u;
    if (!buf || cap < 8u) return;
    buf[0] = '\0';
    s5_str_append(buf, &pos, cap, "S2:");
    s5_str_append_u32(buf, &pos, cap, s_s2_boosts);
    s5_str_append(buf, &pos, cap, " M:");
    s5_str_append_u32(buf, &pos, cap, s_s2_mhe_hits);
    s5_str_append(buf, &pos, cap, " S3:");
    s5_str_append_u32(buf, &pos, cap, s_s3_boosts);
    s5_str_append(buf, &pos, cap, " PK:");
    s5_str_append_u32(buf, &pos, cap, s_s3_catches);
}

static void ui_act_reset(void *ctx) {
    (void)ctx;
    afnx_reset_state();
    s_total_ticks  = 0u;
    s_ctrl_ticks   = 0u;
    s_ovr_ticks    = 0u;
    s_s2_boosts    = 0u;
    s_s2_mhe_hits  = 0u;
    s_s2_brakes    = 0u;
    s_s2_damps     = 0u;
    s_s3_boosts    = 0u;
    s_s3_brakes    = 0u;
    s_s3_catches   = 0u;
    s_ring.write_idx = 0u;
    if (s_api) {
        s_api->ui_invalidate();
        s_api->ui_toast("AF-C v8 状态与遥测已重置", 1500u);
    }
}

/* ============================================================================
 * Plugin Entry Point
 * ============================================================================ */
__attribute__((section(".text.s5_plugin_init")))
int s5_plugin_init(const S5CoreApi *api) {
    if (!api || api->abi_major != S5_PLUGIN_ABI_MAJOR)
        return -1;
    s_api         = api;
    s_deinited    = 0u;
    s_hooked      = 0u;
    s_enable      = 1;
    s_mode        = AFNX_MODE_VID_ONLY;
    s_style       = AFNX_STYLE_STD;
    s_show_hud    = 1;
    s_total_ticks = 0u;
    s_ctrl_ticks  = 0u;
    s_ovr_ticks   = 0u;
    s_s2_boosts   = 0u;
    s_s2_mhe_hits = 0u;
    s_s2_brakes   = 0u;
    s_s2_damps    = 0u;
    s_s3_boosts   = 0u;
    s_s3_brakes   = 0u;
    s_s3_catches  = 0u;

    afnx_reset_state();
    s_ring.magic     = AFNX_RING_MAGIC;
    s_ring.version   = 8u;
    s_ring.write_idx = 0u;
    s_ring.capacity  = AFNX_RING_LEN;

    /* 1. Verify exact MC801 V2.90 stock instruction fingerprint before hooking */
    if (s5_mmio_rd32(VA_AF_STAGE_BL) != AF_STAGE_BL_STOCK) {
        api->log_str("[afcnxt] fingerprint mismatch at 0x06612DEE, aborting safely\n");
        return -2;
    }

    /* 2. Register DevLink hot-unload + warm-reboot teardown BEFORE installing hooks */
    if (api->struct_size >= (uint32_t)(offsetof(S5CoreApi, register_deinit) + sizeof(api->register_deinit)) &&
        api->register_deinit) {
        (void)api->register_deinit(afcnxt_deinit);
    }
    (void)api->hook_inline(VA_POWER_OFF_DRAM_SLEEP, (void *)afcnxt_power_off,
                           &s_hk_pwr, (void **)&s_next_pwr);

    /* 3. Install sole BL choke-point hook at 0x06612DEE -> 0x0661143E */
    if (api->hook_bl(VA_AF_STAGE_BL, (void *)afcnxt_stage_hook,
                     &s_hk_stage, (void **)&s_next_stage) != S5_HOOK_OK) {
        afcnxt_deinit();
        return -3;
    }
    s_hooked = 1u;

    /* 4. Register Luminol L1 Tab ("追焦增强") */
    S5UiHandle l1 = api->ui_add_l1_tab("追焦增强", FOURCC_AFNX);
    if (l1 < 0) {
        afcnxt_deinit();
        return -4;
    }

    static const char *const k_mode_labels[3] = {
        "仅视频AF-C",
        "视频+拍照AF-C",
        "仅遥测(不动马达)",
    };
    static const char *const k_style_labels[3] = {
        "标准(2.6x/68k)",
        "运动极速(3.4x/86k)",
        "电影柔顺(1.7x/40k)",
    };

    static const S5UiItemSpec items[7] = {
        {
            .plugin_fourcc = FOURCC_AFNX, .item_id = 1u, .kind = S5_UI_TOGGLE,
            .flags = S5_UI_FLAG_PERSIST | S5_UI_FLAG_HIGHLIGHT_ON,
            .label = "AF-C协同加速",
            .ctx = &s_enable, .get_val = ui_get_i32, .set_val = ui_set_enable,
        },
        {
            .plugin_fourcc = FOURCC_AFNX, .item_id = 2u, .kind = S5_UI_ENUM,
            .flags = S5_UI_FLAG_PERSIST | S5_UI_FLAG_HIGHLIGHT_ON,
            .label = "工作模式",
            .enum_labels = k_mode_labels, .enum_count = 3u,
            .ctx = &s_mode, .get_val = ui_get_i32, .set_val = ui_set_mode,
        },
        {
            .plugin_fourcc = FOURCC_AFNX, .item_id = 3u, .kind = S5_UI_ENUM,
            .flags = S5_UI_FLAG_PERSIST | S5_UI_FLAG_HIGHLIGHT_ON,
            .label = "追焦风格",
            .enum_labels = k_style_labels, .enum_count = 3u,
            .ctx = &s_style, .get_val = ui_get_i32, .set_val = ui_set_style,
        },
        {
            .plugin_fourcc = FOURCC_AFNX, .item_id = 4u, .kind = S5_UI_TOGGLE,
            .flags = S5_UI_FLAG_PERSIST | S5_UI_FLAG_HIGHLIGHT_ON,
            .label = "取景遥测HUD",
            .ctx = &s_show_hud, .get_val = ui_get_i32, .set_val = ui_set_hud,
        },
        {
            .plugin_fourcc = FOURCC_AFNX, .item_id = 5u, .kind = S5_UI_INFO,
            .flags = S5_UI_FLAG_LIVE | S5_UI_FLAG_HIGHLIGHT_ON,
            .refresh_ms = 200u,
            .label = "实时追焦状态",
            .format_val = ui_fmt_status,
        },
        {
            .plugin_fourcc = FOURCC_AFNX, .item_id = 6u, .kind = S5_UI_INFO,
            .flags = S5_UI_FLAG_LIVE,
            .refresh_ms = 200u,
            .label = "加速命中统计",
            .format_val = ui_fmt_stats,
        },
        {
            .plugin_fourcc = FOURCC_AFNX, .item_id = 7u, .kind = S5_UI_ACTION,
            .label = "重置状态与遥测",
            .on_action = ui_act_reset,
        },
    };

    for (uint32_t i = 0u; i < 7u; ++i) {
        if (api->ui_register_item(l1, &items[i]) < 0) {
            afcnxt_deinit();
            return -5;
        }
    }

    /* 5. Register compact viewfinder HUD (100 ms L3 cadence) */
    if (api->ui_register_hud) {
        static const S5UiHudSpec hud = {
            .plugin_fourcc = FOURCC_AFNX,
            .name          = "afcnxt_hud",
            .refresh_ms    = 100u,
            .on_render     = afcnxt_hud_render,
        };
        s_hud_handle = api->ui_register_hud(&hud);
        if (s_hud_handle >= 0 && api->ui_set_hud_visible) {
            (void)api->ui_set_hud_visible(s_hud_handle, (s_enable && s_show_hud) ? 1 : 0);
        }
    }

    api->trace_push('A');
    api->log_str("[afcnxt] v8 Arch-G RealS5 Zero-PingPong VP-MHE AF-C ready @ 0x06612DEE\n");
    return 0;
}
