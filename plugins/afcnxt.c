/* AF-C Next-Gen Controller Plugin: afcnxt.s5p (strict FAT32 8.3)
 *
 * Variable-Projection Moving-Horizon Estimator (VP-MHE) + Cauchy-Bounded DFD
 * + Zero-Breath Static Lock + Predictive Velocity-Matched L-Mount Control
 * for Panasonic LUMIX DC-S5 (MC801 V2.90, ARMv7 Cortex-A7, Zero-FPU).
 *
 * Verified Firmware Hook & RAM Contract (03_program.bin @ 0x06280000):
 *   - Sole lens-drive staging BL callsite: 0x06612DEE -> BL 0x0661143E
 *     (stock word: 0xFB26F7FE; outside all 49 protected redline ranges).
 *   - Runs once per AF frame (~60 Hz in Video AF-C) AFTER stock 0x0660611A
 *     has updated 49-zone ISP stats (0x08B26450), AF context (0x08B25CAC),
 *     wobble descriptor (0x08B30E10), and lens bus (0x090C5D30), and RIGHT
 *     BEFORE 0x0661143E packs & sends the L-mount command via 0x0661139A -> 0x0664F5BA.
 *   - Hard Safety Invariants:
 *       * ZERO NAND / EEPROM writes; ZERO writes to 0x0F000000..0x0F9FFFFF.
 *       * NEVER hijacks AF-S (bit 4 of [0x08B25CAC+0x6DE]), MF, menus, or playback.
 *       * Every commanded focus target is clamped strictly within [lo_lim+16, hi_lim-16].
 *       * Every commanded speed is clamped within [2000, min(hw_vmax, preset_vmax)].
 *       * Instant toggle OFF / Dry-Run Telemetry mode / divergence watchdog fallback.
 *       * Clean teardown via api->register_deinit() + 0x0644F9BE (dram_sleep).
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
#define VA_AF_MAIN_SM             0x08A94940u /* +0x00 u8 main_st (0..15), +0x68..6E u16 roi(cx,cy,w,h) */
#define VA_AF_CTX                 0x08B25CACu /* +0x0C spd, +0x10 vmax, +0x20/24 lim, +0x38 pos, +0x548 focal, +0x54B req, +0x564 tgt, +0x6DE flags, +0x708 dfd_tgt */
#define VA_AF_49ZONE              0x08B26450u /* 49 zones x 0x248 B stride */
#define AF_ZONE_STRIDE            0x248u
#define AF_ZONE_COUNT             49u
#define VA_AF_WOBBLE              0x08B30E10u /* +0x00 u16 amp, +0x04 i16 shift, +0x0A u16 sync, +0x10 u8 dir */
#define VA_AF_BUS                 0x090C5D30u /* +0x180 dfd_cls, +0x364 afc_cont, +0x400 mode400, +0x49C inhibit, +0x4B0 enc_pos, +0x5B0 mode5b0, +0x614 af_mode, +0x994 av_raw */
#define VA_REC_MODE               0x090C9408u /* +0x67 r0_mode, +0x162 rec_type */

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
#define AFNX_STYLE_STD            0 /* Standard: up to 55,000 st/s */
#define AFNX_STYLE_SPORT          1 /* Sport:    up to 78,000 st/s */
#define AFNX_STYLE_CINE           2 /* Cinema:   up to 36,000 st/s */

/* Internal VP-MHE states */
#define AFNX_ST_PASS              0u
#define AFNX_ST_LOCK              1u
#define AFNX_ST_TRACK             2u
#define AFNX_ST_SLEW              3u
#define AFNX_ST_PROBE             4u

#define AFNX_MHE_WIN              8u
#define AFNX_RING_LEN             128u

typedef int  (*af_stage_fn)(uint32_t r0_rec_mode);
typedef void (*power_off_fn)(void);

/* Compact 32-byte telemetry record readable live over DevLink MEM_READ */
typedef struct {
    uint32_t tick;
    int32_t  enc_pos;
    int32_t  tgt_pos;
    int32_t  dfd_pos;
    uint32_t cmd_spd;
    uint16_t c_now;
    uint16_t hf_val;
    uint16_t lf_val;
    int16_t  v_hat_spf;
    uint8_t  main_st;
    uint8_t  afnx_st;
    uint8_t  stock_req;
    uint8_t  out_req;
} AfnxTraceRec;

typedef struct {
    uint32_t     magic;        /* AFNX_RING_MAGIC ("AFNT") */
    uint32_t     version;      /* 1 */
    uint32_t     write_idx;    /* monotonic frame counter */
    uint32_t     capacity;     /* AFNX_RING_LEN */
    AfnxTraceRec recs[AFNX_RING_LEN];
} AfnxTraceRing;

/* Zero-FPU VP-MHE estimator state (lives in .bss, keeps stack tiny) */
typedef struct {
    uint8_t  inited;
    uint8_t  h_n;
    uint8_t  st;
    uint8_t  wob_dir;
    uint8_t  lock_frames;
    uint8_t  dfd_div_streak;
    uint8_t  drive_streak;
    uint8_t  yield_frames;
    int32_t  s_hat;
    int32_t  v_hat_spf;
    int32_t  dof_st;
    int32_t  prev_pos;
    uint32_t prev_c;
    uint32_t c_peak;
    uint16_t prev_roi_h;
    uint16_t pad0;
    int32_t  h_s[AFNX_MHE_WIN];
    uint16_t h_hf[AFNX_MHE_WIN];
    uint16_t h_lf[AFNX_MHE_WIN];
    int32_t  h_dfd_tgt[AFNX_MHE_WIN];
    uint8_t  h_dfd_w[AFNX_MHE_WIN];
} AfnxMheState;

/* Frame hardware snapshot gathered from verified RAM */
typedef struct {
    int32_t  enc_pos;
    int32_t  lo_lim;
    int32_t  hi_lim;
    uint32_t hw_vmax;
    uint16_t focal_mm;
    uint16_t av_raw;
    uint16_t hf_val;
    uint16_t lf_val;
    uint32_t c_now;
    int32_t  dfd_tgt;
    uint32_t dfd_span;
    uint8_t  dfd_valid;
    uint8_t  dfd_conf;
    uint8_t  active_zones;
    uint8_t  main_st;
    uint16_t roi_w;
    uint16_t roi_h;
    uint8_t  stock_req;
    uint8_t  wob_ready;
    uint16_t pad1;
    int32_t  stock_tgt;
    uint32_t stock_spd;
} AfnxObs;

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

/* Estimator & live telemetry */
static AfnxMheState     s_mhe;
static AfnxTraceRing    s_ring;

static uint32_t         s_total_ticks = 0u;
static uint32_t         s_ctrl_ticks  = 0u;
static uint32_t         s_ovr_ticks   = 0u;
static uint8_t          s_last_st     = AFNX_ST_PASS;
static uint8_t          s_last_req    = 0u;
static uint8_t          s_last_zones  = 0u;
static uint8_t          s_last_m_st   = 0u;
static int32_t          s_last_enc    = 0;
static int32_t          s_last_tgt    = 0;
static int32_t          s_last_dfd    = 0;
static uint32_t         s_last_spd    = 0u;
static uint32_t         s_last_c      = 0u;
static uint32_t         s_last_span   = 0u;

/* ============================================================================
 * Pure Integer Math & MMIO Helpers (Zero-FPU)
 * ============================================================================ */
static inline uint8_t afnx_rd8(uint32_t addr) {
    return *(volatile const uint8_t *)(uintptr_t)addr;
}

static inline void afnx_wr8(uint32_t addr, uint8_t v) {
    *(volatile uint8_t *)(uintptr_t)addr = v;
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

/* Lorentzian optical focus basis in Q10 (matching verified SIL target) */
static uint32_t basis_hf_q10(int32_t err_st, int32_t dof_st) {
    int32_t ae = i32_abs(err_st);
    int32_t d = (dof_st > 16) ? dof_st : 16;
    if (ae > 16 * d) return 4u;
    uint32_t u = ((uint32_t)ae * 301u) / (uint32_t)d; /* ~1.176 * err/dof in Q8 */
    uint32_t u2 = (u * u) >> 8;
    return (1024u * 256u) / (256u + u2);
}

static uint32_t basis_lf_q10(int32_t err_st, int32_t dof_st) {
    int32_t ae = i32_abs(err_st);
    int32_t d = (dof_st > 16) ? dof_st : 16;
    if (ae > 32 * d) return 8u;
    uint32_t u = ((uint32_t)ae * 94u) / (uint32_t)d;  /* ~0.365 * err/dof in Q8 */
    uint32_t u2 = (u * u) >> 8;
    return (1024u * 256u) / (256u + u2);
}

/* Variable-Projection MHE + Cauchy-Bounded DFD cost evaluator (Zero-FPU) */
static uint32_t eval_vpmhe_cost(const AfnxMheState *st, int32_t s_now, int32_t v_spf) {
    uint32_t ph[AFNX_MHE_WIN], pl[AFNX_MHE_WIN];
    uint32_t ph_y = 0u, ph_ph = 1u, pl_y = 0u, pl_pl = 1u;
    int32_t dof = (st->dof_st > 16) ? st->dof_st : 16;

    for (uint8_t k = 0u; k < st->h_n; k++) {
        int32_t s_star = s_now - v_spf * (int32_t)k;
        int32_t err = st->h_s[k] - s_star;
        uint32_t bh = basis_hf_q10(err, dof);
        uint32_t bl = basis_lf_q10(err, dof);
        ph[k] = bh;
        pl[k] = bl;
        ph_y  += ((uint32_t)st->h_hf[k] * bh) >> 6;
        ph_ph += (bh * bh) >> 6;
        pl_y  += ((uint32_t)st->h_lf[k] * bl) >> 6;
        pl_pl += (bl * bl) >> 6;
    }

    uint32_t a_hf = ph_y / ph_ph;
    uint32_t a_lf = pl_y / pl_pl;
    if (a_hf > 32000u) a_hf = 32000u;
    if (a_lf > 32000u) a_lf = 32000u;

    uint32_t cost = 0u;
    for (uint8_t k = 0u; k < st->h_n; k++) {
        int32_t pred_h = (int32_t)((a_hf * ph[k]) >> 10);
        int32_t pred_l = (int32_t)((a_lf * pl[k]) >> 10);
        int32_t rh = (int32_t)st->h_hf[k] - pred_h;
        int32_t rl = (int32_t)st->h_lf[k] - pred_l;
        uint32_t rh_s = (uint32_t)(i32_abs(rh) >> 4);
        uint32_t rl_s = (uint32_t)(i32_abs(rl) >> 4);
        if (rh_s > 512u) rh_s = 512u;
        if (rl_s > 512u) rl_s = 512u;
        cost += (rh_s * rh_s) + ((rl_s * rl_s) >> 1);

        /* Cauchy-bounded hardware DFD residual: saturates background jumps */
        if (st->h_dfd_w[k] > 0u) {
            int32_t s_star = s_now - v_spf * (int32_t)k;
            int32_t de = i32_abs(s_star - st->h_dfd_tgt[k]);
            int32_t dz = dof >> 1;
            if (de > dz) {
                uint32_t rd = (uint32_t)((de - dz) * 16) / (uint32_t)dof;
                if (rd > 256u) rd = 256u;
                uint32_t rd2 = rd * rd;
                uint32_t c_dfd = (rd2 * (uint32_t)st->h_dfd_w[k]) / (128u + (rd2 >> 1));
                cost += c_dfd;
            }
        }
    }

    /* Gentle quadratic kinematic continuity prior */
    int32_t s_pred = st->s_hat + st->v_hat_spf;
    uint32_t ds = (uint32_t)i32_abs(s_now - s_pred) / (uint32_t)dof;
    uint32_t dv = (uint32_t)i32_abs(v_spf - st->v_hat_spf) / (uint32_t)dof;
    if (ds > 64u) ds = 64u;
    if (dv > 64u) dv = 64u;
    cost += (ds * ds * 4u) + (dv * dv * 2u);
    return cost;
}

static void afnx_reset_estimator(void) {
    s_mhe.inited         = 0u;
    s_mhe.h_n            = 0u;
    s_mhe.st             = AFNX_ST_PASS;
    s_mhe.lock_frames    = 0u;
    s_mhe.dfd_div_streak = 0u;
    s_mhe.drive_streak   = 0u;
    s_mhe.yield_frames   = 0u;
    s_mhe.v_hat_spf      = 0;
    s_mhe.c_peak         = 0u;
    s_mhe.prev_roi_h     = 0u;
}

/* ============================================================================
 * Verified Real-Hardware Observation Reader (49-Zone ISP + DFD + Bus)
 * ============================================================================ */
static void afnx_read_obs(AfnxObs *obs, int32_t enc_pos, int32_t lo, int32_t hi, uint8_t main_st) {
    obs->enc_pos      = enc_pos;
    obs->lo_lim       = lo;
    obs->hi_lim       = hi;
    obs->main_st      = main_st;
    obs->hw_vmax      = s5_mmio_rd32(VA_AF_CTX + 0x10u);
    obs->focal_mm     = s5_mmio_rd16(VA_AF_CTX + 0x548u);
    obs->av_raw       = s5_mmio_rd16(VA_AF_BUS + 0x994u);
    obs->stock_req    = afnx_rd8(VA_AF_CTX + 0x54Bu);
    obs->stock_tgt    = (int32_t)s5_mmio_rd32(VA_AF_CTX + 0x564u);
    obs->stock_spd    = s5_mmio_rd32(VA_AF_CTX + 0x0Cu);
    obs->wob_ready    = (s5_mmio_rd16(VA_AF_WOBBLE + 0x0Au) != 0u) ? 1u : 0u;
    obs->roi_w        = s5_mmio_rd16(VA_AF_MAIN_SM + 0x6Cu);
    obs->roi_h        = s5_mmio_rd16(VA_AF_MAIN_SM + 0x6Eu);

    if (obs->hw_vmax < 15000u || obs->hw_vmax > 250000u)
        obs->hw_vmax = 80000u;

    /* Aggregate active zones from 0x08B26450 (49 x 0x248 B) */
    uint32_t best_c = 0u;
    uint32_t sum_hf = 0u, sum_lf = 0u, sum_c = 0u;
    uint8_t  act_n  = 0u;
    int32_t  best_dfd = enc_pos;
    uint32_t best_span = 0xFFFFFFFFu;
    uint8_t  dfd_ok = 0u;

    for (uint32_t z = 0u; z < AF_ZONE_COUNT; z++) {
        uint32_t zb = VA_AF_49ZONE + z * AF_ZONE_STRIDE;
        uint32_t act = s5_mmio_rd32(zb + 0x244u);
        if (!act) continue;

        uint16_t b0 = s5_mmio_rd16(zb + 0x22u);
        uint16_t b1 = s5_mmio_rd16(zb + 0xB6u);
        uint32_t c1 = s5_mmio_rd32(zb + 0x1FCu);
        if (c1 > 65535u) c1 = 65535u;

        sum_hf += (uint32_t)b0;
        sum_lf += (uint32_t)b1;
        sum_c  += c1;
        if (c1 > best_c) best_c = c1;
        act_n++;

        /* Per-zone hardware DFD target + confidence interval [+0x224, +0x228] */
        int32_t dt  = (int32_t)s5_mmio_rd32(zb + 0x220u);
        int32_t dlo = (int32_t)s5_mmio_rd32(zb + 0x224u);
        int32_t dhi = (int32_t)s5_mmio_rd32(zb + 0x228u);
        if (dt >= lo && dt <= hi && dlo >= lo - 4000 && dhi <= hi + 4000) {
            uint32_t sp = (uint32_t)i32_abs(dhi - dlo);
            /* Prefer tightest valid confidence interval (span > 0 means DFD ran) */
            if (sp > 0u && sp < best_span) {
                best_span = sp;
                best_dfd  = dt;
                dfd_ok    = 1u;
            } else if (!dfd_ok && dt != enc_pos) {
                best_span = 2400u;
                best_dfd  = dt;
                dfd_ok    = 1u;
            }
        }
    }

    if (act_n > 0u) {
        obs->hf_val       = (uint16_t)(sum_hf / (uint32_t)act_n);
        obs->lf_val       = (uint16_t)(sum_lf / (uint32_t)act_n);
        obs->c_now        = best_c > 0u ? best_c : (sum_c / (uint32_t)act_n);
        obs->active_zones = act_n;
    } else {
        /* Fallback to Zone 0 */
        obs->hf_val       = s5_mmio_rd16(VA_AF_49ZONE + 0x22u);
        obs->lf_val       = s5_mmio_rd16(VA_AF_49ZONE + 0xB6u);
        obs->c_now        = s5_mmio_rd32(VA_AF_49ZONE + 0x1FCu);
        if (obs->c_now > 65535u) obs->c_now = 65535u;
        obs->active_zones = 0u;
        int32_t dt0 = (int32_t)s5_mmio_rd32(VA_AF_49ZONE + 0x220u);
        int32_t dl0 = (int32_t)s5_mmio_rd32(VA_AF_49ZONE + 0x224u);
        int32_t dh0 = (int32_t)s5_mmio_rd32(VA_AF_49ZONE + 0x228u);
        if (dt0 >= lo && dt0 <= hi) {
            uint32_t sp0 = (uint32_t)i32_abs(dh0 - dl0);
            if (sp0 > 0u && sp0 < 12000u) {
                best_dfd  = dt0;
                best_span = sp0;
                dfd_ok    = 1u;
            }
        }
    }

    /* Cross-check stock's fused DFD target (+0x708) if 49-zone had no interval */
    if (!dfd_ok) {
        int32_t dfd708 = (int32_t)s5_mmio_rd32(VA_AF_CTX + 0x708u);
        if (dfd708 >= lo && dfd708 <= hi && dfd708 != enc_pos) {
            best_dfd  = dfd708;
            best_span = 2600u;
            dfd_ok    = 1u;
        }
    }

    /* Hardware DFD class check ([0x090C5D30 + 0x180] bit 0 = lens supports DFD) */
    uint8_t dfd_cap = (s5_mmio_rd32(VA_AF_BUS + 0x180u) & 1u) ? 1u : 0u;
    if (dfd_ok && dfd_cap) {
        obs->dfd_valid = 1u;
        obs->dfd_tgt   = i32_clamp(best_dfd, lo, hi);
        obs->dfd_span  = best_span;
        /* Convert DFD CI half-width into confidence 20..92 */
        int32_t conf = 94 - (int32_t)(best_span / 55u);
        obs->dfd_conf  = (uint8_t)i32_clamp(conf, 20, 92);
    } else {
        obs->dfd_valid = 0u;
        obs->dfd_tgt   = enc_pos;
        obs->dfd_span  = 0u;
        obs->dfd_conf  = 0u;
    }
}

/* ============================================================================
 * Core VP-MHE + Cauchy DFD Controller Step (Zero-FPU, ~40 us on Cortex-A7)
 * ============================================================================ */
static void afnx_vpmhe_step(const AfnxObs *obs, int dry_run,
                            uint8_t *out_req, int32_t *out_tgt, uint32_t *out_spd,
                            uint16_t *out_wob_amp, int16_t *out_wob_shf, uint8_t *out_wob_dir) {
    *out_req     = obs->stock_req;
    *out_tgt     = obs->stock_tgt;
    *out_spd     = obs->stock_spd;
    *out_wob_amp = 0u;
    *out_wob_shf = 0;
    *out_wob_dir = 0u;

    int32_t lo   = obs->lo_lim;
    int32_t hi   = obs->hi_lim;
    int32_t span = hi - lo;
    int32_t safe_lo = lo + 16;
    int32_t safe_hi = hi - 16;

    /* Style-dependent speed ceiling & gain */
    uint32_t style_vmax = 55000u;
    uint32_t spd_gain   = 28u;
    if (s_style == AFNX_STYLE_SPORT) {
        style_vmax = 78000u;
        spd_gain   = 42u;
    } else if (s_style == AFNX_STYLE_CINE) {
        style_vmax = 36000u;
        spd_gain   = 18u;
    }
    uint32_t vmax_cap = (obs->hw_vmax < style_vmax) ? obs->hw_vmax : style_vmax;
    if (vmax_cap < 12000u) vmax_cap = 12000u;

    /* Adaptive 1-DoF step width from encoder span & aperture (av_raw ~428 at f/1.8) */
    int32_t base_dof = i32_clamp(span / 85, 120, 900);
    if (obs->av_raw > 512u && obs->av_raw < 2560u) {
        /* Every +512 in av_raw = +2 stops = 2x wider DoF */
        int32_t mult_q8 = 256 + (int32_t)((obs->av_raw - 428u) >> 1);
        if (mult_q8 > 1024) mult_q8 = 1024;
        base_dof = (base_dof * mult_q8) >> 8;
    }
    int32_t dof = i32_clamp(base_dof, 120, 1200);

    uint32_t c_eff = obs->c_now;
    if (c_eff == 0u) c_eff = (uint32_t)obs->hf_val + ((uint32_t)obs->lf_val >> 1);

    if (!s_mhe.inited) {
        s_mhe.inited         = 1u;
        s_mhe.h_n            = 0u;
        s_mhe.s_hat          = obs->enc_pos;
        s_mhe.v_hat_spf      = 0;
        s_mhe.dof_st         = dof;
        s_mhe.prev_pos       = obs->enc_pos;
        s_mhe.prev_c         = c_eff;
        s_mhe.c_peak         = c_eff;
        s_mhe.prev_roi_h     = obs->roi_h;
        s_mhe.wob_dir        = 0u;
        s_mhe.lock_frames    = 0u;
        s_mhe.dfd_div_streak = 0u;
        s_mhe.drive_streak   = 0u;
        s_mhe.yield_frames   = 0u;
        s_mhe.st             = AFNX_ST_TRACK;
    } else {
        s_mhe.dof_st = (s_mhe.dof_st * 3 + dof) >> 2;
    }

    /* Update adaptive peak contrast tracker (slow decay when scene changes) */
    if (c_eff > s_mhe.c_peak) {
        s_mhe.c_peak = c_eff;
    } else if (s_mhe.c_peak > 64u) {
        s_mhe.c_peak -= (s_mhe.c_peak >> 7); /* ~0.8%/frame decay */
    }

    /* Optional ROI/CDNN scale-looming radial velocity prior */
    int32_t v_loom_spf = 0;
    if (obs->roi_h >= 16u && s_mhe.prev_roi_h >= 16u) {
        int32_t dh = (int32_t)obs->roi_h - (int32_t)s_mhe.prev_roi_h;
        if (dh != 0 && i32_abs(dh) * 4 < (int32_t)s_mhe.prev_roi_h) {
            int32_t dist_far = obs->enc_pos - lo;
            v_loom_spf = i32_clamp((dist_far * dh) / (int32_t)s_mhe.prev_roi_h, -600, 600);
        }
    }
    s_mhe.prev_roi_h = obs->roi_h;

    /* Shift VP-MHE sliding window */
    for (int k = (int)AFNX_MHE_WIN - 1; k > 0; k--) {
        s_mhe.h_s[k]       = s_mhe.h_s[k - 1];
        s_mhe.h_hf[k]      = s_mhe.h_hf[k - 1];
        s_mhe.h_lf[k]      = s_mhe.h_lf[k - 1];
        s_mhe.h_dfd_tgt[k] = s_mhe.h_dfd_tgt[k - 1];
        s_mhe.h_dfd_w[k]   = s_mhe.h_dfd_w[k - 1];
    }
    s_mhe.h_s[0]  = obs->enc_pos;
    s_mhe.h_hf[0] = obs->hf_val;
    s_mhe.h_lf[0] = obs->lf_val;
    if (obs->dfd_valid && obs->dfd_conf >= 30u) {
        s_mhe.h_dfd_tgt[0] = obs->dfd_tgt;
        s_mhe.h_dfd_w[0]   = obs->dfd_conf;
    } else {
        s_mhe.h_dfd_tgt[0] = obs->enc_pos;
        s_mhe.h_dfd_w[0]   = 0u;
    }
    if (s_mhe.h_n < AFNX_MHE_WIN) s_mhe.h_n++;

    /* 2D VP-MHE search over (s_now, v_spf) */
    int32_t s_pred = i32_clamp(s_mhe.s_hat + s_mhe.v_hat_spf, safe_lo, safe_hi);
    int32_t best_s = s_pred;
    int32_t best_v = s_mhe.v_hat_spf;
    if (s_mhe.h_n >= 3u) {
        static const int8_t ds_k[5] = { -3, -1, 0, 1, 3 };
        static const int8_t dv_k[3] = { -1, 0, 1 };
        uint32_t best_cost = 0xFFFFFFFFu;
        int32_t step_s = s_mhe.dof_st;
        int32_t step_v = s_mhe.dof_st >> 1;
        for (int i = 0; i < 5; i++) {
            int32_t sc = i32_clamp(s_pred + (int32_t)ds_k[i] * step_s, safe_lo, safe_hi);
            for (int j = 0; j < 3; j++) {
                int32_t vc = i32_clamp(s_mhe.v_hat_spf + (int32_t)dv_k[j] * step_v, -1600, 1600);
                uint32_t c = eval_vpmhe_cost(&s_mhe, sc, vc);
                if (c < best_cost) { best_cost = c; best_s = sc; best_v = vc; }
            }
        }
        /* Direct hardware DFD jump hypothesis inside VP-MHE */
        if (s_mhe.h_dfd_w[0] >= 35u) {
            int32_t dcand = i32_clamp(obs->dfd_tgt, safe_lo, safe_hi);
            uint32_t c = eval_vpmhe_cost(&s_mhe, dcand, 0);
            if (c < best_cost) { best_cost = c; best_s = dcand; best_v = 0; }
            /* Moving DFD hypothesis (preserving current velocity) */
            if (s_mhe.v_hat_spf != 0) {
                uint32_t cm = eval_vpmhe_cost(&s_mhe, dcand, s_mhe.v_hat_spf);
                if (cm < best_cost) { best_cost = cm; best_s = dcand; best_v = s_mhe.v_hat_spf; }
            }
        }
        /* Scale-looming velocity hypothesis */
        if (v_loom_spf != 0) {
            int32_t slm = i32_clamp(s_mhe.s_hat + v_loom_spf, safe_lo, safe_hi);
            uint32_t cl = eval_vpmhe_cost(&s_mhe, slm, v_loom_spf);
            if (cl < best_cost) { best_cost = cl; best_s = slm; best_v = v_loom_spf; }
        }
        s_mhe.s_hat     = (s_pred + best_s) >> 1;
        s_mhe.v_hat_spf = (s_mhe.v_hat_spf * 2 + best_v) / 3;
    } else {
        s_mhe.s_hat = (s_mhe.h_dfd_w[0] > 0u) ? i32_clamp(obs->dfd_tgt, safe_lo, safe_hi) : obs->enc_pos;
    }

    /* Watchdog yield back to stock if prolonged drive failed to recover contrast */
    if (s_mhe.yield_frames > 0u) {
        s_mhe.yield_frames--;
        s_mhe.st = AFNX_ST_PASS;
        s_mhe.prev_pos = obs->enc_pos;
        s_mhe.prev_c   = c_eff;
        return;
    }

    /* Fuse VP-MHE + Hardware DFD with 1.5-frame optical-lag lead compensation */
    int32_t s_fused = s_mhe.s_hat;
    if (obs->dfd_valid && obs->dfd_conf >= 45u) {
        int32_t dfd_err = obs->dfd_tgt - obs->enc_pos;
        if (i32_abs(dfd_err) > (s_mhe.dof_st * 2)) {
            /* Large defocus jump: trust hardware DFD strongly to smash S2 crawl */
            s_fused = (obs->dfd_tgt * 3 + s_mhe.s_hat) >> 2;
        } else {
            /* Near focus: blend DFD with smooth VP-MHE trajectory */
            s_fused = (obs->dfd_tgt + s_mhe.s_hat) >> 1;
        }
    }
    int32_t s_lead = i32_clamp(s_fused + s_mhe.v_hat_spf + (s_mhe.v_hat_spf >> 1), safe_lo, safe_hi);
    int32_t err    = s_lead - obs->enc_pos;
    int32_t aerr   = i32_abs(err);
    int32_t avel   = i32_abs(s_mhe.v_hat_spf);

    /* Track persistent DFD divergence for clean lock wake-up (rejects 1-frame spikes) */
    int32_t dfd_gap = obs->dfd_valid ? i32_abs(obs->dfd_tgt - obs->enc_pos) : 0;
    if (obs->dfd_valid && obs->dfd_conf >= 45u && dfd_gap > ((s_mhe.dof_st * 5) >> 2)) {
        if (s_mhe.dfd_div_streak < 16u) s_mhe.dfd_div_streak++;
    } else {
        s_mhe.dfd_div_streak = 0u;
    }

    /* Contrast health relative to recent peak */
    int contrast_good = (s_mhe.c_peak < 200u) || (c_eff * 100u >= s_mhe.c_peak * 86u);
    int contrast_lost = (s_mhe.c_peak >= 300u) && (c_eff * 100u < s_mhe.c_peak * 78u);

    /* State decision: LOCK (Zero-Breath) vs SLEW (Fast 0x1D) vs TRACK (Pred 0x1D) vs PROBE (0x1E) */
    uint8_t  cmd_req  = AF_REQ_HOLD;
    int32_t  cmd_tgt  = s_lead;
    uint32_t cmd_spd  = 0u;
    uint16_t wob_amp  = 0u;
    int16_t  wob_shf  = 0;
    uint8_t  wob_dir  = 0u;
    uint8_t  next_st  = s_mhe.st;

    int in_lock_band = (aerr <= (s_mhe.dof_st >> 1)) && (avel <= (s_mhe.dof_st / 6)) &&
                       contrast_good && (s_mhe.dfd_div_streak < 2u);

    if (in_lock_band) {
        next_st = AFNX_ST_LOCK;
        s_mhe.drive_streak = 0u;
        if (s_mhe.lock_frames == 0u && i32_abs(obs->enc_pos - s_mhe.prev_pos) > 25) {
            /* Single crisp brake frame when settling from motion */
            cmd_req = AF_REQ_STOP_22;
        } else {
            /* Zero-Breath Hold: stops Panasonic's static wobble pumping completely */
            cmd_req = AF_REQ_HOLD;
        }
        if (s_mhe.lock_frames < 255u) s_mhe.lock_frames++;
    } else if (aerr > (s_mhe.dof_st * 2) && (obs->dfd_valid || contrast_lost || avel > (s_mhe.dof_st >> 2))) {
        /* Full-Speed Predictive Slew (eliminates Stock S2 crawl & 17.8k speed throttle!) */
        next_st = AFNX_ST_SLEW;
        s_mhe.lock_frames = 0u;
        uint32_t spd = (uint32_t)aerr * spd_gain + (uint32_t)avel * 35u;
        cmd_spd = u32_clamp(spd, 12000u, vmax_cap);
        cmd_req = AF_REQ_SPEED_1D;
        cmd_tgt = s_lead;
        s_mhe.drive_streak++;
    } else if (aerr > (s_mhe.dof_st >> 2) || avel > (s_mhe.dof_st / 6)) {
        /* Smooth Velocity-Matched Predictive Tracking */
        next_st = AFNX_ST_TRACK;
        s_mhe.lock_frames = 0u;
        uint32_t spd = (uint32_t)aerr * (spd_gain >> 1) + (uint32_t)avel * 50u;
        cmd_spd = u32_clamp(spd, 6000u, vmax_cap);
        cmd_req = AF_REQ_SPEED_1D;
        cmd_tgt = s_lead;
        s_mhe.drive_streak++;
    } else if (!obs->dfd_valid && contrast_lost && obs->wob_ready) {
        /* Bounded Micro-Probe when DFD unavailable (3rd-party lens or featureless wake) */
        next_st = AFNX_ST_PROBE;
        s_mhe.lock_frames = 0u;
        int32_t shf = i32_clamp(err, -260, 260);
        if (shf == 0) {
            int32_t ds = obs->enc_pos - s_mhe.prev_pos;
            int32_t dc = (int32_t)c_eff - (int32_t)s_mhe.prev_c;
            if (ds != 0 && i32_abs(dc) > 40)
                shf = (((dc > 0) == (ds > 0)) ? 110 : -110);
        }
        wob_amp = (uint16_t)i32_clamp(s_mhe.dof_st / 3, 55, 220);
        wob_shf = (int16_t)shf;
        wob_dir = s_mhe.wob_dir;
        s_mhe.wob_dir ^= 1u;
        cmd_req = AF_REQ_WOBBLE_1E;
        s_mhe.drive_streak++;
    } else {
        /* Ambiguous transitional frame -> hold cleanly */
        next_st = AFNX_ST_LOCK;
        cmd_req = AF_REQ_HOLD;
    }

    /* Watchdog: if driving > 45 frames (~0.75 s) without contrast recovery, yield briefly to stock */
    if (s_mhe.drive_streak > 45u && contrast_lost && aerr > (s_mhe.dof_st * 3)) {
        s_mhe.drive_streak = 0u;
        s_mhe.yield_frames = 12u;
        s_mhe.st           = AFNX_ST_PASS;
        s_mhe.prev_pos     = obs->enc_pos;
        s_mhe.prev_c       = c_eff;
        return;
    }

    s_mhe.st       = next_st;
    s_mhe.prev_pos = obs->enc_pos;
    s_mhe.prev_c   = c_eff;

    if (!dry_run) {
        *out_req     = cmd_req;
        *out_tgt     = cmd_tgt;
        *out_spd     = cmd_spd;
        *out_wob_amp = wob_amp;
        *out_wob_shf = wob_shf;
        *out_wob_dir = wob_dir;
    }
}

/* ============================================================================
 * Hook Handler @ 0x06612DEE (BL 0x0661143E)
 * ============================================================================ */
static int afcnxt_stage_hook(uint32_t r0_rec_mode) {
    s_total_ticks++;

    if (s_deinited || !s_enable) {
        s_last_st = AFNX_ST_PASS;
        return s_next_stage ? s_next_stage(r0_rec_mode) : 0;
    }

    /* Never interfere while Luminol panel is open or during Playback/Auto-Review ([0x08AA0CA7] == 2) */
    if ((s_api && s_api->ui_is_open && s_api->ui_is_open()) ||
        afnx_rd8(0x08AA0CA7u) == 2u) {
        afnx_reset_estimator();
        s_last_st = AFNX_ST_PASS;
        return s_next_stage ? s_next_stage(r0_rec_mode) : 0;
    }

    /* Hardware readiness & strict AF-S / MF isolation gates */
    uint32_t inhibit = s5_mmio_rd32(VA_AF_BUS + 0x49Cu);
    uint8_t  lmode   = afnx_rd8(VA_AF_BUS + 0x400u);
    uint16_t flg6de  = s5_mmio_rd16(VA_AF_CTX + 0x6DEu);
    uint8_t  main_st = afnx_rd8(VA_AF_MAIN_SM);

    if (inhibit != 0u || lmode < 5u || lmode > 8u || (flg6de & 0x0010u) != 0u ||
        main_st == 0u || main_st > 4u) {
        afnx_reset_estimator();
        s_last_st   = AFNX_ST_PASS;
        s_last_m_st = main_st;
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
        afnx_reset_estimator();
        s_last_st   = AFNX_ST_PASS;
        s_last_m_st = main_st;
        return s_next_stage ? s_next_stage(r0_rec_mode) : 0;
    }

    /* Validate lens mechanical encoder limits before touching anything */
    int32_t lim_a   = (int32_t)s5_mmio_rd32(VA_AF_CTX + 0x20u);
    int32_t lim_b   = (int32_t)s5_mmio_rd32(VA_AF_CTX + 0x24u);
    int32_t lo      = (lim_a < lim_b) ? lim_a : lim_b;
    int32_t hi      = (lim_a > lim_b) ? lim_a : lim_b;
    int32_t enc_pos = (int32_t)s5_mmio_rd32(VA_AF_BUS + 0x4B0u);

    if (hi - lo < 500 || enc_pos < lo - 2000 || enc_pos > hi + 2000) {
        afnx_reset_estimator();
        s_last_st = AFNX_ST_PASS;
        return s_next_stage ? s_next_stage(r0_rec_mode) : 0;
    }

    /* Read live 49-zone ISP stats + DFD + bus state */
    AfnxObs obs;
    afnx_read_obs(&obs, enc_pos, lo, hi, main_st);

    uint8_t  out_req = obs.stock_req;
    int32_t  out_tgt = obs.stock_tgt;
    uint32_t out_spd = obs.stock_spd;
    uint16_t wob_amp = 0u;
    int16_t  wob_shf = 0;
    uint8_t  wob_dir = 0u;

    afnx_vpmhe_step(&obs, dry_run, &out_req, &out_tgt, &out_spd, &wob_amp, &wob_shf, &wob_dir);
    s_ctrl_ticks++;

    /* Apply command override into verified stock RAM fields right before 0x0661143E */
    if (!dry_run && s_mhe.st != AFNX_ST_PASS) {
        int32_t safe_tgt = i32_clamp(out_tgt, lo + 16, hi - 16);
        if (out_req == AF_REQ_SPEED_1D) {
            s5_mmio_wr32(VA_AF_CTX + 0x564u, (uint32_t)safe_tgt);
            s5_mmio_wr32(VA_AF_CTX + 0x0Cu, out_spd);
            afnx_wr8(VA_AF_CTX + 0x54Bu, AF_REQ_SPEED_1D);
        } else if (out_req == AF_REQ_ABS_1C) {
            s5_mmio_wr32(VA_AF_CTX + 0x564u, (uint32_t)safe_tgt);
            afnx_wr8(VA_AF_CTX + 0x54Bu, AF_REQ_ABS_1C);
        } else if (out_req == AF_REQ_WOBBLE_1E && obs.wob_ready) {
            s5_mmio_wr16(VA_AF_WOBBLE + 0x00u, wob_amp);
            s5_mmio_wr16(VA_AF_WOBBLE + 0x04u, (uint16_t)wob_shf);
            afnx_wr8(VA_AF_WOBBLE + 0x10u, wob_dir);
            afnx_wr8(VA_AF_CTX + 0x54Bu, AF_REQ_WOBBLE_1E);
        } else if (out_req == AF_REQ_STOP_22) {
            afnx_wr8(VA_AF_CTX + 0x54Bu, AF_REQ_STOP_22);
        } else {
            afnx_wr8(VA_AF_CTX + 0x54Bu, AF_REQ_HOLD);
        }
        s_ovr_ticks++;
    }

    /* Update live UI/HUD snapshot & DevLink telemetry ring buffer */
    s_last_st    = dry_run ? AFNX_ST_PASS : s_mhe.st;
    s_last_req   = out_req;
    s_last_zones = obs.active_zones;
    s_last_m_st  = main_st;
    s_last_enc   = enc_pos;
    s_last_tgt   = out_tgt;
    s_last_dfd   = obs.dfd_valid ? obs.dfd_tgt : enc_pos;
    s_last_spd   = out_spd;
    s_last_c     = obs.c_now;
    s_last_span  = obs.dfd_span;

    uint32_t idx = s_ring.write_idx & (AFNX_RING_LEN - 1u);
    AfnxTraceRec *r = &s_ring.recs[idx];
    r->tick      = s_total_ticks;
    r->enc_pos   = enc_pos;
    r->tgt_pos   = out_tgt;
    r->dfd_pos   = obs.dfd_valid ? obs.dfd_tgt : 0;
    r->cmd_spd   = out_spd;
    r->c_now     = (uint16_t)(obs.c_now > 65535u ? 65535u : obs.c_now);
    r->hf_val    = obs.hf_val;
    r->lf_val    = obs.lf_val;
    r->v_hat_spf = (int16_t)i32_clamp(s_mhe.v_hat_spf, -32000, 32000);
    r->main_st   = main_st;
    r->afnx_st   = s_mhe.st;
    r->stock_req = obs.stock_req;
    r->out_req   = out_req;
    s_ring.write_idx++;

    return s_next_stage ? s_next_stage(r0_rec_mode) : 0;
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
static const char *st_tag(uint8_t st, int dry_run) {
    if (dry_run) return "OBS";
    switch (st) {
        case AFNX_ST_LOCK:  return "LCK";
        case AFNX_ST_TRACK: return "TRK";
        case AFNX_ST_SLEW:  return "SLW";
        case AFNX_ST_PROBE: return "PRB";
        default:            return "PAS";
    }
}

static uint8_t st_color(uint8_t st, int dry_run) {
    if (dry_run) return S5_UI_COL_WHITE;
    switch (st) {
        case AFNX_ST_LOCK:  return S5_UI_COL_GREEN;
        case AFNX_ST_TRACK: return S5_UI_COL_CYAN;
        case AFNX_ST_SLEW:  return S5_UI_COL_AMBER;
        case AFNX_ST_PROBE: return S5_UI_COL_AMBER;
        default:            return S5_UI_COL_MUTED;
    }
}

static void afcnxt_hud_render(void *ctx, int32_t surf_w, int32_t surf_h) {
    (void)ctx;
    if (!s_api || !s_show_hud || !s_enable || s_deinited) return;
    if (s_api->ui_is_open && s_api->ui_is_open()) return;
    if (s_api->is_live_shooting_view && !s_api->is_live_shooting_view()) return;

    char line[72];
    uint32_t pos = 0u;
    int dry = (s_mode == AFNX_MODE_TELEMETRY);
    line[0] = '\0';

    s5_str_append(line, &pos, (uint32_t)sizeof(line), "AF-NXT [");
    s5_str_append(line, &pos, (uint32_t)sizeof(line), st_tag(s_last_st, dry));
    s5_str_append(line, &pos, (uint32_t)sizeof(line), "] P:");
    s5_str_append_i32(line, &pos, (uint32_t)sizeof(line), s_last_enc);
    s5_str_append(line, &pos, (uint32_t)sizeof(line), " T:");
    s5_str_append_i32(line, &pos, (uint32_t)sizeof(line), s_last_tgt);
    s5_str_append(line, &pos, (uint32_t)sizeof(line), " V:");
    s5_str_append_u32(line, &pos, (uint32_t)sizeof(line), s_last_spd / 1000u);
    s5_str_append(line, &pos, (uint32_t)sizeof(line), "k C:");
    s5_str_append_u32(line, &pos, (uint32_t)sizeof(line), s_last_c);

    int32_t tw = s_api->gfx_measure_text ? s_api->gfx_measure_text(1u, line) : 340;
    int32_t bw = tw + 24;
    int32_t bh = 30;
    int32_t bx = (surf_w - bw) / 2;
    int32_t by = surf_h - 46;
    if (bx < 8) bx = 8;
    if (by < 8) by = 8;

    s_api->gfx_fill_rrect(bx, by, bw, bh, 6, 0x000000B8u);
    s_api->gfx_draw_text(bx + 12, by + 6, 1u, st_color(s_last_st, dry), line);
}

/* ============================================================================
 * Luminol Declarative UI Callbacks
 * ============================================================================ */
static int32_t ui_get_i32(void *ctx) { return *(int32_t *)ctx; }

static void ui_set_enable(void *ctx, int32_t v) {
    *(int32_t *)ctx = v ? 1 : 0;
    if (!v) afnx_reset_estimator();
    if (s_api && s_hud_handle >= 0)
        (void)s_api->ui_set_hud_visible(s_hud_handle, (s_enable && s_show_hud) ? 1 : 0);
}

static void ui_set_mode(void *ctx, int32_t v) {
    if (v < 0) v = 0;
    if (v > 2) v = 2;
    *(int32_t *)ctx = v;
    afnx_reset_estimator();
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
    s5_str_append(buf, &pos, cap, st_tag(s_last_st, s_mode == AFNX_MODE_TELEMETRY));
    s5_str_append(buf, &pos, cap, " M");
    s5_str_append_u32(buf, &pos, cap, s_last_m_st);
    s5_str_append(buf, &pos, cap, " P:");
    s5_str_append_i32(buf, &pos, cap, s_last_enc);
    s5_str_append(buf, &pos, cap, " O:");
    s5_str_append_u32(buf, &pos, cap, s_ovr_ticks);
}

static void ui_fmt_sensor(void *ctx, char *buf, uint32_t cap) {
    (void)ctx;
    uint32_t pos = 0u;
    if (!buf || cap < 8u) return;
    buf[0] = '\0';
    s5_str_append(buf, &pos, cap, "C:");
    s5_str_append_u32(buf, &pos, cap, s_last_c);
    s5_str_append(buf, &pos, cap, " D:");
    s5_str_append_i32(buf, &pos, cap, s_last_dfd - s_last_enc);
    s5_str_append(buf, &pos, cap, " Z:");
    s5_str_append_u32(buf, &pos, cap, s_last_zones);
    s5_str_append(buf, &pos, cap, " R:");
    s5_str_append_u32(buf, &pos, cap, s_last_req);
}

static void ui_act_reset(void *ctx) {
    (void)ctx;
    afnx_reset_estimator();
    s_total_ticks  = 0u;
    s_ctrl_ticks   = 0u;
    s_ovr_ticks    = 0u;
    s_ring.write_idx = 0u;
    if (s_api) {
        s_api->ui_invalidate();
        s_api->ui_toast("AF-C VP-MHE 状态与遥测已重置", 1500u);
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

    afnx_reset_estimator();
    s_ring.magic     = AFNX_RING_MAGIC;
    s_ring.version   = 1u;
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
        "标准(55k)",
        "运动极速(78k)",
        "电影柔顺(36k)",
    };

    static const S5UiItemSpec items[7] = {
        {
            .plugin_fourcc = FOURCC_AFNX, .item_id = 1u, .kind = S5_UI_TOGGLE,
            .flags = S5_UI_FLAG_PERSIST | S5_UI_FLAG_HIGHLIGHT_ON,
            .label = "VP-MHE追焦增强",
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
            .label = "对比度与DFD",
            .format_val = ui_fmt_sensor,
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
    api->log_str("[afcnxt] VP-MHE + Cauchy DFD AF-C ready @ 0x06612DEE\n");
    return 0;
}
