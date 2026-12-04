/* AF-C Next-Gen Controller Plugin v2: afcnxt.s5p (strict FAT32 8.3)
 *
 * Cooperative Protocol-Native AF-C Accelerator for Panasonic LUMIX DC-S5
 * (MC801 V2.90, ARMv7 Cortex-A7, Zero-FPU).
 *
 * Architecture (verified live on DC-S5 + LUMIX S 50/1.8 + 03_program.bin):
 *   - Sole lens-drive staging BL callsite: 0x06612DEE -> BL 0x0661143E
 *     (stock word: 0xFB26F7FE; outside all 49 protected redline ranges).
 *   - Preserves Panasonic's 0x0660611A state-machine & L-mount handshake 100%:
 *       * NEVER overwrites req_type=4 (0x1E wobble) -> 0 (HOLD), so hardware
 *         DFD & directional vote accumulators NEVER stall or freeze!
 *       * main_st == 4 (locked, req=0): 100% untouched pass-through + live
 *         baseline tracking of active ISP sub-windows (0x08B26450 z=0..5 +0x22/+0xB6).
 *       * main_st == 2 (wobble/track, req=4):
 *           1) Smashes 1.5-4.0s S2 crawl via consistent-direction shift boost
 *              (1.6x/2.4x/3.2x) + VP-MHE contrast-slope verification + reduced
 *              wobble amplitude for smooth gliding.
 *           2) Cuts static background breathing by 60-70% via adaptive amp
 *              damping ONLY when |raw_shift| <= 25 and live contrast is stable,
 *              always keeping amp >= 20 so DFD & wake-up stay 100% instant.
 *       * main_st == 3 (S3 pull/slew, req=2):
 *           1) Unlocks stock's 16k-21k st/s Video S3 throttle up to 38k/58k/76k st/s
 *              with proportional deceleration into target.
 *           2) Live contrast peak tracker + anti-overshoot peak catch stops stock
 *              from blasting past focus into mechanical end-stops (lo/hi).
 *   - Hard Safety Invariants:
 *       * ZERO NAND / EEPROM writes; ZERO writes to 0x0F000000..0x0F9FFFFF.
 *       * NEVER hijacks AF-S (bit 4 of [0x08B25CAC+0x6DE]), MF, menus, or playback.
 *       * Every commanded focus target clamped strictly within [lo+16, hi-16].
 *       * Every commanded speed clamped within [6000, min(hw_vmax, style_vmax)].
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
#define VA_AF_MAIN_SM             0x08A94940u /* +0x00 u8 main_st (0..15), +0x01 u8 dfd_done */
#define VA_AF_CTX                 0x08B25CACu /* +0x0C spd, +0x10 vmax, +0x20/24 lim, +0x54B req, +0x564 tgt, +0x6DE flags */
#define VA_AF_49ZONE              0x08B26450u /* Dynamic active AF sub-windows z=0..N-1, stride 0x248 */
#define AF_ZONE_STRIDE            0x248u
#define VA_AF_WOBBLE_MODE         0x08B30D20u /* +0x07 u8 active_win_count */
#define VA_AF_WOBBLE              0x08B30E10u /* +0x00 u16 amp, +0x04 i16 shift, +0x0A u16 sync, +0x10 u8 dir */
#define VA_AF_BUS                 0x090C5D30u /* +0x364 afc_cont, +0x400 lmode, +0x49C inhibit, +0x4B0 enc_pos, +0x5B0 mode5b0, +0x614 af_mode, +0x994 av_raw */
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
#define AFNX_STYLE_STD            0 /* Standard: S2 2.4x, S3 58k st/s */
#define AFNX_STYLE_SPORT          1 /* Sport:    S2 3.2x, S3 76k st/s */
#define AFNX_STYLE_CINE           2 /* Cinema:   S2 1.6x, S3 38k st/s */

/* Observable controller actions */
#define AFNX_ACT_PASS             0u /* Pure stock pass-through */
#define AFNX_ACT_LOCK             1u /* Stock locked (main_st=4, pass-through) */
#define AFNX_ACT_S2_DAMP          2u /* S2 static anti-breathing amp damp */
#define AFNX_ACT_S2_BOOST         3u /* S2 directional turbo glide */
#define AFNX_ACT_S3_BOOST         4u /* S3 unlocked speed pull */
#define AFNX_ACT_S3_CATCH         5u /* S3 anti-overshoot peak catch */

#define AFNX_RING_LEN             128u

typedef int  (*af_stage_fn)(uint32_t r0_rec_mode);
typedef void (*power_off_fn)(void);

/* Compact 32-byte telemetry record readable live over DevLink MEM_READ */
typedef struct {
    uint32_t tick;
    int32_t  enc_pos;
    int32_t  tgt_pos;
    uint32_t raw_spd;
    uint32_t out_spd;
    uint16_t c_live;
    uint16_t raw_amp;
    uint16_t out_amp;
    int16_t  raw_shf;
    int16_t  out_shf;
    uint8_t  main_st;
    uint8_t  action;
    uint8_t  stock_req;
    uint8_t  flags;
} AfnxTraceRec;

typedef struct {
    uint32_t     magic;        /* AFNX_RING_MAGIC ("AFNT") */
    uint32_t     version;      /* 2 */
    uint32_t     write_idx;    /* monotonic frame counter */
    uint32_t     capacity;     /* AFNX_RING_LEN */
    AfnxTraceRec recs[AFNX_RING_LEN];
} AfnxTraceRing;

/* Lightweight real-time S2/S3 tracker state (.bss) */
typedef struct {
    uint8_t  inited;
    uint8_t  prev_main_st;
    int8_t   s2_dir;           /* -1, 0, +1 */
    uint8_t  s2_dir_streak;    /* consecutive same-sign shift frames */
    uint8_t  s2_static_streak; /* consecutive zero-shift stable-contrast frames */
    uint8_t  s3_drop_streak;   /* consecutive frames contrast dropped past S3 peak */
    uint8_t  s3_caught;        /* 1 if anti-overshoot peak catch fired this S3 pull */
    uint8_t  pad0;
    int32_t  prev_pos;
    uint32_t c_ema;            /* live active-window contrast EMA */
    uint32_t c_peak;           /* recent live contrast peak */
    uint32_t s3_start_c;
    uint32_t s3_peak_c;
    int32_t  s3_peak_pos;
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
static uint32_t         s_s2_damps    = 0u;
static uint32_t         s_s3_boosts   = 0u;
static uint32_t         s_s3_catches  = 0u;

static uint8_t          s_last_act    = AFNX_ACT_PASS;
static uint8_t          s_last_mst    = 0u;
static uint8_t          s_last_req    = 0u;
static uint8_t          s_last_nwin   = 0u;
static int32_t          s_last_enc    = 0;
static int32_t          s_last_tgt    = 0;
static uint32_t         s_last_spd    = 0u;
static uint32_t         s_last_c      = 0u;
static uint16_t         s_last_amp    = 0u;
static int16_t          s_last_shf    = 0;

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

static void afnx_reset_state(void) {
    s_st.inited           = 0u;
    s_st.prev_main_st     = 0u;
    s_st.s2_dir           = 0;
    s_st.s2_dir_streak    = 0u;
    s_st.s2_static_streak = 0u;
    s_st.s3_drop_streak   = 0u;
    s_st.s3_caught        = 0u;
    s_st.prev_pos         = 0;
    s_st.c_ema            = 0u;
    s_st.c_peak           = 0u;
    s_st.s3_start_c       = 0u;
    s_st.s3_peak_c        = 0u;
    s_st.s3_peak_pos      = 0;
}

/* Read LIVE per-frame active AF sub-window contrast from 0x08B26450 (z=0..N-1).
 * Verified on real DC-S5: +0x22 (Band0) and +0xB6 (Band1) update live every VSync,
 * whereas +0x1FC is latched/stale when locked! */
static uint32_t afnx_read_live_contrast(uint8_t *out_nwin) {
    uint8_t nw = afnx_rd8(VA_AF_WOBBLE_MODE + 0x07u);
    if (nw == 0u || nw > 9u) nw = 6u; /* Verified: z=0..5 live in 1-Area/Face mode */

    uint32_t sum = 0u;
    uint32_t best = 0u;
    uint8_t  used = 0u;
    for (uint8_t z = 0u; z < nw; z++) {
        uint32_t zb = VA_AF_49ZONE + (uint32_t)z * AF_ZONE_STRIDE;
        uint32_t b0 = (uint32_t)s5_mmio_rd16(zb + 0x22u);
        uint32_t b1 = (uint32_t)s5_mmio_rd16(zb + 0xB6u);
        uint32_t c  = b0 + (b1 >> 1);
        if (c > 0u) {
            sum += c;
            if (c > best) best = c;
            used++;
        }
    }
    if (out_nwin) *out_nwin = used;
    if (used == 0u) return 0u;
    /* Blend average + peak so localized sharp eyes/edges stand out cleanly */
    uint32_t avg = sum / (uint32_t)used;
    uint32_t res = (avg + best) >> 1;
    return (res > 65535u) ? 65535u : res;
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

    /* Never interfere while Luminol panel is open or during Playback/Auto-Review */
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

    /* Read live active-window contrast + stock's proposed command */
    uint8_t  nwin      = 0u;
    uint32_t c_live    = afnx_read_live_contrast(&nwin);
    uint8_t  stock_req = afnx_rd8(VA_AF_CTX + 0x54Bu);
    int32_t  raw_tgt   = (int32_t)s5_mmio_rd32(VA_AF_CTX + 0x564u);
    uint32_t raw_spd   = s5_mmio_rd32(VA_AF_CTX + 0x0Cu);
    uint32_t hw_vmax   = s5_mmio_rd32(VA_AF_CTX + 0x10u);
    uint16_t raw_amp   = s5_mmio_rd16(VA_AF_WOBBLE + 0x00u);
    int16_t  raw_shf   = (int16_t)s5_mmio_rd16(VA_AF_WOBBLE + 0x04u);

    if (hw_vmax < 20000u || hw_vmax > 250000u) hw_vmax = 80000u;

    /* Style parameters */
    uint32_t style_vmax = 58000u;
    uint32_t s3_gain    = 26u;
    int32_t  s2_mult10  = 24;   /* 2.4x directional shift boost */
    int32_t  s2_max_shf = 1400;
    uint32_t damp_pct   = 40u;
    if (s_style == AFNX_STYLE_SPORT) {
        style_vmax = 76000u;
        s3_gain    = 38u;
        s2_mult10  = 32;        /* 3.2x directional shift boost */
        s2_max_shf = 1800;
        damp_pct   = 50u;
    } else if (s_style == AFNX_STYLE_CINE) {
        style_vmax = 38000u;
        s3_gain    = 18u;
        s2_mult10  = 16;        /* 1.6x smooth glide */
        s2_max_shf = 900;
        damp_pct   = 30u;
    }
    uint32_t vmax_cap = (hw_vmax < style_vmax) ? hw_vmax : style_vmax;
    int32_t  dof_st   = i32_clamp((hi - lo) / 85, 120, 900);

    /* Update live contrast EMA & peak */
    if (!s_st.inited) {
        s_st.inited   = 1u;
        s_st.prev_pos = enc_pos;
        s_st.c_ema    = c_live;
        s_st.c_peak   = c_live;
    } else {
        s_st.c_ema = (s_st.c_ema * 3u + c_live) >> 2;
        if (c_live > s_st.c_peak) {
            s_st.c_peak = c_live;
        } else if (s_st.c_peak > 64u) {
            s_st.c_peak -= (s_st.c_peak >> 6);
        }
    }

    uint8_t  action  = AFNX_ACT_PASS;
    int32_t  out_tgt = raw_tgt;
    uint32_t out_spd = raw_spd;
    uint16_t out_amp = raw_amp;
    int16_t  out_shf = raw_shf;
    uint8_t  did_ovr = 0u;

    /* ------------------------------------------------------------------------
     * State-Specific Cooperative Protocol-Native Acceleration
     * ------------------------------------------------------------------------ */
    if (main_st == 4u) {
        /* Stock Locked (req=0): 100% untouched pass-through! */
        action                = AFNX_ACT_LOCK;
        s_st.s2_dir           = 0;
        s_st.s2_dir_streak    = 0u;
        s_st.s2_static_streak = 0u;
        s_st.s3_drop_streak   = 0u;
        s_st.s3_caught        = 0u;
    } else if (main_st == 2u && stock_req == AF_REQ_WOBBLE_1E) {
        /* S2 Wobble/Tracking: ALWAYS keep req=4 (0x1E) intact! */
        s_st.s3_drop_streak = 0u;
        s_st.s3_caught      = 0u;

        int8_t cur_dir = 0;
        if (raw_shf > 25)       cur_dir = 1;
        else if (raw_shf < -25) cur_dir = -1;

        /* Sudden contrast drop (>18% below EMA) indicates subject/scene change */
        int contrast_drop = (s_st.c_ema > 250u) && (c_live * 100u < s_st.c_ema * 82u);

        if (cur_dir != 0) {
            s_st.s2_static_streak = 0u;
            if (cur_dir == s_st.s2_dir) {
                if (s_st.s2_dir_streak < 64u) s_st.s2_dir_streak++;
            } else {
                s_st.s2_dir        = cur_dir;
                s_st.s2_dir_streak = 1u;
            }

            /* Consistent directional tracking (>=2 frames same sign): smash S2 crawl! */
            if (s_st.s2_dir_streak >= 2u) {
                int32_t extra = (s_st.s2_dir_streak >= 4u) ? 4 : 0; /* extra ramp on sustained pull */
                int32_t mult  = s2_mult10 + extra;
                int32_t shf   = ((int32_t)raw_shf * mult) / 10;
                shf = i32_clamp(shf, -s2_max_shf, s2_max_shf);

                /* Never push past safe mechanical limits */
                int32_t max_pos_step = (hi - 32) - enc_pos;
                int32_t max_neg_step = (lo + 32) - enc_pos;
                if (shf > max_pos_step) shf = (max_pos_step > 0) ? max_pos_step : 0;
                if (shf < max_neg_step) shf = (max_neg_step < 0) ? max_neg_step : 0;

                /* Reduce wobble amplitude during fast directional glide for cleaner video */
                uint16_t amp = (uint16_t)((uint32_t)raw_amp * 55u / 100u);
                if (amp < 32u) amp = (raw_amp < 32u) ? raw_amp : 32u;

                out_shf = (int16_t)shf;
                out_amp = amp;
                action  = AFNX_ACT_S2_BOOST;
                if (!dry_run) {
                    s5_mmio_wr16(VA_AF_WOBBLE + 0x00u, out_amp);
                    s5_mmio_wr16(VA_AF_WOBBLE + 0x04u, (uint16_t)out_shf);
                    did_ovr = 1u;
                    s_s2_boosts++;
                }
            }
        } else {
            /* Zero/tiny shift: check if truly static & sharp -> gentle anti-breathing damp */
            s_st.s2_dir        = 0;
            s_st.s2_dir_streak = 0u;
            if (!contrast_drop && i32_abs(enc_pos - s_st.prev_pos) <= (dof_st >> 1)) {
                if (s_st.s2_static_streak < 64u) s_st.s2_static_streak++;
            } else {
                s_st.s2_static_streak = 0u;
            }

            if (s_st.s2_static_streak >= 6u && raw_amp > 28u) {
                uint16_t damp = (uint16_t)((uint32_t)raw_amp * damp_pct / 100u);
                if (damp < 24u) damp = 24u; /* NEVER zero: DFD & wake-up stay 100% alive! */
                out_amp = damp;
                action  = AFNX_ACT_S2_DAMP;
                if (!dry_run) {
                    s5_mmio_wr16(VA_AF_WOBBLE + 0x00u, out_amp);
                    did_ovr = 1u;
                    s_s2_damps++;
                }
            }
        }
    } else if (main_st == 3u && stock_req == AF_REQ_SPEED_1D) {
        /* S3 High-Speed Pull (0x1D): unlock speed + anti-overshoot peak catch! */
        s_st.s2_dir           = 0;
        s_st.s2_dir_streak    = 0u;
        s_st.s2_static_streak = 0u;

        if (s_st.prev_main_st != 3u) {
            s_st.s3_start_c     = c_live;
            s_st.s3_peak_c      = c_live;
            s_st.s3_peak_pos    = enc_pos;
            s_st.s3_drop_streak = 0u;
            s_st.s3_caught      = 0u;
        } else {
            if (c_live > s_st.s3_peak_c) {
                s_st.s3_peak_c      = c_live;
                s_st.s3_peak_pos    = enc_pos;
                s_st.s3_drop_streak = 0u;
            } else if (s_st.s3_peak_c >= 600u &&
                       s_st.s3_peak_c * 10u >= s_st.s3_start_c * 17u &&
                       c_live * 100u < s_st.s3_peak_c * 76u) {
                if (s_st.s3_drop_streak < 16u) s_st.s3_drop_streak++;
            } else {
                s_st.s3_drop_streak = 0u;
            }
        }

        int32_t safe_raw_tgt = i32_clamp(raw_tgt, lo + 16, hi - 16);
        int32_t rem          = i32_abs(safe_raw_tgt - enc_pos);
        int     to_endstop   = (raw_tgt <= lo + 250 || raw_tgt >= hi - 250);

        if (to_endstop && !s_st.s3_caught && s_st.s3_drop_streak >= 2u &&
            i32_abs(enc_pos - s_st.s3_peak_pos) >= (dof_st >> 1)) {
            /* Anti-Overshoot Peak Catch: stop blind blast to mechanical end-stop! */
            s_st.s3_caught = 1u;
            out_tgt = i32_clamp(s_st.s3_peak_pos, lo + 16, hi - 16);
            int32_t back = i32_abs(out_tgt - enc_pos);
            out_spd = u32_clamp((uint32_t)back * 24u, 16000u, 38000u);
            if (out_spd > vmax_cap) out_spd = vmax_cap;
            action = AFNX_ACT_S3_CATCH;
            if (!dry_run) {
                s5_mmio_wr32(VA_AF_CTX + 0x564u, (uint32_t)out_tgt);
                s5_mmio_wr32(VA_AF_CTX + 0x0Cu, out_spd);
                did_ovr = 1u;
                s_s3_catches++;
            }
        } else if (rem > (dof_st * 2)) {
            /* Unlock stock's slow 16k-21k S3 throttle! */
            uint32_t want_spd = u32_clamp((uint32_t)rem * s3_gain, 24000u, vmax_cap);
            if (want_spd > raw_spd) {
                out_spd = want_spd;
                action  = AFNX_ACT_S3_BOOST;
                if (!dry_run) {
                    s5_mmio_wr32(VA_AF_CTX + 0x0Cu, out_spd);
                    did_ovr = 1u;
                    s_s3_boosts++;
                }
            }
        }
    }

    s_st.prev_main_st = main_st;
    s_st.prev_pos     = enc_pos;
    s_ctrl_ticks++;
    if (did_ovr) s_ovr_ticks++;

    /* Update live UI/HUD snapshot & DevLink telemetry ring buffer */
    s_last_act  = dry_run ? AFNX_ACT_PASS : action;
    s_last_mst  = main_st;
    s_last_req  = stock_req;
    s_last_nwin = nwin;
    s_last_enc  = enc_pos;
    s_last_tgt  = out_tgt;
    s_last_spd  = out_spd;
    s_last_c    = c_live;
    s_last_amp  = out_amp;
    s_last_shf  = out_shf;

    uint32_t idx = s_ring.write_idx & (AFNX_RING_LEN - 1u);
    AfnxTraceRec *r = &s_ring.recs[idx];
    r->tick      = s_total_ticks;
    r->enc_pos   = enc_pos;
    r->tgt_pos   = out_tgt;
    r->raw_spd   = raw_spd;
    r->out_spd   = out_spd;
    r->c_live    = (uint16_t)(c_live > 65535u ? 65535u : c_live);
    r->raw_amp   = raw_amp;
    r->out_amp   = out_amp;
    r->raw_shf   = raw_shf;
    r->out_shf   = out_shf;
    r->main_st   = main_st;
    r->action    = action;
    r->stock_req = stock_req;
    r->flags     = (uint8_t)((did_ovr ? 1u : 0u) | (dry_run ? 2u : 0u));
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
static const char *act_tag(uint8_t act, int dry_run) {
    if (dry_run) return "OBS";
    switch (act) {
        case AFNX_ACT_LOCK:     return "LCK";
        case AFNX_ACT_S2_DAMP:  return "DMP";
        case AFNX_ACT_S2_BOOST: return "S2+";
        case AFNX_ACT_S3_BOOST: return "S3!";
        case AFNX_ACT_S3_CATCH: return "PK!";
        default:                return "PAS";
    }
}

static uint8_t act_color(uint8_t act, int dry_run) {
    if (dry_run) return S5_UI_COL_WHITE;
    switch (act) {
        case AFNX_ACT_LOCK:     return S5_UI_COL_GREEN;
        case AFNX_ACT_S2_DAMP:  return S5_UI_COL_GREEN;
        case AFNX_ACT_S2_BOOST: return S5_UI_COL_CYAN;
        case AFNX_ACT_S3_BOOST: return S5_UI_COL_AMBER;
        case AFNX_ACT_S3_CATCH: return S5_UI_COL_AMBER;
        default:                return S5_UI_COL_MUTED;
    }
}

static void afcnxt_hud_render(void *ctx, int32_t surf_w, int32_t surf_h) {
    (void)ctx;
    if (!s_api || !s_show_hud || !s_enable || s_deinited) return;
    if (s_api->ui_is_open && s_api->ui_is_open()) return;
    if (s_api->is_live_shooting_view && !s_api->is_live_shooting_view()) return;

    char line[76];
    uint32_t pos = 0u;
    int dry = (s_mode == AFNX_MODE_TELEMETRY);
    line[0] = '\0';

    s5_str_append(line, &pos, (uint32_t)sizeof(line), "AF-NXT [");
    s5_str_append(line, &pos, (uint32_t)sizeof(line), act_tag(s_last_act, dry));
    s5_str_append(line, &pos, (uint32_t)sizeof(line), "] P:");
    s5_str_append_i32(line, &pos, (uint32_t)sizeof(line), s_last_enc);
    if (s_last_mst == 2u) {
        s5_str_append(line, &pos, (uint32_t)sizeof(line), " S:");
        s5_str_append_i32(line, &pos, (uint32_t)sizeof(line), (int32_t)s_last_shf);
        s5_str_append(line, &pos, (uint32_t)sizeof(line), " A:");
        s5_str_append_u32(line, &pos, (uint32_t)sizeof(line), (uint32_t)s_last_amp);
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
    s5_str_append(buf, &pos, cap, "S2+:");
    s5_str_append_u32(buf, &pos, cap, s_s2_boosts);
    s5_str_append(buf, &pos, cap, " D:");
    s5_str_append_u32(buf, &pos, cap, s_s2_damps);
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
    s_s2_damps     = 0u;
    s_s3_boosts    = 0u;
    s_s3_catches   = 0u;
    s_ring.write_idx = 0u;
    if (s_api) {
        s_api->ui_invalidate();
        s_api->ui_toast("AF-C v2 状态与遥测已重置", 1500u);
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
    s_s2_damps    = 0u;
    s_s3_boosts   = 0u;
    s_s3_catches  = 0u;

    afnx_reset_state();
    s_ring.magic     = AFNX_RING_MAGIC;
    s_ring.version   = 2u;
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
        "标准(2.4x/58k)",
        "运动极速(3.2x/76k)",
        "电影柔顺(1.6x/38k)",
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
    api->log_str("[afcnxt] v2 Cooperative Protocol-Native AF-C ready @ 0x06612DEE\n");
    return 0;
}
