/* AF-C Next-Gen Controller Plugin: afcnxt.s5p (strict FAT32 8.3)
 *
 * Thin DC-S5 hardware shell around the Single-Source-of-Truth Zero-FPU core
 * (`plugins/afnx_core.h`), which is compiled bit-for-bit identically into:
 *   - Real DC-S5 ARMv7 Thumb-2 `.s5p` plugin (hook @ 0x06612DEE -> 0x0661143E)
 *   - Host C11 Real-Focal-Stack Multi-Lens Simulator (`tools/af_sim/v2/`)
 *   - Closed-Loop Firmware-in-the-Loop QEMU-FIL (`03_program.bin` + `afcnxt.s5p`)
 */
#include <stddef.h>
#include "s5_plugin_abi.h"
#include "common/s5_common.h"
#include "afnx_core.h"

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
#define VA_AF_WOBBLE_MODE         0x08B30D20u /* +0x04 u16 area_cfg, +0x07 u8 active_win_count */
#define VA_AF_WOBBLE              0x08B30E10u /* +0x00 u16 amp, +0x04 i16 shift, +0x0A u16 sync, +0x10 u8 dir */
#define VA_AF_BUS                 0x090C5D30u /* +0x364 afc_cont, +0x400 lmode, +0x49C inhibit, +0x4B0 enc_pos, +0x5B0 mode5b0, +0x614 af_mode */
#define VA_REC_MODE               0x090C9408u /* +0x67 r0_mode, +0x162 rec_type */
#define VA_LV_DISP_MODE           0x08AA0CA7u /* u8: 2 = playback / auto-review */

/* Operating modes (UI enum) */
#define AFNX_MODE_VID_ONLY        0 /* Video AF-C only (default) */
#define AFNX_MODE_ALL_AFC         1 /* Video + Stills AF-C */
#define AFNX_MODE_TELEMETRY       2 /* Dry-run telemetry only (never modifies motor) */

#define AFNX_RING_LEN             128u

typedef int  (*af_stage_fn)(uint32_t r0_rec_mode);
typedef void (*power_off_fn)(void);

/* 48-byte telemetry record readable live over DevLink MEM_READ ("AFNT") */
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
    uint16_t raw_spd_k10;
    uint16_t out_spd_k10;
    uint8_t  main_st;
    uint8_t  action;
    uint8_t  stock_req;
    uint8_t  flags;            /* bit0=did_ovr, bit1=dry_run, bit2=mhe_conf, bit3=bg_guard */
    uint32_t r_q10;
} AfnxTraceRec;

typedef struct {
    uint32_t     magic;        /* AFNX_RING_MAGIC ("AFNT") */
    uint32_t     version;      /* AFNX_CORE_VERSION */
    uint32_t     write_idx;    /* monotonic logged frame counter */
    uint32_t     capacity;     /* AFNX_RING_LEN */
    AfnxTraceRec recs[AFNX_RING_LEN];
} AfnxTraceRing;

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

static inline uint8_t afnx_rd8(uint32_t addr) {
    return *(volatile const uint8_t *)(uintptr_t)addr;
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
        afnx_core_reset(&s_st);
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
        afnx_core_reset(&s_st);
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
        afnx_core_reset(&s_st);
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
        afnx_core_reset(&s_st);
        s_last_act = AFNX_ACT_PASS;
        return s_next_stage ? s_next_stage(r0_rec_mode) : 0;
    }

    /* Populate platform-neutral AfnxTickIn from real DC-S5 MMIO registers */
    AfnxTickIn in;
    in.tick      = s_total_ticks;
    in.style     = s_style;
    in.main_st   = main_st;
    in.stock_req = afnx_rd8(VA_AF_CTX + 0x54Bu);
    in.pad[0]    = 0u;
    in.pad[1]    = 0u;
    in.lo        = lo;
    in.hi        = hi;
    in.enc_pos   = enc_pos;
    in.raw_tgt   = (int32_t)s5_mmio_rd32(VA_AF_CTX + 0x564u);
    in.raw_spd   = s5_mmio_rd32(VA_AF_CTX + 0x0Cu);
    in.hw_vmax   = s5_mmio_rd32(VA_AF_CTX + 0x10u);
    in.raw_amp   = s5_mmio_rd16(VA_AF_WOBBLE + 0x00u);
    in.raw_shf   = (int16_t)s5_mmio_rd16(VA_AF_WOBBLE + 0x04u);
    for (uint8_t z = 0u; z < 6u; z++) {
        uint32_t zb = VA_AF_49ZONE + (uint32_t)z * AF_ZONE_STRIDE;
        in.z_hf[z] = s5_mmio_rd16(zb + 0x22u);
        in.z_lf[z] = s5_mmio_rd16(zb + 0xB6u);
    }

    /* Execute single-source-of-truth control core */
    AfnxTickOut out;
    afnx_core_step(&s_st, &in, &out);

    s_ctrl_ticks++;

    uint8_t did_ovr = (!dry_run && (out.mod_wob || out.mod_spd || out.mod_tgt)) ? 1u : 0u;
    if (did_ovr) {
        s_ovr_ticks++;
        if (out.action == AFNX_ACT_S2_BOOST)      s_s2_boosts++;
        else if (out.action == AFNX_ACT_S2_MHE)   s_s2_mhe_hits++;
        else if (out.action == AFNX_ACT_S2_BRAKE) s_s2_brakes++;
        else if (out.action == AFNX_ACT_S2_DAMP)  s_s2_damps++;
        else if (out.action == AFNX_ACT_S3_BOOST) s_s3_boosts++;
        else if (out.action == AFNX_ACT_S3_BRAKE) s_s3_brakes++;
        else if (out.action == AFNX_ACT_S3_CATCH) s_s3_catches++;
    }

    /* Update live UI/HUD snapshot */
    s_last_act  = dry_run ? AFNX_ACT_PASS : out.action;
    s_last_mst  = main_st;
    s_last_req  = in.stock_req;
    s_last_nwin = out.nwin;
    s_last_enc  = enc_pos;
    s_last_tgt  = out.out_tgt;
    s_last_vhat = s_st.v_hat;
    s_last_spd  = out.out_spd;
    s_last_c    = out.c_live;
    s_last_amp  = out.out_amp;
    s_last_shf  = out.out_shf;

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
        r->s_exp       = out.s_exp;
        r->tgt_pos     = out.out_tgt;
        r->s_hat       = s_st.s_hat;
        r->v_hat       = (int16_t)afnx_i32_clamp(s_st.v_hat, -32767, 32767);
        r->hf_live     = (uint16_t)(out.hf_live > 65535u ? 65535u : out.hf_live);
        r->lf_live     = (uint16_t)(out.lf_live > 65535u ? 65535u : out.lf_live);
        r->raw_amp     = in.raw_amp;
        r->out_amp     = out.out_amp;
        r->raw_shf     = in.raw_shf;
        r->out_shf     = out.out_shf;
        r->raw_spd_k10 = (uint16_t)((in.raw_spd / 10u) > 65535u ? 65535u : (in.raw_spd / 10u));
        r->out_spd_k10 = (uint16_t)((out.out_spd / 10u) > 65535u ? 65535u : (out.out_spd / 10u));
        r->main_st     = main_st;
        r->action      = out.action;
        r->stock_req   = in.stock_req;
        r->flags       = (uint8_t)((did_ovr ? 1u : 0u) |
                                   (dry_run ? 2u : 0u) |
                                   (out.mhe_conf ? 4u : 0u) |
                                   (out.bg_guard ? 8u : 0u));
        r->r_q10       = out.r_q10;
        s_ring.write_idx++;
    }

    if (!dry_run) {
        if (out.mod_wob) {
            s5_mmio_wr16(VA_AF_WOBBLE + 0x00u, out.out_amp);
            s5_mmio_wr16(VA_AF_WOBBLE + 0x04u, (uint16_t)out.out_shf);
        }
        if (out.mod_tgt) {
            s5_mmio_wr32(VA_AF_CTX + 0x564u, (uint32_t)out.out_tgt);
        }
        if (out.mod_spd) {
            s5_mmio_wr32(VA_AF_CTX + 0x0Cu, out.out_spd);
        }
    }

    int rc = s_next_stage ? s_next_stage(r0_rec_mode) : 0;

    if (!dry_run) {
        if (out.mod_wob) {
            s5_mmio_wr16(VA_AF_WOBBLE + 0x00u, in.raw_amp);
            s5_mmio_wr16(VA_AF_WOBBLE + 0x04u, (uint16_t)in.raw_shf);
        }
        if (out.mod_tgt && !out.persist_tgt) {
            s5_mmio_wr32(VA_AF_CTX + 0x564u, (uint32_t)in.raw_tgt);
        }
        if (out.mod_spd) {
            s5_mmio_wr32(VA_AF_CTX + 0x0Cu, in.raw_spd);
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

    s5_str_append(line, &pos, (uint32_t)sizeof(line), "AF-G");
    s5_str_append_u32(line, &pos, (uint32_t)sizeof(line), AFNX_CORE_VERSION);
    s5_str_append(line, &pos, (uint32_t)sizeof(line), " [");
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
    if (!v) afnx_core_reset(&s_st);
    if (s_api && s_hud_handle >= 0)
        (void)s_api->ui_set_hud_visible(s_hud_handle, (s_enable && s_show_hud) ? 1 : 0);
}

static void ui_set_mode(void *ctx, int32_t v) {
    if (v < 0) v = 0;
    if (v > 2) v = 2;
    *(int32_t *)ctx = v;
    afnx_core_reset(&s_st);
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
    afnx_core_reset(&s_st);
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
        s_api->ui_toast("AF-C 状态与遥测已重置", 1500u);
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

    afnx_core_reset(&s_st);
    s_ring.magic     = AFNX_RING_MAGIC;
    s_ring.version   = AFNX_CORE_VERSION;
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
    api->log_str("[afcnxt] Single-Source Zero-FPU AF-C core ready @ 0x06612DEE\n");
    return 0;
}
