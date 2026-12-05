/* AF-C Next-Gen Controller Plugin: afcnxt.s5p (strict FAT32 8.3)
 *
 * Arch-H (v11): Cooperative DFD-Kalman Velocity Predictor + Lag-Compensated Parabolic-ESC
 *
 * Thin DC-S5 hardware shell around the Single-Source-of-Truth Zero-FPU core
 * (`plugins/afnx_core.h`). Hooks the sole safe IPC choke point at 0x06612DEE
 * (`bl 0x0661143E`, well outside all 49 ranges in `s5_redlines.h`), preserving:
 *   - Real Panasonic 60Hz ISP contrast stats (`0x08B25850` -> `0x08B26450`)
 *   - Real exposure-integrated focus position (`0x08E21C20+0x34`)
 *   - Real hardware DFD coprocessor (`0x06622C02` -> `ZONE[z]+0x220`)
 *   - Real live optical DoF unit (`0x0661329A`) & mechanical lens limits (`0x08B25CAC+0x20/24`)
 *   - Real native IPC framing (`0x0661143E -> 0x0661139A -> 0x0664F5BA`)
 *   - Strict AF-S / MF / playback / Luminol-menu isolation + DevLink hot-unload & power-off restore
 */
#include <stddef.h>
#include "s5_plugin_abi.h"
#include "common/s5_common.h"
#include "afnx_core.h"

#define FOURCC_AFNX               0x584E4641u /* "AFNX" */
#define AFNX_RING_MAGIC           0x544E4641u /* "AFNT" */
#define VA_POWER_OFF_DRAM_SLEEP   0x0644F9BEu

/* Verified MC801 V2.90 03_program.bin hook site, stock fingerprint & leaf getters */
#define VA_AF_STAGE_BL            0x06612DEEu /* sole caller of 0x0661143E */
#define AF_STAGE_BL_STOCK         0xFB26F7FEu /* Thumb-2: bl #0x0661143E */
#define VA_DOF_UNIT_FN            0x0661329Au /* Thumb leaf: returns live dof_unit (~0.8418 * dof_st) */
#define VA_FOCUS_BUSY_FN          0x0665C8D6u /* Thumb leaf: returns 1 if lens focus motor busy */
#define VA_DFD_PARSE_FN           0x06622C02u /* Native DFD DSP packet parser (mode, buf) */
#define VA_DFD_SUBMIT_FN          0x0659C8A2u /* Native 30-insn leaf: submit 48B Venus Engine DFD HW job */
#define VA_DFD_LUT_FN             0x0659C92Eu /* Native leaf: map *(u32*)0x08B30D20 -> DFD lut_tag */
#define VA_DFD_DELTA_FN           0x06626002u /* Native leaf: |pos_b - pos_a| -> Venus Engine dof_delta */

/* Verified MC801 V2.90 AF / DFD / L-mount RAM base addresses */
#define VA_AF_MAIN_SM             0x08A94940u /* +0x00 u8 main_st (0..15) */
#define VA_VSYNC_STAT             0x08A94A5Cu /* +0x34 i32 exp_pos (exposure-integrated focus pos) */
#define VA_DFD_RING_IDX           0x08AA04B0u /* u8 current DFD DSP ring slot index (from 0x066028B4) */
#define VA_DFD_INHIBIT            0x08AB18ABu /* u8 DFD inhibit flag (from 0x066028A0) */
#define VA_AF_CTX                 0x08B25CACu /* +0x0C spd, +0x10 vmax, +0x20/24 lim, +0x7E z_cur, +0x54B req, +0x564 tgt, +0x6DA/6DE flags, +0x6E8/6EA/6F6/70C/724/728 DFD */
#define VA_AF_49ZONE              0x08B26450u /* Dynamic active AF sub-windows z=0..48, stride 0x248 */
#define AF_ZONE_STRIDE            0x248u
#define VA_AF_WOBBLE              0x08B30E10u /* +0x00 u16 stock wobble amp (~0.31 * dof_st) */
#define VA_LENS_DESC              0x0632F418u /* +0x110 stills_vmax, +0x114 video_vmax (live L-mount) */
#define VA_DFD_CFG                0x08B30D20u /* +0x00 ptr, +0x0E u16 fps/scale (from 0x065FE40C) */
#define VA_DFD_SUSPEND_OBJ        0x08B30DD0u /* +0x36 u8 suspend flag (from 0x066028A8) */
#define VA_DFD_DSP_RING           0x08C7A6E8u /* DFD DSP DMA ring base, stride 0xAD5*4 (from 0x066028B8) */
#define VA_DFD_MODE_TBL           0x08C8D634u /* u32[7] per-slot DFD mode (1..9, cleared by 0x06622C02) */
#define VA_AF_BUS                 0x090C5D30u /* +0x180 dfd_cap, +0x364 afc_cont, +0x39C ipc_spd, +0x400 lmode, +0x404 pos_hist[4], +0x49C inhibit, +0x4B0 enc_pos, +0x5B0 mode5b0, +0x614 af_mode */
#define VA_REC_MODE               0x090C9408u /* +0x67 r0_mode, +0x162 rec_type */
#define VA_LV_DISP_MODE           0x08AA0CA7u /* u8: 2 = playback / auto-review */

/* Operating modes (UI enum) */
#define AFNX_MODE_VID_ONLY        0 /* Video AF-C only (default) */
#define AFNX_MODE_ALL_AFC         1 /* Video + Stills AF-C */
#define AFNX_MODE_TELEMETRY       2 /* Dry-run telemetry only (never modifies motor) */

#define AFNX_RING_LEN             128u

typedef int      (*af_stage_fn)(uint32_t r0_rec_mode);
typedef void     (*power_off_fn)(void);
typedef uint32_t (*u32_leaf_fn)(void);
typedef uint32_t (*u32_arg1_fn)(uint32_t a0);
typedef void     (*dfd_parse_fn)(uint32_t dfd_mode, uint32_t dsp_buf);
typedef void     (*dfd_submit_fn)(const void *job_desc);

/* Exact 48-byte Venus Engine DFD hardware job descriptor (matches 0x065FE21A / 0x08B25760) */
typedef struct {
    uint32_t mode;       /* +0x00: 9 (continuous AF-C 16-bin DFD) */
    uint32_t lut_tag;    /* +0x04: 0x0659C92E(*(u32*)0x08B30D20) */
    uint32_t num_bins;   /* +0x08: 16 */
    uint32_t dir_flag;   /* +0x0C: 1 */
    int32_t  pos_a;      /* +0x10: focus position of frame t-2 */
    int32_t  pos_b;      /* +0x14: focus position of frame t-1 */
    uint16_t dof_delta;  /* +0x18: 0x06626002(|pos_b - pos_a|) */
    uint16_t exp_scale;  /* +0x1A: (*(u16*)(0x08B30D20+14) << 5) / *(u16*)(AF_CTX+0x6F6) */
    uint32_t img_a;      /* +0x1C: (slot - 2) & 7 */
    uint32_t img_b;      /* +0x20: (slot - 1) & 7 */
    uint16_t pad24;      /* +0x24: 0 */
    uint16_t ap_idx;     /* +0x26: *(u16*)(AF_BUS+0x996) */
    uint16_t ctx_6ea;    /* +0x28: *(u16*)(AF_CTX+0x6EA) */
    uint16_t ctx_6e8;    /* +0x2A: *(u16*)(AF_CTX+0x6E8) */
    uint32_t pad2c;      /* +0x2C: 0 */
} AfnxDfdHwJob;

/* 48-byte telemetry record readable live over DevLink MEM_READ ("AFNT") */
typedef struct {
    uint32_t tick;
    int32_t  enc_pos;
    int32_t  exp_pos;
    int32_t  out_tgt;
    int32_t  p_hat;
    int32_t  dfd_pos;
    int16_t  v_hat_q8;
    uint16_t hf_live;
    uint16_t lf_live;
    uint16_t dof_st;
    uint16_t out_spd_k10;
    uint8_t  main_st;
    uint8_t  h_state;
    uint8_t  action;
    uint8_t  cmd_kind;
    uint8_t  stock_req;
    uint8_t  flags; /* bit0=did_ovr, bit1=dry_run, bit2=dfd_valid, bit3=dfd_live, bit4=busy */
    uint8_t  pad[6];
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
static uint32_t         s_jump_cnt    = 0u;
static uint32_t         s_scan_cnt    = 0u;
static uint32_t         s_lock_cnt    = 0u;
static uint32_t         s_dfd_hits    = 0u;
static uint32_t         s_last_dfd_sub = 0u;

static uint8_t          s_last_act    = AFNX_ACT_PASS;
static uint8_t          s_last_mst    = 0u;
static uint8_t          s_last_hst    = 0u;
static uint8_t          s_last_dfd_lv = 0u;
static int32_t          s_last_enc    = 0;
static int32_t          s_last_tgt    = 0;
static int32_t          s_last_vhat   = 0;
static uint32_t         s_last_spd    = 0u;
static uint16_t         s_last_hf     = 0u;
static uint16_t         s_last_dof    = 0u;

static inline uint8_t afnx_rd8(uint32_t addr) {
    return *(volatile const uint8_t *)(uintptr_t)addr;
}

static inline void afnx_wr8(uint32_t addr, uint8_t v) {
    *(volatile uint8_t *)(uintptr_t)addr = v;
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

    /* Hardware readiness & strict AF-S / MF / Idle isolation gates.
     * Note: when Arch-H is already locked (AFNX_ST_LOCK), stock M4's over-sensitive 0x065FDFF8
     * may transiently flip main_st 4->0 on indoor flicker before reaching 0x06612DEE; keep Arch-H's
     * own anti-breathing lock in charge instead of letting stock M4 false-wake! */
    uint32_t inhibit = s5_mmio_rd32(VA_AF_BUS + 0x49Cu);
    uint8_t  lmode   = afnx_rd8(VA_AF_BUS + 0x400u);
    uint16_t flg6de  = s5_mmio_rd16(VA_AF_CTX + 0x6DEu);
    uint8_t  main_st = afnx_rd8(VA_AF_MAIN_SM);
    int keep_lock_sm0 = (s_st.inited && s_st.st == AFNX_ST_LOCK && main_st == 0u);

    if (inhibit != 0u || lmode < 5u || lmode > 8u || (flg6de & 0x0010u) != 0u ||
        (main_st == 0u && !keep_lock_sm0) || main_st > 4u) {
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

    /* Validate mechanical encoder limits */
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

    /* Query live optical DoF unit: combine Panasonic 0x0661329A getter AND live AF_WOBBLE+0x00 amp
     * (on live DC-S5 at far focus, 0x0661329A can return cam-scaled ~77 while AF_WOBBLE+0x00=112 -> dof~358!) */
    u32_leaf_fn fn_dof  = (u32_leaf_fn)(uintptr_t)(VA_DOF_UNIT_FN | 1u);
    u32_leaf_fn fn_busy = (u32_leaf_fn)(uintptr_t)(VA_FOCUS_BUSY_FN | 1u);
    uint32_t dof_unit = fn_dof();
    int32_t dof_fn  = (dof_unit >= 20u && dof_unit <= 4000u)
                      ? (int32_t)((dof_unit * 1188u) / 1000u) : 0;
    uint16_t wob_amp = s5_mmio_rd16(VA_AF_WOBBLE + 0x00u);
    int32_t dof_wob = (wob_amp >= 20u && wob_amp <= 1000u)
                      ? (int32_t)((wob_amp * 32u) / 10u) : 0;
    int32_t dof_st  = (dof_fn > dof_wob) ? dof_fn : dof_wob;
    if (dof_st < 40) dof_st = afnx_i32_clamp((hi - lo) / 80, 60, 1200);
    dof_st = afnx_i32_clamp(dof_st, 40, 4000);

    uint32_t vid_vmax = s5_mmio_rd32(VA_AF_CTX + 0x10u);
    if (vid_vmax < 12000u) {
        uint32_t ld_vmax = s5_mmio_rd32(VA_LENS_DESC + 0x114u);
        if (ld_vmax >= 12000u && ld_vmax <= 250000u) vid_vmax = ld_vmax;
        else vid_vmax = 64000u;
    }

    uint8_t motor_busy = (fn_busy() != 0u) ? 1u : 0u;

    /* Compute exact rolling-shutter exposure-integrated focus position from AF_BUS+0x404 pos_hist[0..2].
     * Live DC-S5 hardware proof: AF_BUS+0x404..0x410 is 240Hz sub-frame (~0.22f behind enc_pos), while
     * AF_49ZONE ISP contrast stats arrive 1.0 frame later (r=+0.957 vs +0.723, scan vertex +0.18 DoF!).
     * Therefore pair hf(t)/lf(t) with prev_exp_pos (1-frame delayed sub_exp). */
    int32_t ph0 = (int32_t)s5_mmio_rd32(VA_AF_BUS + 0x404u);
    int32_t ph1 = (int32_t)s5_mmio_rd32(VA_AF_BUS + 0x408u);
    int32_t ph2 = (int32_t)s5_mmio_rd32(VA_AF_BUS + 0x40Cu);
    int32_t sub_exp = enc_pos;
    if (ph0 >= lo - 2000 && ph0 <= hi + 2000 &&
        ph1 >= lo - 2000 && ph1 <= hi + 2000 &&
        ph2 >= lo - 2000 && ph2 <= hi + 2000) {
        sub_exp = (ph0 * 325 + ph1 * 500 + ph2 * 175) / 1000;
    }
    int32_t exp_pos = s_st.inited ? s_st.prev_exp_pos : sub_exp;

    /* Read active AF zone HF/LF & hardware DFD depth packet (100% read-only) */
    uint8_t z_cur = afnx_rd8(VA_AF_CTX + 0x7Eu);
    if (z_cur >= 49u) z_cur = 0u;
    uint32_t zb = VA_AF_49ZONE + (uint32_t)z_cur * AF_ZONE_STRIDE;

    uint16_t hf = s5_mmio_rd16(zb + 0x22u);
    uint16_t lf = s5_mmio_rd16(zb + 0xB6u);
    if (hf == 0u && lf == 0u) {
        /* Fallback: scan primary 6 zones in case active zone index hasn't been populated yet */
        for (uint8_t z = 0u; z < 6u; ++z) {
            uint32_t z0 = VA_AF_49ZONE + (uint32_t)z * AF_ZONE_STRIDE;
            uint16_t zh = s5_mmio_rd16(z0 + 0x22u);
            if (zh > hf) { hf = zh; lf = s5_mmio_rd16(z0 + 0xB6u); }
        }
    }

    uint8_t  has_dfd   = ((s5_mmio_rd16(VA_AF_BUS + 0x180u) & 1u) != 0u) ? 1u : 0u;

    /* Physical 2-frame (60Hz) focus separation baseline & velocity check.
     * Combine 60Hz enc_pos history (real 240Hz AF_BUS+0x404 only spans 8ms!) with ph0..ph2 (QEMU). */
    int32_t pe1  = s_st.inited ? s_st.prev_enc_pos  : enc_pos;
    int32_t pe2  = s_st.inited ? s_st.prev_enc2_pos : pe1;
    int32_t s60a = afnx_i32_abs(enc_pos - pe1);
    int32_t s60b = afnx_i32_abs(enc_pos - pe2);
    int32_t s60c = afnx_i32_abs(pe1 - pe2);
    int32_t sep  = s60a;
    if (s60b > sep) sep = s60b;
    if (s60c > sep) sep = s60c;
    int32_t sep1 = afnx_i32_abs(ph1 - ph2);
    int32_t sep2 = afnx_i32_abs(ph0 - ph2);
    if (sep1 > sep) sep = sep1;
    if (sep2 > sep) sep = sep2;
    int32_t vel  = s_st.inited ? s60a : 0;

    /* 1) Parse any completed Venus Engine DFD DSP packet via 0x06622C02:
     *    Live DC-S5 hardware populates VA_DFD_MODE_TBL[dfd_idx] with mode 1..9 (e.g. 9 from our
     *    direct 0x0659C8A2 submit below, or 7 from M2) and 0x06622C02 clears it upon parsing. */
    uint8_t  dfd_idx   = afnx_rd8(VA_DFD_RING_IDX);
    uint32_t slot_mode = (dfd_idx < 7u) ? s5_mmio_rd32(VA_DFD_MODE_TBL + (uint32_t)dfd_idx * 4u) : 0u;
    uint32_t sync_ptr  = s5_mmio_rd32(VA_AF_CTX + 0x728u);
    int hw_dfd_ok      = (afnx_rd8(VA_DFD_INHIBIT) == 0u) &&
                         (afnx_rd8(VA_DFD_SUSPEND_OBJ + 0x36u) != 1u) &&
                         (sync_ptr == 0u || (afnx_rd8(sync_ptr) & 0x40u) != 0u);
    if (has_dfd && !dry_run && main_st != 4u && hw_dfd_ok && dfd_idx < 7u) {
        if ((slot_mode >= 1u && slot_mode <= 9u) || (sep * 10 >= dof_st && vel <= 1800)) {
            uint32_t call_mode = (slot_mode >= 1u && slot_mode <= 9u) ? slot_mode : 7u;
            uint32_t dfd_buf   = VA_DFD_DSP_RING + ((uint32_t)dfd_idx * 0xAD5u * 4u);
            dfd_parse_fn fn_dfd = (dfd_parse_fn)(uintptr_t)(VA_DFD_PARSE_FN | 1u);
            fn_dfd(call_mode, dfd_buf);
        }
    }

    /* 2) Submit next 2-frame Venus Engine DFD HW job via 0x0659C8A2 (matches 0x065FE21A exactly)
     *    whenever real 2-frame focus separation |pos_b - pos_a| is in [0.20 DoF, 4.0 DoF] and
     *    hardware DFD LUT/aperture descriptors are live (skipped cleanly in QEMU where d20_ptr==0). */
    int32_t pos_a = s_st.inited ? s_st.prev_exp2_pos : exp_pos;
    int32_t pos_b = exp_pos;
    int32_t d_ab  = afnx_i32_abs(pos_b - pos_a);
    if (has_dfd && !dry_run && main_st != 4u && hw_dfd_ok && s_st.inited &&
        d_ab * 5 >= dof_st && d_ab <= dof_st * 4 &&
        (s_total_ticks - s_last_dfd_sub) >= 2u) {
        uint32_t d20_ptr = s5_mmio_rd32(VA_DFD_CFG);
        uint16_t f6f6    = s5_mmio_rd16(VA_AF_CTX + 0x6F6u);
        uint16_t ap_idx  = s5_mmio_rd16(VA_AF_BUS + 0x996u);
        if (d20_ptr >= 0x06000000u && f6f6 != 0u && ap_idx != 0u) {
            u32_arg1_fn   fn_lut = (u32_arg1_fn)(uintptr_t)(VA_DFD_LUT_FN | 1u);
            u32_arg1_fn   fn_del = (u32_arg1_fn)(uintptr_t)(VA_DFD_DELTA_FN | 1u);
            dfd_submit_fn fn_sub = (dfd_submit_fn)(uintptr_t)(VA_DFD_SUBMIT_FN | 1u);
            uint32_t slot5cc = s5_mmio_rd32(VA_AF_BUS + 0x5CCu);

            AfnxDfdHwJob job;
            job.mode      = 9u;
            job.lut_tag   = fn_lut(d20_ptr);
            job.num_bins  = 16u;
            job.dir_flag  = 1u;
            job.pos_a     = pos_a;
            job.pos_b     = pos_b;
            job.dof_delta = (uint16_t)(fn_del((uint32_t)d_ab) & 0xFFFFu);
            job.exp_scale = (uint16_t)(((uint32_t)s5_mmio_rd16(VA_DFD_CFG + 14u) << 5) / (uint32_t)f6f6);
            job.img_a     = (slot5cc - 2u) & 7u;
            job.img_b     = (slot5cc - 1u) & 7u;
            job.pad24     = 0u;
            job.ap_idx    = ap_idx;
            job.ctx_6ea   = s5_mmio_rd16(VA_AF_CTX + 0x6EAu);
            job.ctx_6e8   = s5_mmio_rd16(VA_AF_CTX + 0x6E8u);
            job.pad2c     = 0u;

            s5_mmio_wr32(VA_AF_CTX + 0x70Cu, (uint32_t)((pos_a + pos_b) >> 1));
            fn_sub(&job);
            s_last_dfd_sub = s_total_ticks;
        }
    }

    uint16_t dfd_f724  = s5_mmio_rd16(VA_AF_CTX + 0x724u);
    uint16_t dfd_bin   = s5_mmio_rd16(zb + 0x214u);
    uint16_t dfd_binhi = s5_mmio_rd16(zb + 0x216u);
    uint16_t dfd_conf  = s5_mmio_rd16(zb + 0x21Cu);
    int32_t  dfd_pos   = (int32_t)s5_mmio_rd32(zb + 0x220u);

    uint8_t dfd_fresh = 0u;
    if (dfd_pos != s_st.prev_raw_dfd) {
        s_st.prev_raw_dfd = dfd_pos;
        s_st.dfd_same_cnt = 0u;
        dfd_fresh = 1u;
    } else if (s_st.dfd_same_cnt < 250u) {
        s_st.dfd_same_cnt++;
    }

    /* Exact 0x066230E2 validity match: invalid path writes +216=0xFFFF & +21C=0xFFFF; valid bins are 0x0000..0x3C00 */
    uint8_t dfd_valid = 0u;
    if (has_dfd && dfd_f724 != 0u &&
        dfd_bin <= 0x3C00u && dfd_binhi <= 0x3C00u && dfd_conf != 0xFFFFu &&
        dfd_pos >= lo && dfd_pos <= hi && dfd_pos != 0 &&
        sep * 10 >= dof_st && vel <= 1800 && dfd_fresh) {
        dfd_valid = 1u;
        s_dfd_hits++;
    }

    /* Populate Arch-H tick input */
    AfnxTickIn in;
    in.tick       = s_total_ticks;
    in.style      = s_style;
    in.main_st    = main_st;
    in.stock_req  = afnx_rd8(VA_AF_CTX + 0x54Bu);
    in.has_dfd    = has_dfd;
    in.dfd_valid  = dfd_valid;
    in.motor_busy = motor_busy;
    in.pad[0] = 0u; in.pad[1] = 0u; in.pad[2] = 0u;
    in.lo         = lo;
    in.hi         = hi;
    in.enc_pos    = enc_pos;
    in.exp_pos    = exp_pos;
    in.dfd_pos    = dfd_pos;
    in.dof_st     = dof_st;
    in.vid_vmax   = vid_vmax;
    in.hf         = hf;
    in.lf         = lf;

    uint8_t prev_st = s_st.st;
    AfnxTickOut out;
    afnx_core_step(&s_st, &in, &out);
    s_st.prev_enc2_pos = pe1;
    s_st.prev_enc_pos  = enc_pos;
    s_st.prev_exp2_pos = exp_pos;
    s_st.prev_exp_pos  = sub_exp;
    s_ctrl_ticks++;

    uint8_t did_ovr = (!dry_run && out.cmd_kind != AFNX_CMD_PASSTHRU) ? 1u : 0u;
    if (did_ovr) {
        s_ovr_ticks++;
        if (s_st.st != prev_st) {
            if (s_st.st == AFNX_ST_JUMP) s_jump_cnt++;
            else if (s_st.st == AFNX_ST_SCAN) s_scan_cnt++;
            else if (s_st.st == AFNX_ST_LOCK) s_lock_cnt++;
        }
    }

    /* Update live UI / HUD snapshot */
    s_last_act    = dry_run ? AFNX_ACT_PASS : out.action;
    s_last_mst    = main_st;
    s_last_hst    = s_st.st;
    s_last_dfd_lv = out.dfd_live;
    s_last_enc    = enc_pos;
    s_last_tgt    = out.out_tgt;
    s_last_vhat   = s_st.v_hat_q8 >> 8;
    s_last_spd    = out.out_spd;
    s_last_hf     = hf;
    s_last_dof    = (uint16_t)dof_st;

    /* Smart non-idle telemetry ring: log all active frames + first 4 LOCK frames */
    int log_rec = 1;
    if (s_st.st == AFNX_ST_LOCK) {
        if (s_st.lck_log_cnt < 4u) s_st.lck_log_cnt++;
        else log_rec = 0;
    }
    if (log_rec) {
        uint32_t idx = s_ring.write_idx & (AFNX_RING_LEN - 1u);
        AfnxTraceRec *r = &s_ring.recs[idx];
        r->tick        = s_total_ticks;
        r->enc_pos     = enc_pos;
        r->exp_pos     = exp_pos;
        r->out_tgt     = out.out_tgt;
        r->p_hat       = s_st.p_hat_q8 >> 8;
        r->dfd_pos     = dfd_valid ? dfd_pos : 0;
        r->v_hat_q8    = (int16_t)afnx_i32_clamp(s_st.v_hat_q8, -32767, 32767);
        r->hf_live     = hf;
        r->lf_live     = lf;
        r->dof_st      = (uint16_t)dof_st;
        r->out_spd_k10 = (uint16_t)((out.out_spd / 10u) > 65535u ? 65535u : (out.out_spd / 10u));
        r->main_st     = main_st;
        r->h_state     = s_st.st;
        r->action      = out.action;
        r->cmd_kind    = out.cmd_kind;
        r->stock_req   = in.stock_req;
        r->flags       = (uint8_t)((did_ovr ? 1u : 0u) |
                                   (dry_run ? 2u : 0u) |
                                   (dfd_valid ? 4u : 0u) |
                                   (out.dfd_live ? 8u : 0u) |
                                   (motor_busy ? 16u : 0u));
        r->pad[0]      = (uint8_t)(slot_mode & 0xFFu);
        r->pad[1]      = dfd_idx;
        r->pad[2]      = (uint8_t)(dfd_bin >> 8);
        r->pad[3]      = (uint8_t)(dfd_binhi >> 8);
        r->pad[4]      = (uint8_t)(dfd_conf >> 8);
        r->pad[5]      = z_cur;
        s_ring.write_idx++;
    }

    /* Emit cooperative IPC command through Panasonic's native 0x0661143E dispatcher */
    if (did_ovr) {
        if (out.cmd_kind == AFNX_CMD_NONE) {
            afnx_wr8(VA_AF_CTX + 0x54Bu, 0u);
        } else if (out.cmd_kind == AFNX_CMD_ABS) {
            s5_mmio_wr32(VA_AF_CTX + 0x564u, (uint32_t)out.out_tgt);
            s5_mmio_wr32(VA_AF_CTX + 0x0Cu, out.out_spd);
            s5_mmio_wr32(VA_AF_BUS + 0x39Cu, out.out_spd);
            afnx_wr8(VA_AF_CTX + 0x54Bu, 1u); /* native 0x1C ABS move */
        } else if (out.cmd_kind == AFNX_CMD_SCAN) {
            s5_mmio_wr32(VA_AF_CTX + 0x564u, (uint32_t)out.out_tgt);
            s5_mmio_wr32(VA_AF_CTX + 0x0Cu, out.out_spd);
            afnx_wr8(VA_AF_CTX + 0x54Bu, 2u); /* native 0x1D speed-controlled scan */
        }
    }

    int rc = s_next_stage ? s_next_stage(r0_rec_mode) : 0;

    /* Cooperative AF_MAIN_SM sync:
     *   - Keep M2 while active so next tick's 0x0661247A runs real ISP stats + 0x06622C02 DFD
     *   - Park M4 while locked so camera UI displays solid green focus confirmation */
    if (did_ovr) {
        afnx_wr8(VA_AF_MAIN_SM, out.want_main_st);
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
        case AFNX_ACT_LOCK:      return "LCK";
        case AFNX_ACT_PROBE:     return "PRB";
        case AFNX_ACT_JUMP:      return "JMP";
        case AFNX_ACT_SCAN:      return "SCN";
        case AFNX_ACT_TRACK_DFD: return "DFD";
        case AFNX_ACT_TRACK_ESC: return "ESC";
        default:                 return "PAS";
    }
}

static uint8_t act_color(uint8_t act, int dry_run) {
    if (dry_run) return S5_UI_COL_WHITE;
    switch (act) {
        case AFNX_ACT_LOCK:      return S5_UI_COL_GREEN;
        case AFNX_ACT_TRACK_DFD: return S5_UI_COL_CYAN;
        case AFNX_ACT_TRACK_ESC: return S5_UI_COL_CYAN;
        case AFNX_ACT_JUMP:      return S5_UI_COL_AMBER;
        case AFNX_ACT_SCAN:      return S5_UI_COL_AMBER;
        case AFNX_ACT_PROBE:     return S5_UI_COL_WHITE;
        default:                 return S5_UI_COL_MUTED;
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

    s5_str_append(line, &pos, (uint32_t)sizeof(line), "AF-H");
    s5_str_append_u32(line, &pos, (uint32_t)sizeof(line), AFNX_CORE_VERSION);
    s5_str_append(line, &pos, (uint32_t)sizeof(line), " [");
    s5_str_append(line, &pos, (uint32_t)sizeof(line), act_tag(s_last_act, dry));
    s5_str_append(line, &pos, (uint32_t)sizeof(line), "] P:");
    s5_str_append_i32(line, &pos, (uint32_t)sizeof(line), s_last_enc);
    if (s_last_hst == AFNX_ST_TRACK) {
        s5_str_append(line, &pos, (uint32_t)sizeof(line), " V:");
        s5_str_append_i32(line, &pos, (uint32_t)sizeof(line), s_last_vhat);
    } else if (s_last_hst == AFNX_ST_JUMP || s_last_hst == AFNX_ST_SCAN) {
        s5_str_append(line, &pos, (uint32_t)sizeof(line), " T:");
        s5_str_append_i32(line, &pos, (uint32_t)sizeof(line), s_last_tgt);
    }
    s5_str_append(line, &pos, (uint32_t)sizeof(line), " C:");
    s5_str_append_u32(line, &pos, (uint32_t)sizeof(line), (uint32_t)s_last_hf);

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
    s5_str_append(buf, &pos, cap, " D:");
    s5_str_append_u32(buf, &pos, cap, (uint32_t)s_last_dof);
    s5_str_append(buf, &pos, cap, " P:");
    s5_str_append_i32(buf, &pos, cap, s_last_enc);
    s5_str_append(buf, &pos, cap, " C:");
    s5_str_append_u32(buf, &pos, cap, (uint32_t)s_last_hf);
}

static void ui_fmt_stats(void *ctx, char *buf, uint32_t cap) {
    (void)ctx;
    uint32_t pos = 0u;
    if (!buf || cap < 8u) return;
    buf[0] = '\0';
    s5_str_append(buf, &pos, cap, "J:");
    s5_str_append_u32(buf, &pos, cap, s_jump_cnt);
    s5_str_append(buf, &pos, cap, " S:");
    s5_str_append_u32(buf, &pos, cap, s_scan_cnt);
    s5_str_append(buf, &pos, cap, " L:");
    s5_str_append_u32(buf, &pos, cap, s_lock_cnt);
    s5_str_append(buf, &pos, cap, " D:");
    s5_str_append_u32(buf, &pos, cap, s_dfd_hits);
}

static void ui_act_reset(void *ctx) {
    (void)ctx;
    afnx_core_reset(&s_st);
    s_total_ticks    = 0u;
    s_ctrl_ticks     = 0u;
    s_ovr_ticks      = 0u;
    s_jump_cnt       = 0u;
    s_scan_cnt       = 0u;
    s_lock_cnt       = 0u;
    s_dfd_hits       = 0u;
    s_ring.write_idx = 0u;
    if (s_api) {
        s_api->ui_invalidate();
        s_api->ui_toast("AF-H 状态与遥测已重置", 1500u);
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
    s_jump_cnt    = 0u;
    s_scan_cnt    = 0u;
    s_lock_cnt    = 0u;
    s_dfd_hits    = 0u;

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
        "标准(DFD+ESC)",
        "运动极速(快锁)",
        "电影柔顺(0.6x)",
    };

    static const S5UiItemSpec items[7] = {
        {
            .plugin_fourcc = FOURCC_AFNX, .item_id = 1u, .kind = S5_UI_TOGGLE,
            .flags = S5_UI_FLAG_PERSIST | S5_UI_FLAG_HIGHLIGHT_ON,
            .label = "AF-H协同追焦",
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
            .label = "状态跳变统计",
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
    api->log_str("[afcnxt] Arch-H v11 Zero-FPU AF-C core ready @ 0x06612DEE\n");
    return 0;
}
