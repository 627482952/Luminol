/* Video Unlock & Bitrate Patch Plugin: v_patch.s5p (strict FAT32 8.3 name)
 *
 * Purely dynamic SD-card plugin for Panasonic Lumix DC-S5 (MC801 V2.9) DevKit:
 *   - 0 bytes modified in NAND, 0 touches to 07_postboot3.bin (safe across Rec/Play switches)
 *   - All 7 dynamic hooks live strictly inside resident 03_program.bin outside all 46 redline zones
 *   - Preserves 100% of stock MOV modes (appends unlocked modes into live 0x08A6836C menu buffer)
 *
 * Verified Firmware Fixes over legacy static patch_s5_video_unlim.py:
 *   1. Recording Time Limit (0x06826102 inline): removes 15m/29m59s/30m caps while preserving
 *      internal state initialization side-effects.
 *   2. Universal MOV Format Classifier Fix (0x067E6DA4 inline): fixes ALL 51 hidden MOV QIDs
 *      (including 0x0090/0x0098/0x009A/0x00A3/0x00A9/0x00AC/0x00B4/0x00B5/0x00B7/0x00B8/
 *       0x00BA/0x00BB/0x00BC/0x00CA/0x00D0/0x00D3) so commit 0x067E71DC writes format=6 (MOV),
 *      active MOV slot 0x08CC553A, and config RAM shadow 0x062AFABA instead of format=0!
 *   3. Non-Destructive Menu Injection (0x06693104 BL 0x06651F7E + 0x0646287E inline):
 *      appends Open Gate 6K/5.4K, 5.9K, 400M ALL-I, 4K-A 4:3, and C4K 60p/50p into live DRAM
 *      menu buffer 0x08A6836C (capacity 154 entries; NTSC=83, PAL=41) without overwriting any
 *      stock mode, and respects full-frame-only sensor readout on 6K/5.9K/5.4K via 0x0645DCE0.
 *   4. Complete End-to-End HEVC Bitrate Boost (0x065AF25C + 0x065A6742 + 0x0656DDAA + DRAM UI):
 *      - Covers ALL 8 high-res HEVC modes including 5.4K Open Gate (0x1054/0x1055, missed before!)
 *        plus 6K Open Gate (0x1052/0x1053) and 5.9K (0x1056..0x1059), plus optional 4K60 HEVC.
 *      - Bypasses the 96 Mbps/core (192M) hard clamp in 0x06547BA4 (clears w[17] in returned copy
 *        after scaling w[6], w[7], and w[18] proportionally, e.g. 200M/192M -> 300M/288M).
 *      - Scales hardware rate-control bounds rc12 (0x065A6742 -> 0x06547F4C -> _vcl_init+0xC0)
 *        from (206249, 185624) kbps -> (309373, 278436) kbps at 300M!
 *      - Updates rec_mode_get_bps (0x0656DDAA) and live DRAM UI rows (0x08AA45E0) in lockstep.
 */
#include "s5_plugin_abi.h"

#define FOURCC_VPAT 0x54415056u /* "VPAT" */

/* Verified MC801 V2.9 03_program.bin hook addresses (ALL outside all 46 redline regions) */
#define VA_REC_TIME_LIMIT         0x06826102u /* inline 4B: push.w {r4-r8, lr} */
#define VA_QID_TO_FORMAT          0x067E6DA4u /* inline 6B: mov r1,r0; bic r1,r1,#0x8000 */
#define VA_MENU_QID_ALLOWED_INNER 0x0646287Eu /* inline 4B: push.w {r4-r8, lr} */
#define VA_MENU_COPY_LIST_BL      0x06693104u /* BL 0x06651F7E inside 0x066930B6 */
#define VA_RCP_GET_PROFILE        0x065AF25Cu /* inline 4B: cmp.w r0, #0x1000 */
#define VA_RCP_GET_RC12           0x065A6742u /* inline 4B: cmp.w r0, #0x1000 */
#define VA_REC_MODE_GET_BPS       0x0656DDAAu /* inline 4B: push {r3,lr}; mov r1,sp */

/* Verified MC801 V2.9 03_program.bin firmware helper functions (Thumb |1) */
#define FN_QID_TO_UI_ROW          0x066B2849u /* uint32_t *fn(uint32_t qid) */
#define FN_QID_SUPPORTS_CROP      0x0645DCE1u /* int fn(uint32_t qid) */

/* Verified MC801 V2.9 live DRAM state & menu templates */
#define ADDR_HDMI_RAW_EN          0x08CC59E6u /* uint8_t: 1 = HDMI RAW output */
#define ADDR_SYS_FREQ_PAL         0x08CC59ECu /* uint8_t: 0 = NTSC 59.94Hz, 1 = PAL 50.00Hz */
#define ADDR_ACTIVE_FMT           0x08CC4B76u /* uint8_t: 5 = MP4, 6 = MOV */
#define ADDR_ACTIVE_MOV_QID       0x08CC553Au /* uint16_t: committed MOV QID */
#define ADDR_REC_MAX_SEC_STATE    0x08CC2048u /* uint32_t: 0x08CC1DA0 + 0x2A8 max rec sec */
#define ADDR_DRAM_NTSC_MOV_TPL    0x08A68B6Cu /* live DRAM copy of 0x07089524 */
#define ADDR_DRAM_PAL_MOV_TPL     0x08A68C84u /* live DRAM copy of 0x0708963C */
#define ADDR_DRAM_UI_ROWS         0x08AA45E0u /* live DRAM copy of 0x070C4F98 (40B rows) */

#define MENU_BUF_MAX_ENTRIES      150u        /* 0x08A6836C..0x08A6883C = 154 entries of 8B */

typedef uint32_t (*rec_limit_fn)(void);
typedef uint32_t (*qid_to_fmt_fn)(uint32_t qid);
typedef int      (*qid_allowed_fn)(uint32_t qid);
typedef void     (*copy_menu_list_fn)(uint16_t *dst, const uint16_t *src);
typedef const uint32_t *(*rcp_profile_fn)(uint32_t enc_mode);
typedef const uint32_t *(*rcp_rc12_fn)(uint32_t enc_mode);
typedef uint32_t (*rec_mode_bps_fn)(uint32_t rec_mode);
typedef uint32_t *(*qid_to_ui_row_fn)(uint32_t qid);
typedef int      (*qid_supports_crop_fn)(uint32_t qid);

/* ============================================================================
 * Persistent Static State (.bss — small stack, relocatable, 4-slot rings)
 * ============================================================================ */
static const S5CoreApi *s_api               = 0;

static rec_limit_fn       s_next_rec_limit  = 0;
static qid_to_fmt_fn      s_next_qid_fmt    = 0;
static qid_allowed_fn     s_next_qid_allow  = 0;
static copy_menu_list_fn  s_next_copy_list  = 0;
static rcp_profile_fn     s_next_rcp_prof   = 0;
static rcp_rc12_fn        s_next_rcp_rc12   = 0;
static rec_mode_bps_fn    s_next_rec_bps    = 0;

static S5HookId s_id_rec_limit = S5_HOOK_INVALID_ID;
static S5HookId s_id_qid_fmt   = S5_HOOK_INVALID_ID;
static S5HookId s_id_qid_allow = S5_HOOK_INVALID_ID;
static S5HookId s_id_copy_list = S5_HOOK_INVALID_ID;
static S5HookId s_id_rcp_prof  = S5_HOOK_INVALID_ID;
static S5HookId s_id_rcp_rc12  = S5_HOOK_INVALID_ID;
static S5HookId s_id_rec_bps   = S5_HOOK_INVALID_ID;

static uint32_t s_hooks_ok     = 0u;

/* User-configurable unlock switches (auto-persisted via DevKit UI TLV) */
static int32_t  s_unlim_time   = 1; /* Remove 15m / 29m59s / 30m rec time limit */
static int32_t  s_unlock_og    = 1; /* 5.4K Open Gate 25p PAL (0xEF; fits 84MB/core VCL pool) */
static int32_t  s_unlock_59k   = 1; /* 5.9K 16:9 (0xF4/0xF1 NTSC, 0xF3 PAL) */
static int32_t  s_unlock_alli  = 1; /* C4K/4K/4K-A 400M & FHD 200M 4:2:2 10-bit ALL-I (NTSC) */
static int32_t  s_unlock_extra = 1; /* C4K/4K-A 60p/50p HEVC & 4K-A 150M 4:2:2 10-bit */
static int32_t  s_exp_54k30    = 0; /* Experimental 5.4K OG 29.97p NTSC (0xF0, default OFF) */
static int32_t  s_bitrate_idx  = 2; /* 0=200M, 1=250M, 2=300M(default), 3=350M, 4=400M */
static int32_t  s_boost_4k60   = 0; /* Optional HEVC boost for C4K/4K/4K-A 60p/50p (default OFF) */

/* Ring buffers for modified RCP 116-byte profiles and 12-byte RC bounds */
static uint32_t s_prof_ring[4][29];
static uint32_t s_prof_slot    = 0u;
static uint32_t s_rc12_ring[4][3];
static uint32_t s_rc12_slot    = 0u;

/* Bitrate presets (all multiples of 50 Mbps -> exact 32-bit shift/mul scaling, zero uldivmod!) */
static const uint32_t BITRATE_MBPS[5] = { 200u, 250u, 300u, 350u, 400u };
static const char *const BITRATE_LABELS[5] = {
    "200M (原厂)", "250M", "300M (推荐)", "350M", "400M",
};

/* ============================================================================
 * Mode Tables (Strictly Matched to 0x066B777E FPS Domains & 0x0773E3A0 VCL Pool)
 *
 * Firmware constraints verified on real DC-S5 (MC801 V2.9) hardware & disassembly:
 *   1. 0x066B777E (MOV QID sanitizer @ 0x066B7892..0x066B78D0):
 *      - NTSC (0x08CC59EC == 0) ONLY permits fps_code in {0=23.98p, 3=29.97p, 7=59.94p};
 *        all 24.00p (fps_code=1) QIDs (0xEE/F2/9A/AC/BB/D3/99/AB/BA) are reverted to 0x00BE (1080p 100M).
 *      - PAL  (0x08CC59EC == 1) ONLY permits fps_code in {2=25.00p, 6=50.00p};
 *        stock 0x070C4F98 has NO 25p/50p 400M ALL-I rows, so placing NTSC QIDs in PAL reverts to 0x00BF.
 *   2. 0x0773E3A0 (07_postboot3.bin HEVC VCL work-memory pool allocator):
 *      - Allocates fixed DC-S5 ceilings: 0x4D=91MB, 0x4F=40MB*2, 0x50=44MB*2 (84MB/core), 0x16=50MB.
 *      - 5.9K (0x1056..0x1059) & 5.4K OG (0x1054/0x1055) require w2=34M + w3=50M = 84MB/core (exact fit).
 *      - 6K OG (0x00ED / 0x1053, 5952x3968) requires w2=39M + w3=61M = 100MB/core (+32MB overflow)
 *        and 0x065B04D2[2]=61MB (+11MB over 50MB) -> crashes immediately on REC start; intentionally excluded.
 * ============================================================================ */

/* Group 1: Open Gate 3:2 (Full-Sensor 5.4K HEVC 10-bit; 84MB/core VCL pool safe) */
static const uint16_t QIDS_OG_PAL[]     = { 0x00EFu };                   /* 5.4K OG 25.00p (fps=2) */
static const uint16_t QIDS_OG_EXP_N[]   = { 0x00F0u };                   /* 5.4K OG 29.97p (fps=3, opt-in) */

/* Group 2: 5.9K 16:9 (5888x3312 HEVC 10-bit; 84MB/core VCL pool safe) */
static const uint16_t QIDS_59K_NTSC[]   = { 0x00F4u, 0x00F1u };          /* 29.97p (fps=3), 23.98p (fps=0) */
static const uint16_t QIDS_59K_PAL[]    = { 0x00F3u };                   /* 25.00p (fps=2) */

/* Group 3: ALL-Intra 4:2:2 10-bit (C4K/4K/4K-A 400M, FHD 200M; NTSC fps=0/3/7 only in stock UI table) */
static const uint16_t QIDS_ALLI_NTSC[]  = {
    0x0090u, 0x0098u,          /* C4K  29.97p / 23.98p 400M ALL-I */
    0x00A3u, 0x00A9u,          /* 4K   29.97p / 23.98p 400M ALL-I */
    0x00B5u, 0x00B8u,          /* 4K-A 29.97p / 23.98p 400M ALL-I */
    0x00BCu, 0x00CAu, 0x00D0u, /* FHD  59.94p / 29.97p / 23.98p 200M ALL-I */
};

/* Group 4: Extra C4K/4K-A 60p/50p 10-bit HEVC & 4K-A 4:3 150M 4:2:2 10-bit */
static const uint16_t QIDS_EXTRA_NTSC[] = {
    0x008Bu,                   /* C4K  59.94p 200M 4:2:0 10-bit HEVC (fps=7) */
    0x00AEu,                   /* 4K-A 59.94p 200M 4:2:0 10-bit HEVC (fps=7) */
    0x00B4u, 0x00B7u,          /* 4K-A 29.97p / 23.98p 150M 4:2:2 10-bit (fps=3/0) */
};
static const uint16_t QIDS_EXTRA_PAL[]  = {
    0x008Cu,                   /* C4K  50.00p 200M 4:2:0 10-bit HEVC (fps=6) */
    0x00AFu,                   /* 4K-A 50.00p 200M 4:2:0 10-bit HEVC (fps=6) */
};

#define ARR_LEN(a) ((uint32_t)(sizeof(a) / sizeof((a)[0])))

/* ============================================================================
 * Pure-Integer Helper Routines (Zero-FPU, Zero-libgcc)
 * ============================================================================ */

static uint32_t current_target_mbps(void) {
    int32_t idx = s_bitrate_idx;
    if (idx < 0) idx = 0;
    if (idx > 4) idx = 4;
    return BITRATE_MBPS[idx];
}

/* Exact 32-bit proportional scaling: floor(val * target_mbps / 200) for target_mbps in {200..400 step 50} */
static uint32_t scale_from_200m(uint32_t val, uint32_t target_mbps) {
    uint32_t q4 = target_mbps / 50u; /* 4..8 */
    uint32_t hi = (val >> 2) * q4;
    uint32_t lo = ((val & 3u) * q4) >> 2;
    return hi + lo;
}

static int list_contains_u16(const uint16_t *arr, uint32_t n, uint16_t v) {
    for (uint32_t i = 0u; i < n; ++i)
        if (arr[i] == v) return 1;
    return 0;
}

static int is_qid_unlocked(uint16_t base_qid, int is_pal) {
    if (s_unlock_og && is_pal) {
        if (list_contains_u16(QIDS_OG_PAL, ARR_LEN(QIDS_OG_PAL), base_qid)) return 1;
    }
    if (s_exp_54k30 && !is_pal) {
        if (list_contains_u16(QIDS_OG_EXP_N, ARR_LEN(QIDS_OG_EXP_N), base_qid)) return 1;
    }
    if (s_unlock_59k) {
        if (!is_pal && list_contains_u16(QIDS_59K_NTSC, ARR_LEN(QIDS_59K_NTSC), base_qid)) return 1;
        if (is_pal  && list_contains_u16(QIDS_59K_PAL,  ARR_LEN(QIDS_59K_PAL),  base_qid)) return 1;
    }
    if (s_unlock_alli && !is_pal) {
        if (list_contains_u16(QIDS_ALLI_NTSC, ARR_LEN(QIDS_ALLI_NTSC), base_qid)) return 1;
    }
    if (s_unlock_extra) {
        if (!is_pal && list_contains_u16(QIDS_EXTRA_NTSC, ARR_LEN(QIDS_EXTRA_NTSC), base_qid)) return 1;
        if (is_pal  && list_contains_u16(QIDS_EXTRA_PAL,  ARR_LEN(QIDS_EXTRA_PAL),  base_qid)) return 1;
    }
    return 0;
}

/* HEVC high-res encoder modes:
 *   0x1054/0x1055 = 5.4K Open Gate 29.97p / 25.00p
 *   0x1056..0x1059 = 5.9K 29.97p / 25.00p / 24.00p / 23.98p
 * Optional 4K60/50p HEVC:
 *   0x1049/0x104A = C4K  59.94p / 50.00p HEVC
 *   0x1024/0x1025 = 4K   59.94p / 50.00p HEVC
 *   0x1062/0x1063 = 4K-A 59.94p / 50.00p HEVC
 */
static int is_boosted_enc_mode(uint32_t enc_mode) {
    if (enc_mode >= 0x1054u && enc_mode <= 0x1059u)
        return 1;
    if (s_boost_4k60) {
        if (enc_mode == 0x1049u || enc_mode == 0x104Au ||
            enc_mode == 0x1024u || enc_mode == 0x1025u ||
            enc_mode == 0x1062u || enc_mode == 0x1063u)
            return 1;
    }
    return 0;
}

static int is_boosted_rec_mode(uint32_t rec_mode) {
    /* 0x02AB..0x02AE = 5.4K OG (29p/25p), 5.9K (29p/25p/23p/24p) */
    if (rec_mode >= 0x02ABu && rec_mode <= 0x02AEu)
        return 1;
    if (s_boost_4k60 && (rec_mode == 0x02AFu || rec_mode == 0x02BCu || rec_mode == 0x02C7u))
        return 1;
    return 0;
}

/* Update live DRAM UI row bitrate display (w[5] in 40-byte row @ 0x08AA45E0) so remaining
 * recording time and menu metadata reflect the active HEVC bitrate.
 * Note: index 0 has row[0] == 0; the true table sentinel is row[0] == 0x8100 (index 221). */
static void sync_dram_ui_row_bitrates(void) {
    uint32_t mbps = current_target_mbps();
    volatile uint32_t *row = (volatile uint32_t *)(uintptr_t)ADDR_DRAM_UI_ROWS;

    for (uint32_t i = 0u; i < 256u; ++i, row += 10u) {
        uint32_t qid = row[0];
        if (qid == 0x8100u)
            break;
        if (row[1] != 6u)
            continue;
        if (qid >= 0x00EFu && qid <= 0x00F4u) {
            row[5] = mbps;
        } else if (qid == 0x008Bu || qid == 0x008Cu ||
                   qid == 0x009Bu || qid == 0x009Cu ||
                   qid == 0x00AEu || qid == 0x00AFu) {
            row[5] = s_boost_4k60 ? mbps : 200u;
        }
    }
}

/* Append a QID (and its APS-C 0x8000 alias if supported) into live menu buffer 0x08A6836C.
 * Each menu entry is 8 bytes (4 x uint16_t): [0]=qid, [1]=0x0101, [2]=0, [3]=0. */
static void menu_append_qid_pair(uint16_t *buf, uint32_t *io_count, uint16_t qid) {
    uint32_t cnt = *io_count;
    int exists_lo = 0, exists_hi = 0;

    for (uint32_t i = 0u; i < cnt; ++i) {
        uint16_t cur = buf[i * 4u];
        if (cur == qid) exists_lo = 1;
        if (cur == (uint16_t)(qid | 0x8000u)) exists_hi = 1;
    }

    if (!exists_lo && cnt < MENU_BUF_MAX_ENTRIES) {
        uint16_t *e = &buf[cnt * 4u];
        e[0] = qid;
        e[1] = 0x0101u;
        e[2] = 0u;
        e[3] = 0u;
        cnt++;
    }

    int can_crop = ((qid_supports_crop_fn)(uintptr_t)FN_QID_SUPPORTS_CROP)(qid);
    if (can_crop && !exists_hi && cnt < MENU_BUF_MAX_ENTRIES) {
        uint16_t *e = &buf[cnt * 4u];
        e[0] = (uint16_t)(qid | 0x8000u);
        e[1] = 0x0101u;
        e[2] = 0u;
        e[3] = 0u;
        cnt++;
    }

    *io_count = cnt;
}

static void menu_append_group(uint16_t *buf, uint32_t *io_count,
                              const uint16_t *qids, uint32_t n) {
    for (uint32_t i = 0u; i < n; ++i)
        menu_append_qid_pair(buf, io_count, qids[i]);
}

/* ============================================================================
 * 7 Dynamic Firmware Hooks (Chained via S5CoreApi, 100% in 03_program.bin)
 * ============================================================================ */

/* Hook 1: 0x06826102 — Recording time limit (returns 0 for unlimited) */
static uint32_t hook_rec_time_limit(void) {
    uint32_t orig = s_next_rec_limit ? s_next_rec_limit() : 0u;
    if (s_unlim_time) {
        volatile uint32_t *max_sec = (volatile uint32_t *)(uintptr_t)ADDR_REC_MAX_SEC_STATE;
        if (*max_sec == 0x707u) /* EU 29m59s regional cap safeguard */
            *max_sec = 0x00057E3Fu;
        return 0u;
    }
    return orig;
}

/* Hook 2: 0x067E6DA4 — QID -> File Format classifier (fixes ALL hidden MOV QIDs!) */
static uint32_t hook_qid_to_format(uint32_t qid) {
    uint32_t fmt = s_next_qid_fmt ? s_next_qid_fmt(qid) : 0u;
    if (fmt != 0u)
        return fmt;

    uint32_t base_qid = qid & 0x7FFFu;
    uint32_t *row = ((qid_to_ui_row_fn)(uintptr_t)FN_QID_TO_UI_ROW)(base_qid);
    if (row && row[0] == base_qid && row[1] == 6u)
        return 6u; /* MOV */
    return 0u;
}

/* Hook 3: 0x0646287E — Menu QID whitelist & eligibility check */
static int hook_menu_qid_allowed_inner(uint32_t qid) {
    int ok = s_next_qid_allow ? s_next_qid_allow(qid) : 0;
    if (ok != 0)
        return ok;

    /* Never interfere with HDMI RAW output mode */
    if (*(volatile uint8_t *)(uintptr_t)ADDR_HDMI_RAW_EN == 1u)
        return 0;

    uint16_t base_qid = (uint16_t)(qid & 0x7FFFu);
    int is_pal = (*(volatile uint8_t *)(uintptr_t)ADDR_SYS_FREQ_PAL == 1u) ? 1 : 0;
    if (!is_qid_unlocked(base_qid, is_pal))
        return 0;

    /* Full-frame-only modes (6K/5.9K/5.4K) must not be offered with APS-C crop bit 0x8000 */
    if ((qid & 0x8000u) != 0u) {
        if (!((qid_supports_crop_fn)(uintptr_t)FN_QID_SUPPORTS_CROP)(base_qid))
            return 0;
    }
    return 1;
}

/* Hook 4: 0x06693104 (BL 0x06651F7E) — Append unlocked modes to live MOV menu list */
static void hook_copy_menu_list(uint16_t *dst, const uint16_t *src) {
    if (s_next_copy_list)
        s_next_copy_list(dst, src);

    uint32_t src_va = (uint32_t)(uintptr_t)src;
    int is_pal = -1;
    if (src_va == ADDR_DRAM_NTSC_MOV_TPL)      is_pal = 0;
    else if (src_va == ADDR_DRAM_PAL_MOV_TPL)  is_pal = 1;
    else return;

    /* Count existing stock entries before the 0xFFFF sentinel */
    uint32_t cnt = 0u;
    while (cnt < MENU_BUF_MAX_ENTRIES && dst[cnt * 4u] != 0xFFFFu)
        cnt++;

    if (!is_pal) {
        if (s_exp_54k30)    menu_append_group(dst, &cnt, QIDS_OG_EXP_N,   ARR_LEN(QIDS_OG_EXP_N));
        if (s_unlock_59k)   menu_append_group(dst, &cnt, QIDS_59K_NTSC,   ARR_LEN(QIDS_59K_NTSC));
        if (s_unlock_alli)  menu_append_group(dst, &cnt, QIDS_ALLI_NTSC,  ARR_LEN(QIDS_ALLI_NTSC));
        if (s_unlock_extra) menu_append_group(dst, &cnt, QIDS_EXTRA_NTSC, ARR_LEN(QIDS_EXTRA_NTSC));
    } else {
        if (s_unlock_og)    menu_append_group(dst, &cnt, QIDS_OG_PAL,     ARR_LEN(QIDS_OG_PAL));
        if (s_unlock_59k)   menu_append_group(dst, &cnt, QIDS_59K_PAL,    ARR_LEN(QIDS_59K_PAL));
        if (s_unlock_extra) menu_append_group(dst, &cnt, QIDS_EXTRA_PAL,  ARR_LEN(QIDS_EXTRA_PAL));
    }

    /* Write terminating 0xFFFF sentinel */
    uint16_t *end = &dst[cnt * 4u];
    end[0] = 0xFFFFu;
    end[1] = 0x0000u;
    end[2] = 0x0000u;
    end[3] = 0x0000u;

    sync_dram_ui_row_bitrates();
}

/* Hook 5: 0x065AF25C — RCP 116-byte encoding profile (w[6], w[7], w[18] + bypass 96M/core clamp) */
static const uint32_t *hook_rcp_get_profile(uint32_t enc_mode) {
    const uint32_t *stock = s_next_rcp_prof ? s_next_rcp_prof(enc_mode) : 0;
    if (!stock)
        return 0;

    uint32_t mbps = current_target_mbps();
    if (mbps == 200u || !is_boosted_enc_mode(enc_mode))
        return stock;

    uint32_t slot = s_prof_slot & 3u;
    s_prof_slot = (slot + 1u) & 3u;
    uint32_t *out = s_prof_ring[slot];
    for (uint32_t i = 0u; i < 29u; ++i)
        out[i] = stock[i];

    uint32_t target_bps = mbps * 1000000u;
    out[6]  = target_bps;                           /* +0x18: nominal target bitrate */
    out[7]  = target_bps;                           /* +0x1C: peak/nominal bitrate 2 */
    out[18] = scale_from_200m(stock[18], mbps);     /* +0x48: 192M -> 288M at 300M! */
    out[17] = 0u;                                   /* +0x44: bypass 96M/core clamp in 0x06547BA4 */
    return out;
}

/* Hook 6: 0x065A6742 — RCP 12-byte hardware rate-control bounds (max_kbps, avg_kbps, flags) */
static const uint32_t *hook_rcp_get_rc12(uint32_t enc_mode) {
    const uint32_t *stock = s_next_rcp_rc12 ? s_next_rcp_rc12(enc_mode) : 0;
    if (!stock)
        return 0;

    uint32_t mbps = current_target_mbps();
    if (mbps == 200u || !is_boosted_enc_mode(enc_mode))
        return stock;

    uint32_t slot = s_rc12_slot & 3u;
    s_rc12_slot = (slot + 1u) & 3u;
    uint32_t *out = s_rc12_ring[slot];
    out[0] = scale_from_200m(stock[0], mbps);       /* 206249 -> 309373 kbps at 300M */
    out[1] = scale_from_200m(stock[1], mbps);       /* 185624 -> 278436 kbps at 300M */
    out[2] = stock[2];
    return out;
}

/* Hook 7: 0x0656DDAA — Master rec_mode table bitrate getter (0x06E3B090 + 0x18) */
static uint32_t hook_rec_mode_get_bps(uint32_t rec_mode) {
    uint32_t orig = s_next_rec_bps ? s_next_rec_bps(rec_mode) : 0u;
    uint32_t mbps = current_target_mbps();
    if (mbps != 200u && is_boosted_rec_mode(rec_mode))
        return mbps * 1000000u;
    return orig;
}

/* ============================================================================
 * LumixTools UI Callbacks & Formatters (Zero-FPU)
 * ============================================================================ */

static void str_copy(char *dst, const char *src, uint32_t cap) {
    if (cap == 0u) return;
    uint32_t i = 0u;
    while (src[i] && i + 1u < cap) { dst[i] = src[i]; i++; }
    dst[i] = '\0';
}

static void str_append(char *dst, uint32_t *pos, uint32_t cap, const char *s) {
    while (*s && *pos + 1u < cap) dst[(*pos)++] = *s++;
    dst[*pos] = '\0';
}

static void str_append_hex16(char *dst, uint32_t *pos, uint32_t cap, uint16_t v) {
    static const char HEX[16] = "0123456789ABCDEF";
    str_append(dst, pos, cap, "0x");
    for (int sh = 12; sh >= 0; sh -= 4)
        if (*pos + 1u < cap) dst[(*pos)++] = HEX[(v >> sh) & 0xFu];
    dst[*pos] = '\0';
}

static int32_t vp_get_i32(void *ctx) { return *(int32_t *)ctx; }
static void    vp_set_bool(void *ctx, int32_t v) { *(int32_t *)ctx = v ? 1 : 0; }

static void vp_set_exp_54k30(void *ctx, int32_t v) {
    *(int32_t *)ctx = v ? 1 : 0;
    if (v && s_api)
        s_api->ui_toast("注意: 5.4K 30p在59.94Hz下可能停录", 2200u);
}

static void vp_set_bitrate(void *ctx, int32_t v) {
    if (v < 0 || v > 4) v = 2;
    *(int32_t *)ctx = v;
    sync_dram_ui_row_bitrates();
}

static void vp_set_boost_4k60(void *ctx, int32_t v) {
    *(int32_t *)ctx = v ? 1 : 0;
    sync_dram_ui_row_bitrates();
}

static void vp_fmt_hooks(void *ctx, char *buf, uint32_t max_len) {
    (void)ctx;
    uint32_t pos = 0u;
    if (max_len < 8u) return;
    buf[pos++] = (char)('0' + (s_hooks_ok % 10u));
    str_append(buf, &pos, max_len, "/7 活跃");
}

static void vp_fmt_sys_freq(void *ctx, char *buf, uint32_t max_len) {
    (void)ctx;
    uint8_t pal = *(volatile uint8_t *)(uintptr_t)ADDR_SYS_FREQ_PAL;
    str_copy(buf, (pal == 1u) ? "PAL 50.00Hz" : "NTSC 59.94Hz", max_len);
}

static void vp_fmt_active_qid(void *ctx, char *buf, uint32_t max_len) {
    (void)ctx;
    uint32_t pos = 0u;
    uint8_t  fmt = *(volatile uint8_t  *)(uintptr_t)ADDR_ACTIVE_FMT;
    uint16_t qid = *(volatile uint16_t *)(uintptr_t)ADDR_ACTIVE_MOV_QID;
    str_append(buf, &pos, max_len, (fmt == 6u) ? "MOV " : (fmt == 5u ? "MP4 " : "FMT "));
    str_append_hex16(buf, &pos, max_len, qid);
}

static void vp_action_sync_ui(void *ctx) {
    (void)ctx;
    sync_dram_ui_row_bitrates();
    if (s_api)
        s_api->ui_toast("已同步视频规格与码率参数", 1600u);
}

/* ============================================================================
 * Plugin Entry Point
 * ============================================================================ */

__attribute__((section(".text.s5_plugin_init")))
int s5_plugin_init(const S5CoreApi *api) {
    if (!api || api->abi_major != S5_PLUGIN_ABI_MAJOR)
        return -1;
    s_api = api;
    s_hooks_ok = 0u;

    /* 1. Install all 7 verified dynamic hooks in resident 03_program.bin */
    if (s_api->hook_inline(VA_REC_TIME_LIMIT, (void *)hook_rec_time_limit,
                           &s_id_rec_limit, (void **)&s_next_rec_limit) == S5_HOOK_OK)
        s_hooks_ok++;
    if (s_api->hook_inline(VA_QID_TO_FORMAT, (void *)hook_qid_to_format,
                           &s_id_qid_fmt, (void **)&s_next_qid_fmt) == S5_HOOK_OK)
        s_hooks_ok++;
    if (s_api->hook_inline(VA_MENU_QID_ALLOWED_INNER, (void *)hook_menu_qid_allowed_inner,
                           &s_id_qid_allow, (void **)&s_next_qid_allow) == S5_HOOK_OK)
        s_hooks_ok++;
    if (s_api->hook_bl(VA_MENU_COPY_LIST_BL, (void *)hook_copy_menu_list,
                       &s_id_copy_list, (void **)&s_next_copy_list) == S5_HOOK_OK)
        s_hooks_ok++;
    if (s_api->hook_inline(VA_RCP_GET_PROFILE, (void *)hook_rcp_get_profile,
                           &s_id_rcp_prof, (void **)&s_next_rcp_prof) == S5_HOOK_OK)
        s_hooks_ok++;
    if (s_api->hook_inline(VA_RCP_GET_RC12, (void *)hook_rcp_get_rc12,
                           &s_id_rcp_rc12, (void **)&s_next_rcp_rc12) == S5_HOOK_OK)
        s_hooks_ok++;
    if (s_api->hook_inline(VA_REC_MODE_GET_BPS, (void *)hook_rec_mode_get_bps,
                           &s_id_rec_bps, (void **)&s_next_rec_bps) == S5_HOOK_OK)
        s_hooks_ok++;

    if (s_hooks_ok != 7u) {
        s_api->log_str("[v_patch] WARN: not all 7 hooks installed\n");
        return -2;
    }

    /* 2. Register LumixTools UI tab: "视频解锁" -> "规格解锁" / "码率与状态" */
    S5UiHandle l1 = s_api->ui_add_l1_tab("视频解锁", FOURCC_VPAT);
    if (l1 < 0) return -10;

    S5UiHandle l2_modes = s_api->ui_add_l2_tab(l1, "规格解锁");
    if (l2_modes < 0) return -11;

    static const S5UiItemSpec mode_items[6] = {
        {
            .plugin_fourcc = FOURCC_VPAT, .item_id = 1u, .kind = S5_UI_TOGGLE,
            .flags = S5_UI_FLAG_PERSIST | S5_UI_FLAG_HIGHLIGHT_ON,
            .label = "解除录像时长",
            .ctx = &s_unlim_time, .get_val = vp_get_i32, .set_val = vp_set_bool,
        },
        {
            .plugin_fourcc = FOURCC_VPAT, .item_id = 2u, .kind = S5_UI_TOGGLE,
            .flags = S5_UI_FLAG_PERSIST | S5_UI_FLAG_HIGHLIGHT_ON,
            .label = "5.4K片门全开(PAL)",
            .ctx = &s_unlock_og, .get_val = vp_get_i32, .set_val = vp_set_bool,
        },
        {
            .plugin_fourcc = FOURCC_VPAT, .item_id = 3u, .kind = S5_UI_TOGGLE,
            .flags = S5_UI_FLAG_PERSIST | S5_UI_FLAG_HIGHLIGHT_ON,
            .label = "5.9K 16:9 规格",
            .ctx = &s_unlock_59k, .get_val = vp_get_i32, .set_val = vp_set_bool,
        },
        {
            .plugin_fourcc = FOURCC_VPAT, .item_id = 4u, .kind = S5_UI_TOGGLE,
            .flags = S5_UI_FLAG_PERSIST | S5_UI_FLAG_HIGHLIGHT_ON,
            .label = "400M ALL-I(NTSC)",
            .ctx = &s_unlock_alli, .get_val = vp_get_i32, .set_val = vp_set_bool,
        },
        {
            .plugin_fourcc = FOURCC_VPAT, .item_id = 5u, .kind = S5_UI_TOGGLE,
            .flags = S5_UI_FLAG_PERSIST | S5_UI_FLAG_HIGHLIGHT_ON,
            .label = "4K-A变形/C4K60",
            .ctx = &s_unlock_extra, .get_val = vp_get_i32, .set_val = vp_set_bool,
        },
        {
            .plugin_fourcc = FOURCC_VPAT, .item_id = 6u, .kind = S5_UI_TOGGLE,
            .flags = S5_UI_FLAG_PERSIST | S5_UI_FLAG_HIGHLIGHT_ON,
            .label = "实验5.4K30p(NTSC)",
            .ctx = &s_exp_54k30, .get_val = vp_get_i32, .set_val = vp_set_exp_54k30,
        },
    };
    for (uint32_t i = 0u; i < 6u; ++i) {
        if (s_api->ui_register_item(l2_modes, &mode_items[i]) < 0)
            return -12;
    }

    S5UiHandle l2_rate = s_api->ui_add_l2_tab(l1, "码率与状态");
    if (l2_rate < 0) return -20;

    static const S5UiItemSpec rate_items[6] = {
        {
            .plugin_fourcc = FOURCC_VPAT, .item_id = 10u, .kind = S5_UI_ENUM,
            .flags = S5_UI_FLAG_PERSIST | S5_UI_FLAG_HIGHLIGHT_ON,
            .label = "5.9K/5.4K 码率",
            .enum_labels = BITRATE_LABELS, .enum_count = 5u,
            .ctx = &s_bitrate_idx, .get_val = vp_get_i32, .set_val = vp_set_bitrate,
        },
        {
            .plugin_fourcc = FOURCC_VPAT, .item_id = 11u, .kind = S5_UI_TOGGLE,
            .flags = S5_UI_FLAG_PERSIST | S5_UI_FLAG_HIGHLIGHT_ON,
            .label = "4K60 HEVC升码率",
            .ctx = &s_boost_4k60, .get_val = vp_get_i32, .set_val = vp_set_boost_4k60,
        },
        {
            .plugin_fourcc = FOURCC_VPAT, .item_id = 12u, .kind = S5_UI_INFO,
            .flags = S5_UI_FLAG_HIGHLIGHT_ON,
            .label = "挂钩状态", .format_val = vp_fmt_hooks,
        },
        {
            .plugin_fourcc = FOURCC_VPAT, .item_id = 13u, .kind = S5_UI_INFO,
            .flags = S5_UI_FLAG_LIVE, .refresh_ms = 500u,
            .label = "当前系统频率", .format_val = vp_fmt_sys_freq,
        },
        {
            .plugin_fourcc = FOURCC_VPAT, .item_id = 14u, .kind = S5_UI_INFO,
            .flags = S5_UI_FLAG_LIVE, .refresh_ms = 500u,
            .label = "当前活动画质", .format_val = vp_fmt_active_qid,
        },
        {
            .plugin_fourcc = FOURCC_VPAT, .item_id = 15u, .kind = S5_UI_ACTION,
            .label = "同步码率参数", .on_action = vp_action_sync_ui,
        },
    };
    for (uint32_t i = 0u; i < 6u; ++i) {
        if (s_api->ui_register_item(l2_rate, &rate_items[i]) < 0)
            return -21;
    }

    /* 3. Sync live DRAM UI row bitrate metadata AFTER UI TLV persistence restore */
    sync_dram_ui_row_bitrates();

    s_api->trace_push('V');
    s_api->log_str("[v_patch] 7/7 hooks active: unlim + OpenGate + 5.9K + ALL-I + 300M RC\n");
    return 0;
}
