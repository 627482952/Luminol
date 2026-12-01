/* Unified Video Unlock + 5.9K/OpenGate 265 Mbps Rate-Control Plugin: v_og260.s5p (strict FAT32 8.3)
 *
 * Fuses Luminol's v_patch.s5p (anchor-guarded MC801 V2.90 safety, zero-hook 0x067E6DD8 MOV format
 * jump-table data patch, instant live UI menu sync, A:\VOG260.LOG readback telemetry, and unified
 * "视频解锁" Luminol tab) with og260.s5p (Round-4 real-HW verified 265 Mbps HEVC rate-control +
 * VBV2 boost, non-destructive NTSC + PAL menu append preserving 100% stock modes, and 99h59m59s
 * unlimited recording timer) into a single conflict-free relocatable plugin:
 *
 *   1. Multi-Anchor Firmware Guard & Mutual-Exclusion Check (inherited from v_patch.c):
 *        - Verifies all 11 core MC801 V2.90 03_program signature anchors BEFORE touching RAM.
 *        - Detects if standalone v_patch.s5p already patched 0x068261B6 / 0x06F15E94 and aborts
 *          cleanly with 0 writes / 0 hooks instead of colliding.
 *        - Verifies all 13 0x067E6DD8 MOV format jump-table entries (0x03FA/0x03FC) and all 6
 *          struct_74C[+0x654] VBV2 anchors (182,400..300,000).
 *
 *   2. Minimal-Invasion Hybrid Patching (Data Patch > BL Hook > Inline Hook):
 *        - Data Patch A (0 hooks): 13 aligned uint32_t words in 0x067E6DD8 (0x03FA -> 0x03FC),
 *          eliminating og260's 6-byte inline code hook on 0x067E6DA4 while enabling all 6x
 *          4K/C4K/4K-A 400M ALL-I + 3x FHD 200M ALL-I + 4x Extra MOV modes.
 *        - Data Patch B (0 hooks): 6 aligned uint32_t words in struct_74C[+0x654] VBV2 refill
 *          rate (0x069C0FC4..0x069C3440: 182,400 -> eff_mbps * 977 KiB/s), atomic restore on
 *          200M / OFF / hot-unload / dram_sleep.
 *        - Data Patch C (anchor-guarded instant live menu sync): immediately updates live UI table
 *          0x08A6836C on init & UI toggles when verified to hold stock NTSC MOV (34 entries) or
 *          PAL MOV (22 entries) — safely skipping MP4/non-MOV tables and strictly capped at the
 *          real hardware buffer boundary of 92 entries (0x08A6836C..0x08A68653, before 0x08A68654).
 *          Preserves 100% of stock 8-bit and 10-bit modes without overwriting any stock slots!
 *        - 6 Clean 4B Chained Hooks (all restored byte-for-byte on hot-unload / dram_sleep):
 *            * 0x06826102 (inline 4B): Unlimited recording time + 0x08CC2048 0x707 -> 0x57E3F
 *            * 0x0646287E (inline 4B): Dynamic QID validator (HDMI RAW safe, NTSC/PAL isolated, crop-safe)
 *            * 0x06693104 (BL     4B): Non-destructive MOV menu append (NTSC 0x08A68B6C / PAL 0x08A68C84)
 *            * 0x065AF25C (inline 4B): Write-once immutable HEVC profile table (12 x 64B slots)
 *            * 0x065A6742 (inline 4B): Write-once immutable HEVC rc12 table (12 x 64B slots)
 *            * 0x0656DDAA (inline 4B): Recording bitrate reporting (0x02AB..0x02AE)
 *
 *   3. DDR-Safe Per-Mode ABI-v3 Bitrate Ceilings (91.00 MiB fixed HEVC pool @ 07:0x0773E3C0):
 *        - 0x1054 (5.4K OG 29.97p, 0x00F0) & 0x1056 (5.9K 29.97p, 0x00F4): up to 265 Mbps (88.90 MiB)
 *        - 0x1055 (5.4K OG 25.00p, 0x00EF) & 0x1057 (5.9K 25.00p, 0x00F3): up to 210 Mbps (88.60 MiB)
 *        - 0x1058 (5.9K 24.00p)            & 0x1059 (5.9K 23.98p, 0x00F1): 200 Mbps (lifts 192M clamp)
 *        - 0x00ED (6K OG 23.98p):           100% untouched stock 200 Mbps (strict OOM redline!)
 *        - 4K/C4K/4K-A ALL-I (0x0090..B8):  100% untouched stock 400 Mbps 4:2:2 10-bit H.264!
 *
 * ZERO FPU/VFP, ZERO libc/heap, ZERO SD I/O inside hooks or dram_sleep teardown, stack <= 256 B.
 */
#include <stddef.h>
#include "s5_plugin_abi.h"
#include "common/s5_common.h"

#define FOURCC_VOG2                  0x32474F56u /* "VOG2" */

/* Verified MC801 V2.90 03_program.bin hook sites (all clear of S5_PROTECTED_RANGES) */
#define VA_VP_REC_LIMIT              0x06826102u
#define VA_VP_QID_ALLOW              0x0646287Eu
#define VA_VP_MENU_COPY_BL           0x06693104u
#define VA_VP_RCP_PROF               0x065AF25Cu
#define VA_VP_RCP_RC12               0x065A6742u
#define VA_VP_REC_BPS                0x0656DDAAu

/* Verified MC801 V2.90 firmware helpers & DRAM globals */
#define VP_FN_QID_SUPPORTS_CROP      0x0645DCE1u
#define VP_ADDR_CROP_MODE_0646       0x08CC5485u
#define VP_ADDR_HDMI_RAW_EN          0x08CC59E6u
#define VP_ADDR_SYS_FREQ_PAL         0x08CC59ECu
#define VP_ADDR_REC_MAX_SEC_STATE    0x08CC2048u
#define VP_ADDR_LIVE_UI_MENU         0x08A6836Cu
#define VP_ADDR_DRAM_NTSC_MOV_TPL    0x08A68B6Cu
#define VP_ADDR_DRAM_PAL_MOV_TPL     0x08A68C84u
#define VP_ADDR_DRAM_UI_ROWS         0x08AA45E0u

/* Exact disassembly-verified capacity of 0x08A6836C..0x08A68653 (next stock table starts @ 0x08A68654!) */
#define VP_MENU_BUF_MAX_ENTRIES      92u
#define VP_NTSC_STOCK_CNT            34u
#define VP_PAL_STOCK_CNT             22u

#define VP_ENC_MODE_FIRST            0x1054u
#define VP_ENC_MODE_COUNT            6u   /* 0x1054..0x1059 */
#define VP_BOOST_LEVELS              2u   /* idx 1=250M, idx 2=265M */
#define VP_IMMUTABLE_SLOTS           (VP_ENC_MODE_COUNT * VP_BOOST_LEVELS) /* 12 permanent slots */

/* Binary-verified HEVCRateCtrl secondary VBV2 refill rate (struct_74C[+0x654]) */
#define VP_S74C_VBV2_STOCK           182400u
#define VP_S74C_VBV2_MAX_SAFE        300000u
#define VP_S74C_VBV2_KIB_PER_MBPS    977u

#define VOG_BR_200M                  0
#define VOG_BR_250M                  1
#define VOG_BR_265M                  2
#define VOG_BR_COUNT                 3u

#define VOG_LIVE_SKIP                0u
#define VOG_LIVE_NTSC                1u
#define VOG_LIVE_PAL                 2u

typedef struct {
    uint32_t addr;
    uint16_t expected;
} VogAnchor16;

typedef struct {
    uint32_t addr;
    uint32_t unlock_val;
    uint32_t stock_val;
    uint8_t  is_alli; /* 1 = gated by s_alli_en, 0 = extra MOV mode (always on when s_enabled) */
} VogFmtPatch32;

/* 11 core MC801 V2.90 03_program.bin signature anchors (exact v_patch.c set; 0x068261B6 requires stock 0x4628) */
static const VogAnchor16 k_core_anchors[] = {
    { 0x066B493Au, 0x2801u },
    { 0x066B493Eu, 0xB2E0u },
    { 0x066B4952u, 0x486Bu },
    { 0x066B4956u, 0xBD10u },
    { 0x06F15E8Cu, 0x00CEu },
    { 0x06F15E98u, 0xFFFFu },
    { 0x07089604u, 0x00CEu },
    { 0x07089634u, 0xFFFFu },
    { 0x068261B4u, 0x460Du },
    { 0x068261B6u, 0x4628u },
    { 0x068261B8u, 0xE8BDu },
};

/* 13 aligned uint32_t MOV format jump-table entries @ 0x067E6DD8 + (qid-2)*4 (0x03FA -> 0x03FC)
 * Replaces og260's 6-byte inline code hook on 0x067E6DA4 with zero-hook atomic data writes!
 * (6K/5.4K/5.9K 0x00ED/EF/F0/F1/F3/F4 and 0x008B/8C are already 0x03FC in stock firmware.) */
static const VogFmtPatch32 k_fmt_tbl[] = {
    { 0x067E7010u, 0x000003FCu, 0x000003FAu, 1u }, /* 0x0090 C4K  29.97p 400M ALL-I */
    { 0x067E7030u, 0x000003FCu, 0x000003FAu, 1u }, /* 0x0098 C4K  23.98p 400M ALL-I */
    { 0x067E705Cu, 0x000003FCu, 0x000003FAu, 1u }, /* 0x00A3 4K   29.97p 400M ALL-I */
    { 0x067E7074u, 0x000003FCu, 0x000003FAu, 1u }, /* 0x00A9 4K   23.98p 400M ALL-I */
    { 0x067E70A4u, 0x000003FCu, 0x000003FAu, 1u }, /* 0x00B5 4K-A 29.97p 400M ALL-I */
    { 0x067E70B0u, 0x000003FCu, 0x000003FAu, 1u }, /* 0x00B8 4K-A 23.98p 400M ALL-I */
    { 0x067E70C0u, 0x000003FCu, 0x000003FAu, 1u }, /* 0x00BC FHD  59.94p 200M ALL-I */
    { 0x067E70F8u, 0x000003FCu, 0x000003FAu, 1u }, /* 0x00CA FHD  29.97p 200M ALL-I */
    { 0x067E7110u, 0x000003FCu, 0x000003FAu, 1u }, /* 0x00D0 FHD  23.98p 200M ALL-I */
    { 0x067E7088u, 0x000003FCu, 0x000003FAu, 0u }, /* 0x00AE 4K-A 59.94p 200M */
    { 0x067E708Cu, 0x000003FCu, 0x000003FAu, 0u }, /* 0x00AF 4K-A 50.00p 200M PAL */
    { 0x067E70A0u, 0x000003FCu, 0x000003FAu, 0u }, /* 0x00B4 4K-A 29.97p 150M 10-bit */
    { 0x067E70ACu, 0x000003FCu, 0x000003FAu, 0u }, /* 0x00B7 4K-A 23.98p 150M 10-bit */
};

static const uint32_t VP_S74C_VBV2_ADDR[VP_ENC_MODE_COUNT] = {
    0x069C0FC4u, /* 0x1054: 5.4K OpenGate 29.97p */
    0x069C1710u, /* 0x1055: 5.4K OpenGate 25.00p */
    0x069C1E5Cu, /* 0x1056: 5.9K 29.97p */
    0x069C25A8u, /* 0x1057: 5.9K 25.00p */
    0x069C2CF4u, /* 0x1058: 5.9K 24.00p */
    0x069C3440u, /* 0x1059: 5.9K 23.98p */
};

static const uint32_t VP_BITRATE_MBPS[VOG_BR_COUNT] = { 200u, 250u, 265u };
static const char *const VOG_BR_LABELS[VOG_BR_COUNT] = {
    "200M (原厂)", "250M (稳态)", "265M (满血安全)",
};

static const uint16_t VP_QIDS_OG_NTSC[]    = { 0x00F0u, 0x00EDu }; /* 5.4K OG 29.97p (265M) + 6K OG 23.98p (200M stock) */
static const uint16_t VP_QIDS_OG_PAL[]     = { 0x00EFu };          /* 5.4K OG 25.00p (210M) */
static const uint16_t VP_QIDS_59K_NTSC[]   = { 0x00F4u, 0x00F1u }; /* 5.9K 29.97p (265M) + 5.9K 23.98p (200M) */
static const uint16_t VP_QIDS_59K_PAL[]    = { 0x00F3u };          /* 5.9K 25.00p (210M) */
static const uint16_t VP_QIDS_ALLI_NTSC[]  = {
    0x0090u, 0x0098u, /* C4K  29.97p / 23.98p 400M ALL-I */
    0x00A3u, 0x00A9u, /* 4K   29.97p / 23.98p 400M ALL-I */
    0x00B5u, 0x00B8u, /* 4K-A 29.97p / 23.98p 400M ALL-I */
    0x00BCu, 0x00CAu, 0x00D0u, /* FHD 59.94p / 29.97p / 23.98p 200M ALL-I */
};
static const uint16_t VP_QIDS_EXTRA_NTSC[] = { 0x008Bu, 0x00AEu, 0x00B4u, 0x00B7u };
static const uint16_t VP_QIDS_EXTRA_PAL[]  = { 0x008Cu, 0x00AFu };

#define VP_ARR_LEN(a) ((uint32_t)(sizeof(a) / sizeof((a)[0])))

typedef int             (*vp_qid_supports_crop_fn)(uint32_t qid);
typedef uint32_t        (*orig_rec_limit_fn)(void);
typedef int             (*orig_qid_allow_fn)(uint32_t qid);
typedef void            (*orig_menu_copy_fn)(uint16_t *dst, const uint16_t *src);
typedef const uint32_t *(*orig_rcp_prof_fn)(uint32_t enc_mode);
typedef const uint32_t *(*orig_rcp_rc12_fn)(uint32_t enc_mode);
typedef uint32_t        (*orig_rec_bps_fn)(uint32_t rec_mode);

/* Dedicated 64B-isolated spinlock and callback-quiescence counter (zero false sharing) */
static volatile uint32_t s_vp_lock     __attribute__((aligned(64))) = 0u;
static volatile uint32_t s_active_cbs  __attribute__((aligned(64))) = 0u;

/* Permanent write-once immutable tables (64B-aligned per slot; NEVER overwritten once ready!) */
static uint32_t         s_vp_prof_tbl[VP_IMMUTABLE_SLOTS][32] __attribute__((aligned(64)));
static volatile uint8_t s_vp_prof_ready[VP_IMMUTABLE_SLOTS];
static uint32_t         s_vp_rc12_tbl[VP_IMMUTABLE_SLOTS][16] __attribute__((aligned(64)));
static volatile uint8_t s_vp_rc12_ready[VP_IMMUTABLE_SLOTS];

static char             s_log_buf[240];

static const S5CoreApi *s_api             = 0;
static int32_t          s_enabled         = 1;
static int32_t          s_br_idx          = VOG_BR_265M;
static int32_t          s_og_en           = 1;
static int32_t          s_alli_en         = 1;

static volatile uint8_t s_deinited        = 0u;
static volatile uint8_t s_committed       = 0u; /* Set ONLY after ALL anchors + 6/6 hooks succeed */
static uint8_t          s_anchors_ok      = 0u;
static uint8_t          s_core_valid      = 0u;
static uint8_t          s_conflict_vpatch = 0u;
static uint8_t          s_fmt_ok          = 0u;
static uint8_t          s_fmt_applied     = 0u;
static uint8_t          s_hooks_ok        = 0u;
static uint8_t          s_live_kind       = VOG_LIVE_SKIP;
static uint8_t          s_live_entries    = 0u;
static volatile uint8_t s_rec_max_upgraded = 0u;

static S5HookId         s_hk_limit        = S5_HOOK_INVALID_ID;
static S5HookId         s_hk_allow        = S5_HOOK_INVALID_ID;
static S5HookId         s_hk_menu         = S5_HOOK_INVALID_ID;
static S5HookId         s_hk_prof         = S5_HOOK_INVALID_ID;
static S5HookId         s_hk_rc12         = S5_HOOK_INVALID_ID;
static S5HookId         s_hk_bps          = S5_HOOK_INVALID_ID;

static orig_rec_limit_fn s_next_limit     = 0;
static orig_qid_allow_fn s_next_allow     = 0;
static orig_menu_copy_fn s_next_menu      = 0;
static orig_rcp_prof_fn  s_next_prof      = 0;
static orig_rcp_rc12_fn  s_next_rc12      = 0;
static orig_rec_bps_fn   s_next_bps       = 0;

/* Bounded ARMv7 LDREX/STREX spinlock (guaranteed Rd != Rt && Rd != Rn via earlyclobber) */
static __attribute__((noinline)) int vog_spin_lock(volatile uint32_t *lock, uint32_t max_tries) {
    for (uint32_t tries = 0u; tries < max_tries; ++tries) {
        uint32_t cur, st;
        uint32_t one = 1u;
        __asm__ volatile(
            "ldrex %0, [%3]\n\t"
            "cmp   %0, #0\n\t"
            "bne   1f\n\t"
            "strex %1, %2, [%3]\n\t"
            "b     2f\n\t"
            "1:\n\t"
            "clrex\n\t"
            "mov   %1, #1\n\t"
            "2:\n\t"
            : "=&r"(cur), "=&r"(st)
            : "r"(one), "r"(lock)
            : "cc", "memory"
        );
        if (cur == 0u && st == 0u) {
            __asm__ volatile("dmb ish" ::: "memory");
            return 1;
        }
    }
    return 0;
}

static inline void vog_spin_unlock(volatile uint32_t *lock) {
    __asm__ volatile("dmb ish" ::: "memory");
    *lock = 0u;
    __asm__ volatile("dsb ish" ::: "memory");
}

static inline void vog_cb_enter(void) {
    (void)s5_atomic_fetch_add_u32(&s_active_cbs, 1u);
    s5_dmb_sy();
}

static inline void vog_cb_leave(void) {
    s5_dmb_sy();
    (void)s5_atomic_fetch_add_u32(&s_active_cbs, 0xFFFFFFFFu);
}

static int vog_is_active(void) {
    return (!s_deinited && s_committed && s_core_valid && !s_conflict_vpatch && s_enabled) ? 1 : 0;
}

static uint32_t vog_eff_br_idx(void) {
    if (!vog_is_active())
        return 0u;
    if (s_br_idx < 0 || s_br_idx >= (int32_t)VOG_BR_COUNT)
        return (uint32_t)VOG_BR_265M;
    return (uint32_t)s_br_idx;
}

static uint32_t vog_scale_from_200m(uint32_t val, uint32_t eff_mbps) {
    uint32_t q = val / 200u;
    uint32_t r = val % 200u;
    return q * eff_mbps + (r * eff_mbps) / 200u;
}

static uint32_t vog_enc_mode_max_mbps(uint32_t enc_mode) {
    switch (enc_mode) {
    case 0x1054u:
    case 0x1056u:
        return 265u;
    case 0x1055u:
    case 0x1057u:
        return 210u;
    case 0x1058u:
    case 0x1059u:
        return 200u;
    default:
        return 200u;
    }
}

static uint32_t vog_clamp_enc_mbps(uint32_t enc_mode, uint32_t target_mbps) {
    uint32_t cap = vog_enc_mode_max_mbps(enc_mode);
    return (target_mbps > cap) ? cap : target_mbps;
}

static uint32_t vog_rec_mode_max_mbps(uint32_t rec_mode) {
    if (rec_mode == 0x02ABu || rec_mode == 0x02ACu) {
        uint32_t is_pal = (*(const volatile uint8_t *)(uintptr_t)VP_ADDR_SYS_FREQ_PAL == 1u) ? 1u : 0u;
        return is_pal ? 210u : 265u;
    }
    return 200u;
}

static int vog_list_has_u16(const uint16_t *arr, uint32_t n, uint16_t v) {
    for (uint32_t i = 0u; i < n; ++i)
        if (arr[i] == v) return 1;
    return 0;
}

static int vog_is_qid_unlocked(uint16_t base_qid, int is_pal) {
    if (!vog_is_active())
        return 0;
    if (is_pal) {
        if (s_og_en && vog_list_has_u16(VP_QIDS_OG_PAL, VP_ARR_LEN(VP_QIDS_OG_PAL), base_qid))
            return 1;
        if (vog_list_has_u16(VP_QIDS_59K_PAL, VP_ARR_LEN(VP_QIDS_59K_PAL), base_qid))
            return 1;
        if (vog_list_has_u16(VP_QIDS_EXTRA_PAL, VP_ARR_LEN(VP_QIDS_EXTRA_PAL), base_qid))
            return 1;
    } else {
        if (s_og_en && vog_list_has_u16(VP_QIDS_OG_NTSC, VP_ARR_LEN(VP_QIDS_OG_NTSC), base_qid))
            return 1;
        if (vog_list_has_u16(VP_QIDS_59K_NTSC, VP_ARR_LEN(VP_QIDS_59K_NTSC), base_qid))
            return 1;
        if (s_alli_en && vog_list_has_u16(VP_QIDS_ALLI_NTSC, VP_ARR_LEN(VP_QIDS_ALLI_NTSC), base_qid))
            return 1;
        if (vog_list_has_u16(VP_QIDS_EXTRA_NTSC, VP_ARR_LEN(VP_QIDS_EXTRA_NTSC), base_qid))
            return 1;
    }
    return 0;
}

static int vog_is_boosted_enc_mode(uint32_t enc_mode) {
    return (enc_mode >= VP_ENC_MODE_FIRST &&
            enc_mode < VP_ENC_MODE_FIRST + VP_ENC_MODE_COUNT) ? 1 : 0;
}

static int vog_is_boosted_rec_mode(uint32_t rec_mode) {
    return (rec_mode >= 0x02ABu && rec_mode <= 0x02AEu) ? 1 : 0;
}

/* ========================= Anchor Verification & Data-Table Patches ========================= */

static int vog_write_u32_verified(uint32_t va, uint32_t val, int sync_icache) {
    volatile uint32_t *p = (volatile uint32_t *)(uintptr_t)va;
    *p = val;
    s5_dmb_sy();
    if (s_api && s_api->dcache_clean_inv)
        s_api->dcache_clean_inv(va, 4u);
    if (sync_icache && s_api && s_api->icache_sync_smp)
        s_api->icache_sync_smp(va & ~3u, 8u);
    return (*p == val) ? 1 : 0;
}

static int vog_verify_core_anchors(void) {
    uint32_t n = VP_ARR_LEN(k_core_anchors);
    uint8_t ok = 0u;

    /* Detect conflict with standalone v_patch.s5p BEFORE anything else */
    uint16_t wl_tail = s5_mmio_rd16(0x06F15E94u);
    uint16_t rec_ins = s5_mmio_rd16(0x068261B6u);
    s_conflict_vpatch = (wl_tail == 0x00EDu || rec_ins == 0x2000u) ? 1u : 0u;

    for (uint32_t i = 0u; i < n; ++i) {
        if (s5_mmio_rd16(k_core_anchors[i].addr) == k_core_anchors[i].expected)
            ok++;
    }
    s_anchors_ok = ok;

    /* Aggregate validation: ALL 11 core anchors + ALL 13 0x067E6DD8 format entries + ALL 6 VBV2 slots
     * MUST validate before ANY hook is installed or ANY RAM word is mutated. */
    int fmt_valid = 1;
    uint32_t fmt_n = VP_ARR_LEN(k_fmt_tbl);
    for (uint32_t i = 0u; i < fmt_n; ++i) {
        uint32_t cur = s5_mmio_rd32(k_fmt_tbl[i].addr);
        if (cur != k_fmt_tbl[i].stock_val && cur != k_fmt_tbl[i].unlock_val) {
            fmt_valid = 0;
            break;
        }
    }

    int vbv_valid = 1;
    for (uint32_t i = 0u; i < VP_ENC_MODE_COUNT; ++i) {
        uint32_t cur = s5_mmio_rd32(VP_S74C_VBV2_ADDR[i]);
        if (cur < VP_S74C_VBV2_STOCK || cur > VP_S74C_VBV2_MAX_SAFE) {
            vbv_valid = 0;
            break;
        }
    }

    s_core_valid = (ok == (uint8_t)n && !s_conflict_vpatch && fmt_valid && vbv_valid) ? 1u : 0u;
    return (int)s_core_valid;
}

static void vog_sync_fmt_table(int force_stock) {
    if (!s_core_valid)
        return;

    uint32_t n = VP_ARR_LEN(k_fmt_tbl);
    /* Verify every slot is either exact stock 0x03FA or our 0x03FC before touching any word */
    for (uint32_t i = 0u; i < n; ++i) {
        uint32_t cur = s5_mmio_rd32(k_fmt_tbl[i].addr);
        if (cur != k_fmt_tbl[i].stock_val && cur != k_fmt_tbl[i].unlock_val) {
            s_fmt_ok = 0u;
            return;
        }
    }

    int active = (!force_stock && vog_is_active()) ? 1 : 0;
    uint8_t ok = 0u;
    uint8_t unlocked = 0u;
    for (uint32_t i = 0u; i < n; ++i) {
        int want_unlock = active && (!k_fmt_tbl[i].is_alli || s_alli_en);
        uint32_t target = want_unlock ? k_fmt_tbl[i].unlock_val : k_fmt_tbl[i].stock_val;
        uint32_t cur = s5_mmio_rd32(k_fmt_tbl[i].addr);
        if (cur == target || vog_write_u32_verified(k_fmt_tbl[i].addr, target, 1)) {
            ok++;
            if (want_unlock)
                unlocked++;
        }
    }
    s_fmt_ok = ok;
    s_fmt_applied = unlocked;
}

static uint32_t vog_sync_s74c_vbv2_one(uint32_t enc_mode, uint32_t eff_mbps, int boosted) {
    if (!s_core_valid || !vog_is_boosted_enc_mode(enc_mode))
        return 0u;
    uint32_t va = VP_S74C_VBV2_ADDR[enc_mode - VP_ENC_MODE_FIRST];
    volatile uint32_t *p = (volatile uint32_t *)(uintptr_t)va;
    uint32_t cur = *p;
    if (cur < VP_S74C_VBV2_STOCK || cur > VP_S74C_VBV2_MAX_SAFE)
        return cur;

    uint32_t want = boosted ? (eff_mbps * VP_S74C_VBV2_KIB_PER_MBPS) : VP_S74C_VBV2_STOCK;
    if (want < VP_S74C_VBV2_STOCK || want > VP_S74C_VBV2_MAX_SAFE)
        want = VP_S74C_VBV2_STOCK;
    if (cur == want)
        return cur;

    if (vog_spin_lock(&s_vp_lock, 4096u)) {
        cur = *p;
        if (cur >= VP_S74C_VBV2_STOCK && cur <= VP_S74C_VBV2_MAX_SAFE && cur != want) {
            *p = want;
            __asm__ volatile("dmb ish" ::: "memory");
            if (s_api && s_api->dcache_clean_inv)
                s_api->dcache_clean_inv(va, 4u);
            cur = want;
        }
        vog_spin_unlock(&s_vp_lock);
    }
    return cur;
}

static void vog_sync_s74c_vbv2_all(int force_stock) {
    if (!s_core_valid)
        return;
    uint32_t b_idx = force_stock ? 0u : vog_eff_br_idx();
    int boosted = (b_idx != 0u) ? 1 : 0;
    uint32_t mbps = VP_BITRATE_MBPS[b_idx];
    for (uint32_t i = 0u; i < VP_ENC_MODE_COUNT; ++i) {
        uint32_t mode = VP_ENC_MODE_FIRST + i;
        uint32_t eff = boosted ? vog_clamp_enc_mbps(mode, mbps) : 200u;
        (void)vog_sync_s74c_vbv2_one(mode, eff, boosted);
    }
}

static void vog_keep_ui_rows_200m(void) {
    if (!s_core_valid || !vog_spin_lock(&s_vp_lock, 4096u))
        return;
    volatile uint32_t *row = (volatile uint32_t *)(uintptr_t)VP_ADDR_DRAM_UI_ROWS;
    uint32_t touched = 0u;
    for (uint32_t i = 0u; i < 256u; ++i, row += 10u) {
        uint32_t qid = row[0];
        if (qid == 0x8100u)
            break;
        if (row[1] != 6u)
            continue;
        if (qid >= 0x00EFu && qid <= 0x00F4u && row[5] != 200u) {
            row[5] = 200u;
            touched++;
        }
    }
    if (touched > 0u) {
        __asm__ volatile("dmb ish" ::: "memory");
        if (s_api && s_api->dcache_clean)
            s_api->dcache_clean(VP_ADDR_DRAM_UI_ROWS, 256u * 40u);
    }
    vog_spin_unlock(&s_vp_lock);
}

/* ========================= Menu Append & Instant Live UI Table Sync ========================= */

static uint16_t vog_entry_vis(uint16_t qid, int vis_evaluated, int crop_en, int hdmi_raw, int can_crop) {
    if (!vis_evaluated)
        return 0x0101u;
    if (hdmi_raw)
        return 0x0102u;
    int is_hi = ((qid & 0x8000u) != 0u) ? 1 : 0;
    if (crop_en) {
        if (can_crop)
            return is_hi ? 0x0104u : 0x0102u;
        return is_hi ? 0x0102u : 0x0104u;
    }
    return is_hi ? 0x0102u : 0x0104u;
}

static void vog_menu_append_qid_pair(uint16_t *buf, uint32_t *io_count, uint16_t qid,
                                     int vis_evaluated, int crop_en, int hdmi_raw) {
    uint32_t cnt = *io_count;
    int exists_lo = 0, exists_hi = 0;

    for (uint32_t i = 0u; i < cnt; ++i) {
        uint16_t cur = buf[i * 4u];
        if (cur == qid) exists_lo = 1;
        if (cur == (uint16_t)(qid | 0x8000u)) exists_hi = 1;
    }

    int can_crop = ((vp_qid_supports_crop_fn)(uintptr_t)VP_FN_QID_SUPPORTS_CROP)(qid);

    /* Reserve both entries of a crop-capable pair atomically so a pair is never truncated */
    uint32_t need = (exists_lo ? 0u : 1u) + ((can_crop && !exists_hi) ? 1u : 0u);
    if (need == 0u || cnt + need > VP_MENU_BUF_MAX_ENTRIES)
        return;

    if (!exists_lo) {
        uint16_t *e = &buf[cnt * 4u];
        e[0] = qid;
        e[1] = vog_entry_vis(qid, vis_evaluated, crop_en, hdmi_raw, can_crop);
        e[2] = 0u;
        e[3] = 0u;
        cnt++;
    }

    if (can_crop && !exists_hi) {
        uint16_t q_hi = (uint16_t)(qid | 0x8000u);
        uint16_t *e = &buf[cnt * 4u];
        e[0] = q_hi;
        e[1] = vog_entry_vis(q_hi, vis_evaluated, crop_en, hdmi_raw, can_crop);
        e[2] = 0u;
        e[3] = 0u;
        cnt++;
    }
    *io_count = cnt;
}

static void vog_menu_append_group(uint16_t *buf, uint32_t *io_count,
                                  const uint16_t *qids, uint32_t n,
                                  int vis_evaluated, int crop_en, int hdmi_raw) {
    for (uint32_t i = 0u; i < n; ++i)
        vog_menu_append_qid_pair(buf, io_count, qids[i], vis_evaluated, crop_en, hdmi_raw);
}

static void vog_menu_append_all(uint16_t *buf, uint32_t *io_count, int is_pal,
                                int vis_evaluated, int crop_en, int hdmi_raw) {
    if (!is_pal) {
        if (s_og_en)
            vog_menu_append_group(buf, io_count, VP_QIDS_OG_NTSC, VP_ARR_LEN(VP_QIDS_OG_NTSC),
                                  vis_evaluated, crop_en, hdmi_raw);
        vog_menu_append_group(buf, io_count, VP_QIDS_59K_NTSC, VP_ARR_LEN(VP_QIDS_59K_NTSC),
                              vis_evaluated, crop_en, hdmi_raw);
        if (s_alli_en)
            vog_menu_append_group(buf, io_count, VP_QIDS_ALLI_NTSC, VP_ARR_LEN(VP_QIDS_ALLI_NTSC),
                                  vis_evaluated, crop_en, hdmi_raw);
        vog_menu_append_group(buf, io_count, VP_QIDS_EXTRA_NTSC, VP_ARR_LEN(VP_QIDS_EXTRA_NTSC),
                              vis_evaluated, crop_en, hdmi_raw);
    } else {
        if (s_og_en)
            vog_menu_append_group(buf, io_count, VP_QIDS_OG_PAL, VP_ARR_LEN(VP_QIDS_OG_PAL),
                                  vis_evaluated, crop_en, hdmi_raw);
        vog_menu_append_group(buf, io_count, VP_QIDS_59K_PAL, VP_ARR_LEN(VP_QIDS_59K_PAL),
                              vis_evaluated, crop_en, hdmi_raw);
        vog_menu_append_group(buf, io_count, VP_QIDS_EXTRA_PAL, VP_ARR_LEN(VP_QIDS_EXTRA_PAL),
                              vis_evaluated, crop_en, hdmi_raw);
    }
}

/* Verifies whether live 0x08A6836C currently holds exact stock NTSC MOV (34) or PAL MOV (22) prefix.
 * Returns VOG_LIVE_SKIP if MP4, AVCHD, uninitialized, or unrecognized — zero risk of MP4 corruption! */
static uint8_t vog_detect_live_menu_kind(void) {
    const volatile uint16_t *live = (const volatile uint16_t *)(uintptr_t)VP_ADDR_LIVE_UI_MENU;
    const volatile uint16_t *ntsc = (const volatile uint16_t *)(uintptr_t)VP_ADDR_DRAM_NTSC_MOV_TPL;
    const volatile uint16_t *pal  = (const volatile uint16_t *)(uintptr_t)VP_ADDR_DRAM_PAL_MOV_TPL;

    if (live[0] == 0x0092u && live[28u * 4u] == 0x00CEu && live[33u * 4u] == 0x80D2u &&
        ntsc[0] == 0x0092u && ntsc[28u * 4u] == 0x00CEu && ntsc[33u * 4u] == 0x80D2u) {
        int match = 1;
        for (uint32_t i = 0u; i < VP_NTSC_STOCK_CNT; ++i) {
            if (live[i * 4u] != ntsc[i * 4u]) {
                match = 0;
                break;
            }
        }
        if (match)
            return VOG_LIVE_NTSC;
    }

    if (live[0] == 0x0093u && live[21u * 4u] == 0x80CFu &&
        pal[0] == 0x0093u && pal[21u * 4u] == 0x80CFu) {
        int match = 1;
        for (uint32_t i = 0u; i < VP_PAL_STOCK_CNT; ++i) {
            if (live[i * 4u] != pal[i * 4u]) {
                match = 0;
                break;
            }
        }
        if (match)
            return VOG_LIVE_PAL;
    }

    return VOG_LIVE_SKIP;
}

static void vog_sync_live_menu(int force_stock) {
    if (!s_core_valid)
        return;

    uint8_t kind = vog_detect_live_menu_kind();
    s_live_kind = kind;
    if (kind == VOG_LIVE_SKIP) {
        s_live_entries = 0u;
        return;
    }

    if (!vog_spin_lock(&s_vp_lock, 4096u))
        return;

    /* Re-verify prefix under lock */
    kind = vog_detect_live_menu_kind();
    if (kind == VOG_LIVE_SKIP) {
        vog_spin_unlock(&s_vp_lock);
        s_live_kind = VOG_LIVE_SKIP;
        s_live_entries = 0u;
        return;
    }

    uint16_t *live = (uint16_t *)(uintptr_t)VP_ADDR_LIVE_UI_MENU;
    uint32_t stock_cnt = (kind == VOG_LIVE_NTSC) ? VP_NTSC_STOCK_CNT : VP_PAL_STOCK_CNT;
    int is_pal = (kind == VOG_LIVE_PAL) ? 1 : 0;

    /* Find existing length before our update so removed tail slots are cleanly zeroed */
    uint32_t old_cnt = stock_cnt;
    while (old_cnt < VP_MENU_BUF_MAX_ENTRIES && live[old_cnt * 4u] != 0xFFFFu)
        old_cnt++;

    uint32_t cnt = stock_cnt;
    int active = (!force_stock && vog_is_active()) ? 1 : 0;
    if (active) {
        /* Guard against writing NTSC entries into a PAL table or vice versa */
        int sys_pal = (*(const volatile uint8_t *)(uintptr_t)VP_ADDR_SYS_FREQ_PAL == 1u) ? 1 : 0;
        if (sys_pal == is_pal) {
            int vis_eval = ((live[1] & 0xFFu) != 0x01u) ? 1 : 0;
            int crop_en  = (*(const volatile uint8_t *)(uintptr_t)VP_ADDR_CROP_MODE_0646 == 1u) ? 1 : 0;
            int hdmi_raw = (*(const volatile uint8_t *)(uintptr_t)VP_ADDR_HDMI_RAW_EN == 1u) ? 1 : 0;
            vog_menu_append_all(live, &cnt, is_pal, vis_eval, crop_en, hdmi_raw);
        }
    }

    /* Write 0xFFFF terminator at [cnt] and zero any shrunk tail slots strictly within 92-entry cap */
    uint16_t *end = &live[cnt * 4u];
    end[0] = 0xFFFFu; end[1] = 0u; end[2] = 0u; end[3] = 0u;
    for (uint32_t i = cnt + 1u; i <= old_cnt && i <= VP_MENU_BUF_MAX_ENTRIES; ++i) {
        uint16_t *z = &live[i * 4u];
        z[0] = 0u; z[1] = 0u; z[2] = 0u; z[3] = 0u;
    }

    s5_dmb_sy();
    if (s_api && s_api->dcache_clean_inv)
        s_api->dcache_clean_inv(VP_ADDR_LIVE_UI_MENU, (VP_MENU_BUF_MAX_ENTRIES + 1u) * 8u);

    vog_spin_unlock(&s_vp_lock);
    s_live_kind = kind;
    s_live_entries = (uint8_t)cnt;
}

static void vog_restore_rec_max_sec(void) {
    if (!s_rec_max_upgraded)
        return;
    volatile uint32_t *max_sec = (volatile uint32_t *)(uintptr_t)VP_ADDR_REC_MAX_SEC_STATE;
    if (*max_sec == 0x00057E3Fu)
        *max_sec = 0x707u;
    s_rec_max_upgraded = 0u;
    s5_dmb_sy();
}

static void vog_sync_all_ram_state(int force_stock) {
    vog_sync_fmt_table(force_stock);
    vog_sync_s74c_vbv2_all(force_stock);
    vog_sync_live_menu(force_stock);
    if (force_stock || !vog_is_active()) {
        vog_restore_rec_max_sec();
    } else {
        vog_keep_ui_rows_200m();
    }
}

/* ========================= Diagnostic Readback Log (A:\VOG260.LOG) ========================= */

static void vog_write_log(void) {
    if (!s_api || !s_api->file_write_all)
        return;
    uint32_t pos = 0u;
    s_log_buf[0] = '\0';

    s5_str_append(s_log_buf, &pos, sizeof(s_log_buf), "VOG260 anc=");
    s5_str_append_u32(s_log_buf, &pos, sizeof(s_log_buf), s_anchors_ok);
    s5_str_append(s_log_buf, &pos, sizeof(s_log_buf), "/11 hk=");
    s5_str_append_u32(s_log_buf, &pos, sizeof(s_log_buf), s_hooks_ok);
    s5_str_append(s_log_buf, &pos, sizeof(s_log_buf), "/6 fmt=");
    s5_str_append_u32(s_log_buf, &pos, sizeof(s_log_buf), s_fmt_applied);
    s5_str_append(s_log_buf, &pos, sizeof(s_log_buf), "/13");
    if (s_conflict_vpatch)
        s5_str_append(s_log_buf, &pos, sizeof(s_log_buf), " CONFLICT_VPATCH");

    s5_str_append(s_log_buf, &pos, sizeof(s_log_buf), "\nlive=");
    s5_str_append(s_log_buf, &pos, sizeof(s_log_buf),
                  (s_live_kind == VOG_LIVE_NTSC) ? "NTSC" :
                  (s_live_kind == VOG_LIVE_PAL)  ? "PAL"  : "SKIP");
    s5_str_append(s_log_buf, &pos, sizeof(s_log_buf), "(");
    s5_str_append_u32(s_log_buf, &pos, sizeof(s_log_buf), s_live_entries);
    s5_str_append(s_log_buf, &pos, sizeof(s_log_buf), ") br=");
    s5_str_append_u32(s_log_buf, &pos, sizeof(s_log_buf), VP_BITRATE_MBPS[vog_eff_br_idx()]);
    s5_str_append(s_log_buf, &pos, sizeof(s_log_buf), "M vbv2=");
    s5_str_append_u32(s_log_buf, &pos, sizeof(s_log_buf), s5_mmio_rd32(VP_S74C_VBV2_ADDR[0]));
    s5_str_append(s_log_buf, &pos, sizeof(s_log_buf), " fmtA9=");
    s5_str_append_hex16(s_log_buf, &pos, sizeof(s_log_buf), (uint16_t)s5_mmio_rd32(0x067E7074u));
    s5_str_append(s_log_buf, &pos, sizeof(s_log_buf), " og=");
    s5_str_append_u32(s_log_buf, &pos, sizeof(s_log_buf), s_og_en ? 1u : 0u);
    s5_str_append(s_log_buf, &pos, sizeof(s_log_buf), " ai=");
    s5_str_append_u32(s_log_buf, &pos, sizeof(s_log_buf), s_alli_en ? 1u : 0u);
    s5_str_append(s_log_buf, &pos, sizeof(s_log_buf), "\n");

    if (s_api->file_write_all("A:\\VOG260.LOG", s_log_buf, pos) != 0)
        (void)s_api->file_write_all("B:\\VOG260.LOG", s_log_buf, pos);
}

/* ========================= 6 Chained Dynamic Hook Callbacks ========================= */

static uint32_t vog_hook_rec_limit(void) {
    vog_cb_enter();
    orig_rec_limit_fn next_fn = s_next_limit;
    uint32_t stock_lim = next_fn ? next_fn() : 0u;
    uint32_t out = stock_lim;
    if (vog_is_active()) {
        volatile uint32_t *max_sec = (volatile uint32_t *)(uintptr_t)VP_ADDR_REC_MAX_SEC_STATE;
        if (*max_sec == 0x707u) {
            *max_sec = 0x00057E3Fu;
            s_rec_max_upgraded = 1u;
            s5_dmb_sy();
        }
        out = 0u;
    }
    vog_cb_leave();
    return out;
}

static int vog_hook_qid_allow(uint32_t qid) {
    vog_cb_enter();
    orig_qid_allow_fn next_fn = s_next_allow;
    int ok = next_fn ? next_fn(qid) : 0;
    if (ok == 0 && vog_is_active() &&
        *(const volatile uint8_t *)(uintptr_t)VP_ADDR_HDMI_RAW_EN != 1u) {
        uint16_t base_qid = (uint16_t)(qid & 0x7FFFu);
        int is_pal = (*(const volatile uint8_t *)(uintptr_t)VP_ADDR_SYS_FREQ_PAL == 1u) ? 1 : 0;
        if (vog_is_qid_unlocked(base_qid, is_pal)) {
            if ((qid & 0x8000u) == 0u ||
                ((vp_qid_supports_crop_fn)(uintptr_t)VP_FN_QID_SUPPORTS_CROP)(base_qid)) {
                ok = 1;
            }
        }
    }
    vog_cb_leave();
    return ok;
}

static void vog_hook_menu_copy(uint16_t *dst, const uint16_t *src) {
    vog_cb_enter();
    orig_menu_copy_fn next_fn = s_next_menu;
    if (next_fn)
        next_fn(dst, src);
    if (dst && vog_is_active()) {
        uint32_t src_va = (uint32_t)(uintptr_t)src;
        int is_pal = -1;
        if (src_va == VP_ADDR_DRAM_NTSC_MOV_TPL)     is_pal = 0;
        else if (src_va == VP_ADDR_DRAM_PAL_MOV_TPL) is_pal = 1;

        if (is_pal >= 0) {
            if (vog_spin_lock(&s_vp_lock, 4096u)) {
                uint32_t cnt = 0u;
                while (cnt < VP_MENU_BUF_MAX_ENTRIES && dst[cnt * 4u] != 0xFFFFu)
                    cnt++;

                vog_menu_append_all(dst, &cnt, is_pal, 0, 0, 0);

                uint16_t *end = &dst[cnt * 4u];
                end[0] = 0xFFFFu; end[1] = 0x0000u; end[2] = 0x0000u; end[3] = 0x0000u;
                s5_dmb_sy();

                if ((uint32_t)(uintptr_t)dst == VP_ADDR_LIVE_UI_MENU) {
                    s_live_kind = is_pal ? VOG_LIVE_PAL : VOG_LIVE_NTSC;
                    s_live_entries = (uint8_t)cnt;
                }
                vog_spin_unlock(&s_vp_lock);
            }

            /* Strictly outside s_vp_lock (zero nested locking) */
            vog_keep_ui_rows_200m();
            vog_sync_s74c_vbv2_all(0);
        }
    }
    vog_cb_leave();
}

static const uint32_t *vog_hook_rcp_prof(uint32_t enc_mode) {
    vog_cb_enter();
    orig_rcp_prof_fn next_fn = s_next_prof;
    const uint32_t *stock = next_fn ? next_fn(enc_mode) : 0;
    const uint32_t *res = stock;
    if (stock && vog_is_boosted_enc_mode(enc_mode)) {
        uint32_t b_idx = vog_eff_br_idx();
        uint32_t eff_mbps = (b_idx != 0u) ? vog_clamp_enc_mbps(enc_mode, VP_BITRATE_MBPS[b_idx]) : 200u;
        int boosted_ok = 0;

        if (b_idx != 0u) {
            uint32_t slot = (enc_mode - VP_ENC_MODE_FIRST) * VP_BOOST_LEVELS + (b_idx - 1u);
            if (s_vp_prof_ready[slot]) {
                __asm__ volatile("dmb ish" ::: "memory");
                res = s_vp_prof_tbl[slot];
                boosted_ok = 1;
            } else if (vog_spin_lock(&s_vp_lock, 4096u)) {
                if (!s_vp_prof_ready[slot]) {
                    uint32_t *out = s_vp_prof_tbl[slot];
                    uint32_t eff_bps = eff_mbps * 1000000u;
                    for (uint32_t i = 0u; i < 29u; ++i)
                        out[i] = stock[i];
                    out[6]  = eff_bps;
                    out[7]  = eff_bps;
                    out[18] = eff_bps;
                    out[17] = 0u;
                    __asm__ volatile("dmb ish" ::: "memory");
                    if (s_api && s_api->dcache_clean)
                        s_api->dcache_clean((uint32_t)(uintptr_t)out, 32u * 4u);
                    s_vp_prof_ready[slot] = 1u;
                }
                vog_spin_unlock(&s_vp_lock);
                res = s_vp_prof_tbl[slot];
                boosted_ok = 1;
            }
        }

        /* Only boost VBV2 if boosted profile was actually published (no mixed stock-prof + boosted-VBV2) */
        if (b_idx == 0u || boosted_ok)
            (void)vog_sync_s74c_vbv2_one(enc_mode, eff_mbps, boosted_ok);
    }
    vog_cb_leave();
    return res;
}

static const uint32_t *vog_hook_rcp_rc12(uint32_t enc_mode) {
    vog_cb_enter();
    orig_rcp_rc12_fn next_fn = s_next_rc12;
    const uint32_t *stock = next_fn ? next_fn(enc_mode) : 0;
    const uint32_t *res = stock;
    if (stock && vog_is_boosted_enc_mode(enc_mode)) {
        uint32_t b_idx = vog_eff_br_idx();
        uint32_t eff_mbps = (b_idx != 0u) ? vog_clamp_enc_mbps(enc_mode, VP_BITRATE_MBPS[b_idx]) : 200u;
        int boosted_ok = 0;

        if (b_idx != 0u) {
            uint32_t slot = (enc_mode - VP_ENC_MODE_FIRST) * VP_BOOST_LEVELS + (b_idx - 1u);
            if (s_vp_rc12_ready[slot]) {
                __asm__ volatile("dmb ish" ::: "memory");
                res = s_vp_rc12_tbl[slot];
                boosted_ok = 1;
            } else if (vog_spin_lock(&s_vp_lock, 4096u)) {
                if (!s_vp_rc12_ready[slot]) {
                    uint32_t *out = s_vp_rc12_tbl[slot];
                    out[0] = vog_scale_from_200m(stock[0], eff_mbps);
                    out[1] = vog_scale_from_200m(stock[1], eff_mbps);
                    out[2] = stock[2];
                    out[3] = 0u;
                    __asm__ volatile("dmb ish" ::: "memory");
                    if (s_api && s_api->dcache_clean)
                        s_api->dcache_clean((uint32_t)(uintptr_t)out, 16u * 4u);
                    s_vp_rc12_ready[slot] = 1u;
                }
                vog_spin_unlock(&s_vp_lock);
                res = s_vp_rc12_tbl[slot];
                boosted_ok = 1;
            }
        }

        if (b_idx == 0u || boosted_ok)
            (void)vog_sync_s74c_vbv2_one(enc_mode, eff_mbps, boosted_ok);
    }
    vog_cb_leave();
    return res;
}

static uint32_t vog_hook_rec_bps(uint32_t rec_mode) {
    vog_cb_enter();
    orig_rec_bps_fn next_fn = s_next_bps;
    uint32_t stock_bps = next_fn ? next_fn(rec_mode) : 0u;
    uint32_t out = stock_bps;
    uint32_t b_idx = vog_eff_br_idx();
    if (b_idx != 0u && vog_is_boosted_rec_mode(rec_mode)) {
        uint32_t cap = vog_rec_mode_max_mbps(rec_mode);
        uint32_t mbps = VP_BITRATE_MBPS[b_idx];
        uint32_t eff = (mbps > cap) ? cap : mbps;
        if (eff != 200u)
            out = eff * 1000000u;
    }
    vog_cb_leave();
    return out;
}

/* ========================= Pure-RAM Lifecycle Teardown (Zero SD I/O!) ========================= */

static void vog_unhook_id(S5HookId *id) {
    if (s_api && *id != S5_HOOK_INVALID_ID) {
        (void)s_api->hook_remove(*id);
        *id = S5_HOOK_INVALID_ID;
    }
}

static void vog_on_deinit(void) {
    /* 1. Stop new work immediately */
    s_committed = 0u;
    s_deinited = 1u;
    s5_dmb_sy();

    /* 2. Remove all 6 hooks FIRST (keep s_next_* valid while draining any in-flight callbacks) */
    vog_unhook_id(&s_hk_limit);
    vog_unhook_id(&s_hk_allow);
    vog_unhook_id(&s_hk_menu);
    vog_unhook_id(&s_hk_prof);
    vog_unhook_id(&s_hk_rc12);
    vog_unhook_id(&s_hk_bps);
    s_hooks_ok = 0u;

    /* 3. Bounded pure-RAM quiescence drain of in-flight hook callbacks */
    for (uint32_t tries = 0u; tries < 200000u && s_active_cbs != 0u; ++tries) {
        s5_cpu_yield();
        s5_dmb_sy();
    }

    /* 4. Restore all touched firmware RAM state back to 100% stock */
    if (s_core_valid) {
        vog_sync_s74c_vbv2_all(1);
        vog_sync_fmt_table(1);
        vog_sync_live_menu(1);
        vog_restore_rec_max_sec();
    }

    /* 5. Clear trampoline pointers only once drained */
    if (s_active_cbs == 0u) {
        s_next_limit = 0;
        s_next_allow = 0;
        s_next_menu  = 0;
        s_next_prof  = 0;
        s_next_rc12  = 0;
        s_next_bps   = 0;
    }
}

/* ========================= Luminol Declarative UI Callbacks ========================= */

static int32_t vog_get_i32(void *ctx) {
    return *(int32_t *)ctx;
}

static void vog_set_enabled(void *ctx, int32_t v) {
    *(int32_t *)ctx = v ? 1 : 0;
    vog_sync_all_ram_state(v ? 0 : 1);
    if (s_api && s_api->ui_is_open && s_api->ui_is_open()) {
        if (!s_core_valid)
            s_api->ui_toast(s_conflict_vpatch ? "检测到v_patch冲突，已中止" : "锚点不匹配，已中止写入", 1500u);
        else
            s_api->ui_toast(v ? "已开启 6K/OG 265M + 400M ALL-I" : "已恢复原厂视频规格与码率", 1500u);
        s_api->ui_invalidate();
    }
}

static void vog_set_bitrate(void *ctx, int32_t v) {
    if (v < 0) v = 0;
    if (v >= (int32_t)VOG_BR_COUNT) v = (int32_t)(VOG_BR_COUNT - 1u);
    *(int32_t *)ctx = v;
    vog_sync_s74c_vbv2_all(0);
    if (s_api && s_api->ui_is_open && s_api->ui_is_open())
        s_api->ui_invalidate();
}

static void vog_set_og_en(void *ctx, int32_t v) {
    *(int32_t *)ctx = v ? 1 : 0;
    vog_sync_live_menu(0);
    if (s_api && s_api->ui_is_open && s_api->ui_is_open())
        s_api->ui_invalidate();
}

static void vog_set_alli_en(void *ctx, int32_t v) {
    *(int32_t *)ctx = v ? 1 : 0;
    vog_sync_fmt_table(0);
    vog_sync_live_menu(0);
    if (s_api && s_api->ui_is_open && s_api->ui_is_open())
        s_api->ui_invalidate();
}

static void vog_fmt_caps(void *ctx, char *buf, uint32_t cap) {
    (void)ctx;
    uint32_t pos = 0u;
    if (!buf || cap < 8u) return;
    buf[0] = '\0';
    if (!vog_is_active()) {
        s5_str_append(buf, &pos, cap, "已关闭(原厂 200M)");
        return;
    }
    uint32_t b_idx = vog_eff_br_idx();
    if (b_idx == 0u) {
        s5_str_append(buf, &pos, cap, "HEVC原厂200M | ALL-I 400M");
        return;
    }
    uint32_t m29 = vog_clamp_enc_mbps(0x1056u, VP_BITRATE_MBPS[b_idx]);
    uint32_t m25 = vog_clamp_enc_mbps(0x1057u, VP_BITRATE_MBPS[b_idx]);
    s5_str_append(buf, &pos, cap, "30p:");
    s5_str_append_u32(buf, &pos, cap, m29);
    s5_str_append(buf, &pos, cap, "M 25p:");
    s5_str_append_u32(buf, &pos, cap, m25);
    s5_str_append(buf, &pos, cap, "M 6K:200M");
}

static void vog_fmt_status(void *ctx, char *buf, uint32_t cap) {
    (void)ctx;
    uint32_t pos = 0u;
    if (!buf || cap < 8u) return;
    buf[0] = '\0';
    if (s_conflict_vpatch) {
        s5_str_append(buf, &pos, cap, "与v_patch冲突(已跳过)");
        return;
    }
    if (!s_core_valid) {
        s5_str_append(buf, &pos, cap, "锚点异常 ");
        s5_str_append_u32(buf, &pos, cap, s_anchors_ok);
        s5_str_append(buf, &pos, cap, "/11");
        return;
    }
    s5_str_append(buf, &pos, cap, "锚");
    s5_str_append_u32(buf, &pos, cap, s_anchors_ok);
    s5_str_append(buf, &pos, cap, "/11 H");
    s5_str_append_u32(buf, &pos, cap, s_hooks_ok);
    s5_str_append(buf, &pos, cap, "/6 F");
    s5_str_append_u32(buf, &pos, cap, s_fmt_applied);
    s5_str_append(buf, &pos, cap, " V");
    s5_str_append_u32(buf, &pos, cap, s5_mmio_rd32(VP_S74C_VBV2_ADDR[0]));
}

static void vog_act_refresh(void *ctx) {
    (void)ctx;
    if (!s_core_valid) {
        vog_write_log();
        if (s_api)
            s_api->ui_toast(s_conflict_vpatch ? "请先关闭LIST中的v_patch.s5p" : "固件锚点校验失败", 1500u);
        return;
    }
    if (!s_enabled) {
        if (s_api)
            s_api->ui_toast("请先开启视频解锁总开关", 1500u);
        return;
    }
    vog_sync_all_ram_state(0);
    vog_write_log();
    if (s_api) {
        if (s_live_kind != VOG_LIVE_SKIP)
            s_api->ui_toast("刷新成功: 实时菜单与码率已同步", 1500u);
        else
            s_api->ui_toast("已生效(切至MOV即可见解锁规格)", 1500u);
        s_api->ui_invalidate();
    }
}

static void vog_preload_persisted_cfg(void) {
    if (!s_api || !s_api->kv_open_self || !s_api->kv_get_i32)
        return;
    S5KvHandle h = s_api->kv_open_self();
    if (h == S5_KV_INVALID_HANDLE)
        return;
    int32_t v = 0;
    if (s_api->kv_get_i32(h, "_ui.1", &v) == S5_KV_OK)
        s_enabled = v ? 1 : 0;
    if (s_api->kv_get_i32(h, "_ui.2", &v) == S5_KV_OK) {
        if (v < 0) v = 0;
        if (v >= (int32_t)VOG_BR_COUNT) v = (int32_t)(VOG_BR_COUNT - 1u);
        s_br_idx = v;
    }
    if (s_api->kv_get_i32(h, "_ui.3", &v) == S5_KV_OK)
        s_og_en = v ? 1 : 0;
    if (s_api->kv_get_i32(h, "_ui.4", &v) == S5_KV_OK)
        s_alli_en = v ? 1 : 0;
}

/* ========================= Plugin Entrypoint ========================= */

__attribute__((section(".text.s5_plugin_init")))
int s5_plugin_init(const S5CoreApi *api) {
    if (!api || api->abi_major != S5_PLUGIN_ABI_MAJOR)
        return -1;
    s_api              = api;
    s_enabled          = 1;
    s_br_idx           = VOG_BR_265M;
    s_og_en            = 1;
    s_alli_en          = 1;
    s_deinited         = 0u;
    s_committed        = 0u;
    s_anchors_ok       = 0u;
    s_core_valid       = 0u;
    s_conflict_vpatch  = 0u;
    s_fmt_ok           = 0u;
    s_fmt_applied      = 0u;
    s_hooks_ok         = 0u;
    s_live_kind        = VOG_LIVE_SKIP;
    s_live_entries     = 0u;
    s_rec_max_upgraded = 0u;
    s_vp_lock          = 0u;
    s_active_cbs       = 0u;
    for (uint32_t i = 0u; i < VP_IMMUTABLE_SLOTS; ++i) {
        s_vp_prof_ready[i] = 0u;
        s_vp_rc12_ready[i] = 0u;
    }

    /* Teardown registration is MANDATORY before mutating any firmware RAM or hooks */
    if (api->struct_size < (uint32_t)(offsetof(S5CoreApi, register_deinit) + sizeof(api->register_deinit)) ||
        !api->register_deinit ||
        api->register_deinit(vog_on_deinit) != 0) {
        return -2;
    }

    /* Pre-load persisted KV settings before activating (covers both cold boot and DevLink hot-reload) */
    vog_preload_persisted_cfg();

    if (vog_verify_core_anchors()) {
        /* Callbacks stay 100% inert (s_committed == 0) until all 6 hooks succeed atomically */
        if (api->hook_inline(VA_VP_REC_LIMIT, (void *)vog_hook_rec_limit, &s_hk_limit, (void **)&s_next_limit) == S5_HOOK_OK)
            s_hooks_ok++;
        if (api->hook_inline(VA_VP_QID_ALLOW, (void *)vog_hook_qid_allow, &s_hk_allow, (void **)&s_next_allow) == S5_HOOK_OK)
            s_hooks_ok++;
        if (api->hook_bl(VA_VP_MENU_COPY_BL,  (void *)vog_hook_menu_copy, &s_hk_menu,  (void **)&s_next_menu)  == S5_HOOK_OK)
            s_hooks_ok++;
        if (api->hook_inline(VA_VP_RCP_PROF,  (void *)vog_hook_rcp_prof,  &s_hk_prof,  (void **)&s_next_prof)  == S5_HOOK_OK)
            s_hooks_ok++;
        if (api->hook_inline(VA_VP_RCP_RC12,  (void *)vog_hook_rcp_rc12,  &s_hk_rc12,  (void **)&s_next_rc12)  == S5_HOOK_OK)
            s_hooks_ok++;
        if (api->hook_inline(VA_VP_REC_BPS,   (void *)vog_hook_rec_bps,   &s_hk_bps,   (void **)&s_next_bps)   == S5_HOOK_OK)
            s_hooks_ok++;

        if (s_hooks_ok == 6u) {
            s_committed = 1u;
            s5_dmb_sy();
            vog_sync_all_ram_state(s_enabled ? 0 : 1);
        } else {
            /* All-or-nothing rollback: s_committed was never set, so zero RAM mutations occurred */
            vog_on_deinit();
            s_core_valid = 0u;
        }
    }

    vog_write_log();

    S5UiHandle l1 = api->ui_add_l1_tab("视频解锁", FOURCC_VOG2);
    if (l1 < 0) {
        vog_on_deinit();
        return -10;
    }

    static const S5UiItemSpec items[7] = {
        {
            .plugin_fourcc = FOURCC_VOG2, .item_id = 1u, .kind = S5_UI_TOGGLE,
            .flags = S5_UI_FLAG_PERSIST | S5_UI_FLAG_HIGHLIGHT_ON,
            .label = "视频规格与时长解锁",
            .ctx = &s_enabled, .get_val = vog_get_i32, .set_val = vog_set_enabled,
        },
        {
            .plugin_fourcc = FOURCC_VOG2, .item_id = 2u, .kind = S5_UI_ENUM,
            .flags = S5_UI_FLAG_PERSIST | S5_UI_FLAG_HIGHLIGHT_ON,
            .label = "5.9K/OG 码率上限",
            .enum_labels = VOG_BR_LABELS, .enum_count = VOG_BR_COUNT,
            .ctx = &s_br_idx, .get_val = vog_get_i32, .set_val = vog_set_bitrate,
        },
        {
            .plugin_fourcc = FOURCC_VOG2, .item_id = 3u, .kind = S5_UI_TOGGLE,
            .flags = S5_UI_FLAG_PERSIST | S5_UI_FLAG_HIGHLIGHT_ON,
            .label = "解锁 6K/5.4K OpenGate",
            .ctx = &s_og_en, .get_val = vog_get_i32, .set_val = vog_set_og_en,
        },
        {
            .plugin_fourcc = FOURCC_VOG2, .item_id = 4u, .kind = S5_UI_TOGGLE,
            .flags = S5_UI_FLAG_PERSIST | S5_UI_FLAG_HIGHLIGHT_ON,
            .label = "解锁 4K 400M ALL-I",
            .ctx = &s_alli_en, .get_val = vog_get_i32, .set_val = vog_set_alli_en,
        },
        {
            .plugin_fourcc = FOURCC_VOG2, .item_id = 5u, .kind = S5_UI_INFO,
            .flags = S5_UI_FLAG_HIGHLIGHT_ON,
            .label = "各帧率安全上限",
            .format_val = vog_fmt_caps,
        },
        {
            .plugin_fourcc = FOURCC_VOG2, .item_id = 6u, .kind = S5_UI_INFO,
            .flags = S5_UI_FLAG_HIGHLIGHT_ON | S5_UI_FLAG_LIVE,
            .refresh_ms = 500u,
            .label = "锚点与VBV2状态",
            .format_val = vog_fmt_status,
        },
        {
            .plugin_fourcc = FOURCC_VOG2, .item_id = 7u, .kind = S5_UI_ACTION,
            .label = "重新校验并刷新菜单",
            .on_action = vog_act_refresh,
        },
    };
    for (uint32_t i = 0u; i < 7u; ++i) {
        if (api->ui_register_item(l1, &items[i]) < 0) {
            vog_on_deinit();
            return -11;
        }
    }

    api->trace_push('V');
    api->log_str("[v_og260] unified video unlock + 5.9K/OG 265M VBV2 plugin ready\n");
    return 0;
}
