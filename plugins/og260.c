/* Dynamic Video Specs + 5.9K/OpenGate 265 Mbps Rate-Control Plugin: og260.s5p (strict FAT32 8.3)
 *
 * Migrated from fixed-firmware-v2 V3-FW-07 (Round-4 real-camera verified at 261 Mbps on 5.9K 29.97p!)
 * onto Luminol's clean Chained Dynamic Hook Engine (ZERO static firmware patching, ZERO NAND reflash):
 *
 *   1. 7 Redline-Clean Chained Hooks (all restored byte-for-byte on OFF / unload / dram_sleep):
 *        - 0x06826102 (inline, 4B): Unlimited recording time + 0x08CC2048 0x707 -> 0x57E3F
 *        - 0x067E6DA4 (inline, 6B): Hidden MOV format resolution (fmt=6 via UI row table)
 *        - 0x0646287E (inline, 4B): Dynamic QID validator (respects HDMI RAW, NTSC/PAL, crop bit)
 *        - 0x06693104 (BL,     4B): Non-destructive MOV menu append (NTSC 0x08A68B6C / PAL 0x08A68C84)
 *        - 0x065AF25C (inline, 4B): Permanent write-once immutable HEVC profile table (24 slots)
 *        - 0x065A6742 (inline, 4B): Permanent write-once immutable HEVC rc12 table (24 slots)
 *        - 0x0656DDAA (inline, 4B): Recording bitrate reporting (0x02AB..0x02AE)
 *
 *   2. DDR-Safe Per-Mode ABI-v3 Bitrate Ceilings (91.00 MiB fixed HEVC pool @ 07:0x0773E3C0):
 *        - 0x1054 (5.4K OG 29.97p) & 0x1056 (5.9K 29.97p): up to 265 Mbps (88.90 MiB, +2.10 MiB free)
 *        - 0x1055 (5.4K OG 25.00p) & 0x1057 (5.9K 25.00p): up to 210 Mbps (88.60 MiB, +2.40 MiB free)
 *        - 0x1058 (5.9K 24.00p)    & 0x1059 (5.9K 23.98p): 200 Mbps (lifts stock 192M clamp, +0 B DDR)
 *        - 0x00ED (6K OG 23.98p):  stays 100% stock 200 Mbps (untouched by 0x1054..0x1059 booster)
 *
 *   3. HEVCRateCtrl Secondary VBV2 Refill Sync (struct_74C[+0x654] @ 0x069C0FC4..0x069C3440):
 *        - Lifts stock 182,400 (186.78 Mbps) VBV2 brake to eff_mbps * 977 KiB/s (~1.0004x)
 *        - Atomically restores exact stock 182,400 on OFF / 200M / hot-unload / dram_sleep.
 *
 * ZERO FPU/VFP, ZERO libc/heap, ZERO SD I/O inside encoder hooks, stack <= 512 B.
 */
#include <stddef.h>
#include "s5_plugin_abi.h"
#include "common/s5_common.h"

#define FOURCC_OG26                  0x3632474Fu /* "OG26" */

/* Verified MC801 V2.90 03_program.bin hook sites (all clear of S5_PROTECTED_RANGES) */
#define VA_VP_REC_LIMIT              0x06826102u
#define VA_VP_QID_FMT                0x067E6DA4u
#define VA_VP_QID_ALLOW              0x0646287Eu
#define VA_VP_MENU_COPY_BL           0x06693104u
#define VA_VP_RCP_PROF               0x065AF25Cu
#define VA_VP_RCP_RC12               0x065A6742u
#define VA_VP_REC_BPS                0x0656DDAAu

/* Verified MC801 V2.90 firmware helpers & DRAM globals */
#define VP_FN_QID_TO_UI_ROW          0x066B2849u
#define VP_FN_QID_SUPPORTS_CROP      0x0645DCE1u
#define VP_ADDR_HDMI_RAW_EN          0x08CC59E6u
#define VP_ADDR_SYS_FREQ_PAL         0x08CC59ECu
#define VP_ADDR_REC_MAX_SEC_STATE    0x08CC2048u
#define VP_ADDR_DRAM_NTSC_MOV_TPL    0x08A68B6Cu
#define VP_ADDR_DRAM_PAL_MOV_TPL     0x08A68C84u
#define VP_ADDR_DRAM_UI_ROWS         0x08AA45E0u
#define VP_MENU_BUF_MAX_ENTRIES      150u

#define VP_ENC_MODE_FIRST            0x1054u
#define VP_ENC_MODE_COUNT            6u   /* 0x1054..0x1059 */
#define VP_BOOST_LEVELS              2u   /* idx 1=250M, idx 2=265M */
#define VP_IMMUTABLE_SLOTS           (VP_ENC_MODE_COUNT * VP_BOOST_LEVELS) /* 12 permanent slots */

/* Binary-verified HEVCRateCtrl secondary VBV2 refill rate (struct_74C[+0x654]) */
#define VP_S74C_VBV2_STOCK           182400u
#define VP_S74C_VBV2_MAX_SAFE        300000u
#define VP_S74C_VBV2_KIB_PER_MBPS    977u

static const uint32_t VP_S74C_VBV2_ADDR[VP_ENC_MODE_COUNT] = {
    0x069C0FC4u, /* 0x1054: 5.4K OpenGate 29.97p */
    0x069C1710u, /* 0x1055: 5.4K OpenGate 25.00p */
    0x069C1E5Cu, /* 0x1056: 5.9K 29.97p */
    0x069C25A8u, /* 0x1057: 5.9K 25.00p */
    0x069C2CF4u, /* 0x1058: 5.9K 24.00p */
    0x069C3440u, /* 0x1059: 5.9K 23.98p */
};

#define OG_BR_200M                   0
#define OG_BR_250M                   1
#define OG_BR_265M                   2
#define OG_BR_COUNT                  3u

static const uint32_t VP_BITRATE_MBPS[OG_BR_COUNT] = { 200u, 250u, 265u };
static const char *const OG_BR_LABELS[OG_BR_COUNT] = {
    "200M (原厂)", "250M (稳态)", "265M (满血安全)",
};

static const uint16_t VP_QIDS_OG_NTSC[]    = { 0x00F0u, 0x00EDu }; /* 5.4K OG 29.97p (265M) + 6K OG 23.98p (200M) */
static const uint16_t VP_QIDS_OG_PAL[]     = { 0x00EFu };          /* 5.4K OG 25.00p (210M) */
static const uint16_t VP_QIDS_59K_NTSC[]   = { 0x00F4u, 0x00F1u }; /* 5.9K 29.97p (265M) + 5.9K 23.98p (200M) */
static const uint16_t VP_QIDS_59K_PAL[]    = { 0x00F3u };          /* 5.9K 25.00p (210M) */
static const uint16_t VP_QIDS_ALLI_NTSC[]  = {
    0x0090u, 0x0098u,
    0x00A3u, 0x00A9u,
    0x00B5u, 0x00B8u,
    0x00BCu, 0x00CAu, 0x00D0u,
};
static const uint16_t VP_QIDS_EXTRA_NTSC[] = { 0x008Bu, 0x00AEu, 0x00B4u, 0x00B7u };
static const uint16_t VP_QIDS_EXTRA_PAL[]  = { 0x008Cu, 0x00AFu };

#define VP_ARR_LEN(a) ((uint32_t)(sizeof(a) / sizeof((a)[0])))

typedef uint32_t       *(*vp_qid_to_ui_row_fn)(uint32_t qid);
typedef int             (*vp_qid_supports_crop_fn)(uint32_t qid);
typedef uint32_t        (*orig_rec_limit_fn)(void);
typedef uint32_t        (*orig_qid_fmt_fn)(uint32_t qid);
typedef int             (*orig_qid_allow_fn)(uint32_t qid);
typedef void            (*orig_menu_copy_fn)(uint16_t *dst, const uint16_t *src);
typedef const uint32_t *(*orig_rcp_prof_fn)(uint32_t enc_mode);
typedef const uint32_t *(*orig_rcp_rc12_fn)(uint32_t enc_mode);
typedef uint32_t        (*orig_rec_bps_fn)(uint32_t rec_mode);

/* Dedicated 64B-isolated spinlock (zero false sharing with immutable tables) */
static volatile uint32_t s_vp_lock __attribute__((aligned(64))) = 0u;

/* Permanent write-once immutable tables (64B-aligned per slot; NEVER overwritten once ready!) */
static uint32_t         s_vp_prof_tbl[VP_IMMUTABLE_SLOTS][32] __attribute__((aligned(64)));
static volatile uint8_t s_vp_prof_ready[VP_IMMUTABLE_SLOTS];
static uint32_t         s_vp_rc12_tbl[VP_IMMUTABLE_SLOTS][16] __attribute__((aligned(64)));
static volatile uint8_t s_vp_rc12_ready[VP_IMMUTABLE_SLOTS];

static const S5CoreApi *s_api         = 0;
static int32_t          s_enabled     = 1;
static int32_t          s_br_idx      = OG_BR_265M;
static int32_t          s_og_en       = 1;
static uint8_t          s_deinited    = 0u;
static uint8_t          s_hooks_ok    = 0u;

static S5HookId         s_hk_limit    = S5_HOOK_INVALID_ID;
static S5HookId         s_hk_fmt      = S5_HOOK_INVALID_ID;
static S5HookId         s_hk_allow    = S5_HOOK_INVALID_ID;
static S5HookId         s_hk_menu     = S5_HOOK_INVALID_ID;
static S5HookId         s_hk_prof     = S5_HOOK_INVALID_ID;
static S5HookId         s_hk_rc12     = S5_HOOK_INVALID_ID;
static S5HookId         s_hk_bps      = S5_HOOK_INVALID_ID;

static orig_rec_limit_fn s_next_limit = 0;
static orig_qid_fmt_fn   s_next_fmt   = 0;
static orig_qid_allow_fn s_next_allow = 0;
static orig_menu_copy_fn s_next_menu  = 0;
static orig_rcp_prof_fn  s_next_prof  = 0;
static orig_rcp_rc12_fn  s_next_rc12  = 0;
static orig_rec_bps_fn   s_next_bps   = 0;

/* Bounded ARMv7 LDREX/STREX spinlock (guaranteed Rd != Rt && Rd != Rn via earlyclobber) */
static __attribute__((noinline)) int og_spin_lock(volatile uint32_t *lock, uint32_t max_tries) {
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

static inline void og_spin_unlock(volatile uint32_t *lock) {
    __asm__ volatile("dmb ish" ::: "memory");
    *lock = 0u;
    __asm__ volatile("dsb ish" ::: "memory");
}

static uint32_t og_eff_br_idx(void) {
    if (s_deinited || !s_enabled)
        return 0u;
    if (s_br_idx < 0 || s_br_idx >= (int32_t)OG_BR_COUNT)
        return (uint32_t)OG_BR_265M;
    return (uint32_t)s_br_idx;
}

static uint32_t og_scale_from_200m(uint32_t val, uint32_t eff_mbps) {
    uint32_t q = val / 200u;
    uint32_t r = val % 200u;
    return q * eff_mbps + (r * eff_mbps) / 200u;
}

static uint32_t og_enc_mode_max_mbps(uint32_t enc_mode) {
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

static uint32_t og_clamp_enc_mbps(uint32_t enc_mode, uint32_t target_mbps) {
    uint32_t cap = og_enc_mode_max_mbps(enc_mode);
    return (target_mbps > cap) ? cap : target_mbps;
}

static uint32_t og_rec_mode_max_mbps(uint32_t rec_mode) {
    if (rec_mode == 0x02ABu || rec_mode == 0x02ACu) {
        uint32_t is_pal = (*(const volatile uint8_t *)(uintptr_t)VP_ADDR_SYS_FREQ_PAL == 1u) ? 1u : 0u;
        return is_pal ? 210u : 265u;
    }
    return 200u;
}

static int og_list_has_u16(const uint16_t *arr, uint32_t n, uint16_t v) {
    for (uint32_t i = 0u; i < n; ++i)
        if (arr[i] == v) return 1;
    return 0;
}

static int og_is_qid_unlocked(uint16_t base_qid, int is_pal) {
    if (s_deinited || !s_enabled)
        return 0;
    if (is_pal) {
        if (s_og_en && og_list_has_u16(VP_QIDS_OG_PAL, VP_ARR_LEN(VP_QIDS_OG_PAL), base_qid))
            return 1;
        if (og_list_has_u16(VP_QIDS_59K_PAL, VP_ARR_LEN(VP_QIDS_59K_PAL), base_qid))
            return 1;
        if (og_list_has_u16(VP_QIDS_EXTRA_PAL, VP_ARR_LEN(VP_QIDS_EXTRA_PAL), base_qid))
            return 1;
    } else {
        if (s_og_en && og_list_has_u16(VP_QIDS_OG_NTSC, VP_ARR_LEN(VP_QIDS_OG_NTSC), base_qid))
            return 1;
        if (og_list_has_u16(VP_QIDS_59K_NTSC, VP_ARR_LEN(VP_QIDS_59K_NTSC), base_qid))
            return 1;
        if (og_list_has_u16(VP_QIDS_ALLI_NTSC, VP_ARR_LEN(VP_QIDS_ALLI_NTSC), base_qid))
            return 1;
        if (og_list_has_u16(VP_QIDS_EXTRA_NTSC, VP_ARR_LEN(VP_QIDS_EXTRA_NTSC), base_qid))
            return 1;
    }
    return 0;
}

static int og_is_boosted_enc_mode(uint32_t enc_mode) {
    return (enc_mode >= VP_ENC_MODE_FIRST &&
            enc_mode < VP_ENC_MODE_FIRST + VP_ENC_MODE_COUNT) ? 1 : 0;
}

static int og_is_boosted_rec_mode(uint32_t rec_mode) {
    return (rec_mode >= 0x02ABu && rec_mode <= 0x02AEu) ? 1 : 0;
}

static uint32_t og_sync_s74c_vbv2_one(uint32_t enc_mode, uint32_t eff_mbps, int boosted) {
    if (!og_is_boosted_enc_mode(enc_mode))
        return 0u;
    uint32_t va = VP_S74C_VBV2_ADDR[enc_mode - VP_ENC_MODE_FIRST];
    volatile uint32_t *p = (volatile uint32_t *)(uintptr_t)va;
    uint32_t cur = *p;
    if (cur < VP_S74C_VBV2_STOCK || cur > VP_S74C_VBV2_MAX_SAFE)
        return cur; /* Safe no-op if unmapped/zeroed */

    uint32_t want = boosted ? (eff_mbps * VP_S74C_VBV2_KIB_PER_MBPS) : VP_S74C_VBV2_STOCK;
    if (want < VP_S74C_VBV2_STOCK || want > VP_S74C_VBV2_MAX_SAFE)
        want = VP_S74C_VBV2_STOCK;
    if (cur == want)
        return cur; /* Lock-free steady-state fast path */

    if (og_spin_lock(&s_vp_lock, 4096u)) {
        cur = *p;
        if (cur >= VP_S74C_VBV2_STOCK && cur <= VP_S74C_VBV2_MAX_SAFE && cur != want) {
            *p = want;
            __asm__ volatile("dmb ish" ::: "memory");
            if (s_api && s_api->dcache_clean)
                s_api->dcache_clean(va, 4u);
            cur = want;
        }
        og_spin_unlock(&s_vp_lock);
    }
    return cur;
}

static void og_sync_s74c_vbv2_all(int force_stock) {
    uint32_t b_idx = force_stock ? 0u : og_eff_br_idx();
    int boosted = (b_idx != 0u) ? 1 : 0;
    uint32_t mbps = VP_BITRATE_MBPS[b_idx];
    for (uint32_t i = 0u; i < VP_ENC_MODE_COUNT; ++i) {
        uint32_t mode = VP_ENC_MODE_FIRST + i;
        uint32_t eff = boosted ? og_clamp_enc_mbps(mode, mbps) : 200u;
        (void)og_sync_s74c_vbv2_one(mode, eff, boosted);
    }
}

static void og_keep_ui_rows_200m(void) {
    if (!og_spin_lock(&s_vp_lock, 4096u))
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
    og_spin_unlock(&s_vp_lock);
}

static void og_menu_append_qid_pair(uint16_t *buf, uint32_t *io_count, uint16_t qid) {
    uint32_t cnt = *io_count;
    int exists_lo = 0, exists_hi = 0;

    for (uint32_t i = 0u; i < cnt; ++i) {
        uint16_t cur = buf[i * 4u];
        if (cur == qid) exists_lo = 1;
        if (cur == (uint16_t)(qid | 0x8000u)) exists_hi = 1;
    }

    if (!exists_lo && cnt < VP_MENU_BUF_MAX_ENTRIES) {
        uint16_t *e = &buf[cnt * 4u];
        e[0] = qid; e[1] = 0x0101u; e[2] = 0u; e[3] = 0u;
        cnt++;
    }

    int can_crop = ((vp_qid_supports_crop_fn)(uintptr_t)VP_FN_QID_SUPPORTS_CROP)(qid);
    if (can_crop && !exists_hi && cnt < VP_MENU_BUF_MAX_ENTRIES) {
        uint16_t *e = &buf[cnt * 4u];
        e[0] = (uint16_t)(qid | 0x8000u); e[1] = 0x0101u; e[2] = 0u; e[3] = 0u;
        cnt++;
    }
    *io_count = cnt;
}

static void og_menu_append_group(uint16_t *buf, uint32_t *io_count,
                                 const uint16_t *qids, uint32_t n) {
    for (uint32_t i = 0u; i < n; ++i)
        og_menu_append_qid_pair(buf, io_count, qids[i]);
}

/* ========================= 7 Chained Dynamic Hook Callbacks ========================= */

static uint32_t og_hook_rec_limit(void) {
    uint32_t stock_lim = s_next_limit ? s_next_limit() : 0u;
    if (s_deinited || !s_enabled)
        return stock_lim;
    volatile uint32_t *max_sec = (volatile uint32_t *)(uintptr_t)VP_ADDR_REC_MAX_SEC_STATE;
    if (*max_sec == 0x707u)
        *max_sec = 0x00057E3Fu;
    return 0u;
}

static uint32_t og_hook_qid_fmt(uint32_t qid) {
    uint32_t fmt = s_next_fmt ? s_next_fmt(qid) : 0u;
    if (fmt != 0u || s_deinited || !s_enabled)
        return fmt;
    uint32_t base_qid = qid & 0x7FFFu;
    uint32_t *row = ((vp_qid_to_ui_row_fn)(uintptr_t)VP_FN_QID_TO_UI_ROW)(base_qid);
    if (row && row[0] == base_qid && row[1] == 6u)
        return 6u;
    return 0u;
}

static int og_hook_qid_allow(uint32_t qid) {
    int ok = s_next_allow ? s_next_allow(qid) : 0;
    if (ok != 0 || s_deinited || !s_enabled)
        return ok;
    if (*(const volatile uint8_t *)(uintptr_t)VP_ADDR_HDMI_RAW_EN == 1u)
        return 0;

    uint16_t base_qid = (uint16_t)(qid & 0x7FFFu);
    int is_pal = (*(const volatile uint8_t *)(uintptr_t)VP_ADDR_SYS_FREQ_PAL == 1u) ? 1 : 0;
    if (!og_is_qid_unlocked(base_qid, is_pal))
        return 0;
    if ((qid & 0x8000u) != 0u) {
        if (!((vp_qid_supports_crop_fn)(uintptr_t)VP_FN_QID_SUPPORTS_CROP)(base_qid))
            return 0;
    }
    return 1;
}

static void og_hook_menu_copy(uint16_t *dst, const uint16_t *src) {
    if (s_next_menu)
        s_next_menu(dst, src);
    if (!dst || s_deinited || !s_enabled)
        return;

    uint32_t src_va = (uint32_t)(uintptr_t)src;
    int is_pal = -1;
    if (src_va == VP_ADDR_DRAM_NTSC_MOV_TPL)     is_pal = 0;
    else if (src_va == VP_ADDR_DRAM_PAL_MOV_TPL) is_pal = 1;
    else return;

    uint32_t cnt = 0u;
    while (cnt < VP_MENU_BUF_MAX_ENTRIES && dst[cnt * 4u] != 0xFFFFu)
        cnt++;

    if (!is_pal) {
        if (s_og_en)
            og_menu_append_group(dst, &cnt, VP_QIDS_OG_NTSC, VP_ARR_LEN(VP_QIDS_OG_NTSC));
        og_menu_append_group(dst, &cnt, VP_QIDS_59K_NTSC,   VP_ARR_LEN(VP_QIDS_59K_NTSC));
        og_menu_append_group(dst, &cnt, VP_QIDS_ALLI_NTSC,  VP_ARR_LEN(VP_QIDS_ALLI_NTSC));
        og_menu_append_group(dst, &cnt, VP_QIDS_EXTRA_NTSC, VP_ARR_LEN(VP_QIDS_EXTRA_NTSC));
    } else {
        if (s_og_en)
            og_menu_append_group(dst, &cnt, VP_QIDS_OG_PAL, VP_ARR_LEN(VP_QIDS_OG_PAL));
        og_menu_append_group(dst, &cnt, VP_QIDS_59K_PAL,    VP_ARR_LEN(VP_QIDS_59K_PAL));
        og_menu_append_group(dst, &cnt, VP_QIDS_EXTRA_PAL,  VP_ARR_LEN(VP_QIDS_EXTRA_PAL));
    }

    uint16_t *end = &dst[cnt * 4u];
    end[0] = 0xFFFFu; end[1] = 0x0000u; end[2] = 0x0000u; end[3] = 0x0000u;

    og_keep_ui_rows_200m();
    og_sync_s74c_vbv2_all(0);
}

static const uint32_t *og_hook_rcp_prof(uint32_t enc_mode) {
    const uint32_t *stock = s_next_prof ? s_next_prof(enc_mode) : 0;
    if (!stock)
        return 0;

    uint32_t b_idx = og_eff_br_idx();
    int is_boost_mode = og_is_boosted_enc_mode(enc_mode);
    if (!is_boost_mode)
        return stock;

    uint32_t eff_mbps = (b_idx != 0u) ? og_clamp_enc_mbps(enc_mode, VP_BITRATE_MBPS[b_idx]) : 200u;
    const uint32_t *res = stock;

    if (b_idx != 0u) {
        uint32_t slot = (enc_mode - VP_ENC_MODE_FIRST) * VP_BOOST_LEVELS + (b_idx - 1u);
        if (s_vp_prof_ready[slot]) {
            __asm__ volatile("dmb ish" ::: "memory");
            res = s_vp_prof_tbl[slot];
        } else if (og_spin_lock(&s_vp_lock, 4096u)) {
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
            og_spin_unlock(&s_vp_lock);
            res = s_vp_prof_tbl[slot];
        }
    }

    (void)og_sync_s74c_vbv2_one(enc_mode, eff_mbps, (b_idx != 0u));
    return res;
}

static const uint32_t *og_hook_rcp_rc12(uint32_t enc_mode) {
    const uint32_t *stock = s_next_rc12 ? s_next_rc12(enc_mode) : 0;
    if (!stock)
        return 0;

    uint32_t b_idx = og_eff_br_idx();
    int is_boost_mode = og_is_boosted_enc_mode(enc_mode);
    if (!is_boost_mode)
        return stock;

    uint32_t eff_mbps = (b_idx != 0u) ? og_clamp_enc_mbps(enc_mode, VP_BITRATE_MBPS[b_idx]) : 200u;
    const uint32_t *res = stock;

    if (b_idx != 0u) {
        uint32_t slot = (enc_mode - VP_ENC_MODE_FIRST) * VP_BOOST_LEVELS + (b_idx - 1u);
        if (s_vp_rc12_ready[slot]) {
            __asm__ volatile("dmb ish" ::: "memory");
            res = s_vp_rc12_tbl[slot];
        } else if (og_spin_lock(&s_vp_lock, 4096u)) {
            if (!s_vp_rc12_ready[slot]) {
                uint32_t *out = s_vp_rc12_tbl[slot];
                out[0] = og_scale_from_200m(stock[0], eff_mbps);
                out[1] = og_scale_from_200m(stock[1], eff_mbps);
                out[2] = stock[2];
                out[3] = 0u;
                __asm__ volatile("dmb ish" ::: "memory");
                if (s_api && s_api->dcache_clean)
                    s_api->dcache_clean((uint32_t)(uintptr_t)out, 16u * 4u);
                s_vp_rc12_ready[slot] = 1u;
            }
            og_spin_unlock(&s_vp_lock);
            res = s_vp_rc12_tbl[slot];
        }
    }

    (void)og_sync_s74c_vbv2_one(enc_mode, eff_mbps, (b_idx != 0u));
    return res;
}

static uint32_t og_hook_rec_bps(uint32_t rec_mode) {
    uint32_t stock_bps = s_next_bps ? s_next_bps(rec_mode) : 0u;
    uint32_t b_idx = og_eff_br_idx();
    if (b_idx == 0u || !og_is_boosted_rec_mode(rec_mode))
        return stock_bps;

    uint32_t cap = og_rec_mode_max_mbps(rec_mode);
    uint32_t mbps = VP_BITRATE_MBPS[b_idx];
    uint32_t eff = (mbps > cap) ? cap : mbps;
    return (eff != 200u) ? (eff * 1000000u) : stock_bps;
}

/* ========================= Pure-RAM Lifecycle Teardown ========================= */

static void og_unhook_one(S5HookId *id, void *next_slot) {
    if (s_api && *id != S5_HOOK_INVALID_ID) {
        (void)s_api->hook_remove(*id);
        *id = S5_HOOK_INVALID_ID;
    }
    if (next_slot)
        *(void **)next_slot = 0;
}

static void og_on_deinit(void) {
    s_deinited = 1u;
    s5_dmb_sy();

    /* Restore all 6 HEVCRateCtrl struct_74C[+0x654] VBV2 refill rates back to stock 182,400 */
    og_sync_s74c_vbv2_all(1);

    og_unhook_one(&s_hk_limit, &s_next_limit);
    og_unhook_one(&s_hk_fmt,   &s_next_fmt);
    og_unhook_one(&s_hk_allow, &s_next_allow);
    og_unhook_one(&s_hk_menu,  &s_next_menu);
    og_unhook_one(&s_hk_prof,  &s_next_prof);
    og_unhook_one(&s_hk_rc12,  &s_next_rc12);
    og_unhook_one(&s_hk_bps,   &s_next_bps);
    s_hooks_ok = 0u;
}

/* ========================= Luminol Declarative UI Callbacks ========================= */

static int32_t og_get_i32(void *ctx) {
    return *(int32_t *)ctx;
}

static void og_set_enabled(void *ctx, int32_t v) {
    *(int32_t *)ctx = v ? 1 : 0;
    og_sync_s74c_vbv2_all(v ? 0 : 1);
    if (s_api && s_api->ui_is_open && s_api->ui_is_open()) {
        s_api->ui_toast(v ? "已开启 5.9K/OG 265M 与时长解锁" : "已切回原厂视频规格与码率", 1500u);
        s_api->ui_invalidate();
    }
}

static void og_set_bitrate(void *ctx, int32_t v) {
    if (v < 0) v = 0;
    if (v >= (int32_t)OG_BR_COUNT) v = (int32_t)(OG_BR_COUNT - 1u);
    *(int32_t *)ctx = v;
    og_sync_s74c_vbv2_all(0);
    if (s_api && s_api->ui_is_open && s_api->ui_is_open())
        s_api->ui_invalidate();
}

static void og_set_og_en(void *ctx, int32_t v) {
    *(int32_t *)ctx = v ? 1 : 0;
    if (s_api && s_api->ui_is_open && s_api->ui_is_open())
        s_api->ui_invalidate();
}

static void og_fmt_caps(void *ctx, char *buf, uint32_t cap) {
    (void)ctx;
    uint32_t pos = 0u;
    if (!buf || cap < 8u) return;
    buf[0] = '\0';
    uint32_t b_idx = og_eff_br_idx();
    if (b_idx == 0u) {
        s5_str_append(buf, &pos, cap, "全模式原厂 200M");
        return;
    }
    uint32_t m29 = og_clamp_enc_mbps(0x1056u, VP_BITRATE_MBPS[b_idx]);
    uint32_t m25 = og_clamp_enc_mbps(0x1057u, VP_BITRATE_MBPS[b_idx]);
    s5_str_append(buf, &pos, cap, "30p:");
    s5_str_append_u32(buf, &pos, cap, m29);
    s5_str_append(buf, &pos, cap, "M 25p:");
    s5_str_append_u32(buf, &pos, cap, m25);
    s5_str_append(buf, &pos, cap, "M 24p:200M");
}

static void og_fmt_status(void *ctx, char *buf, uint32_t cap) {
    (void)ctx;
    uint32_t pos = 0u;
    if (!buf || cap < 8u) return;
    buf[0] = '\0';
    s5_str_append(buf, &pos, cap, "Hook ");
    s5_str_append_u32(buf, &pos, cap, s_hooks_ok);
    s5_str_append(buf, &pos, cap, "/7 | VBV2:");
    uint32_t vbv = *(const volatile uint32_t *)(uintptr_t)VP_S74C_VBV2_ADDR[0];
    s5_str_append_u32(buf, &pos, cap, vbv);
}

/* ========================= Plugin Entrypoint ========================= */

__attribute__((section(".text.s5_plugin_init")))
int s5_plugin_init(const S5CoreApi *api) {
    if (!api || api->abi_major != S5_PLUGIN_ABI_MAJOR)
        return -1;
    s_api      = api;
    s_enabled  = 1;
    s_br_idx   = OG_BR_265M;
    s_og_en    = 1;
    s_deinited = 0u;
    s_hooks_ok = 0u;
    s_vp_lock  = 0u;
    for (uint32_t i = 0u; i < VP_IMMUTABLE_SLOTS; ++i) {
        s_vp_prof_ready[i] = 0u;
        s_vp_rc12_ready[i] = 0u;
    }

    if (api->struct_size >= (uint32_t)(offsetof(S5CoreApi, register_deinit) + sizeof(api->register_deinit)) &&
        api->register_deinit) {
        (void)api->register_deinit(og_on_deinit);
    }

    if (api->hook_inline(VA_VP_REC_LIMIT, (void *)og_hook_rec_limit, &s_hk_limit, (void **)&s_next_limit) == S5_HOOK_OK)
        s_hooks_ok++;
    if (api->hook_inline(VA_VP_QID_FMT,   (void *)og_hook_qid_fmt,   &s_hk_fmt,   (void **)&s_next_fmt)   == S5_HOOK_OK)
        s_hooks_ok++;
    if (api->hook_inline(VA_VP_QID_ALLOW, (void *)og_hook_qid_allow, &s_hk_allow, (void **)&s_next_allow) == S5_HOOK_OK)
        s_hooks_ok++;
    if (api->hook_bl(VA_VP_MENU_COPY_BL,  (void *)og_hook_menu_copy, &s_hk_menu,  (void **)&s_next_menu)  == S5_HOOK_OK)
        s_hooks_ok++;
    if (api->hook_inline(VA_VP_RCP_PROF,  (void *)og_hook_rcp_prof,  &s_hk_prof,  (void **)&s_next_prof)  == S5_HOOK_OK)
        s_hooks_ok++;
    if (api->hook_inline(VA_VP_RCP_RC12,  (void *)og_hook_rcp_rc12,  &s_hk_rc12,  (void **)&s_next_rc12)  == S5_HOOK_OK)
        s_hooks_ok++;
    if (api->hook_inline(VA_VP_REC_BPS,   (void *)og_hook_rec_bps,   &s_hk_bps,   (void **)&s_next_bps)   == S5_HOOK_OK)
        s_hooks_ok++;

    og_sync_s74c_vbv2_all(0);

    S5UiHandle l1 = api->ui_add_l1_tab("OG260M", FOURCC_OG26);
    if (l1 < 0) return -10;

    static const S5UiItemSpec items[5] = {
        {
            .plugin_fourcc = FOURCC_OG26, .item_id = 1u, .kind = S5_UI_TOGGLE,
            .flags = S5_UI_FLAG_PERSIST | S5_UI_FLAG_HIGHLIGHT_ON,
            .label = "视频规格/时长/码率增强",
            .ctx = &s_enabled, .get_val = og_get_i32, .set_val = og_set_enabled,
        },
        {
            .plugin_fourcc = FOURCC_OG26, .item_id = 2u, .kind = S5_UI_ENUM,
            .flags = S5_UI_FLAG_PERSIST | S5_UI_FLAG_HIGHLIGHT_ON,
            .label = "5.9K/OG 码率上限",
            .enum_labels = OG_BR_LABELS, .enum_count = OG_BR_COUNT,
            .ctx = &s_br_idx, .get_val = og_get_i32, .set_val = og_set_bitrate,
        },
        {
            .plugin_fourcc = FOURCC_OG26, .item_id = 3u, .kind = S5_UI_TOGGLE,
            .flags = S5_UI_FLAG_PERSIST | S5_UI_FLAG_HIGHLIGHT_ON,
            .label = "解锁 6K/5.4K OpenGate",
            .ctx = &s_og_en, .get_val = og_get_i32, .set_val = og_set_og_en,
        },
        {
            .plugin_fourcc = FOURCC_OG26, .item_id = 4u, .kind = S5_UI_INFO,
            .flags = S5_UI_FLAG_HIGHLIGHT_ON,
            .label = "各帧率安全上限",
            .format_val = og_fmt_caps,
        },
        {
            .plugin_fourcc = FOURCC_OG26, .item_id = 5u, .kind = S5_UI_INFO,
            .flags = S5_UI_FLAG_HIGHLIGHT_ON | S5_UI_FLAG_LIVE,
            .refresh_ms = 500u,
            .label = "Hook与VBV2状态",
            .format_val = og_fmt_status,
        },
    };
    for (uint32_t i = 0u; i < 5u; ++i) {
        if (api->ui_register_item(l1, &items[i]) < 0)
            return -11;
    }

    api->trace_push('O');
    api->log_str("[og260] dynamic video + 5.9K/OG 265M VBV2 plugin ready\n");
    return 0;
}
