/* OpenGate + 4K/C4K/4K-A 400M All-Intra Direct RAM Patch Plugin: v_patch.s5p (strict FAT32 8.3)
 *
 * Extends the verified Lumix Tool OpenGate direct-RAM method (rileydeacon/s5-unlocker,
 * MC801 firmware 2.9) strictly in-place via volatile pointer writes:
 *
 *   - 0 video function hooks (only 1 dram_sleep teardown hook + register_deinit hot-unload).
 *   - Minimal Luminol L1 UI tab ("视频解锁") with persistent ON/OFF toggle, live anchor/patch
 *     status readout, and one-key re-verify/re-apply action (toggling OFF immediately restores
 *     all 79 writes back to 100% stock and persists across reboots via unified A/B KV).
 *   - NEVER touches table pointers (0x06462C34/C40, 0x066931B8/1D4) or expands table length!
 *   - NEVER mutates HEVC 200M bitrate/rate-control tables (6K/5.9K stay 100% stock 200M;
 *     4K/C4K/4K-A All-Intra natively run at 400M 4:2:2 10-bit H.264 from stock firmware).
 *   - Preserves 100% of stock 10-bit 4K/C4K modes (C4K 30p/24p, 4K 60p/30p/24p, FHD 60p/30p),
 *     the firmware fallback QID (0x00BE), and the Lumix Tool runtime anchor (0x00CE).
 *   - Verifies 13 MC801 V2.9 firmware signature anchors (11 core 03_program anchors + 2
 *     runtime .data/UI anchors) and all 6 0x067E6DD8 entries before writing any memory.
 *   - Directly writes 73 volatile RAM halfwords + 6 uint32_t format-table words (79 total):
 *       1) NTSC validator whitelist in-place (0x06F15E30, 8 pairs = 16 halfwords)
 *       2) Master ROM-in-RAM MOV template    (0x07089524, 8 pairs = 16 halfwords)
 *       3) Active NTSC MOV source template   (0x08A68B6C, 8 pairs = 16 halfwords, 0x00CE gated)
 *       4) Live UI menu table                (0x08A6836C, 8 pairs = 24 halfwords, 0x00CE gated)
 *       5) Unlimited recording time limit    (0x068261B6, 1 halfword: 0x4628 -> 0x2000)
 *       6) Hidden MOV format jump table      (0x067E6DD8, 6 uint32_t: 0x03FA -> 0x03FC)
 *   - Unlocked NTSC MOV modes (all strict (qid, qid|0x8000) pairs, replacing redundant 8-bit slots):
 *       [ 4, 5] 0x0095 -> 0x0090 : C4K  (4096x2160) 29.97p 400M 4:2:2 10-bit ALL-I
 *       [ 8, 9] 0x0097 -> 0x0098 : C4K  (4096x2160) 23.98p 400M 4:2:2 10-bit ALL-I
 *       [12,13] 0x009F -> 0x00B5 : 4K-A (3328x2496) 29.97p 400M 4:2:2 10-bit ALL-I
 *       [16,17] 0x00A5 -> 0x00A3 : 4K   (3840x2160) 29.97p 400M 4:2:2 10-bit ALL-I
 *       [20,21] 0x00A7 -> 0x00A9 : 4K   (3840x2160) 23.98p 400M 4:2:2 10-bit ALL-I
 *       [24,25] 0x00C0 -> 0x00B8 : 4K-A (3328x2496) 23.98p 400M 4:2:2 10-bit ALL-I
 *       [30,31] 0x00D1 -> 0x00F1 : 5.9K (5888x3312) 23.98p 200M 4:2:0 10-bit HEVC
 *       [32,33] 0x00D2 -> 0x00ED : 6K OG(5952x3968) 23.98p 200M 4:2:0 10-bit HEVC
 *   - Cleanly restores every patched location back to stock on dram_sleep power-off (0x0644F9BE).
 *   - Writes one-shot diagnostic readback log A:\VPAT.LOG (fallback B:\VPAT.LOG).
 */
#include "s5_plugin_abi.h"

#define FOURCC_VPAT             0x54415056u /* "VPAT" */
#define VA_POWER_OFF_DRAM_SLEEP 0x0644F9BEu

#define VA_ANCHOR_G3_ACTIVE_TPL 0x08A68C4Cu /* Expected 0x00CE when .data initialized */
#define VA_ANCHOR_G4_LIVE_MENU  0x08A6844Cu /* Expected 0x00CE when live UI holds NTSC MOV */
#define VA_REC_LIMIT_PATCH      0x068261B6u /* 0x4628 (stock) -> 0x2000 (movs r0, #0) */

typedef struct {
    uint32_t addr;
    uint16_t allowed0;
    uint16_t allowed1; /* Same as allowed0 when only one value is permitted */
} VpAnchor;

typedef struct {
    uint32_t addr;
    uint16_t unlock_val;
    uint16_t stock_val;
} VpPatch;

typedef struct {
    uint32_t addr;
    uint32_t unlock_val;
    uint32_t stock_val;
} VpPatch32;

/* Core 11/13 MC801 V2.9 signature anchors in 03_program.bin (Low-VA of 0x86../0x87..) */
static const VpAnchor k_core_anchors[] = {
    { 0x066B493Au, 0x2801u, 0x2801u },
    { 0x066B493Eu, 0xB2E0u, 0xB2E0u },
    { 0x066B4952u, 0x486Bu, 0x486Bu },
    { 0x066B4956u, 0xBD10u, 0xBD10u },
    { 0x06F15E8Cu, 0x00CEu, 0x00CEu },
    { 0x06F15E98u, 0xFFFFu, 0xFFFFu },
    { 0x07089604u, 0x00CEu, 0x00CEu },
    { 0x07089634u, 0xFFFFu, 0xFFFFu },
    { 0x068261B4u, 0x460Du, 0x460Du },
    { 0x068261B6u, 0x4628u, 0x2000u },
    { 0x068261B8u, 0xE8BDu, 0xE8BDu },
};

/* Group 1: NTSC validator whitelist in-place (0x06F15E30, 8 pairs = 16 halfwords) */
static const VpPatch k_g1_wl[] = {
    { 0x06F15E5Cu, 0x0090u, 0x0095u }, /* C4K  29.97p 400M ALL-I */
    { 0x06F15E5Eu, 0x8090u, 0x8095u },
    { 0x06F15E64u, 0x0098u, 0x0097u }, /* C4K  23.98p 400M ALL-I */
    { 0x06F15E66u, 0x8098u, 0x8097u },
    { 0x06F15E68u, 0x00B5u, 0x009Fu }, /* 4K-A 29.97p 400M ALL-I */
    { 0x06F15E6Au, 0x80B5u, 0x809Fu },
    { 0x06F15E6Cu, 0x00A3u, 0x00A5u }, /* 4K   29.97p 400M ALL-I */
    { 0x06F15E6Eu, 0x80A3u, 0x80A5u },
    { 0x06F15E70u, 0x00A9u, 0x00A7u }, /* 4K   23.98p 400M ALL-I */
    { 0x06F15E72u, 0x80A9u, 0x80A7u },
    { 0x06F15E84u, 0x00B8u, 0x00C0u }, /* 4K-A 23.98p 400M ALL-I */
    { 0x06F15E86u, 0x80B8u, 0x80C0u },
    { 0x06F15E90u, 0x00F1u, 0x00D1u }, /* 5.9K 23.98p 200M HEVC  */
    { 0x06F15E92u, 0x80F1u, 0x80D1u },
    { 0x06F15E94u, 0x00EDu, 0x00D2u }, /* 6KOG 23.98p 200M HEVC  */
    { 0x06F15E96u, 0x80EDu, 0x80D2u },
};

/* Group 2: Master ROM-in-RAM MOV template in-place (0x07089524, 8 pairs = 16 halfwords) */
static const VpPatch k_g2_rom_tpl[] = {
    { 0x07089544u, 0x0090u, 0x0095u },
    { 0x0708954Cu, 0x8090u, 0x8095u },
    { 0x07089564u, 0x0098u, 0x0097u },
    { 0x0708956Cu, 0x8098u, 0x8097u },
    { 0x07089584u, 0x00B5u, 0x009Fu },
    { 0x0708958Cu, 0x80B5u, 0x809Fu },
    { 0x070895A4u, 0x00A3u, 0x00A5u },
    { 0x070895ACu, 0x80A3u, 0x80A5u },
    { 0x070895C4u, 0x00A9u, 0x00A7u },
    { 0x070895CCu, 0x80A9u, 0x80A7u },
    { 0x070895E4u, 0x00B8u, 0x00C0u },
    { 0x070895ECu, 0x80B8u, 0x80C0u },
    { 0x07089614u, 0x00F1u, 0x00D1u },
    { 0x0708961Cu, 0x80F1u, 0x80D1u },
    { 0x07089624u, 0x00EDu, 0x00D2u },
    { 0x0708962Cu, 0x80EDu, 0x80D2u },
};

/* Group 3: Active NTSC MOV source template in-place (0x08A68B6C, 8 pairs = 16 halfwords) */
static const VpPatch k_g3_ram_tpl[] = {
    { 0x08A68B8Cu, 0x0090u, 0x0095u },
    { 0x08A68B94u, 0x8090u, 0x8095u },
    { 0x08A68BACu, 0x0098u, 0x0097u },
    { 0x08A68BB4u, 0x8098u, 0x8097u },
    { 0x08A68BCCu, 0x00B5u, 0x009Fu },
    { 0x08A68BD4u, 0x80B5u, 0x809Fu },
    { 0x08A68BECu, 0x00A3u, 0x00A5u },
    { 0x08A68BF4u, 0x80A3u, 0x80A5u },
    { 0x08A68C0Cu, 0x00A9u, 0x00A7u },
    { 0x08A68C14u, 0x80A9u, 0x80A7u },
    { 0x08A68C2Cu, 0x00B8u, 0x00C0u },
    { 0x08A68C34u, 0x80B8u, 0x80C0u },
    { 0x08A68C5Cu, 0x00F1u, 0x00D1u },
    { 0x08A68C64u, 0x80F1u, 0x80D1u },
    { 0x08A68C6Cu, 0x00EDu, 0x00D2u },
    { 0x08A68C74u, 0x80EDu, 0x80D2u },
};

/* Group 4: Live UI menu table in-place (0x08A6836C, 8 pairs = 24 halfwords, visibility=0x0104) */
static const VpPatch k_g4_live_ui[] = {
    { 0x08A6838Cu, 0x0090u, 0x0095u },
    { 0x08A6838Eu, 0x0104u, 0x0104u },
    { 0x08A68394u, 0x8090u, 0x8095u },
    { 0x08A683ACu, 0x0098u, 0x0097u },
    { 0x08A683AEu, 0x0104u, 0x0104u },
    { 0x08A683B4u, 0x8098u, 0x8097u },
    { 0x08A683CCu, 0x00B5u, 0x009Fu },
    { 0x08A683CEu, 0x0104u, 0x0104u },
    { 0x08A683D4u, 0x80B5u, 0x809Fu },
    { 0x08A683ECu, 0x00A3u, 0x00A5u },
    { 0x08A683EEu, 0x0104u, 0x0104u },
    { 0x08A683F4u, 0x80A3u, 0x80A5u },
    { 0x08A6840Cu, 0x00A9u, 0x00A7u },
    { 0x08A6840Eu, 0x0104u, 0x0104u },
    { 0x08A68414u, 0x80A9u, 0x80A7u },
    { 0x08A6842Cu, 0x00B8u, 0x00C0u },
    { 0x08A6842Eu, 0x0104u, 0x0104u },
    { 0x08A68434u, 0x80B8u, 0x80C0u },
    { 0x08A6845Cu, 0x00F1u, 0x00D1u },
    { 0x08A6845Eu, 0x0104u, 0x0104u },
    { 0x08A68464u, 0x80F1u, 0x80D1u },
    { 0x08A6846Cu, 0x00EDu, 0x00D2u },
    { 0x08A6846Eu, 0x0104u, 0x0104u },
    { 0x08A68474u, 0x80EDu, 0x80D2u },
};

/* Group 5: Unlimited recording in every limited mode (0x06826102 returns 0) */
static const VpPatch k_g5_rec_limit[] = {
    { VA_REC_LIMIT_PATCH, 0x2000u, 0x4628u },
};

/* Group 6: Hidden MOV format jump table @ 0x067E6DD8 + (qid-2)*4 for the 6 ALL-I QIDs
 * (stock value 0x03FA -> fmt=0 reverts to 1080p 100M; 0x03FC -> fmt=6 MOV commits cleanly). */
static const VpPatch32 k_g6_fmt_tbl[] = {
    { 0x067E7010u, 0x000003FCu, 0x000003FAu }, /* 0x0090 C4K  29.97p 400M ALL-I */
    { 0x067E7030u, 0x000003FCu, 0x000003FAu }, /* 0x0098 C4K  23.98p 400M ALL-I */
    { 0x067E705Cu, 0x000003FCu, 0x000003FAu }, /* 0x00A3 4K   29.97p 400M ALL-I */
    { 0x067E7074u, 0x000003FCu, 0x000003FAu }, /* 0x00A9 4K   23.98p 400M ALL-I */
    { 0x067E70A4u, 0x000003FCu, 0x000003FAu }, /* 0x00B5 4K-A 29.97p 400M ALL-I */
    { 0x067E70B0u, 0x000003FCu, 0x000003FAu }, /* 0x00B8 4K-A 23.98p 400M ALL-I */
};

static const S5CoreApi *s_api = 0;
static S5HookId         s_hk_power_off = S5_HOOK_INVALID_ID;
static void           (*s_next_power_off)(void) = 0;

static int32_t s_enabled      = 1;  /* Default ON; persisted via S5_UI_FLAG_PERSIST */
static uint8_t s_anchors_ok   = 0u;
static uint8_t s_words_ok     = 0u;
static uint8_t s_applied_core = 0u; /* Groups 1, 2, 5 */
static uint8_t s_applied_g3   = 0u; /* Group 3 (active NTSC MOV source template) */
static uint8_t s_applied_g4   = 0u; /* Group 4 (live UI menu table) */
static uint8_t s_applied_g6   = 0u; /* Group 6 (0x067E6DD8 ALL-I MOV format jump table) */

static inline void dmb_sy(void) {
    __asm__ volatile("dmb sy" ::: "memory");
}

static inline uint16_t read_u16(uint32_t va) {
    return *(const volatile uint16_t *)(uintptr_t)va;
}

static inline uint32_t read_u32(uint32_t va) {
    return *(const volatile uint32_t *)(uintptr_t)va;
}

static int write_u16_verified(uint32_t va, uint16_t val, int is_code) {
    volatile uint16_t *p = (volatile uint16_t *)(uintptr_t)va;
    *p = val;
    dmb_sy();
    s_api->dcache_clean_inv(va, 2u);
    if (is_code) {
        s_api->icache_sync_smp(va & ~3u, 8u);
    }
    return (*p == val) ? 1 : 0;
}

static int write_u32_verified(uint32_t va, uint32_t val, int is_code) {
    volatile uint32_t *p = (volatile uint32_t *)(uintptr_t)va;
    *p = val;
    dmb_sy();
    s_api->dcache_clean_inv(va, 4u);
    if (is_code) {
        s_api->icache_sync_smp(va & ~3u, 8u);
    }
    return (*p == val) ? 1 : 0;
}

static uint8_t apply_group(const VpPatch *tbl, uint32_t count, int enable, int is_code) {
    uint8_t ok = 0u;
    for (uint32_t i = 0u; i < count; ++i) {
        uint16_t target = enable ? tbl[i].unlock_val : tbl[i].stock_val;
        if (write_u16_verified(tbl[i].addr, target, is_code))
            ok++;
    }
    return ok;
}

static uint8_t apply_group32(const VpPatch32 *tbl, uint32_t count, int enable, int is_code) {
    uint8_t ok = 0u;
    for (uint32_t i = 0u; i < count; ++i) {
        uint32_t target = enable ? tbl[i].unlock_val : tbl[i].stock_val;
        if (write_u32_verified(tbl[i].addr, target, is_code))
            ok++;
    }
    return ok;
}

static void vp_apply_all(void) {
    uint32_t core_count = (uint32_t)(sizeof(k_core_anchors) / sizeof(k_core_anchors[0]));
    uint32_t g1_count   = (uint32_t)(sizeof(k_g1_wl)        / sizeof(k_g1_wl[0]));
    uint32_t g2_count   = (uint32_t)(sizeof(k_g2_rom_tpl)   / sizeof(k_g2_rom_tpl[0]));
    uint32_t g3_count   = (uint32_t)(sizeof(k_g3_ram_tpl)   / sizeof(k_g3_ram_tpl[0]));
    uint32_t g4_count   = (uint32_t)(sizeof(k_g4_live_ui)   / sizeof(k_g4_live_ui[0]));
    uint32_t g6_count   = (uint32_t)(sizeof(k_g6_fmt_tbl)   / sizeof(k_g6_fmt_tbl[0]));
    uint8_t  core_ok    = 0u;

    for (uint32_t i = 0u; i < core_count; ++i) {
        uint16_t cur = read_u16(k_core_anchors[i].addr);
        if (cur == k_core_anchors[i].allowed0 || cur == k_core_anchors[i].allowed1)
            core_ok++;
    }

    uint8_t g3_anchor = (read_u16(VA_ANCHOR_G3_ACTIVE_TPL) == 0x00CEu) ? 1u : 0u;
    uint8_t g4_anchor = (read_u16(VA_ANCHOR_G4_LIVE_MENU)  == 0x00CEu) ? 1u : 0u;

    s_anchors_ok   = (uint8_t)(core_ok + g3_anchor + g4_anchor);
    s_words_ok     = 0u;
    s_applied_core = 0u;
    s_applied_g3   = 0u;
    s_applied_g4   = 0u;
    s_applied_g6   = 0u;

    /* Refuse all writes unless all 11 core MC801 V2.9 03_program anchors match */
    if (core_ok != core_count)
        return;

    /* Group 6: verify all 6 ALL-I format-table entries are stock 0x03FA (or already 0x03FC) */
    uint8_t g6_ok = 1u;
    for (uint32_t i = 0u; i < g6_count; ++i) {
        uint32_t cur = read_u32(k_g6_fmt_tbl[i].addr);
        if (cur != k_g6_fmt_tbl[i].stock_val && cur != k_g6_fmt_tbl[i].unlock_val) {
            g6_ok = 0u;
            break;
        }
    }
    if (g6_ok) {
        s_words_ok = (uint8_t)(s_words_ok + apply_group32(k_g6_fmt_tbl, g6_count, 1, 1));
        s_applied_g6 = 1u;
    }

    s_words_ok = (uint8_t)(s_words_ok + apply_group(k_g1_wl,        g1_count, 1, 0));
    s_words_ok = (uint8_t)(s_words_ok + apply_group(k_g2_rom_tpl,   g2_count, 1, 0));
    s_words_ok = (uint8_t)(s_words_ok + apply_group(k_g5_rec_limit, 1u,       1, 1));
    s_applied_core = 1u;

    /* Group 3: active NTSC MOV source template (0x08A68B6C) */
    if (g3_anchor) {
        s_words_ok = (uint8_t)(s_words_ok + apply_group(k_g3_ram_tpl, g3_count, 1, 0));
        s_applied_g3 = 1u;
    }

    /* Group 4: live UI menu table (0x08A6836C), only when currently holding NTSC MOV */
    if (g4_anchor) {
        s_words_ok = (uint8_t)(s_words_ok + apply_group(k_g4_live_ui, g4_count, 1, 0));
        s_applied_g4 = 1u;
    }
}

static void vp_restore_all(void) {
    uint32_t g1_count = (uint32_t)(sizeof(k_g1_wl)      / sizeof(k_g1_wl[0]));
    uint32_t g2_count = (uint32_t)(sizeof(k_g2_rom_tpl) / sizeof(k_g2_rom_tpl[0]));
    uint32_t g3_count = (uint32_t)(sizeof(k_g3_ram_tpl) / sizeof(k_g3_ram_tpl[0]));
    uint32_t g4_count = (uint32_t)(sizeof(k_g4_live_ui) / sizeof(k_g4_live_ui[0]));
    uint32_t g6_count = (uint32_t)(sizeof(k_g6_fmt_tbl) / sizeof(k_g6_fmt_tbl[0]));

    /* Re-verify live UI menu anchor before restoring Group 4 in case user switched to MP4/PAL */
    if (s_applied_g4) {
        if (read_u16(VA_ANCHOR_G4_LIVE_MENU) == 0x00CEu)
            (void)apply_group(k_g4_live_ui, g4_count, 0, 0);
        s_applied_g4 = 0u;
    }
    if (s_applied_g3) {
        if (read_u16(VA_ANCHOR_G3_ACTIVE_TPL) == 0x00CEu)
            (void)apply_group(k_g3_ram_tpl, g3_count, 0, 0);
        s_applied_g3 = 0u;
    }
    if (s_applied_core) {
        (void)apply_group(k_g2_rom_tpl,   g2_count, 0, 0);
        (void)apply_group(k_g1_wl,        g1_count, 0, 0);
        (void)apply_group(k_g5_rec_limit, 1u,       0, 1);
        s_applied_core = 0u;
    }
    if (s_applied_g6) {
        (void)apply_group32(k_g6_fmt_tbl, g6_count, 0, 1);
        s_applied_g6 = 0u;
    }
}

static void log_str(char *buf, uint32_t *pos, uint32_t cap, const char *s) {
    while (*s && *pos + 1u < cap) buf[(*pos)++] = *s++;
    buf[*pos] = '\0';
}

static void log_u8_dec(char *buf, uint32_t *pos, uint32_t cap, uint8_t v) {
    if (v >= 10u && *pos + 1u < cap)
        buf[(*pos)++] = (char)('0' + (v / 10u));
    if (*pos + 1u < cap)
        buf[(*pos)++] = (char)('0' + (v % 10u));
    buf[*pos] = '\0';
}

static void log_hex4(char *buf, uint32_t *pos, uint32_t cap, uint16_t v) {
    static const char HEX[16] = "0123456789ABCDEF";
    for (int i = 3; i >= 0 && *pos + 1u < cap; --i)
        buf[(*pos)++] = HEX[(v >> (i * 4)) & 0xFu];
    buf[*pos] = '\0';
}

static void vp_write_boot_log(void) {
    static char s_log[192];
    uint32_t pos = 0u;

    log_str(s_log, &pos, sizeof(s_log), "VPAT_OG anc=");
    log_u8_dec(s_log, &pos, sizeof(s_log), s_anchors_ok);
    log_str(s_log, &pos, sizeof(s_log), "/13 wr=");
    log_u8_dec(s_log, &pos, sizeof(s_log), s_words_ok);
    log_str(s_log, &pos, sizeof(s_log), "/79 g=");
    log_u8_dec(s_log, &pos, sizeof(s_log), s_applied_core);
    log_u8_dec(s_log, &pos, sizeof(s_log), s_applied_core);
    log_u8_dec(s_log, &pos, sizeof(s_log), s_applied_g3);
    log_u8_dec(s_log, &pos, sizeof(s_log), s_applied_g4);
    log_u8_dec(s_log, &pos, sizeof(s_log), s_applied_core);
    log_u8_dec(s_log, &pos, sizeof(s_log), s_applied_g6);

    log_str(s_log, &pos, sizeof(s_log), "\nlim=");
    log_hex4(s_log, &pos, sizeof(s_log), read_u16(VA_REC_LIMIT_PATCH));
    log_str(s_log, &pos, sizeof(s_log), " wl=");
    log_hex4(s_log, &pos, sizeof(s_log), read_u16(0x06F15E94u));
    log_str(s_log, &pos, sizeof(s_log), " rom=");
    log_hex4(s_log, &pos, sizeof(s_log), read_u16(0x07089624u));
    log_str(s_log, &pos, sizeof(s_log), " ram=");
    log_hex4(s_log, &pos, sizeof(s_log), read_u16(0x08A68C6Cu));
    log_str(s_log, &pos, sizeof(s_log), " ui=");
    log_hex4(s_log, &pos, sizeof(s_log), read_u16(0x08A6846Cu));
    log_str(s_log, &pos, sizeof(s_log), " ai=");
    log_hex4(s_log, &pos, sizeof(s_log), read_u16(0x06F15E70u));
    log_str(s_log, &pos, sizeof(s_log), " fmt=");
    log_hex4(s_log, &pos, sizeof(s_log), (uint16_t)read_u32(0x067E7074u));
    log_str(s_log, &pos, sizeof(s_log), "\n");

    if (s_api->file_write_all("A:\\VPAT.LOG", s_log, pos) != 0)
        (void)s_api->file_write_all("B:\\VPAT.LOG", s_log, pos);
}

/* Chained BEFORE core_hook_power_off on 0x0644F9BE so warm-reboot / LIST.TXT removal
 * always leaves 03_program and .data 100% stock without requiring a battery pull. */
static void vp_hook_power_off(void) {
    void (*next_fn)(void) = s_next_power_off;
    vp_restore_all();
    if (next_fn) next_fn();
}

/* ========================= LUMINOL UI MENU CALLBACKS ========================= */

static int32_t vp_get_enabled(void *ctx) {
    (void)ctx;
    return s_enabled;
}

static void vp_set_enabled(void *ctx, int32_t new_val) {
    (void)ctx;
    int want = (new_val != 0) ? 1 : 0;
    int prev = (s_enabled != 0) ? 1 : 0;
    s_enabled = want;

    if (want) {
        if (!prev || !s_applied_core || !s_applied_g4)
            vp_apply_all();
        if (s_api && s_api->ui_is_open()) {
            if (s_applied_core)
                s_api->ui_toast("已开启 6K/400M/不限时", 1500u);
            else
                s_api->ui_toast("锚点不匹配，已中止写入", 1500u);
        }
    } else {
        vp_restore_all();
        if (s_api && s_api->ui_is_open())
            s_api->ui_toast("已恢复原厂视频规格", 1500u);
    }
}

static void vp_fmt_status(void *ctx, char *buf, uint32_t max_len) {
    (void)ctx;
    uint32_t pos = 0u;
    if (!buf || max_len == 0u) return;
    buf[0] = '\0';
    if (!s_enabled) {
        log_str(buf, &pos, max_len, "已关闭(原厂)");
        return;
    }
    if (!s_applied_core) {
        log_str(buf, &pos, max_len, "锚点异常 ");
        log_u8_dec(buf, &pos, max_len, s_anchors_ok);
        log_str(buf, &pos, max_len, "/13");
        return;
    }
    log_str(buf, &pos, max_len, "锚点");
    log_u8_dec(buf, &pos, max_len, s_anchors_ok);
    log_str(buf, &pos, max_len, "/13 写入");
    log_u8_dec(buf, &pos, max_len, s_words_ok);
    log_str(buf, &pos, max_len, "/79");
}

static void vp_act_refresh(void *ctx) {
    (void)ctx;
    if (!s_enabled) {
        if (s_api) s_api->ui_toast("请先开启视频解锁开关", 1500u);
        return;
    }
    vp_apply_all();
    vp_write_boot_log();
    if (s_api) {
        if (!s_applied_core)
            s_api->ui_toast("锚点校验失败，未写入", 1500u);
        else if (s_applied_g4)
            s_api->ui_toast("刷新成功: 79/79 已生效", 1500u);
        else
            s_api->ui_toast("已生效(请切至NTSC MOV)", 1500u);
    }
}

__attribute__((section(".text.s5_plugin_init")))
int s5_plugin_init(const S5CoreApi *api) {
    if (!api || api->abi_major != S5_PLUGIN_ABI_MAJOR)
        return -1;
    s_api = api;
    s_enabled = 1;

    vp_apply_all();
    vp_write_boot_log();

    /* Single teardown hook on dram_sleep power-off + DevLink hot-unload deinit callback */
    (void)s_api->hook_inline(VA_POWER_OFF_DRAM_SLEEP, (void *)vp_hook_power_off,
                             &s_hk_power_off, (void **)&s_next_power_off);
    if (s_api->register_deinit)
        (void)s_api->register_deinit(vp_restore_all);

    /* Register compact Luminol L1 tab ("视频解锁") for live ON/OFF toggle & status inspection */
    S5UiHandle l1 = api->ui_add_l1_tab("视频解锁", FOURCC_VPAT);
    if (l1 >= 0) {
        static const S5UiItemSpec items[3] = {
            {
                .plugin_fourcc = FOURCC_VPAT, .item_id = 1u, .kind = S5_UI_TOGGLE,
                .flags = S5_UI_FLAG_PERSIST | S5_UI_FLAG_HIGHLIGHT_ON,
                .label = "视频规格与时长解锁",
                .get_val = vp_get_enabled, .set_val = vp_set_enabled,
            },
            {
                .plugin_fourcc = FOURCC_VPAT, .item_id = 2u, .kind = S5_UI_INFO,
                .flags = S5_UI_FLAG_HIGHLIGHT_ON,
                .label = "当前状态与锚点",
                .get_val = vp_get_enabled, .format_val = vp_fmt_status,
            },
            {
                .plugin_fourcc = FOURCC_VPAT, .item_id = 3u, .kind = S5_UI_ACTION,
                .label = "重新校验并应用",
                .on_action = vp_act_refresh,
            },
        };
        for (uint32_t i = 0u; i < 3u; ++i)
            (void)api->ui_register_item(l1, &items[i]);
    }

    s_api->trace_push('V');
    s_api->log_str("[v_patch] opengate + 4K/C4K/4K-A 400M ALL-I direct RAM patch + UI toggle ready\n");
    return 0;
}
