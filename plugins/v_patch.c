/* Headless OpenGate Runtime RAM Patch Plugin: v_patch.s5p (strict FAT32 8.3)
 *
 * Implements the exact Lumix Tool OpenGate method (rileydeacon/s5-unlocker,
 * MC801 firmware 2.9) directly inside the camera via volatile pointer writes:
 *
 *   - 0 UI panels, 0 HUDs, 0 video function hooks (only 1 dram_sleep teardown hook).
 *   - Verifies the 13 MC801 V2.9 firmware signature anchors (11 core 03_program
 *     anchors + 2 runtime .data/UI anchors) before writing any memory.
 *   - Directly writes the exact 19 volatile RAM halfwords (in-place pointer writes
 *     in Low-VA cached space + D-Cache clean/invalidate + SMP I-Cache sync so both
 *     Low-VA 0x06/0x07/0x08 and High-VA 0x86/0x87/0x88 mirrors stay 100% coherent):
 *       1) NTSC validator whitelist tail    (0x06F15E90..0x06F15E96, 4 halfwords)
 *       2) Master ROM-in-RAM MOV template   (0x07089614..0x0708962C, 4 halfwords)
 *       3) Active NTSC MOV source template  (0x08A68C5C..0x08A68C74, 4 halfwords)
 *       4) Live UI menu table               (0x08A6845C..0x08A68474, 6 halfwords)
 *       5) Unlimited recording time limit   (0x068261B6,             1 halfword)
 *   - Unlocks 6K 3:2 Open Gate (5952x3968 23.98p, QID 0x00ED/0x80ED),
 *     5.9K 16:9 (5888x3312 23.98p, QID 0x00F1/0x80F1), and unlimited recording.
 *   - Cleanly restores every patched halfword back to stock on dram_sleep power-off
 *     (0x0644F9BE) so warm-reboot SD/LIST.TXT changes stay completely consistent.
 *   - Writes one-shot diagnostic readback log A:\VPAT.LOG (fallback B:\VPAT.LOG).
 */
#include "s5_plugin_abi.h"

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

/* Group 1: NTSC validator whitelist (0x06F15E30 tail, 4 halfwords) */
static const VpPatch k_g1_wl[] = {
    { 0x06F15E90u, 0x00F1u, 0x00D1u },
    { 0x06F15E92u, 0x80F1u, 0x80D1u },
    { 0x06F15E94u, 0x00EDu, 0x00D2u },
    { 0x06F15E96u, 0x80EDu, 0x80D2u },
};

/* Group 2: Master ROM-in-RAM MOV template (0x07089524 tail, 4 halfwords) */
static const VpPatch k_g2_rom_tpl[] = {
    { 0x07089614u, 0x00F1u, 0x00D1u },
    { 0x0708961Cu, 0x80F1u, 0x80D1u },
    { 0x07089624u, 0x00EDu, 0x00D2u },
    { 0x0708962Cu, 0x80EDu, 0x80D2u },
};

/* Group 3: Active NTSC MOV source template (0x08A68B6C tail, 4 halfwords) */
static const VpPatch k_g3_ram_tpl[] = {
    { 0x08A68C5Cu, 0x00F1u, 0x00D1u },
    { 0x08A68C64u, 0x80F1u, 0x80D1u },
    { 0x08A68C6Cu, 0x00EDu, 0x00D2u },
    { 0x08A68C74u, 0x80EDu, 0x80D2u },
};

/* Group 4: Live UI menu table (0x08A6836C tail, 6 halfwords, visibility=0x0104) */
static const VpPatch k_g4_live_ui[] = {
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

static const S5CoreApi *s_api = 0;
static S5HookId         s_hk_power_off = S5_HOOK_INVALID_ID;
static void           (*s_next_power_off)(void) = 0;

static uint8_t s_anchors_ok   = 0u;
static uint8_t s_words_ok     = 0u;
static uint8_t s_applied_core = 0u; /* Groups 1, 2, 5 */
static uint8_t s_applied_g3   = 0u; /* Group 3 (active NTSC MOV source template) */
static uint8_t s_applied_g4   = 0u; /* Group 4 (live UI menu table) */

static inline void dmb_sy(void) {
    __asm__ volatile("dmb sy" ::: "memory");
}

static inline uint16_t read_u16(uint32_t va) {
    return *(const volatile uint16_t *)(uintptr_t)va;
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

static uint8_t apply_group(const VpPatch *tbl, uint32_t count, int enable, int is_code) {
    uint8_t ok = 0u;
    for (uint32_t i = 0u; i < count; ++i) {
        uint16_t target = enable ? tbl[i].unlock_val : tbl[i].stock_val;
        if (write_u16_verified(tbl[i].addr, target, is_code))
            ok++;
    }
    return ok;
}

static void vp_apply_all(void) {
    uint32_t core_count = (uint32_t)(sizeof(k_core_anchors) / sizeof(k_core_anchors[0]));
    uint8_t core_ok = 0u;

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

    /* Refuse all writes unless all 11 core MC801 V2.9 03_program anchors match */
    if (core_ok != core_count)
        return;

    s_words_ok = (uint8_t)(s_words_ok + apply_group(k_g1_wl,        4u, 1, 0));
    s_words_ok = (uint8_t)(s_words_ok + apply_group(k_g2_rom_tpl,   4u, 1, 0));
    s_words_ok = (uint8_t)(s_words_ok + apply_group(k_g5_rec_limit, 1u, 1, 1));
    s_applied_core = 1u;

    /* Group 3: active NTSC MOV source template (0x08A68B6C) */
    if (g3_anchor) {
        s_words_ok = (uint8_t)(s_words_ok + apply_group(k_g3_ram_tpl, 4u, 1, 0));
        s_applied_g3 = 1u;
    }

    /* Group 4: live UI menu table (0x08A6836C), only when currently holding NTSC MOV */
    if (g4_anchor) {
        s_words_ok = (uint8_t)(s_words_ok + apply_group(k_g4_live_ui, 6u, 1, 0));
        s_applied_g4 = 1u;
    }
}

static void vp_restore_all(void) {
    /* Re-verify live UI menu anchor before restoring Group 4 in case user switched to MP4/PAL */
    if (s_applied_g4) {
        if (read_u16(VA_ANCHOR_G4_LIVE_MENU) == 0x00CEu)
            (void)apply_group(k_g4_live_ui, 6u, 0, 0);
        s_applied_g4 = 0u;
    }
    if (s_applied_g3) {
        if (read_u16(VA_ANCHOR_G3_ACTIVE_TPL) == 0x00CEu)
            (void)apply_group(k_g3_ram_tpl, 4u, 0, 0);
        s_applied_g3 = 0u;
    }
    if (s_applied_core) {
        (void)apply_group(k_g2_rom_tpl,   4u, 0, 0);
        (void)apply_group(k_g1_wl,        4u, 0, 0);
        (void)apply_group(k_g5_rec_limit, 1u, 0, 1);
        s_applied_core = 0u;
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
    static char s_log[160];
    uint32_t pos = 0u;

    log_str(s_log, &pos, sizeof(s_log), "VPAT_OG anc=");
    log_u8_dec(s_log, &pos, sizeof(s_log), s_anchors_ok);
    log_str(s_log, &pos, sizeof(s_log), "/13 wr=");
    log_u8_dec(s_log, &pos, sizeof(s_log), s_words_ok);
    log_str(s_log, &pos, sizeof(s_log), "/19 g=");
    log_u8_dec(s_log, &pos, sizeof(s_log), s_applied_core);
    log_u8_dec(s_log, &pos, sizeof(s_log), s_applied_core);
    log_u8_dec(s_log, &pos, sizeof(s_log), s_applied_g3);
    log_u8_dec(s_log, &pos, sizeof(s_log), s_applied_g4);
    log_u8_dec(s_log, &pos, sizeof(s_log), s_applied_core);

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

__attribute__((section(".text.s5_plugin_init")))
int s5_plugin_init(const S5CoreApi *api) {
    if (!api || api->abi_major != S5_PLUGIN_ABI_MAJOR)
        return -1;
    s_api = api;

    vp_apply_all();
    vp_write_boot_log();

    /* Single teardown hook on dram_sleep power-off (0 video function hooks!) */
    (void)s_api->hook_inline(VA_POWER_OFF_DRAM_SLEEP, (void *)vp_hook_power_off,
                             &s_hk_power_off, (void **)&s_next_power_off);

    s_api->trace_push('V');
    s_api->log_str("[v_patch] opengate 19-hw direct RAM patch ready (0 video hooks, 0 UI)\n");
    return 0;
}
