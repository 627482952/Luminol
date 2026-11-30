/* Safe SD Card Format (DCIM-Only) Plugin: safefmt.s5p (strict FAT32 8.3)
 *
 * Intercepts stock Card Format worker callsite 0x063EAE94 (BL 0x063EACFA) via
 * Luminol's Chained Dynamic Hook Engine (ZERO NAND reflash, ZERO static patching).
 *
 * When enabled (default ON):
 *   - Respects hardware SD write-protect switch (0x064272F0) and falls back
 *     to stock full format on unmounted / unformatted / raw / corrupt cards.
 *   - On healthy mounted SD cards (Slot 1 A: or Slot 2 B:):
 *       * Deletes \DCIM via stock FS_RMTREE (0x065D3DCA)
 *       * Recreates empty \DCIM via stock FS_MKDIR (0x065D3B3E)
 *       * Best-effort removes stale \PRIVATE\PANA_GRP\PAVC\LUMIX\CACHE.DAT
 *       * Preserves S5_DK.BIN, MODS\, LUT\, DNG\, S5_UD_A/B.BIN, and all root files!
 *       * Completes stock unmount -> remount -> notify -> progress=100 -> cb -> ring_done.
 *   - Toggling OFF (or hot-unloading) restores 100% stock full Card Format immediately.
 *
 * ZERO FPU/VFP, ZERO libc/heap, strict FAT32 8.3 paths only, tiny stack.
 */
#include <stddef.h>
#include "s5_plugin_abi.h"
#include "common/s5_common.h"

#define FOURCC_SFMT          0x544D4653u /* "SFMT" */

#define VA_FMT_WORKER_BL     0x063EAE94u /* BL 0x063EACFA inside async format task 0x063EAF46 */

/* Verified MC801 V2.90 03_program.bin filesystem & format tail helpers */
#define SF_FN_CHECK_DRIVE    0x0668794Bu
#define SF_FN_WP_CHECK       0x064272F1u
#define SF_FN_FS_PARSE_PATH  0x06426DA7u
#define SF_FN_FS_RMTREE      0x065D3DCBu
#define SF_FN_FS_MKDIR       0x065D3B3Fu
#define SF_FN_FS_UNLINK      0x065D3985u
#define SF_FN_FS_UNMOUNT     0x06426F81u
#define SF_FN_FS_REMOUNT     0x063E374Bu
#define SF_FN_FS_NOTIFY      0x063EA1EBu
#define SF_FN_FMT_RING_DONE  0x063EA801u

#define SF_ERR_DIR_NOT_FOUND 0xA404u
#define SF_ERR_NOT_FOUND     0xA405u
#define SF_ERR_EXIST         0xA406u
#define SF_ERR_CANCELED      0xC102u

typedef struct {
    uint32_t field0;
    uint32_t ring_arg;
    uint32_t slot;        /* 0=Slot 1 (A:), 1=Slot 2 (B:), 2=internal */
    void   (*cb)(void *);
    uint8_t  mode_flags;
    uint8_t  has_prog_cb;
} S5FormatJob;

typedef struct {
    uint16_t status;
    uint16_t progress;
    uint32_t pad[4];
} S5FormatRes;

typedef void     (*orig_card_format_fn)(void *job, void *res);
typedef uint32_t (*sf_check_drive_fn)(uint32_t drv_ctx, uint32_t mode);
typedef uint32_t (*sf_wp_check_fn)(int32_t slot);
typedef uint32_t (*sf_parse_path_fn)(const char *path, uint32_t *out_drv, const char **out_rel, uint16_t *out_flag);
typedef uint32_t (*sf_rmtree_fn)(uint32_t drv, const char *rel_path, uint32_t continue_err,
                                 uint64_t *out_bytes, void *filter_cb, void *cancel_cb, uint32_t flags);
typedef uint32_t (*sf_mkdir_fn)(uint32_t drv, const char *rel_path, uint32_t flags);
typedef uint32_t (*sf_unlink_fn)(uint32_t drv, const char *rel_path, uint32_t force_ro,
                                 uint32_t mode_flag, uint32_t flags);
typedef void     (*sf_unmount_fn)(uint32_t slot);
typedef uint32_t (*sf_remount_fn)(uint32_t drv_ctx, uint32_t slot);
typedef void     (*sf_notify_fn)(uint32_t slot);
typedef void     (*sf_ring_done_fn)(uint32_t ring_arg);

static const S5CoreApi    *s_api        = 0;
static S5HookId            s_hk_fmt     = S5_HOOK_INVALID_ID;
static orig_card_format_fn s_next_fmt   = 0;
static int32_t             s_enabled    = 1;
static uint8_t             s_hooked     = 0u;
static uint8_t             s_deinited   = 0u;

/* Last execution telemetry (0=none, 1=DCIM-only, 2=stock-fallback, 3=WP-passthrough, 4=off-passthrough) */
static uint8_t             s_last_mode  = 0u;
static uint8_t             s_last_slot  = 0u;
static uint16_t            s_last_rc    = 0u;
static uint32_t            s_last_kib   = 0u;
static uint32_t            s_run_count  = 0u;

static void sf_hook_card_format(void *job_raw, void *res_raw) {
    if (!job_raw || !res_raw) {
        if (s_next_fmt) s_next_fmt(job_raw, res_raw);
        return;
    }

    const S5FormatJob *job = (const S5FormatJob *)job_raw;
    S5FormatRes       *res = (S5FormatRes *)res_raw;
    uint32_t slot = job->slot & 0xFFFFu;

    /* 1. Disabled or non-SD slot -> delegate to stock full format */
    if (s_deinited || !s_enabled || slot > 1u) {
        s_last_mode = 4u;
        s_last_slot = (uint8_t)(slot & 0xFFu);
        s_last_rc   = 0u;
        s_run_count++;
        if (s_next_fmt) s_next_fmt(job_raw, res_raw);
        return;
    }

    /* 2. Respect hardware SD write-protect switch identically to stock 0x063EACFA */
    sf_wp_check_fn p_wp = (sf_wp_check_fn)(uintptr_t)SF_FN_WP_CHECK;
    if (p_wp((int32_t)slot) == 1u) {
        s_last_mode = 3u;
        s_last_slot = (uint8_t)slot;
        s_last_rc   = 0xA601u;
        s_run_count++;
        if (s_next_fmt) s_next_fmt(job_raw, res_raw);
        return;
    }

    /* 3. Verify mounted healthy FS; fall back to stock format on raw/unformatted/corrupt cards */
    uint32_t drive_ctx = 0x8C2C41C0u + slot * 0x00120F10u + 0x00098ED8u;
    sf_check_drive_fn p_chk = (sf_check_drive_fn)(uintptr_t)SF_FN_CHECK_DRIVE;
    uint32_t chk_rc = p_chk(drive_ctx, 1u);
    if (chk_rc != 0u) {
        s_last_mode = 2u;
        s_last_slot = (uint8_t)slot;
        s_last_rc   = (uint16_t)(chk_rc & 0xFFFFu);
        s_run_count++;
        if (s_next_fmt) s_next_fmt(job_raw, res_raw);
        return;
    }

    static const char *const DCIM_FULL[2] = { "A:\\DCIM", "B:\\DCIM" };
    sf_parse_path_fn p_parse = (sf_parse_path_fn)(uintptr_t)SF_FN_FS_PARSE_PATH;
    uint32_t drv = 0u;
    const char *rel = 0;
    uint16_t flag = 0u;
    uint32_t parse_rc = p_parse(DCIM_FULL[slot], &drv, &rel, &flag);
    if (parse_rc != 0u || drv == 0u) {
        s_last_mode = 2u;
        s_last_slot = (uint8_t)slot;
        s_last_rc   = (uint16_t)(parse_rc & 0xFFFFu);
        s_run_count++;
        if (s_next_fmt) s_next_fmt(job_raw, res_raw);
        return;
    }

    /* 4. DCIM-only Safe Format: preserve S5_DK.BIN, MODS\, LUT\, DNG\, S5_UD_A/B.BIN! */
    uint32_t status = 0u;
    uint64_t deleted_bytes = 0u;

    sf_rmtree_fn p_rmtree = (sf_rmtree_fn)(uintptr_t)SF_FN_FS_RMTREE;
    uint32_t rm_rc = p_rmtree(drv, "\\DCIM", 1u, &deleted_bytes, 0, 0, 0u);
    if (rm_rc != 0u && rm_rc != SF_ERR_DIR_NOT_FOUND && rm_rc != SF_ERR_NOT_FOUND)
        status = rm_rc;

    if (status == 0u) {
        sf_mkdir_fn p_mkdir = (sf_mkdir_fn)(uintptr_t)SF_FN_FS_MKDIR;
        uint32_t mk_rc = p_mkdir(drv, "\\DCIM", 0u);
        if (mk_rc != 0u && mk_rc != SF_ERR_EXIST)
            status = mk_rc;
    }

    if (status == 0u) {
        /* Best-effort unlink stale Playback thumbnail cache */
        sf_unlink_fn p_unlink = (sf_unlink_fn)(uintptr_t)SF_FN_FS_UNLINK;
        (void)p_unlink(drv, "\\PRIVATE\\PANA_GRP\\PAVC\\LUMIX\\CACHE.DAT", 1u, 1u, 0u);
    }

    /* 5. Exact stock 0x063EACFA completion tail */
    res->status = (uint16_t)status;

    sf_unmount_fn p_unmount = (sf_unmount_fn)(uintptr_t)SF_FN_FS_UNMOUNT;
    p_unmount(slot);

    sf_remount_fn p_remount = (sf_remount_fn)(uintptr_t)SF_FN_FS_REMOUNT;
    uint32_t mrc = p_remount(drive_ctx, slot);
    if (mrc != 0u) {
        res->status = (uint16_t)mrc;
    } else {
        sf_notify_fn p_notify = (sf_notify_fn)(uintptr_t)SF_FN_FS_NOTIFY;
        p_notify(slot);
    }

    res->progress = 100u;

    s_last_mode = 1u;
    s_last_slot = (uint8_t)slot;
    s_last_rc   = res->status;
    s_last_kib  = (uint32_t)(deleted_bytes >> 10);
    s_run_count++;

    if (status != SF_ERR_CANCELED && job->cb)
        job->cb(res_raw);

    sf_ring_done_fn p_done = (sf_ring_done_fn)(uintptr_t)SF_FN_FMT_RING_DONE;
    p_done(job->ring_arg);
}

static void sf_on_deinit(void) {
    s_deinited = 1u;
    s5_dmb_sy();
    if (s_api && s_hk_fmt != S5_HOOK_INVALID_ID) {
        (void)s_api->hook_remove(s_hk_fmt);
        s_hk_fmt   = S5_HOOK_INVALID_ID;
        s_next_fmt = 0;
        s_hooked   = 0u;
    }
}

static int32_t sf_get_en(void *ctx) {
    return *(int32_t *)ctx;
}

static void sf_set_en(void *ctx, int32_t v) {
    *(int32_t *)ctx = v ? 1 : 0;
    if (s_api && s_api->ui_is_open && s_api->ui_is_open()) {
        s_api->ui_toast(v ? "安全格式化已开启(仅清DCIM)" : "已关闭(将执行原厂全卡格式化!)", 1600u);
        s_api->ui_invalidate();
    }
}

static void sf_fmt_scope(void *ctx, char *buf, uint32_t cap) {
    (void)ctx;
    uint32_t pos = 0u;
    if (!buf || cap < 8u) return;
    buf[0] = '\0';
    s5_str_append(buf, &pos, cap, s_enabled ? "保留插件/LUT/配置/DNG" : "原厂全盘清空(危险)");
}

static void sf_fmt_last(void *ctx, char *buf, uint32_t cap) {
    (void)ctx;
    uint32_t pos = 0u;
    if (!buf || cap < 8u) return;
    buf[0] = '\0';
    if (!s_hooked) {
        s5_str_append(buf, &pos, cap, "Hook未挂接");
        return;
    }
    if (s_run_count == 0u) {
        s5_str_append(buf, &pos, cap, "就绪 (待机)");
        return;
    }
    s5_str_append(buf, &pos, cap, (s_last_slot == 0u) ? "卡A " : "卡B ");
    if (s_last_mode == 1u) {
        if (s_last_rc == 0u) {
            s5_str_append(buf, &pos, cap, "安全清空 ");
            s5_str_append_u32(buf, &pos, cap, s_last_kib / 1024u);
            s5_str_append(buf, &pos, cap, "MB");
        } else {
            s5_str_append(buf, &pos, cap, "异常 0x");
            s5_str_append_hex16(buf, &pos, cap, s_last_rc);
        }
    } else if (s_last_mode == 2u) {
        s5_str_append(buf, &pos, cap, "回退原厂格式化");
    } else if (s_last_mode == 3u) {
        s5_str_append(buf, &pos, cap, "写保护锁定");
    } else {
        s5_str_append(buf, &pos, cap, "原厂透传");
    }
}

__attribute__((section(".text.s5_plugin_init")))
int s5_plugin_init(const S5CoreApi *api) {
    if (!api || api->abi_major != S5_PLUGIN_ABI_MAJOR)
        return -1;
    s_api       = api;
    s_enabled   = 1;
    s_hooked    = 0u;
    s_deinited  = 0u;
    s_last_mode = 0u;
    s_last_slot = 0u;
    s_last_rc   = 0u;
    s_last_kib  = 0u;
    s_run_count = 0u;
    s_hk_fmt    = S5_HOOK_INVALID_ID;
    s_next_fmt  = 0;

    if (api->struct_size >= (uint32_t)(offsetof(S5CoreApi, register_deinit) + sizeof(api->register_deinit)) &&
        api->register_deinit) {
        (void)api->register_deinit(sf_on_deinit);
    }

    if (api->hook_bl(VA_FMT_WORKER_BL, (void *)sf_hook_card_format, &s_hk_fmt, (void **)&s_next_fmt) == S5_HOOK_OK)
        s_hooked = 1u;

    S5UiHandle l1 = api->ui_add_l1_tab("安全格式化", FOURCC_SFMT);
    if (l1 < 0) return -10;

    static const S5UiItemSpec items[3] = {
        {
            .plugin_fourcc = FOURCC_SFMT, .item_id = 1u, .kind = S5_UI_TOGGLE,
            .flags = S5_UI_FLAG_PERSIST | S5_UI_FLAG_HIGHLIGHT_ON,
            .label = "拦截格式化 (仅清DCIM)",
            .ctx = &s_enabled, .get_val = sf_get_en, .set_val = sf_set_en,
        },
        {
            .plugin_fourcc = FOURCC_SFMT, .item_id = 2u, .kind = S5_UI_INFO,
            .flags = S5_UI_FLAG_HIGHLIGHT_ON,
            .label = "保护范围",
            .format_val = sf_fmt_scope,
        },
        {
            .plugin_fourcc = FOURCC_SFMT, .item_id = 3u, .kind = S5_UI_INFO,
            .flags = S5_UI_FLAG_HIGHLIGHT_ON | S5_UI_FLAG_LIVE,
            .refresh_ms = 500u,
            .label = "上次执行状态",
            .format_val = sf_fmt_last,
        },
    };
    for (uint32_t i = 0u; i < 3u; ++i) {
        if (api->ui_register_item(l1, &items[i]) < 0)
            return -11;
    }

    api->trace_push('F');
    api->log_str("[safefmt] DCIM-only safe format plugin ready (0x063EAE94)\n");
    return 0;
}
