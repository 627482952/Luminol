/* Stage-2 Core Runtime (A:\S5_DEVKIT.BIN @ 0x07100000)
 *
 * Hosts:
 *   1. Clean-slate Tail-Appended Chained Dynamic Hook Engine (s5_hook.c)
 *   2. Dynamic UI Framework (s5_ui_mgr.c + s5_ui_render.c) matching LUMIX_UI_DESIGN_SPEC.md
 *      - Entry: Setup -> Others -> "自定义控制面板" (Online Manual 0x01CA @ 0x0685942A)
 *      - 3-Tier Dynamic Refresh + 4-Way Pure-C Anti-Penetration + TLV Config Persistence
 *   3. Strictly Explicit LIST.TXT Multi-Plugin Relocatable Loader (s5_plugin_mgr.c)
 *   4. Core safety self-tests (16-region firewall & Thumb-2 PC-relative rejector)
 */
#include "s5_sdk.h"
#include "s5_plugin_abi.h"
#include "s5_ui_abi.h"

#define CORE_MAGIC           0x33524F43u /* "COR3" */
#define VA_UNSAFE_PCREL_SITE 0x06832924u /* Real stock cbz r0 -> MUST reject (-5) */
#define VA_CH4_PROTECTED     0x063C8BE2u /* Ch4 early boot -> MUST block (-2) */
#define VA_SAFE_UPDATER_GATE 0x070F8000u /* Safe-To-Flash gate -> MUST block (-2) */

typedef struct {
    uint32_t magic;
    uint32_t init_count;
    int32_t  rc_unsafe_pcrel;   /* MUST be S5_HOOK_ERR_UNSAFE_PROLOGUE (-5) */
    int32_t  rc_ch4_firewall;   /* MUST be S5_HOOK_ERR_PROTECTED (-2) */
    int32_t  rc_gate_firewall;  /* MUST be S5_HOOK_ERR_PROTECTED (-2) */
    int32_t  plugins_loaded;
    uint32_t ui_item_count;
    uint32_t ui_page_count;
    uint32_t ui_hud_count;
} S5CoreState;

S5CoreState g_core_state;

static const S5CoreApi g_core_api = {
    .abi_major            = S5_PLUGIN_ABI_MAJOR,
    .struct_size          = (uint32_t)sizeof(S5CoreApi),
    .hook_bl              = s5_hook_bl,
    .hook_inline          = s5_hook_inline,
    .hook_remove          = s5_hook_remove,
    .hook_active_count    = s5_hook_active_count,
    .dcache_clean         = s5_dcache_clean,
    .dcache_clean_inv     = s5_dcache_clean_inv,
    .icache_sync_smp      = s5_icache_sync_smp,
    .yield_ms             = s5_yield_ms,
    .file_read_all        = s5_file_read_all,
    .file_write_all       = s5_file_write_all,
    .gfx_rect_rgba8       = s5_gfx_rect_rgba8,
    .gfx_fill_rrect       = s5_ui_gfx_fill_rrect,
    .gfx_draw_text        = s5_ui_gfx_draw_text,
    .gfx_measure_text     = s5_ui_gfx_measure_text,
    .fw_egl_query_surface = s5_fw_egl_query_surface,
    .fw_commit_ui         = s5_fw_commit_ui,
    .ui_add_l1_tab        = s5_ui_add_l1_tab,
    .ui_add_l2_tab        = s5_ui_add_l2_tab,
    .ui_create_page       = s5_ui_create_page,
    .ui_register_item     = s5_ui_register_item,
    .ui_unregister_item   = s5_ui_unregister_item,
    .ui_register_hud      = s5_ui_register_hud,
    .ui_set_hud_visible   = s5_ui_set_hud_visible,
    .ui_invalidate        = s5_ui_invalidate,
    .ui_mark_cfg_dirty    = s5_ui_mark_cfg_dirty,
    .ui_toast             = s5_ui_toast,
    .ui_show_dialog       = s5_ui_show_dialog,
    .ui_close_dialog      = s5_ui_close_dialog,
    .ui_is_open           = s5_ui_is_open,
    .ui_open              = s5_ui_open,
    .ui_close             = s5_ui_close,
    .log_str              = s5_log_str,
    .trace_push           = s5_plugin_trace_push,
    .kv_open_self         = s5_kv_open_self,
    .kv_mod_name          = s5_kv_mod_name,
    .kv_get_i32           = s5_kv_get_i32,
    .kv_set_i32           = s5_kv_set_i32,
    .kv_get_u32           = s5_kv_get_u32,
    .kv_set_u32           = s5_kv_set_u32,
    .kv_get_i64           = s5_kv_get_i64,
    .kv_set_i64           = s5_kv_set_i64,
    .kv_get_str           = s5_kv_get_str,
    .kv_set_str           = s5_kv_set_str,
    .kv_get_blob          = s5_kv_get_blob,
    .kv_set_blob          = s5_kv_set_blob,
    .kv_exists            = s5_kv_exists,
    .kv_del               = s5_kv_del,
    .kv_clear_self        = s5_kv_clear_self,
    .kv_flush             = s5_kv_flush,
};

static void dummy_stub(void) {}

int core_shutdown(void) {
    s5_ui_shutdown();
    s5_hook_remove_all();
    return (int)s5_hook_active_count();
}

static void core_append_str(char *buf, uint32_t *pos, uint32_t cap, const char *s) {
    while (*s && *pos + 1u < cap) buf[(*pos)++] = *s++;
    buf[*pos] = '\0';
}

static void core_append_hex8(char *buf, uint32_t *pos, uint32_t cap, uint32_t v) {
    static const char HEX[16] = "0123456789ABCDEF";
    for (int sh = 28; sh >= 0 && *pos + 1u < cap; sh -= 4)
        buf[(*pos)++] = HEX[(v >> sh) & 0xFu];
    buf[*pos] = '\0';
}

static void core_write_diag_log(volatile S5BootstrapEnv *env) {
    char log[192];
    uint32_t pos = 0u;
    core_append_str(log, &pos, sizeof(log), "S5_CORE_V3_UI_OK\n");
    core_append_str(log, &pos, sizeof(log), "drv=");
    log[pos++] = (env->drive_idx == 0u) ? 'A' : 'B';
    core_append_str(log, &pos, sizeof(log), " plg=");
    core_append_hex8(log, &pos, sizeof(log), (uint32_t)g_core_state.plugins_loaded);
    core_append_str(log, &pos, sizeof(log), " hk=");
    core_append_hex8(log, &pos, sizeof(log), s5_hook_active_count());
    core_append_str(log, &pos, sizeof(log), " ui=");
    core_append_hex8(log, &pos, sizeof(log), g_ui_state.item_count);
    core_append_str(log, &pos, sizeof(log), " pb1=");
    core_append_hex8(log, &pos, sizeof(log), *(const volatile uint32_t *)(uintptr_t)0x073636F2u);
    core_append_str(log, &pos, sizeof(log), " om=");
    core_append_hex8(log, &pos, sizeof(log), *(const volatile uint32_t *)(uintptr_t)0x0685942Au);
    core_append_str(log, &pos, sizeof(log), "\n");
    const char *lp = (env->drive_idx == 0u) ? "A:\\S5_DK.LOG" : "B:\\S5_DK.LOG";
    (void)s5_file_write_all(lp, log, pos);
}

__attribute__((section(".text.s5_devkit_main")))
int s5_devkit_main(volatile S5BootstrapEnv *env) {
    if (!env || env->magic != S5_DK_ENV_MAGIC || env->abi_major != S5_DK_ABI_MAJOR)
        return -1;

    s5_hook_init();
    s5_ui_init();
    s5_kv_init(env->drive_idx);
    s5_plugin_mgr_init(&g_core_api);

    g_core_state.magic = CORE_MAGIC;
    g_core_state.init_count++;

    /* Built-in runtime safety self-checks */
    S5HookId tmp_id = S5_HOOK_INVALID_ID;
    void *tmp_next = 0;
    g_core_state.rc_unsafe_pcrel  = s5_hook_inline(VA_UNSAFE_PCREL_SITE, (void *)dummy_stub, &tmp_id, &tmp_next);
    g_core_state.rc_ch4_firewall  = s5_hook_inline(VA_CH4_PROTECTED,     (void *)dummy_stub, &tmp_id, &tmp_next);
    g_core_state.rc_gate_firewall = s5_hook_inline(VA_SAFE_UPDATER_GATE, (void *)dummy_stub, &tmp_id, &tmp_next);

    /* 1. Load ONLY plugins explicitly listed in A:\MODS\LIST.TXT in exact order!
     *    Each plugin's s5_plugin_init(api) registers its hooks AND UI widgets/pages/HUDs. */
    g_core_state.plugins_loaded = s5_plugin_mgr_load_list();

    /* 2. Append built-in system tail items (Overlay Mode, Loaded Plugins, Save & Exit)
     *    and auto-restore saved TLV config (A:\S5_DEVKIT.CFG). */
    s5_ui_finalize_boot();

    /* 3. Install pure-C dynamic UI hooks (Online Manual 0x0685942A, 4-way phys key
     *    anti-penetration, soft key, poll ticker, eglSwapBuffers, & self-healing postboot1). */
    s5_ui_install_hooks();

    g_core_state.ui_item_count = g_ui_state.item_count;
    g_core_state.ui_page_count = g_ui_state.page_count;
    g_core_state.ui_hud_count  = g_ui_state.hud_count;

    s5_log_str("[core_v3+ui] ready\n");
    core_write_diag_log(env);
    return 0;
}
