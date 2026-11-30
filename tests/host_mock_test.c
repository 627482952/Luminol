/* Tier 1 Host-Native Unit Tests:
 *   1. Tail-Appended Chained Dynamic Hook Engine (Thumb16/32 Classifier, Chaining, Conflict, Firewall)
 *   2. Dynamic UI Framework (Registration, LIST.TXT order, Rollback, 3-level Nav, Pagination,
 *      L1/L2/L3 Dynamic Refresh + Dirty-Diff Suppression, TLV Config Save/Load & CRC Reject)
 */
#define S5_HOST_TEST 1
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "s5_sdk.h"
#include "s5_plugin_abi.h"
#include "s5_ui_abi.h"

extern int s5_hook_test_thumb16_safe(uint16_t hw);
extern int s5_hook_test_thumb32_safe(uint16_t hw1, uint16_t hw2);

/* Mock Firmware Globals */
volatile uint8_t  s5_var_photo_style_mock = 0x0Bu;
volatile uint8_t  s5_var_lut_slot_mock = 0u;
volatile uint8_t  s5_var_va_lcd_en_mock = 0u;
volatile uint8_t  s5_var_va_hdmi_en_mock = 0u;
volatile uint32_t s5_var_lut_slot_ptrs_mock[8] = { 0 };
volatile uint16_t s5_var_drive_dial_adc_mock = 670u;
volatile uint32_t s5_var_focus_beep_len_mock = 4096u;
S5PluginLedger    g_plugin_ledger;

#define VSD_MAX_FILES 8u
#define VSD_FILE_CAP  32768u

typedef struct {
    int      used;
    char     path[64];
    uint8_t  data[VSD_FILE_CAP];
    uint32_t len;
} VsdFile;

static VsdFile  v_files[VSD_MAX_FILES];
static int      v_open_slot = -1;
static uint32_t v_open_pos  = 0u;
static int      v_sd_present = 1;
static uint32_t v_commit_calls = 0u;

static void vsd_reset(void) {
    memset(v_files, 0, sizeof(v_files));
    v_open_slot = -1;
    v_open_pos = 0u;
    v_sd_present = 1;
}

static int vsd_find(const char *path) {
    for (uint32_t i = 0u; i < VSD_MAX_FILES; ++i) {
        if (v_files[i].used && strcmp(v_files[i].path, path) == 0)
            return (int)i;
    }
    return -1;
}

static int vsd_find_or_alloc(const char *path) {
    int idx = vsd_find(path);
    if (idx >= 0) return idx;
    for (uint32_t i = 0u; i < VSD_MAX_FILES; ++i) {
        if (!v_files[i].used) {
            v_files[i].used = 1;
            strncpy(v_files[i].path, path, sizeof(v_files[i].path) - 1u);
            v_files[i].path[sizeof(v_files[i].path) - 1u] = '\0';
            v_files[i].len = 0u;
            return (int)i;
        }
    }
    return -1;
}

uint32_t s5_fw_fs_parse_path(const char *p, uint32_t *d, const char **r, uint16_t *f) { *d = 1u; *r = p; *f = 0u; return 0u; }
uint32_t s5_fw_fs_open(uint32_t d, uint32_t *fd, const char *r, uint32_t m) {
    (void)d; assert(m != 0x0401u);
    if (!v_sd_present) return 0xA406u;
    int idx = vsd_find(r);
    if (m == S5_FS_MODE_READ) {
        if (idx < 0) return 0xA406u;
    } else if (m == S5_FS_MODE_CREATE) {
        if (idx >= 0) return 0xA405u;
        idx = vsd_find_or_alloc(r);
        assert(idx >= 0);
        v_files[idx].len = 0u;
    } else if (m == S5_FS_MODE_TRUNC) {
        idx = vsd_find_or_alloc(r);
        assert(idx >= 0);
        v_files[idx].len = 0u;
    } else {
        return 0xA403u;
    }
    v_open_slot = idx;
    v_open_pos = 0u;
    *fd = (uint32_t)(idx + 1);
    return 0u;
}
uint32_t s5_fw_fs_write(uint32_t fd, const void *b, uint32_t fl, uint32_t l, uint32_t z, uint32_t *st) {
    (void)fl; (void)z; assert(((uintptr_t)b & 31u) == 0u);
    int idx = (int)fd - 1;
    assert(idx >= 0 && idx < (int)VSD_MAX_FILES && v_files[idx].used);
    assert(v_files[idx].len + l <= VSD_FILE_CAP);
    memcpy(v_files[idx].data + v_files[idx].len, b, l);
    v_files[idx].len += l;
    st[0] = 0u; st[1] = l;
    return 0u;
}
uint32_t s5_fw_fs_read(uint32_t fd, void *b, uint32_t fl, uint32_t l, uint32_t z, uint32_t *st) {
    (void)fl; (void)z; assert(((uintptr_t)b & 31u) == 0u);
    int idx = (int)fd - 1;
    assert(idx >= 0 && idx < (int)VSD_MAX_FILES && v_files[idx].used);
    uint32_t rem = (v_open_pos < v_files[idx].len) ? (v_files[idx].len - v_open_pos) : 0u;
    uint32_t n = (l < rem) ? l : rem;
    if (n > 0u) memcpy(b, v_files[idx].data + v_open_pos, n);
    v_open_pos += n;
    st[0] = 0u; st[1] = n;
    return 0u;
}
uint32_t s5_fw_fs_close(uint32_t fd, uint32_t fl) { (void)fd; (void)fl; v_open_slot = -1; return 0u; }
uint32_t s5_fw_egl_query_surface(uint32_t d, uint32_t s, uint32_t a, int32_t *v) { (void)d; (void)s; *v = (a == 0x3057u) ? 960 : 640; return 1u; }
void     s5_fw_vg_seti(uint32_t p, int32_t v) { (void)p; (void)v; }
int32_t  s5_fw_vg_geti(uint32_t p) { (void)p; return 1; }
void     s5_fw_vg_setfv(uint32_t p, int32_t c, const uint32_t *v) { (void)p; (void)c; (void)v; }
void     s5_fw_vg_clear(int32_t x, int32_t y, int32_t w, int32_t h) { (void)x; (void)y; (void)w; (void)h; }
void     s5_fw_commit_ui(void) { v_commit_calls++; }
void     s5_fw_key_dispatch(uint32_t *ev) { (void)ev; }
int      s5_fw_phys_key_gate(void) { return 0; }
int      s5_fw_lv_style_gate(uint32_t s) { return s == 0x0Bu; }
int32_t  s5_fw_rtos_dly_tsk(uint32_t ms) { (void)ms; return 0; }
void     s5_fw_sha256(const void *d, uint32_t l, uint8_t *o) { (void)d; (void)l; memset(o, 0, 32); }
void     s5_fw_hw_reboot(void) {}
static uint32_t v_icc_kicks = 0u;
static uint32_t v_icc_last_op = 0u;
int32_t  s5_fw_icc_write(uint16_t ch, const void *buf, uint32_t len, int32_t timeout) {
    (void)timeout;
    assert(ch == S5_NET_ICC_CH_LINUX);
    if (len >= sizeof(S5NetIccDoorbell)) {
        S5NetIccDoorbell db;
        memcpy(&db, buf, sizeof(db));
        v_icc_last_op = db.op;
    }
    v_icc_kicks++;
    return (int32_t)len;
}
int32_t  s5_fw_icc_reg_cb(uint16_t ch, void *cb) { (void)ch; (void)cb; return 0; }
void     s5_ui_render_overlay(uint32_t dpy, uint32_t surf) { (void)dpy; (void)surf; }

/* Real C function chain simulation for LIST.TXT tail-appended order */
typedef int (*chain_fn)(int v);
static char     g_trace[32];
static uint32_t g_trace_len = 0u;
static chain_fn s_next_a = 0, s_next_b = 0, s_next_c = 0;

static void trace_reset(void) { g_trace_len = 0u; g_trace[0] = '\0'; }
static void trace_add(char c) { g_trace[g_trace_len++] = c; g_trace[g_trace_len] = '\0'; }

static int fn_stock(int v) { trace_add('*'); return v + 100; }
static int fn_a(int v)     { trace_add('A'); return s_next_a(v + 1); }
static int fn_b(int v)     { trace_add('B'); return s_next_b(v + 2); }
static int fn_c(int v)     { trace_add('C'); return s_next_c(v + 4); }

/* UI Test Fixtures */
static int32_t m_toggle = 0;
static int32_t m_enum   = 0;
static int32_t m_int    = 20;
static int32_t m_live   = 42;
static int     m_vis    = 1;
static int     m_act    = 0;
static const char *const M_ENUM_LBLS[3] = { "OFF", "LUT1", "LUT2" };

static int32_t t_get_i32(void *ctx) { return *(int32_t *)ctx; }
static void    t_set_i32(void *ctx, int32_t v) { *(int32_t *)ctx = v; }
static int     t_is_vis(void *ctx) { return *(int *)ctx; }
static void    t_action(void *ctx) { (*(int *)ctx)++; }

static int32_t m_dlg_res = -99;
static void    t_dlg_cb(void *ctx, int32_t btn) { (void)ctx; m_dlg_res = btn; }

static void test_hook_engine(void) {
    assert(s5_hook_test_thumb16_safe(0xB510u) == 1);
    assert(s5_hook_test_thumb16_safe(0x4601u) == 1);
    assert(s5_hook_test_thumb16_safe(0x2000u) == 1);
    assert(s5_hook_test_thumb16_safe(0xB094u) == 1);
    assert(s5_hook_test_thumb16_safe(0xBF00u) == 1);
    assert(s5_hook_test_thumb16_safe(0x4955u) == 0);
    assert(s5_hook_test_thumb16_safe(0xA004u) == 0);
    assert(s5_hook_test_thumb16_safe(0xB1A0u) == 0);
    assert(s5_hook_test_thumb16_safe(0xD001u) == 0);
    assert(s5_hook_test_thumb16_safe(0xE002u) == 0);
    assert(s5_hook_test_thumb16_safe(0x4770u) == 0);
    assert(s5_hook_test_thumb16_safe(0xBF08u) == 0);
    assert(s5_hook_test_thumb16_safe(0xBD10u) == 0);

    assert(s5_hook_test_thumb32_safe(0xE92Du, 0x41F0u) == 1);
    assert(s5_hook_test_thumb32_safe(0xF000u, 0xF800u) == 0);
    assert(s5_hook_test_thumb32_safe(0xF000u, 0x9000u) == 0);
    assert(s5_hook_test_thumb32_safe(0xF8DFu, 0x1010u) == 0);
    assert(s5_hook_test_thumb32_safe(0xE8DFu, 0xF000u) == 0);
    assert(s5_hook_test_thumb32_safe(0xE8BDu, 0x81F0u) == 0);

    s5_hook_init();
    S5HookId id_a = -1, id_b = -1, id_c = -1, id_bad = -1;
    void *dummy_slot = 0;
    assert(s5_hook_inline(0x063C8BE2u, (void *)fn_a, &id_bad, &dummy_slot) == S5_HOOK_ERR_PROTECTED);
    assert(s5_hook_inline(0x070F8000u, (void *)fn_a, &id_bad, &dummy_slot) == S5_HOOK_ERR_PROTECTED);
    assert(s5_hook_inline(0x070FA000u, (void *)fn_a, &id_bad, &dummy_slot) == S5_HOOK_ERR_PROTECTED);

    s_next_a = fn_stock;
    assert(s5_hook_inline(0x064C3CDAu, (void *)fn_a, &id_a, (void **)&s_next_a) == S5_HOOK_OK);
    assert(s5_hook_inline(0x064C3CDAu, (void *)fn_b, &id_b, (void **)&s_next_b) == S5_HOOK_OK);
    assert(s5_hook_inline(0x064C3CDAu, (void *)fn_c, &id_c, (void **)&s_next_c) == S5_HOOK_OK);
    assert(s5_hook_site_count() == 1u && s5_hook_active_count() == 3u);
    assert(s5_hook_bl(0x064C3CDAu, (void *)fn_a, &id_bad, &dummy_slot) == S5_HOOK_ERR_CONFLICT);
    assert(s5_hook_inline(0x064C3CDCu, (void *)fn_a, &id_bad, &dummy_slot) == S5_HOOK_ERR_CONFLICT);

    trace_reset(); assert(fn_a(0) == 107); assert(strcmp(g_trace, "ABC*") == 0);
    assert(s5_hook_remove(id_b) == S5_HOOK_OK);
    trace_reset(); assert(fn_a(0) == 105); assert(strcmp(g_trace, "AC*") == 0);
    assert(s5_hook_remove(id_a) == S5_HOOK_OK);
    trace_reset(); assert(fn_c(0) == 104); assert(strcmp(g_trace, "C*") == 0);
    assert(s5_hook_remove(id_c) == S5_HOOK_OK);
    assert(s5_hook_site_count() == 0u && s5_hook_active_count() == 0u);
}

static void test_ui_framework(void) {
    vsd_reset();
    v_commit_calls = 0u;
    memset(&g_plugin_ledger, 0, sizeof(g_plugin_ledger));
    g_plugin_ledger.list_found   = 1u;
    g_plugin_ledger.listed_count = 2u;
    g_plugin_ledger.loaded_count = 2u;
    strcpy(g_plugin_ledger.records[0].name, "lut17.s5p");
    g_plugin_ledger.records[0].status       = S5_PLG_OK;
    g_plugin_ledger.records[0].payload_size = 1276u;
    g_plugin_ledger.records[0].bss_size     = 96u;
    g_plugin_ledger.records[0].load_base    = 0x07208000u;
    strcpy(g_plugin_ledger.records[1].name, "v_patch.s5p");
    g_plugin_ledger.records[1].status       = S5_PLG_OK;
    g_plugin_ledger.records[1].payload_size = 1192u;
    g_plugin_ledger.records[1].bss_size     = 28u;
    g_plugin_ledger.records[1].load_base    = 0x07208600u;

    s5_kv_init(0u);
    s5_ui_init();
    assert(g_ui_state.magic == S5_UI_STATE_MAGIC);
    assert(strcmp(s5_ui_get_page_title(S5_UI_PAGE_ROOT), "插件功能") == 0);

    /* 1. Register items under owner 0 & 1, plus failed owner 9 that MUST roll back cleanly */
    s5_ui_set_loading_owner(9);
    S5UiHandle bad_pg = s5_ui_create_page("BadPage", 0x44414239u);
    S5UiItemSpec bad_it = { .plugin_fourcc = 0x44414239u, .item_id = 1u, .kind = S5_UI_TOGGLE, .label = "BadItem" };
    assert(s5_ui_register_item(S5_UI_PAGE_ROOT, &bad_it) >= 0);
    assert(bad_pg > 0 && g_ui_state.page_count == 2u && g_ui_state.item_count == 1u);
    s5_ui_rollback_owner(9);
    assert(g_ui_state.page_count == 1u && g_ui_state.item_count == 0u);

    s5_ui_set_loading_owner(0);
    S5UiItemSpec it_tog = {
        .plugin_fourcc = 0x48504C41u, .item_id = 1u, .kind = S5_UI_TOGGLE,
        .flags = S5_UI_FLAG_PERSIST | S5_UI_FLAG_HIGHLIGHT_ON,
        .label = "ToggleA", .ctx = &m_toggle, .get_val = t_get_i32, .set_val = t_set_i32
    };
    S5UiItemSpec it_enum = {
        .plugin_fourcc = 0x48504C41u, .item_id = 2u, .kind = S5_UI_ENUM,
        .flags = S5_UI_FLAG_PERSIST, .label = "EnumA",
        .enum_labels = M_ENUM_LBLS, .enum_count = 3u,
        .ctx = &m_enum, .get_val = t_get_i32, .set_val = t_set_i32
    };
    S5UiHandle sub_pg = s5_ui_create_page("SubA", 0x48504C41u);
    S5UiItemSpec it_int = {
        .plugin_fourcc = 0x48504C41u, .item_id = 3u, .kind = S5_UI_INT,
        .flags = S5_UI_FLAG_PERSIST, .label = "IntSub",
        .int_min = 0, .int_max = 100, .int_step = 5, .int_fast_step = 20, .int_unit = "%",
        .ctx = &m_int, .get_val = t_get_i32, .set_val = t_set_i32
    };
    S5UiItemSpec it_act = {
        .plugin_fourcc = 0x48504C41u, .item_id = 4u, .kind = S5_UI_ACTION,
        .label = "ActSub", .ctx = &m_act, .on_action = t_action
    };
    S5UiItemSpec it_sub = {
        .plugin_fourcc = 0x48504C41u, .item_id = 5u, .kind = S5_UI_SUBPAGE,
        .label = "SubA", .target_page = sub_pg
    };
    S5UiItemSpec it_live = {
        .plugin_fourcc = 0x41544542u, .item_id = 1u, .kind = S5_UI_INFO,
        .flags = S5_UI_FLAG_LIVE, .label = "LiveCounter", .refresh_ms = 100u,
        .ctx = &m_live, .get_val = t_get_i32
    };
    S5UiItemSpec it_cond = {
        .plugin_fourcc = 0x41544542u, .item_id = 2u, .kind = S5_UI_INFO,
        .label = "CondItem", .ctx = &m_vis, .is_visible = t_is_vis
    };

    assert(s5_ui_register_item(S5_UI_PAGE_ROOT, &it_tog) >= 0);
    assert(s5_ui_register_item(S5_UI_PAGE_ROOT, &it_enum) >= 0);
    assert(s5_ui_register_item(sub_pg, &it_int) >= 0);
    assert(s5_ui_register_item(sub_pg, &it_act) >= 0);
    assert(s5_ui_register_item(S5_UI_PAGE_ROOT, &it_sub) >= 0);
    s5_ui_set_loading_owner(1);
    assert(s5_ui_register_item(S5_UI_PAGE_ROOT, &it_live) >= 0);
    S5UiHandle h_cond = s5_ui_register_item(S5_UI_PAGE_ROOT, &it_cond);
    assert(h_cond >= 0);
    /* Register 3 extra items so legacy Slot 0 has 8 items -> verifies 7-row pagination (scroll_top=1)! */
    S5UiItemSpec it_p1 = { .plugin_fourcc = 0x41544542u, .item_id = 3u, .kind = S5_UI_INFO, .label = "Extra1" };
    S5UiItemSpec it_p2 = { .plugin_fourcc = 0x41544542u, .item_id = 4u, .kind = S5_UI_INFO, .label = "Extra2" };
    S5UiItemSpec it_p3 = { .plugin_fourcc = 0x41544542u, .item_id = 5u, .kind = S5_UI_INFO, .label = "Extra3" };
    assert(s5_ui_register_item(S5_UI_PAGE_ROOT, &it_p1) >= 0);
    assert(s5_ui_register_item(S5_UI_PAGE_ROOT, &it_p2) >= 0);
    assert(s5_ui_register_item(S5_UI_PAGE_ROOT, &it_p3) >= 0);

    s5_ui_finalize_boot(); /* Slot 0 has 8 items; built-in "全局设置" is its own L1 tab with L2 "插件列表"+"配置管理" */
    assert(s5_ui_collect_visible_items(S5_UI_PAGE_ROOT, 0, S5_UI_MAX_ITEMS) == 8u);

    /* 2. Dynamic is_visible() hiding & runtime unregister */
    m_vis = 0;
    assert(s5_ui_collect_visible_items(S5_UI_PAGE_ROOT, 0, S5_UI_MAX_ITEMS) == 7u);
    m_vis = 1;
    assert(s5_ui_collect_visible_items(S5_UI_PAGE_ROOT, 0, S5_UI_MAX_ITEMS) == 8u);

    /* 3. Open UI, mutate items, push/pop subpage, scroll past 7-row window */
    s5_ui_open(S5_UI_PAGE_ROOT);
    assert(s5_ui_is_open() == 1);
    assert(s5_ui_handle_key(S5_UI_KEY_SET) == 1); /* ToggleA: 0 -> 1 */
    assert(m_toggle == 1 && g_ui_state.cfg_status == S5_UI_CFG_DIRTY);
    assert(s5_ui_handle_key(S5_UI_KEY_DOWN) == 1);
    assert(s5_ui_handle_key(S5_UI_KEY_RIGHT) == 1); /* Pure hierarchy key: MUST NOT mutate EnumA! */
    assert(m_enum == 0);
    assert(s5_ui_handle_key(S5_UI_KEY_DIAL_R) == 1); /* Dial CW adjusts EnumA: 0 -> 1 */
    assert(m_enum == 1);
    assert(s5_ui_handle_key(S5_UI_KEY_DOWN) == 1);
    assert(s5_ui_handle_key(S5_UI_KEY_RIGHT) == 1); /* RIGHT enters SubA subpage! */
    assert(g_ui_state.nav_depth == 2u && s5_ui_get_current_page() == sub_pg);
    assert(s5_ui_handle_key(S5_UI_KEY_LEFT) == 1);  /* LEFT exits SubA back to Root! */
    assert(g_ui_state.nav_depth == 1u && s5_ui_get_current_page() == S5_UI_PAGE_ROOT);
    assert(s5_ui_handle_key(S5_UI_KEY_SET) == 1);   /* Push SubA again via SET */
    assert(g_ui_state.nav_depth == 2u && s5_ui_get_current_page() == sub_pg);
    assert(s5_ui_handle_key(S5_UI_KEY_SET) == 1); /* IntSub fast_step: 20 -> 40 */
    assert(m_int == 40);
    assert(s5_ui_handle_key(S5_UI_KEY_DOWN) == 1);
    assert(s5_ui_handle_key(S5_UI_KEY_SET) == 1); /* ActSub */
    assert(m_act == 1);
    assert(s5_ui_handle_key(S5_UI_KEY_Q_MENU) == 1); /* Pop back to Root */
    assert(g_ui_state.nav_depth == 1u && s5_ui_get_current_page() == S5_UI_PAGE_ROOT);

    /* Scroll down to item 7 (index 7 -> scroll_top MUST advance to 1 with 7 rows/page!) */
    for (int k = 0; k < 5; ++k) assert(s5_ui_handle_key(S5_UI_KEY_DOWN) == 1);
    uint32_t cur = 0u, stop = 0u, dep = 0u;
    s5_ui_get_nav_view(&cur, &stop, 0, &dep);
    assert(cur == 7u && stop == 1u && dep == 1u);

    /* 3b. Modal Dialog Popup (2-button confirm + key isolation + cancel) */
    m_dlg_res = -99;
    S5UiDialogSpec dlg = {
        .title = "Confirm", .message = "Line1\nLine2", .btn_left = "No", .btn_right = "Yes",
        .default_btn = 0u, .on_result = t_dlg_cb,
    };
    assert(s5_ui_show_dialog(&dlg) == 0);
    assert(s5_ui_is_dialog_open() == 1 && g_ui_state.dialog_open == 1u);
    assert(s5_ui_handle_key(S5_UI_KEY_RIGHT) == 1); /* focus 0 -> 1 */
    assert(s5_ui_get_active_dialog()->focus_btn == 1u);
    assert(s5_ui_handle_key(S5_UI_KEY_SET) == 1);   /* confirm btn 1 */
    assert(s5_ui_is_dialog_open() == 0 && m_dlg_res == 1);
    /* Cursor underneath must NOT have moved during dialog! */
    s5_ui_get_nav_view(&cur, &stop, 0, &dep);
    assert(cur == 7u);
    assert(s5_ui_show_dialog(&dlg) == 0);
    assert(s5_ui_handle_key(S5_UI_KEY_Q_MENU) == 1); /* cancel -> -1 */
    assert(s5_ui_is_dialog_open() == 0 && m_dlg_res == -1);

    /* 3c. Left Vertical Rails: LIST -> LEFT (L1) -> DOWN ("全局设置") -> RIGHT (L2 "插件列表") -> RIGHT (LIST) -> SET (Detail Dialog) */
    S5UiRailView rv;
    assert(s5_ui_handle_key(S5_UI_KEY_LEFT) == 1);  /* LIST -> L1 ("插件功能", no L2) */
    s5_ui_get_rail_view(&rv);
    assert(rv.focus_zone == S5_UI_FOCUS_L1 && rv.l1_count == 2u && rv.has_l2 == 0u);
    assert(s5_ui_handle_key(S5_UI_KEY_DOWN) == 1);  /* L1 -> "全局设置" (has L2!) */
    s5_ui_get_rail_view(&rv);
    assert(rv.l1_sel == 1u && rv.has_l2 == 1u && rv.l2_count == 2u);
    assert(strcmp(s5_ui_get_page_title(rv.active_l1), "全局设置") == 0);
    assert(strcmp(s5_ui_get_page_title(rv.active_l2), "插件列表") == 0);
    assert(s5_ui_handle_key(S5_UI_KEY_RIGHT) == 1); /* L1 -> L2 */
    s5_ui_get_rail_view(&rv);
    assert(rv.focus_zone == S5_UI_FOCUS_L2);
    assert(s5_ui_handle_key(S5_UI_KEY_RIGHT) == 1); /* L2 -> LIST (2 plugins!) */
    assert(s5_ui_collect_visible_items(s5_ui_get_current_page(), 0, S5_UI_MAX_ITEMS) == 2u);
    assert(s5_ui_handle_key(S5_UI_KEY_SET) == 1);   /* open lut17.s5p detail modal dialog */
    assert(s5_ui_is_dialog_open() == 1);
    assert(strcmp(s5_ui_get_active_dialog()->title, "lut17.s5p") == 0);
    assert(s5_ui_handle_key(S5_UI_KEY_SET) == 1);   /* dismiss detail dialog */
    assert(s5_ui_is_dialog_open() == 0);
    assert(s5_ui_handle_key(S5_UI_KEY_LEFT) == 1);  /* LIST -> L2 */
    assert(s5_ui_handle_key(S5_UI_KEY_DOWN) == 1);  /* L2 -> "配置管理" (3 items) */
    assert(s5_ui_collect_visible_items(s5_ui_get_current_page(), 0, S5_UI_MAX_ITEMS) == 3u);
    assert(s5_ui_handle_key(S5_UI_KEY_LEFT) == 1);  /* L2 -> L1 */
    assert(s5_ui_handle_key(S5_UI_KEY_UP) == 1);    /* L1 -> "插件功能" */
    assert(s5_ui_handle_key(S5_UI_KEY_RIGHT) == 1); /* L1 -> LIST (cursor=0, LiveCounter index 3 is visible!) */
    /* Snapshot LiveCounter hash once via initial 100ms tick before measuring 3 no-change skips */
    s5_ui_on_poll_tick(100u);
    g_ui_state.live_diff_redraws = 0u;
    g_ui_state.live_skipped_nochange = 0u;

    /* 4. L3 Live Ticker + FNV-1a Dirty-Diff Suppression! */
    /* LiveCounter (index 3) was already snapshotted as cursor passed it!
     * Advance 300ms with NO value change -> MUST skip all 3 ticks (0 extra commit_ui calls!) */
    uint32_t c_before = g_ui_state.total_commits;
    s5_ui_on_poll_tick(100u);
    s5_ui_on_poll_tick(100u);
    s5_ui_on_poll_tick(100u);
    assert(g_ui_state.live_skipped_nochange == 3u);
    assert(g_ui_state.live_diff_redraws == 0u);
    assert(g_ui_state.total_commits == c_before);

    /* Mutate live telemetry -> next 100ms tick MUST detect diff & commit_ui! */
    m_live = 99;
    s5_ui_on_poll_tick(100u);
    assert(g_ui_state.live_diff_redraws == 1u && g_ui_state.total_commits == c_before + 1u);

    /* 5. Unified KV Config Save, Reset, Cold Reload, & Corrupt Slot Rejection */
    assert(s5_ui_cfg_save() == 3); /* ToggleA, EnumA, IntSub */
    int slot_a = vsd_find("A:\\S5_UD_A.BIN");
    assert(g_ui_state.cfg_status == S5_UI_CFG_SAVED && slot_a >= 0 && v_files[slot_a].len > 36u);
    m_toggle = 0; m_enum = 0; m_int = 0;
    s5_kv_init(0u);
    assert(s5_ui_cfg_load() == 3);
    assert(m_toggle == 1 && m_enum == 1 && m_int == 40 && g_ui_state.cfg_status == S5_UI_CFG_LOADED);

    /* 1-bit tamper in the ONLY valid slot -> MUST reject cleanly and load 0 records! */
    v_files[slot_a].data[20] ^= 0x01u;
    s5_kv_init(0u);
    assert(g_kv_state.load_ok_slots == 0u && g_kv_state.entry_count == 0u);
    assert(s5_ui_cfg_load() == 0 && g_ui_state.cfg_status == S5_UI_CFG_DEFAULT);

    /* Runtime unregister */
    assert(s5_ui_unregister_item(h_cond) == 0);
    assert(s5_ui_collect_visible_items(S5_UI_PAGE_ROOT, 0, S5_UI_MAX_ITEMS) == 7u);

    /* Hardware-verified physical key bitmasks (0x06F10054: 0x04=UP, 0x08=DOWN, 0x01=LEFT, 0x02=RIGHT) */
    uint32_t pkt[16] = { 0 };
    pkt[1] = 0x04u; assert(s5_decode_phys_key(pkt) == S5_KEY_UP);
    pkt[1] = 0x08u; assert(s5_decode_phys_key(pkt) == S5_KEY_DOWN);
    pkt[1] = 0x01u; assert(s5_decode_phys_key(pkt) == S5_KEY_LEFT);
    pkt[1] = 0x02u; assert(s5_decode_phys_key(pkt) == S5_KEY_RIGHT);
    pkt[1] = 0x10u; assert(s5_decode_phys_key(pkt) == S5_KEY_CENTER);
    pkt[1] = 0x2000u; assert(s5_decode_phys_key(pkt) == S5_KEY_BACK);

    /* Diagnostic event ring capture & wrap-around */
    g_ui_diag.evt_count = 0u;
    g_ui_diag.evt_head  = 0u;
    g_ui_diag.need_flush = 0u;
    for (uint32_t i = 0u; i < S5_UI_DIAG_MAX_EVTS + 5u; ++i)
        s5_ui_diag_event("VGER", 0x00041000u + i, 0xCAFE0001u, i);
    assert(g_ui_diag.evt_count == S5_UI_DIAG_MAX_EVTS);
    assert(g_ui_diag.evt_head == 5u);
    assert(g_ui_diag.need_flush == 1u);
    assert(g_ui_diag.events[4].c == S5_UI_DIAG_MAX_EVTS + 4u);
}

static int buf_contains_ascii(const uint8_t *buf, uint32_t len, const char *needle) {
    uint32_t nlen = (uint32_t)strlen(needle);
    if (nlen == 0u || nlen > len) return 0;
    for (uint32_t i = 0u; i + nlen <= len; ++i) {
        if (memcmp(buf + i, needle, nlen) == 0) return 1;
    }
    return 0;
}

static void test_kv_service(void) {
    vsd_reset();
    s5_kv_init(0u);
    assert(g_kv_state.magic == S5_KV_STATE_MAGIC && g_kv_state.initialized == 1u);

    /* Calling kv_open_self outside plugin init MUST fail; reserved __* names rejected */
    assert(s5_kv_open_self() == S5_KV_INVALID_HANDLE);
    s5_kv_set_loading_owner("__core__");
    assert(s5_kv_open_self() == S5_KV_INVALID_HANDLE);

    /* Open scoped handles for lut17, v_patch, and system __core__ */
    s5_kv_set_loading_owner("LUT17.S5P");
    S5KvHandle ha = s5_kv_open_self();
    assert(ha >= 0 && strcmp(s5_kv_mod_name(ha), "lut17") == 0);
    s5_kv_set_loading_owner(0);

    s5_kv_set_loading_owner("v_patch.s5p");
    S5KvHandle hb = s5_kv_open_self();
    assert(hb >= 0 && hb != ha && strcmp(s5_kv_mod_name(hb), "v_patch") == 0);
    s5_kv_set_loading_owner(0);

    S5KvHandle hsys = s5_kv_open_internal(S5_KV_SYS_MOD_NAME, 1u);
    assert(hsys >= 0 && strcmp(s5_kv_mod_name(hsys), "__core__") == 0);

    /* All 5 types + isolation + type check + resize compaction */
    const uint8_t blob_in[12] = { 0xDE, 0xAD, 0xBE, 0xEF, 1, 2, 3, 4, 5, 6, 7, 8 };
    assert(s5_kv_set_i32(ha, "k_i32", -98765) == S5_KV_OK);
    assert(s5_kv_set_u32(ha, "k_u32", 0xCAFEBABEu) == S5_KV_OK);
    assert(s5_kv_set_i64(ha, "k_i64", (int64_t)0x0102030405060708LL) == S5_KV_OK);
    assert(s5_kv_set_str(ha, "k_str", "hello_s5") == S5_KV_OK);
    assert(s5_kv_set_blob(ha, "k_blob", blob_in, sizeof(blob_in)) == S5_KV_OK);

    /* Same key in v_patch MUST be isolated from lut17 */
    assert(s5_kv_set_i32(hb, "k_i32", 42) == S5_KV_OK);
    assert(s5_kv_set_str(hb, "secret", "vpatch_only_payload") == S5_KV_OK);
    assert(s5_kv_set_i32(hsys, "sys_flag", 7) == S5_KV_OK);

    /* Overwrite string with longer & shorter strings to exercise pool compaction */
    assert(s5_kv_set_str(ha, "k_str", "longer_string_for_compaction_test") == S5_KV_OK);
    assert(s5_kv_set_str(ha, "k_str", "short_ok") == S5_KV_OK);

    /* Type mismatch & buffer-too-small checks */
    uint32_t tmp_u32 = 0u;
    assert(s5_kv_get_u32(ha, "k_i32", &tmp_u32) == S5_KV_ERR_TYPE);
    char tiny[4];
    uint32_t slen = 0u;
    assert(s5_kv_get_str(ha, "k_str", tiny, sizeof(tiny), &slen) == S5_KV_ERR_BUF_SMALL && slen == 8u);

    /* Per-mod quota enforcement (4 KB cap) MUST reject overflow without corrupting existing keys */
    uint8_t big_blk[1024];
    memset(big_blk, 0xA5, sizeof(big_blk));
    assert(s5_kv_set_blob(hb, "q1", big_blk, 1024u) == S5_KV_OK);
    assert(s5_kv_set_blob(hb, "q2", big_blk, 1024u) == S5_KV_OK);
    assert(s5_kv_set_blob(hb, "q3", big_blk, 1024u) == S5_KV_OK);
    assert(s5_kv_set_blob(hb, "q4", big_blk, 1024u) == S5_KV_ERR_FULL); /* already > 0 + 3072 + 1024 > 4096 */
    assert(s5_kv_del(hb, "q1") == S5_KV_OK);
    assert(s5_kv_del(hb, "q2") == S5_KV_OK);
    assert(s5_kv_del(hb, "q3") == S5_KV_OK);

    /* Flush #1 -> Slot A (gen=1); Mutate & Flush #2 -> Slot B (gen=2) */
    assert(s5_kv_flush() == S5_KV_OK && g_kv_state.active_slot == 1u && g_kv_state.generation == 1u);
    assert(s5_kv_set_i32(ha, "k_i32", 555) == S5_KV_OK);
    assert(s5_kv_flush() == S5_KV_OK && g_kv_state.active_slot == 2u && g_kv_state.generation == 2u);

    /* Cold reboot: MUST pick Slot B (gen=2, k_i32=555) */
    s5_kv_init(0u);
    assert(g_kv_state.generation == 2u && g_kv_state.active_slot == 2u && g_kv_state.load_ok_slots == 3u);
    ha = s5_kv_open_internal("lut17.s5p", 0u);
    int32_t v_i32 = 0; uint32_t v_u32 = 0u; int64_t v_i64 = 0;
    char v_str[32]; uint8_t v_blob[16]; uint32_t blen = 0u;
    assert(s5_kv_get_i32(ha, "k_i32", &v_i32) == S5_KV_OK && v_i32 == 555);
    assert(s5_kv_get_u32(ha, "k_u32", &v_u32) == S5_KV_OK && v_u32 == 0xCAFEBABEu);
    assert(s5_kv_get_i64(ha, "k_i64", &v_i64) == S5_KV_OK && v_i64 == (int64_t)0x0102030405060708LL);
    assert(s5_kv_get_str(ha, "k_str", v_str, sizeof(v_str), 0) == S5_KV_OK && strcmp(v_str, "short_ok") == 0);
    assert(s5_kv_get_blob(ha, "k_blob", v_blob, sizeof(v_blob), &blen) == S5_KV_OK &&
           blen == sizeof(blob_in) && memcmp(v_blob, blob_in, sizeof(blob_in)) == 0);

    /* Power-loss test: 1-bit tamper in newer Slot B -> MUST fall back cleanly to intact Slot A (gen=1, k_i32=-98765)! */
    int idx_b = vsd_find("A:\\S5_UD_B.BIN");
    assert(idx_b >= 0);
    v_files[idx_b].data[24] ^= 0x80u;
    s5_kv_init(0u);
    assert(g_kv_state.generation == 1u && g_kv_state.active_slot == 1u && g_kv_state.load_ok_slots == 1u);
    ha = s5_kv_open_internal("lut17", 0u);
    assert(s5_kv_get_i32(ha, "k_i32", &v_i32) == S5_KV_OK && v_i32 == -98765);

    /* Strategy A Prune: Disable v_patch (only lut17 in LIST.TXT) -> v_patch scrubbed from RAM AND BOTH A/B slots! */
    const char *enabled_only_a[1] = { "lut17.s5p" };
    assert(s5_kv_prune_disabled(enabled_only_a, 1u) == 1);
    assert(g_kv_state.pruned_mods == 1u && g_kv_state.pruned_entries == 2u);

    int idx_a = vsd_find("A:\\S5_UD_A.BIN");
    idx_b = vsd_find("A:\\S5_UD_B.BIN");
    assert(idx_a >= 0 && idx_b >= 0);
    assert(!buf_contains_ascii(v_files[idx_a].data, v_files[idx_a].len, "v_patch"));
    assert(!buf_contains_ascii(v_files[idx_a].data, v_files[idx_a].len, "vpatch_only_payload"));
    assert(!buf_contains_ascii(v_files[idx_b].data, v_files[idx_b].len, "v_patch"));
    assert(!buf_contains_ascii(v_files[idx_b].data, v_files[idx_b].len, "vpatch_only_payload"));

    /* Cold reboot after prune: lut17 & __core__ intact; re-opening v_patch is completely empty! */
    s5_kv_init(0u);
    assert(g_kv_state.load_ok_slots == 3u);
    ha   = s5_kv_open_internal("lut17", 0u);
    hb   = s5_kv_open_internal("v_patch", 0u);
    hsys = s5_kv_open_internal(S5_KV_SYS_MOD_NAME, 1u);
    assert(s5_kv_get_i32(ha, "k_i32", &v_i32) == S5_KV_OK && v_i32 == -98765);
    assert(s5_kv_get_i32(hsys, "sys_flag", &v_i32) == S5_KV_OK && v_i32 == 7);
    assert(s5_kv_get_i32(hb, "k_i32", &v_i32) == S5_KV_ERR_NOT_FOUND);
    assert(s5_kv_get_str(hb, "secret", v_str, sizeof(v_str), 0) == S5_KV_ERR_NOT_FOUND);
}

static uint8_t s_mock_net_shm[S5_NET_SHM_SIZE];
static int32_t s_net_test_cid = -1;
static char    s_net_test_rx[64];
static uint32_t s_net_test_rx_len = 0u;
static int      s_net_test_closed = 0;
static uint32_t s_udp_test_ip     = 0u;
static uint16_t s_udp_test_port   = 0u;
static uint32_t s_udp_test_ticks  = 0u;
static uint32_t s_udp_test_rx_len = 0u;
static uint8_t  s_udp_test_rx[64];
static const uint8_t *s_udp_test_last_ptr = 0;
static int      s_udp_test_do_retain = 0;
static int32_t  s_udp_test_retained_slot = -1;

static void net_test_udp_cb(void *ctx, int32_t uid, uint32_t ev,
                            uint32_t ip, uint16_t port, const uint8_t *d, uint32_t len) {
    (void)ctx; (void)uid;
    if (ev == S5_NET_EV_UDP_RECV && len <= sizeof(s_udp_test_rx)) {
        s_udp_test_ip = ip;
        s_udp_test_port = port;
        s_udp_test_last_ptr = d;
        s_udp_test_rx_len = len;
        memcpy(s_udp_test_rx, d, len);
        if (s_udp_test_do_retain) {
            s_udp_test_retained_slot = s5_net_zc_rx_retain(d);
        }
    } else if (ev == S5_NET_EV_TICK) {
        s_udp_test_ticks++;
    }
}

static void net_test_accept(void *ctx, int32_t lid, int32_t cid, uint32_t ip, uint16_t port) {
    (void)ctx; (void)lid; (void)ip; (void)port;
    s_net_test_cid = cid;
}
static void net_test_event(void *ctx, int32_t cid, uint32_t ev, const uint8_t *d, uint32_t len) {
    (void)ctx; (void)cid;
    if (ev == S5_NET_EV_DATA && s_net_test_rx_len + len < sizeof(s_net_test_rx)) {
        memcpy(s_net_test_rx + s_net_test_rx_len, d, len);
        s_net_test_rx_len += len;
        s_net_test_rx[s_net_test_rx_len] = '\0';
    } else if (ev == S5_NET_EV_CLOSED) {
        s_net_test_closed = 1;
    }
}

static uint32_t s_bt_test_st_cnt = 0u, s_bt_test_adv_cnt = 0u, s_bt_test_hci_cnt = 0u;
static char     s_bt_test_name[32];
static void bt_test_cb(void *ctx, uint32_t ev, const void *data, uint32_t len) {
    (void)ctx;
    if (ev == S5_BT_EV_STATUS && len >= sizeof(S5BtStatus)) {
        s_bt_test_st_cnt++;
    } else if (ev == S5_BT_EV_ADV_REPORT && len >= sizeof(S5BtAdvReport)) {
        const S5BtAdvReport *r = (const S5BtAdvReport *)data;
        s_bt_test_adv_cnt++;
        memcpy(s_bt_test_name, r->name, sizeof(s_bt_test_name));
    } else if (ev == S5_BT_EV_HCI_RX && len > 0u) {
        s_bt_test_hci_cnt++;
    }
}

static void test_net_and_stream_fs(void) {
    /* 1. Streaming FAT32 8.3 validation & read/write */
    vsd_reset();
    assert(s5_file_validate_83("A:\\S5_DK.BIN") == S5_OK);
    assert(s5_file_validate_83("B:\\MODS\\NETSSH.S5P") == S5_OK);
    assert(s5_file_validate_83("A:\\TOO_LONG_NAME.BIN") == S5_ERR_INVAL);
    assert(s5_file_validate_83("A:\\BAD.CUBE") == S5_ERR_INVAL);
    assert(s5_file_validate_83("A:\\BAD.DIR\\FILE.TXT") == S5_ERR_INVAL);
    uint32_t fd = 0u, wn = 0u, rn = 0u;
    assert(s5_file_open("A:\\TEST83.BIN", 1u, &fd) == S5_OK);
    assert(s5_file_write(fd, "HELLO_NET", 9u, &wn) == S5_OK && wn == 9u);
    assert(s5_file_close(fd) == S5_OK);
    char rbuf[16] = { 0 };
    assert(s5_file_open("A:\\TEST83.BIN", 0u, &fd) == S5_OK);
    assert(s5_file_read(fd, rbuf, sizeof(rbuf), &rn) == S5_OK && rn == 9u);
    assert(s5_file_close(fd) == S5_OK);
    assert(memcmp(rbuf, "HELLO_NET", 9u) == 0);

    /* 2. s5_net strict zero-overhead disabled check */
    memset(s_mock_net_shm, 0xA5, sizeof(s_mock_net_shm));
    v_icc_kicks = 0u;
    s5_net_host_set_shm(s_mock_net_shm);
    s5_net_init();
    assert(s5_net_is_enabled() == 0);
    assert(s5_net_poll() == 0);
    assert(v_icc_kicks == 0u);
    assert(s_mock_net_shm[0] == 0xA5u); /* SHM completely untouched when disabled! */
    assert(s5_net_tcp_listen(2222u, net_test_accept, net_test_event, 0) == S5_NET_ERR_DISABLED);
    assert(s5_net_udp_open(2223u, 0u, net_test_udp_cb, 0) == S5_NET_ERR_DISABLED);
    int32_t ztmp = -1;
    assert(s5_net_zc_tx_alloc(&ztmp) == NULL && ztmp == -1);

    /* 3. Enable -> ICC ENABLE kick, listen -> TX frame, simulated Linux accept/data/close -> callbacks */
    assert(s5_net_set_enabled(1) == S5_NET_OK);
    assert(v_icc_kicks == 1u && v_icc_last_op == S5_NET_ICC_ENABLE);
    S5NetShmHdr *hdr = (S5NetShmHdr *)s_mock_net_shm;
    assert(hdr->magic == S5_NET_SHM_MAGIC && hdr->rtos_enabled == 1u);
    hdr->linux_ready = 1u;
    hdr->wifi_up = 1u;
    hdr->ipv4_be = 0x0136A8C0u; /* 192.168.54.1 */
    strcpy(hdr->if_name, "wlan0");

    S5NetStatus st;
    assert(s5_net_get_status(&st) == S5_NET_OK);
    assert(st.enabled == 1u && st.linux_ready == 1u && st.wifi_up == 1u && st.ipv4_be == 0x0136A8C0u);

    int lid = s5_net_tcp_listen(2222u, net_test_accept, net_test_event, 0);
    assert(lid == 0 && hdr->tx_frames == 1u);

    /* Inject ACCEPT_EV + RECV_DATA + CONN_CLOSED from simulated Linux into RX ring */
    s_net_test_cid = -1; s_net_test_rx_len = 0u; s_net_test_closed = 0;
    uint8_t *rx = s_mock_net_shm + S5_NET_RX_RING_OFF;
    uint32_t pos = 0u;
    S5NetFrameHdr fh;
    S5NetAcceptEv aev = { 0, 0x0236A8C0u, 54321u, 0u };
    fh.type = S5_NET_MSG_ACCEPT_EV; fh.len = (uint16_t)sizeof(aev); fh.handle = 3;
    memcpy(rx + pos, &fh, sizeof(fh)); pos += sizeof(fh);
    memcpy(rx + pos, &aev, sizeof(aev)); pos += (sizeof(aev) + 3u) & ~3u;

    const char *msg = "SSH-2.0";
    fh.type = S5_NET_MSG_RECV_DATA; fh.len = 7u; fh.handle = 3;
    memcpy(rx + pos, &fh, sizeof(fh)); pos += sizeof(fh);
    memcpy(rx + pos, msg, 7u); pos += (7u + 3u) & ~3u;

    int32_t reason = 0;
    fh.type = S5_NET_MSG_CONN_CLOSED; fh.len = 4u; fh.handle = 3;
    memcpy(rx + pos, &fh, sizeof(fh)); pos += sizeof(fh);
    memcpy(rx + pos, &reason, 4u); pos += 4u;
    hdr->rx_head = pos;

    assert(s5_net_poll() == 3);
    assert(s_net_test_cid == 3 && s_net_test_rx_len == 7u && memcmp(s_net_test_rx, "SSH-2.0", 7u) == 0);
    assert(s_net_test_closed == 1);

    /* 3B. UDP open -> sendto -> simulated Linux UDP_RECV + EV_TICK (KCP timer) -> close */
    s_udp_test_ip = 0u; s_udp_test_port = 0u; s_udp_test_rx_len = 0u; s_udp_test_ticks = 0u;
    int uid = s5_net_udp_open(2223u, S5_NET_UDP_FLAG_REUSEADDR | S5_NET_UDP_FLAG_BROADCAST, net_test_udp_cb, 0);
    assert(uid == 0);
    assert(s5_net_udp_sendto(uid, 0x0236A8C0u, 9000u, "KCP_PKT", 7u) == 7);

    S5NetUdpDgramHdr udh = { 0x0536A8C0u, 45678u, 0u };
    const char *upay = "KCP_ECHO";
    uint32_t ulen = (uint32_t)sizeof(udh) + 8u;
    uint32_t upos = hdr->rx_head;
    fh.type = S5_NET_MSG_UDP_RECV; fh.len = (uint16_t)ulen; fh.handle = uid;
    memcpy(rx + upos, &fh, sizeof(fh)); upos += (uint32_t)sizeof(fh);
    memcpy(rx + upos, &udh, sizeof(udh)); upos += (uint32_t)sizeof(udh);
    memcpy(rx + upos, upay, 8u); upos += (8u + 3u) & ~3u;
    hdr->rx_head = upos;

    assert(s5_net_poll() == 1);
    assert(s_udp_test_ip == 0x0536A8C0u && s_udp_test_port == 45678u);
    assert(s_udp_test_rx_len == 8u && memcmp(s_udp_test_rx, "KCP_ECHO", 8u) == 0);
    assert(s_udp_test_ticks == 1u);
    assert(s5_net_udp_close(uid) == S5_NET_OK);

    /* 3C. First-class Bluetooth layer (multi-listener, scan, adv, raw HCI) */
    s_bt_test_st_cnt = 0u; s_bt_test_adv_cnt = 0u; s_bt_test_hci_cnt = 0u;
    int btl1 = s5_bt_register_cb(bt_test_cb, 0);
    int btl2 = s5_bt_register_cb(bt_test_cb, 0);
    assert(btl1 >= 0 && btl2 >= 0 && btl1 != btl2);
    assert(s5_bt_set_enabled(1, S5_BT_FLAG_NONE) == S5_NET_OK);
    assert(s5_bt_scan_start(1u, 60u, 30u, S5_BT_SCAN_MODE_BLE) == S5_NET_OK);
    assert(s5_bt_adv_start("LumiMod-S5", (const uint8_t *)"\xFF\xFF", 2u, 200u) == S5_NET_OK);
    const uint8_t hci_rst[4] = { 0x01u, 0x03u, 0x0Cu, 0x00u };
    assert(s5_bt_hci_send(hci_rst, 4u) == S5_NET_OK);

    /* Simulate Linux pushing BT_STATUS + BT_ADV_EV + BT_HCI_RX -> BOTH listeners receive! */
    S5BtStatus btst;
    memset(&btst, 0, sizeof(btst));
    btst.enabled = 1u; btst.ready = 1u; btst.scanning = 1u;
    btst.local_addr[0] = 0xAAu; btst.local_addr[5] = 0x55u;
    uint32_t bpos = hdr->rx_head;
    fh.type = S5_NET_MSG_BT_STATUS; fh.len = (uint16_t)sizeof(btst); fh.handle = 0;
    memcpy(rx + bpos, &fh, sizeof(fh)); bpos += (uint32_t)sizeof(fh);
    memcpy(rx + bpos, &btst, sizeof(btst)); bpos += ((uint32_t)sizeof(btst) + 3u) & ~3u;

    S5BtAdvReport adv;
    memset(&adv, 0, sizeof(adv));
    adv.addr[0] = 0x11u; adv.addr[5] = 0x66u; adv.rssi = -54;
    strcpy(adv.name, "Phone-BLE");
    fh.type = S5_NET_MSG_BT_ADV_EV; fh.len = (uint16_t)sizeof(adv); fh.handle = 0;
    memcpy(rx + bpos, &fh, sizeof(fh)); bpos += (uint32_t)sizeof(fh);
    memcpy(rx + bpos, &adv, sizeof(adv)); bpos += ((uint32_t)sizeof(adv) + 3u) & ~3u;

    const uint8_t hci_ev[7] = { 0x04u, 0x0Eu, 0x04u, 0x01u, 0x03u, 0x0Cu, 0x00u };
    fh.type = S5_NET_MSG_BT_HCI_RX; fh.len = (uint16_t)sizeof(hci_ev); fh.handle = 0;
    memcpy(rx + bpos, &fh, sizeof(fh)); bpos += (uint32_t)sizeof(fh);
    memcpy(rx + bpos, hci_ev, sizeof(hci_ev)); bpos += ((uint32_t)sizeof(hci_ev) + 3u) & ~3u;
    hdr->rx_head = bpos;

    assert(s5_net_poll() == 3);
    assert(s_bt_test_st_cnt == 2u && s_bt_test_adv_cnt == 2u && s_bt_test_hci_cnt == 2u);
    assert(strcmp(s_bt_test_name, "Phone-BLE") == 0);
    S5BtStatus got_bt;
    assert(s5_bt_get_status(&got_bt) == S5_NET_OK && got_bt.ready == 1u && got_bt.local_addr[0] == 0xAAu);
    assert(s5_bt_scan_stop() == S5_NET_OK && s5_bt_adv_stop() == S5_NET_OK);
    assert(s5_bt_set_enabled(0, 0u) == S5_NET_OK);

    /* 3D. Plan A Zero-Copy Pool (TX alloc/send/free + RX direct pointer + async retain/release) */
    int zuid = s5_net_udp_open(2224u, S5_NET_UDP_FLAG_REUSEADDR, net_test_udp_cb, 0);
    assert(zuid >= 0);
    int32_t ts0 = -1, ts1 = -1;
    uint8_t *tb0 = (uint8_t *)s5_net_zc_tx_alloc(&ts0);
    uint8_t *tb1 = (uint8_t *)s5_net_zc_tx_alloc(&ts1);
    assert(tb0 != NULL && tb1 != NULL && ts0 >= 0 && ts1 >= 0 && ts0 != ts1);
    assert(hdr->zc_tx_owner[ts0] == S5_NET_ZC_PRODUCER && hdr->zc_tx_owner[ts1] == S5_NET_ZC_PRODUCER);
    s5_net_zc_tx_free(ts1);
    assert(hdr->zc_tx_owner[ts1] == S5_NET_ZC_FREE);
    memcpy(tb0, "ZC_UDP_TX_OK", 12u);
    assert(s5_net_zc_tx_send_udp(ts0, zuid, 0x0936A8C0u, 9999u, 12u) == 12);
    assert(hdr->zc_tx_owner[ts0] == S5_NET_ZC_INFLIGHT && hdr->zc_tx_pkts == 1u);
    assert(memcmp(s_mock_net_shm + S5_NET_ZC_TX_POOL_OFF + (uint32_t)ts0 * S5_NET_ZC_SLOT_SIZE, "ZC_UDP_TX_OK", 12u) == 0);

    /* Simulate Linux Zero-Copy RX slot #7 (auto-release) & slot #8 (async retain/release) */
    uint8_t *rx_slot7 = s_mock_net_shm + S5_NET_ZC_RX_POOL_OFF + 7u * S5_NET_ZC_SLOT_SIZE;
    memcpy(rx_slot7, "ZC_RX_AUTO", 10u);
    hdr->zc_rx_owner[7] = S5_NET_ZC_INFLIGHT;
    S5NetZcDesc zrd = { 7u, 10u, S5_NET_ZC_PROTO_UDP, 0u, 12345u, 0x0A36A8C0u, 0u };
    uint32_t zpos = hdr->rx_head;
    fh.type = S5_NET_MSG_ZC_RX; fh.len = (uint16_t)sizeof(zrd); fh.handle = zuid;
    memcpy(rx + zpos, &fh, sizeof(fh)); zpos += (uint32_t)sizeof(fh);
    memcpy(rx + zpos, &zrd, sizeof(zrd)); zpos += (uint32_t)sizeof(zrd);
    hdr->rx_head = zpos;
    s_udp_test_do_retain = 0;
    s_udp_test_last_ptr = 0;
    assert(s5_net_poll() == 1);
    assert(s_udp_test_last_ptr == rx_slot7); /* Exact direct Zero-Copy pointer! */
    assert(s_udp_test_rx_len == 10u && memcmp(s_udp_test_rx, "ZC_RX_AUTO", 10u) == 0);
    assert(hdr->zc_rx_owner[7] == S5_NET_ZC_FREE); /* Auto-released on callback return */

    uint8_t *rx_slot8 = s_mock_net_shm + S5_NET_ZC_RX_POOL_OFF + 8u * S5_NET_ZC_SLOT_SIZE;
    memcpy(rx_slot8, "ZC_RETAIN!", 10u);
    hdr->zc_rx_owner[8] = S5_NET_ZC_INFLIGHT;
    S5NetZcDesc zrd8 = { 8u, 10u, S5_NET_ZC_PROTO_UDP, 0u, 12346u, 0x0A36A8C0u, 0u };
    zpos = hdr->rx_head;
    fh.type = S5_NET_MSG_ZC_RX; fh.len = (uint16_t)sizeof(zrd8); fh.handle = zuid;
    memcpy(rx + zpos, &fh, sizeof(fh)); zpos += (uint32_t)sizeof(fh);
    memcpy(rx + zpos, &zrd8, sizeof(zrd8)); zpos += (uint32_t)sizeof(zrd8);
    hdr->rx_head = zpos;
    s_udp_test_do_retain = 1;
    s_udp_test_retained_slot = -1;
    assert(s5_net_poll() == 1);
    assert(s_udp_test_retained_slot == 8 && hdr->zc_rx_owner[8] == S5_NET_ZC_INFLIGHT);
    s5_net_zc_rx_release(8);
    assert(hdr->zc_rx_owner[8] == S5_NET_ZC_FREE);
    assert(s5_net_udp_close(zuid) == S5_NET_OK);
    assert(s5_bt_unregister_cb(btl1) == S5_NET_OK && s5_bt_unregister_cb(btl2) == S5_NET_OK);

    /* 4. Disable -> ICC DISABLE kick & back to 0 overhead */
    assert(s5_net_set_enabled(0) == S5_NET_OK);
    assert(v_icc_last_op == S5_NET_ICC_DISABLE && s5_net_is_enabled() == 0);
    assert(hdr->rtos_enabled == 0u);
}

int main(void) {
    test_hook_engine();
    test_ui_framework();
    test_kv_service();
    test_net_and_stream_fs();
    printf("[PASS] Tier 1 Host Tests: Hook Engine + UI Framework + KV A/B Store + s5_net (0-overhead) & Stream 8.3 FS\n");
    return 0;
}
