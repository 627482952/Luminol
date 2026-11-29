/* Lumix DC-S5 (V2.9) DevKit Dynamic UI Manager
 *
 * Responsibilities:
 *   1. Runtime UI Registration Registry (Pages, 6 Standard Widgets, HUDs)
 *      - Strict LIST.TXT + init()-call registration ordering
 *      - Automatic owner-slot rollback if a plugin's s5_plugin_init() fails
 *      - Runtime unregister & dynamic is_visible() filtering
 *   2. 3-Level Navigation Stack & 6-Row Windowed Pagination
 *   3. 3-Tier Dynamic Refresh Engine:
 *      - L1: Event-driven immediate commit_ui() (0% idle CPU/GPU)
 *      - L2: Plugin/Hook Push via s5_ui_invalidate() (50ms throttle)
 *      - L3: Periodic Live Ticker (default cap 10Hz=100ms, per-item min 50ms=20Hz)
 *            with FNV-1a content dirty-diff suppression
 *   4. Pure-C Dynamic Hook Wiring (ZERO NAND patches, ZERO naked assembly):
 *      - 0x0685942A (Setup -> Others -> Online Manual -> "LumixTools")
 *      - 0x06642F5C (Physical key poll ticker)
 *      - 0x0663EB5A / 0x0663E87E / 0x0663FE34 / 0x0663E3A6 (4-way anti-penetration)
 *      - 0x064759C6 (Soft key dispatch for QEMU / serial test injection)
 *      - 0x064C3CDA (eglSwapBuffers OpenVG overlay)
 *   5. Unified Key-Value Config Persistence via s5_kv (A:\S5_UD_A.BIN / S5_UD_B.BIN)
 */
#include "s5_ui_abi.h"
#include "s5_plugin_abi.h"
#include "s5_kv_abi.h"
#include "s5_sdk.h"

#define VA_ONLINE_MANUAL_CALL   0x0685942Au
#define VA_SOFT_KEY_CALL        0x064759C6u
#define VA_PHYS_KEY_GATE_CALL   0x06642F5Cu
#define VA_PHYS_DISPATCH_MAIN   0x0663EB5Au
#define VA_PHYS_DISPATCH_REP    0x0663E87Eu
#define VA_PHYS_DISPATCH_ALT    0x0663FE34u
#define VA_PHYS_DISPATCH_DIAL   0x0663E3A6u
#define VA_EGL_SWAP_BUFFERS     0x064C3CDAu
#define VA_OSD_GET_CHAR         0x073636ACu
#define VA_OSD_GET_STR          0x073636F2u

#define S5_OSD_STR_ID_ONLINE_MANUAL 0x084Au /* 2,122: 在线使用手册 / 線上手冊 / Online Manual */

#define S5_UI_FOURCC_SYS        0x53595335u /* "5SYS" */

#define S5_UI_PAGE_LEVEL_SUBPAGE  0u /* Standalone subpage pushed from S5_UI_SUBPAGE */
#define S5_UI_PAGE_LEVEL_L1       1u /* Left primary vertical rail tab (一级菜单) */
#define S5_UI_PAGE_LEVEL_L2       2u /* Left secondary vertical rail tab (二级菜单) */

typedef struct {
    uint8_t     used;
    int8_t      owner_slot;
    int8_t      parent_page; /* -1 for L1/subpage, or L1 handle for L2 */
    uint8_t     level;       /* S5_UI_PAGE_LEVEL_* */
    uint32_t    plugin_fourcc;
    const char *title;
} S5UiPageSlot;

typedef struct {
    uint8_t      used;
    int8_t       owner_slot;
    uint8_t      page_id;
    uint8_t      pad;
    uint32_t     last_check_ms;
    uint32_t     last_hash;
    uint8_t      has_hash;
    uint8_t      pad2[3];
    S5UiItemSpec spec;
} S5UiItemSlot;

typedef struct {
    uint8_t     used;
    int8_t      owner_slot;
    uint8_t     visible;
    uint8_t     pad;
    uint32_t    last_check_ms;
    S5UiHudSpec spec;
} S5UiHudSlot;

typedef struct {
    S5UiHandle page;
    uint32_t   cursor;
    uint32_t   scroll_top;
} S5UiNavFrame;

S5UiRuntimeState g_ui_state;

static S5UiPageSlot s_pages[S5_UI_MAX_PAGES];
static S5UiItemSlot s_items[S5_UI_MAX_ITEMS];
static S5UiHudSlot  s_huds[S5_UI_MAX_HUDS];
static S5UiNavFrame s_nav[S5_UI_NAV_DEPTH];

static int32_t  s_loading_owner = -1;
static uint32_t s_last_commit_ms = 0u;
#ifndef S5_HOST_TEST
static uint32_t s_poll_seq = 0u;
static uint32_t s_last_consumed_seq = 0u;
#endif

static char     s_toast_msg[S5_UI_TOAST_MAX];
static uint32_t s_toast_expire_ms = 0u;

static S5UiDialogView s_dialog;
static void          *s_dialog_ctx = 0;
static void         (*s_dialog_cb)(void *ctx, int32_t btn_idx) = 0;

static S5UiHandle     s_mgr_vis_ids[S5_UI_MAX_ITEMS];
static char           s_plg_dlg_msg[S5_UI_DIALOG_MSG_MAX];

/* Left-rail focus & selection state (L1 primary rail + optional L2 secondary rail + right list) */
static uint8_t        s_focus_zone = S5_UI_FOCUS_LIST;
static uint8_t        s_l1_sel     = 0u;
static uint8_t        s_l1_scroll  = 0u;
static uint8_t        s_l2_sel     = 0u;
static uint8_t        s_l2_scroll  = 0u;

#ifndef S5_HOST_TEST
/* Dynamic hook next pointers & IDs */
typedef void     (*online_manual_fn)(uint32_t mode, uint32_t flag);
typedef void     (*soft_key_fn)(uint32_t *ev);
typedef int      (*phys_gate_fn)(void);
typedef void     (*phys_disp_fn)(const uint32_t *pkt);
typedef uint32_t (*egl_swap_fn)(uint32_t dpy, uint32_t surf);
typedef const uint16_t *(*osd_get_str_fn)(uint32_t str_id);
typedef uint16_t (*osd_get_char_fn)(uint32_t str_id, uint32_t char_idx);

static online_manual_fn s_next_online_manual = 0;
static soft_key_fn      s_next_soft_key      = 0;
static phys_gate_fn     s_next_phys_gate     = 0;
static phys_disp_fn     s_next_phys_main     = 0;
static phys_disp_fn     s_next_phys_rep      = 0;
static phys_disp_fn     s_next_phys_alt      = 0;
static phys_disp_fn     s_next_phys_dial     = 0;
static egl_swap_fn      s_next_egl_swap      = 0;
static osd_get_str_fn   s_next_osd_get_str   = 0;
static osd_get_char_fn  s_next_osd_get_char  = 0;

static S5HookId s_hk_online_manual = S5_HOOK_INVALID_ID;
static S5HookId s_hk_soft_key      = S5_HOOK_INVALID_ID;
static S5HookId s_hk_phys_gate     = S5_HOOK_INVALID_ID;
static S5HookId s_hk_phys_main     = S5_HOOK_INVALID_ID;
static S5HookId s_hk_phys_rep      = S5_HOOK_INVALID_ID;
static S5HookId s_hk_phys_alt      = S5_HOOK_INVALID_ID;
static S5HookId s_hk_phys_dial     = S5_HOOK_INVALID_ID;
static S5HookId s_hk_egl_swap      = S5_HOOK_INVALID_ID;
static S5HookId s_hk_osd_get_str   = S5_HOOK_INVALID_ID;
static S5HookId s_hk_osd_get_char  = S5_HOOK_INVALID_ID;

/* UTF-16LE dynamic menu label (ZERO 20_osdover.bin NAND modification; reverts to stock if SD removed!) */
static const uint16_t k_menu_title_lumixtools[11] = {
    'L','u','m','i','x','T','o','o','l','s', 0
};
#endif

/* ========================= SMALL FREESTANDING HELPERS ========================= */

static void ui_strcpy_lim(char *dst, const char *src, uint32_t max_len) {
    if (!dst || max_len == 0u) return;
    if (!src) { dst[0] = '\0'; return; }
    uint32_t i = 0u;
    while (i + 1u < max_len && src[i]) {
        dst[i] = src[i];
        i++;
    }
    /* Avoid splitting a multi-byte UTF-8 character when truncated */
    if (src[i] != '\0' && i > 0u) {
        while (i > 0u && (((uint8_t)dst[i - 1u] & 0xC0u) == 0x80u))
            i--;
        if (i > 0u && ((uint8_t)dst[i - 1u] >= 0xC0u))
            i--;
    }
    dst[i] = '\0';
}

static void ui_strcat_lim(char *dst, const char *src, uint32_t max_len) {
    if (!dst || !src || max_len == 0u) return;
    uint32_t len = 0u;
    while (len < max_len && dst[len]) len++;
    if (len >= max_len) return;
    ui_strcpy_lim(dst + len, src, max_len - len);
}

static void ui_fmt_int(char *dst, uint32_t max_len, int32_t val) {
    if (!dst || max_len < 2u) return;
    char tmp[16];
    uint32_t k = 0u;
    uint32_t pos = 0u;
    uint32_t u;
    if (val < 0) {
        dst[pos++] = '-';
        u = (uint32_t)(-(val + 1)) + 1u;
    } else {
        u = (uint32_t)val;
    }
    if (u == 0u) {
        tmp[k++] = '0';
    } else {
        while (u > 0u && k < 12u) {
            tmp[k++] = (char)('0' + (u % 10u));
            u /= 10u;
        }
    }
    while (k > 0u && pos + 1u < max_len)
        dst[pos++] = tmp[--k];
    dst[pos] = '\0';
}

static uint32_t ui_fnv1a(uint32_t h, const uint8_t *data, uint32_t len) {
    for (uint32_t i = 0u; i < len; ++i) {
        h ^= data[i];
        h *= 16777619u;
    }
    return h;
}

static void ui_commit_now(int force) {
    if (!force) {
        uint32_t dt = g_ui_state.now_ms - s_last_commit_ms;
        if (s_last_commit_ms != 0u && dt < S5_UI_MIN_REFRESH_MS) {
            g_ui_state.dirty = 1u;
            return;
        }
    }
    g_ui_state.dirty = 0u;
    s_last_commit_ms = g_ui_state.now_ms;
    g_ui_state.total_commits++;
    s5_fw_commit_ui();
}

/* ========================= NAV & ITEM FILTERING ========================= */

static int ui_item_is_visible_slot(uint32_t idx) {
    if (idx >= S5_UI_MAX_ITEMS || !s_items[idx].used) return 0;
    if (s_items[idx].spec.is_visible)
        return s_items[idx].spec.is_visible(s_items[idx].spec.ctx) ? 1 : 0;
    return 1;
}

uint32_t s5_ui_collect_visible_items(S5UiHandle page, S5UiHandle *out_ids, uint32_t max_ids) {
    uint32_t n = 0u;
    if (page < 0 || (uint32_t)page >= S5_UI_MAX_PAGES || !s_pages[page].used)
        return 0u;
    for (uint32_t i = 0u; i < S5_UI_MAX_ITEMS && n < max_ids; ++i) {
        if (s_items[i].used && (S5UiHandle)s_items[i].page_id == page && ui_item_is_visible_slot(i)) {
            if (out_ids) out_ids[n] = (S5UiHandle)i;
            n++;
        }
    }
    return n;
}

static int ui_page_has_any_item(S5UiHandle page) {
    for (uint32_t i = 0u; i < S5_UI_MAX_ITEMS; ++i) {
        if (s_items[i].used && (S5UiHandle)s_items[i].page_id == page)
            return 1;
    }
    return 0;
}

static uint32_t ui_collect_l2_tabs(S5UiHandle l1_page, S5UiHandle *out_ids, uint32_t max_ids) {
    uint32_t n = 0u;
    if (l1_page < 0 || (uint32_t)l1_page >= S5_UI_MAX_PAGES || !s_pages[l1_page].used)
        return 0u;
    for (uint32_t p = 1u; p < S5_UI_MAX_PAGES && n < max_ids; ++p) {
        if (s_pages[p].used &&
            s_pages[p].level == S5_UI_PAGE_LEVEL_L2 &&
            s_pages[p].parent_page == (int8_t)l1_page) {
            if (out_ids) out_ids[n] = (S5UiHandle)p;
            n++;
        }
    }
    return n;
}

static uint32_t ui_collect_l1_tabs(S5UiHandle *out_ids, uint32_t max_ids) {
    uint32_t n = 0u;
    for (uint32_t p = 0u; p < S5_UI_MAX_PAGES && n < max_ids; ++p) {
        if (!s_pages[p].used || s_pages[p].level != S5_UI_PAGE_LEVEL_L1)
            continue;
        /* Legacy S5_UI_PAGE_ROOT (slot 0) only appears on the L1 rail if plugins registered items/L2 under it! */
        if (p == 0u && !ui_page_has_any_item(0) && ui_collect_l2_tabs(0, 0, 1u) == 0u)
            continue;
        if (out_ids) out_ids[n] = (S5UiHandle)p;
        n++;
    }
    return n;
}

static void ui_clamp_rail_scroll(uint8_t sel, uint32_t count, uint8_t *io_scroll) {
    if (count <= S5_UI_RAIL_ROWS_MAX) {
        *io_scroll = 0u;
        return;
    }
    if (sel < *io_scroll)
        *io_scroll = sel;
    if (sel >= *io_scroll + S5_UI_RAIL_ROWS_MAX)
        *io_scroll = (uint8_t)(sel - S5_UI_RAIL_ROWS_MAX + 1u);
    if ((uint32_t)*io_scroll + S5_UI_RAIL_ROWS_MAX > count)
        *io_scroll = (uint8_t)(count - S5_UI_RAIL_ROWS_MAX);
}

static void ui_clamp_nav_top(void) {
    if (g_ui_state.nav_depth == 0u) {
        g_ui_state.nav_depth = 1u;
        s_nav[0].page = S5_UI_PAGE_ROOT;
        s_nav[0].cursor = 0u;
        s_nav[0].scroll_top = 0u;
    }
    S5UiNavFrame *top = &s_nav[g_ui_state.nav_depth - 1u];
    uint32_t count = s5_ui_collect_visible_items(top->page, 0, S5_UI_MAX_ITEMS);
    if (count == 0u) {
        top->cursor = 0u;
        top->scroll_top = 0u;
        return;
    }
    if (top->cursor >= count)
        top->cursor = count - 1u;
    if (top->cursor < top->scroll_top)
        top->scroll_top = top->cursor;
    if (top->cursor >= top->scroll_top + S5_UI_ROWS_PER_PAGE)
        top->scroll_top = top->cursor - S5_UI_ROWS_PER_PAGE + 1u;
    if (count <= S5_UI_ROWS_PER_PAGE) {
        top->scroll_top = 0u;
    } else if (top->scroll_top + S5_UI_ROWS_PER_PAGE > count) {
        top->scroll_top = count - S5_UI_ROWS_PER_PAGE;
    }
}

static void ui_sync_active_content_page(int reset_list_cursor) {
    S5UiHandle l1_ids[S5_UI_MAX_PAGES];
    S5UiHandle l2_ids[S5_UI_MAX_PAGES];
    uint32_t l1_cnt = ui_collect_l1_tabs(l1_ids, S5_UI_MAX_PAGES);
    if (l1_cnt == 0u) {
        s_l1_sel = 0u; s_l1_scroll = 0u;
        s_l2_sel = 0u; s_l2_scroll = 0u;
        s_nav[0].page = S5_UI_PAGE_ROOT;
        if (reset_list_cursor) {
            g_ui_state.nav_depth = 1u;
            s_nav[0].cursor = 0u;
            s_nav[0].scroll_top = 0u;
        }
        ui_clamp_nav_top();
        return;
    }

    if (s_l1_sel >= l1_cnt) s_l1_sel = (uint8_t)(l1_cnt - 1u);
    ui_clamp_rail_scroll(s_l1_sel, l1_cnt, &s_l1_scroll);
    S5UiHandle active_l1 = l1_ids[s_l1_sel];

    uint32_t l2_cnt = ui_collect_l2_tabs(active_l1, l2_ids, S5_UI_MAX_PAGES);
    S5UiHandle content_page = active_l1;
    if (l2_cnt > 0u) {
        if (s_l2_sel >= l2_cnt) s_l2_sel = (uint8_t)(l2_cnt - 1u);
        ui_clamp_rail_scroll(s_l2_sel, l2_cnt, &s_l2_scroll);
        content_page = l2_ids[s_l2_sel];
    } else {
        s_l2_sel = 0u;
        s_l2_scroll = 0u;
        if (s_focus_zone == S5_UI_FOCUS_L2)
            s_focus_zone = S5_UI_FOCUS_L1;
    }

    s_nav[0].page = content_page;
    if (reset_list_cursor) {
        g_ui_state.nav_depth = 1u;
        s_nav[0].cursor = 0u;
        s_nav[0].scroll_top = 0u;
    }
    ui_clamp_nav_top();
}

/* ========================= VALUE FORMATTING & HASHING ========================= */

void s5_ui_format_item_value(S5UiHandle item, char *buf, uint32_t max_len, int *out_is_active) {
    if (out_is_active) *out_is_active = 0;
    if (!buf || max_len == 0u) return;
    buf[0] = '\0';
    if (item < 0 || (uint32_t)item >= S5_UI_MAX_ITEMS || !s_items[item].used) return;

    const S5UiItemSpec *sp = &s_items[item].spec;
    int32_t val = sp->get_val ? sp->get_val(sp->ctx) : 0;

    if (sp->format_val) {
        sp->format_val(sp->ctx, buf, max_len);
        if (out_is_active && (sp->flags & S5_UI_FLAG_HIGHLIGHT_ON) && val != 0)
            *out_is_active = 1;
        return;
    }

    switch (sp->kind) {
    case S5_UI_TOGGLE:
        ui_strcpy_lim(buf, val ? "开启" : "关闭", max_len);
        if (out_is_active && val != 0 && (sp->flags & S5_UI_FLAG_HIGHLIGHT_ON))
            *out_is_active = 1;
        break;
    case S5_UI_ENUM:
        if (sp->enum_labels && sp->enum_count > 0u) {
            uint32_t idx = (val >= 0 && (uint32_t)val < sp->enum_count) ? (uint32_t)val : 0u;
            ui_strcpy_lim(buf, sp->enum_labels[idx] ? sp->enum_labels[idx] : "", max_len);
            if (out_is_active && idx != 0u && (sp->flags & S5_UI_FLAG_HIGHLIGHT_ON))
                *out_is_active = 1;
        }
        break;
    case S5_UI_INT:
        ui_fmt_int(buf, max_len, val);
        if (sp->int_unit && sp->int_unit[0]) {
            ui_strcat_lim(buf, " ", max_len);
            ui_strcat_lim(buf, sp->int_unit, max_len);
        }
        if (out_is_active && val != 0 && (sp->flags & S5_UI_FLAG_HIGHLIGHT_ON))
            *out_is_active = 1;
        break;
    case S5_UI_ACTION:
        ui_strcpy_lim(buf, "执行", max_len);
        break;
    case S5_UI_SUBPAGE:
        buf[0] = '\0';
        break;
    case S5_UI_INFO:
        ui_fmt_int(buf, max_len, val);
        break;
    default:
        break;
    }
}

static uint32_t ui_compute_item_hash(S5UiHandle item) {
    char vbuf[S5_UI_VAL_TEXT_MAX];
    int active = 0;
    s5_ui_format_item_value(item, vbuf, sizeof(vbuf), &active);
    uint32_t h = 2166136261u;
    uint32_t len = 0u;
    while (vbuf[len]) len++;
    h = ui_fnv1a(h, (const uint8_t *)vbuf, len);
    uint8_t act_b = (uint8_t)active;
    h = ui_fnv1a(h, &act_b, 1u);
    return h;
}

/* ========================= PUBLIC REGISTRATION API ========================= */

void s5_ui_set_loading_owner(int32_t owner_slot) {
    s_loading_owner = owner_slot;
}

void s5_ui_rollback_owner(int32_t owner_slot) {
    if (owner_slot < 0) return;
    for (uint32_t i = 0u; i < S5_UI_MAX_ITEMS; ++i) {
        if (s_items[i].used && s_items[i].owner_slot == (int8_t)owner_slot) {
            s_items[i].used = 0u;
            if (g_ui_state.item_count > 0u) g_ui_state.item_count--;
        }
    }
    for (uint32_t p = 1u; p < S5_UI_MAX_PAGES; ++p) {
        if (s_pages[p].used && s_pages[p].owner_slot == (int8_t)owner_slot) {
            s_pages[p].used = 0u;
            if (g_ui_state.page_count > 0u) g_ui_state.page_count--;
        }
    }
    for (uint32_t h = 0u; h < S5_UI_MAX_HUDS; ++h) {
        if (s_huds[h].used && s_huds[h].owner_slot == (int8_t)owner_slot) {
            s_huds[h].used = 0u;
            s_huds[h].visible = 0u;
            if (g_ui_state.hud_count > 0u) g_ui_state.hud_count--;
        }
    }
    ui_clamp_nav_top();
}

static S5UiHandle ui_alloc_page_slot(const char *title, uint32_t plugin_fourcc, int8_t parent_page, uint8_t level) {
    if (!title || !title[0]) return S5_UI_INVALID_HANDLE;
    for (uint32_t p = 1u; p < S5_UI_MAX_PAGES; ++p) {
        if (!s_pages[p].used) {
            s_pages[p].used = 1u;
            s_pages[p].owner_slot = (int8_t)s_loading_owner;
            s_pages[p].parent_page = parent_page;
            s_pages[p].level = level;
            s_pages[p].plugin_fourcc = plugin_fourcc;
            s_pages[p].title = title;
            g_ui_state.page_count++;
            return (S5UiHandle)p;
        }
    }
    return S5_UI_INVALID_HANDLE;
}

S5UiHandle s5_ui_add_l1_tab(const char *title, uint32_t plugin_fourcc) {
    return ui_alloc_page_slot(title, plugin_fourcc, -1, S5_UI_PAGE_LEVEL_L1);
}

S5UiHandle s5_ui_add_l2_tab(S5UiHandle l1_tab, const char *title) {
    if (l1_tab < 0 || (uint32_t)l1_tab >= S5_UI_MAX_PAGES || !s_pages[l1_tab].used)
        return S5_UI_INVALID_HANDLE;
    if (s_pages[l1_tab].level != S5_UI_PAGE_LEVEL_L1)
        return S5_UI_INVALID_HANDLE;
    return ui_alloc_page_slot(title, s_pages[l1_tab].plugin_fourcc, (int8_t)l1_tab, S5_UI_PAGE_LEVEL_L2);
}

S5UiHandle s5_ui_create_page(const char *title, uint32_t plugin_fourcc) {
    return ui_alloc_page_slot(title, plugin_fourcc, -1, S5_UI_PAGE_LEVEL_SUBPAGE);
}

S5UiHandle s5_ui_register_item(S5UiHandle page, const S5UiItemSpec *spec) {
    if (!spec || !spec->label) return S5_UI_INVALID_HANDLE;
    if (page < 0 || (uint32_t)page >= S5_UI_MAX_PAGES || !s_pages[page].used)
        return S5_UI_INVALID_HANDLE;
    if (spec->kind > S5_UI_INFO) return S5_UI_INVALID_HANDLE;
    if (spec->kind == S5_UI_SUBPAGE) {
        if (spec->target_page <= 0 || (uint32_t)spec->target_page >= S5_UI_MAX_PAGES || !s_pages[spec->target_page].used)
            return S5_UI_INVALID_HANDLE;
    }

    for (uint32_t i = 0u; i < S5_UI_MAX_ITEMS; ++i) {
        if (!s_items[i].used) {
            s_items[i].used = 1u;
            s_items[i].owner_slot = (int8_t)s_loading_owner;
            s_items[i].page_id = (uint8_t)page;
            s_items[i].last_check_ms = 0u;
            s_items[i].last_hash = 0u;
            s_items[i].has_hash = 0u;
            s_items[i].spec = *spec;
            g_ui_state.item_count++;
            return (S5UiHandle)i;
        }
    }
    return S5_UI_INVALID_HANDLE;
}

int s5_ui_unregister_item(S5UiHandle item) {
    if (item < 0 || (uint32_t)item >= S5_UI_MAX_ITEMS || !s_items[item].used)
        return -1;
    s_items[item].used = 0u;
    if (g_ui_state.item_count > 0u) g_ui_state.item_count--;
    ui_clamp_nav_top();
    if (g_ui_state.visible)
        s5_ui_invalidate();
    return 0;
}

S5UiHandle s5_ui_register_hud(const S5UiHudSpec *spec) {
    if (!spec || !spec->on_render) return S5_UI_INVALID_HANDLE;
    for (uint32_t h = 0u; h < S5_UI_MAX_HUDS; ++h) {
        if (!s_huds[h].used) {
            s_huds[h].used = 1u;
            s_huds[h].owner_slot = (int8_t)s_loading_owner;
            s_huds[h].visible = 0u;
            s_huds[h].last_check_ms = 0u;
            s_huds[h].spec = *spec;
            g_ui_state.hud_count++;
            return (S5UiHandle)h;
        }
    }
    return S5_UI_INVALID_HANDLE;
}

int s5_ui_set_hud_visible(S5UiHandle hud, int visible) {
    if (hud < 0 || (uint32_t)hud >= S5_UI_MAX_HUDS || !s_huds[hud].used)
        return -1;
    s_huds[hud].visible = visible ? 1u : 0u;
    ui_commit_now(1);
    return 0;
}

void s5_ui_invalidate(void) {
    if (!g_ui_state.visible && !g_ui_state.dialog_open && !s5_ui_has_active_huds())
        return;
    ui_commit_now(0);
}

void s5_ui_mark_cfg_dirty(void) {
    g_ui_state.cfg_status = S5_UI_CFG_DIRTY;
}

void s5_ui_toast(const char *utf8_msg, uint16_t duration_ms) {
    if (!utf8_msg || !utf8_msg[0]) {
        s_toast_msg[0] = '\0';
        s_toast_expire_ms = 0u;
        return;
    }
    ui_strcpy_lim(s_toast_msg, utf8_msg, sizeof(s_toast_msg));
    uint32_t dur = (duration_ms < 200u) ? 200u : (uint32_t)duration_ms;
    s_toast_expire_ms = g_ui_state.now_ms + dur;
    if (g_ui_state.visible || g_ui_state.dialog_open || s5_ui_has_active_huds())
        ui_commit_now(1);
}

int s5_ui_show_dialog(const S5UiDialogSpec *spec) {
    if (!spec) return -1;
    uint8_t *p = (uint8_t *)&s_dialog;
    for (uint32_t i = 0u; i < sizeof(s_dialog); ++i) p[i] = 0u;

    ui_strcpy_lim(s_dialog.title, (spec->title && spec->title[0]) ? spec->title : "提示", sizeof(s_dialog.title));
    ui_strcpy_lim(s_dialog.message, spec->message ? spec->message : "", sizeof(s_dialog.message));

    if (spec->btn_right && spec->btn_right[0]) {
        s_dialog.btn_count = 2u;
        ui_strcpy_lim(s_dialog.btn_labels[0],
                      (spec->btn_left && spec->btn_left[0]) ? spec->btn_left : "取消",
                      sizeof(s_dialog.btn_labels[0]));
        ui_strcpy_lim(s_dialog.btn_labels[1], spec->btn_right, sizeof(s_dialog.btn_labels[1]));
        s_dialog.focus_btn = (spec->default_btn != 0u) ? 1u : 0u;
    } else {
        s_dialog.btn_count = 1u;
        ui_strcpy_lim(s_dialog.btn_labels[0],
                      (spec->btn_left && spec->btn_left[0]) ? spec->btn_left : "确定",
                      sizeof(s_dialog.btn_labels[0]));
        s_dialog.focus_btn = 0u;
    }

    s_dialog.active = 1u;
    s_dialog_ctx = spec->ctx;
    s_dialog_cb  = spec->on_result;
    g_ui_state.dialog_open = 1u;
    ui_commit_now(1);
    return 0;
}

void s5_ui_close_dialog(void) {
    if (!s_dialog.active && !g_ui_state.dialog_open) return;
    s_dialog.active = 0u;
    s_dialog_ctx = 0;
    s_dialog_cb = 0;
    g_ui_state.dialog_open = 0u;
    ui_commit_now(1);
}

int s5_ui_is_dialog_open(void) {
    return (s_dialog.active || g_ui_state.dialog_open) ? 1 : 0;
}

int s5_ui_is_open(void) {
    return g_ui_state.visible ? 1 : 0;
}

void s5_ui_open(S5UiHandle page) {
    S5UiHandle l1_ids[S5_UI_MAX_PAGES];
    S5UiHandle l2_ids[S5_UI_MAX_PAGES];
    uint32_t l1_cnt = ui_collect_l1_tabs(l1_ids, S5_UI_MAX_PAGES);

    s_l1_sel = 0u; s_l1_scroll = 0u;
    s_l2_sel = 0u; s_l2_scroll = 0u;
    g_ui_state.nav_depth = 1u;

    if (page > 0 && (uint32_t)page < S5_UI_MAX_PAGES && s_pages[page].used) {
        if (s_pages[page].level == S5_UI_PAGE_LEVEL_L1) {
            for (uint32_t i = 0u; i < l1_cnt; ++i) {
                if (l1_ids[i] == page) { s_l1_sel = (uint8_t)i; break; }
            }
        } else if (s_pages[page].level == S5_UI_PAGE_LEVEL_L2) {
            S5UiHandle parent = (S5UiHandle)s_pages[page].parent_page;
            for (uint32_t i = 0u; i < l1_cnt; ++i) {
                if (l1_ids[i] == parent) { s_l1_sel = (uint8_t)i; break; }
            }
            uint32_t l2_cnt = ui_collect_l2_tabs(parent, l2_ids, S5_UI_MAX_PAGES);
            for (uint32_t j = 0u; j < l2_cnt; ++j) {
                if (l2_ids[j] == page) { s_l2_sel = (uint8_t)j; break; }
            }
        }
    }

    ui_sync_active_content_page(1);
    if (page > 0 && (uint32_t)page < S5_UI_MAX_PAGES && s_pages[page].used &&
        s_pages[page].level == S5_UI_PAGE_LEVEL_SUBPAGE) {
        g_ui_state.nav_depth = 2u;
        s_nav[1].page = page;
        s_nav[1].cursor = 0u;
        s_nav[1].scroll_top = 0u;
        ui_clamp_nav_top();
    }

    uint32_t item_cnt = s5_ui_collect_visible_items(s_nav[g_ui_state.nav_depth - 1u].page, 0, S5_UI_MAX_ITEMS);
    if (item_cnt > 0u) {
        s_focus_zone = S5_UI_FOCUS_LIST;
    } else if (l1_cnt > 0u && ui_collect_l2_tabs(l1_ids[s_l1_sel], 0, 1u) > 0u) {
        s_focus_zone = S5_UI_FOCUS_L2;
    } else {
        s_focus_zone = S5_UI_FOCUS_L1;
    }

    g_ui_state.open_count++;
    g_ui_state.visible = 1u;
    ui_commit_now(1);
}

void s5_ui_close(int save_cfg) {
    s_dialog.active = 0u;
    s_dialog_ctx = 0;
    s_dialog_cb = 0;
    g_ui_state.dialog_open = 0u;
    if (save_cfg && (g_ui_state.cfg_status == S5_UI_CFG_DIRTY || g_kv_state.dirty != 0u))
        (void)s5_ui_cfg_save();
    g_ui_state.visible = 0u;
    ui_commit_now(1);
}

/* ========================= INTERACTION & NAVIGATION ========================= */

static void ui_adjust_item(S5UiHandle item, int dir, int is_set) {
    if (item < 0 || (uint32_t)item >= S5_UI_MAX_ITEMS || !s_items[item].used) return;
    S5UiItemSpec *sp = &s_items[item].spec;
    if (sp->flags & S5_UI_FLAG_DISABLED) return;

    switch (sp->kind) {
    case S5_UI_TOGGLE: {
        int32_t cur = sp->get_val ? sp->get_val(sp->ctx) : 0;
        int32_t nv = cur ? 0 : 1;
        if (sp->set_val) sp->set_val(sp->ctx, nv);
        if (sp->flags & S5_UI_FLAG_PERSIST) g_ui_state.cfg_status = S5_UI_CFG_DIRTY;
        break;
    }
    case S5_UI_ENUM: {
        if (sp->enum_count == 0u) break;
        int32_t cur = sp->get_val ? sp->get_val(sp->ctx) : 0;
        int32_t cnt = (int32_t)sp->enum_count;
        int32_t nv = cur + ((dir < 0) ? -1 : 1);
        if (nv < 0) nv = cnt - 1;
        if (nv >= cnt) nv = 0;
        if (sp->set_val) sp->set_val(sp->ctx, nv);
        if (sp->flags & S5_UI_FLAG_PERSIST) g_ui_state.cfg_status = S5_UI_CFG_DIRTY;
        break;
    }
    case S5_UI_INT: {
        int32_t cur = sp->get_val ? sp->get_val(sp->ctx) : (int32_t)sp->int_min;
        int32_t step = is_set
            ? ((sp->int_fast_step > 0) ? (int32_t)sp->int_fast_step : 10)
            : ((sp->int_step > 0) ? (int32_t)sp->int_step : 1);
        int32_t nv = cur + ((dir < 0) ? -step : step);
        if (is_set && dir > 0 && cur >= (int32_t)sp->int_max)
            nv = (int32_t)sp->int_min;
        else if (nv < (int32_t)sp->int_min)
            nv = (int32_t)sp->int_min;
        else if (nv > (int32_t)sp->int_max)
            nv = (int32_t)sp->int_max;
        if (sp->set_val) sp->set_val(sp->ctx, nv);
        if (sp->flags & S5_UI_FLAG_PERSIST) g_ui_state.cfg_status = S5_UI_CFG_DIRTY;
        break;
    }
    case S5_UI_ACTION:
        if (is_set && sp->on_action)
            sp->on_action(sp->ctx);
        break;
    case S5_UI_SUBPAGE:
        if ((is_set || dir > 0) && g_ui_state.nav_depth < S5_UI_NAV_DEPTH) {
            S5UiNavFrame *nf = &s_nav[g_ui_state.nav_depth++];
            nf->page = sp->target_page;
            nf->cursor = 0u;
            nf->scroll_top = 0u;
            ui_clamp_nav_top();
        }
        break;
    case S5_UI_INFO:
    default:
        break;
    }
}

void s5_ui_reset_defaults(void) {
    for (uint32_t i = 0u; i < S5_UI_MAX_ITEMS; ++i) {
        if (!s_items[i].used || !s_items[i].spec.set_val) continue;
        S5UiItemSpec *sp = &s_items[i].spec;
        if (!(sp->flags & S5_UI_FLAG_PERSIST)) continue;
        if (sp->kind == S5_UI_TOGGLE || sp->kind == S5_UI_ENUM)
            sp->set_val(sp->ctx, 0);
        else if (sp->kind == S5_UI_INT)
            sp->set_val(sp->ctx, (int32_t)sp->int_min);
    }
    g_ui_state.cfg_status = S5_UI_CFG_DIRTY;
    s5_ui_toast("已恢复默认", 1200u);
}

int s5_ui_handle_key(uint32_t key) {
    /* 0. Active Modal Dialog captures ALL keys exclusively until dismissed! */
    if (s_dialog.active) {
        g_ui_state.key_events++;
        if (s_dialog.btn_count == 2u &&
            (key == S5_UI_KEY_LEFT   || key == S5_UI_KEY_RIGHT ||
             key == S5_UI_KEY_UP     || key == S5_UI_KEY_DOWN  ||
             key == S5_UI_KEY_DIAL_L || key == S5_UI_KEY_DIAL_R)) {
            s_dialog.focus_btn = s_dialog.focus_btn ? 0u : 1u;
            ui_commit_now(1);
            return 1;
        }
        if (key == S5_UI_KEY_SET || key == S5_UI_KEY_CENTER) {
            int32_t chosen = (int32_t)s_dialog.focus_btn;
            void (*cb)(void *, int32_t) = s_dialog_cb;
            void *ctx = s_dialog_ctx;
            s_dialog.active = 0u;
            s_dialog_ctx = 0;
            s_dialog_cb = 0;
            g_ui_state.dialog_open = 0u;
            if (cb) cb(ctx, chosen);
            ui_commit_now(1);
            return 1;
        }
        if (key == S5_UI_KEY_Q_MENU || key == S5_UI_KEY_PLAY) {
            void (*cb)(void *, int32_t) = s_dialog_cb;
            void *ctx = s_dialog_ctx;
            s_dialog.active = 0u;
            s_dialog_ctx = 0;
            s_dialog_cb = 0;
            g_ui_state.dialog_open = 0u;
            if (cb) cb(ctx, -1);
            ui_commit_now(1);
            return 1;
        }
        return 1;
    }

    /* 1. If control panel is closed, let active HUDs inspect the key first */
    if (!g_ui_state.visible) {
        for (uint32_t h = 0u; h < S5_UI_MAX_HUDS; ++h) {
            if (s_huds[h].used && s_huds[h].visible && s_huds[h].spec.on_key) {
                if (s_huds[h].spec.on_key(s_huds[h].spec.ctx, key)) {
                    g_ui_state.key_events++;
                    ui_commit_now(1);
                    return 1;
                }
            }
        }
        return 0;
    }

    g_ui_state.key_events++;
    ui_sync_active_content_page(0);

    S5UiHandle l1_ids[S5_UI_MAX_PAGES];
    S5UiHandle l2_ids[S5_UI_MAX_PAGES];
    uint32_t l1_cnt = ui_collect_l1_tabs(l1_ids, S5_UI_MAX_PAGES);
    S5UiHandle active_l1 = (l1_cnt > 0u) ? l1_ids[s_l1_sel] : S5_UI_PAGE_ROOT;
    uint32_t l2_cnt = ui_collect_l2_tabs(active_l1, l2_ids, S5_UI_MAX_PAGES);

    /* 2. Left Primary Vertical Rail (一级菜单) */
    if (s_focus_zone == S5_UI_FOCUS_L1) {
        if ((key == S5_UI_KEY_UP || key == S5_UI_KEY_DIAL_L) && l1_cnt > 0u) {
            s_l1_sel = (s_l1_sel == 0u) ? (uint8_t)(l1_cnt - 1u) : (uint8_t)(s_l1_sel - 1u);
            s_l2_sel = 0u;
            ui_sync_active_content_page(1);
        } else if ((key == S5_UI_KEY_DOWN || key == S5_UI_KEY_DIAL_R) && l1_cnt > 0u) {
            s_l1_sel = (uint8_t)((s_l1_sel + 1u >= l1_cnt) ? 0u : (s_l1_sel + 1u));
            s_l2_sel = 0u;
            ui_sync_active_content_page(1);
        } else if (key == S5_UI_KEY_RIGHT || key == S5_UI_KEY_SET || key == S5_UI_KEY_CENTER) {
            if (l2_cnt > 0u) {
                s_focus_zone = S5_UI_FOCUS_L2;
            } else if (s5_ui_collect_visible_items(s_nav[0].page, 0, S5_UI_MAX_ITEMS) > 0u) {
                s_focus_zone = S5_UI_FOCUS_LIST;
            }
        } else if (key == S5_UI_KEY_DISP) {
            s5_ui_reset_defaults();
        } else if (key == S5_UI_KEY_Q_MENU || key == S5_UI_KEY_PLAY) {
            s5_ui_close(1);
            return 1;
        }
        ui_commit_now(1);
        return 1;
    }

    /* 3. Left Secondary Vertical Rail (二级菜单) */
    if (s_focus_zone == S5_UI_FOCUS_L2) {
        if ((key == S5_UI_KEY_UP || key == S5_UI_KEY_DIAL_L) && l2_cnt > 0u) {
            s_l2_sel = (s_l2_sel == 0u) ? (uint8_t)(l2_cnt - 1u) : (uint8_t)(s_l2_sel - 1u);
            ui_sync_active_content_page(1);
        } else if ((key == S5_UI_KEY_DOWN || key == S5_UI_KEY_DIAL_R) && l2_cnt > 0u) {
            s_l2_sel = (uint8_t)((s_l2_sel + 1u >= l2_cnt) ? 0u : (s_l2_sel + 1u));
            ui_sync_active_content_page(1);
        } else if (key == S5_UI_KEY_RIGHT || key == S5_UI_KEY_SET || key == S5_UI_KEY_CENTER) {
            if (s5_ui_collect_visible_items(s_nav[0].page, 0, S5_UI_MAX_ITEMS) > 0u)
                s_focus_zone = S5_UI_FOCUS_LIST;
        } else if (key == S5_UI_KEY_LEFT) {
            s_focus_zone = S5_UI_FOCUS_L1;
        } else if (key == S5_UI_KEY_DISP) {
            s5_ui_reset_defaults();
        } else if (key == S5_UI_KEY_Q_MENU || key == S5_UI_KEY_PLAY) {
            s5_ui_close(1);
            return 1;
        }
        ui_commit_now(1);
        return 1;
    }

    /* 4. Right Content List (右侧详细菜单)
     *    - UP / DOWN    : move cursor within current detail list
     *    - LEFT         : pop subpage -> or return to L2 (if present) -> or return to L1
     *    - RIGHT        : enter S5_UI_SUBPAGE ONLY (pure hierarchy navigation; never mutates values!)
     *    - SET / CENTER : activate / toggle / cycle / step / enter subpage
     *    - DIAL_L / R   : fine step -1 / +1 on TOGGLE / ENUM / INT */
    S5UiNavFrame *top = &s_nav[g_ui_state.nav_depth - 1u];
    uint32_t count = s5_ui_collect_visible_items(top->page, s_mgr_vis_ids, S5_UI_MAX_ITEMS);

    if (key == S5_UI_KEY_UP && count > 0u) {
        top->cursor = (top->cursor == 0u) ? (count - 1u) : (top->cursor - 1u);
        ui_clamp_nav_top();
    } else if (key == S5_UI_KEY_DOWN && count > 0u) {
        top->cursor = (top->cursor + 1u >= count) ? 0u : (top->cursor + 1u);
        ui_clamp_nav_top();
    } else if (key == S5_UI_KEY_LEFT) {
        if (g_ui_state.nav_depth > 1u) {
            g_ui_state.nav_depth--;
            ui_clamp_nav_top();
        } else if (l2_cnt > 0u) {
            s_focus_zone = S5_UI_FOCUS_L2;
        } else {
            s_focus_zone = S5_UI_FOCUS_L1;
        }
    } else if (key == S5_UI_KEY_RIGHT && count > 0u) {
        S5UiHandle cur_id = s_mgr_vis_ids[top->cursor];
        if (s_items[cur_id].spec.kind == S5_UI_SUBPAGE)
            ui_adjust_item(cur_id, +1, 0);
    } else if (key == S5_UI_KEY_DIAL_L && count > 0u) {
        ui_adjust_item(s_mgr_vis_ids[top->cursor], -1, 0);
    } else if (key == S5_UI_KEY_DIAL_R && count > 0u) {
        ui_adjust_item(s_mgr_vis_ids[top->cursor], +1, 0);
    } else if ((key == S5_UI_KEY_SET || key == S5_UI_KEY_CENTER) && count > 0u) {
        ui_adjust_item(s_mgr_vis_ids[top->cursor], +1, 1);
    } else if (key == S5_UI_KEY_DISP) {
        s5_ui_reset_defaults();
    } else if (key == S5_UI_KEY_Q_MENU || key == S5_UI_KEY_PLAY) {
        if (g_ui_state.nav_depth > 1u) {
            g_ui_state.nav_depth--;
            ui_clamp_nav_top();
        } else {
            s5_ui_close(1);
            return 1;
        }
    }

    /* Update live hash snapshot after user mutation so next ticker doesn't double-draw */
    top = &s_nav[g_ui_state.nav_depth - 1u];
    count = s5_ui_collect_visible_items(top->page, s_mgr_vis_ids, S5_UI_MAX_ITEMS);
    if (s_focus_zone == S5_UI_FOCUS_LIST && count > 0u && top->cursor < count) {
        S5UiHandle cur_id = s_mgr_vis_ids[top->cursor];
        if (s_items[cur_id].spec.flags & S5_UI_FLAG_LIVE) {
            s_items[cur_id].last_hash = ui_compute_item_hash(cur_id);
            s_items[cur_id].has_hash = 1u;
            s_items[cur_id].last_check_ms = g_ui_state.now_ms;
        }
    }

    ui_commit_now(1);
    return 1;
}

/* ========================= L3 PERIODIC LIVE TICKER ========================= */

void s5_ui_on_poll_tick(uint32_t elapsed_ms) {
    if (elapsed_ms == 0u) elapsed_ms = S5_UI_POLL_TICK_MS;
    g_ui_state.now_ms += elapsed_ms;

    int need_redraw = 0;

    /* 1. Toast expiration check */
    if (s_toast_msg[0] && s_toast_expire_ms != 0u && g_ui_state.now_ms >= s_toast_expire_ms) {
        s_toast_msg[0] = '\0';
        s_toast_expire_ms = 0u;
        need_redraw = 1;
    }

    /* 2. Pending throttled L2 ui_invalidate() flush */
    if (g_ui_state.dirty && (g_ui_state.now_ms - s_last_commit_ms >= S5_UI_MIN_REFRESH_MS)) {
        need_redraw = 1;
    }

    /* 3. Visible L3 S5_UI_FLAG_LIVE items with FNV-1a dirty-diff suppression */
    if (g_ui_state.visible) {
        ui_clamp_nav_top();
        S5UiNavFrame *top = &s_nav[g_ui_state.nav_depth - 1u];
        uint32_t count = s5_ui_collect_visible_items(top->page, s_mgr_vis_ids, S5_UI_MAX_ITEMS);
        uint32_t end_row = top->scroll_top + S5_UI_ROWS_PER_PAGE;
        if (end_row > count) end_row = count;

        for (uint32_t r = top->scroll_top; r < end_row; ++r) {
            S5UiHandle id = s_mgr_vis_ids[r];
            S5UiItemSlot *slot = &s_items[id];
            if (!(slot->spec.flags & S5_UI_FLAG_LIVE)) continue;
            uint32_t period = slot->spec.refresh_ms;
            if (period == 0u) period = S5_UI_DEFAULT_REFRESH_MS;
            if (period < S5_UI_MIN_REFRESH_MS) period = S5_UI_MIN_REFRESH_MS;
            if (slot->has_hash && (g_ui_state.now_ms - slot->last_check_ms) < period)
                continue;

            slot->last_check_ms = g_ui_state.now_ms;
            g_ui_state.live_tick_checks++;
            uint32_t h = ui_compute_item_hash(id);
            if (!slot->has_hash || h != slot->last_hash) {
                slot->last_hash = h;
                slot->has_hash = 1u;
                g_ui_state.live_diff_redraws++;
                need_redraw = 1;
            } else {
                g_ui_state.live_skipped_nochange++;
            }
        }
    }

    /* 4. Active HUD periodic refresh */
    for (uint32_t h = 0u; h < S5_UI_MAX_HUDS; ++h) {
        if (!s_huds[h].used || !s_huds[h].visible || s_huds[h].spec.refresh_ms == 0u)
            continue;
        uint32_t period = s_huds[h].spec.refresh_ms;
        if (period < S5_UI_MIN_REFRESH_MS) period = S5_UI_MIN_REFRESH_MS;
        if ((g_ui_state.now_ms - s_huds[h].last_check_ms) >= period) {
            s_huds[h].last_check_ms = g_ui_state.now_ms;
            need_redraw = 1;
        }
    }

    if (need_redraw)
        ui_commit_now(0);
}

/* ========================= UNIFIED KV CONFIG PERSISTENCE ========================= */

static S5KvHandle ui_item_kv_handle(const S5UiItemSlot *slot) {
    if (slot->owner_slot >= 0 && (uint32_t)slot->owner_slot < g_plugin_ledger.listed_count)
        return s5_kv_open_internal(g_plugin_ledger.records[slot->owner_slot].name, 0u);
    return s5_kv_open_internal(S5_KV_SYS_MOD_NAME, 1u);
}

static void ui_item_kv_key(uint16_t item_id, char *buf, uint32_t cap) {
    ui_strcpy_lim(buf, "_ui.", cap);
    char nbuf[12];
    ui_fmt_int(nbuf, sizeof(nbuf), (int32_t)item_id);
    ui_strcat_lim(buf, nbuf, cap);
}

int s5_ui_cfg_save(void) {
    uint32_t rec_cnt = 0u;
    for (uint32_t i = 0u; i < S5_UI_MAX_ITEMS; ++i) {
        if (!s_items[i].used) continue;
        const S5UiItemSpec *sp = &s_items[i].spec;
        if (!(sp->flags & S5_UI_FLAG_PERSIST) || !sp->get_val) continue;

        S5KvHandle h = ui_item_kv_handle(&s_items[i]);
        if (h == S5_KV_INVALID_HANDLE) continue;
        char key[20];
        ui_item_kv_key(sp->item_id, key, sizeof(key));
        if (s5_kv_set_i32(h, key, sp->get_val(sp->ctx)) == S5_KV_OK)
            rec_cnt++;
    }

    if (s5_kv_flush() == S5_KV_OK) {
        g_ui_state.cfg_status = S5_UI_CFG_SAVED;
        g_ui_state.cfg_saved_records = rec_cnt;
        return (int)rec_cnt;
    }
    g_ui_state.cfg_status = S5_UI_CFG_NO_SD;
    return -1;
}

int s5_ui_cfg_load(void) {
    if (g_kv_state.entry_count == 0u) {
        g_ui_state.cfg_status = S5_UI_CFG_DEFAULT;
        g_ui_state.cfg_loaded_records = 0u;
        return 0;
    }

    uint32_t applied = 0u;
    for (uint32_t i = 0u; i < S5_UI_MAX_ITEMS; ++i) {
        if (!s_items[i].used) continue;
        S5UiItemSpec *sp = &s_items[i].spec;
        if (!(sp->flags & S5_UI_FLAG_PERSIST) || !sp->set_val) continue;

        S5KvHandle h = ui_item_kv_handle(&s_items[i]);
        if (h == S5_KV_INVALID_HANDLE) continue;
        char key[20];
        ui_item_kv_key(sp->item_id, key, sizeof(key));
        int32_t val = 0;
        if (s5_kv_get_i32(h, key, &val) == S5_KV_OK) {
            sp->set_val(sp->ctx, val);
            applied++;
        }
    }

    g_ui_state.cfg_status = (applied > 0u || g_kv_state.load_ok_slots != 0u)
                              ? S5_UI_CFG_LOADED : S5_UI_CFG_DEFAULT;
    g_ui_state.cfg_loaded_records = applied;
    return (int)applied;
}

/* ========================= BOOT FINALIZATION & GLOBAL SETTINGS ========================= */

static void ui_append_hex8(char *dst, uint32_t max_len, uint32_t v) {
    static const char HEX[16] = "0123456789ABCDEF";
    char tmp[11];
    tmp[0] = '0';
    tmp[1] = 'x';
    for (uint32_t i = 0u; i < 8u; ++i)
        tmp[2u + i] = HEX[(v >> (28u - i * 4u)) & 0xFu];
    tmp[10] = '\0';
    ui_strcat_lim(dst, tmp, max_len);
}

static const char *ui_plg_status_text(uint8_t status) {
    switch (status) {
    case S5_PLG_OK:        return "已启用";
    case S5_PLG_ERR_OPEN:  return "失败:未找到";
    case S5_PLG_ERR_HDR:   return "失败:格式错";
    case S5_PLG_ERR_CRC:   return "失败:CRC错";
    case S5_PLG_ERR_OOM:   return "失败:内存满";
    case S5_PLG_ERR_RELOC: return "失败:重定位";
    case S5_PLG_ERR_INIT:  return "失败:初始化";
    default:               return "失败:未知";
    }
}

static void ui_sys_fmt_global_summary(void *ctx, char *buf, uint32_t max_len) {
    (void)ctx;
    ui_fmt_int(buf, max_len, (int32_t)g_plugin_ledger.loaded_count);
    ui_strcat_lim(buf, " 个插件", max_len);
}

static int32_t ui_sys_get_plg_ok(void *ctx) {
    const S5PluginRecord *rec = (const S5PluginRecord *)ctx;
    return (rec && rec->status == S5_PLG_OK) ? 1 : 0;
}

static void ui_sys_fmt_plg_status(void *ctx, char *buf, uint32_t max_len) {
    const S5PluginRecord *rec = (const S5PluginRecord *)ctx;
    ui_strcpy_lim(buf, rec ? ui_plg_status_text(rec->status) : "未知", max_len);
}

static void ui_sys_fmt_no_plg(void *ctx, char *buf, uint32_t max_len) {
    (void)ctx;
    ui_strcpy_lim(buf, g_plugin_ledger.list_found ? "清单为空" : "无 LIST.TXT", max_len);
}

static void ui_sys_on_plg_detail(void *ctx) {
    const S5PluginRecord *rec = (const S5PluginRecord *)ctx;
    if (!rec) return;

    char nbuf[16];
    s_plg_dlg_msg[0] = '\0';
    ui_strcat_lim(s_plg_dlg_msg, "状态: ", sizeof(s_plg_dlg_msg));
    ui_strcat_lim(s_plg_dlg_msg, ui_plg_status_text(rec->status), sizeof(s_plg_dlg_msg));

    if (rec->status == S5_PLG_OK) {
        ui_strcat_lim(s_plg_dlg_msg, "\n代码: ", sizeof(s_plg_dlg_msg));
        ui_fmt_int(nbuf, sizeof(nbuf), (int32_t)rec->payload_size);
        ui_strcat_lim(s_plg_dlg_msg, nbuf, sizeof(s_plg_dlg_msg));
        ui_strcat_lim(s_plg_dlg_msg, " B  数据: ", sizeof(s_plg_dlg_msg));
        ui_fmt_int(nbuf, sizeof(nbuf), (int32_t)rec->bss_size);
        ui_strcat_lim(s_plg_dlg_msg, nbuf, sizeof(s_plg_dlg_msg));
        ui_strcat_lim(s_plg_dlg_msg, " B\n基址: ", sizeof(s_plg_dlg_msg));
        ui_append_hex8(s_plg_dlg_msg, sizeof(s_plg_dlg_msg), rec->load_base);
    } else {
        ui_strcat_lim(s_plg_dlg_msg, "\n错误码: ", sizeof(s_plg_dlg_msg));
        ui_fmt_int(nbuf, sizeof(nbuf), (int32_t)rec->status);
        ui_strcat_lim(s_plg_dlg_msg, nbuf, sizeof(s_plg_dlg_msg));
        ui_strcat_lim(s_plg_dlg_msg, "  返回: ", sizeof(s_plg_dlg_msg));
        ui_fmt_int(nbuf, sizeof(nbuf), rec->init_rc);
        ui_strcat_lim(s_plg_dlg_msg, nbuf, sizeof(s_plg_dlg_msg));
        ui_strcat_lim(s_plg_dlg_msg, "\n请检查 MODS\\LIST.TXT", sizeof(s_plg_dlg_msg));
    }

    S5UiDialogSpec dlg;
    uint8_t *dp = (uint8_t *)&dlg;
    for (uint32_t i = 0u; i < sizeof(dlg); ++i) dp[i] = 0u;
    dlg.title    = rec->name;
    dlg.message  = s_plg_dlg_msg;
    dlg.btn_left = "确定";
    (void)s5_ui_show_dialog(&dlg);
}

static void ui_sys_on_save_cfg(void *ctx) {
    (void)ctx;
    if (s5_ui_cfg_save() >= 0)
        s5_ui_toast("配置已保存到 SD 卡", 1500u);
    else
        s5_ui_toast("保存失败：无 SD 卡", 1500u);
}

static void ui_sys_reset_confirm_cb(void *ctx, int32_t btn_idx) {
    (void)ctx;
    if (btn_idx == 1)
        s5_ui_reset_defaults();
}

static void ui_sys_on_reset_defaults(void *ctx) {
    (void)ctx;
    static const S5UiDialogSpec dlg = {
        .title       = "恢复默认设置",
        .message     = "确定将所有插件的设置\n恢复为默认值吗？",
        .btn_left    = "取消",
        .btn_right   = "确认",
        .default_btn = 0u,
        .on_result   = ui_sys_reset_confirm_cb,
    };
    (void)s5_ui_show_dialog(&dlg);
}

void s5_ui_finalize_boot(void) {
    s5_ui_set_loading_owner(-1);

    /* Built-in Left-Rail L1 Tab: "全局设置"
     *   - L2 Tab 1: "插件列表" (lists every enabled/listed plugin in LIST.TXT; SET pops detail dialog)
     *   - L2 Tab 2: "配置管理" (save config / reset defaults / plugin count summary)
     * Each plugin independently decides whether to create L1-only tabs, L1+L2 tabs, or no UI at all. */
    S5UiHandle l1_global = s5_ui_add_l1_tab("全局设置", S5_UI_FOURCC_SYS);
    if (l1_global >= 0) {
        S5UiHandle l2_plgs = s5_ui_add_l2_tab(l1_global, "插件列表");
        if (l2_plgs >= 0) {
            if (g_plugin_ledger.listed_count == 0u) {
                static const S5UiItemSpec no_plg = {
                    .plugin_fourcc = S5_UI_FOURCC_SYS,
                    .item_id       = 0xF100u,
                    .kind          = S5_UI_INFO,
                    .label         = "当前无已启用插件",
                    .format_val    = ui_sys_fmt_no_plg,
                };
                (void)s5_ui_register_item(l2_plgs, &no_plg);
            } else {
                for (uint32_t i = 0u; i < g_plugin_ledger.listed_count && i < S5_PLUGIN_MAX_COUNT; ++i) {
                    S5PluginRecord *rec = &g_plugin_ledger.records[i];
                    S5UiItemSpec plg_row;
                    uint8_t *rp = (uint8_t *)&plg_row;
                    for (uint32_t k = 0u; k < sizeof(plg_row); ++k) rp[k] = 0u;
                    plg_row.plugin_fourcc = S5_UI_FOURCC_SYS;
                    plg_row.item_id       = (uint16_t)(0xF100u + i);
                    plg_row.kind          = S5_UI_ACTION;
                    plg_row.flags         = (rec->status == S5_PLG_OK) ? S5_UI_FLAG_HIGHLIGHT_ON : S5_UI_FLAG_NONE;
                    plg_row.label         = rec->name;
                    plg_row.ctx           = (void *)rec;
                    plg_row.get_val       = ui_sys_get_plg_ok;
                    plg_row.format_val    = ui_sys_fmt_plg_status;
                    plg_row.on_action     = ui_sys_on_plg_detail;
                    (void)s5_ui_register_item(l2_plgs, &plg_row);
                }
            }
        }

        S5UiHandle l2_cfg = s5_ui_add_l2_tab(l1_global, "配置管理");
        if (l2_cfg >= 0) {
            static const S5UiItemSpec sys_save = {
                .plugin_fourcc = S5_UI_FOURCC_SYS,
                .item_id       = 0xF002u,
                .kind          = S5_UI_ACTION,
                .label         = "保存当前配置",
                .on_action     = ui_sys_on_save_cfg,
            };
            static const S5UiItemSpec sys_reset = {
                .plugin_fourcc = S5_UI_FOURCC_SYS,
                .item_id       = 0xF003u,
                .kind          = S5_UI_ACTION,
                .label         = "恢复默认设置",
                .on_action     = ui_sys_on_reset_defaults,
            };
            static const S5UiItemSpec sys_cnt = {
                .plugin_fourcc = S5_UI_FOURCC_SYS,
                .item_id       = 0xF004u,
                .kind          = S5_UI_INFO,
                .label         = "已启用插件数",
                .format_val    = ui_sys_fmt_global_summary,
            };
            (void)s5_ui_register_item(l2_cfg, &sys_save);
            (void)s5_ui_register_item(l2_cfg, &sys_reset);
            (void)s5_ui_register_item(l2_cfg, &sys_cnt);
        }
    }

    (void)s5_ui_cfg_load();
    ui_sync_active_content_page(1);
}

/* ========================= PURE-C DYNAMIC HOOK CALLBACKS ========================= */

#ifndef S5_HOST_TEST
/* Entry #1: Setup -> Others -> Online Manual (0x0685942A: BL 0x068A35A6)
 * Returns cleanly to 0x0685942E -> 0x068598D0 -> auto commit_ui! */
static void ui_hook_online_manual(uint32_t mode, uint32_t flag) {
    (void)mode;
    (void)flag;
    s5_ui_open(S5_UI_PAGE_ROOT);
}

/* Entry #2: Soft key dispatch (0x064759C6) — used by QEMU & serial test injection */
static void ui_hook_soft_key(uint32_t *ev) {
    if (ev && ev[1] == 1u) {
        if (s5_ui_handle_key(ev[0]))
            return;
    }
    if (s_next_soft_key)
        s_next_soft_key(ev);
}

static const uint16_t *ui_hook_osd_get_str(uint32_t str_id);
static uint16_t ui_hook_osd_get_char(uint32_t str_id, uint32_t char_idx);

static int ui_try_install_postboot1_hooks(void) {
#ifdef S5_HOST_TEST
    return 0;
#else
    /* 05_postboot1.bin (0x07267000) is DMA-loaded asynchronously from NAND after 03_program boots!
     * Wait until exact stock prologue 70b5 0446 (0x4604B570) appears in RAM — AND automatically
     * re-install if postboot1 DMA overwrites it later! */
    const uint32_t STOCK_PROLOGUE = 0x4604B570u; /* push {r4,r5,r6,lr}; mov r4, r0 */
    uint32_t w_str = *(const volatile uint32_t *)(uintptr_t)VA_OSD_GET_STR;
    uint32_t w_chr = *(const volatile uint32_t *)(uintptr_t)VA_OSD_GET_CHAR;
    int installed = 0;

    if (w_str == STOCK_PROLOGUE) {
        if (s_hk_osd_get_str != S5_HOOK_INVALID_ID) {
            (void)s5_hook_remove(s_hk_osd_get_str);
            s_hk_osd_get_str = S5_HOOK_INVALID_ID;
        }
        if (s5_hook_inline(VA_OSD_GET_STR, (void *)ui_hook_osd_get_str, &s_hk_osd_get_str, (void **)&s_next_osd_get_str) == S5_HOOK_OK)
            installed++;
    }
    if (w_chr == STOCK_PROLOGUE) {
        if (s_hk_osd_get_char != S5_HOOK_INVALID_ID) {
            (void)s5_hook_remove(s_hk_osd_get_char);
            s_hk_osd_get_char = S5_HOOK_INVALID_ID;
        }
        if (s5_hook_inline(VA_OSD_GET_CHAR, (void *)ui_hook_osd_get_char, &s_hk_osd_get_char, (void **)&s_next_osd_get_char) == S5_HOOK_OK)
            installed++;
    }
    return installed;
#endif
}

static uint32_t ui_decode_phys_pkt(const uint32_t *pkt) {
    if (!pkt) return 0u;
    /* Hardware-verified bitmasks from DC-S5 V2.9 03_program.bin @ 0x0663EB5A:
     *   pkt[1] (+0x04 b0_trig) & pkt[2] (+0x08 b0_rep):
     *     bit0 (0x01)=UP, bit1 (0x02)=DOWN, bit2 (0x04)=LEFT, bit3 (0x08)=RIGHT,
     *     bit4 (0x10)=CENTER/SET, bit5 (0x20)=PLAY, bit7 (0x80)=DELETE/BACK,
     *     bit13 (0x2000)=Q.MENU, bit15 (0x8000)=DISP,
     *     bit26 (0x04000000)=Rear Wheel CCW (UP), bit27 (0x08000000)=Rear Wheel CW (DOWN)
     *   pkt[5] (+0x14 b1_trig):
     *     bits 0,2 (0x05)=Front/Rear Dial CCW (LEFT), bits 1,3 (0x0A)=CW (RIGHT),
     *     bit14 (0x4000)=BACK, bit21 (0x00200000)=AF-ON/SET
     *   pkt[9] (+0x24 b2_trig) & pkt[10] (+0x28 b2_rep) (Joystick + Grip):
     *     0x01|0x20=UP, 0x02|0x40=DOWN, 0x04|0x80=LEFT, 0x08|0x100=RIGHT, 0x10|0x200=CENTER */
    uint32_t b0_trig = pkt[1];
    uint32_t b0_rep  = pkt[2];
    uint32_t b1_trig = pkt[5];
    uint32_t b2_trig = pkt[9];
    uint32_t b2_rep  = pkt[10];
    uint32_t b0_nav  = b0_trig | b0_rep;
    uint32_t b2_nav  = b2_trig | b2_rep;

    if ((b0_nav & 0x00000001u) || (b2_nav & 0x00000021u) || (b0_trig & 0x04000000u)) return S5_UI_KEY_UP;
    if ((b0_nav & 0x00000002u) || (b2_nav & 0x00000042u) || (b0_trig & 0x08000000u)) return S5_UI_KEY_DOWN;
    if ((b0_nav & 0x00000004u) || (b2_nav & 0x00000084u))                            return S5_UI_KEY_LEFT;
    if ((b0_nav & 0x00000008u) || (b2_nav & 0x00000108u))                            return S5_UI_KEY_RIGHT;
    if (b1_trig & 0x00000005u)                                                       return S5_UI_KEY_DIAL_L;
    if (b1_trig & 0x0000000Au)                                                       return S5_UI_KEY_DIAL_R;
    if ((b0_trig & 0x00000010u) || (b2_trig & 0x00000210u) || (b1_trig & 0x00200000u)) return S5_UI_KEY_CENTER;
    if (b0_trig & 0x00008000u)                                                       return S5_UI_KEY_DISP;
    if ((b0_trig & 0x000020A0u) || (b1_trig & 0x00004000u))                          return S5_UI_KEY_Q_MENU;
    return 0u;
}

/* Entry #3: Physical key poll gate (0x06642F5C) — captures pkt=[sp+0x48] BEFORE 0x066BFD22/0x066ADCFC!
 * Drives L3 Live Ticker + postboot1 self-heal + hardware-proven direct button interception! */
static int __attribute__((used, noinline)) ui_hook_phys_gate_with_pkt(const uint32_t *pkt) {
    s_poll_seq++;
    if ((s_poll_seq & 7u) == 0u)
        (void)ui_try_install_postboot1_hooks();
    s5_ui_on_poll_tick(S5_UI_POLL_TICK_MS);

    if ((g_ui_state.visible || g_ui_state.dialog_open) && pkt) {
        g_ui_state.blocked_phys_events++;
        uint32_t key = ui_decode_phys_pkt(pkt);
        if (key != 0u && s_last_consumed_seq != s_poll_seq) {
            s_last_consumed_seq = s_poll_seq;
            (void)s5_ui_handle_key(key);
        }
        return 1; /* 0x06642F60 (cbnz r0, 0x06642F82) skips native MAIN/REP/ALT! */
    }

    if (s5_ui_has_active_huds() && pkt) {
        uint32_t key = ui_decode_phys_pkt(pkt);
        if (key != 0u && s_last_consumed_seq != s_poll_seq) {
            if (s5_ui_handle_key(key)) {
                s_last_consumed_seq = s_poll_seq;
                g_ui_state.blocked_phys_events++;
                return 1;
            }
        }
    }

    return s_next_phys_gate ? s_next_phys_gate() : 0;
}

__attribute__((naked)) static void ui_hook_phys_poll_gate(void) {
    __asm__ volatile(
        "add r0, sp, #0x48\n\t"
        "push {r4, lr}\n\t"
        "bl ui_hook_phys_gate_with_pkt\n\t"
        "pop {r4, pc}\n\t"
    );
}

/* Shared 4-way Pure-C Anti-Penetration handler for 0x0663EB5A / E87E / FE34 / E3A6 */
static int ui_intercept_phys_pkt(const uint32_t *pkt) {
    if (!g_ui_state.visible && !g_ui_state.dialog_open && !s5_ui_has_active_huds())
        return 0;

    uint32_t key = ui_decode_phys_pkt(pkt);
    if (g_ui_state.visible || g_ui_state.dialog_open) {
        g_ui_state.blocked_phys_events++;
        if (key != 0u && s_last_consumed_seq != s_poll_seq) {
            s_last_consumed_seq = s_poll_seq;
            (void)s5_ui_handle_key(key);
        }
        return 1; /* Strict anti-penetration while Control Panel or Modal Dialog is open */
    }

    /* HUD-only mode: only block if HUD actively consumes the key */
    if (key != 0u && s_last_consumed_seq != s_poll_seq) {
        if (s5_ui_handle_key(key)) {
            s_last_consumed_seq = s_poll_seq;
            g_ui_state.blocked_phys_events++;
            return 1;
        }
    }
    return 0;
}

static void ui_hook_phys_main(const uint32_t *pkt) {
    if (ui_intercept_phys_pkt(pkt)) return;
    if (s_next_phys_main) s_next_phys_main(pkt);
}

static void ui_hook_phys_rep(const uint32_t *pkt) {
    if (ui_intercept_phys_pkt(pkt)) return;
    if (s_next_phys_rep) s_next_phys_rep(pkt);
}

static void ui_hook_phys_alt(const uint32_t *pkt) {
    if (ui_intercept_phys_pkt(pkt)) return;
    if (s_next_phys_alt) s_next_phys_alt(pkt);
}

static void ui_hook_phys_dial(const uint32_t *pkt) {
    if (ui_intercept_phys_pkt(pkt)) return;
    if (s_next_phys_dial) s_next_phys_dial(pkt);
}

/* Entry #4: eglSwapBuffers (0x064C3CDA) — OpenVG overlay before native presentation */
static uint32_t ui_hook_egl_swap(uint32_t dpy, uint32_t surf) {
    if (g_ui_state.visible || g_ui_state.dialog_open || s5_ui_has_active_huds())
        s5_ui_render_overlay(dpy, surf);
    return s_next_egl_swap ? s_next_egl_swap(dpy, surf) : 0u;
}

/* Entry #5: Dynamic Menu String Lookup Hooks in 05_postboot1.bin (0x073636F2 & 0x073636AC)
 * Intercepts str_id == 0x084A ("在线使用手册" / "線上手冊" / "Online Manual") at runtime and returns
 * S5_DEVKIT.BIN .rodata UTF-16LE "LumixTools" — ZERO 20_osdover.bin / 05_postboot1.bin NAND patch! */
static const uint16_t *ui_select_menu_title(void) {
    return k_menu_title_lumixtools;
}

static const uint16_t *ui_hook_osd_get_str(uint32_t str_id) {
    if (str_id == S5_OSD_STR_ID_ONLINE_MANUAL)
        return ui_select_menu_title();
    return s_next_osd_get_str ? s_next_osd_get_str(str_id) : 0;
}

static uint16_t ui_hook_osd_get_char(uint32_t str_id, uint32_t char_idx) {
    if (str_id == S5_OSD_STR_ID_ONLINE_MANUAL) {
        const uint16_t *s = ui_select_menu_title();
        uint32_t i = 0u;
        while (s[i] != 0u && i < char_idx) i++;
        return s[i];
    }
    return s_next_osd_get_char ? s_next_osd_get_char(str_id, char_idx) : 0u;
}
#endif

/* ========================= LIFECYCLE & ACCESSORS ========================= */

void s5_ui_init(void) {
    uint8_t *p;
    p = (uint8_t *)&g_ui_state; for (uint32_t i = 0u; i < sizeof(g_ui_state); ++i) p[i] = 0u;
    p = (uint8_t *)s_pages;     for (uint32_t i = 0u; i < sizeof(s_pages); ++i) p[i] = 0u;
    p = (uint8_t *)s_items;     for (uint32_t i = 0u; i < sizeof(s_items); ++i) p[i] = 0u;
    p = (uint8_t *)s_huds;      for (uint32_t i = 0u; i < sizeof(s_huds); ++i) p[i] = 0u;
    p = (uint8_t *)s_nav;       for (uint32_t i = 0u; i < sizeof(s_nav); ++i) p[i] = 0u;
    p = (uint8_t *)&s_dialog;   for (uint32_t i = 0u; i < sizeof(s_dialog); ++i) p[i] = 0u;

    s_loading_owner = -1;
    s_last_commit_ms = 0u;
#ifndef S5_HOST_TEST
    s_poll_seq = 1u;
    s_last_consumed_seq = 0u;
#endif
    s_toast_msg[0] = '\0';
    s_toast_expire_ms = 0u;
    s_dialog_ctx = 0;
    s_dialog_cb = 0;
    s_focus_zone = S5_UI_FOCUS_LIST;
    s_l1_sel = 0u;
    s_l1_scroll = 0u;
    s_l2_sel = 0u;
    s_l2_scroll = 0u;

    /* Slot 0: default legacy L1 tab (auto-hidden on L1 rail if unused!) */
    s_pages[0].used = 1u;
    s_pages[0].owner_slot = -1;
    s_pages[0].parent_page = -1;
    s_pages[0].level = S5_UI_PAGE_LEVEL_L1;
    s_pages[0].plugin_fourcc = S5_UI_FOURCC_SYS;
    s_pages[0].title = "插件功能";

    g_ui_state.magic = S5_UI_STATE_MAGIC;
    g_ui_state.page_count = 1u;
    g_ui_state.nav_depth = 1u;
    s_nav[0].page = S5_UI_PAGE_ROOT;
}

void s5_ui_install_hooks(void) {
#ifndef S5_HOST_TEST
    (void)s5_hook_bl(VA_ONLINE_MANUAL_CALL, (void *)ui_hook_online_manual, &s_hk_online_manual, (void **)&s_next_online_manual);
    (void)s5_hook_bl(VA_SOFT_KEY_CALL,      (void *)ui_hook_soft_key,      &s_hk_soft_key,      (void **)&s_next_soft_key);
    (void)s5_hook_bl(VA_PHYS_KEY_GATE_CALL, (void *)ui_hook_phys_poll_gate,&s_hk_phys_gate,     (void **)&s_next_phys_gate);
    (void)s5_hook_inline(VA_PHYS_DISPATCH_MAIN, (void *)ui_hook_phys_main, &s_hk_phys_main,     (void **)&s_next_phys_main);
    (void)s5_hook_inline(VA_PHYS_DISPATCH_REP,  (void *)ui_hook_phys_rep,  &s_hk_phys_rep,      (void **)&s_next_phys_rep);
    (void)s5_hook_inline(VA_PHYS_DISPATCH_ALT,  (void *)ui_hook_phys_alt,  &s_hk_phys_alt,      (void **)&s_next_phys_alt);
    (void)s5_hook_inline(VA_PHYS_DISPATCH_DIAL, (void *)ui_hook_phys_dial, &s_hk_phys_dial,     (void **)&s_next_phys_dial);
    (void)s5_hook_inline(VA_EGL_SWAP_BUFFERS,   (void *)ui_hook_egl_swap,  &s_hk_egl_swap,      (void **)&s_next_egl_swap);
    (void)ui_try_install_postboot1_hooks();
#endif
}

void s5_ui_shutdown(void) {
    g_ui_state.visible = 0u;
    g_ui_state.dialog_open = 0u;
    s_dialog.active = 0u;
    s_dialog_ctx = 0;
    s_dialog_cb = 0;
    for (uint32_t h = 0u; h < S5_UI_MAX_HUDS; ++h) s_huds[h].visible = 0u;
}

const char *s5_ui_get_page_title(S5UiHandle page) {
    if (page < 0 || (uint32_t)page >= S5_UI_MAX_PAGES || !s_pages[page].used)
        return "";
    return s_pages[page].title ? s_pages[page].title : "";
}

S5UiHandle s5_ui_get_current_page(void) {
    ui_clamp_nav_top();
    return s_nav[g_ui_state.nav_depth - 1u].page;
}

void s5_ui_get_nav_view(uint32_t *out_cursor, uint32_t *out_scroll_top,
                        S5UiHandle *out_stack, uint32_t *out_depth) {
    ui_clamp_nav_top();
    S5UiNavFrame *top = &s_nav[g_ui_state.nav_depth - 1u];
    if (out_cursor) *out_cursor = top->cursor;
    if (out_scroll_top) *out_scroll_top = top->scroll_top;
    if (out_depth) *out_depth = g_ui_state.nav_depth;
    if (out_stack) {
        for (uint32_t i = 0u; i < g_ui_state.nav_depth && i < S5_UI_NAV_DEPTH; ++i)
            out_stack[i] = s_nav[i].page;
    }
}

void s5_ui_get_rail_view(S5UiRailView *out_view) {
    if (!out_view) return;
    uint8_t *p = (uint8_t *)out_view;
    for (uint32_t i = 0u; i < sizeof(*out_view); ++i) p[i] = 0u;

    ui_sync_active_content_page(0);
    uint32_t l1_cnt = ui_collect_l1_tabs(out_view->l1_ids, S5_UI_MAX_PAGES);
    out_view->focus_zone = s_focus_zone;
    out_view->l1_count   = (uint8_t)l1_cnt;
    out_view->l1_sel     = s_l1_sel;
    out_view->l1_scroll  = s_l1_scroll;
    out_view->active_l1  = (l1_cnt > 0u) ? out_view->l1_ids[s_l1_sel] : S5_UI_INVALID_HANDLE;
    out_view->active_l2  = S5_UI_INVALID_HANDLE;

    if (out_view->active_l1 >= 0) {
        uint32_t l2_cnt = ui_collect_l2_tabs(out_view->active_l1, out_view->l2_ids, S5_UI_MAX_PAGES);
        if (l2_cnt > 0u) {
            out_view->has_l2    = 1u;
            out_view->l2_count  = (uint8_t)l2_cnt;
            out_view->l2_sel    = s_l2_sel;
            out_view->l2_scroll = s_l2_scroll;
            out_view->active_l2 = out_view->l2_ids[s_l2_sel];
        }
    }
}

const S5UiItemSpec *s5_ui_get_item_spec(S5UiHandle item) {
    if (item < 0 || (uint32_t)item >= S5_UI_MAX_ITEMS || !s_items[item].used)
        return 0;
    return &s_items[item].spec;
}

const char *s5_ui_get_active_toast(void) {
    return s_toast_msg[0] ? s_toast_msg : 0;
}

const S5UiDialogView *s5_ui_get_active_dialog(void) {
    return s_dialog.active ? &s_dialog : 0;
}

int s5_ui_has_active_huds(void) {
    for (uint32_t h = 0u; h < S5_UI_MAX_HUDS; ++h) {
        if (s_huds[h].used && s_huds[h].visible) return 1;
    }
    return 0;
}

void s5_ui_render_active_huds(int32_t surf_w, int32_t surf_h) {
    for (uint32_t h = 0u; h < S5_UI_MAX_HUDS; ++h) {
        if (s_huds[h].used && s_huds[h].visible && s_huds[h].spec.on_render)
            s_huds[h].spec.on_render(s_huds[h].spec.ctx, surf_w, surf_h);
    }
}
