/* First-Class Bluetooth Discovery Plugin: btscan.s5p (strict FAT32 8.3)
 *
 * Demonstrates first-class S5CoreApi Bluetooth usage on Lumix DC-S5 (MT6630):
 *   - Strict Zero-Overhead when disabled (default OFF): /dev/stpbt untouched, 0% CPU.
 *   - BLE / Classic / Dual discovery with 24-device dedup cache (MAC, RSSI, Name).
 *   - Custom BLE Advertising ("LumiMod-S5") so phones/PCs can discover the camera.
 *   - Luminol Control Center L1 Tab "蓝牙发现" (GB2312 L1 + ASCII only -> 0B font bloat).
 */
#include "s5_plugin_abi.h"

#define FOURCC_BTSCAN    0x4E435442u /* "BTCN" */
#define BTSCAN_MAX_DEVS  24u

typedef struct {
    uint8_t  used;
    uint8_t  is_classic;
    int8_t   rssi;
    uint8_t  pad;
    uint8_t  addr[6];
    uint16_t seen;
    char     name[S5_BT_REPORT_NAME_MAX];
} BtScanDev;

static const S5CoreApi *s_api     = 0;
static int32_t          s_bt_hdl  = -1;
static int32_t          s_bt_en   = 0;
static int32_t          s_scan_en = 0;
static int32_t          s_adv_en  = 0;
static int32_t          s_mode    = S5_BT_SCAN_MODE_BLE;
static uint32_t         s_dev_cnt = 0u;
static BtScanDev        s_devs[BTSCAN_MAX_DEVS];

void *memset(void *dst, int c, unsigned int n) {
    uint8_t *p = (uint8_t *)dst;
    while (n--) *p++ = (uint8_t)c;
    return dst;
}

static void bs_str(char *buf, uint32_t *pos, uint32_t cap, const char *s) {
    while (s && *s && *pos + 1u < cap) buf[(*pos)++] = *s++;
    if (cap > 0u) buf[*pos] = '\0';
}

static void bs_ch(char *buf, uint32_t *pos, uint32_t cap, char c) {
    if (*pos + 1u < cap) { buf[(*pos)++] = c; buf[*pos] = '\0'; }
}

static void bs_u32(char *buf, uint32_t *pos, uint32_t cap, uint32_t v) {
    char tmp[12];
    uint32_t n = 0u;
    if (v == 0u) { bs_ch(buf, pos, cap, '0'); return; }
    while (v > 0u) { tmp[n++] = (char)('0' + (v % 10u)); v /= 10u; }
    for (uint32_t i = 0u; i < n; ++i) bs_ch(buf, pos, cap, tmp[n - 1u - i]);
}

static void bs_i32(char *buf, uint32_t *pos, uint32_t cap, int32_t v) {
    if (v < 0) { bs_ch(buf, pos, cap, '-'); bs_u32(buf, pos, cap, (uint32_t)(-v)); }
    else       { bs_u32(buf, pos, cap, (uint32_t)v); }
}

static void bs_hex2(char *buf, uint32_t *pos, uint32_t cap, uint8_t v) {
    static const char H[16] = "0123456789ABCDEF";
    bs_ch(buf, pos, cap, H[(v >> 4) & 0xFu]);
    bs_ch(buf, pos, cap, H[v & 0xFu]);
}

static void bs_mac(char *buf, uint32_t *pos, uint32_t cap, const uint8_t a[6]) {
    for (uint32_t i = 0u; i < 6u; ++i) {
        if (i > 0u) bs_ch(buf, pos, cap, ':');
        bs_hex2(buf, pos, cap, a[i]);
    }
}

static int bs_mac_eq(const uint8_t a[6], const uint8_t b[6]) {
    for (uint32_t i = 0u; i < 6u; ++i) if (a[i] != b[i]) return 0;
    return 1;
}

static void btscan_clear_devs(void) {
    for (uint32_t i = 0u; i < BTSCAN_MAX_DEVS; ++i) s_devs[i].used = 0u;
    s_dev_cnt = 0u;
}

/* First-class s5_bt event callback */
static void btscan_on_event(void *ctx, uint32_t ev_type, const void *data, uint32_t len) {
    (void)ctx;
    if (ev_type == S5_BT_EV_STATUS && len >= sizeof(S5BtStatus)) {
        const S5BtStatus *st = (const S5BtStatus *)data;
        s_bt_en   = st->enabled ? 1 : 0;
        s_scan_en = st->scanning ? 1 : 0;
        s_adv_en  = st->advertising ? 1 : 0;
        s_api->ui_invalidate();
    } else if (ev_type == S5_BT_EV_ADV_REPORT && len >= sizeof(S5BtAdvReport)) {
        const S5BtAdvReport *rep = (const S5BtAdvReport *)data;
        int idx = -1;
        for (uint32_t i = 0u; i < BTSCAN_MAX_DEVS; ++i) {
            if (s_devs[i].used && bs_mac_eq(s_devs[i].addr, rep->addr)) { idx = (int)i; break; }
        }
        if (idx < 0) {
            for (uint32_t i = 0u; i < BTSCAN_MAX_DEVS; ++i) {
                if (!s_devs[i].used) { idx = (int)i; s_dev_cnt++; break; }
            }
            if (idx < 0) idx = (int)(BTSCAN_MAX_DEVS - 1u);
            s_devs[idx].used = 1u;
            s_devs[idx].seen = 0u;
            s_devs[idx].name[0] = '\0';
            for (uint32_t k = 0u; k < 6u; ++k) s_devs[idx].addr[k] = rep->addr[k];
        }
        s_devs[idx].is_classic = rep->is_classic;
        s_devs[idx].rssi       = rep->rssi;
        s_devs[idx].seen++;
        if (rep->name[0]) {
            uint32_t k = 0u;
            while (rep->name[k] && k + 1u < sizeof(s_devs[idx].name)) {
                s_devs[idx].name[k] = rep->name[k];
                k++;
            }
            s_devs[idx].name[k] = '\0';
        }
        s_api->ui_invalidate();
    }
}

/* ========================= LUMINOL UI CALLBACKS ========================== */

static int32_t ui_get_bt_en(void *ctx) { (void)ctx; return s_bt_en; }
static void ui_set_bt_en(void *ctx, int32_t v) {
    (void)ctx;
    s_bt_en = v ? 1 : 0;
    if (s_bt_en) {
        if (!s_api->net_is_enabled()) (void)s_api->net_set_enabled(1);
        (void)s_api->bt_set_enabled(1, S5_BT_FLAG_NONE);
        s_api->ui_toast("蓝牙已开启", 1500u);
    } else {
        s_scan_en = 0;
        s_adv_en  = 0;
        (void)s_api->bt_set_enabled(0, S5_BT_FLAG_NONE);
        s_api->ui_toast("蓝牙已关闭 (0开销)", 1500u);
    }
    s_api->ui_invalidate();
}

static int32_t ui_get_mode(void *ctx) { (void)ctx; return s_mode; }
static void ui_set_mode(void *ctx, int32_t v) {
    (void)ctx;
    if (v < 0) v = 0;
    if (v > 2) v = 2;
    s_mode = v;
    if (s_bt_en && s_scan_en)
        (void)s_api->bt_scan_start(1u, 60u, 30u, (uint8_t)s_mode);
    s_api->ui_invalidate();
}

static int32_t ui_get_scan(void *ctx) { (void)ctx; return s_scan_en; }
static void ui_set_scan(void *ctx, int32_t v) {
    (void)ctx;
    s_scan_en = v ? 1 : 0;
    if (s_scan_en) {
        if (!s_bt_en) ui_set_bt_en(0, 1);
        (void)s_api->bt_scan_start(1u, 60u, 30u, (uint8_t)s_mode);
    } else {
        (void)s_api->bt_scan_stop();
    }
    s_api->ui_invalidate();
}

static int32_t ui_get_adv(void *ctx) { (void)ctx; return s_adv_en; }
static void ui_set_adv(void *ctx, int32_t v) {
    (void)ctx;
    s_adv_en = v ? 1 : 0;
    if (s_adv_en) {
        if (!s_bt_en) ui_set_bt_en(0, 1);
        static const uint8_t MFG[4] = { 0xFFu, 0xFFu, 'S', '5' };
        (void)s_api->bt_adv_start("LumiMod-S5", MFG, 4u, 200u);
    } else {
        (void)s_api->bt_adv_stop();
    }
    s_api->ui_invalidate();
}

static void ui_fmt_status(void *ctx, char *buf, uint32_t cap) {
    (void)ctx;
    uint32_t pos = 0u;
    if (!s_bt_en) { bs_str(buf, &pos, cap, "已关闭 (零开销)"); return; }
    S5BtStatus st;
    if (s_api->bt_get_status(&st) != S5_NET_OK) { bs_str(buf, &pos, cap, "读取失败"); return; }
    if (st.last_err != 0) {
        bs_str(buf, &pos, cap, "启动失败 err=");
        bs_i32(buf, &pos, cap, st.last_err);
        return;
    }
    if (!st.ready) { bs_str(buf, &pos, cap, "等待MT6630就绪..."); return; }
    if (st.scanning) {
        bs_str(buf, &pos, cap, "扫描中 发现:");
        bs_u32(buf, &pos, cap, s_dev_cnt);
        return;
    }
    bs_str(buf, &pos, cap, "就绪 ");
    bs_mac(buf, &pos, cap, st.local_addr);
}

static void ui_fmt_dev(void *ctx, char *buf, uint32_t cap) {
    uint32_t idx = (uint32_t)(uintptr_t)ctx;
    uint32_t pos = 0u;
    if (idx >= BTSCAN_MAX_DEVS || !s_devs[idx].used) {
        bs_str(buf, &pos, cap, "--");
        return;
    }
    const BtScanDev *d = &s_devs[idx];
    if (d->name[0]) bs_str(buf, &pos, cap, d->name);
    else            bs_mac(buf, &pos, cap, d->addr);
    bs_str(buf, &pos, cap, " (");
    bs_i32(buf, &pos, cap, (int32_t)d->rssi);
    bs_str(buf, &pos, cap, "dBm)");
}

static void ui_action_clear(void *ctx) {
    (void)ctx;
    btscan_clear_devs();
    s_api->ui_toast("已清空蓝牙列表", 1200u);
    s_api->ui_invalidate();
}

static void btscan_deinit(void) {
    if (!s_api) return;
    if (s_scan_en) {
        (void)s_api->bt_scan_stop();
        s_scan_en = 0;
    }
    if (s_adv_en) {
        (void)s_api->bt_adv_stop();
        s_adv_en = 0;
    }
    if (s_bt_hdl >= 0) {
        (void)s_api->bt_unregister_cb(s_bt_hdl);
        s_bt_hdl = -1;
    }
}

__attribute__((section(".text.s5_plugin_init")))
int s5_plugin_init(const S5CoreApi *api) {
    if (!api || api->abi_major != S5_PLUGIN_ABI_MAJOR || api->struct_size < sizeof(S5CoreApi))
        return -1;
    s_api = api;
    s_bt_en = 0; s_scan_en = 0; s_adv_en = 0; s_mode = S5_BT_SCAN_MODE_BLE;
    btscan_clear_devs();
    if (api->register_deinit) (void)api->register_deinit(btscan_deinit);

    s_bt_hdl = api->bt_register_cb(btscan_on_event, 0);

    static const char *const MODE_LABELS[3] = { "BLE", "经典", "双模" };
    S5UiHandle tab = api->ui_add_l1_tab("蓝牙发现", FOURCC_BTSCAN);
    if (tab != S5_UI_INVALID_HANDLE) {
        S5UiItemSpec it_en = {
            .plugin_fourcc = FOURCC_BTSCAN, .item_id = 1u,
            .kind = S5_UI_TOGGLE, .flags = S5_UI_FLAG_HIGHLIGHT_ON,
            .label = "蓝牙开关", .get_val = ui_get_bt_en, .set_val = ui_set_bt_en,
        };
        S5UiItemSpec it_mode = {
            .plugin_fourcc = FOURCC_BTSCAN, .item_id = 2u,
            .kind = S5_UI_ENUM, .flags = S5_UI_FLAG_NONE,
            .label = "发现模式", .enum_count = 3u, .enum_labels = MODE_LABELS,
            .get_val = ui_get_mode, .set_val = ui_set_mode,
        };
        S5UiItemSpec it_scan = {
            .plugin_fourcc = FOURCC_BTSCAN, .item_id = 3u,
            .kind = S5_UI_TOGGLE, .flags = S5_UI_FLAG_HIGHLIGHT_ON,
            .label = "开始发现", .get_val = ui_get_scan, .set_val = ui_set_scan,
        };
        S5UiItemSpec it_adv = {
            .plugin_fourcc = FOURCC_BTSCAN, .item_id = 4u,
            .kind = S5_UI_TOGGLE, .flags = S5_UI_FLAG_HIGHLIGHT_ON,
            .label = "相机广播", .get_val = ui_get_adv, .set_val = ui_set_adv,
        };
        S5UiItemSpec it_st = {
            .plugin_fourcc = FOURCC_BTSCAN, .item_id = 5u,
            .kind = S5_UI_INFO, .flags = S5_UI_FLAG_LIVE,
            .label = "蓝牙状态", .refresh_ms = 500u, .format_val = ui_fmt_status,
        };
        S5UiItemSpec it_d0 = {
            .plugin_fourcc = FOURCC_BTSCAN, .item_id = 6u,
            .kind = S5_UI_INFO, .flags = S5_UI_FLAG_LIVE,
            .label = "设备 #1", .refresh_ms = 500u, .ctx = (void *)0, .format_val = ui_fmt_dev,
        };
        S5UiItemSpec it_d1 = {
            .plugin_fourcc = FOURCC_BTSCAN, .item_id = 7u,
            .kind = S5_UI_INFO, .flags = S5_UI_FLAG_LIVE,
            .label = "设备 #2", .refresh_ms = 500u, .ctx = (void *)1, .format_val = ui_fmt_dev,
        };
        S5UiItemSpec it_d2 = {
            .plugin_fourcc = FOURCC_BTSCAN, .item_id = 8u,
            .kind = S5_UI_INFO, .flags = S5_UI_FLAG_LIVE,
            .label = "设备 #3", .refresh_ms = 500u, .ctx = (void *)2, .format_val = ui_fmt_dev,
        };
        S5UiItemSpec it_clr = {
            .plugin_fourcc = FOURCC_BTSCAN, .item_id = 9u,
            .kind = S5_UI_ACTION, .flags = S5_UI_FLAG_NONE,
            .label = "清空列表", .on_action = ui_action_clear,
        };
        (void)api->ui_register_item(tab, &it_en);
        (void)api->ui_register_item(tab, &it_mode);
        (void)api->ui_register_item(tab, &it_scan);
        (void)api->ui_register_item(tab, &it_adv);
        (void)api->ui_register_item(tab, &it_st);
        (void)api->ui_register_item(tab, &it_d0);
        (void)api->ui_register_item(tab, &it_d1);
        (void)api->ui_register_item(tab, &it_d2);
        (void)api->ui_register_item(tab, &it_clr);
    }

    api->trace_push('B');
    api->log_str("[btscan] init ok\n");
    return 0;
}
