#ifndef S5_PLUGIN_ABI_H
#define S5_PLUGIN_ABI_H

#include <stdint.h>
#include "s5_hook.h"
#include "s5_ui_abi.h"
#include "s5_kv_abi.h"
#include "s5_net_abi.h"
#include "s5_bt_abi.h"

/* ============================================================================
 * Lumix DC-S5 Relocatable Plugin ABI ("S5P1" / Core API v2) — Strictly Explicit LIST.TXT Only
 *
 * Deployment on SD card (strict FAT32 8.3):
 *   A:\S5_DK.BIN             (Stage-2 Core Runtime: Chained Hook Engine + UI Framework + Plugin Loader)
 *   A:\MODS\LIST.TXT         (Explicit startup, hook, & UI order, 1 filename per line!)
 *   A:\MODS\lut17.s5p        (Relocatable independent plugin #1: 17^3 Direct JPEG LUT + ISP Sync)
 *   A:\MODS\v_patch.s5p      (Relocatable independent plugin #2: Video Specs / Bitrate Unlock)
 *
 * Rules:
 *   - Plugins NOT explicitly listed in LIST.TXT are NEVER loaded!
 *   - Startup order, chained hook execution order, AND UI menu registration order
 *     strictly match LIST.TXT line order!
 * ============================================================================ */

#define S5_PLUGIN_HDR_MAGIC       0x31503553u  /* "S5P1" */
#define S5_PLUGIN_ABI_MAJOR       2u
#define S5_PLUGIN_ARENA_ADDR      0x07208000u
#define S5_PLUGIN_ARENA_SIZE      0x0005F000u  /* ~380 KB RWX */
#define S5_PLUGIN_MAX_COUNT       16u
#define S5_PLUGIN_NAME_MAX        32u
#define S5_PLUGIN_TRACE_MAX       64u

#define S5_PLG_OK                 0u
#define S5_PLG_ERR_OPEN           1u
#define S5_PLG_ERR_HDR            2u
#define S5_PLG_ERR_CRC            3u
#define S5_PLG_ERR_OOM            4u
#define S5_PLG_ERR_RELOC          5u
#define S5_PLG_ERR_INIT           6u

/* 32-byte header at offset 0 of every *.s5p file:
 *   [S5PluginHeader (32 B)] [payload (payload_size B, 4B-aligned)] [relocs (reloc_count * 4 B)]
 *   CRC32 is computed over payload[0..payload_size) || relocs[0..reloc_count*4).
 */
typedef struct {
    uint32_t magic;        /* S5_PLUGIN_HDR_MAGIC ("S5P1") */
    uint32_t abi_major;    /* S5_PLUGIN_ABI_MAJOR (1) */
    uint32_t entry_off;    /* Thumb offset from load_base (|1) of s5_plugin_init */
    uint32_t payload_size; /* 4-byte padded progbits length (exact start of .bss) */
    uint32_t bss_size;     /* bytes to zero at load_base + payload_size */
    uint32_t reloc_count;  /* number of uint32_t R_ARM_ABS32 byte offsets following payload */
    uint32_t crc32;        /* IEEE 802.3 CRC32 over payload + reloc table */
    uint32_t flags;        /* reserved, 0 */
} S5PluginHeader;

/* Versioned Core API vtable passed to every .S5P plugin (zero external link deps!) */
typedef struct {
    uint32_t abi_major;
    uint32_t struct_size;
    /* Chained Dynamic Hook Engine (LIST.TXT tail-appended order) */
    int      (*hook_bl)(uint32_t callsite, void *replacement, S5HookId *out_id, void **next_fn_slot);
    int      (*hook_inline)(uint32_t func_addr, void *replacement, S5HookId *out_id, void **next_fn_slot);
    int      (*hook_remove)(S5HookId id);
    uint32_t (*hook_active_count)(void);
    /* Cache & RTOS primitives */
    void     (*dcache_clean)(uint32_t addr, uint32_t bytes);
    void     (*dcache_clean_inv)(uint32_t addr, uint32_t bytes);
    void     (*icache_sync_smp)(uint32_t addr, uint32_t bytes);
    void     (*yield_ms)(uint32_t ms);
    /* Safe Filesystem wrappers */
    int      (*file_read_all)(const char *path, void *dst, uint32_t max_len, uint32_t *out_read);
    int      (*file_write_all)(const char *path, const void *data, uint32_t len);
    /* Zero-FPU OpenVG & UI Primitives */
    void       (*gfx_rect_rgba8)(int32_t x, int32_t y, int32_t w, int32_t h,
                                 uint8_t r, uint8_t g, uint8_t b, uint8_t a);
    void       (*gfx_fill_rrect)(int32_t x, int32_t y, int32_t w, int32_t h, int32_t r, uint32_t rgba8);
    void       (*gfx_draw_text)(int32_t x, int32_t y, uint8_t style, uint8_t color_id, const char *utf8);
    int32_t    (*gfx_measure_text)(uint8_t style, const char *utf8);
    uint32_t   (*fw_egl_query_surface)(uint32_t dpy, uint32_t surf, uint32_t attr, int32_t *val);
    void       (*fw_commit_ui)(void);
    /* Declarative UI Registration & 3-Tier Dynamic Refresh */
    S5UiHandle (*ui_add_l1_tab)(const char *title, uint32_t plugin_fourcc);
    S5UiHandle (*ui_add_l2_tab)(S5UiHandle l1_tab, const char *title);
    S5UiHandle (*ui_create_page)(const char *title, uint32_t plugin_fourcc);
    S5UiHandle (*ui_register_item)(S5UiHandle page, const S5UiItemSpec *spec);
    int        (*ui_unregister_item)(S5UiHandle item);
    S5UiHandle (*ui_register_hud)(const S5UiHudSpec *spec);
    int        (*ui_set_hud_visible)(S5UiHandle hud, int visible);
    void       (*ui_invalidate)(void);
    void       (*ui_mark_cfg_dirty)(void);
    void       (*ui_toast)(const char *utf8_msg, uint16_t duration_ms);
    int        (*ui_show_dialog)(const S5UiDialogSpec *spec);
    void       (*ui_close_dialog)(void);
    int        (*ui_is_open)(void);
    void       (*ui_open)(S5UiHandle page);
    void       (*ui_close)(int save_cfg);
    /* Logging & deterministic execution order trace */
    void       (*log_str)(const char *msg);
    void       (*trace_push)(char tag);
    /* Key-Value User Data Service (scoped per normalized mod_name, A/B ping-pong on SD) */
    S5KvHandle  (*kv_open_self)(void);
    const char *(*kv_mod_name)(S5KvHandle h);
    int         (*kv_get_i32)(S5KvHandle h, const char *key, int32_t *out_val);
    int         (*kv_set_i32)(S5KvHandle h, const char *key, int32_t val);
    int         (*kv_get_u32)(S5KvHandle h, const char *key, uint32_t *out_val);
    int         (*kv_set_u32)(S5KvHandle h, const char *key, uint32_t val);
    int         (*kv_get_i64)(S5KvHandle h, const char *key, int64_t *out_val);
    int         (*kv_set_i64)(S5KvHandle h, const char *key, int64_t val);
    int         (*kv_get_str)(S5KvHandle h, const char *key, char *dst, uint32_t cap, uint32_t *out_len);
    int         (*kv_set_str)(S5KvHandle h, const char *key, const char *str);
    int         (*kv_get_blob)(S5KvHandle h, const char *key, void *dst, uint32_t cap, uint32_t *out_len);
    int         (*kv_set_blob)(S5KvHandle h, const char *key, const void *src, uint32_t len);
    int         (*kv_exists)(S5KvHandle h, const char *key, uint8_t *out_type, uint32_t *out_len);
    int         (*kv_del)(S5KvHandle h, const char *key);
    int         (*kv_clear_self)(S5KvHandle h);
    int         (*kv_flush)(void);
    /* Streaming FAT32-8.3-checked DMA-safe Filesystem + Crypto + Cold Reboot */
    int         (*file_validate_83)(const char *path);
    int         (*file_open)(const char *path, uint32_t write_mode, uint32_t *out_fd);
    int         (*file_read)(uint32_t fd, void *dst, uint32_t len, uint32_t *out_read);
    int         (*file_write)(uint32_t fd, const void *src, uint32_t len, uint32_t *out_written);
    int         (*file_close)(uint32_t fd);
    void        (*fw_sha256)(const void *data, uint32_t len, uint8_t *out32);
    void        (*hw_cold_reboot)(void);
    /* General-Purpose Cross-CPU Network Layer (0 overhead when disabled) */
    int         (*net_set_enabled)(int enable);
    int         (*net_is_enabled)(void);
    int         (*net_get_status)(S5NetStatus *out);
    int         (*net_tcp_listen)(uint16_t port, s5_net_accept_cb on_accept, s5_net_event_cb on_event, void *ctx);
    int         (*net_tcp_unlisten)(int32_t listener_id);
    int         (*net_tcp_connect)(uint32_t ipv4_be, uint16_t port, s5_net_event_cb on_event, void *ctx);
    int         (*net_tcp_send)(int32_t conn_id, const void *data, uint32_t len);
    int         (*net_tcp_close)(int32_t conn_id);
    int         (*net_poll)(void);
    /* UDP Datagram Socket API (for KCP, live telemetry, LAN discovery, NTP, etc.) */
    int         (*net_udp_open)(uint16_t local_port, uint32_t flags, s5_net_udp_cb on_event, void *ctx);
    int         (*net_udp_sendto)(int32_t udp_id, uint32_t peer_ipv4_be, uint16_t peer_port,
                                  const void *data, uint32_t len);
    int         (*net_udp_close)(int32_t udp_id);
    /* First-Class Cross-CPU Bluetooth Layer API (MT6630 /dev/stpbt HCI + BLE/Classic Discovery) */
    int         (*bt_set_enabled)(int enable, uint32_t flags);
    int         (*bt_get_status)(S5BtStatus *out);
    int         (*bt_register_cb)(s5_bt_event_cb on_event, void *ctx);
    int         (*bt_unregister_cb)(int32_t handle);
    int         (*bt_hci_send)(const uint8_t *h4_pkt, uint32_t len);
    int         (*bt_scan_start)(uint8_t active, uint16_t interval_ms, uint16_t window_ms, uint8_t mode);
    int         (*bt_scan_stop)(void);
    int         (*bt_adv_start)(const char *name, const uint8_t *mfg_data, uint8_t mfg_len, uint16_t interval_ms);
    int         (*bt_adv_stop)(void);
    /* Plan A: Fixed-Slot Zero-Copy Packet Pool API (64 x 2 KiB TX + 64 x 2 KiB RX) */
    void       *(*net_zc_tx_alloc)(int32_t *out_slot);
    void        (*net_zc_tx_free)(int32_t slot_id);
    int         (*net_zc_tx_send_tcp)(int32_t slot_id, int32_t conn_id, uint32_t len);
    int         (*net_zc_tx_send_udp)(int32_t slot_id, int32_t udp_id, uint32_t peer_ipv4_be,
                                      uint16_t peer_port, uint32_t len);
    int         (*net_zc_rx_retain)(const void *buf);
    void        (*net_zc_rx_release)(int32_t slot_id);
} S5CoreApi;

typedef int (*s5_plugin_init_fn)(const S5CoreApi *api); /* return 0=ok */

typedef struct {
    char     name[S5_PLUGIN_NAME_MAX];
    uint32_t load_base;
    uint32_t payload_size;
    uint32_t bss_size;
    uint32_t crc32;
    int32_t  init_rc;
    uint8_t  status;       /* S5_PLG_* */
    uint8_t  reserved[3];
} S5PluginRecord;

typedef struct {
    uint32_t       magic;                        /* 0x474C5053 ("SPLG") */
    uint8_t        list_found;                   /* 1 if LIST.TXT existed */
    uint8_t        list_drive;                   /* 0='A', 1='B' */
    uint8_t        listed_count;                 /* total valid entries parsed from LIST.TXT */
    uint8_t        loaded_count;                 /* plugins successfully loaded & initialized */
    uint8_t        failed_count;                 /* listed plugins that failed open/crc/reloc/init */
    uint8_t        trace_len;
    uint8_t        reserved[2];
    uint32_t       arena_used_bytes;
    char           trace_buf[S5_PLUGIN_TRACE_MAX];
    S5PluginRecord records[S5_PLUGIN_MAX_COUNT];
} S5PluginLedger;

extern S5PluginLedger g_plugin_ledger;

void s5_plugin_mgr_init(const S5CoreApi *api);
int  s5_plugin_mgr_load_list(void);
void s5_plugin_trace_push(char tag);
void s5_plugin_trace_clear(void);

#endif /* S5_PLUGIN_ABI_H */
