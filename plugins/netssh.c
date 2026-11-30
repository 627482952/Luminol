/* Wi-Fi Hand-Written SSH-2.0 Server Plugin: netssh.s5p (strict FAT32 8.3)
 *
 * Built strictly on top of DevKit's general-purpose s5_net cross-CPU TCP layer:
 *   - Strict Zero-Overhead when disabled (default OFF): no ICC kicks, no SHM touches,
 *     Linux s5netd stays in 0% CPU kernel read(/dev/icc2) sleep.
 *   - Self-contained RFC 4251-4254 SSH-2.0 server (NO Dropbear, NO OpenSSL):
 *       KEX      : curve25519-sha256
 *       Host Key : ssh-ed25519 (seed persisted in KV for stable fingerprint)
 *       Cipher   : chacha20-poly1305@openssh.com (AEAD)
 *       Auth     : password (default "lumixs5", optional A:\SSH.CFG override)
 *   - Commands : reboot, get_file <8.3 path>, send_file <8.3 path>, status, help
 *   - Control Center UI: L1 tab "网络SSH" (all labels use GB2312 L1 + ASCII -> 0B font bloat)
 */
#include "s5_plugin_abi.h"
#include "netssh_inc/s5_ssh_proto.h"
#include "netssh_inc/s5_ssh_cmds.h"

#define FOURCC_NETSSH     0x4853534Eu /* "NSSH" */
#define SSH_DEFAULT_PORT  2222
#define SSH_DEFAULT_PASS  "lumixs5"

void *memset(void *dst, int c, unsigned int n) {
    uint8_t *p = (uint8_t *)dst;
    while (n--) *p++ = (uint8_t)c;
    return dst;
}

void *memcpy(void *dst, const void *src, unsigned int n) {
    uint8_t *d = (uint8_t *)dst;
    const uint8_t *s = (const uint8_t *)src;
    while (n--) *d++ = *s++;
    return dst;
}

static const S5CoreApi *s_api = 0;
static S5KvHandle       s_kv  = S5_KV_INVALID_HANDLE;

static int32_t   s_net_enable   = 0; /* Default OFF -> strict 0 overhead! */
static int32_t   s_ssh_enable   = 1; /* Auto-listen when net layer enabled */
static int32_t   s_ssh_port     = SSH_DEFAULT_PORT;
static int32_t   s_listener_id  = -1;
static uint32_t  s_rng_counter  = 0u;
static uint8_t   s_rng_state[32];
static uint8_t   s_custom_pass  = 0u;
static char      s_cfg_pass[32];
static uint8_t   s_host_seed[32];
static SshServer s_ssh_srv;

/* ============================================================================
 * Helpers (Zero-libc, Zero-FPU, stack-bounded)
 * ============================================================================ */

static void netssh_append_str(char *buf, uint32_t *pos, uint32_t cap, const char *s) {
    while (s && *s && *pos + 1u < cap) buf[(*pos)++] = *s++;
    if (cap > 0u) buf[*pos] = '\0';
}

static void netssh_append_u32(char *buf, uint32_t *pos, uint32_t cap, uint32_t v) {
    char tmp[12];
    uint32_t n = ssh_fmt_u32(tmp, v);
    for (uint32_t i = 0u; i < n && *pos + 1u < cap; ++i) buf[(*pos)++] = tmp[i];
    if (cap > 0u) buf[*pos] = '\0';
}

static void netssh_append_ipv4(char *buf, uint32_t *pos, uint32_t cap, uint32_t ip_be) {
    uint8_t b0 = (uint8_t)(ip_be & 0xFFu);
    uint8_t b1 = (uint8_t)((ip_be >> 8) & 0xFFu);
    uint8_t b2 = (uint8_t)((ip_be >> 16) & 0xFFu);
    uint8_t b3 = (uint8_t)((ip_be >> 24) & 0xFFu);
    netssh_append_u32(buf, pos, cap, b0); netssh_append_str(buf, pos, cap, ".");
    netssh_append_u32(buf, pos, cap, b1); netssh_append_str(buf, pos, cap, ".");
    netssh_append_u32(buf, pos, cap, b2); netssh_append_str(buf, pos, cap, ".");
    netssh_append_u32(buf, pos, cap, b3);
}

static void netssh_load_cfg_pass(void) {
    /* Default password, optionally overridden by A:\SSH.CFG or B:\SSH.CFG (line starting with "pass=") */
    const char *def = SSH_DEFAULT_PASS;
    uint32_t n = 0u;
    while (def[n] && n + 1u < sizeof(s_cfg_pass)) { s_cfg_pass[n] = def[n]; n++; }
    s_cfg_pass[n] = '\0';
    s_custom_pass = 0u;

    static const char *const PATHS[2] = { "A:\\SSH.CFG", "B:\\SSH.CFG" };
    char buf[128];
    for (uint32_t d = 0u; d < 2u; ++d) {
        uint32_t got = 0u;
        if (s_api->file_read_all(PATHS[d], buf, sizeof(buf) - 1u, &got) == 0 && got > 5u) {
            buf[got] = '\0';
            uint32_t i = 0u;
            while (i < got) {
                while (i < got && (buf[i] == ' ' || buf[i] == '\t')) i++;
                if (i < got && buf[i] != '#' && buf[i] != ';' &&
                    i + 5u < got &&
                    buf[i]=='p' && buf[i+1]=='a' && buf[i+2]=='s' && buf[i+3]=='s' && buf[i+4]=='=') {
                    uint32_t j = 0u;
                    const char *p = buf + i + 5u;
                    while (p[j] && p[j] != '\r' && p[j] != '\n' && p[j] != ' ' && p[j] != '\t' &&
                           j + 1u < sizeof(s_cfg_pass)) {
                        s_cfg_pass[j] = p[j];
                        j++;
                    }
                    if (j > 0u) {
                        s_cfg_pass[j] = '\0';
                        s_custom_pass = 1u;
                        return;
                    }
                }
                while (i < got && buf[i] != '\n') i++;
                if (i < got && buf[i] == '\n') i++;
            }
        }
    }
}

/* ============================================================================
 * SshBackend -> S5CoreApi Wiring
 * ============================================================================ */

static int be_tcp_send(void *ctx, int32_t cid, const void *data, uint32_t len) {
    (void)ctx;
    return s_api->net_tcp_send(cid, data, len);
}

static void be_tcp_close(void *ctx, int32_t cid) {
    (void)ctx;
    (void)s_api->net_tcp_close(cid);
}

static int be_file_open(void *ctx, const char *path, uint32_t wr, uint32_t *out_fd) {
    (void)ctx;
    return s_api->file_open(path, wr, out_fd);
}

static int be_file_read(void *ctx, uint32_t fd, void *dst, uint32_t len, uint32_t *out_r) {
    (void)ctx;
    return s_api->file_read(fd, dst, len, out_r);
}

static int be_file_write(void *ctx, uint32_t fd, const void *src, uint32_t len, uint32_t *out_w) {
    (void)ctx;
    return s_api->file_write(fd, src, len, out_w);
}

static int be_file_close(void *ctx, uint32_t fd) {
    (void)ctx;
    return s_api->file_close(fd);
}

static void be_on_reboot(void *ctx) {
    (void)ctx;
    s_api->log_str("[netssh] executing safe cold reboot\n");
    s_api->yield_ms(200u);
    s_api->hw_cold_reboot();
}

static void netssh_reseed_rng(void) {
    /* Forward-secret SHA-256 sponge reseed combining:
     *   - Previous 32B secret state
     *   - Per-body unique factory calibration (eep_adj @ 0x062E0000, first 64 B)
     *   - CPU3 Linux /dev/urandom 32B seed from SHM (only touched when net is enabled)
     *   - Hardware 1ms RTOS tick @ 0x08AB6398 + monotonic counter */
    uint8_t mix[136];
    uint32_t tick = *(const volatile uint32_t *)(uintptr_t)0x08AB6398u;
    s_rng_counter++;
    ssh_memcpy(mix + 0, s_rng_state, 32u);
    ssh_wr32le(mix + 32, tick);
    ssh_wr32le(mix + 36, s_rng_counter);
    const volatile uint8_t *eep = (const volatile uint8_t *)(uintptr_t)0x062E0000u;
    for (uint32_t i = 0u; i < 64u; ++i) mix[40u + i] = eep[i];
    if (s_api && s_api->net_is_enabled()) {
        const volatile S5NetShmHdr *hdr = (const volatile S5NetShmHdr *)(uintptr_t)S5_NET_SHM_PHYS_ADDR;
        if (hdr->magic == S5_NET_SHM_MAGIC && hdr->linux_ready) {
            for (uint32_t i = 0u; i < 32u; ++i) mix[104u + i] = hdr->entropy[i];
        } else {
            ssh_memcpy(mix + 104, s_host_seed, 32u);
        }
    } else {
        ssh_memcpy(mix + 104, s_host_seed, 32u);
    }
    s_api->fw_sha256(mix, sizeof(mix), s_rng_state);
    ssh_memset(mix, 0u, sizeof(mix));
}

static void be_get_random(void *ctx, uint8_t *dst, uint32_t len) {
    (void)ctx;
    /* Forward-secret SHA-256 CTR/sponge: each block derives output and immediately
     * ratchets s_rng_state with domain separation so plaintext KEXINIT cookie can
     * never invert or predict subsequent ephemeral X25519 keys. */
    netssh_reseed_rng();
    uint8_t blk_in[40], digest[32];
    uint32_t off = 0u;
    while (off < len) {
        s_rng_counter++;
        ssh_memcpy(blk_in, s_rng_state, 32u);
        ssh_wr32le(blk_in + 32, s_rng_counter);
        ssh_wr32le(blk_in + 36, 0x4F555431u); /* "OUT1" */
        s_api->fw_sha256(blk_in, sizeof(blk_in), digest);
        uint32_t take = (len - off > 32u) ? 32u : (len - off);
        ssh_memcpy(dst + off, digest, take);
        off += take;
        /* Ratchet internal state so disclosed output cannot recover future outputs */
        ssh_wr32le(blk_in + 36, 0x524B5931u); /* "RKY1" */
        s_api->fw_sha256(blk_in, sizeof(blk_in), s_rng_state);
    }
    ssh_memset(blk_in, 0u, sizeof(blk_in));
    ssh_memset(digest, 0u, sizeof(digest));
}

static void be_log_str(void *ctx, const char *msg) {
    (void)ctx;
    s_api->log_str(msg);
}

static int be_exec_ext(void *ctx, SshServer *srv, const char *verb, const char *arg, int from_shell) {
    (void)ctx;
    return s5_ssh_exec_ext(s_api, srv, verb, arg, from_shell);
}

/* ============================================================================
 * s5_net Callbacks -> SshServer
 * ============================================================================ */

static void netssh_on_accept(void *ctx, int32_t lid, int32_t cid, uint32_t ip, uint16_t port) {
    (void)ctx; (void)lid; (void)ip; (void)port;
    ssh_server_on_accept(&s_ssh_srv, cid);
    s_api->ui_invalidate();
}

static void netssh_on_event(void *ctx, int32_t cid, uint32_t ev, const uint8_t *data, uint32_t len) {
    (void)ctx;
    if (ev == S5_NET_EV_DATA) {
        ssh_server_on_data(&s_ssh_srv, cid, data, len);
    } else if (ev == S5_NET_EV_CLOSED) {
        ssh_server_on_close(&s_ssh_srv, cid);
        s_api->ui_invalidate();
    } else if (ev == S5_NET_EV_TICK) {
        s5_ssh_watch_tick();
        ssh_server_tick(&s_ssh_srv);
    }
}

/* ============================================================================
 * Apply Enable / Disable & Listener Lifecycle
 * ============================================================================ */

static void netssh_stop_listener(void) {
    if (s_ssh_srv.sess.active) {
        ssh_abort_session(&s_ssh_srv);
    }
    if (s_listener_id >= 0) {
        (void)s_api->net_tcp_unlisten(s_listener_id);
        s_listener_id = -1;
    }
}

static void netssh_apply_state(void) {
    if (!s_net_enable) {
        s5_ssh_debug_cleanup(s_api);
        netssh_stop_listener();
        (void)s_api->net_set_enabled(0);
        return;
    }
    if (!s_api->net_is_enabled()) {
        netssh_load_cfg_pass();
        SshBackend be = {
            0, be_tcp_send, be_tcp_close,
            be_file_open, be_file_read, be_file_write, be_file_close,
            be_on_reboot, be_get_random, be_log_str, be_exec_ext
        };
        ssh_server_init(&s_ssh_srv, &be, s_host_seed, s_cfg_pass);
        (void)s_api->net_set_enabled(1);
    }
    if (s_ssh_enable) {
        if (s_listener_id < 0) {
            s_listener_id = s_api->net_tcp_listen((uint16_t)s_ssh_port,
                                                  netssh_on_accept, netssh_on_event, 0);
        }
    } else {
        netssh_stop_listener();
    }
}

/* ============================================================================
 * DevKit Control Center UI Callbacks (GB2312 L1 + ASCII only -> 0B font bloat)
 * ============================================================================ */

static int32_t ui_get_net_en(void *ctx)  { (void)ctx; return s_net_enable; }
static void    ui_set_net_en(void *ctx, int32_t v) {
    (void)ctx;
    s_net_enable = v ? 1 : 0;
    netssh_apply_state();
    if (s_kv != S5_KV_INVALID_HANDLE) (void)s_api->kv_set_i32(s_kv, "net_en", s_net_enable);
    s_api->ui_toast(s_net_enable ? "网络层已开启" : "网络层已关闭 (0开销)", 1500u);
    s_api->ui_invalidate();
}

static int32_t ui_get_ssh_en(void *ctx)  { (void)ctx; return s_ssh_enable; }
static void    ui_set_ssh_en(void *ctx, int32_t v) {
    (void)ctx;
    s_ssh_enable = v ? 1 : 0;
    netssh_apply_state();
    if (s_kv != S5_KV_INVALID_HANDLE) (void)s_api->kv_set_i32(s_kv, "ssh_en", s_ssh_enable);
    s_api->ui_invalidate();
}

static int32_t ui_get_port(void *ctx)    { (void)ctx; return s_ssh_port; }
static void    ui_set_port(void *ctx, int32_t v) {
    (void)ctx;
    if (v < 22) v = 22;
    if (v > 9999) v = 9999;
    if (v != s_ssh_port) {
        s_ssh_port = v;
        if (s_net_enable && s_ssh_enable) {
            netssh_stop_listener();
            netssh_apply_state();
        }
        if (s_kv != S5_KV_INVALID_HANDLE) (void)s_api->kv_set_i32(s_kv, "port", s_ssh_port);
        s_api->ui_invalidate();
    }
}

static void ui_fmt_status(void *ctx, char *buf, uint32_t cap) {
    (void)ctx;
    uint32_t pos = 0u;
    if (!s_net_enable) {
        netssh_append_str(buf, &pos, cap, "已关闭 (零开销)");
        return;
    }
    S5NetStatus st;
    if (s_api->net_get_status(&st) != S5_NET_OK || !st.linux_ready) {
        netssh_append_str(buf, &pos, cap, "等待CPU3桥接...");
        return;
    }
    if (!st.wifi_up || st.ipv4_be == 0u) {
        netssh_append_str(buf, &pos, cap, "就绪 / 请开原厂Wi-Fi");
        return;
    }
    netssh_append_ipv4(buf, &pos, cap, st.ipv4_be);
    netssh_append_str(buf, &pos, cap, ":");
    netssh_append_u32(buf, &pos, cap, (uint32_t)s_ssh_port);
}

static void ui_fmt_stats(void *ctx, char *buf, uint32_t cap) {
    (void)ctx;
    uint32_t pos = 0u;
    netssh_append_str(buf, &pos, cap, s_custom_pass ? "自定义口令" : "默认口令");
    netssh_append_str(buf, &pos, cap, " 会话:");
    netssh_append_u32(buf, &pos, cap, s_ssh_srv.total_sessions);
    netssh_append_str(buf, &pos, cap, " 命令:");
    netssh_append_u32(buf, &pos, cap, s_ssh_srv.cmd_count);
}

static void ui_reboot_dlg_cb(void *ctx, int32_t btn) {
    (void)ctx;
    if (btn == 1) {
        s_api->hw_cold_reboot();
    }
}

static void ui_action_reboot(void *ctx) {
    (void)ctx;
    S5UiDialogSpec dlg = {
        .title       = "确认冷重启",
        .message     = "将保存配置并执行相机硬件冷重启\n请确保未在读写SD卡",
        .btn_left    = "取消",
        .btn_right   = "重启",
        .default_btn = 0u,
        .ctx         = 0,
        .on_result   = ui_reboot_dlg_cb,
    };
    (void)s_api->ui_show_dialog(&dlg);
}

/* ============================================================================
 * Plugin Entry Point
 * ============================================================================ */

__attribute__((section(".text.s5_plugin_init")))
int s5_plugin_init(const S5CoreApi *api) {
    if (!api || api->abi_major != S5_PLUGIN_ABI_MAJOR || api->struct_size < sizeof(S5CoreApi))
        return -1;
    s_api = api;
    s_listener_id = -1;
    s_net_enable  = 0;
    s_ssh_enable  = 1;
    s_ssh_port    = SSH_DEFAULT_PORT;

    /* Load persisted settings & deterministic Ed25519 host key seed from KV */
    s_kv = api->kv_open_self();
    int32_t v = 0;
    if (s_kv != S5_KV_INVALID_HANDLE) {
        if (api->kv_get_i32(s_kv, "net_en", &v) == S5_KV_OK) s_net_enable = v ? 1 : 0;
        if (api->kv_get_i32(s_kv, "ssh_en", &v) == S5_KV_OK) s_ssh_enable = v ? 1 : 0;
        if (api->kv_get_i32(s_kv, "port", &v) == S5_KV_OK && v >= 22 && v <= 9999) s_ssh_port = v;
        uint32_t slen = 0u;
        if (api->kv_get_blob(s_kv, "hseed", s_host_seed, 32u, &slen) != S5_KV_OK || slen != 32u) {
            /* Derive unique per-camera Ed25519 host key seed from factory unique eep_adj
             * (0x062E0000, 128B) + RTOS tick, then persist in KV for stable SSH fingerprint. */
            uint8_t seed_in[136];
            const volatile uint8_t *eep = (const volatile uint8_t *)(uintptr_t)0x062E0000u;
            for (uint32_t i = 0u; i < 128u; ++i) seed_in[i] = eep[i];
            uint32_t tick = *(const volatile uint32_t *)(uintptr_t)0x08AB6398u;
            ssh_wr32le(seed_in + 128, tick);
            ssh_wr32le(seed_in + 132, 0x484B4559u); /* "HKEY" */
            api->fw_sha256(seed_in, sizeof(seed_in), s_host_seed);
            ssh_memset(seed_in, 0u, sizeof(seed_in));
            (void)api->kv_set_blob(s_kv, "hseed", s_host_seed, 32u);
        }
    } else {
        uint8_t seed_in[136];
        const volatile uint8_t *eep = (const volatile uint8_t *)(uintptr_t)0x062E0000u;
        for (uint32_t i = 0u; i < 128u; ++i) seed_in[i] = eep[i];
        uint32_t tick = *(const volatile uint32_t *)(uintptr_t)0x08AB6398u;
        ssh_wr32le(seed_in + 128, tick);
        ssh_wr32le(seed_in + 132, 0x484B4559u);
        api->fw_sha256(seed_in, sizeof(seed_in), s_host_seed);
        ssh_memset(seed_in, 0u, sizeof(seed_in));
    }
    netssh_reseed_rng();

    /* Register Luminol L1 Tab "网络SSH" */
    S5UiHandle tab = api->ui_add_l1_tab("网络SSH", FOURCC_NETSSH);
    if (tab != S5_UI_INVALID_HANDLE) {
        S5UiItemSpec it_net = {
            .plugin_fourcc = FOURCC_NETSSH, .item_id = 1u,
            .kind = S5_UI_TOGGLE, .flags = S5_UI_FLAG_HIGHLIGHT_ON,
            .label = "网络层总开关",
            .get_val = ui_get_net_en, .set_val = ui_set_net_en,
        };
        S5UiItemSpec it_ssh = {
            .plugin_fourcc = FOURCC_NETSSH, .item_id = 2u,
            .kind = S5_UI_TOGGLE, .flags = S5_UI_FLAG_HIGHLIGHT_ON,
            .label = "SSH 服务",
            .get_val = ui_get_ssh_en, .set_val = ui_set_ssh_en,
        };
        S5UiItemSpec it_port = {
            .plugin_fourcc = FOURCC_NETSSH, .item_id = 3u,
            .kind = S5_UI_INT, .flags = S5_UI_FLAG_NONE,
            .label = "SSH 端口",
            .int_min = 22, .int_max = 9999, .int_step = 1, .int_fast_step = 100,
            .get_val = ui_get_port, .set_val = ui_set_port,
        };
        S5UiItemSpec it_st = {
            .plugin_fourcc = FOURCC_NETSSH, .item_id = 4u,
            .kind = S5_UI_INFO, .flags = S5_UI_FLAG_LIVE,
            .label = "连接地址", .refresh_ms = 500u,
            .format_val = ui_fmt_status,
        };
        S5UiItemSpec it_stat = {
            .plugin_fourcc = FOURCC_NETSSH, .item_id = 5u,
            .kind = S5_UI_INFO, .flags = S5_UI_FLAG_LIVE,
            .label = "认证与统计", .refresh_ms = 500u,
            .format_val = ui_fmt_stats,
        };
        S5UiItemSpec it_reb = {
            .plugin_fourcc = FOURCC_NETSSH, .item_id = 6u,
            .kind = S5_UI_ACTION, .flags = S5_UI_FLAG_NONE,
            .label = "相机冷重启",
            .on_action = ui_action_reboot,
        };
        (void)api->ui_register_item(tab, &it_net);
        (void)api->ui_register_item(tab, &it_ssh);
        (void)api->ui_register_item(tab, &it_port);
        (void)api->ui_register_item(tab, &it_st);
        (void)api->ui_register_item(tab, &it_stat);
        (void)api->ui_register_item(tab, &it_reb);
    }

    /* Strictly zero overhead on boot when s_net_enable == 0! */
    if (s_net_enable) netssh_apply_state();

    api->trace_push('N');
    api->log_str("[netssh] init ok\n");
    return 0;
}
