#ifndef S5_SSH_PROTO_H
#define S5_SSH_PROTO_H

/* ============================================================================
 * Minimal Standard RFC 4251-4254 SSH-2.0 Server Engine for LumiMod DC-S5
 *
 * Negotiates modern OpenSSH defaults out-of-the-box (ZERO Dropbear, ZERO OpenSSL):
 *   - KEX       : curve25519-sha256 / curve25519-sha256@libssh.org
 *   - Host Key  : ssh-ed25519
 *   - Cipher    : chacha20-poly1305@openssh.com (AEAD)
 *   - Auth      : password
 *   - Channels  : session -> exec & shell
 *   - Commands  : reboot, get_file <8.3 path>, send_file <8.3 path>, status, help
 *
 * Pure freestanding C, Zero-FPU, Zero-libgcc, stack-bounded (<= 512 B/func).
 * ============================================================================ */

#include <stdint.h>
#include "s5_ssh_crypto.h"

/* SSH message numbers */
#define SSH_MSG_DISCONNECT               1u
#define SSH_MSG_IGNORE                   2u
#define SSH_MSG_UNIMPLEMENTED            3u
#define SSH_MSG_DEBUG                    4u
#define SSH_MSG_SERVICE_REQUEST          5u
#define SSH_MSG_SERVICE_ACCEPT           6u
#define SSH_MSG_EXT_INFO                 7u
#define SSH_MSG_KEXINIT                 20u
#define SSH_MSG_NEWKEYS                 21u
#define SSH_MSG_KEX_ECDH_INIT           30u
#define SSH_MSG_KEX_ECDH_REPLY          31u
#define SSH_MSG_USERAUTH_REQUEST        50u
#define SSH_MSG_USERAUTH_FAILURE        51u
#define SSH_MSG_USERAUTH_SUCCESS        52u
#define SSH_MSG_GLOBAL_REQUEST          80u
#define SSH_MSG_REQUEST_FAILURE         82u
#define SSH_MSG_CHANNEL_OPEN            90u
#define SSH_MSG_CHANNEL_OPEN_CONFIRM    91u
#define SSH_MSG_CHANNEL_OPEN_FAILURE    92u
#define SSH_MSG_CHANNEL_WINDOW_ADJUST   93u
#define SSH_MSG_CHANNEL_DATA            94u
#define SSH_MSG_CHANNEL_EXTENDED_DATA   95u
#define SSH_MSG_CHANNEL_EOF             96u
#define SSH_MSG_CHANNEL_CLOSE           97u
#define SSH_MSG_CHANNEL_REQUEST         98u
#define SSH_MSG_CHANNEL_SUCCESS         99u
#define SSH_MSG_CHANNEL_FAILURE        100u

#define SSH_SERVER_BANNER  "SSH-2.0-LumiMod_1.0"
#define SSH_RX_BUF_CAP     4096u
#define SSH_TX_BUF_CAP     4096u
#define SSH_KEX_BUF_CAP    2048u
#define SSH_IO_CHUNK_SIZE  1024u
#define SSH_LOCAL_WIN_INIT 65536u
#define SSH_MAX_AUTH_FAILS 5u
#define SSH_HANDSHAKE_TIMEOUT_TICKS 1500u  /* ~30s @ 50Hz */
#define SSH_IDLE_TIMEOUT_TICKS      15000u /* ~300s @ 50Hz */

typedef enum {
    SSH_ST_IDLE = 0,
    SSH_ST_BANNER,
    SSH_ST_KEXINIT,
    SSH_ST_KEX_DH,
    SSH_ST_NEWKEYS,
    SSH_ST_SERVICE,
    SSH_ST_AUTH,
    SSH_ST_CONN,
    SSH_ST_CLOSING
} SshState;

typedef enum {
    SSH_CMD_NONE = 0,
    SSH_CMD_SHELL,
    SSH_CMD_GET_FILE,
    SSH_CMD_SEND_FILE,
    SSH_CMD_MEM_DUMP,
    SSH_CMD_REBOOT_PENDING
} SshCmdMode;

struct SshServer;

typedef struct {
    void    *ctx;
    int    (*tcp_send)(void *ctx, int32_t conn_id, const void *data, uint32_t len);
    void   (*tcp_close)(void *ctx, int32_t conn_id);
    int    (*file_open)(void *ctx, const char *path, uint32_t write_mode, uint32_t *out_fd);
    int    (*file_read)(void *ctx, uint32_t fd, void *dst, uint32_t len, uint32_t *out_read);
    int    (*file_write)(void *ctx, uint32_t fd, const void *src, uint32_t len, uint32_t *out_written);
    int    (*file_close)(void *ctx, uint32_t fd);
    void   (*on_reboot)(void *ctx);
    void   (*get_random)(void *ctx, uint8_t *dst, uint32_t len);
    void   (*log_str)(void *ctx, const char *msg);
    /* Optional extended command dispatcher: returns 1 if handled, 0 if unknown */
    int    (*exec_ext)(void *ctx, struct SshServer *srv, const char *verb, const char *arg, int from_shell);
} SshBackend;

typedef struct {
    uint8_t    active;
    uint8_t    state;
    uint8_t    rx_enc;
    uint8_t    tx_enc;
    uint8_t    has_session_id;
    uint8_t    chan_open;
    uint8_t    cmd_mode;
    uint8_t    file_open_flag;
    uint8_t    auth_fails;
    uint8_t    skip_kex_guess;
    uint8_t    pad2[2];

    int32_t    conn_id;
    uint32_t   rx_seq;
    uint32_t   tx_seq;
    uint32_t   idle_ticks;

    uint32_t   local_chan;
    uint32_t   remote_chan;
    uint32_t   remote_win;
    uint32_t   remote_maxpkt;
    uint32_t   local_win;

    uint8_t    session_id[32];
    uint8_t    rx_key[64];
    uint8_t    tx_key[64];

    char       client_banner[128];
    uint32_t   client_banner_len;
    uint8_t    client_kexinit[SSH_KEX_BUF_CAP];
    uint32_t   client_kexinit_len;
    uint8_t    server_kexinit[SSH_KEX_BUF_CAP];
    uint32_t   server_kexinit_len;

    uint8_t    rx_buf[SSH_RX_BUF_CAP];
    uint32_t   rx_len;
    uint8_t    tx_buf[SSH_TX_BUF_CAP];

    /* Active file transfer / interactive shell state */
    uint32_t   file_fd;
    uint32_t   file_bytes;
    uint32_t   file_crc;
    char       line_buf[160];
    uint32_t   line_len;
    uint32_t   reboot_ticks;
    uint32_t   pending_len;
    uint8_t    pending_eof;
    uint8_t    pending_pad[3];
    /* Active raw memory dump stream (`mem_dump <addr> <len>`) */
    const volatile uint8_t *mem_ptr;
    uint32_t   mem_off;
    uint32_t   mem_len;
} SshSession;

typedef struct {
    SshSha256  hc;
    uint8_t    e_priv[32];
    uint8_t    qs[32];
    uint8_t    k_raw[32];
    uint8_t    H[32];
    uint8_t    ks_blob[64];
    uint8_t    sig[64];
    uint8_t    sig_blob[96];
} SshKexScratch;

typedef struct SshServer {
    SshBackend    backend;
    uint8_t       host_seed[32];
    uint8_t       host_pk[32];
    char          password[32];
    SshSession    sess;
    SshKexScratch kex_tmp;
    uint32_t      total_sessions;
    uint32_t      cmd_count;
} SshServer;

/* ========================= TINY STRING / CRC HELPERS ===================== */

static uint32_t ssh_strlen(const char *s) {
    uint32_t n = 0u;
    while (s && s[n]) n++;
    return n;
}

static void ssh_memcpy(void *dst, const void *src, uint32_t n) {
    uint8_t *d = (uint8_t *)dst;
    const uint8_t *s = (const uint8_t *)src;
    while (n--) *d++ = *s++;
}

static void ssh_memmove(void *dst, const void *src, uint32_t n) {
    uint8_t *d = (uint8_t *)dst;
    const uint8_t *s = (const uint8_t *)src;
    if (d < s) {
        while (n--) *d++ = *s++;
    } else if (d > s) {
        d += n; s += n;
        while (n--) *--d = *--s;
    }
}

static void ssh_memset(void *dst, uint8_t v, uint32_t n) {
    uint8_t *d = (uint8_t *)dst;
    while (n--) *d++ = v;
}

static int ssh_streq_buf(const uint8_t *buf, uint32_t len, const char *lit) {
    uint32_t n = ssh_strlen(lit);
    if (len != n) return 0;
    for (uint32_t i = 0u; i < n; ++i)
        if (buf[i] != (uint8_t)lit[i]) return 0;
    return 1;
}

static uint32_t ssh_crc32_update(uint32_t crc, const uint8_t *buf, uint32_t len) {
    crc = ~crc;
    for (uint32_t i = 0u; i < len; ++i) {
        crc ^= buf[i];
        for (uint32_t b = 0u; b < 8u; ++b)
            crc = (crc & 1u) ? ((crc >> 1) ^ 0xEDB88320u) : (crc >> 1);
    }
    return ~crc;
}

static uint32_t ssh_fmt_u32(char *dst, uint32_t v) {
    char tmp[12];
    uint32_t n = 0u;
    if (v == 0u) { dst[0] = '0'; return 1u; }
    while (v > 0u) { tmp[n++] = (char)('0' + (v % 10u)); v /= 10u; }
    for (uint32_t i = 0u; i < n; ++i) dst[i] = tmp[n - 1u - i];
    return n;
}

static uint32_t ssh_fmt_hex8(char *dst, uint32_t v) {
    static const char H[16] = "0123456789ABCDEF";
    for (int i = 0; i < 8; ++i) dst[i] = H[(v >> (28 - i * 4)) & 0xFu];
    return 8u;
}

/* ========================= SSH WIRE ENCODE / DECODE ====================== */

typedef struct {
    uint8_t *buf;
    uint32_t pos;
    uint32_t cap;
} SshWriter;

static void sw_u8(SshWriter *w, uint8_t v) {
    if (w->pos < w->cap) w->buf[w->pos++] = v;
}
static void sw_u32(SshWriter *w, uint32_t v) {
    if (w->cap - w->pos >= 4u) { ssh_wr32be(w->buf + w->pos, v); w->pos += 4u; }
}
static void sw_raw(SshWriter *w, const void *p, uint32_t n) {
    if (n <= w->cap - w->pos) { ssh_memcpy(w->buf + w->pos, p, n); w->pos += n; }
}
static void sw_str(SshWriter *w, const void *p, uint32_t n) {
    sw_u32(w, n);
    sw_raw(w, p, n);
}
static void sw_cstr(SshWriter *w, const char *s) {
    sw_str(w, s, ssh_strlen(s));
}

typedef struct {
    const uint8_t *buf;
    uint32_t pos;
    uint32_t len;
} SshReader;

static int sr_u8(SshReader *r, uint8_t *out) {
    if (r->len - r->pos < 1u) return 0;
    *out = r->buf[r->pos++];
    return 1;
}
static int sr_u32(SshReader *r, uint32_t *out) {
    if (r->len - r->pos < 4u) return 0;
    *out = ssh_rd32be(r->buf + r->pos);
    r->pos += 4u;
    return 1;
}
static int sr_str(SshReader *r, const uint8_t **out_p, uint32_t *out_len) {
    uint32_t n = 0u;
    if (!sr_u32(r, &n) || n > r->len - r->pos) return 0;
    *out_p = r->buf + r->pos;
    *out_len = n;
    r->pos += n;
    return 1;
}

static void ssh_sha256_update_str(SshSha256 *c, const void *p, uint32_t n) {
    uint8_t lb[4];
    ssh_wr32be(lb, n);
    ssh_sha256_update(c, lb, 4u);
    if (n > 0u) ssh_sha256_update(c, p, n);
}

static void ssh_sha256_update_mpint(SshSha256 *c, const uint8_t *be, uint32_t n) {
    uint32_t i = 0u;
    while (i < n && be[i] == 0u) i++;
    uint32_t rem = n - i;
    if (rem == 0u) {
        uint8_t z[4] = {0,0,0,0};
        ssh_sha256_update(c, z, 4u);
        return;
    }
    int need_zero = (be[i] & 0x80u) != 0u;
    uint8_t lb[4];
    ssh_wr32be(lb, rem + (uint32_t)need_zero);
    ssh_sha256_update(c, lb, 4u);
    if (need_zero) {
        uint8_t z = 0u;
        ssh_sha256_update(c, &z, 1u);
    }
    ssh_sha256_update(c, be + i, rem);
}

/* ========================= PACKET FRAMING TX ============================= */

static void ssh_server_on_close(SshServer *srv, int32_t conn_id);

static void ssh_abort_session(SshServer *srv) {
    SshSession *s = &srv->sess;
    if (!s->active) return;
    int32_t cid = s->conn_id;
    s->state = SSH_ST_CLOSING;
    srv->backend.tcp_close(srv->backend.ctx, cid);
    ssh_server_on_close(srv, cid);
}

static int ssh_send_pkt(SshServer *srv, const uint8_t *payload, uint32_t payload_len) {
    SshSession *s = &srv->sess;
    if (!s->active || s->state == SSH_ST_CLOSING) return -1;
    if (payload_len + 64u > SSH_TX_BUF_CAP) return -1;
    if (s->tx_seq == 0xFFFFFFFFu) {
        ssh_abort_session(srv);
        return -1;
    }

    uint32_t block = 8u;
    /* OpenSSH chacha20-poly1305 aligns packet_length (excluding 4B AAD) to 8;
     * plaintext RFC 4253 aligns (4 + packet_length) to 8. Both are multiples of 8! */
    uint32_t unpadded = s->tx_enc ? (1u + payload_len) : (5u + payload_len);
    uint32_t pad_len = block - (unpadded % block);
    if (pad_len < 4u) pad_len += block;
    uint32_t pkt_len = 1u + payload_len + pad_len;

    uint8_t *out = s->tx_buf;
    ssh_wr32be(out, pkt_len);
    out[4] = (uint8_t)pad_len;
    ssh_memcpy(out + 5, payload, payload_len);
    for (uint32_t i = 0u; i < pad_len; ++i) out[5u + payload_len + i] = 0u;

    uint32_t wire_len = 4u + pkt_len;
    if (s->tx_enc) {
        uint8_t poly_blk[64];
        /* K_1 = tx_key[32..63] encrypts 4B length with counter=0 */
        ssh_chacha20_xor(out, out, 4u, s->tx_key + 32, 0u, (uint64_t)s->tx_seq);
        /* K_2 = tx_key[0..31] counter=0 -> Poly1305 key; counter=1.. -> payload */
        ssh_chacha20_block(poly_blk, s->tx_key, 0u, (uint64_t)s->tx_seq);
        ssh_chacha20_xor(out + 4, out + 4, pkt_len, s->tx_key, 1u, (uint64_t)s->tx_seq);
        ssh_poly1305_mac(out + wire_len, out, wire_len, poly_blk);
        wire_len += 16u;
    }
    int rc = srv->backend.tcp_send(srv->backend.ctx, s->conn_id, out, wire_len);
    if (rc == (int)wire_len) {
        s->tx_seq++;
        return 0;
    }
    if (rc == -3) return -3; /* S5_NET_ERR_FULL: caller may retry without advancing tx_seq */
    ssh_abort_session(srv);
    return -1;
}

/* ========================= CHANNEL HELPERS =============================== */

static uint8_t s_ssh_pkt_scratch[2048];

static int ssh_send_chan_data(SshServer *srv, const void *data, uint32_t len, int is_stderr) {
    SshSession *s = &srv->sess;
    if (!s->chan_open || len == 0u) return 0;
    const uint8_t *p = (const uint8_t *)data;
    while (len > 0u) {
        uint32_t chunk = len;
        if (chunk > SSH_IO_CHUNK_SIZE) chunk = SSH_IO_CHUNK_SIZE;
        if (s->remote_maxpkt > 0u && chunk > s->remote_maxpkt) chunk = s->remote_maxpkt;
        SshWriter w = { s_ssh_pkt_scratch, 0u, sizeof(s_ssh_pkt_scratch) };
        if (is_stderr) {
            sw_u8(&w, SSH_MSG_CHANNEL_EXTENDED_DATA);
            sw_u32(&w, s->remote_chan);
            sw_u32(&w, 1u); /* SSH_EXTENDED_DATA_STDERR */
            sw_str(&w, p, chunk);
        } else {
            sw_u8(&w, SSH_MSG_CHANNEL_DATA);
            sw_u32(&w, s->remote_chan);
            sw_str(&w, p, chunk);
        }
        int rc = ssh_send_pkt(srv, w.buf, w.pos);
        if (rc != 0) return rc;
        if (s->remote_win >= chunk) s->remote_win -= chunk; else s->remote_win = 0u;
        p += chunk;
        len -= chunk;
    }
    return 0;
}

static void ssh_send_chan_str(SshServer *srv, const char *str, int is_stderr) {
    (void)ssh_send_chan_data(srv, str, ssh_strlen(str), is_stderr);
}

static void ssh_send_win_adjust(SshServer *srv, uint32_t add_bytes) {
    SshSession *s = &srv->sess;
    if (!s->chan_open || add_bytes == 0u) return;
    uint8_t pkt[9];
    pkt[0] = SSH_MSG_CHANNEL_WINDOW_ADJUST;
    ssh_wr32be(pkt + 1, s->remote_chan);
    ssh_wr32be(pkt + 5, add_bytes);
    s->local_win += add_bytes;
    ssh_send_pkt(srv, pkt, 9u);
}

static void ssh_finish_channel(SshServer *srv, uint32_t exit_code) {
    SshSession *s = &srv->sess;
    if (!s->chan_open) return;

    if (s->file_open_flag) {
        (void)srv->backend.file_close(srv->backend.ctx, s->file_fd);
        s->file_open_flag = 0u;
    }

    /* exit-status request */
    SshWriter w = { s_ssh_pkt_scratch, 0u, sizeof(s_ssh_pkt_scratch) };
    sw_u8(&w, SSH_MSG_CHANNEL_REQUEST);
    sw_u32(&w, s->remote_chan);
    sw_cstr(&w, "exit-status");
    sw_u8(&w, 0u); /* want_reply = false */
    sw_u32(&w, exit_code);
    ssh_send_pkt(srv, w.buf, w.pos);

    /* EOF + CLOSE */
    uint8_t msg[5];
    msg[0] = SSH_MSG_CHANNEL_EOF;
    ssh_wr32be(msg + 1, s->remote_chan);
    ssh_send_pkt(srv, msg, 5u);

    msg[0] = SSH_MSG_CHANNEL_CLOSE;
    ssh_wr32be(msg + 1, s->remote_chan);
    ssh_send_pkt(srv, msg, 5u);

    s->chan_open = 0u;
    if (s->cmd_mode != SSH_CMD_REBOOT_PENDING)
        s->cmd_mode = SSH_CMD_NONE;
}

/* ========================= COMMAND EXECUTION ============================= */

static inline void ssh_start_mem_stream(SshServer *srv, const volatile uint8_t *ptr, uint32_t len) {
    SshSession *s = &srv->sess;
    s->mem_ptr     = ptr;
    s->mem_off     = 0u;
    s->mem_len     = len;
    s->pending_len = 0u;
    s->pending_eof = 0u;
    s->cmd_mode    = SSH_CMD_MEM_DUMP;
}

static void ssh_exec_command(SshServer *srv, const char *cmdline, int from_shell) {
    SshSession *s = &srv->sess;
    srv->cmd_count++;

    /* Skip leading spaces */
    while (*cmdline == ' ' || *cmdline == '\t') cmdline++;
    /* Parse verb */
    char verb[24];
    uint32_t vn = 0u;
    while (cmdline[vn] && cmdline[vn] != ' ' && cmdline[vn] != '\t' &&
           cmdline[vn] != '\r' && cmdline[vn] != '\n' && vn + 1u < sizeof(verb)) {
        verb[vn] = cmdline[vn];
        vn++;
    }
    verb[vn] = '\0';
    const char *arg = cmdline + vn;
    while (*arg == ' ' || *arg == '\t') arg++;
    /* Close any previously open file handle to prevent FD leaks */
    if (s->file_open_flag) {
        (void)srv->backend.file_close(srv->backend.ctx, s->file_fd);
        s->file_open_flag = 0u;
    }
    s->pending_len = 0u;
    s->pending_eof = 0u;

    /* Trim trailing whitespace from arg into local path buffer; reject silent truncation */
    char path[96];
    uint32_t pn = 0u;
    int path_too_long = 0;
    while (arg[pn] && arg[pn] != '\r' && arg[pn] != '\n') {
        if (pn + 1u >= sizeof(path)) { path_too_long = 1; break; }
        path[pn] = arg[pn];
        pn++;
    }
    while (pn > 0u && (path[pn - 1u] == ' ' || path[pn - 1u] == '\t')) pn--;
    path[pn] = '\0';

    if (ssh_streq_buf((const uint8_t *)verb, vn, "reboot")) {
        ssh_send_chan_str(srv, "OK rebooting camera...\n", 0);
        s->cmd_mode = SSH_CMD_REBOOT_PENDING;
        s->reboot_ticks = 3u;
        ssh_finish_channel(srv, 0u);
    } else if (ssh_streq_buf((const uint8_t *)verb, vn, "get_file")) {
        if (from_shell) {
            ssh_send_chan_str(srv, "ERR use non-interactive exec: ssh ... \"get_file A:\\FILE.EXT\"\n", 1);
            return;
        }
        if (pn == 0u || path_too_long) {
            ssh_send_chan_str(srv, "ERR usage: get_file A:\\FILE.EXT (FAT32 8.3)\n", 1);
            ssh_finish_channel(srv, 1u);
            return;
        }
        uint32_t fd = 0u;
        if (srv->backend.file_open(srv->backend.ctx, path, 0u, &fd) != 0) {
            ssh_send_chan_str(srv, "ERR open failed (check FAT32 8.3 path & SD card)\n", 1);
            ssh_finish_channel(srv, 1u);
            return;
        }
        s->file_fd = fd;
        s->file_open_flag = 1u;
        s->file_bytes = 0u;
        s->file_crc = 0u;
        s->cmd_mode = SSH_CMD_GET_FILE;
        /* Stream immediately as much as peer window allows */
    } else if (ssh_streq_buf((const uint8_t *)verb, vn, "send_file")) {
        if (from_shell) {
            ssh_send_chan_str(srv, "ERR use non-interactive exec: ssh ... \"send_file A:\\FILE.EXT\" < file\n", 1);
            return;
        }
        if (pn == 0u || path_too_long) {
            ssh_send_chan_str(srv, "ERR usage: send_file A:\\FILE.EXT (FAT32 8.3)\n", 1);
            ssh_finish_channel(srv, 1u);
            return;
        }
        uint32_t fd = 0u;
        if (srv->backend.file_open(srv->backend.ctx, path, 1u, &fd) != 0) {
            ssh_send_chan_str(srv, "ERR create failed (check FAT32 8.3 path & SD card)\n", 1);
            ssh_finish_channel(srv, 1u);
            return;
        }
        s->file_fd = fd;
        s->file_open_flag = 1u;
        s->file_bytes = 0u;
        s->file_crc = 0u;
        s->cmd_mode = SSH_CMD_SEND_FILE;
    } else if (ssh_streq_buf((const uint8_t *)verb, vn, "help") || vn == 0u) {
        if (srv->backend.exec_ext &&
            srv->backend.exec_ext(srv->backend.ctx, srv, "help", "", from_shell)) {
            return;
        }
        ssh_send_chan_str(srv,
            "LumiMod DC-S5 SSH Commands:\n"
            "  reboot               - Safe KV flush + cold hardware reboot\n"
            "  get_file <8.3 path>  - Stream SD file to stdout (e.g. A:\\S5_DK.LOG)\n"
            "  send_file <8.3 path> - Write stdin stream to SD file (FAT32 8.3)\n"
            "  status               - Show SSH server info\n"
            "  exit                 - Close shell\n", 0);
        if (!from_shell) ssh_finish_channel(srv, 0u);
    } else if (ssh_streq_buf((const uint8_t *)verb, vn, "status")) {
        if (srv->backend.exec_ext &&
            srv->backend.exec_ext(srv->backend.ctx, srv, "status", arg, from_shell)) {
            return;
        }
        char msg[96];
        uint32_t p = 0u;
        const char *hdr = "LumiMod S5 SSH v1.1 sessions=";
        while (*hdr) msg[p++] = *hdr++;
        p += ssh_fmt_u32(msg + p, srv->total_sessions);
        const char *c2 = " cmds=";
        while (*c2) msg[p++] = *c2++;
        p += ssh_fmt_u32(msg + p, srv->cmd_count);
        msg[p++] = '\n'; msg[p] = '\0';
        ssh_send_chan_str(srv, msg, 0);
        if (!from_shell) ssh_finish_channel(srv, 0u);
    } else if (from_shell && ssh_streq_buf((const uint8_t *)verb, vn, "exit")) {
        ssh_finish_channel(srv, 0u);
    } else if (srv->backend.exec_ext &&
               srv->backend.exec_ext(srv->backend.ctx, srv, verb, arg, from_shell)) {
        return;
    } else {
        ssh_send_chan_str(srv, "ERR unknown command (try: help)\n", 1);
        if (!from_shell) ssh_finish_channel(srv, 127u);
    }
}

static uint8_t s_ssh_io_chunk[SSH_IO_CHUNK_SIZE];

/* Pump pending streaming `get_file` chunks, idle/handshake timeouts & delayed `reboot` */
static void ssh_server_tick(SshServer *srv) {
    SshSession *s = &srv->sess;
    if (!s->active) return;

    s->idle_ticks++;
    uint32_t limit = (s->state < SSH_ST_CONN) ? SSH_HANDSHAKE_TIMEOUT_TICKS : SSH_IDLE_TIMEOUT_TICKS;
    if (s->cmd_mode != SSH_CMD_REBOOT_PENDING && s->idle_ticks > limit) {
        ssh_abort_session(srv);
        return;
    }

    if (s->cmd_mode == SSH_CMD_GET_FILE && s->chan_open && s->file_open_flag) {
        /* Stream up to 8 chunks per tick while peer window has space, with clean TX backpressure retry */
        for (int iter = 0; iter < 8 && s->remote_win > 0u; ++iter) {
            if (s->pending_len > 0u) {
                if (s->remote_win < s->pending_len) break;
                int src = ssh_send_chan_data(srv, s_ssh_io_chunk, s->pending_len, 0);
                if (src == -3) break; /* TX ring temporarily full -> retry next tick */
                if (src != 0) return;
                s->file_bytes += s->pending_len;
                s->pending_len = 0u;
                s->idle_ticks = 0u;
                if (s->pending_eof) {
                    s->pending_eof = 0u;
                    ssh_finish_channel(srv, 0u);
                    return;
                }
                continue;
            }
            uint32_t req = SSH_IO_CHUNK_SIZE;
            if (req > s->remote_win) req = s->remote_win;
            if (s->remote_maxpkt > 0u && req > s->remote_maxpkt) req = s->remote_maxpkt;
            if (req == 0u) break;

            uint32_t got = 0u;
            int rc = srv->backend.file_read(srv->backend.ctx, s->file_fd, s_ssh_io_chunk, req, &got);
            if (rc != 0) {
                ssh_send_chan_str(srv, "ERR read failed\n", 1);
                ssh_finish_channel(srv, 1u);
                return;
            }
            if (got > 0u) {
                int src = ssh_send_chan_data(srv, s_ssh_io_chunk, got, 0);
                if (src == -3) {
                    /* Hold chunk for next tick without losing bytes or advancing tx_seq */
                    s->pending_len = got;
                    s->pending_eof = (got < req) ? 1u : 0u;
                    break;
                }
                if (src != 0) return;
                s->file_bytes += got;
                s->idle_ticks = 0u;
            }
            if (got < req) {
                ssh_finish_channel(srv, 0u);
                return;
            }
        }
    } else if (s->cmd_mode == SSH_CMD_MEM_DUMP && s->chan_open && s->mem_ptr) {
        /* Stream up to 8 chunks per tick of raw camera memory with TX backpressure retry */
        for (int iter = 0; iter < 8 && s->remote_win > 0u; ++iter) {
            if (s->pending_len > 0u) {
                if (s->remote_win < s->pending_len) break;
                int src = ssh_send_chan_data(srv, s_ssh_io_chunk, s->pending_len, 0);
                if (src == -3) break;
                if (src != 0) return;
                s->mem_off += s->pending_len;
                s->pending_len = 0u;
                s->idle_ticks = 0u;
                if (s->mem_off >= s->mem_len) {
                    s->cmd_mode = SSH_CMD_NONE;
                    ssh_finish_channel(srv, 0u);
                    return;
                }
                continue;
            }
            if (s->mem_off >= s->mem_len) {
                s->cmd_mode = SSH_CMD_NONE;
                ssh_finish_channel(srv, 0u);
                return;
            }
            uint32_t rem = s->mem_len - s->mem_off;
            uint32_t req = (rem > SSH_IO_CHUNK_SIZE) ? SSH_IO_CHUNK_SIZE : rem;
            if (req > s->remote_win) req = s->remote_win;
            if (s->remote_maxpkt > 0u && req > s->remote_maxpkt) req = s->remote_maxpkt;
            if (req == 0u) break;
            for (uint32_t i = 0u; i < req; ++i) s_ssh_io_chunk[i] = s->mem_ptr[s->mem_off + i];
            int src = ssh_send_chan_data(srv, s_ssh_io_chunk, req, 0);
            if (src == -3) {
                s->pending_len = req;
                break;
            }
            if (src != 0) return;
            s->mem_off += req;
            s->idle_ticks = 0u;
            if (s->mem_off >= s->mem_len) {
                s->cmd_mode = SSH_CMD_NONE;
                ssh_finish_channel(srv, 0u);
                return;
            }
        }
    } else if (s->cmd_mode == SSH_CMD_REBOOT_PENDING) {
        if (s->reboot_ticks > 0u) {
            s->reboot_ticks--;
            if (s->reboot_ticks == 0u) {
                s->cmd_mode = SSH_CMD_NONE;
                if (srv->backend.on_reboot)
                    srv->backend.on_reboot(srv->backend.ctx);
            }
        }
    }
}

/* ========================= KEX & KEY DERIVATION ========================== */

static void ssh_send_kexinit(SshServer *srv) {
    SshSession *s = &srv->sess;
    SshWriter w = { s->server_kexinit, 0u, sizeof(s->server_kexinit) };
    sw_u8(&w, SSH_MSG_KEXINIT);
    uint8_t cookie[16];
    srv->backend.get_random(srv->backend.ctx, cookie, 16u);
    sw_raw(&w, cookie, 16u);
    sw_cstr(&w, "curve25519-sha256,curve25519-sha256@libssh.org");
    sw_cstr(&w, "ssh-ed25519");
    sw_cstr(&w, "chacha20-poly1305@openssh.com");
    sw_cstr(&w, "chacha20-poly1305@openssh.com");
    sw_cstr(&w, "hmac-sha2-256");
    sw_cstr(&w, "hmac-sha2-256");
    sw_cstr(&w, "none");
    sw_cstr(&w, "none");
    sw_cstr(&w, "");
    sw_cstr(&w, "");
    sw_u8(&w, 0u);  /* first_kex_packet_follows = false */
    sw_u32(&w, 0u); /* reserved */
    s->server_kexinit_len = w.pos;
    ssh_send_pkt(srv, w.buf, w.pos);
}

static void ssh_derive_key64(uint8_t out[64], const uint8_t K_raw[32],
                             const uint8_t H[32], uint8_t letter, const uint8_t sid[32]) {
    SshSha256 c;
    ssh_sha256_init(&c);
    ssh_sha256_update_mpint(&c, K_raw, 32u);
    ssh_sha256_update(&c, H, 32u);
    ssh_sha256_update(&c, &letter, 1u);
    ssh_sha256_update(&c, sid, 32u);
    ssh_sha256_final(&c, out);

    ssh_sha256_init(&c);
    ssh_sha256_update_mpint(&c, K_raw, 32u);
    ssh_sha256_update(&c, H, 32u);
    ssh_sha256_update(&c, out, 32u);
    ssh_sha256_final(&c, out + 32);
}

__attribute__((noinline))
static void ssh_handle_kex_ecdh_init(SshServer *srv, const uint8_t *payload, uint32_t len) {
    SshSession *s = &srv->sess;
    SshKexScratch *k = &srv->kex_tmp;
    SshReader r = { payload, 1u, len };
    const uint8_t *qc = 0;
    uint32_t qc_len = 0u;
    if (!sr_str(&r, &qc, &qc_len) || qc_len != 32u) {
        ssh_abort_session(srv);
        return;
    }

    srv->backend.get_random(srv->backend.ctx, k->e_priv, 32u);
    ssh_x25519_base(k->qs, k->e_priv);
    ssh_x25519(k->k_raw, k->e_priv, qc);

    /* RFC 8731 Section 3.1: MUST reject all-zero X25519 shared secret (low-order point) */
    uint8_t k_or = 0u;
    for (uint32_t i = 0u; i < 32u; ++i) k_or |= k->k_raw[i];
    if (k_or == 0u) {
        ssh_memset(k, 0u, (uint32_t)sizeof(*k));
        ssh_abort_session(srv);
        return;
    }

    /* Build host public key blob K_S = string("ssh-ed25519") || string(host_pk[32]) */
    SshWriter kw = { k->ks_blob, 0u, sizeof(k->ks_blob) };
    sw_cstr(&kw, "ssh-ed25519");
    sw_str(&kw, srv->host_pk, 32u);

    /* Exchange hash H = SHA256(V_C || V_S || I_C || I_S || K_S || Q_C || Q_S || mpint(K)) */
    ssh_sha256_init(&k->hc);
    ssh_sha256_update_str(&k->hc, s->client_banner, s->client_banner_len);
    ssh_sha256_update_str(&k->hc, SSH_SERVER_BANNER, ssh_strlen(SSH_SERVER_BANNER));
    ssh_sha256_update_str(&k->hc, s->client_kexinit, s->client_kexinit_len);
    ssh_sha256_update_str(&k->hc, s->server_kexinit, s->server_kexinit_len);
    ssh_sha256_update_str(&k->hc, k->ks_blob, kw.pos);
    ssh_sha256_update_str(&k->hc, qc, 32u);
    ssh_sha256_update_str(&k->hc, k->qs, 32u);
    ssh_sha256_update_mpint(&k->hc, k->k_raw, 32u);
    ssh_sha256_final(&k->hc, k->H);

    if (!s->has_session_id) {
        ssh_memcpy(s->session_id, k->H, 32u);
        s->has_session_id = 1u;
    }

    /* Ed25519 signature over H */
    ssh_ed25519_sign(k->sig, k->H, 32u, srv->host_seed, srv->host_pk);
    SshWriter sw = { k->sig_blob, 0u, sizeof(k->sig_blob) };
    sw_cstr(&sw, "ssh-ed25519");
    sw_str(&sw, k->sig, 64u);

    /* Send SSH_MSG_KEX_ECDH_REPLY */
    SshWriter rw = { s_ssh_pkt_scratch, 0u, sizeof(s_ssh_pkt_scratch) };
    sw_u8(&rw, SSH_MSG_KEX_ECDH_REPLY);
    sw_str(&rw, k->ks_blob, kw.pos);
    sw_str(&rw, k->qs, 32u);
    sw_str(&rw, k->sig_blob, sw.pos);
    if (ssh_send_pkt(srv, rw.buf, rw.pos) != 0) {
        ssh_memset(k, 0u, (uint32_t)sizeof(*k));
        return;
    }

    /* Send SSH_MSG_NEWKEYS & derive keys ('C' = c2s rx, 'D' = s2c tx) */
    uint8_t nk = SSH_MSG_NEWKEYS;
    if (ssh_send_pkt(srv, &nk, 1u) != 0) {
        ssh_memset(k, 0u, (uint32_t)sizeof(*k));
        return;
    }

    ssh_derive_key64(s->rx_key, k->k_raw, k->H, (uint8_t)'C', s->session_id);
    ssh_derive_key64(s->tx_key, k->k_raw, k->H, (uint8_t)'D', s->session_id);
    ssh_memset(k, 0u, (uint32_t)sizeof(*k));
    s->tx_enc = 1u;
    s->state  = SSH_ST_NEWKEYS;
}

/* ========================= PACKET DISPATCHER ============================= */

static void ssh_handle_packet(SshServer *srv, const uint8_t *payload, uint32_t len) {
    SshSession *s = &srv->sess;
    if (len == 0u) return;
    uint8_t msg = payload[0];

    if (msg == SSH_MSG_IGNORE || msg == SSH_MSG_DEBUG || msg == SSH_MSG_EXT_INFO)
        return;
    if (msg == SSH_MSG_DISCONNECT) {
        ssh_abort_session(srv);
        return;
    }

    if (msg == SSH_MSG_KEXINIT) {
        if (s->state != SSH_ST_KEXINIT || len > sizeof(s->client_kexinit) || len < 17u) {
            ssh_abort_session(srv);
            return;
        }
        ssh_memcpy(s->client_kexinit, payload, len);
        s->client_kexinit_len = len;
        /* Parse first_kex_packet_follows (skip 1B msg + 16B cookie + 10 name-lists) */
        SshReader kr = { payload, 17u, len };
        const uint8_t *kex_list = 0; uint32_t kex_len = 0u;
        int parse_ok = sr_str(&kr, &kex_list, &kex_len);
        for (int li = 1; li < 10 && parse_ok; ++li) {
            const uint8_t *tmp = 0; uint32_t tl = 0u;
            parse_ok = sr_str(&kr, &tmp, &tl);
        }
        uint8_t follows = 0u;
        if (parse_ok && sr_u8(&kr, &follows) && follows) {
            uint32_t first_len = 0u;
            while (first_len < kex_len && kex_list[first_len] != ',') first_len++;
            if (!ssh_streq_buf(kex_list, first_len, "curve25519-sha256") &&
                !ssh_streq_buf(kex_list, first_len, "curve25519-sha256@libssh.org")) {
                s->skip_kex_guess = 1u;
            }
        }
        s->state = SSH_ST_KEX_DH;
        return;
    }

    if (msg == SSH_MSG_KEX_ECDH_INIT && s->state == SSH_ST_KEX_DH) {
        if (s->skip_kex_guess) {
            s->skip_kex_guess = 0u;
            return;
        }
        ssh_handle_kex_ecdh_init(srv, payload, len);
        return;
    }

    if (msg == SSH_MSG_NEWKEYS && s->state == SSH_ST_NEWKEYS) {
        s->rx_enc = 1u;
        s->state  = SSH_ST_SERVICE;
        return;
    }

    if (msg == SSH_MSG_SERVICE_REQUEST && s->state == SSH_ST_SERVICE) {
        SshReader r = { payload, 1u, len };
        const uint8_t *svc = 0; uint32_t svc_len = 0u;
        if (sr_str(&r, &svc, &svc_len) && ssh_streq_buf(svc, svc_len, "ssh-userauth")) {
            SshWriter w = { s_ssh_pkt_scratch, 0u, sizeof(s_ssh_pkt_scratch) };
            sw_u8(&w, SSH_MSG_SERVICE_ACCEPT);
            sw_cstr(&w, "ssh-userauth");
            ssh_send_pkt(srv, w.buf, w.pos);
            s->state = SSH_ST_AUTH;
        }
        return;
    }

    if (msg == SSH_MSG_USERAUTH_REQUEST && s->state == SSH_ST_AUTH) {
        SshReader r = { payload, 1u, len };
        const uint8_t *user = 0, *svc = 0, *meth = 0;
        uint32_t ul = 0u, sl = 0u, ml = 0u;
        int ok = 0;
        if (sr_str(&r, &user, &ul) && sr_str(&r, &svc, &sl) && sr_str(&r, &meth, &ml)) {
            if (ssh_streq_buf(svc, sl, "ssh-connection") && ssh_streq_buf(meth, ml, "password")) {
                uint8_t chg = 0u;
                const uint8_t *pw = 0; uint32_t pwl = 0u;
                if (sr_u8(&r, &chg) && !chg && sr_str(&r, &pw, &pwl)) {
                    uint32_t exp_len = ssh_strlen(srv->password);
                    /* Fixed-length constant-time password compare (no length early exit) */
                    uint8_t pad_in[32], pad_exp[32];
                    ssh_memset(pad_in, 0u, sizeof(pad_in));
                    ssh_memset(pad_exp, 0u, sizeof(pad_exp));
                    uint32_t cpy_in = (pwl < sizeof(pad_in)) ? pwl : (uint32_t)sizeof(pad_in);
                    ssh_memcpy(pad_in, pw, cpy_in);
                    ssh_memcpy(pad_exp, srv->password, exp_len);
                    int eq = ssh_ct_eq(pad_in, pad_exp, sizeof(pad_exp));
                    if (eq && pwl == exp_len && exp_len > 0u) ok = 1;
                    ssh_memset(pad_in, 0u, sizeof(pad_in));
                    ssh_memset(pad_exp, 0u, sizeof(pad_exp));
                }
            }
        }
        if (ok) {
            uint8_t succ = SSH_MSG_USERAUTH_SUCCESS;
            (void)ssh_send_pkt(srv, &succ, 1u);
            s->state = SSH_ST_CONN;
            if (srv->backend.log_str) srv->backend.log_str(srv->backend.ctx, "[ssh] auth ok\n");
        } else {
            s->auth_fails++;
            SshWriter w = { s_ssh_pkt_scratch, 0u, sizeof(s_ssh_pkt_scratch) };
            sw_u8(&w, SSH_MSG_USERAUTH_FAILURE);
            sw_cstr(&w, "password");
            sw_u8(&w, 0u);
            (void)ssh_send_pkt(srv, w.buf, w.pos);
            if (s->auth_fails >= SSH_MAX_AUTH_FAILS) {
                ssh_abort_session(srv);
            }
        }
        return;
    }

    if (s->state != SSH_ST_CONN) return;

    if (msg == SSH_MSG_GLOBAL_REQUEST) {
        /* Reply failure if want_reply set (e.g. hostkeys-prove) */
        SshReader r = { payload, 1u, len };
        const uint8_t *rn = 0; uint32_t rl = 0u; uint8_t want = 0u;
        if (sr_str(&r, &rn, &rl) && sr_u8(&r, &want) && want) {
            uint8_t f = SSH_MSG_REQUEST_FAILURE;
            ssh_send_pkt(srv, &f, 1u);
        }
    } else if (msg == SSH_MSG_CHANNEL_OPEN) {
        SshReader r = { payload, 1u, len };
        const uint8_t *ctype = 0; uint32_t cl = 0u;
        uint32_t rchan = 0u, rwin = 0u, rmax = 0u;
        if (sr_str(&r, &ctype, &cl) && sr_u32(&r, &rchan) &&
            sr_u32(&r, &rwin) && sr_u32(&r, &rmax)) {
            if (ssh_streq_buf(ctype, cl, "session") && !s->chan_open) {
                s->chan_open     = 1u;
                s->local_chan    = 0u;
                s->remote_chan   = rchan;
                s->remote_win    = rwin;
                s->remote_maxpkt = rmax;
                s->local_win     = SSH_LOCAL_WIN_INIT;
                s->cmd_mode      = SSH_CMD_NONE;
                s->line_len      = 0u;

                SshWriter w = { s_ssh_pkt_scratch, 0u, sizeof(s_ssh_pkt_scratch) };
                sw_u8(&w, SSH_MSG_CHANNEL_OPEN_CONFIRM);
                sw_u32(&w, rchan);
                sw_u32(&w, s->local_chan);
                sw_u32(&w, s->local_win);
                sw_u32(&w, SSH_IO_CHUNK_SIZE);
                (void)ssh_send_pkt(srv, w.buf, w.pos);
            } else {
                SshWriter w = { s_ssh_pkt_scratch, 0u, sizeof(s_ssh_pkt_scratch) };
                sw_u8(&w, SSH_MSG_CHANNEL_OPEN_FAILURE);
                sw_u32(&w, rchan);
                sw_u32(&w, 4u); /* SSH_OPEN_RESOURCE_SHORTAGE */
                sw_cstr(&w, "channel rejected");
                sw_cstr(&w, "");
                (void)ssh_send_pkt(srv, w.buf, w.pos);
            }
        }
    } else if (msg == SSH_MSG_CHANNEL_WINDOW_ADJUST) {
        SshReader r = { payload, 1u, len };
        uint32_t ch = 0u, add = 0u;
        if (sr_u32(&r, &ch) && sr_u32(&r, &add) && s->chan_open) {
            if (add > 0xFFFFFFFFu - s->remote_win) s->remote_win = 0xFFFFFFFFu;
            else s->remote_win += add;
            ssh_server_tick(srv);
        }
    } else if (msg == SSH_MSG_CHANNEL_REQUEST && s->chan_open) {
        SshReader r = { payload, 1u, len };
        uint32_t ch = 0u; const uint8_t *rtype = 0; uint32_t rl = 0u; uint8_t want = 0u;
        if (!sr_u32(&r, &ch) || !sr_str(&r, &rtype, &rl) || !sr_u8(&r, &want)) return;

        int handled = 0;
        if (ssh_streq_buf(rtype, rl, "exec")) {
            const uint8_t *cmd = 0; uint32_t cmdl = 0u;
            if (sr_str(&r, &cmd, &cmdl)) {
                handled = 1;
                if (want) {
                    uint8_t okp[5]; okp[0] = SSH_MSG_CHANNEL_SUCCESS;
                    ssh_wr32be(okp + 1, s->remote_chan);
                    (void)ssh_send_pkt(srv, okp, 5u);
                    want = 0u;
                }
                char cbuf[160];
                uint32_t n = (cmdl < sizeof(cbuf) - 1u) ? cmdl : (sizeof(cbuf) - 1u);
                ssh_memcpy(cbuf, cmd, n); cbuf[n] = '\0';
                ssh_exec_command(srv, cbuf, 0);
                ssh_server_tick(srv);
            }
        } else if (ssh_streq_buf(rtype, rl, "shell")) {
            handled = 1;
            if (want) {
                uint8_t okp[5]; okp[0] = SSH_MSG_CHANNEL_SUCCESS;
                ssh_wr32be(okp + 1, s->remote_chan);
                ssh_send_pkt(srv, okp, 5u);
                want = 0u;
            }
            s->cmd_mode = SSH_CMD_SHELL;
            ssh_send_chan_str(srv, "LumiMod DC-S5 SSH (type 'help')\ns5> ", 0);
        } else if (ssh_streq_buf(rtype, rl, "pty-req") || ssh_streq_buf(rtype, rl, "env")) {
            handled = 1;
        }
        if (want) {
            uint8_t rp[5];
            rp[0] = handled ? SSH_MSG_CHANNEL_SUCCESS : SSH_MSG_CHANNEL_FAILURE;
            ssh_wr32be(rp + 1, s->remote_chan);
            ssh_send_pkt(srv, rp, 5u);
        }
    } else if (msg == SSH_MSG_CHANNEL_DATA && s->chan_open) {
        SshReader r = { payload, 1u, len };
        uint32_t ch = 0u; const uint8_t *dp = 0; uint32_t dl = 0u;
        if (!sr_u32(&r, &ch) || !sr_str(&r, &dp, &dl)) return;

        if (s->local_win >= dl) s->local_win -= dl; else s->local_win = 0u;
        if (s->local_win < SSH_LOCAL_WIN_INIT / 2u)
            ssh_send_win_adjust(srv, SSH_LOCAL_WIN_INIT - s->local_win);

        if (s->cmd_mode == SSH_CMD_SEND_FILE && s->file_open_flag) {
            uint32_t wn = 0u;
            if (srv->backend.file_write(srv->backend.ctx, s->file_fd, dp, dl, &wn) != 0 || wn != dl) {
                ssh_send_chan_str(srv, "ERR write failed\n", 1);
                ssh_finish_channel(srv, 1u);
                return;
            }
            s->file_bytes += wn;
            s->file_crc = ssh_crc32_update(s->file_crc, dp, wn);
        } else if (s->cmd_mode == SSH_CMD_SHELL) {
            for (uint32_t i = 0u; i < dl; ++i) {
                char c = (char)dp[i];
                if (c == '\r' || c == '\n') {
                    s->line_buf[s->line_len] = '\0';
                    ssh_send_chan_str(srv, "\r\n", 0);
                    if (s->line_len > 0u) ssh_exec_command(srv, s->line_buf, 1);
                    s->line_len = 0u;
                    if (s->chan_open && s->cmd_mode == SSH_CMD_SHELL)
                        ssh_send_chan_str(srv, "s5> ", 0);
                } else if ((c == 0x7f || c == 0x08) && s->line_len > 0u) {
                    s->line_len--;
                } else if (c >= 32 && c < 127 && s->line_len + 1u < sizeof(s->line_buf)) {
                    s->line_buf[s->line_len++] = c;
                    ssh_send_chan_data(srv, &c, 1u, 0);
                }
            }
        }
    } else if (msg == SSH_MSG_CHANNEL_EOF && s->chan_open) {
        if (s->cmd_mode == SSH_CMD_SEND_FILE && s->file_open_flag) {
            (void)srv->backend.file_close(srv->backend.ctx, s->file_fd);
            s->file_open_flag = 0u;
            char okm[80];
            uint32_t p = 0u;
            const char *a = "OK "; while (*a) okm[p++] = *a++;
            p += ssh_fmt_u32(okm + p, s->file_bytes);
            const char *b = " bytes crc32=0x"; while (*b) okm[p++] = *b++;
            p += ssh_fmt_hex8(okm + p, s->file_crc);
            okm[p++] = '\n'; okm[p] = '\0';
            ssh_send_chan_str(srv, okm, 0);
            ssh_finish_channel(srv, 0u);
        }
    } else if (msg == SSH_MSG_CHANNEL_CLOSE && s->chan_open) {
        if (s->file_open_flag) {
            (void)srv->backend.file_close(srv->backend.ctx, s->file_fd);
            s->file_open_flag = 0u;
        }
        uint8_t msgc[5];
        msgc[0] = SSH_MSG_CHANNEL_CLOSE;
        ssh_wr32be(msgc + 1, s->remote_chan);
        ssh_send_pkt(srv, msgc, 5u);
        s->chan_open = 0u;
    }
}

/* ========================= PUBLIC SERVER LIFECYCLE ======================= */

static void ssh_server_init(SshServer *srv, const SshBackend *be,
                            const uint8_t host_seed[32], const char *password) {
    ssh_memset(srv, 0u, (uint32_t)sizeof(*srv));
    srv->backend = *be;
    ssh_memcpy(srv->host_seed, host_seed, 32u);
    ssh_ed25519_pubkey(srv->host_pk, srv->host_seed);
    uint32_t pl = ssh_strlen(password);
    if (pl >= sizeof(srv->password)) pl = sizeof(srv->password) - 1u;
    ssh_memcpy(srv->password, password, pl);
    srv->password[pl] = '\0';
}

static void ssh_server_on_accept(SshServer *srv, int32_t conn_id) {
    SshSession *s = &srv->sess;
    if (s->active) {
        /* Single active session at a time to bound RAM strictly */
        srv->backend.tcp_close(srv->backend.ctx, conn_id);
        return;
    }
    ssh_memset(s, 0u, (uint32_t)sizeof(*s));
    s->active  = 1u;
    s->conn_id = conn_id;
    s->state   = SSH_ST_BANNER;
    srv->total_sessions++;

    /* Send server banner + KEXINIT proactively */
    const char *b = SSH_SERVER_BANNER "\r\n";
    (void)srv->backend.tcp_send(srv->backend.ctx, conn_id, b, ssh_strlen(b));
}

static void ssh_server_on_close(SshServer *srv, int32_t conn_id) {
    SshSession *s = &srv->sess;
    if (!s->active || s->conn_id != conn_id) return;
    if (s->file_open_flag) {
        (void)srv->backend.file_close(srv->backend.ctx, s->file_fd);
        s->file_open_flag = 0u;
    }
    if (s->cmd_mode == SSH_CMD_REBOOT_PENDING && srv->backend.on_reboot) {
        s->cmd_mode = SSH_CMD_NONE;
        s->active = 0u;
        srv->backend.on_reboot(srv->backend.ctx);
        return;
    }
    s->active = 0u;
    s->state  = SSH_ST_IDLE;
}

static void ssh_server_on_data(SshServer *srv, int32_t conn_id, const uint8_t *data, uint32_t len) {
    SshSession *s = &srv->sess;
    if (!s->active || s->conn_id != conn_id) return;
    s->idle_ticks = 0u;

    while (len > 0u && s->active && s->state != SSH_ST_CLOSING) {
        uint32_t space = SSH_RX_BUF_CAP - s->rx_len;
        if (space == 0u) {
            ssh_abort_session(srv);
            return;
        }
        uint32_t take = (len < space) ? len : space;
        ssh_memcpy(s->rx_buf + s->rx_len, data, take);
        s->rx_len += take;
        data += take;
        len  -= take;

        /* Process banner line */
        if (s->state == SSH_ST_BANNER) {
            uint32_t lf = 0u;
            int found = 0;
            for (uint32_t i = 0u; i < s->rx_len; ++i) {
                if (s->rx_buf[i] == '\n') { lf = i; found = 1; break; }
            }
            if (!found) continue;
            uint32_t blen = lf;
            if (blen > 0u && s->rx_buf[blen - 1u] == '\r') blen--;
            if (blen < 8u || blen >= sizeof(s->client_banner) ||
                !ssh_streq_buf(s->rx_buf, 8u, "SSH-2.0-")) {
                ssh_abort_session(srv);
                return;
            }
            ssh_memcpy(s->client_banner, s->rx_buf, blen);
            s->client_banner[blen] = '\0';
            s->client_banner_len = blen;
            uint32_t consumed = lf + 1u;
            uint32_t rem = s->rx_len - consumed;
            if (rem > 0u) ssh_memmove(s->rx_buf, s->rx_buf + consumed, rem);
            s->rx_len = rem;

            s->state = SSH_ST_KEXINIT;
            ssh_send_kexinit(srv);
        }

        /* Process complete SSH binary packets */
        while (s->active && s->state != SSH_ST_CLOSING && s->state != SSH_ST_BANNER) {
            if (s->rx_len < 4u) break;
            uint32_t pkt_len = 0u;
            if (s->rx_enc) {
                uint8_t dec_len[4];
                ssh_chacha20_xor(dec_len, s->rx_buf, 4u, s->rx_key + 32, 0u, (uint64_t)s->rx_seq);
                pkt_len = ssh_rd32be(dec_len);
            } else {
                pkt_len = ssh_rd32be(s->rx_buf);
            }
            uint32_t mac_len = s->rx_enc ? 16u : 0u;
            /* Overflow-safe bounds check (prevents 32-bit wraparound on 0xFFFFFFFC!) */
            if (pkt_len < 2u || pkt_len > SSH_RX_BUF_CAP - 4u - mac_len) {
                ssh_abort_session(srv);
                return;
            }
            uint32_t total = 4u + pkt_len + mac_len;
            if (s->rx_len < total) break;

            if (s->rx_enc) {
                uint8_t poly_blk[64], exp_tag[16];
                ssh_chacha20_block(poly_blk, s->rx_key, 0u, (uint64_t)s->rx_seq);
                ssh_poly1305_mac(exp_tag, s->rx_buf, 4u + pkt_len, poly_blk);
                if (!ssh_ct_eq(exp_tag, s->rx_buf + 4u + pkt_len, 16u)) {
                    ssh_abort_session(srv);
                    return;
                }
                ssh_chacha20_xor(s->rx_buf + 4, s->rx_buf + 4, pkt_len, s->rx_key, 1u, (uint64_t)s->rx_seq);
            }
            if (s->rx_seq == 0xFFFFFFFFu) {
                ssh_abort_session(srv);
                return;
            }
            s->rx_seq++;

            uint8_t pad_len = s->rx_buf[4];
            if (pad_len < 4u || (uint32_t)pad_len + 1u > pkt_len) {
                ssh_abort_session(srv);
                return;
            }
            uint32_t pay_len = pkt_len - 1u - (uint32_t)pad_len;
            /* Copy payload to local scratch before shifting rx_buf */
            static uint8_t s_rx_pay[SSH_RX_BUF_CAP];
            ssh_memcpy(s_rx_pay, s->rx_buf + 5, pay_len);

            uint32_t rem = s->rx_len - total;
            if (rem > 0u) ssh_memmove(s->rx_buf, s->rx_buf + total, rem);
            s->rx_len = rem;

            ssh_handle_packet(srv, s_rx_pay, pay_len);
        }
    }
}

#endif /* S5_SSH_PROTO_H */
