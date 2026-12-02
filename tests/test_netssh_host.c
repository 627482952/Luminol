/* Host-native real TCP test server for LumiMod hand-written SSH-2.0 engine.
 * Lets us verify byte-exact RFC 4251-4254 + curve25519-sha256 + ssh-ed25519 +
 * chacha20-poly1305@openssh.com interop directly against real OpenSSH `ssh`! */

#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include <string.h>
#ifdef _WIN32
#include <winsock2.h>
#include <ws2tcpip.h>
typedef SOCKET s5_sock_t;
#define S5_INVALID_SOCK INVALID_SOCKET
#define s5_close_sock closesocket
#define s5_strcasecmp _stricmp
#else
#include <sys/types.h>
#include <sys/socket.h>
#include <sys/select.h>
#include <netinet/in.h>
#include <arpa/inet.h>
#include <fcntl.h>
#include <unistd.h>
#include <strings.h>
typedef int s5_sock_t;
#define S5_INVALID_SOCK (-1)
#define s5_close_sock close
#define s5_strcasecmp strcasecmp
#endif

#include "s5_ssh_proto.h"

#define VFS_MAX 8
#define VFS_CAP (128 * 1024)

typedef struct {
    int      used;
    char     path[64];
    uint8_t  data[VFS_CAP];
    uint32_t len;
    uint32_t pos;
} VfsSlot;

static VfsSlot   g_vfs[VFS_MAX];
static SshServer g_srv;
static s5_sock_t g_cli = S5_INVALID_SOCK;
static int       g_reboot_called = 0;

static int validate_83(const char *path) {
    if (!path) return -1;
    if (!((path[0]=='A'||path[0]=='a'||path[0]=='B'||path[0]=='b') && path[1]==':' && (path[2]=='\\'||path[2]=='/')))
        return -1;
    const char *p = path + 3;
    if (!*p) return -1;
    while (*p) {
        uint32_t bl = 0, el = 0; int ine = 0;
        while (*p && *p != '\\' && *p != '/') {
            if (*p == '.') { if (ine || bl == 0) return -1; ine = 1; }
            else {
                if (!((*p>='A'&&*p<='Z')||(*p>='a'&&*p<='z')||(*p>='0'&&*p<='9')||*p=='_'||*p=='-')) return -1;
                if (!ine) { if (++bl > 8) return -1; }
                else      { if (++el > 3) return -1; }
            }
            p++;
        }
        if (bl == 0) return -1;
        if (*p == '\\' || *p == '/') { if (ine) return -1; p++; if (!*p) return -1; }
    }
    return 0;
}

static int be_tcp_send(void *ctx, int32_t cid, const void *d, uint32_t len) {
    (void)ctx; (void)cid;
    if (g_cli == S5_INVALID_SOCK) return -1;
    const char *p = (const char *)d;
    uint32_t off = 0;
    while (off < len) {
        int n = (int)send(g_cli, p + off, (size_t)(len - off), 0);
        if (n <= 0) return -1;
        off += (uint32_t)n;
    }
    return (int)off;
}

static void be_tcp_close(void *ctx, int32_t cid) {
    (void)ctx; (void)cid;
    if (g_cli != S5_INVALID_SOCK) { s5_close_sock(g_cli); g_cli = S5_INVALID_SOCK; }
}

static int be_file_open(void *ctx, const char *path, uint32_t wr, uint32_t *out_fd) {
    (void)ctx;
    if (validate_83(path) != 0) return -1;
    for (int i = 0; i < VFS_MAX; ++i) {
        if (g_vfs[i].used && s5_strcasecmp(g_vfs[i].path, path) == 0) {
            if (wr) g_vfs[i].len = 0;
            g_vfs[i].pos = 0;
            *out_fd = (uint32_t)(i + 1);
            return 0;
        }
    }
    if (!wr) return -1;
    for (int i = 0; i < VFS_MAX; ++i) {
        if (!g_vfs[i].used) {
            g_vfs[i].used = 1;
            strncpy(g_vfs[i].path, path, sizeof(g_vfs[i].path) - 1);
            g_vfs[i].len = 0;
            g_vfs[i].pos = 0;
            *out_fd = (uint32_t)(i + 1);
            return 0;
        }
    }
    return -1;
}

static int be_file_read(void *ctx, uint32_t fd, void *dst, uint32_t len, uint32_t *out_r) {
    (void)ctx;
    int i = (int)fd - 1;
    if (i < 0 || i >= VFS_MAX || !g_vfs[i].used) return -1;
    uint32_t rem = (g_vfs[i].pos < g_vfs[i].len) ? (g_vfs[i].len - g_vfs[i].pos) : 0;
    uint32_t n = (len < rem) ? len : rem;
    if (n) memcpy(dst, g_vfs[i].data + g_vfs[i].pos, n);
    g_vfs[i].pos += n;
    *out_r = n;
    return 0;
}

static int be_file_write(void *ctx, uint32_t fd, const void *src, uint32_t len, uint32_t *out_w) {
    (void)ctx;
    int i = (int)fd - 1;
    if (i < 0 || i >= VFS_MAX || !g_vfs[i].used) return -1;
    if (g_vfs[i].len + len > VFS_CAP) return -1;
    memcpy(g_vfs[i].data + g_vfs[i].len, src, len);
    g_vfs[i].len += len;
    *out_w = len;
    return 0;
}

static int be_file_close(void *ctx, uint32_t fd) { (void)ctx; (void)fd; return 0; }
static void be_on_reboot(void *ctx) { (void)ctx; g_reboot_called++; printf("EVENT:REBOOT_CALLED\n"); fflush(stdout); }
static void be_log(void *ctx, const char *m) { (void)ctx; printf("LOG:%s", m); fflush(stdout); }

int main(int argc, char **argv) {
    int port = (argc > 1) ? atoi(argv[1]) : 22222;
    int max_sessions = (argc > 2) ? atoi(argv[2]) : 5;

    /* Pre-populate a 12 KB binary fixture file A:\S5_DK.LOG */
    g_vfs[0].used = 1;
    strcpy(g_vfs[0].path, "A:\\S5_DK.LOG");
    for (uint32_t i = 0; i < 12345; ++i)
        g_vfs[0].data[i] = (uint8_t)((i * 37u + 13u) & 0xFFu);
    g_vfs[0].len = 12345;

#ifdef _WIN32
    WSADATA wsa;
    WSAStartup(MAKEWORD(2, 2), &wsa);
#endif

    s5_sock_t ls = socket(AF_INET, SOCK_STREAM, 0);
    int one = 1;
    setsockopt(ls, SOL_SOCKET, SO_REUSEADDR, (const char *)&one, sizeof(one));
    struct sockaddr_in sa;
    memset(&sa, 0, sizeof(sa));
    sa.sin_family = AF_INET;
    sa.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    sa.sin_port = htons((uint16_t)port);
    if (bind(ls, (struct sockaddr *)&sa, sizeof(sa)) != 0 || listen(ls, 4) != 0) {
        fprintf(stderr, "bind/listen failed\n");
        return 1;
    }

    SshBackend be = {
        NULL, be_tcp_send, be_tcp_close,
        be_file_open, be_file_read, be_file_write, be_file_close,
        be_on_reboot, be_log, NULL
    };
    ssh_server_init(&g_srv, &be, "lumixs5");

    printf("READY:%d\n", port);
    fflush(stdout);

    for (int sc = 0; sc < max_sessions; ++sc) {
        g_cli = accept(ls, NULL, NULL);
        if (g_cli == S5_INVALID_SOCK) break;
#ifdef _WIN32
        u_long nb = 1;
        ioctlsocket(g_cli, FIONBIO, &nb);
#else
        int fl = fcntl(g_cli, F_GETFL, 0);
        if (fl >= 0) fcntl(g_cli, F_SETFL, fl | O_NONBLOCK);
#endif
        ssh_server_on_accept(&g_srv, 1);

        while (g_cli != S5_INVALID_SOCK && g_srv.sess.active) {
            fd_set rfds;
            FD_ZERO(&rfds);
            FD_SET(g_cli, &rfds);
            struct timeval tv = { 0, 10000 };
#ifdef _WIN32
            int r = select(0, &rfds, NULL, NULL, &tv);
#else
            int r = select(g_cli + 1, &rfds, NULL, NULL, &tv);
#endif
            if (r > 0 && FD_ISSET(g_cli, &rfds)) {
                uint8_t buf[2048];
                int n = (int)recv(g_cli, (char *)buf, sizeof(buf), 0);
                if (n > 0) {
                    ssh_server_on_data(&g_srv, 1, buf, (uint32_t)n);
                } else {
                    ssh_server_on_close(&g_srv, 1);
                    if (g_cli != S5_INVALID_SOCK) { s5_close_sock(g_cli); g_cli = S5_INVALID_SOCK; }
                    break;
                }
            }
            ssh_server_tick(&g_srv);
        }
        if (g_cli != S5_INVALID_SOCK) { s5_close_sock(g_cli); g_cli = S5_INVALID_SOCK; }
    }

    /* Dump uploaded file CRC if present */
    for (int i = 0; i < VFS_MAX; ++i) {
        if (g_vfs[i].used && s5_strcasecmp(g_vfs[i].path, "A:\\UPLOAD.BIN") == 0) {
            uint32_t c = ssh_crc32_update(0u, g_vfs[i].data, g_vfs[i].len);
            printf("UPLOADED:%u:0x%08X\n", g_vfs[i].len, c);
        }
    }
    printf("DONE:sessions=%u cmds=%u reboot=%d\n", g_srv.total_sessions, g_srv.cmd_count, g_reboot_called);
    fflush(stdout);
    s5_close_sock(ls);
#ifdef _WIN32
    WSACleanup();
#endif
    return 0;
}
