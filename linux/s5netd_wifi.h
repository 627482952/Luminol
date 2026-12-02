#ifndef S5NETD_WIFI_H
#define S5NETD_WIFI_H

/* ============================================================================
 * s5netd_wifi.h — CPU3 Linux Standalone MT6630 Wi-Fi AP Controller (WIFI_CTRL)
 *
 * Brings up an isolated WPA2-PSK AP on `ap0` (default 192.168.54.1/24) via
 * Panasonic's stock MT6630 driver (`/dev/wmtWifi` <- "1" then "A"),
 * `/usr/pvc/bin/hostapd`, and `/usr/sbin/dhcpd`, WITHOUT starting Panasonic's
 * stock `lighttpd` (port 80/443 free for plugins) or `mtkbt` (`/dev/stpbt` free
 * for s5_bt!).
 *
 * Safety & Zero-Interference Guarantees:
 *   - Never touches stock Wi-Fi unless explicitly requested via WIFI_CTRL(AP).
 *   - Validates SSID & PSK strictly to printable ASCII (rejects CR/LF/ctrl)
 *     and uses direct fork+execve (zero shell invocation -> zero injection).
 *   - On WIFI_CTRL(STOP) or ICC_DISABLE, tears down ONLY the AP started by us.
 * ============================================================================ */

#include <stdint.h>
#include "s5_net_abi.h"

#define S5_WIFI_HOSTAPD_CONF  "/tmp/s5_hostapd.conf"
#define S5_WIFI_HOSTAPD_PID   "/tmp/s5_hostapd.pid"
#define S5_WIFI_DHCPD_CONF    "/tmp/s5_dhcpd.conf"
#define S5_WIFI_DHCPD_LEASES  "/tmp/s5_dhcpd.leases"
#define S5_WIFI_DHCPD_PID     "/tmp/s5_dhcpd.pid"

static uint8_t s_wifi_ap_owned = 0u;

static void wifi_append_str(char *buf, uint32_t *pos, uint32_t cap, const char *s) {
    while (s && *s && *pos + 1u < cap) buf[(*pos)++] = *s++;
    if (cap > 0u) buf[*pos] = '\0';
}

static void wifi_append_u32(char *buf, uint32_t *pos, uint32_t cap, uint32_t v) {
    char tmp[12];
    uint32_t n = 0u;
    if (v == 0u) {
        if (*pos + 1u < cap) { buf[(*pos)++] = '0'; buf[*pos] = '\0'; }
        return;
    }
    while (v > 0u && n < sizeof(tmp)) { tmp[n++] = (char)('0' + (v % 10u)); v /= 10u; }
    while (n > 0u && *pos + 1u < cap) { buf[(*pos)++] = tmp[--n]; }
    if (cap > 0u) buf[*pos] = '\0';
}

static void wifi_append_ipv4(char *buf, uint32_t *pos, uint32_t cap, uint32_t ip_be, uint8_t last_octet) {
    const uint8_t *b = (const uint8_t *)&ip_be;
    wifi_append_u32(buf, pos, cap, b[0]); wifi_append_str(buf, pos, cap, ".");
    wifi_append_u32(buf, pos, cap, b[1]); wifi_append_str(buf, pos, cap, ".");
    wifi_append_u32(buf, pos, cap, b[2]); wifi_append_str(buf, pos, cap, ".");
    wifi_append_u32(buf, pos, cap, last_octet);
}

static int wifi_valid_ascii(const char *s, uint32_t min_len, uint32_t max_len) {
    uint32_t n = 0u;
    while (n < max_len && s[n] != '\0') {
        uint8_t c = (uint8_t)s[n];
        if (c < 0x20u || c > 0x7Eu) return 0;
        n++;
    }
    if (n == max_len && s[n] != '\0') return 0;
    return (n >= min_len && n <= max_len) ? 1 : 0;
}

static int wifi_write_file(const char *path, const char *data, uint32_t len) {
    int fd = sys_open(path, O_WRONLY | O_CREAT | O_TRUNC, 0644);
    if (fd < 0) return -1;
    uint32_t off = 0u;
    while (off < len) {
        int32_t n = sys_write(fd, data + off, len - off);
        if (n <= 0) { (void)sys_close(fd); return -1; }
        off += (uint32_t)n;
    }
    (void)sys_close(fd);
    return 0;
}

static void wifi_write_wmt(const char *cmd_char) {
    int fd = sys_open("/dev/wmtWifi", O_WRONLY, 0);
    if (fd >= 0) {
        (void)sys_write(fd, cmd_char, 1u);
        (void)sys_close(fd);
    }
}

static void wifi_kill_pidfile(const char *pid_path) {
    int fd = sys_open(pid_path, O_RDONLY, 0);
    if (fd < 0) return;
    char buf[24];
    int32_t n = sys_read(fd, buf, sizeof(buf) - 1u);
    (void)sys_close(fd);
    if (n > 0) {
        buf[n] = '\0';
        int32_t pid = 0;
        for (int32_t i = 0; i < n; ++i) {
            if (buf[i] >= '0' && buf[i] <= '9') pid = pid * 10 + (buf[i] - '0');
            else break;
        }
        if (pid > 1) (void)sys_kill(pid, SIGTERM);
    }
    (void)sys_unlink(pid_path);
}

static void wifi_ctrl_teardown(void) {
    if (!s_wifi_ap_owned) return;
    wifi_kill_pidfile(S5_WIFI_DHCPD_PID);
    wifi_kill_pidfile(S5_WIFI_HOSTAPD_PID);
    sys_sleep_ms(100u);
    char *av_down[4] = { "/sbin/ifconfig", "ap0", "down", 0 };
    bt_run_helper("/sbin/ifconfig", av_down);
    wifi_write_wmt("0");
    (void)sys_unlink(S5_WIFI_HOSTAPD_CONF);
    (void)sys_unlink(S5_WIFI_DHCPD_CONF);
    s_wifi_ap_owned = 0u;
}

static void wifi_ctrl_start_ap(const S5NetWifiCtrlReq *req) {
    wifi_ctrl_teardown();

    const char *ssid = req->ssid;
    char def_ssid[16];
    if (ssid[0] == '\0') {
        k_strncpy(def_ssid, "LUMIX-S5-LAB", sizeof(def_ssid));
        ssid = def_ssid;
    }
    if (!wifi_valid_ascii(ssid, 1u, 31u)) return;

    int has_psk = (req->psk[0] != '\0');
    if (has_psk && !wifi_valid_ascii(req->psk, 8u, 63u)) return;

    uint8_t ch = req->channel;
    if (ch < 1u || ch > 11u) ch = 6u;

    /* Default AP IP: 192.168.54.1 (LUMIX Lab default gateway!) */
    uint32_t ip_be = req->ipv4_be;
    if (ip_be == 0u) {
        uint8_t def_ip[4] = { 192u, 168u, 54u, 1u };
        k_memcpy(&ip_be, def_ip, 4u);
    }
    uint8_t ip_last = ((const uint8_t *)&ip_be)[3];
    if (ip_last == 0u || ip_last >= 250u) ip_last = 1u;

    /* 1. Ensure WMT/MT6630 kernel driver stack is loaded */
    int wfd = sys_open("/dev/wmtWifi", O_WRONLY, 0);
    if (wfd >= 0) {
        (void)sys_close(wfd);
    } else {
        char *av_net[2] = { "/etc/init.d/netdevstart", 0 };
        bt_run_helper("/etc/init.d/netdevstart", av_net);
        sys_sleep_ms(300u);
    }

    /* 2. Power on MT6630 Wi-Fi & switch into AP mode ("1" -> "A", verified in mtk_wmt_wifi.ko) */
    wifi_write_wmt("1");
    sys_sleep_ms(200u);
    wifi_write_wmt("A");
    sys_sleep_ms(250u);

    /* 3. Write /tmp/s5_hostapd.conf & start /usr/pvc/bin/hostapd */
    char conf[512];
    uint32_t pos = 0u;
    wifi_append_str(conf, &pos, sizeof(conf),
        "interface=ap0\n"
        "driver=nl80211\n"
        "hw_mode=g\n"
        "ieee80211n=1\n"
        "channel=");
    wifi_append_u32(conf, &pos, sizeof(conf), ch);
    wifi_append_str(conf, &pos, sizeof(conf), "\nssid=");
    wifi_append_str(conf, &pos, sizeof(conf), ssid);
    wifi_append_str(conf, &pos, sizeof(conf), "\n");
    if (has_psk) {
        wifi_append_str(conf, &pos, sizeof(conf),
            "wpa=2\n"
            "wpa_key_mgmt=WPA-PSK\n"
            "rsn_pairwise=CCMP\n"
            "wpa_passphrase=");
        wifi_append_str(conf, &pos, sizeof(conf), req->psk);
        wifi_append_str(conf, &pos, sizeof(conf), "\n");
    }
    if (wifi_write_file(S5_WIFI_HOSTAPD_CONF, conf, pos) != 0) return;

    char *av_hapd[6] = {
        "/usr/pvc/bin/hostapd", "-B", "-P", S5_WIFI_HOSTAPD_PID, S5_WIFI_HOSTAPD_CONF, 0
    };
    bt_run_helper("/usr/pvc/bin/hostapd", av_hapd);
    sys_sleep_ms(200u);

    /* 4. Configure static IPv4 on ap0 */
    char ip_str[20];
    uint32_t ipos = 0u;
    wifi_append_ipv4(ip_str, &ipos, sizeof(ip_str), ip_be, ip_last);
    char *av_ifc[6] = { "/sbin/ifconfig", "ap0", ip_str, "netmask", "255.255.255.0", 0 };
    bt_run_helper("/sbin/ifconfig", av_ifc);
    char *av_up[4] = { "/sbin/ifconfig", "ap0", "up", 0 };
    bt_run_helper("/sbin/ifconfig", av_up);

    /* 5. Write /tmp/s5_dhcpd.conf + empty leases & start /usr/sbin/dhcpd */
    pos = 0u;
    wifi_append_str(conf, &pos, sizeof(conf),
        "ddns-update-style none;\n"
        "default-lease-time 3600;\n"
        "max-lease-time 7200;\n"
        "subnet ");
    wifi_append_ipv4(conf, &pos, sizeof(conf), ip_be, 0u);
    wifi_append_str(conf, &pos, sizeof(conf), " netmask 255.255.255.0 {\n  range ");
    wifi_append_ipv4(conf, &pos, sizeof(conf), ip_be, (ip_last == 1u) ? 2u : 10u);
    wifi_append_str(conf, &pos, sizeof(conf), " ");
    wifi_append_ipv4(conf, &pos, sizeof(conf), ip_be, 30u);
    wifi_append_str(conf, &pos, sizeof(conf), ";\n  option routers ");
    wifi_append_ipv4(conf, &pos, sizeof(conf), ip_be, ip_last);
    wifi_append_str(conf, &pos, sizeof(conf), ";\n}\n");
    (void)wifi_write_file(S5_WIFI_DHCPD_CONF, conf, pos);
    (void)wifi_write_file(S5_WIFI_DHCPD_LEASES, "", 0u);

    char *av_dhcp[9] = {
        "/usr/sbin/dhcpd",
        "-cf", S5_WIFI_DHCPD_CONF,
        "-lf", S5_WIFI_DHCPD_LEASES,
        "-pf", S5_WIFI_DHCPD_PID,
        "ap0", 0
    };
    bt_run_helper("/usr/sbin/dhcpd", av_dhcp);
    s_wifi_ap_owned = 1u;
}

static void wifi_ctrl_handle(volatile uint8_t *shm, const S5NetWifiCtrlReq *req) {
    if (req->mode == S5_NET_WIFI_MODE_STOP) {
        wifi_ctrl_teardown();
    } else if (req->mode == S5_NET_WIFI_MODE_AP) {
        wifi_ctrl_start_ap(req);
    }
    probe_wifi_status(shm, 1);
}

#endif /* S5NETD_WIFI_H */
