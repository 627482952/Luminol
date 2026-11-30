/* Lumix DC-S5 (MC801 V2.9) General-Purpose Cross-CPU Network Layer (RTOS Core)
 *
 * Ultra-lean (~2.5 KB .text, ~400 B .bss) transport over:
 *   - Control doorbell : Panasonic ICC Ch2 (0xC002 -> CPU3 /dev/icc2 via SGI14)
 *   - Data plane       : 128 KiB uncached shared-memory dual ring @ 0x87A00000
 *
 * Strict Zero-Overhead Guarantee when disabled:
 *   - s5_net_poll() returns on its first branch (if (!s_net.enabled) return 0;)
 *   - Zero ICC writes, zero SHM touches, zero sockets while disabled.
 */
#include "s5_net_abi.h"
#include "s5_sdk.h"

typedef struct {
    uint8_t          used;
    uint8_t          pad;
    uint16_t         port;
    s5_net_accept_cb on_accept;
    s5_net_event_cb  on_event;
    void            *ctx;
} S5NetListener;

typedef struct {
    uint8_t         used;
    uint8_t         pad[3];
    s5_net_event_cb on_event;
    void           *ctx;
} S5NetConn;

typedef struct {
    uint8_t       enabled;
    uint8_t       pad;
    uint16_t      enable_retry_ticks;
    S5NetListener listeners[S5_NET_MAX_LISTENERS];
    S5NetConn     conns[S5_NET_MAX_CONNS];
} S5NetCoreState;

static S5NetCoreState s_net;

#ifdef S5_HOST_TEST
static uint8_t *s_host_shm = 0;
void s5_net_host_set_shm(void *shm_base) {
    s_host_shm = (uint8_t *)shm_base;
}
static inline volatile uint8_t *net_shm_base(void) {
    return (volatile uint8_t *)s_host_shm;
}
static inline void net_dmb(void) {}
#else
static inline volatile uint8_t *net_shm_base(void) {
    return (volatile uint8_t *)(uintptr_t)S5_NET_SHM_PHYS_ADDR;
}
static inline void net_dmb(void) {
    __asm__ volatile("dmb sy" ::: "memory");
}
#endif

static uint32_t net_ring_used(uint32_t head, uint32_t tail, uint32_t cap) {
    if (head >= cap || tail >= cap) return 0u;
    return (head >= tail) ? (head - tail) : (cap - tail + head);
}

static uint32_t net_ring_free(uint32_t head, uint32_t tail, uint32_t cap) {
    if (cap == 0u || head >= cap || tail >= cap) return 0u;
    return (cap - 1u) - net_ring_used(head, tail, cap);
}

static void net_ring_write(volatile uint8_t *buf, uint32_t cap, uint32_t pos,
                           const uint8_t *src, uint32_t len) {
    for (uint32_t i = 0u; i < len; ++i) {
        buf[pos] = src[i];
        pos++;
        if (pos >= cap) pos = 0u;
    }
}

static void net_ring_read(const volatile uint8_t *buf, uint32_t cap, uint32_t pos,
                          uint8_t *dst, uint32_t len) {
    for (uint32_t i = 0u; i < len; ++i) {
        dst[i] = buf[pos];
        pos++;
        if (pos >= cap) pos = 0u;
    }
}

static void net_icc_kick(uint32_t op) {
    S5NetIccDoorbell db;
    db.magic    = S5_NET_SHM_MAGIC;
    db.op       = op;
    db.shm_phys = S5_NET_SHM_PHYS_ADDR;
    db.shm_size = S5_NET_SHM_SIZE;
    (void)s5_fw_icc_write(S5_NET_ICC_CH_LINUX, &db, (uint32_t)sizeof(db), 50);
}

static int net_tx_push(uint16_t type, int32_t handle, const void *payload, uint16_t len) {
    volatile uint8_t *shm = net_shm_base();
    if (!s_net.enabled || !shm) return S5_NET_ERR_DISABLED;
    if (len > S5_NET_MAX_FRAME_PAYLOAD) return S5_NET_ERR_INVAL;

    S5NetShmHdr *hdr = (S5NetShmHdr *)(void *)shm;
    volatile uint8_t *tx_buf = shm + S5_NET_TX_RING_OFF;
    uint32_t cap = hdr->tx_cap;
    if (cap == 0u || cap > S5_NET_TX_RING_CAP) return S5_NET_ERR_IO;

    uint32_t pad_len = (len + 3u) & ~3u;
    uint32_t total = (uint32_t)sizeof(S5NetFrameHdr) + pad_len;

    uint32_t head = hdr->tx_head;
    uint32_t tail = hdr->tx_tail;
    net_dmb();
    if (head >= cap || tail >= cap || net_ring_free(head, tail, cap) < total) {
        hdr->rtos_drops++;
        return S5_NET_ERR_FULL;
    }
    int was_empty = (head == tail);

    S5NetFrameHdr fh;
    fh.type = type;
    fh.len = len;
    fh.handle = handle;

    uint32_t pos = head;
    net_ring_write(tx_buf, cap, pos, (const uint8_t *)&fh, (uint32_t)sizeof(fh));
    pos = (pos + (uint32_t)sizeof(fh)) % cap;
    if (len > 0u && payload) {
        net_ring_write(tx_buf, cap, pos, (const uint8_t *)payload, len);
        pos = (pos + len) % cap;
    }
    if (pad_len > len) {
        uint8_t zeros[4] = { 0u, 0u, 0u, 0u };
        net_ring_write(tx_buf, cap, pos, zeros, pad_len - len);
        pos = (pos + (pad_len - len)) % cap;
    }
    net_dmb();
    hdr->tx_head = pos;
    hdr->tx_frames++;
    hdr->tx_bytes += len;
    net_dmb();
    /* Coalesce ICC doorbells: only kick CPU3 when TX ring transitions from empty */
    if (was_empty) net_icc_kick(S5_NET_ICC_KICK);
    return S5_NET_OK;
}

static int net_rx_pop(S5NetFrameHdr *out_hdr, uint8_t *out_payload) {
    volatile uint8_t *shm = net_shm_base();
    if (!s_net.enabled || !shm) return 0;

    S5NetShmHdr *hdr = (S5NetShmHdr *)(void *)shm;
    volatile uint8_t *rx_buf = shm + S5_NET_RX_RING_OFF;
    uint32_t cap = hdr->rx_cap;
    if (cap == 0u || cap > S5_NET_RX_RING_CAP) return 0;

    uint32_t head = hdr->rx_head;
    uint32_t tail = hdr->rx_tail;
    net_dmb();
    if (head >= cap || tail >= cap) {
        hdr->rx_tail = 0u;
        hdr->rtos_drops++;
        net_dmb();
        return 0;
    }
    uint32_t avail = net_ring_used(head, tail, cap);
    if (avail < (uint32_t)sizeof(S5NetFrameHdr)) return 0;

    S5NetFrameHdr fh;
    net_ring_read(rx_buf, cap, tail, (uint8_t *)&fh, (uint32_t)sizeof(fh));
    if (fh.len > S5_NET_MAX_FRAME_PAYLOAD) {
        hdr->rx_tail = head;
        hdr->rtos_drops++;
        net_dmb();
        return 0;
    }
    uint32_t pad_len = (fh.len + 3u) & ~3u;
    uint32_t total = (uint32_t)sizeof(fh) + pad_len;
    if (avail < total) return 0;

    uint32_t pos = (tail + (uint32_t)sizeof(fh)) % cap;
    if (fh.len > 0u)
        net_ring_read(rx_buf, cap, pos, out_payload, fh.len);
    pos = (tail + total) % cap;
    net_dmb();
    hdr->rx_tail = pos;
    net_dmb();
    *out_hdr = fh;
    return 1;
}

void s5_net_init(void) {
    /* Starts strictly DISABLED (0 overhead until explicitly enabled) */
    uint8_t *p = (uint8_t *)&s_net;
    for (uint32_t i = 0u; i < sizeof(s_net); ++i) p[i] = 0u;
}

int s5_net_set_enabled(int enable) {
    int want = enable ? 1 : 0;
    if (want == (int)s_net.enabled) return S5_NET_OK;

    volatile uint8_t *shm = net_shm_base();
    if (!shm) return S5_NET_ERR_IO;
    S5NetShmHdr *hdr = (S5NetShmHdr *)(void *)shm;

    if (want) {
        for (uint32_t i = 0u; i < S5_NET_MAX_LISTENERS; ++i) s_net.listeners[i].used = 0u;
        for (uint32_t i = 0u; i < S5_NET_MAX_CONNS; ++i)     s_net.conns[i].used = 0u;

#ifndef S5_HOST_TEST
        /* Defensive D-Cache clean+invalidate on the cached low-VA alias (0x07A00000)
         * before writing via the uncached high-VA alias (0x87A00000). */
        s5_dcache_clean_inv(S5_NET_SHM_PHYS_ADDR - 0x80000000u, S5_NET_SHM_SIZE);
#endif

        /* Initialize shared-memory control block cleanly; publish magic & enabled LAST */
        volatile uint8_t *hb = shm;
        for (uint32_t i = 0u; i < sizeof(S5NetShmHdr); ++i) hb[i] = 0u;
        hdr->tx_cap       = S5_NET_TX_RING_CAP;
        hdr->rx_cap       = S5_NET_RX_RING_CAP;
        hdr->version      = S5_NET_SHM_VERSION;
        net_dmb();
        hdr->magic        = S5_NET_SHM_MAGIC;
        hdr->rtos_enabled = 1u;
        net_dmb();

        s_net.enabled = 1u;
        s_net.enable_retry_ticks = 0u;
        net_icc_kick(S5_NET_ICC_ENABLE);
        s5_log_str("[net] enabled\n");
    } else {
        for (uint32_t i = 0u; i < S5_NET_MAX_LISTENERS; ++i) s_net.listeners[i].used = 0u;
        for (uint32_t i = 0u; i < S5_NET_MAX_CONNS; ++i)     s_net.conns[i].used = 0u;
        hdr->rtos_enabled = 0u;
        net_dmb();
        net_icc_kick(S5_NET_ICC_DISABLE);
        s_net.enabled = 0u;
        s5_log_str("[net] disabled (0-overhead)\n");
    }
    return S5_NET_OK;
}

void s5_net_shutdown(void) {
    if (s_net.enabled) (void)s5_net_set_enabled(0);
}

int s5_net_is_enabled(void) {
    return (int)s_net.enabled;
}

int s5_net_get_status(S5NetStatus *out) {
    if (!out) return S5_NET_ERR_INVAL;
    uint8_t *p = (uint8_t *)out;
    for (uint32_t i = 0u; i < sizeof(*out); ++i) p[i] = 0u;

    out->enabled = s_net.enabled;
    if (!s_net.enabled) return S5_NET_OK;

    volatile uint8_t *shm = net_shm_base();
    if (!shm) return S5_NET_ERR_IO;
    S5NetShmHdr *hdr = (S5NetShmHdr *)(void *)shm;
    net_dmb();
    out->linux_ready = (uint8_t)(hdr->linux_ready != 0u);
    out->wifi_up     = (uint8_t)(hdr->wifi_up != 0u);
    out->ipv4_be     = hdr->ipv4_be;
    out->tx_bytes    = hdr->tx_bytes;
    out->rx_bytes    = hdr->rx_bytes;
    for (uint32_t i = 0u; i < sizeof(out->if_name) - 1u; ++i) {
        out->if_name[i] = hdr->if_name[i];
        if (!hdr->if_name[i]) break;
    }
    uint8_t active = 0u;
    for (uint32_t i = 0u; i < S5_NET_MAX_CONNS; ++i)
        if (s_net.conns[i].used) active++;
    out->active_conns = active;
    return S5_NET_OK;
}

int s5_net_tcp_listen(uint16_t port, s5_net_accept_cb on_accept, s5_net_event_cb on_event, void *ctx) {
    if (!s_net.enabled) return S5_NET_ERR_DISABLED;
    if (port == 0u || !on_event) return S5_NET_ERR_INVAL;

    int32_t slot = -1;
    for (uint32_t i = 0u; i < S5_NET_MAX_LISTENERS; ++i) {
        if (!s_net.listeners[i].used) { slot = (int32_t)i; break; }
    }
    if (slot < 0) return S5_NET_ERR_FULL;

    s_net.listeners[slot].used      = 1u;
    s_net.listeners[slot].port      = port;
    s_net.listeners[slot].on_accept = on_accept;
    s_net.listeners[slot].on_event  = on_event;
    s_net.listeners[slot].ctx       = ctx;

    S5NetListenReq req;
    req.port    = port;
    req.backlog = 4u;
    int rc = net_tx_push(S5_NET_MSG_LISTEN_REQ, slot, &req, (uint16_t)sizeof(req));
    if (rc != S5_NET_OK) {
        s_net.listeners[slot].used = 0u;
        return rc;
    }
    return slot;
}

int s5_net_tcp_unlisten(int32_t listener_id) {
    if (!s_net.enabled) return S5_NET_ERR_DISABLED;
    if (listener_id < 0 || (uint32_t)listener_id >= S5_NET_MAX_LISTENERS || !s_net.listeners[listener_id].used)
        return S5_NET_ERR_NOT_FOUND;
    s_net.listeners[listener_id].used = 0u;
    return net_tx_push(S5_NET_MSG_LISTEN_CLOSE, listener_id, 0, 0u);
}

int s5_net_tcp_connect(uint32_t ipv4_be, uint16_t port, s5_net_event_cb on_event, void *ctx) {
    if (!s_net.enabled) return S5_NET_ERR_DISABLED;
    if (port == 0u || !on_event) return S5_NET_ERR_INVAL;

    int32_t cid = -1;
    /* Outbound RTOS connects own slots S5_NET_OUTBOUND_BASE..S5_NET_MAX_CONNS-1 */
    for (uint32_t i = S5_NET_OUTBOUND_BASE; i < S5_NET_MAX_CONNS; ++i) {
        if (!s_net.conns[i].used) { cid = (int32_t)i; break; }
    }
    if (cid < 0) return S5_NET_ERR_FULL;

    s_net.conns[cid].used     = 1u;
    s_net.conns[cid].on_event = on_event;
    s_net.conns[cid].ctx      = ctx;

    S5NetConnectReq req;
    req.ipv4_be  = ipv4_be;
    req.port     = port;
    req.reserved = 0u;
    int rc = net_tx_push(S5_NET_MSG_CONNECT_REQ, cid, &req, (uint16_t)sizeof(req));
    if (rc != S5_NET_OK) {
        s_net.conns[cid].used = 0u;
        return rc;
    }
    return cid;
}

int s5_net_tcp_send(int32_t conn_id, const void *data, uint32_t len) {
    if (!s_net.enabled) return S5_NET_ERR_DISABLED;
    if (conn_id < 0 || (uint32_t)conn_id >= S5_NET_MAX_CONNS || !s_net.conns[conn_id].used)
        return S5_NET_ERR_NOT_FOUND;
    if (!data && len > 0u) return S5_NET_ERR_INVAL;

    /* Pre-check total TX ring headroom so encrypted SSH records never split partially */
    volatile uint8_t *shm = net_shm_base();
    if (!shm) return S5_NET_ERR_IO;
    S5NetShmHdr *hdr = (S5NetShmHdr *)(void *)shm;
    uint32_t cap = hdr->tx_cap;
    if (cap == 0u || cap > S5_NET_TX_RING_CAP) return S5_NET_ERR_IO;
    uint32_t needed = 0u;
    for (uint32_t rem = len; rem > 0u; ) {
        uint32_t c = (rem > S5_NET_MAX_FRAME_PAYLOAD) ? S5_NET_MAX_FRAME_PAYLOAD : rem;
        needed += (uint32_t)sizeof(S5NetFrameHdr) + ((c + 3u) & ~3u);
        rem -= c;
    }
    if (net_ring_free(hdr->tx_head, hdr->tx_tail, cap) < needed)
        return S5_NET_ERR_FULL;

    const uint8_t *p = (const uint8_t *)data;
    uint32_t sent = 0u;
    while (sent < len) {
        uint32_t chunk = len - sent;
        if (chunk > S5_NET_MAX_FRAME_PAYLOAD) chunk = S5_NET_MAX_FRAME_PAYLOAD;
        int rc = net_tx_push(S5_NET_MSG_SEND_DATA, conn_id, p + sent, (uint16_t)chunk);
        if (rc != S5_NET_OK)
            return (sent > 0u) ? (int)sent : rc;
        sent += chunk;
    }
    return (int)sent;
}

int s5_net_tcp_close(int32_t conn_id) {
    if (!s_net.enabled) return S5_NET_ERR_DISABLED;
    if (conn_id < 0 || (uint32_t)conn_id >= S5_NET_MAX_CONNS || !s_net.conns[conn_id].used)
        return S5_NET_ERR_NOT_FOUND;
    s_net.conns[conn_id].used = 0u;
    return net_tx_push(S5_NET_MSG_CLOSE_CONN, conn_id, 0, 0u);
}

int s5_net_poll(void) {
    /* Strict zero-overhead early exit when disabled */
    if (!s_net.enabled) return 0;

    volatile uint8_t *shm = net_shm_base();
    if (!shm) return 0;
    S5NetShmHdr *hdr = (S5NetShmHdr *)(void *)shm;

    /* Cold-boot resilience: if enabled before CPU3 s5netd opened /dev/icc2,
     * retry S5_NET_ICC_ENABLE roughly once per second until linux_ready == 1. */
    if (hdr->linux_ready == 0u) {
        if (++s_net.enable_retry_ticks >= 50u) {
            s_net.enable_retry_ticks = 0u;
            net_icc_kick(S5_NET_ICC_ENABLE);
        }
    } else {
        s_net.enable_retry_ticks = 0u;
    }

    uint8_t *rx_tmp = (uint8_t *)(void *)(shm + S5_NET_RTOS_SCRATCH_OFF);

    int processed = 0;
    S5NetFrameHdr fh;
    while (processed < 32 && net_rx_pop(&fh, rx_tmp)) {
        processed++;
        if (fh.type == S5_NET_MSG_ACCEPT_EV && fh.len >= sizeof(S5NetAcceptEv)) {
            S5NetAcceptEv ev;
            const uint8_t *s = rx_tmp;
            uint8_t *d = (uint8_t *)&ev;
            for (uint32_t i = 0u; i < sizeof(ev); ++i) d[i] = s[i];

            int32_t cid = fh.handle;
            int32_t lid = ev.listener_id;
            if (cid >= 0 && (uint32_t)cid < S5_NET_INBOUND_MAX &&
                lid >= 0 && (uint32_t)lid < S5_NET_MAX_LISTENERS &&
                s_net.listeners[lid].used) {
                s_net.conns[cid].used     = 1u;
                s_net.conns[cid].on_event = s_net.listeners[lid].on_event;
                s_net.conns[cid].ctx      = s_net.listeners[lid].ctx;
                if (s_net.listeners[lid].on_accept) {
                    s_net.listeners[lid].on_accept(s_net.listeners[lid].ctx, lid, cid,
                                                   ev.peer_ipv4_be, ev.peer_port);
                }
            } else if (cid >= 0 && (uint32_t)cid < S5_NET_MAX_CONNS) {
                /* Listener already closed: tell Linux to close the orphaned socket */
                (void)net_tx_push(S5_NET_MSG_CLOSE_CONN, cid, 0, 0u);
            }
        } else if (fh.type == S5_NET_MSG_CONNECT_ACK) {
            int32_t cid = fh.handle;
            if (cid >= 0 && (uint32_t)cid < S5_NET_MAX_CONNS && s_net.conns[cid].used) {
                int32_t rc = 0;
                if (fh.len >= 4u) {
                    const uint8_t *s = rx_tmp;
                    uint8_t *d = (uint8_t *)&rc;
                    for (uint32_t i = 0u; i < 4u; ++i) d[i] = s[i];
                }
                s5_net_event_cb cb = s_net.conns[cid].on_event;
                void *ctx = s_net.conns[cid].ctx;
                if (rc == 0) {
                    if (cb) cb(ctx, cid, S5_NET_EV_CONNECTED, 0, 0u);
                } else {
                    s_net.conns[cid].used = 0u;
                    if (cb) cb(ctx, cid, S5_NET_EV_CLOSED, 0, 0u);
                }
            }
        } else if (fh.type == S5_NET_MSG_RECV_DATA) {
            int32_t cid = fh.handle;
            if (cid >= 0 && (uint32_t)cid < S5_NET_MAX_CONNS && s_net.conns[cid].used) {
                if (s_net.conns[cid].on_event)
                    s_net.conns[cid].on_event(s_net.conns[cid].ctx, cid, S5_NET_EV_DATA,
                                              rx_tmp, fh.len);
            }
        } else if (fh.type == S5_NET_MSG_CONN_CLOSED) {
            int32_t cid = fh.handle;
            if (cid >= 0 && (uint32_t)cid < S5_NET_MAX_CONNS && s_net.conns[cid].used) {
                s5_net_event_cb cb = s_net.conns[cid].on_event;
                void *ctx = s_net.conns[cid].ctx;
                s_net.conns[cid].used = 0u;
                if (cb) cb(ctx, cid, S5_NET_EV_CLOSED, 0, 0u);
            }
        }
    }
    /* Deliver periodic tick ONLY to currently active connections (0 overhead when idle) */
    for (uint32_t i = 0u; i < S5_NET_MAX_CONNS; ++i) {
        if (s_net.conns[i].used && s_net.conns[i].on_event) {
            s_net.conns[i].on_event(s_net.conns[i].ctx, (int32_t)i, S5_NET_EV_TICK, 0, 0u);
        }
    }
    return processed;
}
