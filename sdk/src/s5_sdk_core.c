#include "s5_sdk.h"

/* 32-byte aligned DMA bounce buffer for FAT32/exFAT hardware DMA */
static uint8_t           s_dma_buf[512] __attribute__((aligned(32)));
static volatile uint32_t s_fs_io_lock = 0u;

static void fs_io_lock(void) {
#ifndef S5_HOST_TEST
    while (__sync_lock_test_and_set(&s_fs_io_lock, 1u) != 0u) {
        __asm__ volatile("yield" ::: "memory");
    }
    __asm__ volatile("dmb sy" ::: "memory");
#else
    (void)s_fs_io_lock;
#endif
}

static void fs_io_unlock(void) {
#ifndef S5_HOST_TEST
    __asm__ volatile("dmb sy" ::: "memory");
    __sync_lock_release(&s_fs_io_lock);
#else
    (void)s_fs_io_lock;
#endif
}

#ifndef S5_HOST_TEST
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
#endif

void s5_dcache_clean(uint32_t addr, uint32_t bytes) {
#ifdef S5_HOST_TEST
    (void)addr; (void)bytes;
#else
    uint32_t p = addr & ~31u;
    uint32_t end = (addr + bytes + 31u) & ~31u;
    __asm__ volatile("dsb sy" ::: "memory");
    for (; p < end; p += 32u)
        __asm__ volatile("mcr p15, 0, %0, c7, c10, 1" :: "r"(p) : "memory");
    __asm__ volatile("dsb sy" ::: "memory");
#endif
}

void s5_dcache_clean_inv(uint32_t addr, uint32_t bytes) {
#ifdef S5_HOST_TEST
    (void)addr; (void)bytes;
#else
    uint32_t p = addr & ~31u;
    uint32_t end = (addr + bytes + 31u) & ~31u;
    __asm__ volatile("dsb sy" ::: "memory");
    for (; p < end; p += 32u)
        __asm__ volatile("mcr p15, 0, %0, c7, c14, 1" :: "r"(p) : "memory");
    __asm__ volatile("dsb sy" ::: "memory");
#endif
}

void s5_icache_sync_smp(uint32_t addr, uint32_t bytes) {
#ifdef S5_HOST_TEST
    (void)addr; (void)bytes;
#else
    s5_dcache_clean(addr, bytes);
    uint32_t z = 0u;
    __asm__ volatile(
        "mcr p15, 0, %0, c7, c1, 0\n\t"
        "mcr p15, 0, %0, c7, c5, 0\n\t"
        "mcr p15, 0, %0, c7, c5, 6\n\t"
        "dsb sy\n\t"
        "isb"
        :: "r"(z) : "memory"
    );
#endif
}

void s5_yield_ms(uint32_t ms) {
    (void)s5_fw_rtos_dly_tsk(ms);
}

static uint32_t u8_to_ieee754_norm(uint8_t v) {
    if (v == 0u) return 0x00000000u;
    if (v == 255u) return 0x3F800000u;
    uint32_t m = (uint32_t)v;
    int exp = 127 - 8;
    while ((m & 0x80u) == 0u) {
        m <<= 1;
        exp--;
    }
    return ((uint32_t)exp << 23) | ((m & 0x7Fu) << 16);
}

void s5_gfx_rect_rgba8(int32_t x, int32_t y, int32_t w, int32_t h,
                       uint8_t r, uint8_t g, uint8_t b, uint8_t a) {
    uint32_t color[4] = {
        u8_to_ieee754_norm(r), u8_to_ieee754_norm(g),
        u8_to_ieee754_norm(b), u8_to_ieee754_norm(a),
    };
    int32_t prev = s5_fw_vg_geti(0x1131u); /* VG_SCISSORING = 0x1131 */
    if (prev != 0) s5_fw_vg_seti(0x1131u, 0);
    s5_fw_vg_setfv(0x1121u, 4, color);
    s5_fw_vg_clear(x, y, w, h);
    if (prev != 0) s5_fw_vg_seti(0x1131u, prev);
}

s5_key_t s5_decode_phys_key(const uint32_t *pkt) {
    if (!pkt) return S5_KEY_NONE;
    /* Hardware-verified bitmasks from DC-S5 V2.9 03_program.bin @ 0x06F10054..0x06F10278:
     *   b0 (pkt[1]/pkt[2]): 0x01=LEFT, 0x02=RIGHT, 0x04=UP, 0x08=DOWN, 0x10=CENTER,
     *                       0x20=PLAY, 0x40=DISP, 0x80=DELETE, 0x2000=Q.MENU,
     *                       0x04000000=CTRL_DIAL_L (UP), 0x08000000=CTRL_DIAL_R (DOWN)
     *   b1 (pkt[5]):        0x55=FRONT/REAR/GRIP DIAL_L, 0xAA=DIAL_R, 0x00200000=SET
     *   b2 (pkt[9]/pkt[10]): 0x01|0x20=JOY_L, 0x02|0x40=JOY_R, 0x04|0x80=JOY_U,
     *                        0x08|0x100=JOY_D, 0x10|0x200=JOY_CENTER */
    uint32_t b0_trig = pkt[1], b0_rep = pkt[2], b1_trig = pkt[5], b2_trig = pkt[9], b2_rep = pkt[10];
    uint32_t b0_nav = b0_trig | b0_rep;
    uint32_t b2_nav = b2_trig | b2_rep;
    if ((b0_nav & 0x04u) || (b2_nav & 0x84u) || (b0_trig & 0x04000000u)) return S5_KEY_UP;
    if ((b0_nav & 0x08u) || (b2_nav & 0x108u) || (b0_trig & 0x08000000u)) return S5_KEY_DOWN;
    if ((b0_nav & 0x01u) || (b2_nav & 0x21u) || (b1_trig & 0x55u))       return S5_KEY_LEFT;
    if ((b0_nav & 0x02u) || (b2_nav & 0x42u) || (b1_trig & 0xAAu))       return S5_KEY_RIGHT;
    if ((b0_trig & 0x10u) || (b2_trig & 0x210u) || (b1_trig & 0x00200000u)) return S5_KEY_CENTER;
    if ((b0_trig & 0x000020A0u) || (b1_trig & 0x00004000u))              return S5_KEY_BACK;
    return S5_KEY_NONE;
}

int s5_file_write_all(const char *path, const void *data, uint32_t len) {
    uint32_t drv = 0u, fd = 0u;
    const char *rel = 0;
    uint16_t flag = 0u;
    fs_io_lock();
    if (s5_fw_fs_parse_path(path, &drv, &rel, &flag) != 0u) {
        fs_io_unlock();
        return S5_ERR_IO;
    }
    if (s5_fw_fs_open(drv, &fd, rel, S5_FS_MODE_CREATE) != 0u) {
        if (s5_fw_fs_open(drv, &fd, rel, S5_FS_MODE_TRUNC) != 0u) {
            fs_io_unlock();
            return S5_ERR_IO;
        }
    }
#ifndef S5_HOST_TEST
    (void)s5_fw_fs_seek(fd, 0u, 1u);
#endif
    const uint8_t *src = (const uint8_t *)data;
    uint32_t off = 0u;
    while (off < len) {
        uint32_t chunk = (len - off > sizeof(s_dma_buf)) ? (uint32_t)sizeof(s_dma_buf) : (len - off);
        for (uint32_t i = 0u; i < chunk; ++i) s_dma_buf[i] = src[off + i];
        s5_dcache_clean((uint32_t)(uintptr_t)s_dma_buf, chunk);
        uint32_t stat[2] = { 0u, 0u };
        if (s5_fw_fs_write(fd, s_dma_buf, 0u, chunk, 0u, stat) != 0u || stat[1] != chunk) {
            s5_fw_fs_close(fd, 0u);
            fs_io_unlock();
            return S5_ERR_IO;
        }
        off += chunk;
    }
    s5_fw_fs_close(fd, 0u);
    fs_io_unlock();
    return S5_OK;
}

int s5_file_read_all(const char *path, void *dst, uint32_t max_len, uint32_t *out_read) {
    uint32_t drv = 0u, fd = 0u;
    const char *rel = 0;
    uint16_t flag = 0u;
    if (out_read) *out_read = 0u;
    fs_io_lock();
    if (s5_fw_fs_parse_path(path, &drv, &rel, &flag) != 0u) {
        fs_io_unlock();
        return S5_ERR_IO;
    }
    if (s5_fw_fs_open(drv, &fd, rel, S5_FS_MODE_READ) != 0u) {
        fs_io_unlock();
        return S5_ERR_IO;
    }
    uint8_t *out = (uint8_t *)dst;
    uint32_t total = 0u;
    while (total < max_len) {
        uint32_t chunk = (max_len - total > sizeof(s_dma_buf)) ? (uint32_t)sizeof(s_dma_buf) : (max_len - total);
        s5_dcache_clean_inv((uint32_t)(uintptr_t)s_dma_buf, chunk);
        uint32_t stat[2] = { 0u, 0u };
        if (s5_fw_fs_read(fd, s_dma_buf, 0u, chunk, 0u, stat) != 0u || stat[1] == 0u)
            break;
        s5_dcache_clean_inv((uint32_t)(uintptr_t)s_dma_buf, stat[1]);
        for (uint32_t i = 0u; i < stat[1]; ++i) out[total + i] = s_dma_buf[i];
        total += stat[1];
        if (stat[1] < chunk) break;
    }
    s5_fw_fs_close(fd, 0u);
    fs_io_unlock();
    if (out_read) *out_read = total;
    return S5_OK;
}

static int is_fat83_char(char c) {
    if ((c >= 'A' && c <= 'Z') || (c >= 'a' && c <= 'z') || (c >= '0' && c <= '9')) return 1;
    if (c == '_' || c == '-') return 1;
    return 0;
}

int s5_file_validate_83(const char *path) {
    if (!path) return S5_ERR_INVAL;
    if (!((path[0] == 'A' || path[0] == 'B') && path[1] == ':' && path[2] == '\\'))
        return S5_ERR_INVAL;
    const char *p = path + 3;
    if (*p == '\0') return S5_ERR_INVAL;
    while (*p) {
        uint32_t base_len = 0u, ext_len = 0u;
        int in_ext = 0;
        while (*p && *p != '\\') {
            if (*p == '/') return S5_ERR_INVAL;
            if (*p == '.') {
                if (in_ext || base_len == 0u) return S5_ERR_INVAL;
                in_ext = 1;
            } else {
                if (!is_fat83_char(*p)) return S5_ERR_INVAL;
                if (!in_ext) {
                    if (++base_len > 8u) return S5_ERR_INVAL;
                } else {
                    if (++ext_len > 3u) return S5_ERR_INVAL;
                }
            }
            p++;
        }
        if (base_len == 0u) return S5_ERR_INVAL;
        if (in_ext && ext_len == 0u) return S5_ERR_INVAL; /* Reject trailing dot (e.g. A:\FOO.) */
        if (*p == '\\') {
            if (in_ext) return S5_ERR_INVAL; /* Directory segments must not have extension */
            p++;
            if (*p == '\0') return S5_ERR_INVAL;
        }
    }
    return S5_OK;
}

int s5_file_open(const char *path, uint32_t write_mode, uint32_t *out_fd) {
    if (!path || !out_fd) return S5_ERR_INVAL;
    if (s5_file_validate_83(path) != S5_OK) return S5_ERR_INVAL;
    uint32_t drv = 0u, fd = 0u;
    const char *rel = 0;
    uint16_t flag = 0u;
    fs_io_lock();
    if (s5_fw_fs_parse_path(path, &drv, &rel, &flag) != 0u) {
        fs_io_unlock();
        return S5_ERR_IO;
    }
    if (!write_mode) {
        if (s5_fw_fs_open(drv, &fd, rel, S5_FS_MODE_READ) != 0u) {
            fs_io_unlock();
            return S5_ERR_IO;
        }
    } else {
        if (s5_fw_fs_open(drv, &fd, rel, S5_FS_MODE_CREATE) != 0u) {
            if (s5_fw_fs_open(drv, &fd, rel, S5_FS_MODE_TRUNC) != 0u) {
                fs_io_unlock();
                return S5_ERR_IO;
            }
        }
#ifndef S5_HOST_TEST
        (void)s5_fw_fs_seek(fd, 0u, 1u);
#endif
    }
    fs_io_unlock();
    *out_fd = fd;
    return S5_OK;
}

int s5_file_read(uint32_t fd, void *dst, uint32_t len, uint32_t *out_read) {
    if (out_read) *out_read = 0u;
    if (!dst && len > 0u) return S5_ERR_INVAL;
    uint8_t *out = (uint8_t *)dst;
    uint32_t total = 0u;
    fs_io_lock();
    while (total < len) {
        uint32_t chunk = (len - total > sizeof(s_dma_buf)) ? (uint32_t)sizeof(s_dma_buf) : (len - total);
        s5_dcache_clean_inv((uint32_t)(uintptr_t)s_dma_buf, chunk);
        uint32_t stat[2] = { 0u, 0u };
        uint32_t rrc = s5_fw_fs_read(fd, s_dma_buf, 0u, chunk, 0u, stat);
        if (rrc != 0u) {
            fs_io_unlock();
            if (out_read) *out_read = total;
            return S5_ERR_IO;
        }
        uint32_t got = stat[1];
        if (got == 0u) break;
        if (got > chunk) got = chunk;
        s5_dcache_clean_inv((uint32_t)(uintptr_t)s_dma_buf, got);
        for (uint32_t i = 0u; i < got; ++i) out[total + i] = s_dma_buf[i];
        total += got;
        if (got < chunk) break;
    }
    fs_io_unlock();
    if (out_read) *out_read = total;
    return S5_OK;
}

int s5_file_write(uint32_t fd, const void *src, uint32_t len, uint32_t *out_written) {
    if (out_written) *out_written = 0u;
    if (!src && len > 0u) return S5_ERR_INVAL;
    const uint8_t *in = (const uint8_t *)src;
    uint32_t off = 0u;
    fs_io_lock();
    while (off < len) {
        uint32_t chunk = (len - off > sizeof(s_dma_buf)) ? (uint32_t)sizeof(s_dma_buf) : (len - off);
        for (uint32_t i = 0u; i < chunk; ++i) s_dma_buf[i] = in[off + i];
        s5_dcache_clean((uint32_t)(uintptr_t)s_dma_buf, chunk);
        uint32_t stat[2] = { 0u, 0u };
        if (s5_fw_fs_write(fd, s_dma_buf, 0u, chunk, 0u, stat) != 0u || stat[1] != chunk) {
            fs_io_unlock();
            if (out_written) *out_written = off;
            return S5_ERR_IO;
        }
        off += chunk;
    }
    fs_io_unlock();
    if (out_written) *out_written = off;
    return S5_OK;
}

int s5_file_close(uint32_t fd) {
    fs_io_lock();
    uint32_t rc = s5_fw_fs_close(fd, 0u);
    fs_io_unlock();
    return (rc == 0u) ? S5_OK : S5_ERR_IO;
}

/* Warm-reboot-persistent ring log @ 0x0F300040 (header 16B + ring body) */
typedef struct {
    uint32_t magic;
    uint32_t head;
    uint32_t capacity;
    uint32_t seq;
} S5RingLogHdr;

#define S5_RING_LOG_MAGIC 0x474C3553u /* "S5LG" */
#define S5_RING_LOG_CAP   4096u

#ifdef S5_HOST_TEST
static uint8_t s_host_ring[sizeof(S5RingLogHdr) + S5_RING_LOG_CAP];
#endif

void s5_log_str(const char *msg) {
    if (!msg) return;
#ifdef S5_HOST_TEST
    volatile S5RingLogHdr *hdr = (volatile S5RingLogHdr *)s_host_ring;
    volatile uint8_t *body = (volatile uint8_t *)(s_host_ring + sizeof(S5RingLogHdr));
#else
    volatile S5RingLogHdr *hdr = (volatile S5RingLogHdr *)(uintptr_t)S5_PERSIST_LOG_ADDR;
    volatile uint8_t *body = (volatile uint8_t *)(uintptr_t)(S5_PERSIST_LOG_ADDR + sizeof(S5RingLogHdr));
#endif
    if (hdr->magic != S5_RING_LOG_MAGIC || hdr->capacity != S5_RING_LOG_CAP) {
        hdr->head = 0u;
        hdr->capacity = S5_RING_LOG_CAP;
        hdr->seq = 0u;
        hdr->magic = S5_RING_LOG_MAGIC;
    }
    uint32_t h = hdr->head % S5_RING_LOG_CAP;
    while (*msg) {
        body[h] = (uint8_t)(*msg++);
        h = (h + 1u) % S5_RING_LOG_CAP;
    }
    hdr->head = h;
    hdr->seq++;
#ifndef S5_HOST_TEST
    s5_dcache_clean(S5_PERSIST_LOG_ADDR, (uint32_t)(sizeof(S5RingLogHdr) + S5_RING_LOG_CAP));
#endif
}
