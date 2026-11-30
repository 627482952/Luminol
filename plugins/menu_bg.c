/* Official Panasonic Menu Wallpaper Plugin: menu_bg.s5p (strict FAT32 8.3, Zero-FPU)
 *
 * Beautifies the OFFICIAL Panasonic Lumix DC-S5 camera menu (NOT Luminol's own menu!)
 * using the real-HW verified 1.42 MiB 07_postboot3 tail cave:
 *   S5_CAVE_MENUBG_POOL_ADDR = 0x07D7C000, size = 1,486,848 B (1.42 MiB)
 *
 * Native 1:1 960x640 RGB565 wallpaper layout:
 *   - 960 x 640 x 2 B = 1,228,800 B (1.17 MiB <= 1.42 MiB cave, 0 B pixel storage in Arena!)
 *   - Top-down row-major RGB565 matching DMP OSD framebuffer directly (zero scaling blur!)
 *   - Built-in procedural dark LUMIX studio wallpaper + up to 8 SD wallpapers:
 *       A:\BG\01.S5B .. A:\BG\08.S5B  (fallback B:\BG\01.S5B .. B:\BG\08.S5B)
 *       Generated from any JPG/PNG/WebP via: python3 tools/make_bg.py photo.jpg 01.S5B
 *
 * Official Menu Compositor Architecture (05_postboot1.bin):
 *   - Chains BL hooks at 0x072895F8 & 0x0728962E (both call official page compositor 0x072890D8)
 *   - Entry latches surf=[page+0x2C], target index=[surf+0x0E], FB A/B (0x0DA0A800/0x0DD0A800)
 *   - Calls orig() -> vgFinish(0x065D92CA) -> validates official dark page marker (0xFF010101)
 *     + LUMIX dual blue chrome rules (header x=500 y=48..64 & sidebar x=108..126 y=100)
 *   - Performs smart text-preserving alpha blend into uncached FB (0xRRGGBBAA, stride 1024)
 *     with anti-double-tint partial-redraw protection and zero LiveView/Luminol contamination
 *   - Clean hot-unload & warm-reboot teardown via api->register_deinit() + hook_remove()
 */
#include <stddef.h>
#include "s5_plugin_abi.h"

#define FOURCC_MNBG            0x47424E4Du /* "MNBG" */
#define S5_BG_FILE_MAGIC       0x47423553u /* "S5BG" */
#define S5_BG_FMT_RGB565       2u

#define BG_W                   960u
#define BG_H                   640u
#define BG_PIXELS              (BG_W * BG_H)             /* 614,400 px */
#define BG_BYTES               (BG_PIXELS * 2u)          /* 1,228,800 B = 1.17 MiB */
#define DMP_FB_STRIDE          1024u
#define DMP_FB0_PA             0x0DA0A800u
#define DMP_FB1_PA             0x0DD0A800u

static inline int is_dark_page_marker(uint32_t v) {
    /* 0xFF010101 split cleanly so literal pool never emits 0xFFxx NEON-aliased halfwords */
    return (v >> 24) == 0xFFu && (v & 0x00FFFFFFu) == 0x010101u;
}

/* Verified MC801 V2.9 addresses (outside all 47 protected redlines) */
#define VA_PB1_PAGE_COMPOSE_0  0x072895F8u /* BL 0x072890D8 in 05_postboot1.bin */
#define VA_PB1_PAGE_COMPOSE_1  0x0728962Eu /* BL 0x072890D8 in 05_postboot1.bin */
#define VA_VG_FINISH           0x065D92CAu /* vgFinish() — drain DMP jobs before CPU blend */
#define VA_FS_PARSE_PATH       0x06426DA6u
#define VA_FS_OPEN             0x067DC0D4u
#define VA_FS_READ             0x06432F00u
#define VA_FS_CLOSE            0x067DA160u
#define FS_MODE_READ           0x0001u

#define BG_IO_CHUNK_BYTES      4096u
#define BG_MODE_COUNT          10u /* 0=Off, 1=Built-in, 2..9 = 01.S5B..08.S5B */
#define BG_OPACITY_COUNT       4u
#define BG_BLEND_COUNT         2u
#define BG_SCOPE_COUNT         2u

typedef void     (*page_compose_fn)(uint32_t page, uint32_t a1, uint32_t a2, uint32_t a3);
typedef void     (*vg_finish_fn)(void);
typedef uint32_t (*fs_parse_fn)(const char *path, uint32_t *out_drv, const char **out_rel, uint16_t *out_flag);
typedef uint32_t (*fs_open_fn)(uint32_t drv, uint32_t *out_fd, const char *rel, uint32_t mode);
typedef uint32_t (*fs_read_fn)(uint32_t fd, void *buf, uint32_t flags, uint32_t len, uint32_t z, uint32_t *out_stat);
typedef uint32_t (*fs_close_fn)(uint32_t fd, uint32_t flags);

/* Compact relocatable state (~4.2 KiB .bss total — Zero-FPU, Zero-libc) */
static const S5CoreApi *s_api = 0;
static uint8_t          s_io_buf[BG_IO_CHUNK_BYTES] __attribute__((aligned(32)));

static S5HookId         s_hk_comp0   = S5_HOOK_INVALID_ID;
static S5HookId         s_hk_comp1   = S5_HOOK_INVALID_ID;
static page_compose_fn  s_next_comp0 = 0;
static page_compose_fn  s_next_comp1 = 0;

/* User-configurable settings (persisted in A:\S5_UD_A/B.BIN via S5_UI_FLAG_PERSIST) */
static int32_t          s_bg_mode     = 0; /* 0=Off, 1=Built-in, 2..9=SD 01..08 */
static int32_t          s_opacity_idx = 1; /* 0=15%, 1=25%, 2=35%, 3=50% */
static int32_t          s_blend_mode  = 0; /* 0=Smart text-protect, 1=Uniform tint */
static int32_t          s_scope_mode  = 0; /* 0=Official Main Menu only, 1=All official dark pages */
static uint8_t          s_bg_ready    = 0u;
static uint32_t         s_blend_hits  = 0u;

static const uint8_t OPACITY_ALPHA[BG_OPACITY_COUNT] = { 38u, 64u, 90u, 128u }; /* 15%, 25%, 35%, 50% */

static const char *const BG_MODE_LABELS[BG_MODE_COUNT] = {
    "关闭(原厂纯黑)", "内置暗纹",
    "壁纸 01", "壁纸 02", "壁纸 03", "壁纸 04",
    "壁纸 05", "壁纸 06", "壁纸 07", "壁纸 08",
};

static const char *const BG_OPACITY_LABELS[BG_OPACITY_COUNT] = {
    "15% (极淡)", "25% (标准)", "35% (清晰)", "50% (浓郁)",
};

static const char *const BG_BLEND_LABELS[BG_BLEND_COUNT] = {
    "智能护字", "全局叠色",
};

static const char *const BG_SCOPE_LABELS[BG_SCOPE_COUNT] = {
    "仅官方主菜单", "全部深色菜单",
};

static void str_append(char *dst, uint32_t *pos, uint32_t cap, const char *s) {
    while (*s && *pos + 1u < cap) dst[(*pos)++] = *s++;
    if (*pos < cap) dst[*pos] = '\0';
}

static void str_append_u32(char *dst, uint32_t *pos, uint32_t cap, uint32_t v) {
    char tmp[12];
    uint32_t n = 0u;
    if (v == 0u) {
        if (*pos + 1u < cap) dst[(*pos)++] = '0';
        if (*pos < cap) dst[*pos] = '\0';
        return;
    }
    while (v > 0u && n < sizeof(tmp)) {
        tmp[n++] = (char)('0' + (v % 10u));
        v /= 10u;
    }
    while (n > 0u && *pos + 1u < cap)
        dst[(*pos)++] = tmp[--n];
    if (*pos < cap) dst[*pos] = '\0';
}

static uint32_t rd_u32le(const uint8_t *p) {
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

static uint16_t rd_u16le(const uint8_t *p) {
    return (uint16_t)p[0] | ((uint16_t)p[1] << 8);
}

static inline uint16_t pack_rgb565(uint32_t r, uint32_t g, uint32_t b) {
    if (r > 255u) r = 255u;
    if (g > 255u) g = 255u;
    if (b > 255u) b = 255u;
    return (uint16_t)(((r & 0xF8u) << 8) | ((g & 0xFCu) << 3) | (b >> 3));
}

/* ============================================================================
 * 1.42 MiB PB3 Cave Wallpaper Storage (0x07D7C000: 960x640 RGB565 = 1.17 MiB)
 * ============================================================================ */

static void bg_render_builtin(void) {
    uint16_t *dst = (uint16_t *)(uintptr_t)S5_CAVE_MENUBG_POOL_ADDR;
    uint32_t idx = 0u;
    for (uint32_t y = 0u; y < BG_H; ++y) {
        /* Top-down studio gradient: deep LUMIX slate-blue upper-left -> warm amber glow lower-right */
        uint32_t gy = (y * 255u) / (BG_H - 1u);
        for (uint32_t x = 0u; x < BG_W; ++x) {
            uint32_t gx = (x * 255u) / (BG_W - 1u);
            uint32_t warm = (gx * 3u + gy * 2u) / 5u;
            uint32_t cool = ((255u - gx) * 2u + (255u - gy) * 3u) / 5u;
            uint32_t grid = (((x & 31u) == 0u) || ((y & 31u) == 0u)) ? 14u : 0u;
            uint32_t r = 18u + (warm * 175u) / 255u + grid;
            uint32_t g = 22u + (warm * 112u) / 255u + (cool * 40u) / 255u + grid;
            uint32_t b = 36u + (cool * 155u) / 255u + grid;
            dst[idx++] = pack_rgb565(r, g, b);
        }
    }
    if (s_api) s_api->dcache_clean(S5_CAVE_MENUBG_POOL_ADDR, BG_BYTES);
    s_bg_ready = 1u;
}

static int bg_load_sd_slot(uint32_t slot_1_to_8) {
    fs_parse_fn f_parse = (fs_parse_fn)(uintptr_t)(VA_FS_PARSE_PATH | 1u);
    fs_open_fn  f_open  = (fs_open_fn)(uintptr_t)(VA_FS_OPEN | 1u);
    fs_read_fn  f_read  = (fs_read_fn)(uintptr_t)(VA_FS_READ | 1u);
    fs_close_fn f_close = (fs_close_fn)(uintptr_t)(VA_FS_CLOSE | 1u);

    char path[20];
    uint32_t drv = 0u, fd = 0u;
    const char *rel = 0;
    uint16_t flag = 0u;
    int opened = 0;

    for (uint32_t d = 0u; d < 2u; ++d) {
        path[0]  = (d == 0u) ? 'A' : 'B';
        path[1]  = ':'; path[2]  = '\\'; path[3]  = 'B';
        path[4]  = 'G'; path[5]  = '\\';
        path[6]  = '0';
        path[7]  = (char)('0' + slot_1_to_8);
        path[8]  = '.'; path[9]  = 'S';  path[10] = '5';
        path[11] = 'B'; path[12] = '\0';
        if (f_parse(path, &drv, &rel, &flag) == 0u &&
            f_open(drv, &fd, rel, FS_MODE_READ) == 0u) {
            opened = 1;
            break;
        }
    }
    if (!opened) return -10;

    if (s_api) s_api->dcache_clean_inv((uint32_t)(uintptr_t)s_io_buf, BG_IO_CHUNK_BYTES);
    uint32_t stat[2] = { 0u, 0u };
    if (f_read(fd, s_io_buf, 0u, BG_IO_CHUNK_BYTES, 0u, stat) != 0u || stat[1] < 16u) {
        f_close(fd, 0u);
        return -2;
    }
    if (s_api) s_api->dcache_clean_inv((uint32_t)(uintptr_t)s_io_buf, stat[1]);

    uint32_t magic = rd_u32le(s_io_buf + 0u);
    uint16_t w     = rd_u16le(s_io_buf + 4u);
    uint16_t h     = rd_u16le(s_io_buf + 6u);
    uint32_t fmt   = rd_u32le(s_io_buf + 8u);
    if (magic != S5_BG_FILE_MAGIC || fmt != S5_BG_FMT_RGB565 || w != BG_W || h != BG_H) {
        f_close(fd, 0u);
        return -3;
    }

    uint8_t *dst = (uint8_t *)(uintptr_t)S5_CAVE_MENUBG_POOL_ADDR;
    uint32_t first_px = stat[1] - 16u;
    if (first_px > BG_BYTES) first_px = BG_BYTES;
    for (uint32_t i = 0u; i < first_px; ++i)
        dst[i] = s_io_buf[16u + i];
    uint32_t copied = first_px;

    while (copied < BG_BYTES) {
        uint32_t rem = BG_BYTES - copied;
        uint32_t want = (rem > BG_IO_CHUNK_BYTES) ? BG_IO_CHUNK_BYTES : rem;
        if (s_api) s_api->dcache_clean_inv((uint32_t)(uintptr_t)s_io_buf, want);
        stat[0] = 0u; stat[1] = 0u;
        if (f_read(fd, s_io_buf, 0u, want, 0u, stat) != 0u || stat[1] == 0u)
            break;
        if (s_api) s_api->dcache_clean_inv((uint32_t)(uintptr_t)s_io_buf, stat[1]);
        uint32_t take = (stat[1] > rem) ? rem : stat[1];
        for (uint32_t i = 0u; i < take; ++i)
            dst[copied + i] = s_io_buf[i];
        copied += take;
    }
    f_close(fd, 0u);

    if (copied < BG_BYTES) return -5;

    if (s_api) s_api->dcache_clean(S5_CAVE_MENUBG_POOL_ADDR, BG_BYTES);
    s_bg_ready = 1u;
    return 0;
}

/* ============================================================================
 * Official Menu Detection & Post-DMP Smart Framebuffer Blending
 * ============================================================================ */

/* Inspect uncached DMP framebuffer (0xRRGGBBAA words, stride 1024):
 *   bit0: opaque dark probe at (880, 22)   [header right]
 *   bit1: opaque dark probe at (60, 355)   [left rail lower]
 *   bit2: official LUMIX blue header rule  [x=500, y=48..64]
 *   bit3: official LUMIX blue sidebar rule [x=108..126, y=100] */
static uint32_t menu_frame_mask(const volatile uint32_t *fb_nc) {
    uint32_t p1 = fb_nc[22u * DMP_FB_STRIDE + 880u];
    uint32_t p2 = fb_nc[355u * DMP_FB_STRIDE + 60u];
    uint32_t m = 0u;

    if ((p1 & 0xFFu) >= 0xF8u &&
        ((p1 >> 24) & 0xFFu) <= 32u &&
        ((p1 >> 16) & 0xFFu) <= 32u &&
        ((p1 >> 8) & 0xFFu) <= 32u)
        m |= 1u;
    if ((p2 & 0xFFu) >= 0xF8u &&
        ((p2 >> 24) & 0xFFu) <= 32u &&
        ((p2 >> 16) & 0xFFu) <= 32u &&
        ((p2 >> 8) & 0xFFu) <= 32u)
        m |= 2u;

    for (uint32_t y = 48u; y <= 64u; ++y) {
        uint32_t c = fb_nc[y * DMP_FB_STRIDE + 500u];
        uint32_t r = (c >> 24) & 0xFFu;
        uint32_t b = (c >> 8) & 0xFFu;
        if ((c & 0xFFu) >= 0xF0u && b >= 120u && r <= 48u) {
            m |= 4u;
            break;
        }
    }
    for (uint32_t x = 108u; x <= 126u; ++x) {
        uint32_t c = fb_nc[100u * DMP_FB_STRIDE + x];
        uint32_t r = (c >> 24) & 0xFFu;
        uint32_t b = (c >> 8) & 0xFFu;
        if ((c & 0xFFu) >= 0xF0u && b >= 120u && r <= 48u) {
            m |= 8u;
            break;
        }
    }
    return m;
}

static void blend_official_menu_fb(uint32_t fb_nc_addr, uint32_t fill_only) {
    volatile uint32_t *fb_nc = (volatile uint32_t *)(uintptr_t)fb_nc_addr;
    const uint16_t *bg = (const uint16_t *)(uintptr_t)S5_CAVE_MENUBG_POOL_ADDR;
    int32_t op_i = s_opacity_idx;
    if (op_i < 0) op_i = 0;
    if (op_i >= (int32_t)BG_OPACITY_COUNT) op_i = (int32_t)(BG_OPACITY_COUNT - 1u);
    uint32_t alpha = OPACITY_ALPHA[op_i];
    int32_t mode = s_blend_mode;

    for (uint32_t y = 0u; y < BG_H; ++y) {
        volatile uint32_t *drow = fb_nc + y * DMP_FB_STRIDE;
        const uint16_t *srow = bg + y * BG_W;
        for (uint32_t x = 0u; x < BG_W; ++x) {
            uint32_t dst = drow[x];
            uint32_t da = dst & 0xFFu;
            if (da < 0xF0u)
                continue; /* Never touch transparent LiveView pixels */

            uint32_t dr = (dst >> 24) & 0xFFu;
            uint32_t dg = (dst >> 16) & 0xFFu;
            uint32_t db = (dst >> 8) & 0xFFu;
            uint32_t mx = dr;
            if (dg > mx) mx = dg;
            if (db > mx) mx = db;

            uint32_t eff_a;
            if (fill_only) {
                if (mx > 8u)
                    continue; /* Partial redraw: only refill freshly cleared black bg */
                eff_a = alpha;
            } else if (mode == 0) {
                /* Smart text-protection: keep white text, blue icons, amber highlight crisp */
                if (mx >= 96u)
                    continue;
                eff_a = (mx > 28u) ? ((alpha * (96u - mx)) / 68u) : alpha;
            } else {
                eff_a = alpha;
            }

            uint32_t p = (uint32_t)srow[x];
            uint32_t sr = ((p >> 8) & 0xF8u) | (p >> 13);
            uint32_t sg = ((p >> 3) & 0xFCu) | ((p >> 9) & 0x03u);
            uint32_t sb = ((p << 3) & 0xF8u) | ((p >> 2) & 0x07u);
            uint32_t inv = 256u - eff_a;
            uint32_t or_ = (dr * inv + sr * eff_a) >> 8;
            uint32_t og_ = (dg * inv + sg * eff_a) >> 8;
            uint32_t ob_ = (db * inv + sb * eff_a) >> 8;
            drow[x] = (or_ << 24) | (og_ << 16) | (ob_ << 8) | 0xFFu;
        }
        if ((y & 63u) == 63u) {
            __asm__ volatile("dsb sy" ::: "memory");
            if (s_api && s_api->yield_ms) s_api->yield_ms(1u);
        }
    }
    __asm__ volatile("dsb sy" ::: "memory");
    s_blend_hits++;
}

static void handle_page_compose(uint32_t page, uint32_t a1, uint32_t a2, uint32_t a3,
                                page_compose_fn next_fn) {
    uint32_t fb_pa = 0u;
    int eligible = 0;

    if (s_bg_mode > 0 && s_bg_ready && page >= 0x06000000u && page < 0x40000000u &&
        (page & 3u) == 0u && !(s_api && s_api->ui_is_open && s_api->ui_is_open())) {
        uint32_t surf = *(const volatile uint32_t *)(uintptr_t)(page + 0x2Cu);
        if (surf >= 0x06000000u && surf < 0x40000000u && (surf & 3u) == 0u) {
            uint32_t p74 = *(const volatile uint32_t *)(uintptr_t)(page + 0x74u);
            uint32_t p7c = *(const volatile uint32_t *)(uintptr_t)(page + 0x7Cu);
            if (is_dark_page_marker(p74) || is_dark_page_marker(p7c)) {
                uint32_t idx = (uint32_t)*(const volatile uint16_t *)(uintptr_t)(surf + 0x0Eu);
                fb_pa = (idx != 0u)
                    ? *(const volatile uint32_t *)(uintptr_t)(surf + 0x10u)
                    : *(const volatile uint32_t *)(uintptr_t)(surf + 0x14u);
                uint32_t fb_low = fb_pa & 0x3FFFFFFFu;
                if (fb_low == DMP_FB0_PA || fb_low == DMP_FB1_PA)
                    eligible = 1;
            }
        }
    }

    if (next_fn)
        next_fn(page, a1, a2, a3);

    if (!eligible)
        return;

    vg_finish_fn f_finish = (vg_finish_fn)(uintptr_t)(VA_VG_FINISH | 1u);
    f_finish();

    uint32_t fb_nc = 0x80000000u | (fb_pa & 0x3FFFFFFFu);
    uint32_t mask = menu_frame_mask((const volatile uint32_t *)(uintptr_t)fb_nc);
    if (s_scope_mode == 0) {
        if ((mask & 0x0Cu) != 0x0Cu)
            return; /* Not official LUMIX main menu chrome */
    } else {
        if ((mask & 0x03u) == 0u && (mask & 0x0Cu) != 0x0Cu)
            return;
    }

    uint32_t fill_only = ((mask & 3u) == 3u) ? 0u : 1u;
    blend_official_menu_fb(fb_nc, fill_only);
}

static void hook_page_compose_0(uint32_t page, uint32_t a1, uint32_t a2, uint32_t a3) {
    handle_page_compose(page, a1, a2, a3, s_next_comp0);
}

static void hook_page_compose_1(uint32_t page, uint32_t a1, uint32_t a2, uint32_t a3) {
    handle_page_compose(page, a1, a2, a3, s_next_comp1);
}

static void ensure_pb1_hooks(void) {
    if (!s_api) return;
    if (s_hk_comp0 == S5_HOOK_INVALID_ID) {
        (void)s_api->hook_bl(VA_PB1_PAGE_COMPOSE_0,
                             (void *)hook_page_compose_0, &s_hk_comp0, (void **)&s_next_comp0);
    }
    if (s_hk_comp1 == S5_HOOK_INVALID_ID) {
        (void)s_api->hook_bl(VA_PB1_PAGE_COMPOSE_1,
                             (void *)hook_page_compose_1, &s_hk_comp1, (void **)&s_next_comp1);
    }
}

static int bg_apply_current(void) {
    if (s_bg_mode <= 0) {
        s_bg_ready = 0u;
        return 0;
    }
    ensure_pb1_hooks();
    if (s_bg_mode == 1) {
        bg_render_builtin();
        return 0;
    }
    int rc = bg_load_sd_slot((uint32_t)(s_bg_mode - 1));
    if (rc != 0) s_bg_ready = 0u;
    return rc;
}

static void menubg_on_deinit(void) {
    s_bg_mode  = 0;
    s_bg_ready = 0u;
    if (s_api) {
        if (s_hk_comp0 != S5_HOOK_INVALID_ID) {
            (void)s_api->hook_remove(s_hk_comp0);
            s_hk_comp0 = S5_HOOK_INVALID_ID;
        }
        if (s_hk_comp1 != S5_HOOK_INVALID_ID) {
            (void)s_api->hook_remove(s_hk_comp1);
            s_hk_comp1 = S5_HOOK_INVALID_ID;
        }
    }
}

/* ============================================================================
 * Luminol Declarative UI Callbacks (Controls Official Menu Wallpaper!)
 * ============================================================================ */

static int32_t bg_get_i32(void *ctx) {
    return *(int32_t *)ctx;
}

static void bg_set_mode(void *ctx, int32_t v) {
    if (v < 0) v = 0;
    if (v >= (int32_t)BG_MODE_COUNT) v = (int32_t)(BG_MODE_COUNT - 1u);
    *(int32_t *)ctx = v;
    int rc = bg_apply_current();
    if (s_api && s_api->ui_is_open && s_api->ui_is_open()) {
        s_api->ui_invalidate();
        if (rc == 0 && v > 0) s_api->ui_toast("退出回到官方菜单即生效", 1500u);
        else if (rc == -10)   s_api->ui_toast("未找到 A:\\BG\\0X.S5B", 1500u);
        else if (rc != 0)     s_api->ui_toast("壁纸格式无效(需960x640 RGB565)", 1500u);
    }
}

static void bg_set_opacity(void *ctx, int32_t v) {
    if (v < 0) v = 0;
    if (v >= (int32_t)BG_OPACITY_COUNT) v = (int32_t)(BG_OPACITY_COUNT - 1u);
    *(int32_t *)ctx = v;
    if (s_api) s_api->ui_invalidate();
}

static void bg_set_blend(void *ctx, int32_t v) {
    if (v < 0) v = 0;
    if (v >= (int32_t)BG_BLEND_COUNT) v = (int32_t)(BG_BLEND_COUNT - 1u);
    *(int32_t *)ctx = v;
    if (s_api) s_api->ui_invalidate();
}

static void bg_set_scope(void *ctx, int32_t v) {
    if (v < 0) v = 0;
    if (v >= (int32_t)BG_SCOPE_COUNT) v = (int32_t)(BG_SCOPE_COUNT - 1u);
    *(int32_t *)ctx = v;
    if (s_api) s_api->ui_invalidate();
}

static void bg_act_reload(void *ctx) {
    (void)ctx;
    int rc = bg_apply_current();
    if (s_api) {
        s_api->ui_invalidate();
        if (rc == 0) s_api->ui_toast(s_bg_ready ? "官方菜单壁纸已重载" : "已恢复原厂纯黑菜单", 1500u);
        else if (rc == -10) s_api->ui_toast("未找到对应壁纸文件", 1500u);
        else s_api->ui_toast("壁纸加载失败", 1500u);
    }
}

static void bg_fmt_status(void *ctx, char *buf, uint32_t cap) {
    (void)ctx;
    uint32_t pos = 0u;
    if (cap < 8u) return;
    buf[0] = '\0';
    if (!s_bg_ready) {
        str_append(buf, &pos, cap, "未启用 (0KB)");
        return;
    }
    str_append(buf, &pos, cap, "960x640 (1.17M) #");
    str_append_u32(buf, &pos, cap, s_blend_hits);
}

__attribute__((section(".text.s5_plugin_init")))
int s5_plugin_init(const S5CoreApi *api) {
    if (!api || api->abi_major != S5_PLUGIN_ABI_MAJOR)
        return -1;
    s_api = api;

    if (api->struct_size >= (uint32_t)(offsetof(S5CoreApi, register_deinit) + sizeof(api->register_deinit)) &&
        api->register_deinit) {
        (void)api->register_deinit(menubg_on_deinit);
    }

    ensure_pb1_hooks();

    S5UiHandle l1 = api->ui_add_l1_tab("菜单美化", FOURCC_MNBG);
    if (l1 < 0) return -10;

    static const S5UiItemSpec items[6] = {
        {
            .plugin_fourcc = FOURCC_MNBG, .item_id = 1u, .kind = S5_UI_ENUM,
            .flags = S5_UI_FLAG_PERSIST | S5_UI_FLAG_HIGHLIGHT_ON,
            .label = "官方菜单壁纸",
            .enum_labels = BG_MODE_LABELS, .enum_count = BG_MODE_COUNT,
            .ctx = &s_bg_mode, .get_val = bg_get_i32, .set_val = bg_set_mode,
        },
        {
            .plugin_fourcc = FOURCC_MNBG, .item_id = 2u, .kind = S5_UI_ENUM,
            .flags = S5_UI_FLAG_PERSIST | S5_UI_FLAG_HIGHLIGHT_ON,
            .label = "壁纸不透明度",
            .enum_labels = BG_OPACITY_LABELS, .enum_count = BG_OPACITY_COUNT,
            .ctx = &s_opacity_idx, .get_val = bg_get_i32, .set_val = bg_set_opacity,
        },
        {
            .plugin_fourcc = FOURCC_MNBG, .item_id = 3u, .kind = S5_UI_ENUM,
            .flags = S5_UI_FLAG_PERSIST,
            .label = "混合模式",
            .enum_labels = BG_BLEND_LABELS, .enum_count = BG_BLEND_COUNT,
            .ctx = &s_blend_mode, .get_val = bg_get_i32, .set_val = bg_set_blend,
        },
        {
            .plugin_fourcc = FOURCC_MNBG, .item_id = 4u, .kind = S5_UI_ENUM,
            .flags = S5_UI_FLAG_PERSIST,
            .label = "生效范围",
            .enum_labels = BG_SCOPE_LABELS, .enum_count = BG_SCOPE_COUNT,
            .ctx = &s_scope_mode, .get_val = bg_get_i32, .set_val = bg_set_scope,
        },
        {
            .plugin_fourcc = FOURCC_MNBG, .item_id = 5u, .kind = S5_UI_INFO,
            .flags = S5_UI_FLAG_HIGHLIGHT_ON | S5_UI_FLAG_LIVE,
            .refresh_ms = 500u,
            .label = "1.42M空洞占用",
            .format_val = bg_fmt_status,
        },
        {
            .plugin_fourcc = FOURCC_MNBG, .item_id = 6u, .kind = S5_UI_ACTION,
            .label = "重新加载当前壁纸",
            .on_action = bg_act_reload,
        },
    };
    for (uint32_t i = 0u; i < 6u; ++i) {
        if (api->ui_register_item(l1, &items[i]) < 0)
            return -11;
    }

    api->trace_push('B');
    api->log_str("[menu_bg] official menu wallpaper ready (1.42 MiB PB3 cave @ 0x07D7C000)\n");
    return 0;
}
