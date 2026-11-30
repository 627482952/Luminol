/* Custom Luminol Menu Background Plugin: menu_bg.s5p (strict FAT32 8.3, Zero-FPU)
 *
 * Uses the real-HW verified 07_postboot3 tail cave (S5_CAVE_MENUBG_POOL_ADDR = 0x07D7C000,
 * 1.42 MiB = 1,486,848 B, 128B aligned) for zero-copy OpenVG VG_sRGBA_8888_PRE wallpapers
 * up to 720x480 (1.32 MiB) — 0 B pixel storage in Core or Plugin Arena!
 *
 * Strict FAT32 8.3 SD wallpaper paths:
 *   A:\BG\01.S5B .. A:\BG\08.S5B  (fallback B:\BG\01.S5B .. B:\BG\08.S5B)
 *   Generated from any JPG/PNG via: python3 tools/make_bg.py photo.jpg 01.S5B
 */
#include <stddef.h>
#include "s5_plugin_abi.h"

#define FOURCC_MNBG            0x47424E4Du /* "MNBG" */
#define S5_BG_FILE_MAGIC       0x47423553u /* "S5BG" */
#define S5_BG_FMT_RGBA8888_PRE 1u

#define VA_FS_PARSE_PATH       0x06426DA6u
#define VA_FS_OPEN             0x067DC0D4u
#define VA_FS_READ             0x06432F00u
#define VA_FS_CLOSE            0x067DA160u
#define FS_MODE_READ           0x0001u

#define BG_IO_CHUNK_BYTES      4096u
#define BG_MODE_COUNT          10u /* 0=Off, 1=Built-in Studio, 2..9 = 01.S5B..08.S5B */
#define BG_DIM_COUNT           4u

typedef struct {
    uint32_t magic;
    uint16_t width;
    uint16_t height;
    uint32_t format;
    uint32_t reserved;
} S5BgFileHdr;

typedef uint32_t (*fs_parse_fn)(const char *path, uint32_t *out_drv, const char **out_rel, uint16_t *out_flag);
typedef uint32_t (*fs_open_fn)(uint32_t drv, uint32_t *out_fd, const char *rel, uint32_t mode);
typedef uint32_t (*fs_read_fn)(uint32_t fd, void *buf, uint32_t flags, uint32_t len, uint32_t z, uint32_t *out_stat);
typedef uint32_t (*fs_close_fn)(uint32_t fd, uint32_t flags);

static const S5CoreApi *s_api = 0;
static uint8_t          s_io_buf[BG_IO_CHUNK_BYTES] __attribute__((aligned(32)));

static int32_t          s_bg_mode   = 0; /* 0=Off, 1=Built-in, 2..9=SD 01..08 */
static int32_t          s_dim_level = 2; /* 0=0%, 1=35%, 2=55%, 3=72% */
static int32_t          s_active_w  = 0;
static int32_t          s_active_h  = 0;
static uint8_t          s_active_ok = 0u;

static const uint8_t DIM_ALPHA[BG_DIM_COUNT] = { 0u, 90u, 140u, 184u };

static const char *const BG_MODE_LABELS[BG_MODE_COUNT] = {
    "关闭(纯黑)", "内置暗纹",
    "壁纸 01", "壁纸 02", "壁纸 03", "壁纸 04",
    "壁纸 05", "壁纸 06", "壁纸 07", "壁纸 08",
};

static const char *const BG_DIM_LABELS[BG_DIM_COUNT] = {
    "原图(0%)", "轻度(35%)", "标准(55%)", "深暗(72%)",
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

static int api_has_wallpaper(void) {
    return s_api &&
           s_api->struct_size >= (uint32_t)(offsetof(S5CoreApi, ui_set_wallpaper) + sizeof(s_api->ui_set_wallpaper)) &&
           s_api->ui_set_wallpaper != 0;
}

static uint8_t current_scrim(void) {
    int32_t d = s_dim_level;
    if (d < 0) d = 0;
    if (d >= (int32_t)BG_DIM_COUNT) d = (int32_t)(BG_DIM_COUNT - 1u);
    return DIM_ALPHA[d];
}

static void bg_clear_hw(void) {
    s_active_w  = 0;
    s_active_h  = 0;
    s_active_ok = 0u;
    if (api_has_wallpaper())
        (void)s_api->ui_set_wallpaper(0, 0, 0, 0u);
}

/* Generate crisp procedural dark Panasonic amber/slate studio backdrop (480x320 = 600 KiB)
 * directly inside S5_CAVE_MENUBG_POOL_ADDR (0x07D7C000) — zero SD file needed! */
static void bg_render_builtin(void) {
    const uint32_t W = 480u, H = 320u;
    uint8_t *dst = (uint8_t *)(uintptr_t)S5_CAVE_MENUBG_POOL_ADDR;
    uint32_t idx = 0u;
    for (uint32_t y = 0u; y < H; ++y) {
        /* Bottom-up OpenVG pixel order: warm amber glow near top-right, deep slate bottom-left */
        uint32_t gy = (y * 255u) / (H - 1u);
        for (uint32_t x = 0u; x < W; ++x) {
            uint32_t gx = (x * 255u) / (W - 1u);
            uint32_t diag = (gx + gy) >> 1;
            uint32_t stripe = (((x + y) & 15u) == 0u) ? 6u : 0u;
            uint32_t r = 10u + (diag * 46u) / 255u + stripe;
            uint32_t g = 14u + (diag * 34u) / 255u + stripe;
            uint32_t b = 22u + ((255u - gy) * 32u) / 255u + stripe;
            /* OpenVG DMP fmt 0xC2 (VG_sABGR_8888_PRE) in little-endian memory: [R, G, B, A] */
            dst[idx + 0u] = (uint8_t)(r > 255u ? 255u : r);
            dst[idx + 1u] = (uint8_t)(g > 255u ? 255u : g);
            dst[idx + 2u] = (uint8_t)(b > 255u ? 255u : b);
            dst[idx + 3u] = 0xFFu;
            idx += 4u;
        }
    }
    if (s_api) s_api->dcache_clean(S5_CAVE_MENUBG_POOL_ADDR, W * H * 4u);
    s_active_w  = (int32_t)W;
    s_active_h  = (int32_t)H;
    s_active_ok = 1u;
    if (api_has_wallpaper())
        (void)s_api->ui_set_wallpaper(dst, s_active_w, s_active_h, current_scrim());
}

/* Stream A:\BG\0X.S5B (fallback B:\BG\0X.S5B) straight into 0x07D7C000 cave pool */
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

    /* Read 16B header + first chunk */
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
    if (magic != S5_BG_FILE_MAGIC || fmt != S5_BG_FMT_RGBA8888_PRE ||
        w < 32u || w > 960u || h < 32u || h > 640u ||
        (w & 15u) != 0u || (h & 7u) != 0u) {
        f_close(fd, 0u);
        return -3;
    }

    uint32_t px_bytes = (uint32_t)w * (uint32_t)h * 4u;
    if (px_bytes > S5_CAVE_MENUBG_POOL_SIZE) {
        f_close(fd, 0u);
        return -4; /* Exceeds 1.42 MiB cave pool */
    }

    uint8_t *dst = (uint8_t *)(uintptr_t)S5_CAVE_MENUBG_POOL_ADDR;
    uint32_t copied = 0u;
    uint32_t first_px = stat[1] - 16u;
    if (first_px > px_bytes) first_px = px_bytes;
    for (uint32_t i = 0u; i < first_px; ++i)
        dst[i] = s_io_buf[16u + i];
    copied = first_px;

    while (copied < px_bytes) {
        uint32_t rem = px_bytes - copied;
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

    if (copied < px_bytes) return -5;

    if (s_api) s_api->dcache_clean(S5_CAVE_MENUBG_POOL_ADDR, px_bytes);
    s_active_w  = (int32_t)w;
    s_active_h  = (int32_t)h;
    s_active_ok = 1u;
    if (api_has_wallpaper())
        (void)s_api->ui_set_wallpaper(dst, s_active_w, s_active_h, current_scrim());
    return 0;
}

static int bg_apply_current(void) {
    if (s_bg_mode <= 0) {
        bg_clear_hw();
        return 0;
    }
    if (s_bg_mode == 1) {
        bg_render_builtin();
        return 0;
    }
    int rc = bg_load_sd_slot((uint32_t)(s_bg_mode - 1));
    if (rc != 0) bg_clear_hw();
    return rc;
}

static void menubg_on_deinit(void) {
    bg_clear_hw();
}

static int32_t bg_get_i32(void *ctx) {
    return *(int32_t *)ctx;
}

static void bg_set_mode(void *ctx, int32_t v) {
    if (v < 0) v = 0;
    if (v >= (int32_t)BG_MODE_COUNT) v = (int32_t)(BG_MODE_COUNT - 1u);
    *(int32_t *)ctx = v;
    int rc = bg_apply_current();
    if (s_api) {
        s_api->ui_invalidate();
        if (rc == -10) s_api->ui_toast("未找到 A:\\BG\\0X.S5B", 1500u);
        else if (rc == -4) s_api->ui_toast("壁纸超1.42M空洞上限", 1500u);
        else if (rc != 0) s_api->ui_toast("壁纸格式无效(需S5BG)", 1500u);
    }
}

static void bg_set_dim(void *ctx, int32_t v) {
    if (v < 0) v = 0;
    if (v >= (int32_t)BG_DIM_COUNT) v = (int32_t)(BG_DIM_COUNT - 1u);
    *(int32_t *)ctx = v;
    if (s_active_ok && api_has_wallpaper()) {
        (void)s_api->ui_set_wallpaper((const void *)(uintptr_t)S5_CAVE_MENUBG_POOL_ADDR,
                                      s_active_w, s_active_h, current_scrim());
    }
    if (s_api) s_api->ui_invalidate();
}

static void bg_act_reload(void *ctx) {
    (void)ctx;
    int rc = bg_apply_current();
    if (s_api) {
        s_api->ui_invalidate();
        if (rc == 0) s_api->ui_toast(s_active_ok ? "壁纸已重新加载" : "已恢复纯黑背景", 1400u);
        else if (rc == -10) s_api->ui_toast("未找到对应壁纸文件", 1500u);
        else s_api->ui_toast("壁纸加载失败", 1500u);
    }
}

static void bg_fmt_status(void *ctx, char *buf, uint32_t cap) {
    (void)ctx;
    uint32_t pos = 0u;
    if (cap < 8u) return;
    buf[0] = '\0';
    if (!s_active_ok || s_active_w <= 0 || s_active_h <= 0) {
        str_append(buf, &pos, cap, "纯黑 (0KB)");
        return;
    }
    uint32_t kb = ((uint32_t)s_active_w * (uint32_t)s_active_h * 4u + 1023u) / 1024u;
    str_append_u32(buf, &pos, cap, (uint32_t)s_active_w);
    str_append(buf, &pos, cap, "x");
    str_append_u32(buf, &pos, cap, (uint32_t)s_active_h);
    str_append(buf, &pos, cap, " (");
    str_append_u32(buf, &pos, cap, kb);
    str_append(buf, &pos, cap, "KB)");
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

    S5UiHandle l1 = api->ui_add_l1_tab("菜单背景", FOURCC_MNBG);
    if (l1 < 0) return -10;

    static const S5UiItemSpec items[4] = {
        {
            .plugin_fourcc = FOURCC_MNBG, .item_id = 1u, .kind = S5_UI_ENUM,
            .flags = S5_UI_FLAG_PERSIST | S5_UI_FLAG_HIGHLIGHT_ON,
            .label = "背景壁纸来源",
            .enum_labels = BG_MODE_LABELS, .enum_count = BG_MODE_COUNT,
            .ctx = &s_bg_mode, .get_val = bg_get_i32, .set_val = bg_set_mode,
        },
        {
            .plugin_fourcc = FOURCC_MNBG, .item_id = 2u, .kind = S5_UI_ENUM,
            .flags = S5_UI_FLAG_PERSIST | S5_UI_FLAG_HIGHLIGHT_ON,
            .label = "背景遮罩暗度",
            .enum_labels = BG_DIM_LABELS, .enum_count = BG_DIM_COUNT,
            .ctx = &s_dim_level, .get_val = bg_get_i32, .set_val = bg_set_dim,
        },
        {
            .plugin_fourcc = FOURCC_MNBG, .item_id = 3u, .kind = S5_UI_INFO,
            .flags = S5_UI_FLAG_HIGHLIGHT_ON,
            .label = "1.42M空洞占用",
            .format_val = bg_fmt_status,
        },
        {
            .plugin_fourcc = FOURCC_MNBG, .item_id = 4u, .kind = S5_UI_ACTION,
            .label = "重新加载当前壁纸",
            .on_action = bg_act_reload,
        },
    };
    for (uint32_t i = 0u; i < 4u; ++i) {
        if (api->ui_register_item(l1, &items[i]) < 0)
            return -11;
    }

    api->trace_push('B');
    api->log_str("[menu_bg] ready (1.42 MiB PB3 cave @ 0x07D7C000)\n");
    return 0;
}
