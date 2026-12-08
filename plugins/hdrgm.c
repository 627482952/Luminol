/* Lumix DC-S5 (MC801 V2.90) HDR Gain Map Plugin (WIP): hdrgm.s5p (FAT32 8.3)
 *
 * Generates iPhone (iOS 18+ ISO/TS 21496-1) & Android (Ultra HDR hdrgm)
 * compatible Gain Map HDR JPEG photos directly from Panasonic V-Log / HLG
 * shooting profiles:
 *   1. Hooks Core Photo Pipeline (`api->photo_register`) for NV16/NV12 stills.
 *   2. In a single 3-core SMP pass (Zero-FPU fixed-point LUTs), tone-maps the
 *      high-dynamic-range V-Log / HLG main frame to natural SDR while down-
 *      sampling a 1/4-resolution (e.g. 1500x1000) luminance Gain Map.
 *   3. Encodes the grayscale Gain Map to a Baseline JPEG carrying both
 *      ISO/TS 21496-1 APP2 and Ultra HDR `hdrgm` APP1 XMP metadata.
 *   4. Non-destructively injects the Gain Map into the latest DCIM `.JPG` as
 *      `HDRGM.JPG` (preserving native EXIF 160x120 thumb and MPF 1920x1280
 *      camera playback preview by rewriting MPF offsets accurately).
 *
 * Status: WIP — Route A (post-write non-destructive injection).
 * Zero-FPU, Zero-libc, strict FAT32 8.3, <=1 KiB stack, heap-backed buffers.
 */
#include <stddef.h>
#include "s5_plugin_abi.h"
#include "common/s5_photo_cdu.h"
#include "common/s5_smp_pool.h"
#include "hdrgm_inc/hdrgm_math.h"
#include "hdrgm_inc/hdrgm_iso21496.h"
#include "hdrgm_inc/hdrgm_jpeg.h"

#define FOURCC_HDRGM            0x4D474448u /* "HDGM" */

/* Max 1/4-res gain map: 6000x4000 -> 1500x1000 (stride aligned to 16 = 1504) */
#define HDRGM_MAX_GM_W          1504u
#define HDRGM_MAX_GM_H          1008u
#define HDRGM_GM_GRAY_BYTES     (HDRGM_MAX_GM_W * HDRGM_MAX_GM_H) /* ~1.45 MiB */
#define HDRGM_GM_JPEG_CAP       (256u * 1024u)                    /* 256 KiB */
#define HDRGM_IO_CHUNK_BYTES    (64u * 1024u)                     /* 64 KiB streaming chunk */
#define HDRGM_HDR_SCAN_BYTES    (64u * 1024u)                     /* 64 KiB header scan buf */
#define HDRGM_AUX_META_BYTES    (4u * 1024u)                      /* XMP + MPF + ISO scratch */

/* Single contiguous heap slab allocated lazily when plugin is enabled (~1.89 MiB) */
typedef struct {
    HdrGmJpegEncCtx enc;
    uint8_t         gm_gray[HDRGM_GM_GRAY_BYTES];
    uint8_t         gm_jpeg[HDRGM_GM_JPEG_CAP];
    uint8_t         hdr_buf[HDRGM_HDR_SCAN_BYTES];
    uint8_t         io_buf[HDRGM_IO_CHUNK_BYTES];
    uint8_t         mpf_buf[256];
    uint8_t         xmp_buf[1024];
    uint8_t         iso_buf[64];
} HdrGmHeapSlab;

/* Input style filter enum */
enum {
    HDRGM_FILTER_AUTO = 0, /* V-Log (0x0A/0x0B) + HLG (0x0C, 0x11..0x1B) */
    HDRGM_FILTER_VLOG = 1, /* V-Log only */
    HDRGM_FILTER_HLG  = 2, /* HLG only */
};

/* Peak headroom presets (index -> max_stops_q2) */
static const uint8_t k_headroom_q2[3] = { 8u, 12u, 16u }; /* +2.0, +3.0, +4.0 EV */
static const char *const k_headroom_lbl[3] = { "+2.0 EV", "+3.0 EV", "+4.0 EV" };
static const char *const k_filter_lbl[3]   = { "自动(V-Log/HLG)", "仅 V-Log", "仅 HLG" };

/* ---- Compact static state (~9.5 KiB .bss including SMP worker stacks) ---- */
static const S5CoreApi *s_api         = 0;
static S5PhotoHandle    s_photo_h     = S5_PHOTO_INVALID_HANDLE;
static HdrGmHeapSlab   *s_slab        = 0;
static HdrGmLut         s_lut;

static S5SmpPool        s_smp __attribute__((aligned(64)));
static uint32_t         s_w_stk[2][1024] __attribute__((aligned(64)));

/* User settings (persisted in A:\S5_UD_A/B.BIN) */
static int32_t          s_enabled      = 0;
static int32_t          s_headroom_idx = 1; /* default +3.0 EV */
static int32_t          s_filter_mode  = HDRGM_FILTER_AUTO;

/* Runtime telemetry & latest encoded Gain Map metadata */
static volatile uint8_t s_deinit_flag  = 0u;
static uint8_t          s_gm_ready     = 0u;
static uint32_t         s_gm_w         = 0u;
static uint32_t         s_gm_h         = 0u;
static uint32_t         s_gm_jpeg_len  = 0u;
static uint32_t         s_shots_done   = 0u;
static uint32_t         s_inject_done  = 0u;

/* Scratch paths kept in .bss to keep stack frames tiny */
static char             s_best_dir[64];
static char             s_best_jpg[64];
static char             s_path_dir[96];
static char             s_path_src[128];
static char             s_path_dst[128];
static char             s_toast_txt[64];

/* ---- Minimal Zero-libc string helpers ---- */
static void str_cpy(char *dst, uint32_t cap, const char *src) {
    uint32_t i = 0u;
    if (cap == 0u) return;
    while (src[i] && i + 1u < cap) {
        dst[i] = src[i];
        i++;
    }
    dst[i] = '\0';
}

static void str_app(char *dst, uint32_t *pos, uint32_t cap, const char *s) {
    while (*s && *pos + 1u < cap) dst[(*pos)++] = *s++;
    if (*pos < cap) dst[*pos] = '\0';
}

static void str_app_u32(char *dst, uint32_t *pos, uint32_t cap, uint32_t v) {
    char tmp[12];
    uint32_t n = 0u;
    if (v == 0u) {
        if (*pos + 1u < cap) dst[(*pos)++] = '0';
        if (*pos < cap) dst[*pos] = '\0';
        return;
    }
    while (v > 0u && n < 12u) {
        tmp[n++] = (char)('0' + (v % 10u));
        v /= 10u;
    }
    while (n > 0u && *pos + 1u < cap)
        dst[(*pos)++] = tmp[--n];
    if (*pos < cap) dst[*pos] = '\0';
}

static int str_cmp_ascii(const char *a, const char *b) {
    while (*a && *b && *a == *b) { a++; b++; }
    return (int)(uint8_t)(*a) - (int)(uint8_t)(*b);
}

static char to_upper_ascii(char c) {
    return (c >= 'a' && c <= 'z') ? (char)(c - 32) : c;
}

static int has_jpg_ext(const char *name) {
    uint32_t n = 0u;
    while (name[n]) n++;
    if (n < 5u) return 0;
    return name[n - 4u] == '.' &&
           to_upper_ascii(name[n - 3u]) == 'J' &&
           to_upper_ascii(name[n - 2u]) == 'P' &&
           to_upper_ascii(name[n - 1u]) == 'G';
}

static int is_hdrgm_output_name(const char *name) {
    static const char k_out[] = "HDRGM.JPG";
    for (uint32_t i = 0u; i < 10u; ++i) {
        if (to_upper_ascii(name[i]) != k_out[i]) return 0;
    }
    return 1;
}

/* ---- Heap lifecycle (lazy alloc on enable, immediate free on disable/deinit) ---- */
static int hdrgm_ensure_slab(void) {
    if (s_slab) return 1;
    if (!s_api ||
        s_api->struct_size < (uint32_t)(offsetof(S5CoreApi, heap_alloc) + sizeof(s_api->heap_alloc)) ||
        !s_api->heap_alloc) {
        return 0;
    }
    s_slab = (HdrGmHeapSlab *)s_api->heap_alloc((uint32_t)sizeof(HdrGmHeapSlab), 64u);
    if (!s_slab) return 0;
    s_slab->enc.tables_ready = 0u;
    return 1;
}

static void hdrgm_free_slab(void) {
    s_gm_ready    = 0u;
    s_gm_jpeg_len = 0u;
    if (s_slab && s_api &&
        s_api->struct_size >= (uint32_t)(offsetof(S5CoreApi, heap_free) + sizeof(s_api->heap_free)) &&
        s_api->heap_free) {
        s_api->heap_free(s_slab);
    }
    s_slab = 0;
}

/* ---- Photo style matching ---- */
static int hdrgm_match_photo_style(uint8_t ps, uint8_t *out_cs) {
    int is_vlog = (ps == 0x0Au || ps == 0x0Bu);
    int is_hlg  = (ps == 0x0Cu || (ps >= 0x11u && ps <= 0x1Bu));
    if (s_filter_mode == HDRGM_FILTER_VLOG) is_hlg  = 0;
    if (s_filter_mode == HDRGM_FILTER_HLG)  is_vlog = 0;
    if (is_vlog) { *out_cs = HDRGM_CS_VLOG; return 1; }
    if (is_hlg)  { *out_cs = HDRGM_CS_HLG;  return 1; }
    return 0;
}

/* ---- SMP Slice Worker: Tone-map SDR Y/C + 4x4 Downsample Gain Map ---- */
typedef struct {
    const S5PhotoPass  *pass;
    const S5PhotoSlice *sl;
    uint32_t            gm_w;
    uint32_t            gm_h;
    uint8_t            *gm_gray;
} HdrGmSmpJob;

static void hdrgm_smp_slice_worker(void *user_ctx, uint32_t r0, uint32_t r1, uint32_t worker_idx) {
    (void)worker_idx;
    const HdrGmSmpJob  *job = (const HdrGmSmpJob *)user_ctx;
    const S5PhotoPass  *p   = job->pass;
    const S5PhotoSlice *sl  = job->sl;
    const uint8_t  *lut_y   = s_lut.y_sdr;
    const uint8_t  *lut_gm  = s_lut.gm_u8;
    const uint16_t *lut_cs  = s_lut.c_scale;
    uint32_t w              = p->w;
    uint32_t w2             = w & ~1u;
    uint32_t span           = p->row_span;
    int y_cached            = (int)p->y_cached;
    int c_cached            = (int)p->c_cached;
    int is_nv16             = (int)p->is_nv16;

    for (uint32_t row = r0; row < r1; ++row) {
        uint32_t phys_row = sl->phys_row0 + row * sl->phys_step;
        uint32_t y_va     = sl->y_va + row * sl->ys;
        uint32_t c_row    = is_nv16 ? row : (row >> 1);
        uint32_t c_va     = sl->c_va + c_row * sl->cs;
        int do_c          = is_nv16 || ((row & 1u) == 0u);

        s5_cdu_row_inv(s_api, y_va, c_va, span, y_cached, do_c ? c_cached : 0);

        uint8_t *yp = (uint8_t *)(uintptr_t)y_va;
        int8_t  *cp = (int8_t  *)(uintptr_t)c_va;

        /* Sample every 4th physical row into the 1/4-res Gain Map buffer */
        uint8_t *gm_row = 0;
        if (job->gm_gray && ((phys_row & 3u) == 0u)) {
            uint32_t gy = phys_row >> 2;
            if (gy < job->gm_h) {
                gm_row = job->gm_gray + gy * HDRGM_MAX_GM_W;
            }
        }

        if (gm_row) {
            uint32_t x = 0u;
            uint32_t gx = 0u;
            for (; x + 3u < w2; x += 4u, gx++) {
                uint8_t y0 = yp[x + 0u];
                uint8_t y1 = yp[x + 1u];
                uint8_t y2 = yp[x + 2u];
                uint8_t y3 = yp[x + 3u];

                /* 4-pixel horizontal average for smooth gain map */
                uint32_t gsum = (uint32_t)lut_gm[y0] + (uint32_t)lut_gm[y1] +
                                (uint32_t)lut_gm[y2] + (uint32_t)lut_gm[y3];
                if (gx < job->gm_w) gm_row[gx] = (uint8_t)((gsum + 2u) >> 2);

                yp[x + 0u] = lut_y[y0];
                yp[x + 1u] = lut_y[y1];
                yp[x + 2u] = lut_y[y2];
                yp[x + 3u] = lut_y[y3];

                if (do_c) {
                    int32_t s01 = (int32_t)lut_cs[y0];
                    int32_t s23 = (int32_t)lut_cs[y2];
                    int32_t cb0 = ((int32_t)cp[x + 0u] * s01) >> 8;
                    int32_t cr0 = ((int32_t)cp[x + 1u] * s01) >> 8;
                    int32_t cb1 = ((int32_t)cp[x + 2u] * s23) >> 8;
                    int32_t cr1 = ((int32_t)cp[x + 3u] * s23) >> 8;
                    if (cb0 >  127) cb0 =  127; else if (cb0 < -128) cb0 = -128;
                    if (cr0 >  127) cr0 =  127; else if (cr0 < -128) cr0 = -128;
                    if (cb1 >  127) cb1 =  127; else if (cb1 < -128) cb1 = -128;
                    if (cr1 >  127) cr1 =  127; else if (cr1 < -128) cr1 = -128;
                    cp[x + 0u] = (int8_t)cb0;
                    cp[x + 1u] = (int8_t)cr0;
                    cp[x + 2u] = (int8_t)cb1;
                    cp[x + 3u] = (int8_t)cr1;
                }
            }
            for (; x < w; ++x) yp[x] = lut_y[yp[x]];
        } else {
            uint32_t x = 0u;
            for (; x + 1u < w2; x += 2u) {
                uint8_t y0 = yp[x + 0u];
                uint8_t y1 = yp[x + 1u];
                yp[x + 0u] = lut_y[y0];
                yp[x + 1u] = lut_y[y1];
                if (do_c) {
                    int32_t sc = (int32_t)lut_cs[y0];
                    int32_t cb = ((int32_t)cp[x + 0u] * sc) >> 8;
                    int32_t cr = ((int32_t)cp[x + 1u] * sc) >> 8;
                    if (cb >  127) cb =  127; else if (cb < -128) cb = -128;
                    if (cr >  127) cr =  127; else if (cr < -128) cr = -128;
                    cp[x + 0u] = (int8_t)cb;
                    cp[x + 1u] = (int8_t)cr;
                }
            }
            if (x < w) yp[x] = lut_y[yp[x]];
        }

        s5_cdu_row_clean(s_api, y_va, c_va, span, y_cached, do_c ? c_cached : 0);
    }
}

/* ---- Core Photo Pipeline Callback ---- */
static void hdrgm_on_photo_pass(void *ctx, S5PhotoPass *pass) {
    (void)ctx;
    if (!s_enabled || s_deinit_flag || !pass || !s_slab) return;

    uint8_t cs = HDRGM_CS_VLOG;
    if (!hdrgm_match_photo_style(pass->photo_style, &cs)) {
        if (pass->set_exif) pass->set_exif(pass, 0);
        return;
    }

    uint8_t stops_q2 = k_headroom_q2[(uint32_t)s_headroom_idx % 3u];
    if (s_lut.input_cs != cs || s_lut.max_stops_q2 != stops_q2) {
        hdrgm_rebuild_luts(&s_lut, cs, stops_q2);
    }

    uint32_t gm_w = (pass->w + 3u) >> 2;
    uint32_t gm_h = (pass->phys_h + 3u) >> 2;
    if (gm_w > HDRGM_MAX_GM_W) gm_w = HDRGM_MAX_GM_W;
    if (gm_h > HDRGM_MAX_GM_H) gm_h = HDRGM_MAX_GM_H;

    /* Run 3-core SMP tone-map + 1/4-res gain map downsample across all slices */
    for (uint32_t i = 0u; i < pass->slice_count; ++i) {
        const S5PhotoSlice *sl = &pass->slices[i];
        if (sl->h == 0u) continue;
        HdrGmSmpJob job;
        job.pass    = pass;
        job.sl      = sl;
        job.gm_w    = gm_w;
        job.gm_h    = gm_h;
        job.gm_gray = (pass->w >= 2000u) ? s_slab->gm_gray : 0; /* Only capture gain map on full-res main still */
        s5_smp_pool_run(&s_smp, 1, sl->h, 16u, 64u, hdrgm_smp_slice_worker, &job, 0);
    }

    pass->modified        = 1u;
    pass->touched_partial = 0u;

    /* On final full-frame pass of main still (not MPF preview or Pass-1 est),
     * encode the captured 1/4-res Gain Map into a standalone ISO 21496-1 JPEG. */
    if (!pass->decimated && pass->w >= 2000u) {
        uint32_t enc_len = hdrgm_encode_gainmap_jpeg(
            &s_slab->enc, s_slab->gm_gray, gm_w, gm_h, HDRGM_MAX_GM_W,
            stops_q2, s_slab->gm_jpeg, HDRGM_GM_JPEG_CAP);
        if (enc_len > 0u) {
            s_gm_w        = gm_w;
            s_gm_h        = gm_h;
            s_gm_jpeg_len = enc_len;
            s_gm_ready    = 1u;
            s_shots_done++;
        }
    }

    if (pass->set_exif) {
        static const char *const k_exif[3] = {
            "HDR-GM +2.0EV", "HDR-GM +3.0EV", "HDR-GM +4.0EV"
        };
        pass->set_exif(pass, k_exif[(uint32_t)s_headroom_idx % 3u]);
    }
}

/* ---- Route A: Non-destructive Gain Map Injection into latest DCIM JPG ---- */
static int cb_find_latest_dir(const S5DirEntry *e, void *ctx) {
    (void)ctx;
    if (!(e->attr & S5_DIR_ATTR_DIR)) return 1;
    if (e->name[0] == '.' || e->name[0] == '\0') return 1;
    if (s_best_dir[0] == '\0' || str_cmp_ascii(e->name, s_best_dir) > 0) {
        str_cpy(s_best_dir, (uint32_t)sizeof(s_best_dir), e->name);
    }
    return 1;
}

static int cb_find_latest_jpg(const S5DirEntry *e, void *ctx) {
    (void)ctx;
    if (e->attr & (S5_DIR_ATTR_DIR | S5_DIR_ATTR_HIDDEN | S5_DIR_ATTR_SYSTEM)) return 1;
    if (e->name[0] == '.' || !has_jpg_ext(e->name) || is_hdrgm_output_name(e->name)) return 1;
    if (s_best_jpg[0] == '\0' || str_cmp_ascii(e->name, s_best_jpg) > 0) {
        str_cpy(s_best_jpg, (uint32_t)sizeof(s_best_jpg), e->name);
    }
    return 1;
}

static int hdrgm_stream_copy(uint32_t fd_src, uint32_t fd_dst, uint32_t nbytes) {
    uint32_t rem = nbytes;
    while (rem > 0u) {
        uint32_t chunk = (rem > HDRGM_IO_CHUNK_BYTES) ? HDRGM_IO_CHUNK_BYTES : rem;
        uint32_t got = s_api->file_read(fd_src, s_slab->io_buf, chunk);
        if (got == 0u) return -1;
        if (s_api->file_write(fd_dst, s_slab->io_buf, got) != 0) return -2;
        rem -= got;
    }
    return 0;
}

/* Injects s_slab->gm_jpeg into latest A:\DCIM\<dir>\<last>.JPG -> A:\DCIM\<dir>\HDRGM.JPG */
static int hdrgm_inject_latest_dcim_jpg(void) {
    if (!s_api || !s_slab || !s_gm_ready || s_gm_jpeg_len == 0u) return -1;
    if (!s_api->dir_list || !s_api->file_open || !s_api->file_read ||
        !s_api->file_write || !s_api->file_seek || !s_api->file_close) {
        return -2;
    }

    /* Phase 1: Find latest DCIM subdirectory */
    s_best_dir[0] = '\0';
    if (s_api->dir_list("A:\\DCIM", cb_find_latest_dir, 0) != 0 || s_best_dir[0] == '\0')
        return -3;

    uint32_t p = 0u;
    s_path_dir[0] = '\0';
    str_app(s_path_dir, &p, (uint32_t)sizeof(s_path_dir), "A:\\DCIM\\");
    str_app(s_path_dir, &p, (uint32_t)sizeof(s_path_dir), s_best_dir);

    /* Phase 2: Find latest source .JPG inside that directory */
    s_best_jpg[0] = '\0';
    if (s_api->dir_list(s_path_dir, cb_find_latest_jpg, 0) != 0 || s_best_jpg[0] == '\0')
        return -4;

    p = 0u; s_path_src[0] = '\0';
    str_app(s_path_src, &p, (uint32_t)sizeof(s_path_src), s_path_dir);
    str_app(s_path_src, &p, (uint32_t)sizeof(s_path_src), "\\");
    str_app(s_path_src, &p, (uint32_t)sizeof(s_path_src), s_best_jpg);

    p = 0u; s_path_dst[0] = '\0';
    str_app(s_path_dst, &p, (uint32_t)sizeof(s_path_dst), s_path_dir);
    str_app(s_path_dst, &p, (uint32_t)sizeof(s_path_dst), "\\HDRGM.JPG");

    /* Phase 3: Open source JPEG, read header & determine total file size */
    uint32_t fd_src = 0u;
    if (s_api->file_open(s_path_src, S5_FOPEN_READ, &fd_src) != 0) return -5;

    uint32_t hdr_read = s_api->file_read(fd_src, s_slab->hdr_buf, HDRGM_HDR_SCAN_BYTES);
    int32_t  src_sz_i = s_api->file_seek(fd_src, 0, S5_SEEK_END);
    if (hdr_read < 64u || src_sz_i <= (int32_t)hdr_read) {
        s_api->file_close(fd_src);
        return -6;
    }
    uint32_t src_size = (uint32_t)src_sz_i;

    HdrGmJpegInfo info;
    if (hdrgm_scan_jpeg_header(s_slab->hdr_buf, hdr_read, &info) != 0 || !info.valid_jpeg) {
        s_api->file_close(fd_src);
        return -7;
    }
    if (info.already_hdrgm) {
        s_api->file_close(fd_src);
        return 1; /* Already contains ISO 21496-1 Gain Map */
    }

    /* Build primary ISO 21496-1 version APP2 + Ultra HDR XMP APP1 + updated MPF APP2 */
    uint32_t iso_len = hdrgm_build_iso_primary_app2(s_slab->iso_buf, (uint32_t)sizeof(s_slab->iso_buf));
    uint32_t preview_pad = info.has_mpf ? info.mpf_preview_sz : 0u;
    uint32_t xmp_len = hdrgm_build_primary_xmp_app1(
        s_slab->xmp_buf, (uint32_t)sizeof(s_slab->xmp_buf), preview_pad, s_gm_jpeg_len);
    if (iso_len == 0u || xmp_len == 0u) {
        s_api->file_close(fd_src);
        return -8;
    }

    uint32_t mpf_len = 0u;
    uint32_t split_pre_end  = 0u; /* bytes copied verbatim before rewritten MPF/insert */
    uint32_t split_post_beg = 0u; /* bytes copied verbatim after rewritten MPF/insert */
    int32_t  delta          = 0;

    if (info.has_mpf) {
        /* Replace existing MPF in-place, then append XMP + ISO APP2 right after it.
         * mpf_tiff_pos stays identical; every byte after mpf_seg_end shifts by delta. */
        uint32_t new_mpf_len = 2u + 2u + 4u + 50u + ((info.mpf_preview_sz > 0u) ? 3u : 2u) * 16u;
        delta = (int32_t)(new_mpf_len + xmp_len + iso_len) - (int32_t)info.mpf_seg_len;
        uint32_t new_primary_sz  = (uint32_t)((int32_t)info.mpf_primary_sz + delta);
        uint32_t new_preview_off = (info.mpf_preview_sz > 0u)
                                   ? (uint32_t)((int32_t)info.mpf_preview_off + delta) : 0u;
        uint32_t gm_abs_pos      = (uint32_t)((int32_t)src_size + delta);
        uint32_t gm_rel_off      = gm_abs_pos - info.mpf_tiff_pos;

        mpf_len = hdrgm_build_mpf_app2(
            s_slab->mpf_buf, (uint32_t)sizeof(s_slab->mpf_buf),
            (int)info.mpf_le, new_primary_sz,
            info.mpf_preview_sz, new_preview_off,
            s_gm_jpeg_len, gm_rel_off);
        split_pre_end  = info.mpf_seg_pos;
        split_post_beg = info.mpf_seg_pos + info.mpf_seg_len;
    } else {
        /* No native MPF: insert fresh 2-image MPF + XMP + ISO at info.insert_pos */
        uint32_t new_mpf_len = 2u + 2u + 4u + 50u + 2u * 16u;
        uint32_t tiff_pos    = info.insert_pos + 8u;
        delta = (int32_t)(new_mpf_len + xmp_len + iso_len);
        uint32_t new_primary_sz = (uint32_t)((int32_t)src_size + delta);
        uint32_t gm_rel_off     = new_primary_sz - tiff_pos;

        mpf_len = hdrgm_build_mpf_app2(
            s_slab->mpf_buf, (uint32_t)sizeof(s_slab->mpf_buf),
            1, new_primary_sz, 0u, 0u, s_gm_jpeg_len, gm_rel_off);
        split_pre_end  = info.insert_pos;
        split_post_beg = info.insert_pos;
    }

    if (mpf_len == 0u) {
        s_api->file_close(fd_src);
        return -9;
    }

    /* Phase 4: Stream-write output HDRGM.JPG */
    uint32_t fd_dst = 0u;
    if (s_api->file_open(s_path_dst, S5_FOPEN_WRITE, &fd_dst) != 0) {
        s_api->file_close(fd_src);
        return -10;
    }

    int rc = 0;
    /* 4a. Original bytes before MPF/insert point */
    if (split_pre_end > 0u) {
        if (s_api->file_write(fd_dst, s_slab->hdr_buf, split_pre_end) != 0) rc = -11;
    }
    /* 4b. Rewritten MPF + Primary XMP + Primary ISO 21496-1 APP2 */
    if (rc == 0 && s_api->file_write(fd_dst, s_slab->mpf_buf, mpf_len) != 0) rc = -12;
    if (rc == 0 && s_api->file_write(fd_dst, s_slab->xmp_buf, xmp_len) != 0) rc = -13;
    if (rc == 0 && s_api->file_write(fd_dst, s_slab->iso_buf, iso_len) != 0) rc = -14;
    /* 4c. Remainder of original JPEG (primary image + native MPF preview) */
    if (rc == 0) {
        if (s_api->file_seek(fd_src, (int32_t)split_post_beg, S5_SEEK_SET) < 0) {
            rc = -15;
        } else {
            rc = hdrgm_stream_copy(fd_src, fd_dst, src_size - split_post_beg);
        }
    }
    /* 4d. Append Gain Map JPEG */
    if (rc == 0 && s_api->file_write(fd_dst, s_slab->gm_jpeg, s_gm_jpeg_len) != 0) rc = -16;

    s_api->file_close(fd_dst);
    s_api->file_close(fd_src);

    if (rc == 0) s_inject_done++;
    return rc;
}

/* ---- UI Callbacks ---- */
static int32_t ui_get_i32(void *ctx) { return *(int32_t *)ctx; }

static void ui_set_enabled(void *ctx, int32_t v) {
    (void)ctx;
    int en = v ? 1 : 0;
    if (en == s_enabled) return;
    if (en) {
        if (!hdrgm_ensure_slab()) {
            if (s_api && s_api->ui_toast) s_api->ui_toast("HDR 内存申请失败", 1800u);
            return;
        }
        hdrgm_rebuild_luts(&s_lut, HDRGM_CS_VLOG, k_headroom_q2[(uint32_t)s_headroom_idx % 3u]);
        s_enabled = 1;
        if (s_photo_h != S5_PHOTO_INVALID_HANDLE && s_api)
            (void)s_api->photo_set_active(s_photo_h, 1);
    } else {
        s_enabled = 0;
        if (s_photo_h != S5_PHOTO_INVALID_HANDLE && s_api)
            (void)s_api->photo_set_active(s_photo_h, 0);
        hdrgm_free_slab();
    }
}

static void ui_set_headroom(void *ctx, int32_t v) {
    (void)ctx;
    if (v < 0) v = 0;
    if (v > 2) v = 2;
    s_headroom_idx = v;
    hdrgm_rebuild_luts(&s_lut, s_lut.input_cs, k_headroom_q2[v]);
    if (s_photo_h != S5_PHOTO_INVALID_HANDLE && s_api)
        s_api->photo_notify_cfg_changed(s_photo_h);
}

static void ui_set_filter(void *ctx, int32_t v) {
    (void)ctx;
    if (v < 0) v = 0;
    if (v > 2) v = 2;
    s_filter_mode = v;
    if (s_photo_h != S5_PHOTO_INVALID_HANDLE && s_api)
        s_api->photo_notify_cfg_changed(s_photo_h);
}

static void ui_action_inject(void *ctx) {
    (void)ctx;
    if (!s_api) return;
    if (!s_gm_ready || s_gm_jpeg_len == 0u) {
        s_api->ui_toast("请先在 V-Log/HLG 下拍一张照片", 2000u);
        return;
    }
    int rc = hdrgm_inject_latest_dcim_jpg();
    uint32_t p = 0u;
    s_toast_txt[0] = '\0';
    if (rc == 0) {
        str_app(s_toast_txt, &p, (uint32_t)sizeof(s_toast_txt), "已生成 HDRGM.JPG (GM ");
        str_app_u32(s_toast_txt, &p, (uint32_t)sizeof(s_toast_txt), s_gm_jpeg_len >> 10);
        str_app(s_toast_txt, &p, (uint32_t)sizeof(s_toast_txt), "KB)");
    } else if (rc == 1) {
        str_app(s_toast_txt, &p, (uint32_t)sizeof(s_toast_txt), "最新照片已含 HDR 增益图");
    } else {
        str_app(s_toast_txt, &p, (uint32_t)sizeof(s_toast_txt), "注入失败 rc=");
        str_app_u32(s_toast_txt, &p, (uint32_t)sizeof(s_toast_txt), (uint32_t)(-rc));
    }
    s_api->ui_toast(s_toast_txt, 2200u);
}

static void ui_format_status(void *ctx, char *buf, uint32_t max_len) {
    (void)ctx;
    uint32_t p = 0u;
    if (max_len == 0u) return;
    buf[0] = '\0';
    str_app(buf, &p, max_len, "拍:");
    str_app_u32(buf, &p, max_len, s_shots_done);
    str_app(buf, &p, max_len, " 注:");
    str_app_u32(buf, &p, max_len, s_inject_done);
    if (s_gm_ready) {
        str_app(buf, &p, max_len, " GM:");
        str_app_u32(buf, &p, max_len, s_gm_jpeg_len >> 10);
        str_app(buf, &p, max_len, "K");
    }
}

/* ---- Deinit contract (DevLink unload / reload / dram_sleep; ZERO blocking SD I/O) ---- */
static void hdrgm_on_deinit(void) {
    s_deinit_flag = 1u;
    s_enabled     = 0;
    if (s_photo_h != S5_PHOTO_INVALID_HANDLE && s_api && s_api->photo_unregister) {
        (void)s_api->photo_unregister(s_photo_h);
        s_photo_h = S5_PHOTO_INVALID_HANDLE;
    }
    (void)s5_smp_pool_shutdown(&s_smp, s_api);
    hdrgm_free_slab();
}

/* ---- Plugin Entry ---- */
#ifndef S5_HOST_TEST
__attribute__((section(".text.s5_plugin_init")))
#endif
int s5_plugin_init(const S5CoreApi *api) {
    if (!api || api->abi_major != S5_PLUGIN_ABI_MAJOR) return -1;
    s_api         = api;
    s_deinit_flag = 0u;

    if (api->struct_size >= (uint32_t)(offsetof(S5CoreApi, register_deinit) + sizeof(api->register_deinit)) &&
        api->register_deinit) {
        (void)api->register_deinit(hdrgm_on_deinit);
    }

    s5_smp_pool_init(&s_smp, (uint8_t *)s_w_stk, (uint32_t)sizeof(s_w_stk[0]), 4u);
    hdrgm_rebuild_luts(&s_lut, HDRGM_CS_VLOG, k_headroom_q2[1]);

    static const S5PhotoEffectSpec photo_spec = {
        .plugin_fourcc = FOURCC_HDRGM,
        .flags         = S5_PHOTO_FLAG_DECIMATED_NV16 | S5_PHOTO_FLAG_NV12,
        .min_w         = 1024u,
        .min_h         = 512u,
        .ctx           = 0,
        .process       = hdrgm_on_photo_pass,
        .on_exif       = 0,
    };
    s_photo_h = api->photo_register(&photo_spec);
    if (s_photo_h == S5_PHOTO_INVALID_HANDLE) return -2;
    (void)api->photo_set_active(s_photo_h, 0);

    S5UiHandle tab = api->ui_add_l1_tab("HDR增益图", FOURCC_HDRGM);
    if (tab < 0) return -3;

    static const S5UiItemSpec it_en = {
        .plugin_fourcc = FOURCC_HDRGM, .item_id = 1u, .kind = S5_UI_TOGGLE,
        .flags = S5_UI_FLAG_PERSIST | S5_UI_FLAG_HIGHLIGHT_ON,
        .label = "启用 HDR 增益图 (WIP)",
        .ctx = &s_enabled, .get_val = ui_get_i32, .set_val = ui_set_enabled,
    };
    static const S5UiItemSpec it_hr = {
        .plugin_fourcc = FOURCC_HDRGM, .item_id = 2u, .kind = S5_UI_ENUM,
        .flags = S5_UI_FLAG_PERSIST,
        .label = "HDR 峰值余量",
        .enum_count = 3u, .enum_labels = k_headroom_lbl,
        .ctx = &s_headroom_idx, .get_val = ui_get_i32, .set_val = ui_set_headroom,
    };
    static const S5UiItemSpec it_flt = {
        .plugin_fourcc = FOURCC_HDRGM, .item_id = 3u, .kind = S5_UI_ENUM,
        .flags = S5_UI_FLAG_PERSIST,
        .label = "源照片格调",
        .enum_count = 3u, .enum_labels = k_filter_lbl,
        .ctx = &s_filter_mode, .get_val = ui_get_i32, .set_val = ui_set_filter,
    };
    static const S5UiItemSpec it_inj = {
        .plugin_fourcc = FOURCC_HDRGM, .item_id = 4u, .kind = S5_UI_ACTION,
        .label = "写入最新照片 (HDRGM.JPG)",
        .on_action = ui_action_inject,
    };
    static const S5UiItemSpec it_st = {
        .plugin_fourcc = FOURCC_HDRGM, .item_id = 5u, .kind = S5_UI_INFO,
        .flags = S5_UI_FLAG_LIVE, .refresh_ms = 500u,
        .label = "运行状态",
        .format_val = ui_format_status,
    };

    if (api->ui_register_item(tab, &it_en)  < 0) return -4;
    if (api->ui_register_item(tab, &it_hr)  < 0) return -5;
    if (api->ui_register_item(tab, &it_flt) < 0) return -6;
    if (api->ui_register_item(tab, &it_inj) < 0) return -7;
    if (api->ui_register_item(tab, &it_st)  < 0) return -8;

    api->log_str("[hdrgm] WIP ISO 21496-1 Gain Map HDR plugin initialized\n");
    return 0;
}
