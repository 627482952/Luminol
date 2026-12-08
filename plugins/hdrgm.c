/* Lumix DC-S5 (MC801 V2.90) HDR Gain Map Plugin: hdrgm.s5p (FAT32 8.3)
 *
 * Generates iPhone (iOS 18+ ISO/TS 21496-1) & Android (Ultra HDR hdrgm)
 * compatible Gain Map HDR JPEG photos directly from Panasonic V-Log / HLG
 * shooting profiles:
 *   1. Hooks Core Photo Pipeline (`api->photo_register`) for NV16/NV12 stills.
 *   2. Automatically coexists with `lut17.s5p` (when placed before `lut17.s5p`
 *      in A:\MODS\LIST.TXT):
 *        - If another photo plugin (`lut17`) is active (`dag_refcnt >= 2`),
 *          hdrgm extracts the true HDR Gain Map from untouched V-Log/HLG and
 *          hands the pristine frame to `lut17` for styling.
 *        - If standalone (`dag_refcnt <= 1`), hdrgm tone-maps V-Log/HLG to
 *          natural SDR while sampling the Gain Map in a single 3-core SMP pass.
 *   3. Pushes 1/8-res (e.g. 750x500) Gain Maps into a 4-slot FIFO ring queue
 *      and returns immediately (ZERO synchronous JPEG encoding on shutter/CDU!).
 *   4. A zero-extra-TID pri=222 background worker (reusing s_smp's dormant
 *      sibling-core TCB) encodes each queued Gain Map and non-destructively
 *      injects it in strict 1-to-1 FIFO order as DCF 2.0 `Hxxxxxxx.JPG`
 *      (preserving native EXIF 160x120 thumb and MPF 1920x1280 preview).
 *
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

/* 1/8-res Gain Map: 6000x4000 -> 750x500 (stride aligned to 16 = 752)
 * 4-slot FIFO ring queue = 4 * 379 KB = ~1.48 MiB (handles rapid burst shots!) */
#define HDRGM_MAX_GM_W          752u
#define HDRGM_MAX_GM_H          504u
#define HDRGM_GM_GRAY_BYTES     (HDRGM_MAX_GM_W * HDRGM_MAX_GM_H) /* ~370 KiB per slot */
#define HDRGM_Q_SLOTS           4u
#define HDRGM_GM_JPEG_CAP       (192u * 1024u)                    /* 192 KiB */
#define HDRGM_IO_CHUNK_BYTES    (64u * 1024u)                     /* 64 KiB streaming chunk */
#define HDRGM_HDR_SCAN_BYTES    (64u * 1024u)                     /* 64 KiB header scan buf */

typedef struct {
    uint32_t gm_w;
    uint32_t gm_h;
    uint8_t  stops_q2;
    uint8_t  _pad[3];
    uint8_t  gm_gray[HDRGM_GM_GRAY_BYTES];
} HdrGmQueueSlot;

/* Single contiguous heap slab allocated lazily when plugin is enabled (~1.81 MiB) */
typedef struct {
    HdrGmJpegEncCtx enc;
    HdrGmQueueSlot  q[HDRGM_Q_SLOTS];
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

/* ---- Compact static state (~5.5 KiB .bss including single 4 KiB bg worker stack) ---- */
static S5CoreApi        s_api_store;
static const S5CoreApi *s_api         = 0;
static S5PhotoHandle    s_photo_h     = S5_PHOTO_INVALID_HANDLE;
static HdrGmHeapSlab   *s_slab        = 0;
static HdrGmLut         s_lut;
static uint8_t          s_boot_ready  = 0u;

static uint32_t         s_bg_stk[1024] __attribute__((aligned(64)));
static int32_t          s_bg_tid      = 0;
static const volatile uint32_t *s_bg_tcb = 0;

/* User settings (persisted in A:\S5_UD_A/B.BIN) */
static int32_t          s_enabled      = 0;
static int32_t          s_auto_inject  = 1; /* default ON: auto-inject Hxxxxxxx.JPG */
static int32_t          s_headroom_idx = 1; /* default +3.0 EV */
static int32_t          s_filter_mode  = HDRGM_FILTER_AUTO;

/* FIFO queue + runtime telemetry */
static volatile uint8_t  s_deinit_flag = 0u;
static volatile uint8_t  s_bg_stop     = 0u;
static volatile uint8_t  s_bg_active   = 0u;
static volatile uint32_t s_q_head      = 0u; /* producer index (photo callback) */
static volatile uint32_t s_q_tail      = 0u; /* consumer index (bg worker) */
static uint32_t          s_last_slot   = 0u; /* most recently captured slot for manual inject */
static uint8_t           s_has_slot    = 0u;
static uint32_t          s_gm_jpeg_len = 0u;
static uint32_t          s_shots_done  = 0u;
static uint32_t          s_inject_done = 0u;
static int32_t           s_last_rc     = 0;

/* Scratch paths kept in .bss to keep stack frames tiny */
static char             s_best_dir[64];
static char             s_best_jpg[64];
static uint32_t         s_best_jpg_size = 0u;
static char             s_last_seen_jpg[64];
static char             s_dst_name[32];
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
    /* Skip our own outputs: Hxxxxxxx.JPG (DCF 2.0) and legacy HDRGM.JPG */
    return (to_upper_ascii(name[0]) == 'H') ? 1 : 0;
}

static void build_hdrgm_dst_name(const char *src_name, char *dst, uint32_t cap) {
    uint32_t n = 0u;
    while (src_name[n]) n++;
    if (n >= 5u && n < cap && to_upper_ascii(src_name[0]) != 'H') {
        str_cpy(dst, cap, src_name);
        dst[0] = 'H';
    } else {
        str_cpy(dst, cap, "HDRGM.JPG");
    }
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
    s_has_slot    = 0u;
    s_gm_jpeg_len = 0u;
    s_q_head      = 0u;
    s_q_tail      = 0u;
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

/* Auto-detect whether another photo plugin (e.g. lut17.s5p) is also active in the DAG */
static int hdrgm_should_tone_map(void) {
    if (s_api && s_api->photo_get_dag_stats) {
        uint32_t refcnt = 0u;
        (void)s_api->photo_get_dag_stats(&refcnt);
        if (refcnt >= 2u) return 0; /* Hand pristine V-Log/HLG to lut17.s5p */
    }
    return 1; /* Standalone: built-in SDR tone-map */
}

/* ---- SMP Slice Worker: Optional SDR Tone-map + 1/8-res Gain Map Downsample ---- */
typedef struct {
    const S5PhotoPass  *pass;
    const S5PhotoSlice *sl;
    uint32_t            gm_w;
    uint32_t            gm_h;
    uint8_t            *gm_gray;
    uint8_t             tone_map; /* 1=standalone SDR tone-map, 0=gain-map only (lut17 active) */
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
    int do_tm               = (int)job->tone_map;

    for (uint32_t row = r0; row < r1; ++row) {
        uint32_t phys_row = sl->phys_row0 + row * sl->phys_step;
        uint8_t *gm_row = 0;
        /* Sample every 8th physical row into the 1/8-res Gain Map buffer */
        if (job->gm_gray && ((phys_row & 7u) == 0u)) {
            uint32_t gy = phys_row >> 3;
            if (gy < job->gm_h) {
                gm_row = job->gm_gray + gy * HDRGM_MAX_GM_W;
            }
        }
        /* In LUT17 coexistence mode, skip 7 out of 8 rows completely (< 2 ms total!) */
        if (!do_tm && !gm_row) continue;

        uint32_t y_va  = sl->y_va + row * sl->ys;
        uint32_t c_row = is_nv16 ? row : (row >> 1);
        uint32_t c_va  = sl->c_va + c_row * sl->cs;
        int do_c       = do_tm && (is_nv16 || ((row & 1u) == 0u));

        s5_cdu_row_inv(s_api, y_va, c_va, span, y_cached, do_c ? c_cached : 0);

        uint8_t *yp = (uint8_t *)(uintptr_t)y_va;
        int8_t  *cp = (int8_t  *)(uintptr_t)c_va;

        if (gm_row) {
            uint32_t x = 0u;
            uint32_t gx = 0u;
            for (; x + 7u < w2; x += 8u, gx++) {
                /* 4-tap horizontal average across the 8-pixel stride for smooth gain map */
                uint8_t y0 = yp[x + 0u];
                uint8_t y2 = yp[x + 2u];
                uint8_t y4 = yp[x + 4u];
                uint8_t y6 = yp[x + 6u];
                uint32_t gsum = (uint32_t)lut_gm[y0] + (uint32_t)lut_gm[y2] +
                                (uint32_t)lut_gm[y4] + (uint32_t)lut_gm[y6];
                if (gx < job->gm_w) gm_row[gx] = (uint8_t)((gsum + 2u) >> 2);

                if (do_tm) {
                    for (uint32_t k = 0u; k < 8u; k += 2u) {
                        uint8_t ya = yp[x + k];
                        uint8_t yb = yp[x + k + 1u];
                        yp[x + k]      = lut_y[ya];
                        yp[x + k + 1u] = lut_y[yb];
                        if (do_c) {
                            int32_t sc = (int32_t)lut_cs[ya];
                            int32_t cb = ((int32_t)cp[x + k] * sc) >> 8;
                            int32_t cr = ((int32_t)cp[x + k + 1u] * sc) >> 8;
                            if (cb >  127) cb =  127; else if (cb < -128) cb = -128;
                            if (cr >  127) cr =  127; else if (cr < -128) cr = -128;
                            cp[x + k]      = (int8_t)cb;
                            cp[x + k + 1u] = (int8_t)cr;
                        }
                    }
                }
            }
            if (do_tm) {
                for (; x < w; ++x) yp[x] = lut_y[yp[x]];
            }
        } else if (do_tm) {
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

        if (do_tm) {
            s5_cdu_row_clean(s_api, y_va, c_va, span, y_cached, do_c ? c_cached : 0);
        }
    }
}

/* Forward declarations for zero-extra-TID background FIFO worker */
static void hdrgm_bg_kick(void);
static void hdrgm_bg_wait_dormant(void);

/* ---- Core Photo Pipeline Callback (ZERO blocking JPEG encode or SD I/O!) ---- */
static void hdrgm_on_photo_pass(void *ctx, S5PhotoPass *pass) {
    (void)ctx;
    if (!s_enabled || s_deinit_flag || !pass || !s_slab) return;

    uint8_t cs = HDRGM_CS_VLOG;
    if (!hdrgm_match_photo_style(pass->photo_style, &cs)) {
        if (pass->set_exif) pass->set_exif(pass, 0);
        return;
    }

    int do_tm = hdrgm_should_tone_map();
    /* In LUT17 coexistence mode, skip small/decimated passes completely */
    if (!do_tm && (pass->decimated || pass->w < 2000u)) return;

    uint8_t stops_q2 = k_headroom_q2[(uint32_t)s_headroom_idx % 3u];
    if (s_lut.input_cs != cs || s_lut.max_stops_q2 != stops_q2) {
        hdrgm_rebuild_luts(&s_lut, cs, stops_q2);
    }

    uint32_t gm_w = (pass->w + 7u) >> 3;
    uint32_t gm_h = (pass->phys_h + 7u) >> 3;
    if (gm_w > HDRGM_MAX_GM_W) gm_w = HDRGM_MAX_GM_W;
    if (gm_h > HDRGM_MAX_GM_H) gm_h = HDRGM_MAX_GM_H;

    int is_main_still = (!pass->decimated && pass->w >= 2000u);
    uint32_t q_depth  = s_q_head - s_q_tail;
    uint8_t *dst_gray = 0;
    uint32_t slot_idx = s_q_head & (HDRGM_Q_SLOTS - 1u);
    if (is_main_still && q_depth < HDRGM_Q_SLOTS) {
        dst_gray = s_slab->q[slot_idx].gm_gray;
    }

    /* Single-core pass (<2 ms in LUT17 mode, ~12 ms standalone) preserves free RTOS TIDs for lut17 SMP! */
    for (uint32_t i = 0u; i < pass->slice_count; ++i) {
        const S5PhotoSlice *sl = &pass->slices[i];
        if (sl->h == 0u) continue;
        HdrGmSmpJob job;
        job.pass     = pass;
        job.sl       = sl;
        job.gm_w     = gm_w;
        job.gm_h     = gm_h;
        job.gm_gray  = dst_gray;
        job.tone_map = (uint8_t)do_tm;
        hdrgm_smp_slice_worker(&job, 0u, sl->h, 0u);
    }

    if (do_tm) {
        pass->modified        = 1u;
        pass->touched_partial = 0u;
    }

    /* Enqueue captured 1/8-res Gain Map for async JPEG encode + FIFO injection */
    if (dst_gray) {
        s_slab->q[slot_idx].gm_w     = gm_w;
        s_slab->q[slot_idx].gm_h     = gm_h;
        s_slab->q[slot_idx].stops_q2 = stops_q2;
        s_last_slot                  = slot_idx;
        s_has_slot                   = 1u;
        s_shots_done++;
        s5_dmb_sy();
        if (s_auto_inject) {
            s_q_head = s_q_head + 1u;
            s5_dsb_sy();
            hdrgm_bg_kick();
        }
    }

    if (do_tm && pass->set_exif) {
        static const char *const k_exif[3] = {
            "HDR-GM +2.0EV", "HDR-GM +3.0EV", "HDR-GM +4.0EV"
        };
        pass->set_exif(pass, k_exif[(uint32_t)s_headroom_idx % 3u]);
    } else if (!do_tm && pass->set_exif) {
        pass->set_exif(pass, 0);
    }
}

/* ---- Route A: Non-destructive Gain Map Injection into DCIM JPG ---- */
static int cb_find_latest_dir(const S5DirEntry *e, void *ctx) {
    (void)ctx;
    if (!(e->attr & S5_DIR_ATTR_DIR)) return 1;
    if (e->name[0] == '.' || e->name[0] == '\0') return 1;
    if (s_best_dir[0] == '\0' || str_cmp_ascii(e->name, s_best_dir) > 0) {
        str_cpy(s_best_dir, (uint32_t)sizeof(s_best_dir), e->name);
    }
    return 1;
}

/* Find MAX (newest) non-HDRGM .JPG (used for manual inject & initial snapshot) */
static int cb_find_latest_jpg(const S5DirEntry *e, void *ctx) {
    (void)ctx;
    if (e->attr & (S5_DIR_ATTR_DIR | S5_DIR_ATTR_HIDDEN | S5_DIR_ATTR_SYSTEM)) return 1;
    if (e->name[0] == '.' || !has_jpg_ext(e->name) || is_hdrgm_output_name(e->name)) return 1;
    if (s_best_jpg[0] == '\0' || str_cmp_ascii(e->name, s_best_jpg) > 0) {
        str_cpy(s_best_jpg, (uint32_t)sizeof(s_best_jpg), e->name);
        s_best_jpg_size = (e->size <= 0xFFFFFFFFull) ? (uint32_t)e->size : 0u;
    }
    return 1;
}

/* Find MIN (oldest) non-HDRGM .JPG strictly newer than s_last_seen_jpg (strict 1-to-1 FIFO!) */
static int cb_find_next_fifo_jpg(const S5DirEntry *e, void *ctx) {
    (void)ctx;
    if (e->attr & (S5_DIR_ATTR_DIR | S5_DIR_ATTR_HIDDEN | S5_DIR_ATTR_SYSTEM)) return 1;
    if (e->name[0] == '.' || !has_jpg_ext(e->name) || is_hdrgm_output_name(e->name)) return 1;
    if (s_last_seen_jpg[0] != '\0' && str_cmp_ascii(e->name, s_last_seen_jpg) <= 0) return 1;
    if (s_best_jpg[0] == '\0' || str_cmp_ascii(e->name, s_best_jpg) < 0) {
        str_cpy(s_best_jpg, (uint32_t)sizeof(s_best_jpg), e->name);
        s_best_jpg_size = (e->size <= 0xFFFFFFFFull) ? (uint32_t)e->size : 0u;
    }
    return 1;
}

static int hdrgm_find_dcim_jpg(int fifo_next) {
    if (!s_api || !s_api->dir_list) return -2;
    s_best_dir[0] = '\0';
    if (s_api->dir_list("A:\\DCIM", cb_find_latest_dir, 0) < 0 || s_best_dir[0] == '\0')
        return -3;

    uint32_t p = 0u;
    s_path_dir[0] = '\0';
    str_app(s_path_dir, &p, (uint32_t)sizeof(s_path_dir), "A:\\DCIM\\");
    str_app(s_path_dir, &p, (uint32_t)sizeof(s_path_dir), s_best_dir);

    s_best_jpg[0]   = '\0';
    s_best_jpg_size = 0u;
    s5_dir_cb cb = fifo_next ? cb_find_next_fifo_jpg : cb_find_latest_jpg;
    if (s_api->dir_list(s_path_dir, cb, 0) < 0 || s_best_jpg[0] == '\0')
        return -4;
    return 0;
}

static int hdrgm_stream_copy(uint32_t fd_src, uint32_t fd_dst, uint32_t nbytes, int bg_yield) {
    uint32_t rem = nbytes;
    uint32_t chunk_idx = 0u;
    while (rem > 0u) {
        if (bg_yield && s_deinit_flag) return -17;
        uint32_t chunk = (rem > HDRGM_IO_CHUNK_BYTES) ? HDRGM_IO_CHUNK_BYTES : rem;
        uint32_t got = s_api->file_read(fd_src, s_slab->io_buf, chunk);
        if (got == 0u) return -1;
        if (s_api->file_write(fd_dst, s_slab->io_buf, got) != 0) return -2;
        rem -= got;
        chunk_idx++;
        if (bg_yield && ((chunk_idx & 1u) == 0u) && s_api->yield_ms) s_api->yield_ms(1u);
    }
    return 0;
}

/* Pure-CPU encode of a 1/8-res queue slot into s_slab->gm_jpeg (overlaps with camera SD write) */
static uint32_t hdrgm_encode_slot(uint32_t slot_idx) {
    if (!s_slab) return 0u;
    const HdrGmQueueSlot *slot = &s_slab->q[slot_idx & (HDRGM_Q_SLOTS - 1u)];
    uint32_t gm_len = hdrgm_encode_gainmap_jpeg(
        &s_slab->enc, slot->gm_gray, slot->gm_w, slot->gm_h, HDRGM_MAX_GM_W,
        slot->stops_q2, s_slab->gm_jpeg, HDRGM_GM_JPEG_CAP);
    if (gm_len > 0u) s_gm_jpeg_len = gm_len;
    return gm_len;
}

/* Inject pre-encoded s_slab->gm_jpeg (gm_len bytes) into s_path_dir\s_best_jpg -> Hxxxxxxx.JPG */
static int hdrgm_inject_encoded_into_target(uint32_t gm_len, int bg_yield) {
    if (!s_api || !s_slab || gm_len == 0u) return -1;
    if (!s_api->file_open || !s_api->file_read || !s_api->file_write ||
        !s_api->file_seek || !s_api->file_close) {
        return -2;
    }

    uint32_t p = 0u;
    s_path_src[0] = '\0';
    str_app(s_path_src, &p, (uint32_t)sizeof(s_path_src), s_path_dir);
    str_app(s_path_src, &p, (uint32_t)sizeof(s_path_src), "\\");
    str_app(s_path_src, &p, (uint32_t)sizeof(s_path_src), s_best_jpg);

    build_hdrgm_dst_name(s_best_jpg, s_dst_name, (uint32_t)sizeof(s_dst_name));
    p = 0u;
    s_path_dst[0] = '\0';
    str_app(s_path_dst, &p, (uint32_t)sizeof(s_path_dst), s_path_dir);
    str_app(s_path_dst, &p, (uint32_t)sizeof(s_path_dst), "\\");
    str_app(s_path_dst, &p, (uint32_t)sizeof(s_path_dst), s_dst_name);

    uint32_t fd_src = 0u;
    if (s_api->file_open(s_path_src, S5_FOPEN_READ, &fd_src) != 0) return -5;

    uint32_t hdr_read = s_api->file_read(fd_src, s_slab->hdr_buf, HDRGM_HDR_SCAN_BYTES);
    uint32_t src_size = s_best_jpg_size;
    if (hdr_read < 64u || src_size <= hdr_read) {
        s_api->file_close(fd_src);
        return -6;
    }

    HdrGmJpegInfo info;
    if (hdrgm_scan_jpeg_header(s_slab->hdr_buf, hdr_read, &info) != 0 || !info.valid_jpeg) {
        s_api->file_close(fd_src);
        return -7;
    }
    if (info.already_hdrgm) {
        s_api->file_close(fd_src);
        return 1;
    }

    uint32_t iso_len = hdrgm_build_iso_primary_app2(s_slab->iso_buf, (uint32_t)sizeof(s_slab->iso_buf));
    uint32_t preview_pad = (info.has_mpf && src_size > info.mpf_primary_sz)
                           ? (src_size - info.mpf_primary_sz) : 0u;
    uint32_t xmp_len = hdrgm_build_primary_xmp_app1(
        s_slab->xmp_buf, (uint32_t)sizeof(s_slab->xmp_buf), preview_pad, gm_len);
    if (iso_len == 0u || xmp_len == 0u) {
        s_api->file_close(fd_src);
        return -8;
    }

    uint32_t mpf_len = 0u;
    uint32_t split_pre_end  = 0u;
    uint32_t split_post_beg = 0u;
    int32_t  delta          = 0;

    if (info.has_mpf) {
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
            gm_len, gm_rel_off);
        split_pre_end  = info.mpf_seg_pos;
        split_post_beg = info.mpf_seg_pos + info.mpf_seg_len;
    } else {
        uint32_t new_mpf_len = 2u + 2u + 4u + 50u + 2u * 16u;
        uint32_t tiff_pos    = info.insert_pos + 8u;
        delta = (int32_t)(new_mpf_len + xmp_len + iso_len);
        uint32_t new_primary_sz = (uint32_t)((int32_t)src_size + delta);
        uint32_t gm_rel_off     = new_primary_sz - tiff_pos;

        mpf_len = hdrgm_build_mpf_app2(
            s_slab->mpf_buf, (uint32_t)sizeof(s_slab->mpf_buf),
            1, new_primary_sz, 0u, 0u, gm_len, gm_rel_off);
        split_pre_end  = info.insert_pos;
        split_post_beg = info.insert_pos;
    }

    if (mpf_len == 0u) {
        s_api->file_close(fd_src);
        return -9;
    }

    uint32_t fd_dst = 0u;
    if (s_api->file_open(s_path_dst, S5_FOPEN_WRITE, &fd_dst) != 0) {
        s_api->file_close(fd_src);
        return -10;
    }

    int rc = 0;
    if (split_pre_end > 0u) {
        if (s_api->file_write(fd_dst, s_slab->hdr_buf, split_pre_end) != 0) rc = -11;
    }
    if (rc == 0 && s_api->file_write(fd_dst, s_slab->mpf_buf, mpf_len) != 0) rc = -12;
    if (rc == 0 && s_api->file_write(fd_dst, s_slab->xmp_buf, xmp_len) != 0) rc = -13;
    if (rc == 0 && s_api->file_write(fd_dst, s_slab->iso_buf, iso_len) != 0) rc = -14;
    if (rc == 0) {
        if (s_api->file_seek(fd_src, (int32_t)split_post_beg, S5_SEEK_SET) < 0) {
            rc = -15;
        } else {
            rc = hdrgm_stream_copy(fd_src, fd_dst, src_size - split_post_beg, bg_yield);
        }
    }
    if (rc == 0 && s_api->file_write(fd_dst, s_slab->gm_jpeg, gm_len) != 0) rc = -16;

    s_api->file_close(fd_dst);
    s_api->file_close(fd_src);

    if (rc == 0) {
        s_inject_done++;
        str_cpy(s_last_seen_jpg, (uint32_t)sizeof(s_last_seen_jpg), s_best_jpg);
    }
    s_last_rc = rc;
    return rc;
}

/* ---- Single-TID Transient Background FIFO Auto-Inject Worker (pri 222) ----
 * Uses only 1 RTOS TID (pinned to a sibling core) so lut17.s5p keeps free TIDs
 * for its heavy 3D-LUT SMP workers with zero starvation! */
static void hdrgm_bg_sleep_ms(uint32_t ms) {
    uint32_t rem = ms;
    while (rem > 0u && !s_bg_stop && !s_deinit_flag) {
        uint32_t step = (rem > 50u) ? 50u : rem;
        if (s_api && s_api->yield_ms) s_api->yield_ms(step);
        rem -= step;
    }
}

static void hdrgm_bg_worker_entry(uint32_t stacd) {
    (void)stacd;

    for (;;) {
        while (s_q_tail != s_q_head && !s_bg_stop && !s_deinit_flag && s_enabled && s_slab) {
            uint32_t slot_idx = s_q_tail & (HDRGM_Q_SLOTS - 1u);

            /* 1. Pure-CPU Gain Map JPEG encode immediately (overlaps with camera RW2/JPG write!) */
            uint32_t gm_len = hdrgm_encode_slot(slot_idx);
            if (gm_len == 0u) {
                s_last_rc = -18;
                s5_dmb_sy();
                s_q_tail = s_q_tail + 1u;
                s5_dsb_sy();
                continue;
            }

            /* 2. Let stock RW2/JPG finish flushing to SD before touching SD bus */
            hdrgm_bg_sleep_ms(800u);
            int found_stable = 0;
            for (uint32_t attempt = 0u; attempt < 24u && !s_bg_stop && !s_deinit_flag && s_enabled; ++attempt) {
                if (hdrgm_find_dcim_jpg(1) == 0 && s_best_jpg_size > HDRGM_HDR_SCAN_BYTES) {
                    char cand_name[64];
                    uint32_t cand_sz = s_best_jpg_size;
                    str_cpy(cand_name, (uint32_t)sizeof(cand_name), s_best_jpg);
                    hdrgm_bg_sleep_ms(150u);
                    if (s_bg_stop || s_deinit_flag || !s_enabled) break;
                    if (hdrgm_find_dcim_jpg(1) == 0 &&
                        str_cmp_ascii(s_best_jpg, cand_name) == 0 &&
                        s_best_jpg_size == cand_sz) {
                        found_stable = 1;
                        break;
                    }
                }
                hdrgm_bg_sleep_ms(200u);
            }

            if (found_stable && !s_bg_stop && !s_deinit_flag && s_enabled && s_slab) {
                (void)hdrgm_inject_encoded_into_target(gm_len, 1);
            }

            s5_dmb_sy();
            s_q_tail = s_q_tail + 1u;
            s5_dsb_sy();
        }

        /* Double-check queue before exiting to close any race with a new shot */
        s5_dmb_sy();
        if (s_q_tail == s_q_head || s_bg_stop || s_deinit_flag || !s_enabled) {
            s_bg_active = 0u;
            s5_dsb_sy();
            break;
        }
    }
}

static void hdrgm_bg_ensure_tcb(uint32_t cur_core) {
#ifndef S5_HOST_TEST
    if (s_bg_tid > 0 && s_bg_tcb) return;
    if (!s5_smp_rtos_is_live(cur_core)) return;

    uint32_t max_tid = *(const volatile uint32_t *)(uintptr_t)S5_VA_RTOS_MAX_TID;
    void *const volatile *tcb_tbl = (void *const volatile *)(uintptr_t)S5_VA_RTOS_TCB_TBL;
    uint32_t my_entry = (uint32_t)(uintptr_t)&hdrgm_bg_worker_entry;
    uint32_t my_stk   = (uint32_t)(uintptr_t)s_bg_stk;
    uint32_t my_stksz = (uint32_t)sizeof(s_bg_stk);
    s5_rtos_set_aff_fn fn_aff = (s5_rtos_set_aff_fn)(uintptr_t)S5_FN_RTOS_SET_AFF;
    uint32_t aff_mask = 1u << ((cur_core + 1u) % 3u);

    uint32_t free_tids = 0u;
    int32_t  free_cand = 0;
    for (int32_t tid = (int32_t)max_tid; tid >= 1; --tid) {
        uint32_t tva = (uint32_t)(uintptr_t)tcb_tbl[tid - 1];
        if (tva == 0u) {
            free_tids++;
            if (free_cand == 0) free_cand = tid;
            continue;
        }
        if (tva < 0x06000000u || tva >= 0x40000000u || (tva & 3u)) continue;
        const volatile uint32_t *tcb = (const volatile uint32_t *)(uintptr_t)tva;
        if (tcb[0xD8u / 4u] == my_entry && tcb[0x0Cu / 4u] == my_stk &&
            tcb[0x14u / 4u] == my_stksz && s5_smp_tcb_is_dormant(tcb, 1)) {
            if (fn_aff(tid, aff_mask) == 0) {
                s_bg_tid = tid;
                s_bg_tcb = tcb;
            }
            return;
        }
    }

    if (free_tids < 2u || free_cand <= 0) return; /* Preserve >= 1 spare stock TID */

    S5RtosCtsk ctsk;
    ctsk.tskatr  = 0u;
    ctsk.exinf   = 1u;
    ctsk.task    = (void *)(uintptr_t)my_entry;
    ctsk.itskpri = S5_SMP_BG_WORKER_PRI;
    ctsk.stksz   = my_stksz;
    ctsk.stk     = (void *)(uintptr_t)my_stk;

    s5_rtos_cre_tsk_fn fn_cre = (s5_rtos_cre_tsk_fn)(uintptr_t)S5_FN_RTOS_CRE_TSK;
    if (fn_cre(free_cand, &ctsk) == 0 && fn_aff(free_cand, aff_mask) == 0) {
        s_bg_tid = free_cand;
        s_bg_tcb = (const volatile uint32_t *)tcb_tbl[free_cand - 1];
    }
#else
    (void)cur_core;
#endif
}

static void hdrgm_bg_kick(void) {
#ifndef S5_HOST_TEST
    if (s_bg_active || s_deinit_flag || !s_enabled) return;
    uint32_t cur_core = s5_prof_core_id();
    hdrgm_bg_ensure_tcb(cur_core);
    if (s_bg_tid <= 0 || !s_bg_tcb) return;
    if (!s5_smp_tcb_is_dormant(s_bg_tcb, 1)) return;

    s_bg_stop   = 0u;
    s_bg_active = 1u;
    s5_dsb_sy();
    s5_rtos_sta_tsk_fn fn_sta = (s5_rtos_sta_tsk_fn)(uintptr_t)S5_FN_RTOS_STA_TSK;
    if (fn_sta(s_bg_tid, 1u) != 0) {
        s_bg_active = 0u;
    }
#endif
}

static void hdrgm_bg_wait_dormant(void) {
    s_bg_stop = 1u;
    s5_dsb_sy();
#ifndef S5_HOST_TEST
    for (uint32_t w = 0u; w < 2500u; w += 5u) {
        int done = (s_bg_active == 0u) &&
                   (!s_bg_tcb || s5_smp_tcb_is_dormant(s_bg_tcb, 1));
        if (done) break;
        if (s_api && s_api->yield_ms) s_api->yield_ms(5u);
    }
#endif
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
        /* Snapshot latest existing DCIM JPG on interactive enable; defer SD scan during boot KV replay */
        if (s_boot_ready && hdrgm_find_dcim_jpg(0) == 0) {
            str_cpy(s_last_seen_jpg, (uint32_t)sizeof(s_last_seen_jpg), s_best_jpg);
        }
        s_enabled = 1;
        if (s_photo_h != S5_PHOTO_INVALID_HANDLE && s_api)
            (void)s_api->photo_set_active(s_photo_h, 1);
    } else {
        s_enabled = 0;
        if (s_photo_h != S5_PHOTO_INVALID_HANDLE && s_api)
            (void)s_api->photo_set_active(s_photo_h, 0);
        hdrgm_bg_wait_dormant();
        hdrgm_free_slab();
    }
}

static void ui_set_auto_inject(void *ctx, int32_t v) {
    (void)ctx;
    s_auto_inject = v ? 1 : 0;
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
    if (s_bg_active) {
        s_api->ui_toast("后台正在自动注入中...", 1500u);
        return;
    }
    if (!s_has_slot) {
        s_api->ui_toast("请先在 V-Log/HLG 下拍一张照片", 2000u);
        return;
    }
    int frc = hdrgm_find_dcim_jpg(0);
    int rc  = frc;
    if (frc == 0) {
        uint32_t gm_len = hdrgm_encode_slot(s_last_slot);
        rc = (gm_len > 0u) ? hdrgm_inject_encoded_into_target(gm_len, 0) : -18;
    }
    uint32_t p = 0u;
    s_toast_txt[0] = '\0';
    if (rc == 0) {
        str_app(s_toast_txt, &p, (uint32_t)sizeof(s_toast_txt), "已生成 ");
        str_app(s_toast_txt, &p, (uint32_t)sizeof(s_toast_txt), s_dst_name);
        str_app(s_toast_txt, &p, (uint32_t)sizeof(s_toast_txt), " (");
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
    uint32_t pend = s_q_head - s_q_tail;
    if (pend > 0u || s_bg_active) {
        str_app(buf, &p, max_len, " 队列:");
        str_app_u32(buf, &p, max_len, pend);
    } else if (s_last_rc < 0) {
        str_app(buf, &p, max_len, " err=");
        str_app_u32(buf, &p, max_len, (uint32_t)(-s_last_rc));
    } else if (s_gm_jpeg_len > 0u) {
        str_app(buf, &p, max_len, " GM:");
        str_app_u32(buf, &p, max_len, s_gm_jpeg_len >> 10);
        str_app(buf, &p, max_len, "K");
    }
}

/* ---- Deferred boot snapshot (ABI v3 fast-boot: ZERO sync SD I/O during on_register) ---- */
static void hdrgm_boot_snapshot_cb(void *ctx) {
    (void)ctx;
    if (s_deinit_flag || !s_enabled) return;
    if (s_last_seen_jpg[0] == '\0' && hdrgm_find_dcim_jpg(0) == 0) {
        str_cpy(s_last_seen_jpg, (uint32_t)sizeof(s_last_seen_jpg), s_best_jpg);
    }
}

/* ---- ABI v3 Lifecycle (on_register / on_config_ready / on_deinit) ---- */
static void hdrgm_on_deinit(const S5PluginCtx *ctx, s5_deinit_reason_t reason) {
    (void)ctx;
    s_deinit_flag = 1u;
    s_bg_stop     = 1u;
    s_enabled     = 0;
    if (s_photo_h != S5_PHOTO_INVALID_HANDLE && s_api && s_api->photo_unregister) {
        (void)s_api->photo_unregister(s_photo_h);
        s_photo_h = S5_PHOTO_INVALID_HANDLE;
    }
    if (reason != S5_DEINIT_POWER_OFF) {
        hdrgm_bg_wait_dormant();
        hdrgm_free_slab();
    }
}

static int hdrgm_on_register(const S5PluginCtx *ctx) {
    if (s5_plugin_bind_api(ctx, &s_api_store) != 0) return -1;
    const S5CoreApi *api = &s_api_store;
    s_api         = api;
    s_deinit_flag = 0u;
    s_boot_ready  = 0u;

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
    if (!api->photo_register || !api->ui_add_l1_tab || !api->ui_register_item) return -2;
    s_photo_h = api->photo_register(&photo_spec);
    if (s_photo_h == S5_PHOTO_INVALID_HANDLE) return -2;
    (void)api->photo_set_active(s_photo_h, 0);

    S5UiHandle tab = api->ui_add_l1_tab("HDR增益图", FOURCC_HDRGM);
    if (tab < 0) return -3;

    static const S5UiItemSpec it_en = {
        .plugin_fourcc = FOURCC_HDRGM, .item_id = 1u, .kind = S5_UI_TOGGLE,
        .flags = S5_UI_FLAG_PERSIST | S5_UI_FLAG_HIGHLIGHT_ON,
        .label = "启用 HDR 增益图",
        .ctx = &s_enabled, .get_val = ui_get_i32, .set_val = ui_set_enabled,
    };
    static const S5UiItemSpec it_auto = {
        .plugin_fourcc = FOURCC_HDRGM, .item_id = 6u, .kind = S5_UI_TOGGLE,
        .flags = S5_UI_FLAG_PERSIST | S5_UI_FLAG_HIGHLIGHT_ON,
        .label = "拍后自动注入",
        .ctx = &s_auto_inject, .get_val = ui_get_i32, .set_val = ui_set_auto_inject,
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
        .label = "手动注入最新照片",
        .on_action = ui_action_inject,
    };
    static const S5UiItemSpec it_st = {
        .plugin_fourcc = FOURCC_HDRGM, .item_id = 5u, .kind = S5_UI_INFO,
        .flags = S5_UI_FLAG_LIVE, .refresh_ms = 500u,
        .label = "运行状态",
        .format_val = ui_format_status,
    };

    if (api->ui_register_item(tab, &it_en)   < 0) return -4;
    if (api->ui_register_item(tab, &it_auto) < 0) return -9;
    if (api->ui_register_item(tab, &it_hr)   < 0) return -5;
    if (api->ui_register_item(tab, &it_flt)  < 0) return -6;
    if (api->ui_register_item(tab, &it_inj)  < 0) return -7;
    if (api->ui_register_item(tab, &it_st)   < 0) return -8;

    if (api->log_str)
        api->log_str("[hdrgm] ABI v3 ISO 21496-1 Gain Map HDR plugin registered\n");
    return 0;
}

static void hdrgm_on_config_ready(const S5PluginCtx *ctx) {
    (void)ctx;
    s_boot_ready = 1u;
    if (!s_enabled || s_deinit_flag) return;
    if (s_api && s_api->sched_post_deferred) {
        (void)s_api->sched_post_deferred(0u, S5_SCHED_PRIO_LOW, hdrgm_boot_snapshot_cb, 0);
    }
}

static const S5PluginDesc g_hdrgm_desc = {
    .magic           = S5_PLUGIN_DESC_MAGIC,
    .abi_major       = S5_PLUGIN_ABI_MAJOR,
    .name            = "hdrgm",
    .flags           = 0u,
    .on_register     = hdrgm_on_register,
    .on_config_ready = hdrgm_on_config_ready,
    .on_deinit       = hdrgm_on_deinit,
};

#ifndef S5_HOST_TEST
__attribute__((section(".text.s5_plugin_entry")))
#endif
const S5PluginDesc *s5_plugin_entry(void) {
    return &g_hdrgm_desc;
}
