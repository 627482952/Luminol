/* S5_ALLOW_NEON */
/* High-Precision 17^3 Direct-YCbCr SOOC JPEG LUT Plugin (lut17.s5p)
 *
 * Key upgrades over legacy 9^3 6-bit 0xBEEF JPEG baking:
 *   1. True 17^3 (4,913-node) full 8-bit Direct-YCbCr->YCbCr tetrahedral interpolation
 *      (exact bit-accurate identity across 0..255, neutral chroma 128 on grid node 8).
 *   2. ARMv7-A NEON SIMD 16-pixel branchless tetrahedral kernel (hardware-verified 15/15
 *      PASS on real DC-S5 Cortex-A7 VFPv4-D32 + RTOS full D0..D31 context save) +
 *      4.8 KB L1-resident Y-only odd-pixel LUT + per-row L1 D-Cache streaming + PLD prefetch.
 *   3. Optional 2x2 Bayer ordered spatial dithering on the 4-bit tetrahedral remainder
 *      (eliminates 8-bit banding in smooth skies & skin tones, zero noise on flat areas).
 *   4. Zero-overhead LUT strength blending (0..100%) pre-baked into both 17^3 JPEG LUT
 *      and 9^3 0xBEEF Live View ISP table (works for ALL built-in presets & SD .S5L slots!).
 *   5. Direct CDU Hardware JPEG Encoder hooks (03_program @ 0x06890D38 & 0x0677A6E6) with
 *      Pass-2 rate-control deduplication (zero double-baking, zero 07_postboot3 touches).
 */
#include <stddef.h>
#include "s5_plugin_abi.h"
#include "s5_prof.h"
#include <arm_neon.h>

/* Verified Panasonic DC-S5 (MC801 V2.9) CDU Hardware JPEG Encoder hooks:
 * Real hardware testing (D:\LUT17.LOG) confirmed 100% of still-photo JPEG encodes
 * (6000x4000 main JPG, 1620x1080 RAW preview, 1920x1280 MPF preview, 160x120 EXIF thumb)
 * go through 03_program @ 0x068243C0 via Site B (0x06890D38) in Bank 0 cached DRAM.
 * We hook ONLY the two static 03_program first-pass call sites (zero 07_postboot3 touches
 * so Playback mode switching is 100% untouched!):
 *   - Site A: 0x0677A6E6 (03_program Low-VA, DSC Still JPEG Encoder A, Pass 1)
 *   - Site B: 0x06890D38 (03_program Low-VA, DSC Still JPEG Encoder B, Pass 1)
 *
 * Verified MC801 MMU DRAM table (03_program @ 0x06FF11B0):
 *   Bank 0: phys 0x00000000..0x3FFFFFFF -> cached 0x00000000..0x3FFFFFFF, uncached +0x80000000
 *   Bank 1: phys 0x40000000..0x7FFFFFFF -> cached UNMAPPED (0xDEAD),       uncached +0x80000000
 */
#define VA_CDU_ENC_CALL_A      0x0677A6E6u /* BL 0x068243C0 (F0A9 FE6B) */
#define VA_CDU_ENC_CALL_B      0x06890D38u /* BL 0x068243C0 (F793 FB42) */
#define VA_DAG_BUILD_NORMAL    0x065406CAu /* BL 0x0653F322 inside 0x0654065E (still DAG builder A) */
#define VA_DAG_BUILD_ALT       0x065406A4u /* BL 0x0653FD8C inside 0x0654065E (still DAG builder D) */
#define VA_LV_HLG_GATE_CALL    0x066AE702u /* BL 0x066A2034 (Live View HLG gate inside 0x066AE6EC) */
#define VA_LV_STYLE_GATE_CALL  0x066AE7C4u /* BL 0x066A07F4 (Live View V-Log style gate inside 0x066AE6EC) */
#define VA_LV_LUT_APPLY_CALL   0x066AE7DCu /* BL 0x066AE6BC (Sole lv_lut_apply callsite inside 0x066AE6EC) */
#define FN_LV_LUT_APPLY        0x066AE6BDu /* Thumb |1 */

#define ADDR_PHOTO_STYLE       0x08CC1864u
#define ADDR_LUT_SLOT_U8       0x08CC576Au
#define ADDR_LCD_VA_EN_U8      0x08CC576Bu
#define ADDR_HDMI_VA_EN_U8     0x08CC576Cu
#define ADDR_LCD_VA_TYPE       0x08BDC310u
#define ADDR_HDMI_VA_TYPE      0x08BDC314u
#define ADDR_LUT_SLOT_U32      0x08BDC330u
#define ADDR_LUT_SLOT_HDMI_U32 0x08BDC334u
#define ADDR_LUT_SLOT_PTRS     0x08A9D47Cu
#define ADDR_LUT_FORCE_DIRTY   0x08A9D471u
#define ADDR_LV_DISP_MODE      0x08AA0CA7u /* 0x08AA0C90 + 0x17: 2 = Playback, !=2 = Live View/Rec */
#define ADDR_LCD_LUT_TYPE_ST   0x08AA0CB4u /* 0x08AA0C90 + 0x24: cached LCD VA type */
#define ADDR_LCD_LUT_DIRTY     0x08AA0CB6u /* 0x08AA0C90 + 0x26: LCD VA dirty flag */
#define ADDR_HDMI_LUT_TYPE_ST  0x08AA0CB7u /* 0x08AA0C90 + 0x27: cached HDMI VA type */
#define ADDR_HDMI_LUT_DIRTY    0x08AA0CB9u /* 0x08AA0C90 + 0x29: HDMI VA dirty flag */
#define ADDR_LV_SUPPRESS       0x08AA45B5u /* 0x08AA45A4 + 0x11: read by 0x066B40B6; !=0 skips AVIO_ViewAssistSet */
#define ADDR_LIVE_CLOCK        0x08AA047Au /* Verified 0x06795EBE: u16 yr, u8 mon,day,hr,min,sec */

/* Verified Panasonic DC-S5 (MC801 V2.9) 3-Core SMP uITRON RTOS addresses (03_program.bin) */
#define ADDR_RTOS_MAX_TID      0x08AA7FD4u /* Max valid task ID (0 in single-core QEMU) */
#define ADDR_RTOS_TCB_TBL      0x08E15798u /* TCB pointer table [tid - 1] */
#define FN_CRE_TSK             0x063BF4ADu /* int32_t cre_tsk(int32_t tid, const S5Ctsk *) */
#define FN_SET_TSK_AFFINITY    0x06479F67u /* int32_t set_tsk_affinity(int32_t tid, uint32_t mask) */
#define FN_STA_TSK             0x0647ED1Du /* int32_t sta_tsk(int32_t tid, uint32_t stacd) */
#define FN_WUP_TSK             0x0674E755u /* int32_t wup_tsk(int32_t tid) */
#define FN_TSLP_TSK            0x066F2485u /* int32_t tslp_tsk(int32_t tmout_ms; -1=TMO_FEVR) */
#define FN_GET_PRI             0x0675B789u /* int32_t get_pri(int32_t tid, uint32_t *p_pri) */
#define FN_TER_TSK             0x0658E419u /* int32_t ter_tsk(int32_t tid) — fallback shutdown */

#define FOURCC_LUT17           0x3731544Cu /* "LT17" */

/* S5L1 binary container layout (17^3 = 22,660 B, 33^3 = 146,756 B, 32B-aligned blocks) */
#define S5L_MAGIC              0x314C3553u /* "S5L1" */
#define S5L_VERSION            1u
#define S5L_FLAG_BEEF9         0x01u
#define S5L_FLAG_YCBCR17       0x02u
#define S5L_FLAG_YCBCR33       0x04u
#define S5L_HEADER_SIZE        64u
#define S5L_BEEF9_WORDS        1472u       /* 2,944 B (32B aligned) */
#define S5L_YCBCR17_NODES      (17u * 17u * 17u) /* 4,913  (19,652 B) */
#define S5L_YCBCR33_NODES      (33u * 33u * 33u) /* 35,937 (143,748 B) */
#define S5L17_TOTAL_SIZE       (S5L_HEADER_SIZE + S5L_BEEF9_WORDS * 2u + S5L_YCBCR17_NODES * 4u)
#define S5L33_TOTAL_SIZE       (S5L_HEADER_SIZE + S5L_BEEF9_WORDS * 2u + S5L_YCBCR33_NODES * 4u)

#define MODE_OFF               0
#define MAX_SD_LUTS            256u
#define AUTO_SCAN_MAX          100u
#define AUTO_SCAN_MISS_LIMIT   3u
#define AUTO_SCAN_EMPTY_LIMIT  2u

typedef struct {
    char    fname[13];   /* Strict FAT32 8.3 filename (e.g. "001.S5L" / "KODAK23.S5L") */
    uint8_t drv;         /* 0='A', 1='B' */
    uint8_t grid;        /* 17 or 33 */
    char    title[24];   /* Display title from S5L1 header */
} S5LutEntry;

typedef struct {
    uint32_t magic;
    uint32_t version;
    uint32_t flags;
    uint32_t crc32;
    char     title[24];
    uint8_t  reserved[24];
} S5LHeader;

typedef struct {
    S5LHeader hdr;
    uint16_t  beef9[S5L_BEEF9_WORDS];      /* +0x0040 (2,944 B, 32B aligned) */
    uint32_t  ycbcr[S5L_YCBCR33_NODES];    /* +0x0BC0 (143,748 B, holds 17^3 or 33^3 in-place!) */
    uint8_t   tail_pad64[60];              /* Pad total size to 146,816 B (64B D-Cache line aligned) */
} S5LLoadBuf;

typedef uint32_t (*cdu_enc_fn)(void *param);
typedef void     (*dag_build_fn)(void *ctx, uint32_t *out_count);
typedef int      (*lv_style_fn)(uint32_t style);
typedef void     (*lv_lut_apply_fn)(uint32_t slot, uint32_t lcd_en, uint32_t hdmi_en);

typedef struct {
    uint32_t tskatr;  /* 0 = TA_HLNG (dormant C task, verified < 4 @ 0x063BF4EA) */
    uint32_t exinf;   /* worker index passed on start */
    void    *task;    /* Thumb entry (|1) */
    uint32_t itskpri; /* 1..511 (lower = higher priority) */
    uint32_t stksz;   /* >= 0xC8 bytes */
    void    *stk;     /* static .bss stack (skips kernel heap malloc @ 0x063BF456) */
} S5Ctsk;

typedef int32_t (*rtos_cre_tsk_fn)(int32_t tid, const S5Ctsk *pk_ctsk);
typedef int32_t (*rtos_set_aff_fn)(int32_t tid, uint32_t cpu_mask);
typedef int32_t (*rtos_sta_tsk_fn)(int32_t tid, uint32_t stacd);
typedef int32_t (*rtos_wup_tsk_fn)(int32_t tid);
typedef int32_t (*rtos_tslp_tsk_fn)(int32_t tmout_ms);
typedef int32_t (*rtos_get_pri_fn)(int32_t tid, uint32_t *p_pri);
typedef int32_t (*rtos_ter_tsk_fn)(int32_t tid);

#define DIAG_RING_MAX 16u

typedef struct {
    uint8_t  site;      /* 'A' or 'B' */
    uint8_t  ch;
    uint8_t  status;    /* 0=OK(baked), 1=off, 2=style, 3=packed/sz, 4=addr, 5=dup, 6=partial, 7=est_skip */
    uint8_t  fmt_48;    /* 0=4:2:0, !=0=4:2:2 */
    uint16_t w;
    uint16_t h;
    uint16_t ys;
    uint16_t cs;
    uint32_t y_addr;
    uint32_t c_addr;
    uint32_t y_va;
    uint8_t  packed;
    uint8_t  fmt_44;
    uint8_t  grid;      /* 0=stamp-only, 17=17^3, 33=33^3 */
    uint8_t  cached;
    uint32_t y_sample;  /* first 4 bytes of Y plane */
    uint32_t c_sample;  /* first 4 bytes of C plane */
    uint32_t dt_ms;     /* RTOS 1ms wall-clock duration for this encode pass */
} Lut17DiagRec;

enum {
    PROF_PH_INV  = 0u,
    PROF_PH_PIX  = 1u,
    PROF_PH_CLN  = 2u,
    PROF_PH_WAIT = 3u,
    PROF_PH_STMP = 4u,
    PROF_PH_CNT  = 5u,
};

typedef struct {
    uint32_t y_va;
    uint32_t c_va;
    uint32_t w;
    uint32_t h;
    uint32_t ys;
    uint32_t cs;
    int      y_cached;
    int      c_cached;
    int      use_dith;
    uint32_t dith_mul;              /* 2x2 Bayer physical row parity: (row * dith_mul + dith_add) & 1 */
    uint32_t dith_add;
    uint8_t  grid;                  /* 17 or 33 */
    volatile uint32_t running;      /* 1 while strips are open for workers */
    volatile uint32_t shutdown;     /* 1 during hot-unload/deinit -> workers return to DORMANT */
    volatile uint32_t alive_mask;   /* bit0=worker0, bit1=worker1 inside smp_worker_entry */
    volatile uint32_t next_row;     /* dynamic 16-row work-stealing cursor */
    volatile uint32_t active_mask;  /* bit0=worker0, bit1=worker1 active in strip */
    volatile uint32_t rows_done[3]; /* 0=main, 1=worker0, 2=worker1 */
    volatile uint32_t w_core[2];    /* actual MPIDR core IDs */
} S5LutJob;

/* ============================================================================
 * Persistent Static State (.bss — keeps RTOS stack tiny & hook next slots valid)
 * ============================================================================ */
static const S5CoreApi *s_api           = 0;
static cdu_enc_fn       s_next_cdu_a    = 0;
static cdu_enc_fn       s_next_cdu_b    = 0;
static dag_build_fn     s_next_dag_norm = 0;
static dag_build_fn     s_next_dag_alt  = 0;
static lv_style_fn      s_next_hlg      = 0;
static lv_style_fn      s_next_style    = 0;
static lv_lut_apply_fn  s_next_lv_apply = 0;
static S5HookId         s_id_cdu_a      = S5_HOOK_INVALID_ID;
static S5HookId         s_id_cdu_b      = S5_HOOK_INVALID_ID;
static S5HookId         s_id_dag_norm   = S5_HOOK_INVALID_ID;
static S5HookId         s_id_dag_alt    = S5_HOOK_INVALID_ID;
static S5HookId         s_id_hlg        = S5_HOOK_INVALID_ID;
static S5HookId         s_id_style      = S5_HOOK_INVALID_ID;
static S5HookId         s_id_lv_apply   = S5_HOOK_INVALID_ID;

/* Managed DRAM heap buffer for active 17^3 / 33^3 LUT (146.8 KB allocated lazily via api->heap_alloc
 * so lut17.s5p shrinks from 204 KB -> ~57 KB in RWX Arena, and consumes 0 B when no .S5L is loaded!) */
static S5LLoadBuf      *s_lut_buf     = 0;
static S5LHeader        s_scan_hdr    __attribute__((aligned(64)));
static uint16_t         s_beef_act[S5L_BEEF9_WORDS]   __attribute__((aligned(64)));
static uint8_t          s_lut17_y[S5L_YCBCR17_NODES]  __attribute__((aligned(64)));
static uint32_t         s_w_stk[2][1024]              __attribute__((aligned(64)));
static char             s_log_buf[4096] __attribute__((aligned(64)));
static S5LutEntry       s_catalog[MAX_SD_LUTS];
static uint32_t         s_catalog_cnt = 0u;
static volatile uint32_t s_cdu_busy   = 0u;

/* User-configurable settings (auto-persisted via DevKit UI KV) */
static int32_t          s_enabled     = 1;
static int32_t          s_mode        = 1;   /* 0=OFF, 1..s_catalog_cnt = active SD LUT */
static int32_t          s_strength    = 100; /* 0..100% */
static int32_t          s_dither      = 1;   /* 2x2 Bayer ordered dithering */
static int32_t          s_all_styles  = 1;   /* 1=all photo styles, 0=V-Log & Custom 1..10 only */
static int32_t          s_lv_sync     = 0;   /* Optional Live View ISP 0xBEEF sync (default OFF) */
static int32_t          s_stamp_fmt   = 0;   /* 0=OFF, 1..6 = Retro Quartz Red Date Stamp format */
static int32_t          s_stamp_size  = 1;   /* 0=Small, 1=Medium(default), 2=Large */
static int32_t          s_smp_en      = 1;   /* 3-Core SMP multi-threading (toggleable for A/B) */

/* Runtime telemetry & Pass-2 rate-control deduplication */
static uint8_t          s_lut_ready        = 0u;
static uint8_t          s_lut_grid         = 17u; /* 17 or 33 */
static uint8_t          s_beef_ready       = 0u;
static uint8_t          s_sd_err           = 0u;  /* 0=ok, 1=open fail, 2=hdr/size bad, 3=crc bad */
static uint8_t          s_loaded_drv       = 0u;  /* 0='A', 1='B' */
static uint8_t          s_lv_applied         = 0u; /* 1 while lut17 owns hardware Live View LUT Slot 1 */
static uint8_t          s_lv_pending_dirty   = 0u; /* 1 when new s_beef_act awaits non-suppressed LV apply */
static uint8_t          s_lv_pending_disable = 0u; /* 1 when deferred disable awaits suppression clear */
static uint8_t          s_lv_boot_sync       = 1u; /* 1 until first live-view 0x066AE6EC confirms HW sync */
static uint32_t         s_saved_slot1      = 0u;
static uint32_t         s_lv_apply_hits    = 0u;
static uint32_t         s_lv_defer_hits    = 0u;
static uint32_t         s_calls_a     = 0u;
static uint32_t         s_calls_b     = 0u;
static uint32_t         s_jpg_hits    = 0u;
static uint32_t         s_dag_ser_hits = 0u;
static uint32_t         s_last_skip   = 0u; /* 0=none/ok, 1=off, 2=style, 3=fmt/size, 4=addr, 5=dup, 7=est_skip */
static uint32_t         s_last_w      = 0u;
static uint32_t         s_last_h      = 0u;
/* 8-slot LRU history of recently baked Y/C buffers across BOTH CDU channels (CH 0/1, up to 4
 * queued jobs/channel in 0x06716660). Never wiped by unrelated 160x120 EXIF thumbnails or MPF
 * previews, so burst interleaving & rate-control retries NEVER lose their Pass-1 record! */
#define CDU_PREV_SLOTS 8u
typedef struct {
    uint32_t y_va;
    uint32_t c_va;
    uint32_t w;
    uint32_t h;
    uint32_t baked_h;
    uint32_t ys;
    uint32_t cs;
    uint32_t row0_fp;
    uint32_t cfg_gen;
    uint32_t seq;
    uint8_t  is_est;
    uint8_t  baked_step; /* 1=full frame baked, 2..8=decimated phase-0 rows baked */
} CduPrevState;
static CduPrevState     s_prev[CDU_PREV_SLOTS];
static uint32_t         s_prev_seq    = 0u;
static uint32_t         s_cfg_gen     = 1u;
static volatile uint32_t s_cdu_lock_next = 0u;
static volatile uint32_t s_cdu_lock_now  = 0u;
static char             s_active_title[24];

/* Lock-free in-RAM diagnostic ring & hardware micro-profiler (flushed ONLY on UI click) */
static Lut17DiagRec     s_diag_ring[DIAG_RING_MAX];
static uint32_t         s_diag_wr     = 0u;
static S5ProfSession    s_prof;

/* 3-Core SMP dynamic 16-row work-stealing pool state */
static S5LutJob         s_job         __attribute__((aligned(64)));
static uint8_t          s_smp_state   = 0u; /* 0=uninit, 1=ready(3-core), 2=disabled/unavailable */
static uint8_t          s_smp_workers = 0u; /* count of active worker threads (0..2) */
static int32_t          s_w_tid[2]    = { 0, 0 };
static uint32_t         s_w_aff[2]    = { 0u, 0u };
static uint32_t         s_w_pri       = 0u;
static int32_t          s_w_rc[6]     = { 0, 0, 0, 0, 0, 0 }; /* cre0,aff0,sta0,cre1,aff1,sta1 */

/* ============================================================================
 * Small Zero-Dependency Helpers (Strict Alignment Safe)
 * ============================================================================ */

static inline uint8_t clamp_u8(int32_t v) {
    uint32_t out;
    __asm__("usat %0, #8, %1" : "=r"(out) : "r"(v));
    return (uint8_t)out;
}

static inline uint32_t get32_le(const unsigned char *p) {
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) |
           ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

static void str_copy(char *dst, const char *src, uint32_t cap) {
    if (cap == 0u) return;
    uint32_t i = 0u;
    while (src[i] && i + 1u < cap) {
        dst[i] = src[i];
        ++i;
    }
    dst[i] = '\0';
}

static void str_append(char *dst, uint32_t *pos, uint32_t cap, const char *s) {
    while (*s && *pos + 1u < cap)
        dst[(*pos)++] = *s++;
    dst[*pos] = '\0';
}

static void str_append_u32(char *dst, uint32_t *pos, uint32_t cap, uint32_t v) {
    char tmp[12];
    uint32_t n = 0u;
    if (v == 0u) {
        if (*pos + 1u < cap) dst[(*pos)++] = '0';
        dst[*pos] = '\0';
        return;
    }
    while (v > 0u && n < sizeof(tmp)) {
        tmp[n++] = (char)('0' + (v % 10u));
        v /= 10u;
    }
    while (n > 0u && *pos + 1u < cap)
        dst[(*pos)++] = tmp[--n];
    dst[*pos] = '\0';
}

static void str_append_i32(char *dst, uint32_t *pos, uint32_t cap, int32_t v) {
    if (v < 0) {
        if (*pos + 1u < cap) dst[(*pos)++] = '-';
        dst[*pos] = '\0';
        str_append_u32(dst, pos, cap, (uint32_t)(-(v + 1)) + 1u);
    } else {
        str_append_u32(dst, pos, cap, (uint32_t)v);
    }
}

/* Compact IEEE 802.3 CRC32 (nibble-table, 64 B rodata, zero stack overhead) */
static uint32_t calc_crc32(const uint8_t *data, uint32_t len) {
    static const uint32_t LUT[16] = {
        0x00000000u, 0x1DB71064u, 0x3B6E20C8u, 0x26D930ACu,
        0x76DC4190u, 0x6B6B51F4u, 0x4DB26158u, 0x5005713Cu,
        0xEDB88320u, 0xF00F9344u, 0xD6D6A3E8u, 0xCB61B38Cu,
        0x9B64C2B0u, 0x86D3D2D4u, 0xA00AE278u, 0xBDBDF21Cu,
    };
    uint32_t crc = 0xFFFFFFFFu;
    for (uint32_t i = 0u; i < len; ++i) {
        crc ^= data[i];
        crc = (crc >> 4) ^ LUT[crc & 0xFu];
        crc = (crc >> 4) ^ LUT[crc & 0xFu];
    }
    return ~crc;
}

static void str_append_hex32(char *dst, uint32_t *pos, uint32_t cap, uint32_t v) {
    static const char HEX[] = "0123456789ABCDEF";
    for (int sh = 28; sh >= 0; sh -= 4) {
        if (*pos + 1u < cap)
            dst[(*pos)++] = HEX[(v >> sh) & 0xFu];
    }
    dst[*pos] = '\0';
}

/* Translate CDU hardware DMA/phys or VA address to CPU-accessible VA using
 * verified MC801 kernel MMU table @ 0x06FF11B0:
 *   Bank 0: phys 0x00000000..0x3FFFFFFF -> cached 0x00000000..0x3FFFFFFF, uncached +0x80000000
 *   Bank 1: phys 0x40000000..0x7FFFFFFF -> cached UNMAPPED,               uncached +0x80000000
 * Excludes < 0x06000000 (vectors/OS/MMIO) for strict safety. */
static uint32_t cdu_addr_to_cpu_va(uint32_t addr, uint32_t bytes, int *out_cached) {
    if (bytes == 0u || bytes > 64u * 1024u * 1024u || (addr & 31u))
        return 0u;
    if (addr >= 0x06000000u && addr < 0x40000000u && addr <= 0x40000000u - bytes) {
        *out_cached = 1;
        return addr;
    }
    if (addr >= 0x40000000u && addr < 0x80000000u && addr <= 0x80000000u - bytes) {
        *out_cached = 0;
        return addr + 0x80000000u;
    }
    if (addr >= 0x86000000u && addr < 0xC0000000u && addr <= 0xC0000000u - bytes) {
        *out_cached = 1;
        return addr - 0x80000000u;
    }
    if (addr >= 0xC0000000u && addr <= 0xFFFFFFFFu - bytes) {
        *out_cached = 0;
        return addr;
    }
    return 0u;
}

/* ============================================================================
 * 9^3 0xBEEF Live View ISP Packer + 17^3 Strength Blender (Pure Integer)
 * ============================================================================ */

/* Verified Panasonic DC-S5 V2.9 (MC801) 0x06E39EB4 9^3 octant slot map */
static const uint16_t BEEF9_SLOT_OFF[729] = {
    0, 125, 1, 126, 2, 127, 3, 128, 96, 405, 505, 406, 506, 407, 507, 408,
    508, 485, 16, 141, 17, 142, 18, 143, 19, 144, 100, 421, 521, 422, 522, 423,
    523, 424, 524, 489, 32, 157, 33, 158, 34, 159, 35, 160, 104, 437, 537, 438,
    538, 439, 539, 440, 540, 493, 48, 173, 49, 174, 50, 175, 51, 176, 108, 453,
    553, 454, 554, 455, 555, 456, 556, 497, 64, 189, 65, 190, 66, 191, 67, 192,
    116, 225, 325, 226, 326, 227, 327, 228, 328, 305, 585, 665, 586, 666, 587, 667,
    588, 668, 649, 241, 341, 242, 342, 243, 343, 244, 344, 309, 601, 681, 602, 682,
    603, 683, 604, 684, 653, 257, 357, 258, 358, 259, 359, 260, 360, 313, 617, 697,
    618, 698, 619, 699, 620, 700, 657, 273, 373, 274, 374, 275, 375, 276, 376, 317,
    633, 713, 634, 714, 635, 715, 636, 716, 661, 289, 389, 290, 390, 291, 391, 292,
    392, 321, 4, 129, 5, 130, 6, 131, 7, 132, 97, 409, 509, 410, 510, 411,
    511, 412, 512, 486, 20, 145, 21, 146, 22, 147, 23, 148, 101, 425, 525, 426,
    526, 427, 527, 428, 528, 490, 36, 161, 37, 162, 38, 163, 39, 164, 105, 441,
    541, 442, 542, 443, 543, 444, 544, 494, 52, 177, 53, 178, 54, 179, 55, 180,
    109, 457, 557, 458, 558, 459, 559, 460, 560, 498, 68, 193, 69, 194, 70, 195,
    71, 196, 117, 229, 329, 230, 330, 231, 331, 232, 332, 306, 589, 669, 590, 670,
    591, 671, 592, 672, 650, 245, 345, 246, 346, 247, 347, 248, 348, 310, 605, 685,
    606, 686, 607, 687, 608, 688, 654, 261, 361, 262, 362, 263, 363, 264, 364, 314,
    621, 701, 622, 702, 623, 703, 624, 704, 658, 277, 377, 278, 378, 279, 379, 280,
    380, 318, 637, 717, 638, 718, 639, 719, 640, 720, 662, 293, 393, 294, 394, 295,
    395, 296, 396, 322, 8, 133, 9, 134, 10, 135, 11, 136, 98, 413, 513, 414,
    514, 415, 515, 416, 516, 487, 24, 149, 25, 150, 26, 151, 27, 152, 102, 429,
    529, 430, 530, 431, 531, 432, 532, 491, 40, 165, 41, 166, 42, 167, 43, 168,
    106, 445, 545, 446, 546, 447, 547, 448, 548, 495, 56, 181, 57, 182, 58, 183,
    59, 184, 110, 461, 561, 462, 562, 463, 563, 464, 564, 499, 72, 197, 73, 198,
    74, 199, 75, 200, 118, 233, 333, 234, 334, 235, 335, 236, 336, 307, 593, 673,
    594, 674, 595, 675, 596, 676, 651, 249, 349, 250, 350, 251, 351, 252, 352, 311,
    609, 689, 610, 690, 611, 691, 612, 692, 655, 265, 365, 266, 366, 267, 367, 268,
    368, 315, 625, 705, 626, 706, 627, 707, 628, 708, 659, 281, 381, 282, 382, 283,
    383, 284, 384, 319, 641, 721, 642, 722, 643, 723, 644, 724, 663, 297, 397, 298,
    398, 299, 399, 300, 400, 323, 12, 137, 13, 138, 14, 139, 15, 140, 99, 417,
    517, 418, 518, 419, 519, 420, 520, 488, 28, 153, 29, 154, 30, 155, 31, 156,
    103, 433, 533, 434, 534, 435, 535, 436, 536, 492, 44, 169, 45, 170, 46, 171,
    47, 172, 107, 449, 549, 450, 550, 451, 551, 452, 552, 496, 60, 185, 61, 186,
    62, 187, 63, 188, 111, 465, 565, 466, 566, 467, 567, 468, 568, 500, 76, 201,
    77, 202, 78, 203, 79, 204, 119, 237, 337, 238, 338, 239, 339, 240, 340, 308,
    597, 677, 598, 678, 599, 679, 600, 680, 652, 253, 353, 254, 354, 255, 355, 256,
    356, 312, 613, 693, 614, 694, 615, 695, 616, 696, 656, 269, 369, 270, 370, 271,
    371, 272, 372, 316, 629, 709, 630, 710, 631, 711, 632, 712, 660, 285, 385, 286,
    386, 287, 387, 288, 388, 320, 645, 725, 646, 726, 647, 727, 648, 728, 664, 301,
    401, 302, 402, 303, 403, 304, 404, 324, 80, 205, 81, 206, 82, 207, 83, 208,
    120, 469, 569, 470, 570, 471, 571, 472, 572, 501, 84, 209, 85, 210, 86, 211,
    87, 212, 121, 473, 573, 474, 574, 475, 575, 476, 576, 502, 88, 213, 89, 214,
    90, 215, 91, 216, 122, 477, 577, 478, 578, 479, 579, 480, 580, 503, 92, 217,
    93, 218, 94, 219, 95, 220, 123, 481, 581, 482, 582, 483, 583, 484, 584, 504,
    112, 221, 113, 222, 114, 223, 115, 224, 124
};

/* Pack active 9^3 0xBEEF ISP Live View table from s_lut_buf->beef9 (100% strength)
 * or dynamically re-baked from s_lut_buf->ycbcr (17^3 or 33^3 at <100% strength).
 * Keeps s_beef_act[0..1] == {0xBEEF, 1} intact throughout rebuilds to avoid any transient
 * invalid-header window if AVIO refreshes on another core, and cleans D-Cache before publishing. */
static void rebuild_beef9_active(void) {
    if (!s_lut_ready || !s_lut_buf) {
        s_beef_ready = 0u;
        return;
    }

    /* Fast path: SD .S5L with pre-baked float64 0xBEEF at 100% strength */
    if (s_mode >= 1 && s_strength == 100 &&
        (s_lut_buf->hdr.flags & S5L_FLAG_BEEF9) != 0u &&
        s_lut_buf->beef9[0] == 0xBEEFu && s_lut_buf->beef9[1] == 1u) {
        for (uint32_t i = 2u; i < S5L_BEEF9_WORDS; ++i)
            s_beef_act[i] = s_lut_buf->beef9[i];
        s_beef_act[0] = 0xBEEFu;
        s_beef_act[1] = 1u;
        __asm__ volatile("dmb sy" ::: "memory");
        if (s_api && s_api->dcache_clean)
            s_api->dcache_clean((uint32_t)(uintptr_t)&s_beef_act[0], S5L_BEEF9_WORDS * 2u);
        s_lv_pending_dirty = 1u;
        s_beef_ready = 1u;
        return;
    }

    /* Universal path: bake 9^3 0xBEEF directly from active 17^3 or 33^3 s_lut_buf->ycbcr */
    for (uint32_t i = 2u + 729u * 2u; i < S5L_BEEF9_WORDS; ++i)
        s_beef_act[i] = 0u;

    const int is33     = (s_lut_grid == 33u);
    const uint32_t scb = is33 ? 33u : 17u;
    const uint32_t scr = is33 ? 1089u : 289u;
    const uint32_t sdg = scr + scb + 1u;
    const uint32_t sh  = is33 ? 3u : 4u;
    const uint32_t msk = is33 ? 7u : 15u;
    const uint32_t thr = is33 ? 252u : 248u;
    const uint32_t scl = is33 ? 8u : 16u;
    const uint32_t rnd = is33 ? 4u : 8u;

    for (uint32_t bi = 0u; bi < 9u; ++bi) {
        int32_t b = (int32_t)((bi == 8u) ? 255u : (bi << 5));
        for (uint32_t gi = 0u; gi < 9u; ++gi) {
            int32_t g = (int32_t)((gi == 8u) ? 255u : (gi << 5));
            for (uint32_t ri = 0u; ri < 9u; ++ri) {
                int32_t r = (int32_t)((ri == 8u) ? 255u : (ri << 5));
                uint32_t y_u  = (uint32_t)clamp_u8((77 * r + 150 * g + 29 * b + 128) >> 8);
                uint32_t cb_u = (uint32_t)clamp_u8(((-43 * r - 85 * g + 128 * b + 128) >> 8) + 128);
                uint32_t cr_u = (uint32_t)clamp_u8(((128 * r - 107 * g - 21 * b + 128) >> 8) + 128);

                const uint32_t *p = s_lut_buf->ycbcr + (cr_u >> sh) * scr + (cb_u >> sh) * scb + (y_u >> sh);
                uint32_t yw  = (y_u  & msk) + (y_u  >= thr ? 1u : 0u);
                uint32_t cbw = (cb_u & msk) + (cb_u >= thr ? 1u : 0u);
                uint32_t crw = (cr_u & msk) + (cr_u >= thr ? 1u : 0u);
                uint32_t v0 = p[0], v3 = p[sdg], v1, v2, w1, w2, w3;
                if (cbw >= crw) {
                    if (yw >= cbw)      { v1 = p[1];   v2 = p[scb + 1u]; w1 = yw;  w2 = cbw; w3 = crw; }
                    else if (yw >= crw) { v1 = p[scb]; v2 = p[scb + 1u]; w1 = cbw; w2 = yw;  w3 = crw; }
                    else                { v1 = p[scb]; v2 = p[scr + scb]; w1 = cbw; w2 = crw; w3 = yw;  }
                } else {
                    if (yw >= crw)      { v1 = p[1];   v2 = p[scr + 1u]; w1 = yw;  w2 = crw; w3 = cbw; }
                    else if (yw >= cbw) { v1 = p[scr]; v2 = p[scr + 1u]; w1 = crw; w2 = yw;  w3 = cbw; }
                    else                { v1 = p[scr]; v2 = p[scr + scb]; w1 = crw; w2 = cbw; w3 = yw;  }
                }
                uint32_t k0 = scl - w1, k1 = w1 - w2, k2 = w2 - w3, k3 = w3;
                uint32_t ycr = (v0 & 0x00FF00FFu) * k0 + (v1 & 0x00FF00FFu) * k1 +
                               (v2 & 0x00FF00FFu) * k2 + (v3 & 0x00FF00FFu) * k3 + (rnd | (rnd << 16));
                uint32_t cbv = ((v0 >> 8) & 0xFFu) * k0 + ((v1 >> 8) & 0xFFu) * k1 +
                               ((v2 >> 8) & 0xFFu) * k2 + ((v3 >> 8) & 0xFFu) * k3 + rnd;

                int32_t yo  = (int32_t)((ycr >> sh) & 0xFFu);
                int32_t cbo = (int32_t)((cbv >> sh) & 0xFFu) - 128;
                int32_t cro = (int32_t)((ycr >> (16u + sh)) & 0xFFu) - 128;

                uint32_t ro = (uint32_t)clamp_u8(yo + ((359 * cro + 128) >> 8));
                uint32_t go = (uint32_t)clamp_u8(yo - ((88 * cbo + 183 * cro + 128) >> 8));
                uint32_t bo = (uint32_t)clamp_u8(yo + ((454 * cbo + 128) >> 8));

                uint32_t r6 = (ro * 63u + 127u) / 255u;
                uint32_t g6 = (go * 63u + 127u) / 255u;
                uint32_t b6 = (bo * 63u + 127u) / 255u;
                uint32_t slot = BEEF9_SLOT_OFF[bi * 81u + gi * 9u + ri];
                s_beef_act[2u + slot * 2u]      = (uint16_t)((r6 & 0x3Fu) | ((b6 & 0x3Fu) << 6) | ((g6 & 0x0Fu) << 12));
                s_beef_act[2u + slot * 2u + 1u] = (uint16_t)((g6 >> 4) & 0x03u);
            }
        }
    }
    s_beef_act[0] = 0xBEEFu;
    s_beef_act[1] = 1u;
    __asm__ volatile("dmb sy" ::: "memory");
    if (s_api && s_api->dcache_clean)
        s_api->dcache_clean((uint32_t)(uintptr_t)&s_beef_act[0], S5L_BEEF9_WORDS * 2u);
    s_lv_pending_dirty = 1u;
    s_beef_ready = 1u;
}

/* Blend s_lut_buf.ycbcr IN-PLACE with exact identity according to s_strength (0..100%).
 * Supports both 17^3 (also populates 4.8 KB L1-hot s_lut17_y) and 33^3! */
static void rebuild_active_lut(void) {
    if (!s_lut_ready || !s_lut_buf) {
        s_beef_ready = 0u;
        return;
    }

    int32_t pct = s_strength;
    if (pct < 0) pct = 0;
    if (pct > 100) pct = 100;

    const uint32_t grid = (s_lut_grid == 33u) ? 33u : 17u;
    const uint32_t sh   = (grid == 33u) ? 3u : 4u;

    if (pct == 100) {
        if (grid == 17u) {
            for (uint32_t i = 0u; i < S5L_YCBCR17_NODES; ++i)
                s_lut17_y[i] = (uint8_t)(s_lut_buf->ycbcr[i] & 0xFFu);
        }
        rebuild_beef9_active();
        return;
    }

    uint32_t alpha = (uint32_t)((pct * 256 + 50) / 100);
    uint32_t inv   = 256u - alpha;
    uint32_t idx   = 0u;

    for (uint32_t cr_i = 0u; cr_i < grid; ++cr_i) {
        uint32_t id_cr = (cr_i == grid - 1u) ? 255u : (cr_i << sh);
        for (uint32_t cb_i = 0u; cb_i < grid; ++cb_i) {
            uint32_t id_cb = (cb_i == grid - 1u) ? 255u : (cb_i << sh);
            for (uint32_t y_i = 0u; y_i < grid; ++y_i) {
                uint32_t id_y = (y_i == grid - 1u) ? 255u : (y_i << sh);
                uint32_t raw  = s_lut_buf->ycbcr[idx];
                uint32_t ry   = raw & 0xFFu;
                uint32_t rcb  = (raw >> 8) & 0xFFu;
                uint32_t rcr  = (raw >> 16) & 0xFFu;

                uint32_t oy   = (ry * alpha + id_y * inv + 128u) >> 8;
                uint32_t ocb  = (rcb * alpha + id_cb * inv + 128u) >> 8;
                uint32_t ocr  = (rcr * alpha + id_cr * inv + 128u) >> 8;
                if (grid == 17u)
                    s_lut17_y[idx] = (uint8_t)oy;
                s_lut_buf->ycbcr[idx++] = (oy & 0xFFu) | ((ocb & 0xFFu) << 8) | ((ocr & 0xFFu) << 16);
            }
        }
    }
    rebuild_beef9_active();
}

/* ============================================================================
 * Optional Live View ISP 3D-LUT Hardware Sync (Only when user enables s_lv_sync)
 *
 * Verified DC-S5 V2.9 (03_program.bin) Live View LUT Pipeline:
 *   1. Changing ANY camera parameter (ISO, shutter, aperture, WB, photo style, mode dial —
 *      217 callers) invokes 0x0645CED6 -> 0x0645A9B2 (master settings rebuilder), which
 *      overwrites runtime RAM 0x08CC576A/B/C from NVRAM 0x062AFCEA/B/C (default 0), then
 *      calls 0x064526BA -> 0x066AE6EC (lv_lut_update_all).
 *   2. 0x066AE6EC handles 100% of Live View/Playback LUT updates:
 *        - [0x08AA0CA7] == 2 -> Playback path (left untouched so baked JPEGs aren't double-LUTed)
 *        - BL 0x066AE702 (is_hlg_style)  -> hooked so HLG styles work when s_all_styles==1
 *        - BL 0x066AE7C4 (is_vlog_style) -> hooked so non-V-Log styles enter LUT apply path
 *        - BL 0x066AE7DC (lv_lut_apply)  -> hooked so Live View ALWAYS passes (1, 1, 1) even
 *          after 0x0645A9B2 resets 0x08CC576A/B/C to 0, without touching NVRAM!
 *   3. Inside lv_lut_apply -> 0x066AE540/0x066AE4FE, if [0x08AA45B5] != 0 (0x066B40B6),
 *      AVIO_ViewAssistSet is silently skipped. We defer dirty pushes cleanly via
 *      s_lv_pending_dirty and never leave ADDR_LUT_FORCE_DIRTY stuck at 1.
 *   4. On disable, we NEVER pre-zero ADDR_LCD_VA_TYPE/ADDR_HDMI_VA_TYPE before calling
 *      lv_lut_apply(0, 0, 0), otherwise avio_plane_log_change (0x067BE050) early-returns
 *      without disabling the hardware LUT!
 * ============================================================================ */

static int photo_style_matches(uint32_t style) {
    return s_all_styles || (style == 0x0Au) || (style == 0x0Bu) ||
           (style >= 0x1Eu && style <= 0x27u);
}

static int lv_lut_should_enable(uint32_t style) {
    return s_lv_sync && s_enabled && s_mode != MODE_OFF &&
           s_strength > 0 && s_beef_ready &&
           s_beef_act[0] == 0xBEEFu && s_beef_act[1] == 1u &&
           photo_style_matches(style);
}

static void lv_bind_slot1_beef(void) {
    volatile uint32_t *slot_ptrs = (volatile uint32_t *)(uintptr_t)ADDR_LUT_SLOT_PTRS;
    uint32_t beef_addr = (uint32_t)(uintptr_t)&s_beef_act[0];
    if (s_api && s_api->dcache_clean)
        s_api->dcache_clean(beef_addr, S5L_BEEF9_WORDS * 2u);
    if (slot_ptrs[1] != beef_addr && slot_ptrs[1] != 0u)
        s_saved_slot1 = slot_ptrs[1];
    slot_ptrs[1] = beef_addr;
}

static void lv_restore_slot1(void) {
    volatile uint32_t *slot_ptrs = (volatile uint32_t *)(uintptr_t)ADDR_LUT_SLOT_PTRS;
    uint32_t beef_addr = (uint32_t)(uintptr_t)&s_beef_act[0];
    if (slot_ptrs[1] == beef_addr && s_saved_slot1 != 0u)
        slot_ptrs[1] = s_saved_slot1;
}

static void lv_mark_hw_force_dirty(void) {
    volatile uint8_t *dirty = (volatile uint8_t *)(uintptr_t)ADDR_LUT_FORCE_DIRTY;
    dirty[0] = 1u;
    dirty[1] = 1u;
    *(volatile uint8_t *)(uintptr_t)ADDR_LCD_LUT_DIRTY  = 1u;
    *(volatile uint8_t *)(uintptr_t)ADDR_HDMI_LUT_DIRTY = 1u;
}

static void sync_liveview_isp(void) {
    volatile uint32_t *slot_ptrs = (volatile uint32_t *)(uintptr_t)ADDR_LUT_SLOT_PTRS;
    uint32_t beef_addr = (uint32_t)(uintptr_t)&s_beef_act[0];
    uint32_t style     = *(const volatile uint8_t *)(uintptr_t)ADDR_PHOTO_STYLE;
    uint8_t  disp_mode = *(const volatile uint8_t *)(uintptr_t)ADDR_LV_DISP_MODE;
    uint8_t  suppressed = *(const volatile uint8_t *)(uintptr_t)ADDR_LV_SUPPRESS;

    if (!lv_lut_should_enable(style)) {
        int was_active = (s_lv_applied != 0u) || (slot_ptrs[1] == beef_addr) || (s_lv_pending_disable != 0u);
        lv_restore_slot1();
        s_lv_applied = 0u;
        s_lv_pending_dirty = 0u;
        if (was_active) {
            if (disp_mode != 2u && suppressed == 0u) {
                s_lv_pending_disable = 0u;
                lv_mark_hw_force_dirty();
                ((lv_lut_apply_fn)(uintptr_t)FN_LV_LUT_APPLY)(0u, 0u, 0u);
            } else {
                s_lv_pending_disable = 1u;
                *(volatile uint8_t *)(uintptr_t)ADDR_LCD_LUT_DIRTY  = 1u;
                *(volatile uint8_t *)(uintptr_t)ADDR_HDMI_LUT_DIRTY = 1u;
                s_lv_defer_hits++;
            }
        }
        return;
    }

    s_lv_pending_disable = 0u;
    lv_bind_slot1_beef();
    s_lv_applied = 1u;

    if (disp_mode != 2u && suppressed == 0u) {
        lv_mark_hw_force_dirty();
        s_lv_pending_dirty = 0u;
        ((lv_lut_apply_fn)(uintptr_t)FN_LV_LUT_APPLY)(1u, 1u, 1u);
    } else {
        /* Deferred until suppression clears or Playback returns to Live View (0x066AE6EC) */
        s_lv_pending_dirty = 1u;
        *(volatile uint8_t *)(uintptr_t)ADDR_LCD_LUT_DIRTY  = 1u;
        *(volatile uint8_t *)(uintptr_t)ADDR_HDMI_LUT_DIRTY = 1u;
        s_lv_defer_hits++;
    }
}

/* ============================================================================
 * Dynamic SD LUT Catalog (Up to 256 Strict FAT32 8.3 *.S5L — Zero Missing Shown!)
 *
 * Discovery order at startup:
 *   1. Optional manifest A:\LUT\S5L.TXT / B:\LUT\S5L.TXT (and *.S5L lines in LIST.TXT)
 *      -> supports up to 256 arbitrary 8.3 *.S5L filenames!
 *   2. Zero-config numbered auto-scan: 001.S5L .. 100.S5L (A:\ then B:\),
 *      stopping early after 10 consecutive empty slots.
 * Only files that physically exist and carry a valid S5L1 64B header are listed!
 * ============================================================================ */

static char ascii_upper(char c) {
    return (c >= 'a' && c <= 'z') ? (char)(c - ('a' - 'A')) : c;
}

static int str_eq_ascii(const char *a, const char *b) {
    while (*a && *b) {
        if (*a != *b) return 0;
        ++a; ++b;
    }
    return (*a == '\0' && *b == '\0');
}

/* Validate & normalize a strict FAT32 8.3 *.S5L filename -> out[13] */
static int norm_s5l_83_name(const char *in, char out[13]) {
    uint32_t base = 0u, ext = 0u, pos = 0u;
    int seen_dot = 0;
    for (uint32_t i = 0u; in[i] != '\0'; ++i) {
        char c = ascii_upper(in[i]);
        if (c == '.') {
            if (seen_dot || base == 0u) return 0;
            seen_dot = 1;
            out[pos++] = '.';
            continue;
        }
        int ok = (c >= 'A' && c <= 'Z') || (c >= '0' && c <= '9') || c == '_' || c == '-';
        if (!ok) return 0;
        if (!seen_dot) {
            if (++base > 8u) return 0;
        } else {
            if (++ext > 3u) return 0;
        }
        if (pos >= 12u) return 0;
        out[pos++] = c;
    }
    out[pos] = '\0';
    if (!seen_dot || base == 0u || ext != 3u) return 0;
    if (out[pos - 3u] != 'S' || out[pos - 2u] != '5' || out[pos - 1u] != 'L') return 0;
    return 1;
}

static void build_lut_path(char dst[24], uint8_t drv, const char *fname) {
    uint32_t pos = 0u;
    dst[pos++] = (drv == 0u) ? 'A' : 'B';
    dst[pos++] = ':';
    dst[pos++] = '\\';
    dst[pos++] = 'L';
    dst[pos++] = 'U';
    dst[pos++] = 'T';
    dst[pos++] = '\\';
    for (uint32_t i = 0u; fname[i] && pos < 23u; ++i)
        dst[pos++] = fname[i];
    dst[pos] = '\0';
}

static int catalog_contains(const char *fname) {
    for (uint32_t i = 0u; i < s_catalog_cnt; ++i) {
        if (str_eq_ascii(s_catalog[i].fname, fname))
            return 1;
    }
    return 0;
}

/* Probe 64-byte S5L1 header (1 sector) and append to catalog ONLY if physically present & valid */
static int try_add_catalog_entry(const char *raw_name, int prefer_drv) {
    if (s_catalog_cnt >= MAX_SD_LUTS || !s_api)
        return 0;
    char norm[13];
    if (!norm_s5l_83_name(raw_name, norm))
        return 0;
    if (catalog_contains(norm))
        return 1; /* already present -> counts as existing */

    uint32_t drv_order[2] = { (prefer_drv == 1) ? 1u : 0u, (prefer_drv == 1) ? 0u : 1u };
    for (uint32_t k = 0u; k < 2u; ++k) {
        char path[24];
        uint32_t got = 0u;
        build_lut_path(path, (uint8_t)drv_order[k], norm);
        if (s_api->file_read_all(path, &s_scan_hdr, (uint32_t)sizeof(s_scan_hdr), &got) == 0 &&
            got == (uint32_t)sizeof(s_scan_hdr) &&
            s_scan_hdr.magic == S5L_MAGIC &&
            s_scan_hdr.version == S5L_VERSION &&
            (s_scan_hdr.flags & (S5L_FLAG_YCBCR17 | S5L_FLAG_YCBCR33)) != 0u) {
            S5LutEntry *e = &s_catalog[s_catalog_cnt++];
            str_copy(e->fname, norm, sizeof(e->fname));
            e->drv  = (uint8_t)drv_order[k];
            e->grid = (s_scan_hdr.flags & S5L_FLAG_YCBCR33) ? 33u : 17u;
            s_scan_hdr.title[23] = '\0';
            str_copy(e->title, s_scan_hdr.title[0] ? s_scan_hdr.title : norm, sizeof(e->title));
            return 1;
        }
    }
    return 0;
}

static void scan_manifest_file(const char *path, int prefer_drv) {
    uint32_t got = 0u;
    if (s_api->file_read_all(path, s_log_buf, (uint32_t)(sizeof(s_log_buf) - 1u), &got) != 0 || got == 0u)
        return;
    s_log_buf[got] = '\0';

    uint32_t i = 0u;
    while (i < got && s_catalog_cnt < MAX_SD_LUTS) {
        while (i < got && (s_log_buf[i] == ' ' || s_log_buf[i] == '\t' || s_log_buf[i] == '\r' || s_log_buf[i] == '\n'))
            ++i;
        if (i >= got) break;
        if (s_log_buf[i] == '#') {
            while (i < got && s_log_buf[i] != '\n') ++i;
            continue;
        }
        char tok[20];
        uint32_t t = 0u;
        while (i < got && s_log_buf[i] != '\r' && s_log_buf[i] != '\n' &&
               s_log_buf[i] != '#' && s_log_buf[i] != ' ' && s_log_buf[i] != '\t') {
            if (t + 1u < sizeof(tok)) tok[t++] = s_log_buf[i];
            ++i;
        }
        tok[t] = '\0';
        while (i < got && s_log_buf[i] != '\n') ++i;
        if (t >= 5u)
            (void)try_add_catalog_entry(tok, prefer_drv);
    }
}

static void scan_sd_luts(void) {
    s_catalog_cnt = 0u;
    if (!s_api) return;

    /* 1. Manifest files (up to 256 arbitrary 8.3 *.S5L filenames!) */
    scan_manifest_file("A:\\LUT\\S5L.TXT", 0);
    scan_manifest_file("B:\\LUT\\S5L.TXT", 1);
    scan_manifest_file("A:\\LUT\\LIST.TXT", 0);
    scan_manifest_file("B:\\LUT\\LIST.TXT", 1);

    /* 2. Zero-config numbered auto-scan: 001.S5L .. 100.S5L
     *    Fast early-stop on empty cards (2 misses if catalog still empty, 3 misses once found)
     *    to avoid 20+ slow empty-slot B:\ fs_open probes during boot! */
    uint32_t consec_miss = 0u;
    for (uint32_t n = 1u; n <= AUTO_SCAN_MAX && s_catalog_cnt < MAX_SD_LUTS; ++n) {
        char num[12];
        num[0] = (char)('0' + (n / 100u));
        num[1] = (char)('0' + ((n / 10u) % 10u));
        num[2] = (char)('0' + (n % 10u));
        num[3] = '.'; num[4] = 'S'; num[5] = '5'; num[6] = 'L'; num[7] = '\0';
        if (try_add_catalog_entry(num, 0)) {
            consec_miss = 0u;
        } else {
            uint32_t lim = (s_catalog_cnt == 0u) ? AUTO_SCAN_EMPTY_LIMIT : AUTO_SCAN_MISS_LIMIT;
            if (++consec_miss >= lim)
                break;
        }
    }
}

static int lut_ensure_buf(void) {
    if (s_lut_buf)
        return 1;
    if (!s_api ||
        s_api->struct_size < (uint32_t)(offsetof(S5CoreApi, heap_alloc) + sizeof(s_api->heap_alloc)) ||
        !s_api->heap_alloc) {
        return 0;
    }
    s_lut_buf = (S5LLoadBuf *)s_api->heap_alloc((uint32_t)sizeof(S5LLoadBuf), 64u);
    return (s_lut_buf != 0) ? 1 : 0;
}

static int load_catalog_s5l(uint32_t idx_0based) {
    if (idx_0based >= s_catalog_cnt || !s_api) {
        s_sd_err = 1u;
        return 0;
    }
    if (!lut_ensure_buf()) {
        s_sd_err = 1u;
        return 0;
    }
    const S5LutEntry *e = &s_catalog[idx_0based];
    char path[24];
    uint32_t got = 0u;
    build_lut_path(path, e->drv, e->fname);

    if (s_api->file_read_all(path, s_lut_buf, (uint32_t)sizeof(S5LLoadBuf), &got) != 0 || got == 0u) {
        s_sd_err = 1u;
        return 0;
    }
    uint8_t grid = 0u;
    if (s_lut_buf->hdr.magic == S5L_MAGIC && s_lut_buf->hdr.version == S5L_VERSION) {
        if ((s_lut_buf->hdr.flags & S5L_FLAG_YCBCR33) != 0u && got == S5L33_TOTAL_SIZE)
            grid = 33u;
        else if ((s_lut_buf->hdr.flags & S5L_FLAG_YCBCR17) != 0u && got == S5L17_TOTAL_SIZE)
            grid = 17u;
    }
    if (grid == 0u) {
        s_sd_err = 2u;
        return 0;
    }

    const uint8_t *body = ((const uint8_t *)s_lut_buf) + S5L_HEADER_SIZE;
    uint32_t crc = calc_crc32(body, got - S5L_HEADER_SIZE);
    if (crc != s_lut_buf->hdr.crc32) {
        s_sd_err = 3u;
        return 0;
    }

    s_sd_err = 0u;
    s_loaded_drv = e->drv;
    s_lut_grid = grid;
    s_lut_ready = 1u;
    /* NOTE: s_beef_ready is published ONLY by rebuild_beef9_active() AFTER s_beef_act
     * is fully populated and D-Cache cleaned (never before!). */
    s_lut_buf->hdr.title[23] = '\0';
    str_copy(s_active_title, s_lut_buf->hdr.title[0] ? s_lut_buf->hdr.title : e->fname, sizeof(s_active_title));
    return 1;
}

static void apply_current_mode(void) {
    s_cfg_gen++;
    s_sd_err = 0u;
    s_beef_ready = 0u;

    if (s_catalog_cnt == 0u) {
        s_mode = MODE_OFF;
        s_lut_ready = 0u;
        str_copy(s_active_title, "无可用S5L", sizeof(s_active_title));
        sync_liveview_isp();
        return;
    }

    if (s_mode == MODE_OFF) {
        s_lut_ready = 0u;
        str_copy(s_active_title, "关闭", sizeof(s_active_title));
        sync_liveview_isp();
        return;
    }

    if (s_mode > (int32_t)s_catalog_cnt)
        s_mode = (int32_t)s_catalog_cnt;
    if (s_mode < 1)
        s_mode = 1;

    if (load_catalog_s5l((uint32_t)(s_mode - 1))) {
        rebuild_active_lut();
    } else {
        s_lut_ready = 0u;
        str_copy(s_active_title, "SD加载失败", sizeof(s_active_title));
    }
    sync_liveview_isp();
}

/* ============================================================================
 * High-Precision 17^3 Direct-YCbCr Tetrahedral + 2x2 Bayer Dithering Kernel
 *
 * Grid nodes k in 0..16 sit at min(k*16, 255).
 * Weight mapping w = (v & 15) + (v >= 248) produces bit-exact identity for ALL
 * 256 byte values 0..255, with neutral chroma 128 landing on node 8 (w = 0).
 * SWAR 2-lane (Y + Cr) max sum = 255*16 + 14 = 4094 < 65535 (zero overflow!).
 * ============================================================================ */

static inline void process_pair_ycbcr17(
    const uint32_t *p_uv,
    uint32_t y0, uint32_t y1,
    uint32_t cb_w, uint32_t cr_w, int cb_ge_cr,
    uint32_t d0, uint32_t d1,
    unsigned char *yp, int8_t *cp)
{
    const uint32_t scb = 17u, scr = 289u, s_diag = 307u;

    /* Pixel 0 (even): SWAR 2-lane (Y + Cr together) + Cb */
    const uint32_t *p0 = p_uv + (y0 >> 4);
    uint32_t yw0 = (y0 & 15u) + (y0 >= 248u ? 1u : 0u);
    uint32_t v0 = p0[0], v3 = p0[s_diag], v1, v2;
    uint32_t w1, w2, w3;

    if (cb_ge_cr) {
        if (yw0 >= cb_w)      { v1 = p0[1];   v2 = p0[scb + 1u]; w1 = yw0;  w2 = cb_w; w3 = cr_w; }
        else if (yw0 >= cr_w) { v1 = p0[scb]; v2 = p0[scb + 1u]; w1 = cb_w; w2 = yw0;  w3 = cr_w; }
        else                  { v1 = p0[scb]; v2 = p0[scr + scb]; w1 = cb_w; w2 = cr_w; w3 = yw0; }
    } else {
        if (yw0 >= cr_w)      { v1 = p0[1];   v2 = p0[scr + 1u]; w1 = yw0;  w2 = cr_w; w3 = cb_w; }
        else if (yw0 >= cb_w) { v1 = p0[scr]; v2 = p0[scr + 1u]; w1 = cr_w; w2 = yw0;  w3 = cb_w; }
        else                  { v1 = p0[scr]; v2 = p0[scr + scb]; w1 = cr_w; w2 = cb_w; w3 = yw0; }
    }

    uint32_t k0 = 16u - w1;
    uint32_t k1 = w1 - w2;
    uint32_t k2 = w2 - w3;
    uint32_t k3 = w3;

    uint32_t d0_swar = d0 | (d0 << 16);
    uint32_t ycr = (v0 & 0x00FF00FFu) * k0 + (v1 & 0x00FF00FFu) * k1 +
                   (v2 & 0x00FF00FFu) * k2 + (v3 & 0x00FF00FFu) * k3 + d0_swar;
    uint32_t cbv = ((v0 >> 8) & 0xFFu) * k0 + ((v1 >> 8) & 0xFFu) * k1 +
                   ((v2 >> 8) & 0xFFu) * k2 + ((v3 >> 8) & 0xFFu) * k3 + d0;

    yp[0] = (uint8_t)(ycr >> 4);
    cp[0] = (int8_t)((int32_t)(cbv >> 4) - 128);
    cp[1] = (int8_t)((int32_t)(ycr >> 20) - 128);

    /* Pixel 1 (odd): ONLY Y1' needed for 4:2:2 NV16 (unsigned convex blend, 0..255 exact) */
    const uint8_t *p1b = (const uint8_t *)(p_uv + (y1 >> 4));
    uint32_t yw1 = (y1 & 15u) + (y1 >= 248u ? 1u : 0u);
    uint32_t q0 = p1b[0], q3 = p1b[s_diag << 2], q1, q2;
    uint32_t u1, u2, u3;

    if (cb_ge_cr) {
        if (yw1 >= cb_w)      { q1 = p1b[4];        q2 = p1b[(scb + 1u) << 2]; u1 = yw1;  u2 = cb_w; u3 = cr_w; }
        else if (yw1 >= cr_w) { q1 = p1b[scb << 2]; q2 = p1b[(scb + 1u) << 2]; u1 = cb_w; u2 = yw1;  u3 = cr_w; }
        else                  { q1 = p1b[scb << 2]; q2 = p1b[(scr + scb) << 2]; u1 = cb_w; u2 = cr_w; u3 = yw1; }
    } else {
        if (yw1 >= cr_w)      { q1 = p1b[4];        q2 = p1b[(scr + 1u) << 2]; u1 = yw1;  u2 = cr_w; u3 = cb_w; }
        else if (yw1 >= cb_w) { q1 = p1b[scr << 2]; q2 = p1b[(scr + 1u) << 2]; u1 = cr_w; u2 = yw1;  u3 = cb_w; }
        else                  { q1 = p1b[scr << 2]; q2 = p1b[(scr + scb) << 2]; u1 = cr_w; u2 = cb_w; u3 = yw1; }
    }

    uint32_t j0 = 16u - u1;
    uint32_t j1 = u1 - u2;
    uint32_t j2 = u2 - u3;
    uint32_t j3 = u3;
    yp[1] = (uint8_t)((q0 * j0 + q1 * j1 + q2 * j2 + q3 * j3 + d1) >> 4);
}

/* High-Precision 33^3 Direct-YCbCr Tetrahedral Scalar Pair Kernel (NV16 tail + NV12).
 * Grid nodes k in 0..32 sit at min(k*8, 255); neutral 128 lands exactly on node 16!
 * Weight mapping w = (v & 7) + (v >= 252) produces 100% bit-exact identity across 0..255. */
static inline void process_pair_ycbcr33(
    const uint32_t *p_uv,
    uint32_t y0, uint32_t y1,
    uint32_t cb_w, uint32_t cr_w, int cb_ge_cr,
    uint32_t d0, uint32_t d1,
    unsigned char *yp, int8_t *cp)
{
    const uint32_t scb = 33u, scr = 1089u, s_diag = 1123u;

    const uint32_t *p0 = p_uv + (y0 >> 3);
    uint32_t yw0 = (y0 & 7u) + (y0 >= 252u ? 1u : 0u);
    uint32_t v0 = p0[0], v3 = p0[s_diag], v1, v2;
    uint32_t w1, w2, w3;

    if (cb_ge_cr) {
        if (yw0 >= cb_w)      { v1 = p0[1];   v2 = p0[scb + 1u]; w1 = yw0;  w2 = cb_w; w3 = cr_w; }
        else if (yw0 >= cr_w) { v1 = p0[scb]; v2 = p0[scb + 1u]; w1 = cb_w; w2 = yw0;  w3 = cr_w; }
        else                  { v1 = p0[scb]; v2 = p0[scr + scb]; w1 = cb_w; w2 = cr_w; w3 = yw0; }
    } else {
        if (yw0 >= cr_w)      { v1 = p0[1];   v2 = p0[scr + 1u]; w1 = yw0;  w2 = cr_w; w3 = cb_w; }
        else if (yw0 >= cb_w) { v1 = p0[scr]; v2 = p0[scr + 1u]; w1 = cr_w; w2 = yw0;  w3 = cb_w; }
        else                  { v1 = p0[scr]; v2 = p0[scr + scb]; w1 = cr_w; w2 = cb_w; w3 = yw0; }
    }

    uint32_t k0 = 8u - w1;
    uint32_t k1 = w1 - w2;
    uint32_t k2 = w2 - w3;
    uint32_t k3 = w3;

    uint32_t d0_swar = d0 | (d0 << 16);
    uint32_t ycr = (v0 & 0x00FF00FFu) * k0 + (v1 & 0x00FF00FFu) * k1 +
                   (v2 & 0x00FF00FFu) * k2 + (v3 & 0x00FF00FFu) * k3 + d0_swar;
    uint32_t cbv = ((v0 >> 8) & 0xFFu) * k0 + ((v1 >> 8) & 0xFFu) * k1 +
                   ((v2 >> 8) & 0xFFu) * k2 + ((v3 >> 8) & 0xFFu) * k3 + d0;

    yp[0] = (uint8_t)(ycr >> 3);
    cp[0] = (int8_t)((int32_t)(cbv >> 3) - 128);
    cp[1] = (int8_t)((int32_t)(ycr >> 19) - 128);

    const uint8_t *p1b = (const uint8_t *)(p_uv + (y1 >> 3));
    uint32_t yw1 = (y1 & 7u) + (y1 >= 252u ? 1u : 0u);
    uint32_t q0 = p1b[0], q3 = p1b[s_diag << 2], q1, q2;
    uint32_t u1, u2, u3;

    if (cb_ge_cr) {
        if (yw1 >= cb_w)      { q1 = p1b[4];        q2 = p1b[(scb + 1u) << 2]; u1 = yw1;  u2 = cb_w; u3 = cr_w; }
        else if (yw1 >= cr_w) { q1 = p1b[scb << 2]; q2 = p1b[(scb + 1u) << 2]; u1 = cb_w; u2 = yw1;  u3 = cr_w; }
        else                  { q1 = p1b[scb << 2]; q2 = p1b[(scr + scb) << 2]; u1 = cb_w; u2 = cr_w; u3 = yw1; }
    } else {
        if (yw1 >= cr_w)      { q1 = p1b[4];        q2 = p1b[(scr + 1u) << 2]; u1 = yw1;  u2 = cr_w; u3 = cb_w; }
        else if (yw1 >= cb_w) { q1 = p1b[scr << 2]; q2 = p1b[(scr + 1u) << 2]; u1 = cr_w; u2 = yw1;  u3 = cb_w; }
        else                  { q1 = p1b[scr << 2]; q2 = p1b[(scr + scb) << 2]; u1 = cr_w; u2 = cb_w; u3 = yw1; }
    }

    uint32_t j0 = 8u - u1;
    uint32_t j1 = u1 - u2;
    uint32_t j2 = u2 - u3;
    uint32_t j3 = u3;
    yp[1] = (uint8_t)((q0 * j0 + q1 * j1 + q2 * j2 + q3 * j3 + d1) >> 3);
}

/* ============================================================================
 * CDU Hardware JPEG Encoder Hooks (03_program @ 0x068243C0 callers A & B)
 * Supports BOTH NV16 (4:2:2, fmt_48!=0) and NV12 (4:2:0, fmt_48==0),
 * BOTH Bank 0 cached VA (per-row L1-hot cache sync) and Bank 1 uncached VA,
 * and automatic Pass-2 rate-control deduplication (NEVER double-bakes!).
 * ============================================================================ */

/* Fast 4x-unrolled per-row L1/L2 D-Cache helpers (128 B/iter, avoids 16k dsb stalls) */
static inline void dcache_clean_inv_span(uint32_t addr, uint32_t span) {
    uint32_t p = addr & ~31u;
    uint32_t end = p + span;
    for (; p + 128u <= end; p += 128u) {
        uint32_t p1 = p + 32u, p2 = p + 64u, p3 = p + 96u;
        __asm__ volatile(
            "mcr p15, 0, %0, c7, c14, 1\n\t"
            "mcr p15, 0, %1, c7, c14, 1\n\t"
            "mcr p15, 0, %2, c7, c14, 1\n\t"
            "mcr p15, 0, %3, c7, c14, 1"
            :: "r"(p), "r"(p1), "r"(p2), "r"(p3) : "memory");
    }
    for (; p < end; p += 32u)
        __asm__ volatile("mcr p15, 0, %0, c7, c14, 1" :: "r"(p) : "memory");
}

static inline void dcache_clean_span(uint32_t addr, uint32_t span) {
    uint32_t p = addr & ~31u;
    uint32_t end = p + span;
    for (; p + 128u <= end; p += 128u) {
        uint32_t p1 = p + 32u, p2 = p + 64u, p3 = p + 96u;
        __asm__ volatile(
            "mcr p15, 0, %0, c7, c10, 1\n\t"
            "mcr p15, 0, %1, c7, c10, 1\n\t"
            "mcr p15, 0, %2, c7, c10, 1\n\t"
            "mcr p15, 0, %3, c7, c10, 1"
            :: "r"(p), "r"(p1), "r"(p2), "r"(p3) : "memory");
    }
    for (; p < end; p += 32u)
        __asm__ volatile("mcr p15, 0, %0, c7, c10, 1" :: "r"(p) : "memory");
}

/* Branchless 3-bit tetrahedron packed vertex offsets: low16 = off1, high16 = off2.
 * code = ((yw>=cbw)<<2) | ((cbw>=crw)<<1) | (yw>=crw) -> 100% bit-exact with scalar! */
static const uint32_t TET_OFF[8] = {
    (306u << 16) | 289u,
    (306u << 16) | 289u,
    (306u << 16) |  17u,
    ( 18u << 16) |  17u,
    (290u << 16) | 289u,
    (290u << 16) |   1u,
    ( 18u << 16) |   1u,
    ( 18u << 16) |   1u,
};

/* Helper: NEON 4-even-pixel gather directly into Q-regs via vld1q_lane_u32 (ZERO stack arrays!)
 * Returns packed 16 bytes: [Y0',Cb0',Cr0',0, Y1',Cb1',Cr1',0, Y2',Cb2',Cr2',0, Y3',Cb3',Cr3',0] */
__attribute__((optimize("O3"), always_inline))
static inline uint8x16_t neon_even4_interp(
    const uint32_t *lut4, const uint16_t *idx, const uint8_t *cd,
    uint8x8_t ek0, uint8x8_t ek1, uint8x8_t ek2, uint8x8_t ek3,
    uint8x8_t tbl_lo, uint8x8_t tbl_hi, uint16x8_t vd0)
{
    uint32x4_t v0 = vdupq_n_u32(0u), v1 = vdupq_n_u32(0u);
    uint32x4_t v2 = vdupq_n_u32(0u), v3 = vdupq_n_u32(0u);
    const uint32_t *p;
    uint32_t off;

    p = lut4 + idx[0]; off = TET_OFF[cd[0]];
    v0 = vld1q_lane_u32(p, v0, 0); v1 = vld1q_lane_u32(p + (off & 0xFFFFu), v1, 0);
    v2 = vld1q_lane_u32(p + (off >> 16), v2, 0); v3 = vld1q_lane_u32(p + 307u, v3, 0);

    p = lut4 + idx[1]; off = TET_OFF[cd[1]];
    v0 = vld1q_lane_u32(p, v0, 1); v1 = vld1q_lane_u32(p + (off & 0xFFFFu), v1, 1);
    v2 = vld1q_lane_u32(p + (off >> 16), v2, 1); v3 = vld1q_lane_u32(p + 307u, v3, 1);

    p = lut4 + idx[2]; off = TET_OFF[cd[2]];
    v0 = vld1q_lane_u32(p, v0, 2); v1 = vld1q_lane_u32(p + (off & 0xFFFFu), v1, 2);
    v2 = vld1q_lane_u32(p + (off >> 16), v2, 2); v3 = vld1q_lane_u32(p + 307u, v3, 2);

    p = lut4 + idx[3]; off = TET_OFF[cd[3]];
    v0 = vld1q_lane_u32(p, v0, 3); v1 = vld1q_lane_u32(p + (off & 0xFFFFu), v1, 3);
    v2 = vld1q_lane_u32(p + (off >> 16), v2, 3); v3 = vld1q_lane_u32(p + 307u, v3, 3);

    uint8x16_t b0 = vreinterpretq_u8_u32(v0), b1 = vreinterpretq_u8_u32(v1);
    uint8x16_t b2 = vreinterpretq_u8_u32(v2), b3 = vreinterpretq_u8_u32(v3);

    uint16x8_t sl = vmull_u8(vget_low_u8(b0), vtbl1_u8(ek0, tbl_lo));
    sl = vmlal_u8(sl, vget_low_u8(b1), vtbl1_u8(ek1, tbl_lo));
    sl = vmlal_u8(sl, vget_low_u8(b2), vtbl1_u8(ek2, tbl_lo));
    sl = vmlal_u8(sl, vget_low_u8(b3), vtbl1_u8(ek3, tbl_lo));

    uint16x8_t sh = vmull_u8(vget_high_u8(b0), vtbl1_u8(ek0, tbl_hi));
    sh = vmlal_u8(sh, vget_high_u8(b1), vtbl1_u8(ek1, tbl_hi));
    sh = vmlal_u8(sh, vget_high_u8(b2), vtbl1_u8(ek2, tbl_hi));
    sh = vmlal_u8(sh, vget_high_u8(b3), vtbl1_u8(ek3, tbl_hi));

    return vcombine_u8(vshrn_n_u16(vaddq_u16(sl, vd0), 4),
                       vshrn_n_u16(vaddq_u16(sh, vd0), 4));
}

typedef struct {
    uint64_t cyc_inv;
    uint64_t cyc_pix;
    uint64_t cyc_cln;
} Lut17StripProf;

__attribute__((optimize("O3"), hot, noinline))
static void apply_lut17_nv16_strip(uint32_t y_va, uint32_t c_va, uint32_t w,
                                   uint32_t r_start, uint32_t r_end,
                                   uint32_t ys, uint32_t cs,
                                   int y_cached, int c_cached, int use_dith,
                                   uint32_t dith_mul, uint32_t dith_add,
                                   Lut17StripProf *prof) {
    const uint32_t *const lut4 = s_lut_buf->ycbcr;
    const uint8_t  *const luty = s_lut17_y;
    const uint32_t span = (w + 31u) & ~31u;

    static const uint8_t BCAST_01[8] = { 0, 0, 0, 0, 1, 1, 1, 1 };
    static const uint8_t BCAST_23[8] = { 2, 2, 2, 2, 3, 3, 3, 3 };
    const uint8x8_t tbl_01 = vld1_u8(BCAST_01);
    const uint8x8_t tbl_23 = vld1_u8(BCAST_23);

    for (uint32_t row = r_start; row < r_end; ++row) {
        uint32_t t0 = prof ? s5_prof_cyc() : 0u;
        uint32_t y_row_va = y_va + row * ys;
        uint32_t c_row_va = c_va + row * cs;
        if (y_cached) dcache_clean_inv_span(y_row_va, span);
        if (c_cached) dcache_clean_inv_span(c_row_va, span);
        if (y_cached || c_cached) __asm__ volatile("dsb sy" ::: "memory");
        uint32_t t1 = prof ? s5_prof_cyc() : 0u;

        uint8_t *y_row = (uint8_t *)(uintptr_t)y_row_va;
        int8_t  *c_row = (int8_t  *)(uintptr_t)c_row_va;
        uint32_t odd = (row * dith_mul + dith_add) & 1u;
        uint32_t d0 = use_dith ? (odd ? 14u : 2u) : 8u;
        uint32_t d1 = use_dith ? (odd ?  6u : 10u) : 8u;
        const uint16x8_t vd0 = vdupq_n_u16((uint16_t)d0);
        const uint16x8_t vd1 = vdupq_n_u16((uint16_t)d1);

        uint32_t x = 0u;
        for (; x + 16u <= w; x += 16u) {
            __builtin_prefetch(y_row + x + 128u, 1, 0);
            __builtin_prefetch(c_row + x + 128u, 1, 0);

            /* 1. Hardware-deinterleave 16 Y + 16 CbCr bytes in 2 NEON ops */
            uint8x8x2_t vy = vld2_u8(y_row + x);
            uint8x8x2_t vc = vld2_u8((const uint8_t *)(c_row + x));
            uint8x8_t vcb  = veor_u8(vc.val[0], vdup_n_u8(0x80u));
            uint8x8_t vcr  = veor_u8(vc.val[1], vdup_n_u8(0x80u));

            /* 2. Exact 0..16 weights + base UV index in NEON (1-cycle vmov.i8 constants) */
            uint8x8_t cbw = vsub_u8(vand_u8(vcb, vdup_n_u8(15u)), vcge_u8(vcb, vdup_n_u8(248u)));
            uint8x8_t crw = vsub_u8(vand_u8(vcr, vdup_n_u8(15u)), vcge_u8(vcr, vdup_n_u8(248u)));
            uint8x8_t m_cb_cr = vand_u8(vcge_u8(cbw, crw), vdup_n_u8(2u));
            uint8x8_t cri = vshr_n_u8(vcr, 4);
            uint16x8_t uv_base = vmlal_u8(vmlal_u8(vshll_n_u8(cri, 8), cri, vdup_n_u8(33u)),
                                          vshr_n_u8(vcb, 4), vdup_n_u8(17u));

            /* 3. Phase A: 8 ODD pixels FIRST (direct vld1_lane_u8 from 4.8 KB luty -> zero spills!) */
            uint8x8_t out_y1;
            {
                uint8x8_t y1w = vsub_u8(vand_u8(vy.val[1], vdup_n_u8(15u)), vcge_u8(vy.val[1], vdup_n_u8(248u)));
                uint8x8_t cd1_v = vorr_u8(vorr_u8(vand_u8(vcge_u8(y1w, cbw), vdup_n_u8(4u)), m_cb_cr),
                                          vand_u8(vcge_u8(y1w, crw), vdup_n_u8(1u)));
                uint8x8_t o_mx = vmax_u8(y1w, cbw), o_mn = vmin_u8(y1w, cbw);
                uint8x8_t o_w1 = vmax_u8(o_mx, crw), o_t = vmin_u8(o_mx, crw);
                uint8x8_t o_w2 = vmax_u8(o_mn, o_t), o_w3 = vmin_u8(o_mn, o_t);

                uint16_t idx1[8];
                uint8_t  cd1[8];
                vst1q_u16(idx1, vaddw_u8(uv_base, vshr_n_u8(vy.val[1], 4)));
                vst1_u8(cd1, cd1_v);

                uint8x8_t q0 = vdup_n_u8(0u), q1 = vdup_n_u8(0u);
                uint8x8_t q2 = vdup_n_u8(0u), q3 = vdup_n_u8(0u);
                const uint8_t *po;
                uint32_t off;
                #define GATHER_ODD(L) \
                    po = luty + idx1[L]; off = TET_OFF[cd1[L]]; \
                    q0 = vld1_lane_u8(po, q0, L); q1 = vld1_lane_u8(po + (off & 0xFFFFu), q1, L); \
                    q2 = vld1_lane_u8(po + (off >> 16), q2, L); q3 = vld1_lane_u8(po + 307u, q3, L)
                GATHER_ODD(0); GATHER_ODD(1); GATHER_ODD(2); GATHER_ODD(3);
                GATHER_ODD(4); GATHER_ODD(5); GATHER_ODD(6); GATHER_ODD(7);
                #undef GATHER_ODD

                uint16x8_t acc_o = vmull_u8(q0, vsub_u8(vdup_n_u8(16u), o_w1));
                acc_o = vmlal_u8(acc_o, q1, vsub_u8(o_w1, o_w2));
                acc_o = vmlal_u8(acc_o, q2, vsub_u8(o_w2, o_w3));
                acc_o = vmlal_u8(acc_o, q3, o_w3);
                out_y1 = vshrn_n_u16(vaddq_u16(acc_o, vd1), 4);
            }

            /* 4. Phase B: 8 EVEN pixels (4 at a time via vld1q_lane_u32 -> zero stack arrays!) */
            uint8x8_t y0w = vsub_u8(vand_u8(vy.val[0], vdup_n_u8(15u)), vcge_u8(vy.val[0], vdup_n_u8(248u)));
            uint8x8_t cd0_v = vorr_u8(vorr_u8(vand_u8(vcge_u8(y0w, cbw), vdup_n_u8(4u)), m_cb_cr),
                                      vand_u8(vcge_u8(y0w, crw), vdup_n_u8(1u)));
            uint8x8_t e_mx = vmax_u8(y0w, cbw), e_mn = vmin_u8(y0w, cbw);
            uint8x8_t e_w1 = vmax_u8(e_mx, crw), e_t = vmin_u8(e_mx, crw);
            uint8x8_t e_w2 = vmax_u8(e_mn, e_t), e_w3 = vmin_u8(e_mn, e_t);
            uint8x8_t ek0  = vsub_u8(vdup_n_u8(16u), e_w1);
            uint8x8_t ek1  = vsub_u8(e_w1, e_w2);
            uint8x8_t ek2  = vsub_u8(e_w2, e_w3);
            uint8x8_t ek3  = e_w3;

            uint16_t idx0[8];
            uint8_t  cd0[8];
            vst1q_u16(idx0, vaddw_u8(uv_base, vshr_n_u8(vy.val[0], 4)));
            vst1_u8(cd0, cd0_v);

            uint8x16_t lo4 = neon_even4_interp(lut4, idx0, cd0, ek0, ek1, ek2, ek3, tbl_01, tbl_23, vd0);
            uint8x16_t hi4 = neon_even4_interp(lut4, idx0 + 4, cd0 + 4,
                                               vext_u8(ek0, ek0, 4), vext_u8(ek1, ek1, 4),
                                               vext_u8(ek2, ek2, 4), vext_u8(ek3, ek3, 4),
                                               tbl_01, tbl_23, vd0);

            /* 5. Extract 8 Y0 / 8 Cb / 8 Cr in 3 single-cycle vuzp ops (zero vtbl4 tables!) */
            uint8x16x2_t u0 = vuzpq_u8(lo4, hi4);  /* val[0]=Y0,Cr0..Y7,Cr7; val[1]=Cb0,0..Cb7,0 */
            uint8x8x2_t ycr = vuzp_u8(vget_low_u8(u0.val[0]), vget_high_u8(u0.val[0]));
            uint8x8x2_t cbz = vuzp_u8(vget_low_u8(u0.val[1]), vget_high_u8(u0.val[1]));

            uint8x8x2_t y_out = {{ ycr.val[0], out_y1 }};
            uint8x8x2_t c_out = {{ veor_u8(cbz.val[0], vdup_n_u8(0x80u)),
                                   veor_u8(ycr.val[1], vdup_n_u8(0x80u)) }};
            vst2_u8(y_row + x, y_out);
            vst2_u8((uint8_t *)(c_row + x), c_out);
        }

        /* Scalar tail for widths not divisible by 16 (e.g. 1620 = 101*16 + 4) */
        for (; x < w; x += 2u) {
            uint32_t cb_u = (uint32_t)((int32_t)c_row[x] + 128);
            uint32_t cr_u = (uint32_t)((int32_t)c_row[x + 1u] + 128);
            const uint32_t *p_uv = lut4 + (cr_u >> 4) * 289u + (cb_u >> 4) * 17u;
            uint32_t cb_w = (cb_u & 15u) + (cb_u >= 248u ? 1u : 0u);
            uint32_t cr_w = (cr_u & 15u) + (cr_u >= 248u ? 1u : 0u);
            process_pair_ycbcr17(p_uv, y_row[x], y_row[x + 1u], cb_w, cr_w,
                                 cb_w >= cr_w, d0, d1, y_row + x, c_row + x);
        }

        uint32_t t2 = prof ? s5_prof_cyc() : 0u;
        if (y_cached) dcache_clean_span(y_row_va, span);
        if (c_cached) dcache_clean_span(c_row_va, span);
        if (prof) {
            uint32_t t3 = s5_prof_cyc();
            prof->cyc_inv += (uint64_t)(uint32_t)(t1 - t0);
            prof->cyc_pix += (uint64_t)(uint32_t)(t2 - t1);
            prof->cyc_cln += (uint64_t)(uint32_t)(t3 - t2);
        }
    }
}

/* Branchless 3-bit tetrahedron vertex offsets for 33^3 (dY=1, dCb=33, dCr=1089, dDiag=1123) */
static const uint32_t TET_OFF33[8] = {
    (1122u << 16) | 1089u,
    (1122u << 16) | 1089u,
    (1122u << 16) |   33u,
    (  34u << 16) |   33u,
    (1090u << 16) | 1089u,
    (1090u << 16) |    1u,
    (  34u << 16) |    1u,
    (  34u << 16) |    1u,
};

__attribute__((optimize("O3"), always_inline))
static inline uint8x16_t neon_even4_interp33(
    const uint32_t *lut4, const uint16_t *idx, const uint8_t *cd,
    uint8x8_t ek0, uint8x8_t ek1, uint8x8_t ek2, uint8x8_t ek3,
    uint8x8_t tbl_lo, uint8x8_t tbl_hi, uint16x8_t vd0)
{
    uint32x4_t v0 = vdupq_n_u32(0u), v1 = vdupq_n_u32(0u);
    uint32x4_t v2 = vdupq_n_u32(0u), v3 = vdupq_n_u32(0u);
    const uint32_t *p;
    uint32_t off;

    p = lut4 + idx[0]; off = TET_OFF33[cd[0]];
    v0 = vld1q_lane_u32(p, v0, 0); v1 = vld1q_lane_u32(p + (off & 0xFFFFu), v1, 0);
    v2 = vld1q_lane_u32(p + (off >> 16), v2, 0); v3 = vld1q_lane_u32(p + 1123u, v3, 0);

    p = lut4 + idx[1]; off = TET_OFF33[cd[1]];
    v0 = vld1q_lane_u32(p, v0, 1); v1 = vld1q_lane_u32(p + (off & 0xFFFFu), v1, 1);
    v2 = vld1q_lane_u32(p + (off >> 16), v2, 1); v3 = vld1q_lane_u32(p + 1123u, v3, 1);

    p = lut4 + idx[2]; off = TET_OFF33[cd[2]];
    v0 = vld1q_lane_u32(p, v0, 2); v1 = vld1q_lane_u32(p + (off & 0xFFFFu), v1, 2);
    v2 = vld1q_lane_u32(p + (off >> 16), v2, 2); v3 = vld1q_lane_u32(p + 1123u, v3, 2);

    p = lut4 + idx[3]; off = TET_OFF33[cd[3]];
    v0 = vld1q_lane_u32(p, v0, 3); v1 = vld1q_lane_u32(p + (off & 0xFFFFu), v1, 3);
    v2 = vld1q_lane_u32(p + (off >> 16), v2, 3); v3 = vld1q_lane_u32(p + 1123u, v3, 3);

    uint8x16_t b0 = vreinterpretq_u8_u32(v0), b1 = vreinterpretq_u8_u32(v1);
    uint8x16_t b2 = vreinterpretq_u8_u32(v2), b3 = vreinterpretq_u8_u32(v3);

    uint16x8_t sl = vmull_u8(vget_low_u8(b0), vtbl1_u8(ek0, tbl_lo));
    sl = vmlal_u8(sl, vget_low_u8(b1), vtbl1_u8(ek1, tbl_lo));
    sl = vmlal_u8(sl, vget_low_u8(b2), vtbl1_u8(ek2, tbl_lo));
    sl = vmlal_u8(sl, vget_low_u8(b3), vtbl1_u8(ek3, tbl_lo));

    uint16x8_t sh = vmull_u8(vget_high_u8(b0), vtbl1_u8(ek0, tbl_hi));
    sh = vmlal_u8(sh, vget_high_u8(b1), vtbl1_u8(ek1, tbl_hi));
    sh = vmlal_u8(sh, vget_high_u8(b2), vtbl1_u8(ek2, tbl_hi));
    sh = vmlal_u8(sh, vget_high_u8(b3), vtbl1_u8(ek3, tbl_hi));

    return vcombine_u8(vshrn_n_u16(vaddq_u16(sl, vd0), 3),
                       vshrn_n_u16(vaddq_u16(sh, vd0), 3));
}

/* True 33^3 NEON 16-pixel NV16 strip kernel:
 * Runs EVEN pixels FIRST so their (cb_i, cr_i) lines warm L1 D-Cache, then ODD pixels read
 * byte-0 (Y') directly from s_lut_buf.ycbcr (zero 35 KB duplicate luty table!). */
__attribute__((optimize("O3"), hot, noinline))
static void apply_lut33_nv16_strip(uint32_t y_va, uint32_t c_va, uint32_t w,
                                   uint32_t r_start, uint32_t r_end,
                                   uint32_t ys, uint32_t cs,
                                   int y_cached, int c_cached, int use_dith,
                                   uint32_t dith_mul, uint32_t dith_add,
                                   Lut17StripProf *prof) {
    const uint32_t *const lut4 = s_lut_buf->ycbcr;
    const uint32_t span = (w + 31u) & ~31u;

    static const uint8_t BCAST_01[8] = { 0, 0, 0, 0, 1, 1, 1, 1 };
    static const uint8_t BCAST_23[8] = { 2, 2, 2, 2, 3, 3, 3, 3 };
    const uint8x8_t tbl_01 = vld1_u8(BCAST_01);
    const uint8x8_t tbl_23 = vld1_u8(BCAST_23);

    for (uint32_t row = r_start; row < r_end; ++row) {
        uint32_t t0 = prof ? s5_prof_cyc() : 0u;
        uint32_t y_row_va = y_va + row * ys;
        uint32_t c_row_va = c_va + row * cs;
        if (y_cached) dcache_clean_inv_span(y_row_va, span);
        if (c_cached) dcache_clean_inv_span(c_row_va, span);
        if (y_cached || c_cached) __asm__ volatile("dsb sy" ::: "memory");
        uint32_t t1 = prof ? s5_prof_cyc() : 0u;

        uint8_t *y_row = (uint8_t *)(uintptr_t)y_row_va;
        int8_t  *c_row = (int8_t  *)(uintptr_t)c_row_va;
        uint32_t odd = (row * dith_mul + dith_add) & 1u;
        uint32_t d0 = use_dith ? (odd ? 7u : 1u) : 4u;
        uint32_t d1 = use_dith ? (odd ? 3u : 5u) : 4u;
        const uint16x8_t vd0 = vdupq_n_u16((uint16_t)d0);
        const uint16x8_t vd1 = vdupq_n_u16((uint16_t)d1);

        uint32_t x = 0u;
        for (; x + 16u <= w; x += 16u) {
            __builtin_prefetch(y_row + x + 128u, 1, 0);
            __builtin_prefetch(c_row + x + 128u, 1, 0);

            uint8x8x2_t vy = vld2_u8(y_row + x);
            uint8x8x2_t vc = vld2_u8((const uint8_t *)(c_row + x));
            uint8x8_t vcb  = veor_u8(vc.val[0], vdup_n_u8(0x80u));
            uint8x8_t vcr  = veor_u8(vc.val[1], vdup_n_u8(0x80u));

            /* Exact 0..8 weights + 33^3 base UV index (cri*1089 + cbi*33 <= 34782, fits u16!) */
            uint8x8_t cbw = vsub_u8(vand_u8(vcb, vdup_n_u8(7u)), vcge_u8(vcb, vdup_n_u8(252u)));
            uint8x8_t crw = vsub_u8(vand_u8(vcr, vdup_n_u8(7u)), vcge_u8(vcr, vdup_n_u8(252u)));
            uint8x8_t m_cb_cr = vand_u8(vcge_u8(cbw, crw), vdup_n_u8(2u));
            uint8x8_t cri = vshr_n_u8(vcr, 3);
            uint8x8_t cbi = vshr_n_u8(vcb, 3);
            uint16x8_t uv_base = vmlal_u8(vmlal_u8(vshlq_n_u16(vmovl_u8(cri), 10),
                                                   cri, vdup_n_u8(65u)),
                                          cbi, vdup_n_u8(33u));

            /* Phase A: 8 EVEN pixels FIRST (warms L1 lines for adjacent odd pixels!) */
            uint8x8_t y0w = vsub_u8(vand_u8(vy.val[0], vdup_n_u8(7u)), vcge_u8(vy.val[0], vdup_n_u8(252u)));
            uint8x8_t cd0_v = vorr_u8(vorr_u8(vand_u8(vcge_u8(y0w, cbw), vdup_n_u8(4u)), m_cb_cr),
                                      vand_u8(vcge_u8(y0w, crw), vdup_n_u8(1u)));
            uint8x8_t e_mx = vmax_u8(y0w, cbw), e_mn = vmin_u8(y0w, cbw);
            uint8x8_t e_w1 = vmax_u8(e_mx, crw), e_t = vmin_u8(e_mx, crw);
            uint8x8_t e_w2 = vmax_u8(e_mn, e_t), e_w3 = vmin_u8(e_mn, e_t);
            uint8x8_t ek0  = vsub_u8(vdup_n_u8(8u), e_w1);
            uint8x8_t ek1  = vsub_u8(e_w1, e_w2);
            uint8x8_t ek2  = vsub_u8(e_w2, e_w3);
            uint8x8_t ek3  = e_w3;

            uint16_t idx0[8];
            uint8_t  cd0[8];
            vst1q_u16(idx0, vaddw_u8(uv_base, vshr_n_u8(vy.val[0], 3)));
            vst1_u8(cd0, cd0_v);

            uint8x16_t lo4 = neon_even4_interp33(lut4, idx0, cd0, ek0, ek1, ek2, ek3, tbl_01, tbl_23, vd0);
            uint8x16_t hi4 = neon_even4_interp33(lut4, idx0 + 4, cd0 + 4,
                                                 vext_u8(ek0, ek0, 4), vext_u8(ek1, ek1, 4),
                                                 vext_u8(ek2, ek2, 4), vext_u8(ek3, ek3, 4),
                                                 tbl_01, tbl_23, vd0);

            /* Phase B: 8 ODD pixels directly reading byte-0 (Y') of L1-warmed lut4! */
            uint8x8_t out_y1;
            {
                uint8x8_t y1w = vsub_u8(vand_u8(vy.val[1], vdup_n_u8(7u)), vcge_u8(vy.val[1], vdup_n_u8(252u)));
                uint8x8_t cd1_v = vorr_u8(vorr_u8(vand_u8(vcge_u8(y1w, cbw), vdup_n_u8(4u)), m_cb_cr),
                                          vand_u8(vcge_u8(y1w, crw), vdup_n_u8(1u)));
                uint8x8_t o_mx = vmax_u8(y1w, cbw), o_mn = vmin_u8(y1w, cbw);
                uint8x8_t o_w1 = vmax_u8(o_mx, crw), o_t = vmin_u8(o_mx, crw);
                uint8x8_t o_w2 = vmax_u8(o_mn, o_t), o_w3 = vmin_u8(o_mn, o_t);

                uint16_t idx1[8];
                uint8_t  cd1[8];
                vst1q_u16(idx1, vaddw_u8(uv_base, vshr_n_u8(vy.val[1], 3)));
                vst1_u8(cd1, cd1_v);

                uint8x8_t q0 = vdup_n_u8(0u), q1 = vdup_n_u8(0u);
                uint8x8_t q2 = vdup_n_u8(0u), q3 = vdup_n_u8(0u);
                const uint32_t *po;
                uint32_t off;
                #define GATHER_ODD33(L) \
                    po = lut4 + idx1[L]; off = TET_OFF33[cd1[L]]; \
                    q0 = vld1_lane_u8((const uint8_t *)po, q0, L); \
                    q1 = vld1_lane_u8((const uint8_t *)(po + (off & 0xFFFFu)), q1, L); \
                    q2 = vld1_lane_u8((const uint8_t *)(po + (off >> 16)), q2, L); \
                    q3 = vld1_lane_u8((const uint8_t *)(po + 1123u), q3, L)
                GATHER_ODD33(0); GATHER_ODD33(1); GATHER_ODD33(2); GATHER_ODD33(3);
                GATHER_ODD33(4); GATHER_ODD33(5); GATHER_ODD33(6); GATHER_ODD33(7);
                #undef GATHER_ODD33

                uint16x8_t acc_o = vmull_u8(q0, vsub_u8(vdup_n_u8(8u), o_w1));
                acc_o = vmlal_u8(acc_o, q1, vsub_u8(o_w1, o_w2));
                acc_o = vmlal_u8(acc_o, q2, vsub_u8(o_w2, o_w3));
                acc_o = vmlal_u8(acc_o, q3, o_w3);
                out_y1 = vshrn_n_u16(vaddq_u16(acc_o, vd1), 3);
            }

            uint8x16x2_t u0 = vuzpq_u8(lo4, hi4);
            uint8x8x2_t ycr = vuzp_u8(vget_low_u8(u0.val[0]), vget_high_u8(u0.val[0]));
            uint8x8x2_t cbz = vuzp_u8(vget_low_u8(u0.val[1]), vget_high_u8(u0.val[1]));

            uint8x8x2_t y_out = {{ ycr.val[0], out_y1 }};
            uint8x8x2_t c_out = {{ veor_u8(cbz.val[0], vdup_n_u8(0x80u)),
                                   veor_u8(ycr.val[1], vdup_n_u8(0x80u)) }};
            vst2_u8(y_row + x, y_out);
            vst2_u8((uint8_t *)(c_row + x), c_out);
        }

        /* Scalar tail for widths not divisible by 16 (e.g. 1620 = 101*16 + 4) */
        for (; x < w; x += 2u) {
            uint32_t cb_u = (uint32_t)((int32_t)c_row[x] + 128);
            uint32_t cr_u = (uint32_t)((int32_t)c_row[x + 1u] + 128);
            const uint32_t *p_uv = lut4 + (cr_u >> 3) * 1089u + (cb_u >> 3) * 33u;
            uint32_t cb_w = (cb_u & 7u) + (cb_u >= 252u ? 1u : 0u);
            uint32_t cr_w = (cr_u & 7u) + (cr_u >= 252u ? 1u : 0u);
            process_pair_ycbcr33(p_uv, y_row[x], y_row[x + 1u], cb_w, cr_w,
                                 cb_w >= cr_w, d0, d1, y_row + x, c_row + x);
        }

        uint32_t t2 = prof ? s5_prof_cyc() : 0u;
        if (y_cached) dcache_clean_span(y_row_va, span);
        if (c_cached) dcache_clean_span(c_row_va, span);
        if (prof) {
            uint32_t t3 = s5_prof_cyc();
            prof->cyc_inv += (uint64_t)(uint32_t)(t1 - t0);
            prof->cyc_pix += (uint64_t)(uint32_t)(t2 - t1);
            prof->cyc_cln += (uint64_t)(uint32_t)(t3 - t2);
        }
    }
}

/* 3-Core SMP worker entry (pinned to Core 1 / Core 2; 0% CPU in tslp_tsk(-1) when idle).
 * Exits cleanly back to firmware task_wrapper @ 0x0640308A (DORMANT) when s_job.shutdown == 1,
 * so hot-unload/reload never zeroes a live task's code or stack! */
static void smp_worker_entry(uint32_t idx) {
    rtos_tslp_tsk_fn fn_tslp = (rtos_tslp_tsk_fn)(uintptr_t)FN_TSLP_TSK;
    if (idx > 1u) idx = 0u;
    s5_atomic_or_u32(&s_job.alive_mask, 1u << idx);
    __asm__ volatile("dmb sy" ::: "memory");
    for (;;) {
        if (s_job.shutdown)
            break;
        (void)fn_tslp(-1); /* TMO_FEVR: zero CPU usage between shots */
        if (s_job.shutdown)
            break;
        s5_prof_pmu_enable();
        s_job.w_core[idx] = s5_prof_core_id();
        /* Dekker barrier: announce active_mask BEFORE checking running! */
        s5_atomic_or_u32(&s_job.active_mask, 1u << idx);
        __asm__ volatile("dmb sy" ::: "memory");
        if (s_job.running && !s_job.shutdown) {
            for (;;) {
                uint32_t r0 = s5_atomic_fetch_add_u32(&s_job.next_row, 16u);
                if (r0 >= s_job.h) break;
                uint32_t r1 = r0 + 16u;
                if (r1 > s_job.h) r1 = s_job.h;
                if (s_job.grid == 33u) {
                    apply_lut33_nv16_strip(s_job.y_va, s_job.c_va, s_job.w, r0, r1,
                                           s_job.ys, s_job.cs, s_job.y_cached,
                                           s_job.c_cached, s_job.use_dith,
                                           s_job.dith_mul, s_job.dith_add, 0);
                } else {
                    apply_lut17_nv16_strip(s_job.y_va, s_job.c_va, s_job.w, r0, r1,
                                           s_job.ys, s_job.cs, s_job.y_cached,
                                           s_job.c_cached, s_job.use_dith,
                                           s_job.dith_mul, s_job.dith_add, 0);
                }
                s_job.rows_done[idx + 1u] += (r1 - r0);
            }
            __asm__ volatile("dsb sy" ::: "memory");
        }
        __asm__ volatile("dmb sy" ::: "memory");
        s5_atomic_and_not_u32(&s_job.active_mask, 1u << idx);
        __asm__ volatile("dsb sy" ::: "memory");
    }
    s5_atomic_and_not_u32(&s_job.active_mask, 1u << idx);
    s5_atomic_and_not_u32(&s_job.alive_mask, 1u << idx);
    __asm__ volatile("dsb sy" ::: "memory");
}

/* Lazy 3-Core SMP thread pool initialization (auto-bypasses cleanly in single-core QEMU!) */
static void smp_ensure_init(uint32_t cur_core) {
    if (s_smp_state != 0u)
        return;

    uint32_t max_tid = *(const volatile uint32_t *)(uintptr_t)ADDR_RTOS_MAX_TID;
    if (max_tid < 16u || max_tid > 2048u) {
        /* Single-core QEMU or non-RTOS environment: safely stay in 1-core mode */
        s_smp_state = 2u;
        s_smp_workers = 0u;
        return;
    }

    rtos_cre_tsk_fn fn_cre = (rtos_cre_tsk_fn)(uintptr_t)FN_CRE_TSK;
    rtos_set_aff_fn fn_aff = (rtos_set_aff_fn)(uintptr_t)FN_SET_TSK_AFFINITY;
    rtos_sta_tsk_fn fn_sta = (rtos_sta_tsk_fn)(uintptr_t)FN_STA_TSK;
    rtos_get_pri_fn fn_pri = (rtos_get_pri_fn)(uintptr_t)FN_GET_PRI;

    uint32_t pri = 64u;
    if (fn_pri(0, &pri) != 0 || pri < 8u || pri > 240u)
        pri = 64u;
    /* Lower SMP worker priority slightly (larger numeric value = lower uITRON priority)
     * so background post-burst baking on Core 1/2 yields promptly to GUI & Playback zoom tasks
     * while keeping full 3-core throughput whenever the camera is idle. */
    uint32_t w_pri = pri + 4u;
    if (w_pri > 240u)
        w_pri = 240u;
    s_w_pri = w_pri;

    void *const volatile *tcb_tbl = (void *const volatile *)(uintptr_t)ADDR_RTOS_TCB_TBL;
    int32_t found[2] = { 0, 0 };
    uint32_t n_found = 0u;
    for (int32_t tid = (int32_t)max_tid; tid >= 1 && n_found < 2u; --tid) {
        if (tcb_tbl[tid - 1] == 0)
            found[n_found++] = tid;
    }
    if (n_found == 0u) {
        s_smp_state = 2u;
        s_smp_workers = 0u;
        return;
    }

    uint32_t c0 = (cur_core < 3u) ? cur_core : 0u;
    uint32_t other_cores[2] = { (c0 + 1u) % 3u, (c0 + 2u) % 3u };
    uint8_t active = 0u;

    for (uint32_t i = 0u; i < n_found; ++i) {
        S5Ctsk ctsk;
        ctsk.tskatr  = 0u; /* TA_HLNG (dormant) */
        ctsk.exinf   = i;
        ctsk.task    = (void *)(uintptr_t)smp_worker_entry;
        ctsk.itskpri = w_pri;
        ctsk.stksz   = (uint32_t)sizeof(s_w_stk[0]);
        ctsk.stk     = (void *)s_w_stk[i];

        int32_t tid = found[i];
        uint32_t aff_mask = 1u << other_cores[i];
        int32_t rc_cre = fn_cre(tid, &ctsk);
        int32_t rc_aff = (rc_cre == 0) ? fn_aff(tid, aff_mask) : -99;
        int32_t rc_sta = (rc_cre == 0 && rc_aff == 0) ? fn_sta(tid, i) : -99;

        s_w_rc[i * 3u + 0u] = rc_cre;
        s_w_rc[i * 3u + 1u] = rc_aff;
        s_w_rc[i * 3u + 2u] = rc_sta;

        if (rc_cre == 0 && rc_aff == 0 && rc_sta == 0) {
            s_w_tid[active] = tid;
            s_w_aff[active] = aff_mask;
            active++;
        }
    }

    s_smp_workers = active;
    s_smp_state = (active > 0u) ? 1u : 2u;
}

static void apply_lut17_nv16(uint32_t y_va, uint32_t c_va, uint32_t w, uint32_t h,
                             uint32_t ys, uint32_t cs, int y_cached, int c_cached, int use_dith,
                             uint32_t dith_mul, uint32_t dith_add,
                             S5ProfSession *out_prof) {
    Lut17StripProf sp = { 0u, 0u, 0u };
    uint32_t cur_core = s5_prof_core_id();
    uint64_t cyc_wait = 0u;
    uint8_t  smp_used = 0u;

    __asm__ volatile("dsb sy" ::: "memory");

    if (s_smp_en && h >= 64u)
        smp_ensure_init(cur_core);

    if (s_smp_en && s_smp_workers > 0u && h >= 64u) {
        smp_used = 1u;
        s_job.y_va         = y_va;
        s_job.c_va         = c_va;
        s_job.w            = w;
        s_job.h            = h;
        s_job.ys           = ys;
        s_job.cs           = cs;
        s_job.y_cached     = y_cached;
        s_job.c_cached     = c_cached;
        s_job.use_dith     = use_dith;
        s_job.dith_mul     = dith_mul;
        s_job.dith_add     = dith_add;
        s_job.grid         = s_lut_grid;
        s_job.next_row     = 0u;
        s_job.rows_done[0] = 0u;
        s_job.rows_done[1] = 0u;
        s_job.rows_done[2] = 0u;
        s_job.w_core[0]    = 9u;
        s_job.w_core[1]    = 9u;
        __asm__ volatile("dmb sy" ::: "memory");
        s_job.running      = 1u;
        __asm__ volatile("dmb sy" ::: "memory");

        rtos_wup_tsk_fn  fn_wup  = (rtos_wup_tsk_fn)(uintptr_t)FN_WUP_TSK;
        rtos_tslp_tsk_fn fn_tslp = (rtos_tslp_tsk_fn)(uintptr_t)FN_TSLP_TSK;
        for (uint32_t i = 0u; i < s_smp_workers; ++i)
            (void)fn_wup(s_w_tid[i]);

        /* Main core steals dynamic 16-row chunks in parallel with Core 1 & Core 2 */
        for (;;) {
            uint32_t r0 = s5_atomic_fetch_add_u32(&s_job.next_row, 16u);
            if (r0 >= h) break;
            uint32_t r1 = r0 + 16u;
            if (r1 > h) r1 = h;
            if (s_job.grid == 33u) {
                apply_lut33_nv16_strip(y_va, c_va, w, r0, r1, ys, cs,
                                       y_cached, c_cached, use_dith, dith_mul, dith_add, &sp);
            } else {
                apply_lut17_nv16_strip(y_va, c_va, w, r0, r1, ys, cs,
                                       y_cached, c_cached, use_dith, dith_mul, dith_add, &sp);
            }
            s_job.rows_done[0] += (r1 - r0);
        }

        /* Close dispatch BEFORE checking active_mask (deadlock-free Dekker barrier!) */
        s_job.running = 0u;
        __asm__ volatile("dmb sy" ::: "memory");

        uint32_t tw_prev = s5_prof_cyc();
        uint32_t spins = 0u;
        while (s_job.active_mask != 0u) {
            if (++spins < 4096u) {
                __asm__ volatile("yield" ::: "memory");
            } else {
                (void)fn_tslp(1); /* yield 1ms even in worst-case preemption */
                spins = 0u;
            }
            uint32_t tw_now = s5_prof_cyc();
            cyc_wait += (uint64_t)(uint32_t)(tw_now - tw_prev);
            tw_prev = tw_now;
        }
        uint32_t tw_end = s5_prof_cyc();
        cyc_wait += (uint64_t)(uint32_t)(tw_end - tw_prev);
    } else {
        if (s_lut_grid == 33u) {
            apply_lut33_nv16_strip(y_va, c_va, w, 0u, h, ys, cs,
                                   y_cached, c_cached, use_dith, dith_mul, dith_add, &sp);
        } else {
            apply_lut17_nv16_strip(y_va, c_va, w, 0u, h, ys, cs,
                                   y_cached, c_cached, use_dith, dith_mul, dith_add, &sp);
        }
        s_job.rows_done[0] = h;
        s_job.rows_done[1] = 0u;
        s_job.rows_done[2] = 0u;
        s_job.w_core[0]    = 9u;
        s_job.w_core[1]    = 9u;
    }

    __asm__ volatile("dsb sy" ::: "memory");

    if (out_prof) {
        out_prof->phase_cyc[PROF_PH_INV]  += sp.cyc_inv;
        out_prof->phase_cyc[PROF_PH_PIX]  += sp.cyc_pix;
        out_prof->phase_cyc[PROF_PH_CLN]  += sp.cyc_cln;
        out_prof->phase_cyc[PROF_PH_WAIT] += cyc_wait;
        out_prof->cpu_core      = cur_core;
        out_prof->core_work[0] += s_job.rows_done[0];
        out_prof->core_work[1] += s_job.rows_done[1];
        out_prof->core_work[2] += s_job.rows_done[2];
        out_prof->main_units   += w * s_job.rows_done[0];
        if (smp_used || out_prof->smp_used == 0u) {
            out_prof->w_core[0] = s_job.w_core[0];
            out_prof->w_core[1] = s_job.w_core[1];
        }
        out_prof->smp_used |= smp_used;
    }
}

static void apply_lut17_nv12(uint32_t y_va, uint32_t c_va, uint32_t w, uint32_t h,
                             uint32_t ys, uint32_t cs, int y_cached, int c_cached, int use_dith) {
    /* 4:2:0 NV12: 2 Y rows share 1 CbCr row; average output Cb/Cr across the 2 rows */
    uint32_t span = (w + 31u) & ~31u;
    for (uint32_t row = 0u; row + 1u < h; row += 2u) {
        uint32_t y0_va = y_va + row * ys;
        uint32_t y1_va = y_va + (row + 1u) * ys;
        uint32_t cr_va = c_va + (row >> 1) * cs;
        if (y_cached) {
            s_api->dcache_clean_inv(y0_va, span);
            s_api->dcache_clean_inv(y1_va, span);
        }
        if (c_cached) s_api->dcache_clean_inv(cr_va, span);

        uint8_t *y0_row = (uint8_t *)(uintptr_t)y0_va;
        uint8_t *y1_row = (uint8_t *)(uintptr_t)y1_va;
        int8_t  *c_row  = (int8_t  *)(uintptr_t)cr_va;
        const int is33  = (s_lut_grid == 33u);
        uint32_t d0a = is33 ? (use_dith ? 1u : 4u) : (use_dith ? 2u  : 8u);
        uint32_t d1a = is33 ? (use_dith ? 5u : 4u) : (use_dith ? 10u : 8u);
        uint32_t d0b = is33 ? (use_dith ? 7u : 4u) : (use_dith ? 14u : 8u);
        uint32_t d1b = is33 ? (use_dith ? 3u : 4u) : (use_dith ? 6u  : 8u);

        uint32_t x = 0u;
        for (; x + 8u <= w; x += 8u) {
            union { uint32_t u[2]; uint8_t b[8]; } ya, yb;
            union { uint32_t u[2]; int8_t  b[8]; } cb;
            uint32_t *y0w = (uint32_t *)(uintptr_t)(y0_row + x);
            uint32_t *y1w = (uint32_t *)(uintptr_t)(y1_row + x);
            uint32_t *cw  = (uint32_t *)(uintptr_t)(c_row + x);
            ya.u[0] = y0w[0]; ya.u[1] = y0w[1];
            yb.u[0] = y1w[0]; yb.u[1] = y1w[1];
            cb.u[0] = cw[0];  cb.u[1] = cw[1];
            for (uint32_t k = 0u; k < 8u; k += 2u) {
                uint32_t cb_u = (uint32_t)((int32_t)cb.b[k] + 128);
                uint32_t cr_u = (uint32_t)((int32_t)cb.b[k + 1u] + 128);
                int8_t ca[2], cb2[2];
                if (is33) {
                    const uint32_t *p_uv = s_lut_buf->ycbcr + (cr_u >> 3) * 1089u + (cb_u >> 3) * 33u;
                    uint32_t cb_w = (cb_u & 7u) + (cb_u >= 252u ? 1u : 0u);
                    uint32_t cr_w = (cr_u & 7u) + (cr_u >= 252u ? 1u : 0u);
                    process_pair_ycbcr33(p_uv, ya.b[k], ya.b[k + 1u], cb_w, cr_w,
                                         cb_w >= cr_w, d0a, d1a, ya.b + k, ca);
                    process_pair_ycbcr33(p_uv, yb.b[k], yb.b[k + 1u], cb_w, cr_w,
                                         cb_w >= cr_w, d0b, d1b, yb.b + k, cb2);
                } else {
                    const uint32_t *p_uv = s_lut_buf->ycbcr + (cr_u >> 4) * 289u + (cb_u >> 4) * 17u;
                    uint32_t cb_w = (cb_u & 15u) + (cb_u >= 248u ? 1u : 0u);
                    uint32_t cr_w = (cr_u & 15u) + (cr_u >= 248u ? 1u : 0u);
                    process_pair_ycbcr17(p_uv, ya.b[k], ya.b[k + 1u], cb_w, cr_w,
                                         cb_w >= cr_w, d0a, d1a, ya.b + k, ca);
                    process_pair_ycbcr17(p_uv, yb.b[k], yb.b[k + 1u], cb_w, cr_w,
                                         cb_w >= cr_w, d0b, d1b, yb.b + k, cb2);
                }
                cb.b[k]      = (int8_t)(((int32_t)ca[0] + (int32_t)cb2[0]) >> 1);
                cb.b[k + 1u] = (int8_t)(((int32_t)ca[1] + (int32_t)cb2[1]) >> 1);
            }
            y0w[0] = ya.u[0]; y0w[1] = ya.u[1];
            y1w[0] = yb.u[0]; y1w[1] = yb.u[1];
            cw[0]  = cb.u[0]; cw[1]  = cb.u[1];
        }
        for (; x < w; x += 2u) {
            uint32_t cb_u = (uint32_t)((int32_t)c_row[x] + 128);
            uint32_t cr_u = (uint32_t)((int32_t)c_row[x + 1u] + 128);
            int8_t ca[2], cb2[2];
            if (is33) {
                const uint32_t *p_uv = s_lut_buf->ycbcr + (cr_u >> 3) * 1089u + (cb_u >> 3) * 33u;
                uint32_t cb_w = (cb_u & 7u) + (cb_u >= 252u ? 1u : 0u);
                uint32_t cr_w = (cr_u & 7u) + (cr_u >= 252u ? 1u : 0u);
                process_pair_ycbcr33(p_uv, y0_row[x], y0_row[x + 1u], cb_w, cr_w,
                                     cb_w >= cr_w, d0a, d1a, y0_row + x, ca);
                process_pair_ycbcr33(p_uv, y1_row[x], y1_row[x + 1u], cb_w, cr_w,
                                     cb_w >= cr_w, d0b, d1b, y1_row + x, cb2);
            } else {
                const uint32_t *p_uv = s_lut_buf->ycbcr + (cr_u >> 4) * 289u + (cb_u >> 4) * 17u;
                uint32_t cb_w = (cb_u & 15u) + (cb_u >= 248u ? 1u : 0u);
                uint32_t cr_w = (cr_u & 15u) + (cr_u >= 248u ? 1u : 0u);
                process_pair_ycbcr17(p_uv, y0_row[x], y0_row[x + 1u], cb_w, cr_w,
                                     cb_w >= cr_w, d0a, d1a, y0_row + x, ca);
                process_pair_ycbcr17(p_uv, y1_row[x], y1_row[x + 1u], cb_w, cr_w,
                                     cb_w >= cr_w, d0b, d1b, y1_row + x, cb2);
            }
            c_row[x]      = (int8_t)(((int32_t)ca[0] + (int32_t)cb2[0]) >> 1);
            c_row[x + 1u] = (int8_t)(((int32_t)ca[1] + (int32_t)cb2[1]) >> 1);
        }

        if (y_cached) {
            s_api->dcache_clean(y0_va, span);
            s_api->dcache_clean(y1_va, span);
        }
        if (c_cached) s_api->dcache_clean(cr_va, span);
    }
}

/* ============================================================================
 * Retro 35mm Film Camera Quartz Red Date/Time Stamp (Pure Integer SDF + Glow)
 * ============================================================================ */

typedef struct {
    uint16_t year;
    uint8_t  month;
    uint8_t  day;
    uint8_t  hour;
    uint8_t  min;
    uint8_t  sec;
} S5ClockTime;

/* Read verified DC-S5 V2.9 live camera clock RAM struct (0x08AA047A, 2B-aligned).
 * Uses byte-wise double-read consistency loop (alignment-safe under -mno-unaligned-access). */
static void read_camera_clock(S5ClockTime *out) {
    const volatile uint8_t *p = (const volatile uint8_t *)(uintptr_t)ADDR_LIVE_CLOCK;
    uint8_t a[7], b[7];
    for (uint32_t tries = 0u; tries < 4u; ++tries) {
        for (uint32_t i = 0u; i < 7u; ++i) a[i] = p[i];
        __asm__ volatile("dmb sy" ::: "memory");
        for (uint32_t i = 0u; i < 7u; ++i) b[i] = p[i];
        int same = 1;
        for (uint32_t i = 0u; i < 7u; ++i) {
            if (a[i] != b[i]) { same = 0; break; }
        }
        if (same) break;
    }
    uint16_t yr = (uint16_t)((uint16_t)a[0] | ((uint16_t)a[1] << 8));
    if (yr >= 2000u && yr <= 2099u &&
        a[2] >= 1u && a[2] <= 12u &&
        a[3] >= 1u && a[3] <= 31u &&
        a[4] <= 23u && a[5] <= 59u && a[6] <= 59u) {
        out->year  = yr;
        out->month = a[2];
        out->day   = a[3];
        out->hour  = a[4];
        out->min   = a[5];
        out->sec   = a[6];
    } else {
        out->year  = 2026u;
        out->month = 1u;
        out->day   = 19u;
        out->hour  = 21u;
        out->min   = 34u;
        out->sec   = 0u;
    }
}

static void stamp_put_ch(char *out, uint32_t *pos, uint32_t cap, char c) {
    if (*pos + 1u < cap) {
        out[*pos] = c;
        (*pos)++;
        out[*pos] = '\0';
    }
}

static void stamp_put2(char *out, uint32_t *pos, uint32_t cap, uint32_t v, char pad) {
    uint32_t tens = (v / 10u) % 10u;
    uint32_t ones = v % 10u;
    if (tens == 0u && pad != '0') {
        if (pad != '\0')
            stamp_put_ch(out, pos, cap, pad);
    } else {
        stamp_put_ch(out, pos, cap, (char)('0' + tens));
    }
    stamp_put_ch(out, pos, cap, (char)('0' + ones));
}

static uint32_t format_stamp_text(int32_t fmt, const S5ClockTime *t, char *out, uint32_t cap) {
    uint32_t pos = 0u;
    if (cap == 0u) return 0u;
    out[0] = '\0';
    uint32_t yy = (uint32_t)(t->year % 100u);
    switch (fmt) {
    case 1: /* '26  1 19  (Classic 35mm Contax/Ricoh quartz date back) */
        stamp_put_ch(out, &pos, cap, '\'');
        stamp_put2(out, &pos, cap, yy, '0');
        stamp_put_ch(out, &pos, cap, ' ');
        stamp_put2(out, &pos, cap, t->month, ' ');
        stamp_put_ch(out, &pos, cap, ' ');
        stamp_put2(out, &pos, cap, t->day, ' ');
        break;
    case 2: /* 1 19 '26  (US M D 'YY) */
        stamp_put2(out, &pos, cap, t->month, '\0');
        stamp_put_ch(out, &pos, cap, ' ');
        stamp_put2(out, &pos, cap, t->day, ' ');
        stamp_put_ch(out, &pos, cap, ' ');
        stamp_put_ch(out, &pos, cap, '\'');
        stamp_put2(out, &pos, cap, yy, '0');
        break;
    case 3: /* 19 21:34  (Day + 24h Time) */
        stamp_put2(out, &pos, cap, t->day, ' ');
        stamp_put_ch(out, &pos, cap, ' ');
        stamp_put2(out, &pos, cap, t->hour, '0');
        stamp_put_ch(out, &pos, cap, ':');
        stamp_put2(out, &pos, cap, t->min, '0');
        break;
    case 4: /* '26 01 19  (Zero-padded 'YY MM DD) */
        stamp_put_ch(out, &pos, cap, '\'');
        stamp_put2(out, &pos, cap, yy, '0');
        stamp_put_ch(out, &pos, cap, ' ');
        stamp_put2(out, &pos, cap, t->month, '0');
        stamp_put_ch(out, &pos, cap, ' ');
        stamp_put2(out, &pos, cap, t->day, '0');
        break;
    case 5: /* 2026.01.19 */
        stamp_put2(out, &pos, cap, (uint32_t)(t->year / 100u), '0');
        stamp_put2(out, &pos, cap, yy, '0');
        stamp_put_ch(out, &pos, cap, '.');
        stamp_put2(out, &pos, cap, t->month, '0');
        stamp_put_ch(out, &pos, cap, '.');
        stamp_put2(out, &pos, cap, t->day, '0');
        break;
    case 6: /* '26 1 19 21:34 */
        stamp_put_ch(out, &pos, cap, '\'');
        stamp_put2(out, &pos, cap, yy, '0');
        stamp_put_ch(out, &pos, cap, ' ');
        stamp_put2(out, &pos, cap, t->month, '\0');
        stamp_put_ch(out, &pos, cap, ' ');
        stamp_put2(out, &pos, cap, t->day, '\0');
        stamp_put_ch(out, &pos, cap, ' ');
        stamp_put2(out, &pos, cap, t->hour, '0');
        stamp_put_ch(out, &pos, cap, ':');
        stamp_put2(out, &pos, cap, t->min, '0');
        break;
    default:
        break;
    }
    return pos;
}

/* Classic 7-segment LED bitmasks: bit0=a(top), 1=b(tr), 2=c(br), 3=d(bot), 4=e(bl), 5=f(tl), 6=g(mid) */
static const uint8_t SEG7_MASK[10] = {
    0x3Fu, /* 0 */
    0x06u, /* 1 (b+c right-aligned, authentic quartz LCD/LED spacing) */
    0x5Bu, /* 2 */
    0x4Fu, /* 3 */
    0x66u, /* 4 */
    0x6Du, /* 5 */
    0x7Du, /* 6 */
    0x07u, /* 7 */
    0x7Fu, /* 8 */
    0x6Fu  /* 9 */
};

static uint32_t glyph_advance_256(char ch) {
    if (ch >= '0' && ch <= '9') return 188u;
    if (ch == '\'')             return 96u;
    if (ch == ':')              return 104u;
    if (ch == '.')              return 96u;
    if (ch == ' ')              return 196u;
    return 120u;
}

typedef struct {
    int16_t gx0;
    int16_t gx1;
    int16_t gy0;
    int16_t gy1;
} S5StampSeg;

#define STAMP_TILE_W       256u
#define STAMP_R_HALO       64u

/* Static .bss stroke & 16B-aligned L1-resident tile exposure accumulators (2,816 B, zero stack!) */
static S5StampSeg s_stamp_segs[96];
static uint16_t   s_stamp_ec[2][STAMP_TILE_W] __attribute__((aligned(16)));
static uint16_t   s_stamp_eh[2][STAMP_TILE_W] __attribute__((aligned(16)));

static uint32_t build_stamp_segs(const char *text, uint32_t len, uint32_t *out_adv256) {
    uint32_t n = 0u;
    int32_t off = 0;
    for (uint32_t i = 0u; i < len; ++i) {
        char ch = text[i];
        if (ch >= '0' && ch <= '9') {
            uint8_t m = SEG7_MASK[ch - '0'];
            #define EMIT_SEG(x0, x1, y0, y1) do { \
                if (n < 96u) { \
                    s_stamp_segs[n].gx0 = (int16_t)(off + (x0)); \
                    s_stamp_segs[n].gx1 = (int16_t)(off + (x1)); \
                    s_stamp_segs[n].gy0 = (int16_t)(y0); \
                    s_stamp_segs[n].gy1 = (int16_t)(y1); \
                    ++n; \
                } \
            } while (0)
            /* Sculpted 35mm quartz 7-segment LED mask: full-span outer horizontal bars (x=38..114)
             * yield smooth rounded outer corners without boxy step-notches at 24MP, while vertical
             * gaps (50..104 / 152..206) produce the authentic crimson mid-waist pinch on 1/0/8. */
            if (m & 0x01u) EMIT_SEG( 38, 114,  24,  24); /* a (top) */
            if (m & 0x02u) EMIT_SEG(130, 130,  50, 104); /* b (tr)  */
            if (m & 0x04u) EMIT_SEG(130, 130, 152, 206); /* c (br)  */
            if (m & 0x08u) EMIT_SEG( 38, 114, 232, 232); /* d (bot) */
            if (m & 0x10u) EMIT_SEG( 22,  22, 152, 206); /* e (bl)  */
            if (m & 0x20u) EMIT_SEG( 22,  22,  50, 104); /* f (tl)  */
            if (m & 0x40u) EMIT_SEG( 42, 110, 128, 128); /* g (mid) */
            #undef EMIT_SEG
        } else if (ch == '\'') {
            if (n < 96u) {
                s_stamp_segs[n].gx0 = (int16_t)(off + 34);
                s_stamp_segs[n].gx1 = (int16_t)(off + 34);
                s_stamp_segs[n].gy0 = 0;
                s_stamp_segs[n].gy1 = 26;
                ++n;
            }
        } else if (ch == ':') {
            if (n + 1u < 96u) {
                s_stamp_segs[n].gx0 = (int16_t)(off + 50);
                s_stamp_segs[n].gx1 = (int16_t)(off + 50);
                s_stamp_segs[n].gy0 = 84;
                s_stamp_segs[n].gy1 = 84;
                ++n;
                s_stamp_segs[n].gx0 = (int16_t)(off + 50);
                s_stamp_segs[n].gx1 = (int16_t)(off + 50);
                s_stamp_segs[n].gy0 = 172;
                s_stamp_segs[n].gy1 = 172;
                ++n;
            }
        } else if (ch == '.') {
            if (n < 96u) {
                s_stamp_segs[n].gx0 = (int16_t)(off + 50);
                s_stamp_segs[n].gx1 = (int16_t)(off + 50);
                s_stamp_segs[n].gy0 = 224;
                s_stamp_segs[n].gy1 = 224;
                ++n;
            }
        }
        off += (int32_t)glyph_advance_256(ch);
    }
    *out_adv256 = (uint32_t)off;
    return n;
}

static inline void stamp_zero_tile_neon(uint16_t *ec_buf, uint16_t *eh_buf, uint32_t tw) {
    uint16x8_t vz = vdupq_n_u16(0u);
    for (uint32_t i = 0u; i < tw; i += 8u) {
        vst1q_u16(ec_buf + i, vz);
        vst1q_u16(eh_buf + i, vz);
    }
}

/* 100% ARMv7-A NEON 8-pixel optical PSF exposure accumulator (ZERO LUTs, ZERO scalar tail):
 *   Core PSF: ((clamp(1023 - d2, 0..1023) >> 2)^3) >> 16  (matches exp(-(d/16.5)^2.25) within ~1%)
 *   Halo PSF: ((clamp(4095 - d2, 0..4095) >> 4)^3) >> 16  (matches exp(-d2/(2*24.5^2)) within ~2%)
 * Lazily zeroes the 16B-aligned L1 tile buffers on first overlapping segment; returns 1 if hit. */
__attribute__((optimize("O3", "no-tree-loop-distribute-patterns")))
static int stamp_accum_tile_row_neon(uint32_t n_segs, int32_t gy, int32_t shear_q16,
                                     uint32_t ox, uint32_t dh, uint32_t step_x_q16,
                                     uint32_t tx0, uint32_t tx1,
                                     uint16_t *ec_buf, uint16_t *eh_buf) {
    uint32_t tw = tx1 - tx0;
    int32_t shear = shear_q16 >> 16;
    int dirty = 0;

    const int16x8_t vzero_s16 = vdupq_n_s16(0);
    const int16x8_t v64_s16   = vdupq_n_s16(64);
    const int16x8_t v1023_s16 = vdupq_n_s16(1023);
    const int16x8_t v4095_s16 = vdupq_n_s16(4095);
    const int32_t   st        = (int32_t)step_x_q16;
    const int32x4_t vstep8    = vdupq_n_s32(st * 8);

    for (uint32_t si = 0u; si < n_segs; ++si) {
        const S5StampSeg *s = &s_stamp_segs[si];
        int32_t dy = (gy < s->gy0) ? (s->gy0 - gy) : ((gy > s->gy1) ? (gy - s->gy1) : 0);
        if ((uint32_t)dy >= STAMP_R_HALO) continue;

        int32_t sx0 = (int32_t)s->gx0 + shear - (int32_t)STAMP_R_HALO;
        int32_t sx1 = (int32_t)s->gx1 + shear + (int32_t)STAMP_R_HALO;
        int32_t px0 = (int32_t)ox + ((sx0 * (int32_t)dh) >> 8) - 2;
        int32_t px1 = (int32_t)ox + (((sx1 * (int32_t)dh) + 255) >> 8) + 2;
        if (px0 < (int32_t)tx0) px0 = (int32_t)tx0;
        if (px1 > (int32_t)tx1) px1 = (int32_t)tx1;
        if (px0 >= px1) continue;

        if (!dirty) {
            stamp_zero_tile_neon(ec_buf, eh_buf, tw);
            dirty = 1;
        }

        uint32_t lx0 = ((uint32_t)px0 - tx0) & ~7u;
        uint32_t lx1 = (((uint32_t)px1 - tx0) + 7u) & ~7u;
        if (lx1 > tw) lx1 = tw;

        const int16x8_t vdy2  = vdupq_n_s16((int16_t)(dy * dy));
        const int16x8_t vsgx0 = vdupq_n_s16(s->gx0);
        const int16x8_t vsgx1 = vdupq_n_s16(s->gx1);

        int32_t g0 = ((int32_t)(tx0 + lx0) - (int32_t)ox) * st + (int32_t)(step_x_q16 >> 1) - shear_q16;
        int32x4_t vg_lo = vdupq_n_s32(g0);
        vg_lo = vsetq_lane_s32(g0 + st,     vg_lo, 1);
        vg_lo = vsetq_lane_s32(g0 + st * 2, vg_lo, 2);
        vg_lo = vsetq_lane_s32(g0 + st * 3, vg_lo, 3);
        int32x4_t vg_hi = vaddq_s32(vg_lo, vdupq_n_s32(st * 4));

        for (uint32_t lx = lx0; lx < lx1; lx += 8u) {
            int16x8_t vg = vcombine_s16(vshrn_n_s32(vg_lo, 16), vshrn_n_s32(vg_hi, 16));
            vg_lo = vaddq_s32(vg_lo, vstep8);
            vg_hi = vaddq_s32(vg_hi, vstep8);

            int16x8_t vdx = vmaxq_s16(vmaxq_s16(vsubq_s16(vsgx0, vg), vsubq_s16(vg, vsgx1)), vzero_s16);
            vdx = vminq_s16(vdx, v64_s16);
            int16x8_t vd2 = vmlaq_s16(vdy2, vdx, vdx);

            uint16x8_t vuc  = vshrq_n_u16(vreinterpretq_u16_s16(vmaxq_s16(vsubq_s16(v1023_s16, vd2), vzero_s16)), 2);
            uint16x8_t vuc2 = vshrq_n_u16(vmulq_u16(vuc, vuc), 8);
            uint16x8_t vuc3 = vshrq_n_u16(vmulq_u16(vuc2, vuc), 8);

            uint16x8_t vuh  = vshrq_n_u16(vreinterpretq_u16_s16(vmaxq_s16(vsubq_s16(v4095_s16, vd2), vzero_s16)), 4);
            uint16x8_t vuh2 = vshrq_n_u16(vmulq_u16(vuh, vuh), 8);
            uint16x8_t vuh3 = vshrq_n_u16(vmulq_u16(vuh2, vuh), 8);

            vst1q_u16(ec_buf + lx, vaddq_u16(vld1q_u16(ec_buf + lx), vuc3));
            vst1q_u16(eh_buf + lx, vaddq_u16(vld1q_u16(eh_buf + lx), vuh3));
        }
    }
    return dirty;
}

/* 100% ARMv7-A NEON 8-pixel photographic film H-D shoulder + BT.601 YCbCr<->RGB + Screen/DIR blend:
 *   - Evaluates 8 pixels simultaneously with ZERO LUT lookups and ZERO scalar branches.
 *   - Packs BT.601 coefficients into 3 D-registers (v*_lane_*) + vshl #6 for *64 to avoid spills.
 *   - Bit-exact pass-through on untouched lanes (ec|eh == 0) via hardware VBSL mask.
 *   - Returns 8 output Y bytes + 4 pairwise-summed Cb/Cr int16x4 lanes for 4:2:2 or 4:2:0 writeback. */
static inline void quartz_blend_8px_neon(uint8x8_t vy_orig, int8x8_t vcb_orig8, int8x8_t vcr_orig8,
                                         uint16x8_t vec, uint16x8_t veh,
                                         uint8x8_t *vy_out, int16x4_t *vcb_pair, int16x4_t *vcr_pair) {
    const uint16x8_t v255_u16 = vdupq_n_u16(255u);
    const uint16x8_t v256_u16 = vdupq_n_u16(256u);
    const int16x8_t  vzero_s  = vdupq_n_s16(0);
    const int16x8_t  v255_s   = vdupq_n_s16(255);

    static const int16_t  COEF_YUV[4] = { 180, 44, 92, 227 };
    static const int16_t  COEF_C[4]   = { -22, -42, -54, -10 };
    static const uint16_t COEF_Y[4]   = { 77u, 150u, 29u, 56u };
    const int16x4_t  vcyuv = vld1_s16(COEF_YUV);
    const int16x4_t  vcc   = vld1_s16(COEF_C);
    const uint16x4_t vcy   = vld1_u16(COEF_Y);

    /* 1. Film H-D shoulder emission curves (R saturates first; G/B steeper toe -> deep red halo!) */
    uint16x8_t ver  = vminq_u16(vaddq_u16(vec, vshrq_n_u16(veh, 2)), vdupq_n_u16(474u));
    uint16x8_t vxr  = vshrq_n_u16(vmulq_n_u16(ver, 138u), 8);
    uint16x8_t vtr  = vsubq_u16(v255_u16, vxr);
    uint16x8_t vtr2 = vshrq_n_u16(vmulq_u16(vtr, vtr), 8);
    uint16x8_t vtr4 = vshrq_n_u16(vmulq_u16(vtr2, vtr2), 8);
    uint16x8_t vemr = vshrq_n_u16(vmulq_n_u16(vsubq_u16(v255_u16, vtr4), 243u), 8);

    uint16x8_t veg  = vminq_u16(vaddq_u16(vec, vshrq_n_u16(veh, 4)), vdupq_n_u16(296u));
    uint16x8_t vsg  = vshrq_n_u16(vmulq_n_u16(veg, 220u), 8);
    uint16x8_t vsg2 = vshrq_n_u16(vmulq_u16(vsg, vsg), 8);
    uint16x8_t vig  = vsubq_u16(v255_u16, vsg2);
    uint16x8_t vemg = vshrq_n_u16(vmulq_n_u16(vsubq_u16(v255_u16, vshrq_n_u16(vmulq_u16(vig, vig), 8)), 49u), 8);

    uint16x8_t veb  = vminq_u16(vec, vdupq_n_u16(314u));
    uint16x8_t vsb  = vshrq_n_u16(vmulq_n_u16(veb, 208u), 8);
    uint16x8_t vsb2 = vshrq_n_u16(vmulq_u16(vsb, vsb), 8);
    uint16x8_t vsb3 = vshrq_n_u16(vmulq_u16(vsb2, vsb), 8);
    uint16x8_t vib  = vsubq_u16(v255_u16, vsb3);
    uint16x8_t vemb = vshrq_n_u16(vmulq_n_u16(vsubq_u16(v255_u16, vshrq_n_u16(vmulq_u16(vib, vib), 8)), 26u), 8);

    /* 2. Fast Q7 BT.601 YCbCr -> RGB (100% int16x8_t, zero 32-bit widening!) */
    int16x8_t vy_s  = vreinterpretq_s16_u16(vmovl_u8(vy_orig));
    int16x8_t vcb_s = vmovl_s8(vcb_orig8);
    int16x8_t vcr_s = vmovl_s8(vcr_orig8);

    int16x8_t vr_s = vaddq_s16(vy_s, vrshrq_n_s16(vmulq_lane_s16(vcr_s, vcyuv, 0), 7));
    int16x8_t vg_s = vsubq_s16(vy_s, vrshrq_n_s16(vmlaq_lane_s16(vmulq_lane_s16(vcb_s, vcyuv, 1), vcr_s, vcyuv, 2), 7));
    int16x8_t vb_s = vaddq_s16(vy_s, vrshrq_n_s16(vmulq_lane_s16(vcb_s, vcyuv, 3), 7));

    uint16x8_t vr = vreinterpretq_u16_s16(vminq_s16(vmaxq_s16(vr_s, vzero_s), v255_s));
    uint16x8_t vg = vreinterpretq_u16_s16(vminq_s16(vmaxq_s16(vg_s, vzero_s), v255_s));
    uint16x8_t vb = vreinterpretq_u16_s16(vminq_s16(vmaxq_s16(vb_s, vzero_s), v255_s));

    /* 3. Photographic Screen blend + gentle DIR red-layer dye suppression on G/B (56/256) */
    uint16x8_t vatt = vsubq_u16(v256_u16, vshrq_n_u16(vmulq_lane_u16(vemr, vcy, 3), 8));
    uint16x8_t vga  = vshrq_n_u16(vmulq_u16(vg, vatt), 8);
    uint16x8_t vba  = vshrq_n_u16(vmulq_u16(vb, vatt), 8);

    uint16x8_t vnr = vaddq_u16(vr,  vshrq_n_u16(vmulq_u16(vsubq_u16(v255_u16, vr),  vemr), 8));
    uint16x8_t vng = vaddq_u16(vga, vshrq_n_u16(vmulq_u16(vsubq_u16(v255_u16, vga), vemg), 8));
    uint16x8_t vnb = vaddq_u16(vba, vshrq_n_u16(vmulq_u16(vsubq_u16(v255_u16, vba), vemb), 8));

    /* 4. Fast Q7/Q8 BT.601 RGB -> YCbCr (exact neutral gray Cb=Cr=0, *64 via shift!) */
    uint16x8_t vy_sum = vmlaq_lane_u16(vmlaq_lane_u16(vmulq_lane_u16(vnr, vcy, 0), vng, vcy, 1), vnb, vcy, 2);
    uint8x8_t  vy_new = vqrshrn_n_u16(vy_sum, 8);

    int16x8_t nr_s = vreinterpretq_s16_u16(vnr);
    int16x8_t ng_s = vreinterpretq_s16_u16(vng);
    int16x8_t nb_s = vreinterpretq_s16_u16(vnb);
    int16x8_t vcb_sum = vmlaq_lane_s16(vmlaq_lane_s16(vshlq_n_s16(nb_s, 6), nr_s, vcc, 0), ng_s, vcc, 1);
    int16x8_t vcr_sum = vmlaq_lane_s16(vmlaq_lane_s16(vshlq_n_s16(nr_s, 6), ng_s, vcc, 2), nb_s, vcc, 3);
    int8x8_t  vcb_new = vqrshrn_n_s16(vcb_sum, 7);
    int8x8_t  vcr_new = vqrshrn_n_s16(vcr_sum, 7);

    /* 5. Bit-exact pass-through on untouched pixels & hardware pairwise chroma sum */
    uint16x8_t vor   = vorrq_u16(vec, veh);
    uint8x8_t  vmask = vmovn_u16(vtstq_u16(vor, vor));
    *vy_out   = vbsl_u8(vmask, vy_new, vy_orig);
    *vcb_pair = vpaddl_s8(vbsl_s8(vmask, vcb_new, vcb_orig8));
    *vcr_pair = vpaddl_s8(vbsl_s8(vmask, vcr_new, vcr_orig8));
}

__attribute__((optimize("O3", "no-tree-loop-distribute-patterns"), noinline))
static void apply_quartz_date_stamp(uint32_t y_va, uint32_t c_va,
                                    uint32_t w, uint32_t h,
                                    uint32_t ys, uint32_t cs,
                                    uint32_t fmt_48, int y_cached, int c_cached,
                                    int need_inv) {
    S5ClockTime clk;
    read_camera_clock(&clk);
    char text[20];
    uint32_t len = format_stamp_text(s_stamp_fmt, &clk, text, (uint32_t)sizeof(text));
    if (len == 0u || len > 18u)
        return;

    uint32_t total_adv256 = 0u;
    uint32_t n_segs = build_stamp_segs(text, len, &total_adv256);
    if (n_segs == 0u)
        return;

    /* Reference-calibrated 35mm quartz digit height: Small=2.5%, Medium=3.2% (exact match), Large=4.2% of H */
    static const uint32_t SIZE_PM[3] = { 25u, 32u, 42u };
    uint32_t sz_idx = (s_stamp_size >= 0 && s_stamp_size <= 2) ? (uint32_t)s_stamp_size : 1u;
    uint32_t dh = (h * SIZE_PM[sz_idx]) / 1000u;
    if (dh < 20u)  dh = 20u;
    if (dh > 320u) dh = 320u;

    /* Trim trailing inter-digit kerning on the rightmost character */
    if (total_adv256 > 40u) total_adv256 -= 40u;

    uint32_t text_w   = (total_adv256 * dh + 128u) >> 8;
    uint32_t pad_px   = ((STAMP_R_HALO * dh) >> 8) + 4u;
    /* Authentic 35mm film-gate margins expressed relative to frame height H:
     * On 3:2 (6000x4000 / 1024x682): margin_r = 32.2%*H = 21.5%*W, margin_b = 8.7%*H!
     * Automatically stays proportional on 16:9 / 4:3 and clamps gracefully on narrow/portrait frames. */
    uint32_t margin_r = (h * 322u) / 1000u;
    uint32_t margin_b = (h * 87u)  / 1000u;
    if (text_w + pad_px * 2u + 16u >= w) return;
    if (dh + margin_b + pad_px * 2u + 8u >= h) return;
    uint32_t max_mr = w - text_w - pad_px * 2u - 16u;
    if (margin_r > max_mr) {
        uint32_t fallback_mr = w / 12u;
        margin_r = (fallback_mr < max_mr) ? fallback_mr : max_mr;
    }

    uint32_t ox = w - margin_r - text_w;
    uint32_t oy = h - margin_b - dh;

    uint32_t bx0 = (ox > pad_px) ? (ox - pad_px) : 0u;
    uint32_t bx1 = ox + text_w + pad_px + 2u;
    uint32_t by0 = (oy > pad_px) ? (oy - pad_px) : 0u;
    uint32_t by1 = oy + dh + pad_px + 2u;
    /* Align horizontal bounds to 8px NEON vectors (zero scalar tail loops!) */
    bx0 &= ~7u;
    bx1 = (bx1 + 7u) & ~7u;
    if (bx1 > w) bx1 = w & ~7u;
    by0 &= ~1u;
    by1 = (by1 + 1u) & ~1u;
    if (by1 > h) by1 = h & ~1u;
    if (bx0 >= bx1 || by0 >= by1) return;

    /* Fixed-point X reciprocal (Q16): eliminates ALL inner-loop integer divisions! */
    uint32_t step_x_q16 = (256u << 16) / dh;

    /* Cache-line aligned horizontal span for fast inline per-row D-Cache sync */
    uint32_t ca_off  = bx0 & ~31u;
    uint32_t ca_end  = (bx1 + 31u) & ~31u;
    uint32_t ca_span = ca_end - ca_off;

    if (fmt_48 != 0u) {
        /* NV16 4:2:2: 100% 8-pixel NEON PSF accumulation + 8-pixel NEON film Screen composite */
        for (uint32_t y = by0; y < by1; ++y) {
            int32_t gy        = (((int32_t)y - (int32_t)oy) * 2 + 1) * 128 / (int32_t)dh;
            int32_t shear_q16 = ((256 - gy) * 14) << 8;
            uint32_t y_row_va = y_va + y * ys;
            uint32_t c_row_va = c_va + y * cs;
            uint8_t *y_row    = (uint8_t *)(uintptr_t)y_row_va;
            int8_t  *c_row    = (int8_t  *)(uintptr_t)c_row_va;
            int row_dirty     = 0;

            for (uint32_t tx0 = bx0; tx0 < bx1; tx0 += STAMP_TILE_W) {
                uint32_t tx1 = tx0 + STAMP_TILE_W;
                if (tx1 > bx1) tx1 = bx1;
                if (!stamp_accum_tile_row_neon(n_segs, gy, shear_q16, ox, dh, step_x_q16,
                                               tx0, tx1, s_stamp_ec[0], s_stamp_eh[0]))
                    continue;

                if (!row_dirty) {
                    if (need_inv) {
                        if (y_cached) dcache_clean_inv_span(y_row_va + ca_off, ca_span);
                        if (c_cached) dcache_clean_inv_span(c_row_va + ca_off, ca_span);
                        if (y_cached || c_cached) __asm__ volatile("dsb sy" ::: "memory");
                    }
                    row_dirty = 1;
                }

                uint32_t tw = tx1 - tx0;
                for (uint32_t lx = 0u; lx < tw; lx += 8u) {
                    uint16x8_t vec = vld1q_u16(s_stamp_ec[0] + lx);
                    uint16x8_t veh = vld1q_u16(s_stamp_eh[0] + lx);
                    uint16x8_t vor = vorrq_u16(vec, veh);
                    uint32x2_t v32 = vorr_u32(vreinterpret_u32_u16(vget_low_u16(vor)),
                                              vreinterpret_u32_u16(vget_high_u16(vor)));
                    if ((vget_lane_u32(v32, 0) | vget_lane_u32(v32, 1)) == 0u) continue;

                    uint32_t x = tx0 + lx;
                    int8x8_t vc8 = vld1_s8(c_row + x);
                    int8x8x2_t vuzp = vuzp_s8(vc8, vc8);
                    int8x8_t vcb8 = vzip_s8(vuzp.val[0], vuzp.val[0]).val[0];
                    int8x8_t vcr8 = vzip_s8(vuzp.val[1], vuzp.val[1]).val[0];

                    uint8x8_t vy_out;
                    int16x4_t vcb_p, vcr_p;
                    quartz_blend_8px_neon(vld1_u8(y_row + x), vcb8, vcr8, vec, veh,
                                          &vy_out, &vcb_p, &vcr_p);
                    vst1_u8(y_row + x, vy_out);

                    int16x4_t vcb_h = vshr_n_s16(vcb_p, 1);
                    int16x4_t vcr_h = vshr_n_s16(vcr_p, 1);
                    int8x8_t  vcb4  = vmovn_s16(vcombine_s16(vcb_h, vcb_h));
                    int8x8_t  vcr4  = vmovn_s16(vcombine_s16(vcr_h, vcr_h));
                    vst1_s8(c_row + x, vzip_s8(vcb4, vcr4).val[0]);
                }
            }
            if (row_dirty) {
                if (y_cached) dcache_clean_span(y_row_va + ca_off, ca_span);
                if (c_cached) dcache_clean_span(c_row_va + ca_off, ca_span);
            }
        }
    } else {
        /* NV12 4:2:0: 100% 8x2-pixel NEON PSF accumulation + 8x2-pixel NEON film composite */
        for (uint32_t y = by0; y < by1; y += 2u) {
            int32_t gy0        = (((int32_t)y - (int32_t)oy) * 2 + 1) * 128 / (int32_t)dh;
            int32_t gy1        = (((int32_t)(y + 1u) - (int32_t)oy) * 2 + 1) * 128 / (int32_t)dh;
            int32_t shear0_q16 = ((256 - gy0) * 14) << 8;
            int32_t shear1_q16 = ((256 - gy1) * 14) << 8;
            uint32_t y0_va     = y_va + y * ys;
            uint32_t y1_va     = y0_va + ys;
            uint32_t cr_va     = c_va + (y >> 1) * cs;
            uint8_t *y0_row    = (uint8_t *)(uintptr_t)y0_va;
            uint8_t *y1_row    = (uint8_t *)(uintptr_t)y1_va;
            int8_t  *c_row     = (int8_t  *)(uintptr_t)cr_va;
            int row_dirty      = 0;

            for (uint32_t tx0 = bx0; tx0 < bx1; tx0 += STAMP_TILE_W) {
                uint32_t tx1 = tx0 + STAMP_TILE_W;
                if (tx1 > bx1) tx1 = bx1;
                uint32_t tw = tx1 - tx0;
                int d0 = stamp_accum_tile_row_neon(n_segs, gy0, shear0_q16, ox, dh, step_x_q16,
                                                   tx0, tx1, s_stamp_ec[0], s_stamp_eh[0]);
                int d1 = stamp_accum_tile_row_neon(n_segs, gy1, shear1_q16, ox, dh, step_x_q16,
                                                   tx0, tx1, s_stamp_ec[1], s_stamp_eh[1]);
                if (!d0 && !d1) continue;
                if (!d0) stamp_zero_tile_neon(s_stamp_ec[0], s_stamp_eh[0], tw);
                if (!d1) stamp_zero_tile_neon(s_stamp_ec[1], s_stamp_eh[1], tw);

                if (!row_dirty) {
                    if (need_inv) {
                        if (y_cached) {
                            dcache_clean_inv_span(y0_va + ca_off, ca_span);
                            dcache_clean_inv_span(y1_va + ca_off, ca_span);
                        }
                        if (c_cached) dcache_clean_inv_span(cr_va + ca_off, ca_span);
                        if (y_cached || c_cached) __asm__ volatile("dsb sy" ::: "memory");
                    }
                    row_dirty = 1;
                }

                for (uint32_t lx = 0u; lx < tw; lx += 8u) {
                    uint16x8_t vec0 = vld1q_u16(s_stamp_ec[0] + lx);
                    uint16x8_t veh0 = vld1q_u16(s_stamp_eh[0] + lx);
                    uint16x8_t vec1 = vld1q_u16(s_stamp_ec[1] + lx);
                    uint16x8_t veh1 = vld1q_u16(s_stamp_eh[1] + lx);
                    uint16x8_t vor  = vorrq_u16(vorrq_u16(vec0, veh0), vorrq_u16(vec1, veh1));
                    uint32x2_t v32  = vorr_u32(vreinterpret_u32_u16(vget_low_u16(vor)),
                                               vreinterpret_u32_u16(vget_high_u16(vor)));
                    if ((vget_lane_u32(v32, 0) | vget_lane_u32(v32, 1)) == 0u) continue;

                    uint32_t x = tx0 + lx;
                    int8x8_t vc8 = vld1_s8(c_row + x);
                    int8x8x2_t vuzp = vuzp_s8(vc8, vc8);
                    int8x8_t vcb8 = vzip_s8(vuzp.val[0], vuzp.val[0]).val[0];
                    int8x8_t vcr8 = vzip_s8(vuzp.val[1], vuzp.val[1]).val[0];

                    uint8x8_t vy0_out, vy1_out;
                    int16x4_t vcb0_p, vcr0_p, vcb1_p, vcr1_p;
                    quartz_blend_8px_neon(vld1_u8(y0_row + x), vcb8, vcr8, vec0, veh0,
                                          &vy0_out, &vcb0_p, &vcr0_p);
                    quartz_blend_8px_neon(vld1_u8(y1_row + x), vcb8, vcr8, vec1, veh1,
                                          &vy1_out, &vcb1_p, &vcr1_p);
                    vst1_u8(y0_row + x, vy0_out);
                    vst1_u8(y1_row + x, vy1_out);

                    int16x4_t vcb_q = vrshr_n_s16(vadd_s16(vcb0_p, vcb1_p), 2);
                    int16x4_t vcr_q = vrshr_n_s16(vadd_s16(vcr0_p, vcr1_p), 2);
                    int8x8_t  vcb4  = vmovn_s16(vcombine_s16(vcb_q, vcb_q));
                    int8x8_t  vcr4  = vmovn_s16(vcombine_s16(vcr_q, vcr_q));
                    vst1_s8(c_row + x, vzip_s8(vcb4, vcr4).val[0]);
                }
            }
            if (row_dirty) {
                if (y_cached) {
                    dcache_clean_span(y0_va + ca_off, ca_span);
                    dcache_clean_span(y1_va + ca_off, ca_span);
                }
                if (c_cached) dcache_clean_span(cr_va + ca_off, ca_span);
            }
        }
    }
}

/* If (coarse_ys, coarse_cs, coarse_h) is a row-decimated view of (fine_ys, fine_cs, fine_h) on the
 * same buffer -- stride * k (k in 2..8) and MCU-aligned height -- return k, else 0.
 * Verified DC-S5 V2.9 03_program.bin:
 *   0x0654B760: est_h = ((fine_h / k) + 7) & ~7  (8-row MCU align up)
 *   0x06541D46: est_h = (fine_h / k) & ~7        (8-row MCU align down)
 * Accepting +-16 rows around fine_h / k covers floor, ceil, MCU-8, and MCU-16 rounding. */
static uint32_t decimation_step(uint32_t coarse_ys, uint32_t coarse_cs, uint32_t coarse_h,
                                uint32_t fine_ys, uint32_t fine_cs, uint32_t fine_h) {
    if (fine_ys == 0u || fine_cs == 0u || coarse_ys % fine_ys != 0u)
        return 0u;
    uint32_t k = coarse_ys / fine_ys;
    if (k < 2u || k > 8u || coarse_cs != k * fine_cs)
        return 0u;
    uint32_t base_h = fine_h / k;
    uint32_t lo_h = (base_h > 16u) ? (base_h - 16u) : 1u;
    uint32_t hi_h = ((fine_h + k - 1u) / k) + 16u;
    if (coarse_h < lo_h || coarse_h > hi_h)
        return 0u;
    return k;
}

/* Fast 4-point FNV-1a fingerprint across row 0 of Y and C (row 0 is baked by both decimated
 * estimate passes and full passes) to detect fresh ISP DMA writes into a reused DRAM pool buffer. */
static uint32_t sample_row0_fp(uint32_t y_va, uint32_t c_va, uint32_t w,
                               int y_cached, int c_cached, int do_inv) {
    uint32_t h = 0x811C9DC5u;
    uint32_t max_off = (w >= 4u) ? ((w - 4u) & ~3u) : 0u;
    for (uint32_t i = 0u; i < 4u; ++i) {
        uint32_t off = ((max_off * i) / 3u) & ~3u;
        uint32_t ya = y_va + off;
        uint32_t ca = c_va + off;
        if (do_inv) {
            if (y_cached) s_api->dcache_clean_inv(ya & ~31u, 32u);
            if (c_cached) s_api->dcache_clean_inv(ca & ~31u, 32u);
            if (y_cached || c_cached) __asm__ volatile("dsb sy" ::: "memory");
        }
        h = (h ^ *(const volatile uint32_t *)(uintptr_t)ya) * 0x01000193u;
        h = (h ^ *(const volatile uint32_t *)(uintptr_t)ca) * 0x01000193u;
    }
    return h;
}

/* Fair ticket lock serializing concurrent CH 0 (0x06890C2C) and CH 1 (0x063BE8D0) CDU tasks
 * before they touch shared SMP job state, profiler, or diagnostic ring. */
static void cdu_lock_acquire(void) {
    uint32_t my_ticket = s5_atomic_fetch_add_u32(&s_cdu_lock_next, 1u);
    uint32_t spins = 0u;
    while (s_cdu_lock_now != my_ticket) {
        if (++spins < 1024u) {
            __asm__ volatile("yield" ::: "memory");
        } else {
            if (s_api && s_api->yield_ms)
                s_api->yield_ms(1u);
            spins = 0u;
        }
    }
    __asm__ volatile("dmb sy" ::: "memory");
}

static void cdu_lock_release(void) {
    __asm__ volatile("dmb sy" ::: "memory");
    s_cdu_lock_now = s_cdu_lock_now + 1u;
    __asm__ volatile("dsb sy" ::: "memory");
}

static CduPrevState *prev_alloc_slot(uint32_t y_va, uint32_t c_va) {
    CduPrevState *empty  = 0;
    CduPrevState *oldest = &s_prev[0];
    for (uint32_t i = 0u; i < CDU_PREV_SLOTS; ++i) {
        CduPrevState *ps = &s_prev[i];
        if (ps->y_va == y_va && ps->c_va == c_va)
            return ps;
        if (ps->y_va == 0u && !empty)
            empty = ps;
        if (ps->y_va != 0u && (int32_t)(ps->seq - oldest->seq) < 0)
            oldest = ps;
    }
    return empty ? empty : oldest;
}

static void lut17_cdu_process(uint8_t site, void *param) {
    if (!param)
        return;

    const unsigned char *p = (const unsigned char *)param;
    uint32_t ch        = get32_le(p + 0x00u);
    uint32_t y_addr    = get32_le(p + 0x04u);
    uint32_t c_addr    = get32_le(p + 0x08u);
    uint32_t w         = get32_le(p + 0x20u);
    uint32_t h         = get32_le(p + 0x24u);
    uint32_t y_stride  = (get32_le(p + 0x28u) + 127u) & ~127u;
    uint32_t c_stride  = (get32_le(p + 0x2Cu) + 127u) & ~127u;
    uint32_t packed    = get32_le(p + 0x3Cu);
    uint32_t fmt_44    = get32_le(p + 0x44u);
    uint32_t fmt_48    = get32_le(p + 0x48u);
    uint32_t dual_4c   = get32_le(p + 0x4Cu);
    /* Verified 03_program.bin @ 0x0689011E..0x0689018A:
     * param+0x58 is CDU HW bit-19 size-limit enable, which is ALSO set on non-estimate final
     * encodes (e.g. 0x06890B54 case 2). Only param+0x74 == 0xFFFFFFFF (unlimited dummy
     * bitstream) uniquely identifies hardware rate-control estimate passes (Mode 0 & Mode 3). */
    int      hw_is_est = (get32_le(p + 0x74u) == 0xFFFFFFFFu);

    uint32_t slot = s_diag_wr % DIAG_RING_MAX;
    Lut17DiagRec *rec = &s_diag_ring[slot];
    rec->site     = site;
    rec->ch       = (uint8_t)ch;
    rec->status   = 0u;
    rec->fmt_48   = (uint8_t)fmt_48;
    rec->w        = (uint16_t)w;
    rec->h        = (uint16_t)h;
    rec->ys       = (uint16_t)y_stride;
    rec->cs       = (uint16_t)c_stride;
    rec->y_addr   = y_addr;
    rec->c_addr   = c_addr;
    rec->y_va     = 0u;
    rec->packed   = (uint8_t)packed;
    rec->fmt_44   = (uint8_t)fmt_44;
    rec->grid     = 0u;
    rec->cached   = 0u;
    rec->y_sample = 0u;
    rec->c_sample = 0u;
    rec->dt_ms    = 0u;

    int do_stamp = (s_stamp_fmt > 0);
    int do_lut   = (s_enabled && s_lut_ready && s_lut_buf != 0 && s_strength > 0);
    (void)dual_4c;

    uint8_t photo_style = *(const volatile uint8_t *)(uintptr_t)ADDR_PHOTO_STYLE;
    int style_ok = s_all_styles || (photo_style == 0x0Au) || (photo_style == 0x0Bu) ||
                   (photo_style >= 0x1Eu && photo_style <= 0x27u);
    if (!style_ok)
        do_lut = 0;

    if (!do_lut && !do_stamp) {
        uint8_t st = (!s_enabled || !s_lut_ready || s_strength <= 0) ? 1u : 2u;
        rec->status = st;
        s_last_skip = (uint32_t)st;
        s_diag_wr++;
        return;
    }

    /* Filter: semi-planar Y+CbCr (packed==0), still/review photos (>= 1024x512).
     * Stride cap 65408 (max 128B-aligned uint16_t) covers 24MP 6000x4000 k=3 (18048) up to
     * w=8192 k=7 (57344). Only NV12 requires even height; NV16 rows are vertically independent.
     * NEVER wipe s_prev here: 160x120 EXIF thumbnails frequently interleave on the SAME CDU
     * channel between Pass 1 (estimate) and Pass 2 (final) of a 24MP still frame! */
    if (packed != 0u || w < 1024u || w > 8192u || (w & 1u) ||
        h < 512u || h > 6144u || (fmt_48 == 0u && (h & 1u)) ||
        y_stride < w || y_stride > 65408u || c_stride < w || c_stride > 65408u) {
        rec->status = 3u;
        s_last_skip = 3u;
        s_diag_wr++;
        return;
    }

    uint32_t nat_stride = (w + 127u) & ~127u;
    int      decimated  = (y_stride >= 2u * nat_stride && c_stride >= 2u * nat_stride);
    uint32_t est_k      = 1u;
    if (decimated && (y_stride % nat_stride) == 0u) {
        uint32_t q = y_stride / nat_stride;
        if (q >= 2u && q <= 8u && c_stride == q * nat_stride)
            est_k = q;
    }
    int      is_est     = hw_is_est || decimated;

    uint32_t bake_h   = h;
    uint32_t c_h      = (fmt_48 != 0u) ? bake_h : (bake_h >> 1);
    uint32_t row_span = (w + 31u) & ~31u;
    uint32_t y_bytes  = (bake_h - 1u) * y_stride + row_span;
    uint32_t c_bytes  = (c_h - 1u) * c_stride + row_span;
    int y_cached = 0, c_cached = 0;
    uint32_t y_va = cdu_addr_to_cpu_va(y_addr, y_bytes, &y_cached);
    uint32_t c_va = cdu_addr_to_cpu_va(c_addr, c_bytes, &c_cached);

    /* If a decimated estimate pass rounded height UP to an 8-row MCU boundary past a tightly
     * packed Y plane (zero-padding fallback @ 0x0654A778), clamp bake_h strictly before c_va. */
    if (y_va != 0u && c_va != 0u && decimated && fmt_48 != 0u &&
        y_va < c_va && y_va + y_bytes > c_va && c_va > y_va + row_span) {
        uint32_t max_rows = ((c_va - y_va - row_span) / y_stride) + 1u;
        if (max_rows < bake_h && max_rows >= 512u && (bake_h - max_rows) <= 16u) {
            bake_h  = max_rows;
            c_h     = bake_h;
            y_bytes = (bake_h - 1u) * y_stride + row_span;
            c_bytes = (c_h - 1u) * c_stride + row_span;
        }
    }

    rec->y_va   = y_va;
    rec->cached = (uint8_t)((y_cached ? 1u : 0u) | (c_cached ? 2u : 0u));

    if (y_va == 0u || c_va == 0u ||
        !(y_va + y_bytes <= c_va || c_va + c_bytes <= y_va)) {
        rec->status = 4u;
        s_last_skip = 4u;
        s_diag_wr++;
        return;
    }

    /* Panasonic JPEG rate control encodes the SAME Y/C buffer more than once, and every pass comes
     * through this hook. Baking in place must touch each physical row exactly once:
     *   (a) exact retry (same geometry & unchanged row-0 fingerprint)      -> skip (st=5)
     *   (b) synthetic decimated replay of an already-baked full frame      -> skip (st=5)
     *   (c) full frame right after its decimated estimate view             -> bake remaining rows (st=6)
     *   (d) different-step decimated estimate on already-decimated buffer  -> leave untouched (st=7)
     * A hardware estimate pass (hw_is_est==1) arriving after a completed final encode (!is_est)
     * on the same DRAM pool address is ALWAYS a brand-new shot and never skipped. */
    uint32_t skip_step    = 0u;
    uint32_t prev_baked_h = 0u;
    int      matched_slot = -1;
    for (uint32_t m = 0u; m < CDU_PREV_SLOTS; ++m) {
        CduPrevState *ps = &s_prev[m];
        if (ps->y_va == 0u || y_va != ps->y_va || c_va != ps->c_va || w != ps->w)
            continue;
        if (hw_is_est && !ps->is_est) {
            ps->y_va = 0u;
            break; /* New shot reusing DRAM pool buffer after completed final encode */
        }
        if (ps->cfg_gen != s_cfg_gen) {
            ps->y_va = 0u;
            break; /* User changed LUT / strength / dither / stamp settings */
        }
        uint32_t cur_fp = sample_row0_fp(y_va, c_va, w, y_cached, c_cached, 1);
        if (cur_fp != ps->row0_fp) {
            ps->y_va = 0u;
            break; /* Fresh ISP DMA pixels overwritten into reused pool buffer */
        }
        if (h == ps->h && y_stride == ps->ys && c_stride == ps->cs) {
            if (!is_est) {
                ps->is_est = 0u;
                if (!decimated)
                    ps->baked_step = 1u;
            }
            ps->seq = ++s_prev_seq;
            rec->status = 5u; /* SKIP_DUP (already baked by an earlier pass) */
            s_diag_wr++;
            return;
        }
        if (!hw_is_est && ps->baked_step == 1u && !ps->is_est &&
            decimation_step(y_stride, c_stride, h, ps->ys, ps->cs, ps->h) != 0u) {
            ps->seq = ++s_prev_seq;
            rec->status = 5u; /* SKIP_DUP (decimated replay of already-baked full frame) */
            s_diag_wr++;
            return;
        }
        if (fmt_48 != 0u && !decimated && ps->baked_step > 1u) {
            uint32_t k = decimation_step(ps->ys, ps->cs, ps->h, y_stride, c_stride, h);
            if (k > 1u) {
                skip_step    = k;
                prev_baked_h = ps->baked_h;
                matched_slot = (int)m;
                break;
            }
        }
        if (decimated && ps->baked_step > 1u) {
            /* Another decimated pass with a different step (e.g. k=2 after k=3) on the same
             * buffer: skip untouched and preserve original ps->baked_step for the full pass. */
            ps->seq = ++s_prev_seq;
            rec->status = 7u;
            s_last_skip = 7u;
            s_diag_wr++;
            return;
        }
        break;
    }

    if (decimated && (fmt_48 == 0u || !do_lut || est_k < 2u)) {
        rec->status = 7u; /* decimated estimate view left untouched */
        s_last_skip = 7u;
        s_diag_wr++;
        return;
    }

    /* Capture first 4 raw Y & C bytes (invalidate 1 line first if cached) */
    if (y_cached) s_api->dcache_clean_inv(y_va, 32u);
    if (c_cached) s_api->dcache_clean_inv(c_va, 32u);
    __asm__ volatile("dsb sy" ::: "memory");
    rec->y_sample = *(const volatile uint32_t *)(uintptr_t)y_va;
    rec->c_sample = *(const volatile uint32_t *)(uintptr_t)c_va;

    /* Start s5_prof.h hardware profiling session (1ms RTOS tick @ 0x08AB6394 + PMCCNTR + MMU PAR) */
    static const char *const PROF_NAMES[PROF_PH_CNT] = { "inv", "pix", "cln", "wait", "stmp" };
    S5ProfSession cur_prof;
    s5_prof_begin(&cur_prof, PROF_NAMES, (uint8_t)PROF_PH_CNT, w, h,
                  y_va, s_lut_buf ? (uint32_t)(uintptr_t)s_lut_buf->ycbcr : 0u);
    cur_prof.unit_phase_idx = PROF_PH_PIX;
    cur_prof.flags          = (uint8_t)((y_cached ? 1u : 0u) | (c_cached ? 2u : 0u));

    /* Apply NEON SIMD 17^3/33^3 Direct-YCbCr tetrahedral LUT (+ optional 3-core SMP & 2x2 Bayer) */
    if (do_lut) {
        rec->grid = s_lut_grid;
        int use_dith = (s_dither != 0);
        if (fmt_48 != 0u && skip_step > 1u) {
            /* (c): bake remaining row phases (ph = 1..k-1), plus any phase-0 tail rows if Pass 1
             * rounded est_h down (e.g. 0x06541D46) or clamped before tightly-packed C. */
            for (uint32_t ph = 1u; ph < skip_step && ph < bake_h; ++ph) {
                uint32_t sub_h = (bake_h - ph + skip_step - 1u) / skip_step;
                apply_lut17_nv16(y_va + ph * y_stride, c_va + ph * c_stride, w, sub_h,
                                 y_stride * skip_step, c_stride * skip_step,
                                 y_cached, c_cached, use_dith,
                                 skip_step & 1u, ph & 1u, &cur_prof);
            }
            uint32_t ph0_total = (bake_h + skip_step - 1u) / skip_step;
            if (prev_baked_h < ph0_total) {
                uint32_t tail_h  = ph0_total - prev_baked_h;
                uint32_t r_phys0 = prev_baked_h * skip_step;
                apply_lut17_nv16(y_va + r_phys0 * y_stride, c_va + r_phys0 * c_stride,
                                 w, tail_h, y_stride * skip_step, c_stride * skip_step,
                                 y_cached, c_cached, use_dith,
                                 skip_step & 1u, r_phys0 & 1u, &cur_prof);
            }
        } else if (fmt_48 != 0u) {
            /* Match physical-row Bayer parity on decimated Pass 1 too (critical for even k=2,4..!) */
            apply_lut17_nv16(y_va, c_va, w, bake_h, y_stride, c_stride, y_cached, c_cached,
                             use_dith, est_k & 1u, 0u, &cur_prof);
        } else {
            uint32_t tc0 = s5_prof_cyc();
            apply_lut17_nv12(y_va, c_va, w, bake_h, y_stride, c_stride, y_cached, c_cached, use_dith);
            s5_prof_add_cyc(&cur_prof, PROF_PH_PIX, s5_prof_cyc() - tc0);
        }
    }

    /* Apply Retro 35mm Film Camera Quartz Red Date Stamp AFTER LUT (keeps red glow on B&W too!).
     * Never on a decimated estimate view: its geometry is not the photo's, and the full-frame
     * pass that follows stamps every row. */
    if (do_stamp && !decimated) {
        uint32_t ts0 = s5_prof_cyc();
        apply_quartz_date_stamp(y_va, c_va, w, h, y_stride, c_stride,
                                fmt_48, y_cached, c_cached, (!do_lut || skip_step > 1u));
        s5_prof_add_cyc(&cur_prof, PROF_PH_STMP, s5_prof_cyc() - ts0);
    }
    __asm__ volatile("dsb sy" ::: "memory");

    s5_prof_end(&cur_prof);
    rec->dt_ms = cur_prof.dt_ms;

    /* Preserve the largest still frame (e.g. 6000x4000) so smaller previews (1920x1280) never clobber it */
    if (!decimated && (s_prof.dim_w == 0u || (w * h) >= (s_prof.dim_w * s_prof.dim_h)))
        s5_prof_copy(&s_prof, &cur_prof);

    rec->status = (skip_step > 1u) ? 6u : 0u;
    s_diag_wr++;

    /* In stamp-only mode (!do_lut), row 0 was never invalidated during pixel processing; pass
     * do_inv=1 so post_fp reflects DRAM rather than stale L1 cache lines. */
    uint32_t post_fp = sample_row0_fp(y_va, c_va, w, y_cached, c_cached, do_lut ? 0 : 1);
    CduPrevState *ps = (matched_slot >= 0) ? &s_prev[matched_slot] : prev_alloc_slot(y_va, c_va);
    ps->y_va       = y_va;
    ps->c_va       = c_va;
    ps->w          = w;
    ps->h          = h;
    ps->baked_h    = bake_h;
    ps->ys         = y_stride;
    ps->cs         = c_stride;
    ps->row0_fp    = post_fp;
    ps->cfg_gen    = s_cfg_gen;
    ps->seq        = ++s_prev_seq;
    ps->is_est     = (uint8_t)(is_est ? 1u : 0u);
    ps->baked_step = (uint8_t)(decimated ? est_k : 1u);

    if (!decimated)
        s_jpg_hits++;
    s_last_skip = 0u;
    s_last_w    = w;
    s_last_h    = h;
}

static uint32_t lut17_cdu_hook_a(void *param) {
    s5_atomic_fetch_add_u32(&s_cdu_busy, 1u);
    s_calls_a++;
    cdu_lock_acquire();
    lut17_cdu_process('A', param);
    cdu_lock_release();
    s5_atomic_fetch_add_u32(&s_cdu_busy, 0xFFFFFFFFu);
    return s_next_cdu_a ? s_next_cdu_a(param) : 0x12Cu;
}

static uint32_t lut17_cdu_hook_b(void *param) {
    s5_atomic_fetch_add_u32(&s_cdu_busy, 1u);
    s_calls_b++;
    cdu_lock_acquire();
    lut17_cdu_process('B', param);
    cdu_lock_release();
    s5_atomic_fetch_add_u32(&s_cdu_busy, 0xFFFFFFFFu);
    return s_next_cdu_b ? s_next_cdu_b(param) : 0x12Cu;
}

/* Hot-unload & warm-reboot cleanup:
 *   1. Drain any in-flight CDU JPEG baking pass before arena memory is touched.
 *   2. Gracefully exit SMP worker tasks to RTOS DORMANT (ter_tsk fallback if timed out)
 *      so zero live tasks reference s_w_stk or smp_worker_entry after unload.
 *   3. Restore Live View ISP LUT Slot 1 pointer if s_lv_sync swapped it to s_beef_act. */
static void lut17_on_deinit(void) {
    s_enabled = 0;
    s_lv_sync = 0;
    __asm__ volatile("dmb sy" ::: "memory");

    /* 1. Wait up to 500 ms for any active CDU JPEG encode hook to exit */
    for (uint32_t wait_ms = 0u; s_cdu_busy != 0u && wait_ms < 500u; wait_ms += 2u) {
        if (s_api && s_api->yield_ms)
            s_api->yield_ms(2u);
    }

    /* 2. Shut down SMP worker tasks cleanly before our code/stack memory is zeroed */
    if (s_smp_workers > 0u) {
        s_job.running  = 0u;
        s_job.shutdown = 1u;
        __asm__ volatile("dmb sy" ::: "memory");

        rtos_wup_tsk_fn fn_wup = (rtos_wup_tsk_fn)(uintptr_t)FN_WUP_TSK;
        for (uint32_t i = 0u; i < s_smp_workers; ++i) {
            if (s_w_tid[i] > 0)
                (void)fn_wup(s_w_tid[i]);
        }

        for (uint32_t wait_ms = 0u;
             (s_job.alive_mask != 0u || s_job.active_mask != 0u) && wait_ms < 200u;
             wait_ms += 2u) {
            if (s_api && s_api->yield_ms)
                s_api->yield_ms(2u);
        }

        if (s_job.alive_mask != 0u || s_job.active_mask != 0u) {
            rtos_ter_tsk_fn fn_ter = (rtos_ter_tsk_fn)(uintptr_t)FN_TER_TSK;
            for (uint32_t i = 0u; i < s_smp_workers; ++i) {
                if (s_w_tid[i] > 0)
                    (void)fn_ter(s_w_tid[i]);
            }
        } else if (s_api && s_api->yield_ms) {
            /* Give returned workers 10 ms to finish firmware 0x0640308A -> DORMANT transition */
            s_api->yield_ms(10u);
        }

        s_smp_workers = 0u;
        s_smp_state   = 2u;
        s_w_tid[0]    = 0;
        s_w_tid[1]    = 0;
    }

    /* 3. Restore stock Live View ISP 0xBEEF pointer if previously redirected to s_beef_act */
    sync_liveview_isp();

    /* 4. Release managed DRAM LUT buffer cleanly */
    if (s_lut_buf && s_api &&
        s_api->struct_size >= (uint32_t)(offsetof(S5CoreApi, heap_free) + sizeof(s_api->heap_free)) &&
        s_api->heap_free) {
        s_api->heap_free(s_lut_buf);
        s_lut_buf = 0;
    }
    s_lut_ready = 0u;
}

/* Still-Pipeline Hardware Stage DAG Serialization Post-Hooks:
 *   - 0x065406CA: BL 0x0653F322 (normal still DAG builder)
 *   - 0x065406A4: BL 0x0653FD8C (full-res estimate still DAG builder)
 *
 * Verified DC-S5 V2.9 03_program.bin:
 *   Both DAG builders schedule CDU Estimate/Final stages (kind==4/5) and MPF/postview Resizer
 *   stages (kind==1) reading the SAME physical Main YUV buffer (src_desc+0x08 == y_addr) WITHOUT
 *   a dependency edge between them. Because lut17 bakes Main YUV in-place inside the CDU hook,
 *   a concurrent Resizer reads partially-baked or already-baked Main YUV, causing the downstream
 *   MPF preview JPEG (1920x1280 / 1620x1080) to be baked a SECOND time (1.33x..2x LUT!).
 *   Adding (1u << r) to stage[e].dep_mask (guaranteed cycle-free via transitive reachability)
 *   forces Resizer r to finish on 100% pristine unbaked Main YUV BEFORE CDU stage e starts! */
static void lut17_dag_serialize_cdu(void *ctx, uint32_t *out_count) {
    if (!((s_enabled && s_lut_ready && s_lut_buf != 0 && s_strength > 0) || s_stamp_fmt > 0))
        return;
    if (!ctx || !out_count)
        return;
    uint32_t count = *out_count;
    if (count < 2u || count > 32u)
        return;

    uint32_t stages_va = *(const uint32_t *)((const uint8_t *)ctx + 0x14u);
    if (stages_va < 0x06000000u || (stages_va & 3u) != 0u)
        return;

    uint8_t *stages = (uint8_t *)(uintptr_t)stages_va;
    uint32_t kind_arr[32];
    uint32_t y_arr[32];
    uint32_t dep_arr[32];

    for (uint32_t i = 0u; i < count; ++i) {
        const uint8_t *st = stages + i * 0xE0u;
        dep_arr[i]  = *(const uint32_t *)(st + 0x0Cu);
        kind_arr[i] = *(const uint32_t *)(st + 0x10u);
        uint32_t y  = 0u;
        if (kind_arr[i] == 1u || kind_arr[i] == 4u || kind_arr[i] == 5u) {
            uint32_t desc_va = *(const uint32_t *)(st + 0xCCu);
            if (desc_va >= 0x06000000u && (desc_va & 3u) == 0u) {
                if (*(const uint32_t *)(uintptr_t)desc_va != 0u)
                    y = *(const uint32_t *)(uintptr_t)(desc_va + 0x08u) & 0x7FFFFFFFu;
            }
        }
        y_arr[i] = y;
    }

    uint32_t added = 0u;
    for (uint32_t e = 0u; e < count; ++e) {
        if ((kind_arr[e] != 4u && kind_arr[e] != 5u) || y_arr[e] == 0u)
            continue;
        for (uint32_t r = 0u; r < count; ++r) {
            if (r == e || kind_arr[r] != 1u || y_arr[r] != y_arr[e])
                continue;
            if ((dep_arr[e] & (1u << r)) != 0u)
                continue;
            uint32_t reach = dep_arr[r];
            for (uint32_t iter = 0u; iter < count; ++iter) {
                uint32_t prev = reach;
                for (uint32_t k = 0u; k < count; ++k) {
                    if ((reach & (1u << k)) != 0u)
                        reach |= dep_arr[k];
                }
                if (reach == prev)
                    break;
            }
            if ((reach & (1u << e)) != 0u)
                continue;
            dep_arr[e] |= (1u << r);
            *(uint32_t *)(stages + e * 0xE0u + 0x0Cu) = dep_arr[e];
            added++;
        }
    }
    if (added != 0u)
        s_dag_ser_hits += added;
}

static void lut17_dag_hook_norm(void *ctx, uint32_t *out_count) {
    if (s_next_dag_norm)
        s_next_dag_norm(ctx, out_count);
    lut17_dag_serialize_cdu(ctx, out_count);
}

static void lut17_dag_hook_alt(void *ctx, uint32_t *out_count) {
    if (s_next_dag_alt)
        s_next_dag_alt(ctx, out_count);
    lut17_dag_serialize_cdu(ctx, out_count);
}

/* Live View HLG gate hook @ 0x066AE702 (BL 0x066A2034 inside 0x066AE6EC):
 * Prevents HLG/Like2100 styles from diverting into HLG View Assist (0x066AE580) when
 * lut17 Live View sync is active for the current photo style. */
static int lut17_lv_hlg_gate(uint32_t style) {
    if (lv_lut_should_enable(style))
        return 0;
    if (s_lv_pending_disable &&
        *(const volatile uint8_t *)(uintptr_t)ADDR_LV_DISP_MODE != 2u &&
        *(const volatile uint8_t *)(uintptr_t)ADDR_LV_SUPPRESS == 0u) {
        lv_restore_slot1();
        lv_mark_hw_force_dirty();
        s_lv_pending_disable = 0u;
    }
    return s_next_hlg ? s_next_hlg(style) : 0;
}

/* Live View V-Log style gate hook @ 0x066AE7C4 (BL 0x066A07F4 inside 0x066AE6EC):
 * Allows non-V-Log photo styles to reach the 3D-LUT apply callsite 0x066AE7DC. */
static int lut17_lv_style_gate(uint32_t style) {
    if (lv_lut_should_enable(style))
        return 1;
    if (s_lv_pending_disable &&
        *(const volatile uint8_t *)(uintptr_t)ADDR_LV_DISP_MODE != 2u &&
        *(const volatile uint8_t *)(uintptr_t)ADDR_LV_SUPPRESS == 0u) {
        lv_restore_slot1();
        lv_mark_hw_force_dirty();
        s_lv_pending_disable = 0u;
    }
    return s_next_style ? s_next_style(style) : 0;
}

/* Sole Live View / Playback lv_lut_apply callsite hook @ 0x066AE7DC (BL 0x066AE6BC):
 *   - Live View (disp_mode != 2): survives 0x0645CED6 -> 0x0645A9B2 (ISO/aperture/shutter/WB
 *     changes) resetting 0x08CC576A/B/C back to 0 without polluting NVRAM.
 *   - Playback / Auto Review HOLD (disp_mode == 2): ALWAYS restores stock Slot 1 pointer and
 *     suppresses AVIO V-Log View Assist while lut17 is baking JPEGs, preventing V-Log Playback
 *     double-LUT and eliminating AVIO 3D-LUT ON<->OFF thrashing during Playback zoom! */
static void lut17_lv_lut_apply_hook(uint32_t slot, uint32_t lcd_en, uint32_t hdmi_en) {
    uint8_t disp_mode = *(const volatile uint8_t *)(uintptr_t)ADDR_LV_DISP_MODE;
    if (disp_mode != 2u) {
        uint32_t style = *(const volatile uint8_t *)(uintptr_t)ADDR_PHOTO_STYLE;
        if (lv_lut_should_enable(style)) {
            lv_bind_slot1_beef();
            uint8_t suppressed = *(const volatile uint8_t *)(uintptr_t)ADDR_LV_SUPPRESS;
            if (suppressed == 0u) {
                if (s_lv_pending_dirty || s_lv_boot_sync) {
                    lv_mark_hw_force_dirty();
                    s_lv_pending_dirty = 0u;
                    s_lv_boot_sync = 0u;
                }
            } else {
                s_lv_pending_dirty = 1u;
                s_lv_defer_hits++;
            }
            s_lv_pending_disable = 0u;
            s_lv_applied = 1u;
            s_lv_apply_hits++;
            if (s_next_lv_apply)
                s_next_lv_apply(1u, 1u, 1u);
            return;
        }
        lv_restore_slot1();
        s_lv_applied = 0u;
        if (s_lv_pending_disable &&
            *(const volatile uint8_t *)(uintptr_t)ADDR_LV_SUPPRESS == 0u) {
            lv_mark_hw_force_dirty();
            s_lv_pending_disable = 0u;
        }
        if (s_next_lv_apply)
            s_next_lv_apply(slot, lcd_en, hdmi_en);
        return;
    }

    if (s_lv_applied)
        s_lv_pending_dirty = 1u;
    lv_restore_slot1();
    s_lv_applied = 0u;
    if (s_enabled && s_lut_ready && s_strength > 0 &&
        (lcd_en != 0u || hdmi_en != 0u)) {
        if (s_next_lv_apply)
            s_next_lv_apply(0u, 0u, 0u);
        return;
    }
    if (s_next_lv_apply)
        s_next_lv_apply(slot, lcd_en, hdmi_en);
}

/* Safe manual diagnostic log writer (strict FAT32 8.3: A:\LUT17.LOG, B:\ fallback).
 * NEVER called inside eglSwapBuffers / format_status! Only via explicit button click. */
static int flush_diag_log(void) {
    if (!s_api)
        return -1;
    uint32_t pos = 0u;
    const uint32_t cap = (uint32_t)sizeof(s_log_buf);
    str_append(s_log_buf, &pos, cap, "=== LUT17 CDU JPEG Hook + Profiler Log ===\r\n");
    str_append(s_log_buf, &pos, cap, "hooks: A=");
    str_append_u32(s_log_buf, &pos, cap, s_id_cdu_a != S5_HOOK_INVALID_ID ? 1u : 0u);
    str_append(s_log_buf, &pos, cap, " B=");
    str_append_u32(s_log_buf, &pos, cap, s_id_cdu_b != S5_HOOK_INVALID_ID ? 1u : 0u);
    str_append(s_log_buf, &pos, cap, " DAG=");
    str_append_u32(s_log_buf, &pos, cap, s_id_dag_norm != S5_HOOK_INVALID_ID ? 1u : 0u);
    str_append_u32(s_log_buf, &pos, cap, s_id_dag_alt != S5_HOOK_INVALID_ID ? 1u : 0u);
    str_append(s_log_buf, &pos, cap, " LV=");
    str_append_u32(s_log_buf, &pos, cap, s_id_hlg != S5_HOOK_INVALID_ID ? 1u : 0u);
    str_append_u32(s_log_buf, &pos, cap, s_id_style != S5_HOOK_INVALID_ID ? 1u : 0u);
    str_append_u32(s_log_buf, &pos, cap, s_id_lv_apply != S5_HOOK_INVALID_ID ? 1u : 0u);
    str_append(s_log_buf, &pos, cap, "  calls: A=");
    str_append_u32(s_log_buf, &pos, cap, s_calls_a);
    str_append(s_log_buf, &pos, cap, " B=");
    str_append_u32(s_log_buf, &pos, cap, s_calls_b);
    str_append(s_log_buf, &pos, cap, " baked=");
    str_append_u32(s_log_buf, &pos, cap, s_jpg_hits);
    str_append(s_log_buf, &pos, cap, " ser=");
    str_append_u32(s_log_buf, &pos, cap, s_dag_ser_hits);
    str_append(s_log_buf, &pos, cap, " grid=");
    str_append_u32(s_log_buf, &pos, cap, (uint32_t)s_lut_grid);
    str_append(s_log_buf, &pos, cap, " lut=");
    str_append(s_log_buf, &pos, cap, s_active_title);
    str_append(s_log_buf, &pos, cap, "\r\n");

    str_append(s_log_buf, &pos, cap, "lv: sync=");
    str_append_u32(s_log_buf, &pos, cap, s_lv_sync ? 1u : 0u);
    str_append(s_log_buf, &pos, cap, " app=");
    str_append_u32(s_log_buf, &pos, cap, (uint32_t)s_lv_applied);
    str_append(s_log_buf, &pos, cap, " pend=");
    str_append_u32(s_log_buf, &pos, cap, (uint32_t)s_lv_pending_dirty);
    str_append(s_log_buf, &pos, cap, " hits=");
    str_append_u32(s_log_buf, &pos, cap, s_lv_apply_hits);
    str_append(s_log_buf, &pos, cap, " def=");
    str_append_u32(s_log_buf, &pos, cap, s_lv_defer_hits);
    str_append(s_log_buf, &pos, cap, " dm=");
    str_append_u32(s_log_buf, &pos, cap, *(const volatile uint8_t *)(uintptr_t)ADDR_LV_DISP_MODE);
    str_append(s_log_buf, &pos, cap, " sup=");
    str_append_u32(s_log_buf, &pos, cap, *(const volatile uint8_t *)(uintptr_t)ADDR_LV_SUPPRESS);
    str_append(s_log_buf, &pos, cap, " sty=");
    str_append_u32(s_log_buf, &pos, cap, *(const volatile uint8_t *)(uintptr_t)ADDR_PHOTO_STYLE);
    str_append(s_log_buf, &pos, cap, " vt=");
    str_append_u32(s_log_buf, &pos, cap, *(const volatile uint32_t *)(uintptr_t)ADDR_LCD_VA_TYPE);
    str_append(s_log_buf, &pos, cap, "/");
    str_append_u32(s_log_buf, &pos, cap, *(const volatile uint32_t *)(uintptr_t)ADDR_HDMI_VA_TYPE);
    str_append(s_log_buf, &pos, cap, " p1=");
    str_append_hex32(s_log_buf, &pos, cap, ((const volatile uint32_t *)(uintptr_t)ADDR_LUT_SLOT_PTRS)[1]);
    str_append(s_log_buf, &pos, cap, "\r\n");

    str_append(s_log_buf, &pos, cap, "smp: en=");
    str_append_u32(s_log_buf, &pos, cap, s_smp_en ? 1u : 0u);
    str_append(s_log_buf, &pos, cap, " st=");
    str_append_u32(s_log_buf, &pos, cap, (uint32_t)s_smp_state);
    str_append(s_log_buf, &pos, cap, " wk=");
    str_append_u32(s_log_buf, &pos, cap, (uint32_t)s_smp_workers);
    str_append(s_log_buf, &pos, cap, " tid=");
    str_append_i32(s_log_buf, &pos, cap, s_w_tid[0]);
    str_append(s_log_buf, &pos, cap, ",");
    str_append_i32(s_log_buf, &pos, cap, s_w_tid[1]);
    str_append(s_log_buf, &pos, cap, " aff=");
    str_append_u32(s_log_buf, &pos, cap, s_w_aff[0]);
    str_append(s_log_buf, &pos, cap, ",");
    str_append_u32(s_log_buf, &pos, cap, s_w_aff[1]);
    str_append(s_log_buf, &pos, cap, " pri=");
    str_append_u32(s_log_buf, &pos, cap, s_w_pri);
    str_append(s_log_buf, &pos, cap, " rc=");
    for (uint32_t i = 0u; i < 6u; ++i) {
        if (i > 0u) str_append(s_log_buf, &pos, cap, ",");
        str_append_i32(s_log_buf, &pos, cap, s_w_rc[i]);
    }
    str_append(s_log_buf, &pos, cap, "\r\n");

    s5_prof_format_report(&s_prof, "par_y", "par_lut", s_log_buf, &pos, cap);

    uint32_t total = s_diag_wr;
    uint32_t start = (total > DIAG_RING_MAX) ? (total - DIAG_RING_MAX) : 0u;
    for (uint32_t idx = start; idx < total; ++idx) {
        const Lut17DiagRec *r = &s_diag_ring[idx % DIAG_RING_MAX];
        char sc[2] = { (char)r->site, '\0' };
        str_append(s_log_buf, &pos, cap, "[");
        str_append_u32(s_log_buf, &pos, cap, idx);
        str_append(s_log_buf, &pos, cap, "] ");
        str_append(s_log_buf, &pos, cap, sc);
        str_append(s_log_buf, &pos, cap, " ch=");
        str_append_u32(s_log_buf, &pos, cap, r->ch);
        str_append(s_log_buf, &pos, cap, " ");
        str_append_u32(s_log_buf, &pos, cap, r->w);
        str_append(s_log_buf, &pos, cap, "x");
        str_append_u32(s_log_buf, &pos, cap, r->h);
        str_append(s_log_buf, &pos, cap, " ys=");
        str_append_u32(s_log_buf, &pos, cap, r->ys);
        str_append(s_log_buf, &pos, cap, " y=");
        str_append_hex32(s_log_buf, &pos, cap, r->y_addr);
        str_append(s_log_buf, &pos, cap, " c=");
        str_append_hex32(s_log_buf, &pos, cap, r->c_addr);
        str_append(s_log_buf, &pos, cap, " f48=");
        str_append_u32(s_log_buf, &pos, cap, r->fmt_48);
        str_append(s_log_buf, &pos, cap, " g=");
        str_append_u32(s_log_buf, &pos, cap, r->grid);
        str_append(s_log_buf, &pos, cap, " st=");
        str_append_u32(s_log_buf, &pos, cap, r->status);
        str_append(s_log_buf, &pos, cap, " dt=");
        str_append_u32(s_log_buf, &pos, cap, r->dt_ms);
        str_append(s_log_buf, &pos, cap, "ms y0=");
        str_append_hex32(s_log_buf, &pos, cap, r->y_sample);
        str_append(s_log_buf, &pos, cap, " c0=");
        str_append_hex32(s_log_buf, &pos, cap, r->c_sample);
        str_append(s_log_buf, &pos, cap, "\r\n");
    }

    int rc = s_api->file_write_all("A:\\LUT17.LOG", s_log_buf, pos);
    if (rc != 0)
        rc = s_api->file_write_all("B:\\LUT17.LOG", s_log_buf, pos);
    return rc;
}

/* ============================================================================
 * Declarative DevKit UI Callbacks (Pure-Black Left Rail Control Panel)
 * ============================================================================ */

static const char *const STYLE_LABELS[2] = {
    "仅V-Log/自定",
    "全部照片格调",
};

static const char *const STAMP_SIZE_LABELS[3] = {
    "小",
    "中",
    "大",
};

static int32_t get_i32(void *ctx) { return *(int32_t *)ctx; }

static void set_enabled(void *ctx, int32_t v) {
    (void)ctx;
    s_enabled = v ? 1 : 0;
    s_cfg_gen++;
    sync_liveview_isp();
}

static void set_mode(void *ctx, int32_t v) {
    (void)ctx;
    if (s_catalog_cnt == 0u) {
        v = 0;
    } else if (v < 0) {
        v = 0;
    } else if (v > (int32_t)s_catalog_cnt) {
        v = (int32_t)s_catalog_cnt;
    }
    s_mode = v;
    s_prof.dim_w = 0u; /* refresh profiler snapshot cleanly when switching 17^3 <-> 33^3 */
    apply_current_mode();
    if (s_sd_err != 0u && s_api) {
        if (s_sd_err == 1u)      s_api->ui_toast("S5L 读取失败", 1600u);
        else if (s_sd_err == 2u) s_api->ui_toast("S5L 文件头或大小异常", 1600u);
        else                     s_api->ui_toast("S5L CRC32 校验失败", 1600u);
    }
}

static void format_mode(void *ctx, char *buf, uint32_t max_len) {
    (void)ctx;
    uint32_t pos = 0u;
    if (s_catalog_cnt == 0u) {
        str_copy(buf, "无可用S5L", max_len);
        return;
    }
    if (s_mode <= 0) {
        str_copy(buf, "关闭 (直通)", max_len);
        return;
    }
    uint32_t idx = (uint32_t)s_mode;
    if (idx > s_catalog_cnt) idx = s_catalog_cnt;
    str_append_u32(buf, &pos, max_len, idx);
    str_append(buf, &pos, max_len, "/");
    str_append_u32(buf, &pos, max_len, s_catalog_cnt);
    str_append(buf, &pos, max_len, " ");
    if (s_sd_err != 0u) {
        str_append(buf, &pos, max_len, "校验失败:");
        str_append_u32(buf, &pos, max_len, (uint32_t)s_sd_err);
    } else {
        str_append(buf, &pos, max_len, (s_loaded_drv == 0u) ? "A:" : "B:");
        if (s_lut_grid == 33u)
            str_append(buf, &pos, max_len, "[33]");
        str_append(buf, &pos, max_len, s_active_title);
    }
}

static void set_strength(void *ctx, int32_t v) {
    (void)ctx;
    if (v < 0) v = 0;
    if (v > 100) v = 100;
    s_strength = v;
    /* In-place single buffer: reload raw SD table cleanly before blending new strength */
    apply_current_mode();
}

static void set_dither(void *ctx, int32_t v) {
    (void)ctx;
    s_dither = v ? 1 : 0;
    s_cfg_gen++;
}

static void set_all_styles(void *ctx, int32_t v) {
    (void)ctx;
    s_all_styles = v ? 1 : 0;
    s_cfg_gen++;
    sync_liveview_isp();
}

static void set_lv_sync(void *ctx, int32_t v) {
    (void)ctx;
    s_lv_sync = v ? 1 : 0;
    sync_liveview_isp();
}

static void set_stamp_fmt(void *ctx, int32_t v) {
    (void)ctx;
    if (v < 0) v = 0;
    if (v > 6) v = 6;
    s_stamp_fmt = v;
    s_cfg_gen++;
}

static void format_stamp_fmt(void *ctx, char *buf, uint32_t max_len) {
    (void)ctx;
    if (s_stamp_fmt <= 0) {
        str_copy(buf, "关闭", max_len);
        return;
    }
    S5ClockTime clk;
    read_camera_clock(&clk);
    format_stamp_text(s_stamp_fmt, &clk, buf, max_len);
}

static void set_stamp_size(void *ctx, int32_t v) {
    (void)ctx;
    if (v < 0) v = 0;
    if (v > 2) v = 2;
    s_stamp_size = v;
    s_cfg_gen++;
}

static void set_smp_en(void *ctx, int32_t v) {
    (void)ctx;
    s_smp_en = v ? 1 : 0;
    s_prof.dim_w = 0u; /* reset cached profiler snapshot for clean A/B comparison */
}

static void on_export_log(void *ctx) {
    (void)ctx;
    if (!s_api) return;
    if (flush_diag_log() == 0)
        s_api->ui_toast("已保存 LUT17.LOG", 1600u);
    else
        s_api->ui_toast("LUT17.LOG 写入失败", 1600u);
}

static void format_status(void *ctx, char *buf, uint32_t max_len) {
    (void)ctx;
    uint32_t pos = 0u;
    uint32_t tot = s_calls_a + s_calls_b;
    if (s_id_cdu_a == S5_HOOK_INVALID_ID && s_id_cdu_b == S5_HOOK_INVALID_ID) {
        str_append(buf, &pos, max_len, "CDU挂钩失败");
    } else if ((!s_enabled || !s_lut_ready) && s_stamp_fmt == 0) {
        str_append(buf, &pos, max_len, "CDU待机");
    } else if (s_jpg_hits > 0u) {
        str_append(buf, &pos, max_len, "已烘:");
        str_append_u32(buf, &pos, max_len, s_jpg_hits);
        if (s_prof.dim_w > 0u) {
            S5ProfSummary ps;
            s5_prof_summarize(&s_prof, &ps);
            str_append(buf, &pos, max_len, "(");
            str_append_u32(buf, &pos, max_len, (uint32_t)s_lut_grid);
            str_append(buf, &pos, max_len, ") ");
            str_append_u32(buf, &pos, max_len, s_prof.dt_ms);
            str_append(buf, &pos, max_len, "ms ");
            str_append_u32(buf, &pos, max_len, ps.active_cores);
            str_append(buf, &pos, max_len, "核");
        } else {
            str_append(buf, &pos, max_len, " ");
            str_append_u32(buf, &pos, max_len, s_last_w);
            str_append(buf, &pos, max_len, "x");
            str_append_u32(buf, &pos, max_len, s_last_h);
        }
    } else if (tot > 0u) {
        str_append(buf, &pos, max_len, "调:");
        str_append_u32(buf, &pos, max_len, tot);
        str_append(buf, &pos, max_len, " 跳:");
        str_append_u32(buf, &pos, max_len, s_last_skip);
    } else {
        str_append(buf, &pos, max_len, "CDU:");
        if (s_id_cdu_a != S5_HOOK_INVALID_ID) str_append(buf, &pos, max_len, "A");
        if (s_id_cdu_b != S5_HOOK_INVALID_ID) str_append(buf, &pos, max_len, "B");
        str_append(buf, &pos, max_len, " 拍:0张");
    }
}

/* ============================================================================
 * Plugin Entry Point (Mandatory .text.s5_plugin_init)
 * ============================================================================ */

__attribute__((section(".text.s5_plugin_init")))
int s5_plugin_init(const S5CoreApi *api) {
    if (!api || api->abi_major != S5_PLUGIN_ABI_MAJOR)
        return -1;
    s_api = api;

    /* Discover all physically present SD *.S5L files (up to 256, zero missing slots!) */
    scan_sd_luts();
    s_mode = (s_catalog_cnt > 0u) ? 1 : MODE_OFF;
    apply_current_mode();

    /* Attach all 3 Live View LUT BL callsites inside 0x066AE6EC (zero global inline hooks!):
     *   - 0x066AE702: BL 0x066A2034 (HLG style bypass when s_all_styles==1)
     *   - 0x066AE7C4: BL 0x066A07F4 (V-Log style gate for Live View ONLY)
     *   - 0x066AE7DC: BL 0x066AE6BC (sole lv_lut_apply callsite: survives ISO/param resync!) */
    if (api->hook_bl(VA_LV_HLG_GATE_CALL, (void *)lut17_lv_hlg_gate,
                     &s_id_hlg, (void **)&s_next_hlg) != S5_HOOK_OK)
        return -2;
    if (api->hook_bl(VA_LV_STYLE_GATE_CALL, (void *)lut17_lv_style_gate,
                     &s_id_style, (void **)&s_next_style) != S5_HOOK_OK)
        return -2;
    if (api->hook_bl(VA_LV_LUT_APPLY_CALL, (void *)lut17_lv_lut_apply_hook,
                     &s_id_lv_apply, (void **)&s_next_lv_apply) != S5_HOOK_OK)
        return -2;

    /* Attach CDU Hardware JPEG Encoder Pass-1 hooks in static 03_program (0B PB3 touch!) */
    (void)api->hook_bl(VA_CDU_ENC_CALL_A, (void *)lut17_cdu_hook_a,
                       &s_id_cdu_a, (void **)&s_next_cdu_a);
    (void)api->hook_bl(VA_CDU_ENC_CALL_B, (void *)lut17_cdu_hook_b,
                       &s_id_cdu_b, (void **)&s_next_cdu_b);

    /* Attach still-pipeline DAG serialization post-hooks (prevents Main-YUV <-> MPF Resizer race!) */
    (void)api->hook_bl(VA_DAG_BUILD_NORMAL, (void *)lut17_dag_hook_norm,
                       &s_id_dag_norm, (void **)&s_next_dag_norm);
    (void)api->hook_bl(VA_DAG_BUILD_ALT, (void *)lut17_dag_hook_alt,
                       &s_id_dag_alt, (void **)&s_next_dag_alt);

    if (api->struct_size >= (uint32_t)(offsetof(S5CoreApi, register_deinit) + sizeof(api->register_deinit)) &&
        api->register_deinit) {
        (void)api->register_deinit(lut17_on_deinit);
    }

    /* Register clean L1-only menu tab ("LUT") — hides L2 rail for wide readable layout */
    S5UiHandle l1 = api->ui_add_l1_tab("LUT", FOURCC_LUT17);
    if (l1 < 0)
        return -3;

    static const S5UiItemSpec it_en = {
        .plugin_fourcc = FOURCC_LUT17, .item_id = 1u, .kind = S5_UI_TOGGLE,
        .flags = S5_UI_FLAG_PERSIST | S5_UI_FLAG_HIGHLIGHT_ON,
        .label = "启用直出LUT",
        .ctx = &s_enabled, .get_val = get_i32, .set_val = set_enabled,
    };
    static S5UiItemSpec it_mode = {
        .plugin_fourcc = FOURCC_LUT17, .item_id = 2u, .kind = S5_UI_INT,
        .flags = S5_UI_FLAG_PERSIST | S5_UI_FLAG_HIGHLIGHT_ON,
        .label = "LUT槽位",
        .int_min = 0, .int_max = 0, .int_step = 1, .int_fast_step = 1,
        .ctx = &s_mode, .get_val = get_i32, .set_val = set_mode, .format_val = format_mode,
    };
    it_mode.int_max = (int16_t)s_catalog_cnt;
    it_mode.int_fast_step = (s_catalog_cnt >= 20u) ? 10 : 1;
    static const S5UiItemSpec it_str = {
        .plugin_fourcc = FOURCC_LUT17, .item_id = 3u, .kind = S5_UI_INT,
        .flags = S5_UI_FLAG_PERSIST | S5_UI_FLAG_HIGHLIGHT_ON,
        .label = "LUT强度",
        .int_min = 0, .int_max = 100, .int_step = 5, .int_fast_step = 20, .int_unit = "%",
        .ctx = &s_strength, .get_val = get_i32, .set_val = set_strength,
    };
    static const S5UiItemSpec it_dith = {
        .plugin_fourcc = FOURCC_LUT17, .item_id = 4u, .kind = S5_UI_TOGGLE,
        .flags = S5_UI_FLAG_PERSIST | S5_UI_FLAG_HIGHLIGHT_ON,
        .label = "Bayer防断层",
        .ctx = &s_dither, .get_val = get_i32, .set_val = set_dither,
    };
    static const S5UiItemSpec it_sty = {
        .plugin_fourcc = FOURCC_LUT17, .item_id = 5u, .kind = S5_UI_ENUM,
        .flags = S5_UI_FLAG_PERSIST | S5_UI_FLAG_HIGHLIGHT_ON,
        .label = "生效格调",
        .enum_labels = STYLE_LABELS, .enum_count = 2u,
        .ctx = &s_all_styles, .get_val = get_i32, .set_val = set_all_styles,
    };
    static const S5UiItemSpec it_lv = {
        .plugin_fourcc = FOURCC_LUT17, .item_id = 6u, .kind = S5_UI_TOGGLE,
        .flags = S5_UI_FLAG_PERSIST | S5_UI_FLAG_HIGHLIGHT_ON,
        .label = "取景ISP同步",
        .ctx = &s_lv_sync, .get_val = get_i32, .set_val = set_lv_sync,
    };
    static const S5UiItemSpec it_stamp = {
        .plugin_fourcc = FOURCC_LUT17, .item_id = 10u, .kind = S5_UI_INT,
        .flags = S5_UI_FLAG_PERSIST | S5_UI_FLAG_HIGHLIGHT_ON | S5_UI_FLAG_LIVE,
        .refresh_ms = 1000u,
        .label = "时间水印",
        .int_min = 0, .int_max = 6, .int_step = 1, .int_fast_step = 1,
        .ctx = &s_stamp_fmt, .get_val = get_i32, .set_val = set_stamp_fmt,
        .format_val = format_stamp_fmt,
    };
    static const S5UiItemSpec it_stsz = {
        .plugin_fourcc = FOURCC_LUT17, .item_id = 11u, .kind = S5_UI_ENUM,
        .flags = S5_UI_FLAG_PERSIST | S5_UI_FLAG_HIGHLIGHT_ON,
        .label = "水印大小",
        .enum_labels = STAMP_SIZE_LABELS, .enum_count = 3u,
        .ctx = &s_stamp_size, .get_val = get_i32, .set_val = set_stamp_size,
    };
    static const S5UiItemSpec it_stat = {
        .plugin_fourcc = FOURCC_LUT17, .item_id = 7u, .kind = S5_UI_INFO,
        .flags = S5_UI_FLAG_LIVE, .refresh_ms = 250u,
        .label = "运行状态",
        .format_val = format_status,
    };
    static const S5UiItemSpec it_log = {
        .plugin_fourcc = FOURCC_LUT17, .item_id = 8u, .kind = S5_UI_ACTION,
        .flags = 0u,
        .label = "导出诊断日志",
        .on_action = on_export_log,
    };
    static const S5UiItemSpec it_smp = {
        .plugin_fourcc = FOURCC_LUT17, .item_id = 9u, .kind = S5_UI_TOGGLE,
        .flags = S5_UI_FLAG_PERSIST | S5_UI_FLAG_HIGHLIGHT_ON,
        .label = "多核SMP加速",
        .ctx = &s_smp_en, .get_val = get_i32, .set_val = set_smp_en,
    };

    if (api->ui_register_item(l1, &it_en)    < 0) return -10;
    if (api->ui_register_item(l1, &it_mode)  < 0) return -11;
    if (api->ui_register_item(l1, &it_str)   < 0) return -12;
    if (api->ui_register_item(l1, &it_dith)  < 0) return -13;
    if (api->ui_register_item(l1, &it_sty)   < 0) return -14;
    if (api->ui_register_item(l1, &it_lv)    < 0) return -15;
    if (api->ui_register_item(l1, &it_stamp) < 0) return -19;
    if (api->ui_register_item(l1, &it_stsz)  < 0) return -20;
    if (api->ui_register_item(l1, &it_stat)  < 0) return -16;
    if (api->ui_register_item(l1, &it_log)   < 0) return -17;
    if (api->ui_register_item(l1, &it_smp)   < 0) return -18;

    api->log_str("[lut17] initialized (CDU A/B + NEON + 3-Core SMP + PMU Profiler)\n");
    return 0;
}
