/* S5_ALLOW_NEON */
/* SpektraFilm In-Camera Real-Time 81-Wavelength Spectral Film Engine (spktr.s5p)
 *
 * Independent relocatable DC-S5 DevKit plugin (FAT32 8.3: spktr.s5p, mutually exclusive
 * with lut17.s5p in A:\MODS\LIST.TXT).
 *
 * Features:
 *   1. True in-camera 81-wavelength physical film + enlarger + print + scanner simulation
 *      ported from andreavolpato/spektrafilm v0.3.4 (zero-alloc streaming float32 + VFPv4).
 *   2. Compact FAT32 8.3 SD asset pack (A:\SPK\CORE.SPK + F01..F20.SPF + P01..P08.SPP):
 *      20 filming stocks (16 negatives + 4 positive slides) x 8 print media (6 RA-4 + 2383/2393).
 *   3. 3-Core SMP parallel on-camera LUT baking:
 *        - 9^3 6-bit 0xBEEF Live View ISP LUT (real-time 60fps WYSIWYG EVF/LCD/HDMI preview!)
 *        - 17^3 (19.6 KB) or 33^3 (143.7 KB) Direct-YCbCr 8-bit SOOC JPEG LUT
 *   4. Full darkroom controls in LumixTools UI with A/B KV persistence:
 *      Stock, Paper, Negative/Slide Scan, V-Log/Natural/Flat input, Exposure EV, Push/Pull Gamma,
 *      Enlarger Y/M Dichroic CC Filters, Pre-flash, Developer Exhaustion, DIR Couplers, Gamut Comp.
 *   5. 24MP CDU Hardware JPEG Hook (0x06890D38 / 0x0677A6E6 -> 0x068243C0) with 3-Core SMP + NEON:
 *        - Pre-LUT low-res (200x134x3) highlight pyramid Halation & In-Emulsion Scatter
 *        - Branchless 16-pixel NEON tetrahedral 17^3 / 33^3 LUT + 2x2 Bayer ordered dithering
 *        - Post-LUT luma-envelope Xorshift32 dye-cloud Film Grain (1x or 3x3) + Scanner USM
 */
#include "s5_plugin_abi.h"
#include "s5_prof.h"
#include <arm_neon.h>

#include "spktr_inc/spktr_fmt.h"
#include "spktr_inc/spktr_math.h"
#include "spktr_inc/spktr_engine.h"
#include "spktr_inc/spktr_spatial.h"

/* Verified Panasonic DC-S5 (MC801 V2.9) Hook & Hardware Register Addresses */
#define VA_CDU_ENC_CALL_A      0x0677A6E6u /* BL 0x068243C0 */
#define VA_CDU_ENC_CALL_B      0x06890D38u /* BL 0x068243C0 */
#define VA_LV_STYLE_GATE_CALL  0x066AE7C4u /* BL 0x066A07F4 */
#define FN_LV_LUT_APPLY        0x066AE6BDu /* Thumb |1 */

/* Verified 07_postboot3.bin (Cached Low-VA 0x07707000) EXIF IFD0 Writer Hook */
#define VA_EXIF_IFD_WRITE      0x078B061Eu /* push {r3-r7,lr}; mov r4,r0; ldr r0,[r0,#4]; mov r5,r1 */
#define EXIF_IFD_WRITE_SIG0    0x4604B5F8u /* f8 b5 04 46 */
#define EXIF_IFD_WRITE_SIG1    0x460D6840u /* 40 68 0d 46 */
#define VA_EXIF_JPEG_IFD0_TBL  0x0B3CC530u /* 19-entry JPEG IFD0 table in 07_postboot3 .data */
#define EXIF_JPEG_IFD0_CNT     19u
#define EXIF_TAG_IMAGE_DESC    0x010Eu     /* Standard TIFF/EXIF ImageDescription (ASCII) */

#define ADDR_PHOTO_STYLE       0x08CC1864u
#define ADDR_LUT_SLOT_U8       0x08CC576Au
#define ADDR_LCD_VA_EN_U8      0x08CC576Bu
#define ADDR_HDMI_VA_EN_U8     0x08CC576Cu
#define ADDR_LCD_VA_TYPE       0x08BDC310u
#define ADDR_HDMI_VA_TYPE      0x08BDC314u
#define ADDR_LUT_SLOT_U32      0x08BDC330u
#define ADDR_LUT_SLOT_PTRS     0x08A9D47Cu
#define ADDR_LUT_FORCE_DIRTY   0x08A9D471u
#define ADDR_LCD_LUT_DIRTY     0x08AA0CB6u
#define ADDR_HDMI_LUT_DIRTY    0x08AA0CB9u

/* Verified 3-Core SMP uITRON RTOS primitives (03_program.bin) */
#define ADDR_RTOS_MAX_TID      0x08AA7FD4u
#define ADDR_RTOS_TCB_TBL      0x08E15798u
#define FN_CRE_TSK             0x063BF4ADu
#define FN_SET_TSK_AFFINITY    0x06479F67u
#define FN_STA_TSK             0x0647ED1Du
#define FN_WUP_TSK             0x0674E755u
#define FN_TSLP_TSK            0x066F2485u
#define FN_GET_PRI             0x0675B789u

#define FOURCC_SPKR            0x524B5053u /* "SPKR" */
#define SPK_BEEF9_WORDS        1472u       /* 2,944 B (32B aligned) */
#define SPK_YCBCR17_NODES      (17u * 17u * 17u)
#define SPK_YCBCR33_NODES      (33u * 33u * 33u)

typedef uint32_t (*cdu_enc_fn)(void *param);
typedef int      (*lv_style_fn)(uint32_t style);
typedef void     (*lv_lut_apply_fn)(uint32_t slot, uint32_t lcd_en, uint32_t hdmi_en);

/* 07_postboot3.bin TIFF / EXIF IFD writer ABI (verified @ 0x078B061E & 0x078B0588) */
typedef struct {
    uint16_t magic;       /* +0x00: 0x002A */
    uint16_t pad;
    uint8_t *tiff_base;   /* +0x04: TIFF header base ("II*\0") */
    uint32_t endian;      /* +0x08: 0=LE ("II"), 1=BE ("MM") */
} S5TiffCtx;

typedef struct S5ExifTagDesc S5ExifTagDesc;
typedef struct S5IfdDesc     S5IfdDesc;

typedef int (*s5_exif_tag_fn)(S5TiffCtx *tiff, uint32_t entry_off,
                              S5IfdDesc *ifd_desc, S5ExifTagDesc *tag_desc,
                              uint32_t field_off);

struct S5ExifTagDesc {
    uint16_t       tag;       /* +0x00 */
    uint16_t       type;      /* +0x02: 2=ASCII */
    uint32_t       count;     /* +0x04 */
    uint32_t       field_off; /* +0x08 */
    s5_exif_tag_fn writer;    /* +0x0C: Thumb |1 */
};

struct S5IfdDesc {
    void          *meta_ctx;  /* +0x00 */
    uint32_t       unk04;     /* +0x04 */
    S5ExifTagDesc *table;     /* +0x08 */
    uint32_t       count;     /* +0x0C */
    uint32_t       ifd_off;   /* +0x10 */
    uint32_t       data_off;  /* +0x14 */
};

typedef struct {
    S5TiffCtx *tiff;         /* +0x00 */
    S5IfdDesc *ifd_desc;     /* +0x04 */
    uint32_t   entry_cursor; /* +0x08 */
    uint32_t   next_ifd_off; /* +0x0C */
} S5IfdWriterState;

typedef void (*exif_ifd_write_fn)(S5IfdWriterState *state, uint32_t *out_end_off);

typedef struct {
    uint32_t tskatr;
    uint32_t exinf;
    void    *task;
    uint32_t itskpri;
    uint32_t stksz;
    void    *stk;
} S5Ctsk;

typedef int32_t (*rtos_cre_tsk_fn)(int32_t tid, const S5Ctsk *pk_ctsk);
typedef int32_t (*rtos_set_aff_fn)(int32_t tid, uint32_t cpu_mask);
typedef int32_t (*rtos_sta_tsk_fn)(int32_t tid, uint32_t stacd);
typedef int32_t (*rtos_wup_tsk_fn)(int32_t tid);
typedef int32_t (*rtos_tslp_tsk_fn)(int32_t tmout_ms);
typedef int32_t (*rtos_get_pri_fn)(int32_t tid, uint32_t *p_pri);

/* Persistent user configuration (stored in A/B KV blob "cfg", 80 B) */
#define SPK_CFG_MAGIC 0x324B5053u /* "SPK2" (Auto Photo Style detection!) */

typedef struct {
    uint32_t magic;
    int32_t  enabled;          /* 0=OFF, 1=ON */
    int32_t  film_idx;         /* 0..19 */
    int32_t  print_idx;        /* 0..7 */
    int32_t  scan_film;        /* 0=Neg->Print, 1=Direct Film/Slide Scan */
    int32_t  input_cs;         /* 0=Auto(0x08CC1864), 1=V-Log, 2=sRGB/709, 3=HLG */
    int32_t  lv_sync;          /* 0=OFF, 1=ON (Live View 9^3 0xBEEF preview) */
    int32_t  grid_mode;        /* 0=17^3 (fast), 1=33^3 (high precision) */
    int32_t  gc_mode;          /* 0=Oklch, 1=ACES-RGC, 2=Off */
    int32_t  ev_x10;           /* -20..+20 (-2.0..+2.0 EV) */
    int32_t  film_gamma;       /* 70..150 (0.70..1.50) */
    int32_t  y_shift;          /* -40..+40 CC */
    int32_t  m_shift;          /* -40..+40 CC */
    int32_t  preflash_pct;     /* 0..100 (0..0.10) */
    int32_t  dev_exhaust;      /* 0..100 % */
    int32_t  dir_pct;          /* 0..150 % */
    int32_t  hal_pct;          /* 0..100 % */
    int32_t  grain_pct;        /* 0..100 % */
    int32_t  grain_cloud;      /* 0=Fine(1x), 1=DyeCloud(3x3) */
    int32_t  usm_pct;          /* 0..100 % */
} SpkUserCfg;

/* Unified 3-Core SMP Job Descriptor */
enum {
    SPK_JOB_BAKE_LUT    = 1u,
    SPK_JOB_HAL_EXTRACT = 2u,
    SPK_JOB_RENDER_17   = 3u,
    SPK_JOB_RENDER_33   = 4u,
};

typedef struct {
    volatile uint32_t running;
    volatile uint32_t active_mask;
    volatile uint32_t next_idx;
    uint32_t          kind;
    /* Bake job fields */
    uint32_t          bake_grid;
    SpkBakeParams     bake_p;
    /* Image job fields */
    uint32_t          y_va;
    uint32_t          c_va;
    uint32_t          w;
    uint32_t          h;
    uint32_t          ys;
    uint32_t          cs;
    int               y_cached;
    int               c_cached;
    int               is_nv16;
    int               do_hal;
    uint16_t          hal_w_q8[3];
    int32_t           hal_thresh;
    int32_t           grain_amp;
    int               grain_3x3;
    int32_t           usm_q8;
    uint32_t          seed_base;
} SpkSmpJob;

/* ============================================================================
 * Static BSS Arena (Zero malloc; total image ~352 KB inside 380 KB arena!)
 * ============================================================================ */

static const S5CoreApi *s_api          = 0;
static S5KvHandle       s_kv           = 0;
static cdu_enc_fn       s_orig_cdu_a   = 0;
static cdu_enc_fn       s_orig_cdu_b   = 0;
static lv_style_fn      s_orig_lv_gate = 0;
static exif_ifd_write_fn s_orig_ifd_wr = 0;
static S5HookId         s_exif_hook_id = -1;
static volatile uint32_t s_exif_lock   = 0u;
static uint32_t         s_exif_hits    = 0u;
static S5ExifTagDesc    s_ifd0_tbl[EXIF_JPEG_IFD0_CNT + 1u];
static char             s_exif_desc[192];

/* Active spectral assets (~51.4 KB) */
static SpkCoreFile      s_core        __attribute__((aligned(32)));
static SpkFilmFile      s_film        __attribute__((aligned(32)));
static SpkPrintFile     s_print       __attribute__((aligned(32)));
static SpkBakeCtx       s_ctx         __attribute__((aligned(32)));

/* Active baked LUT tables (~151.6 KB) */
static uint16_t         s_beef9[SPK_BEEF9_WORDS]      __attribute__((aligned(32)));
static uint32_t         s_lut_ycbcr[SPK_YCBCR33_NODES] __attribute__((aligned(32)));
static uint8_t          s_lut17_y[SPK_YCBCR17_NODES]  __attribute__((aligned(32)));

/* 24MP Spatial effect buffers (~117 KB) */
static uint8_t          s_hal_buf[SPK_HAL_H][SPK_HAL_W][3] __attribute__((aligned(32)));
static int8_t           s_row_noise[3][SPK_MAX_ROW_W]      __attribute__((aligned(32)));
static uint8_t          s_row_usm[3][SPK_MAX_ROW_W]        __attribute__((aligned(32)));

/* 3-Core SMP worker stacks (4 KB) & job control */
static uint8_t          s_w_stk[2][2048] __attribute__((aligned(8)));
static SpkSmpJob        s_job            __attribute__((aligned(32)));

/* Runtime & UI state */
static SpkUserCfg       s_cfg;
static uint8_t          s_core_ok     = 0u;
static uint8_t          s_ready       = 0u;
static uint8_t          s_active_grid = 17u;
static uint8_t          s_baked_cs    = 0xFFu; /* Effective engine CS (0=V-Log, 1=sRGB/709, 2=HLG) */
static uint8_t          s_loaded_drv  = 0u;
static int32_t          s_loaded_film = -1;
static int32_t          s_loaded_prnt = -1;
static uint32_t         s_saved_slot1 = 0u;
static uint32_t         s_last_bake_ms = 0u;
static uint32_t         s_last_cdu_ms  = 0u;
static uint32_t         s_cdu_hits     = 0u;
static uint32_t         s_prev_y_va    = 0u;
static uint32_t         s_prev_c_va    = 0u;
static uint32_t         s_prev_w       = 0u;
static uint32_t         s_prev_h       = 0u;

static uint8_t          s_smp_state   = 0u; /* 0=uninit, 1=ready, 2=single-core */
static uint8_t          s_smp_workers = 0u;
static int32_t          s_w_tid[2]    = { 0, 0 };

/* ============================================================================
 * Small Zero-Dependency Helpers
 * ============================================================================ */

static void byte_copy(void *dst, const void *src, uint32_t n) {
    volatile uint8_t *d = (volatile uint8_t *)dst;
    const uint8_t *s = (const uint8_t *)src;
    for (uint32_t i = 0u; i < n; ++i) d[i] = s[i];
}

static inline uint32_t get32_le(const unsigned char *p) {
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) |
           ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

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

static void str_append(char *dst, uint32_t *pos, uint32_t cap, const char *s) {
    while (*s && *pos + 1u < cap)
        dst[(*pos)++] = *s++;
    dst[*pos] = '\0';
}

static void str_append_n(char *dst, uint32_t *pos, uint32_t cap, const char *s, uint32_t max_n) {
    for (uint32_t i = 0u; i < max_n && s[i] && *pos + 1u < cap; ++i) {
        uint8_t ch = (uint8_t)s[i];
        if (ch >= 0x20u && ch <= 0x7Eu)
            dst[(*pos)++] = (char)ch;
    }
    dst[*pos] = '\0';
}

static void maybe_ensure_exif_hook(void);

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

static void build_spk_path(char dst[28], uint8_t drv, const char *fname) {
    uint32_t pos = 0u;
    dst[pos++] = (drv == 0u) ? 'A' : 'B';
    dst[pos++] = ':'; dst[pos++] = '\\';
    dst[pos++] = 'S'; dst[pos++] = 'P'; dst[pos++] = 'K'; dst[pos++] = '\\';
    for (uint32_t i = 0u; fname[i] && pos < 27u; ++i)
        dst[pos++] = fname[i];
    dst[pos] = '\0';
}

/* Fast 4x-unrolled per-row L1/L2 D-Cache maintenance */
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
 * Verified DC-S5 9^3 0xBEEF Octant Permutation + Live View Hardware Sync
 * ============================================================================ */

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

static void sync_liveview_isp(void) {
    volatile uint32_t *slot_ptrs = (volatile uint32_t *)(uintptr_t)ADDR_LUT_SLOT_PTRS;
    uint32_t beef_addr = (uint32_t)(uintptr_t)&s_beef9[0];

    if (!s_cfg.enabled || !s_cfg.lv_sync || !s_ready) {
        if (slot_ptrs[1] == beef_addr && s_saved_slot1 != 0u) {
            slot_ptrs[1] = s_saved_slot1;
            *(volatile uint8_t *)(uintptr_t)ADDR_LCD_VA_EN_U8 = 0u;
            *(volatile uint8_t *)(uintptr_t)ADDR_HDMI_VA_EN_U8 = 0u;
            *(volatile uint32_t *)(uintptr_t)ADDR_LCD_VA_TYPE = 0u;
            *(volatile uint32_t *)(uintptr_t)ADDR_HDMI_VA_TYPE = 0u;
            ((lv_lut_apply_fn)(uintptr_t)FN_LV_LUT_APPLY)(0u, 0u, 0u);
        }
        return;
    }

    if (s_beef9[0] != 0xBEEFu || s_beef9[1] != 1u)
        return;

    s_api->dcache_clean(beef_addr, SPK_BEEF9_WORDS * 2u);
    if (slot_ptrs[1] != beef_addr && slot_ptrs[1] != 0u)
        s_saved_slot1 = slot_ptrs[1];
    slot_ptrs[1] = beef_addr;

    *(volatile uint8_t *)(uintptr_t)ADDR_LUT_SLOT_U8 = 1u;
    *(volatile uint32_t *)(uintptr_t)ADDR_LUT_SLOT_U32 = 1u;
    *(volatile uint8_t *)(uintptr_t)ADDR_LCD_VA_EN_U8 = 1u;
    *(volatile uint8_t *)(uintptr_t)ADDR_HDMI_VA_EN_U8 = 1u;
    *(volatile uint32_t *)(uintptr_t)ADDR_LCD_VA_TYPE = 1u;
    *(volatile uint32_t *)(uintptr_t)ADDR_HDMI_VA_TYPE = 1u;

    volatile uint8_t *dirty = (volatile uint8_t *)(uintptr_t)ADDR_LUT_FORCE_DIRTY;
    dirty[0] = 1u;
    dirty[1] = 1u;
    *(volatile uint8_t *)(uintptr_t)ADDR_LCD_LUT_DIRTY = 1u;
    *(volatile uint8_t *)(uintptr_t)ADDR_HDMI_LUT_DIRTY = 1u;

    ((lv_lut_apply_fn)(uintptr_t)FN_LV_LUT_APPLY)(1u, 1u, 1u);
}

static int hook_lv_style_gate(uint32_t style) {
    /* Fast 2-cycle self-healing check in case 07_postboot3 loaded late or reloaded on mode switch */
    maybe_ensure_exif_hook();
    if (s_cfg.enabled && s_cfg.lv_sync && s_ready)
        return 1; /* Unlock 9^3 Live View ISP preview for ALL Photo Styles */
    return s_orig_lv_gate ? s_orig_lv_gate(style) : 0;
}

/* ============================================================================
 * On-Camera 81-Wavelength Spectral Baking (9^3 0xBEEF + 17^3 / 33^3 Direct-YCbCr)
 * ============================================================================ */

static void bake_ycbcr_slice(uint32_t cr_i, uint32_t grid, const SpkBakeParams *bp) {
    uint32_t step = (grid == 33u) ? 8u : 16u;
    uint32_t cr_u = cr_i * step;
    if (cr_u > 255u) cr_u = 255u;
    float cr = (float)((int32_t)cr_u - 128);
    uint32_t g2 = grid * grid;
    uint32_t base_cr = cr_i * g2;

    for (uint32_t cb_i = 0u; cb_i < grid; ++cb_i) {
        uint32_t cb_u = cb_i * step;
        if (cb_u > 255u) cb_u = 255u;
        float cb = (float)((int32_t)cb_u - 128);
        uint32_t base_cb = base_cr + cb_i * grid;

        for (uint32_t y_i = 0u; y_i < grid; ++y_i) {
            uint32_t y_u = y_i * step;
            if (y_u > 255u) y_u = 255u;
            float y = (float)y_u;

            /* BT.601 Full-Range YCbCr -> RGB [0,1] */
            float r = spk_clampf((y + 1.402f * cr) * (1.0f / 255.0f), 0.0f, 1.0f);
            float g = spk_clampf((y - 0.344136f * cb - 0.714136f * cr) * (1.0f / 255.0f), 0.0f, 1.0f);
            float b = spk_clampf((y + 1.772f * cb) * (1.0f / 255.0f), 0.0f, 1.0f);

            float out[3];
            spk_eval_rgb(&s_ctx, &s_film, bp, r, g, b, out);

            float r255 = out[0] * 255.0f;
            float g255 = out[1] * 255.0f;
            float b255 = out[2] * 255.0f;
            int32_t yo  = (int32_t)(0.299f * r255 + 0.587f * g255 + 0.114f * b255 + 0.5f);
            float   cbf = -0.168736f * r255 - 0.331264f * g255 + 0.5f * b255;
            float   crf =  0.5f * r255 - 0.418688f * g255 - 0.081312f * b255;
            int32_t cbo = (int32_t)(cbf + (cbf >= 0.0f ? 0.5f : -0.5f));
            int32_t cro = (int32_t)(crf + (crf >= 0.0f ? 0.5f : -0.5f));
            uint32_t yu  = (uint32_t)spk_clamp_u8_i32(yo);
            uint32_t cbu = (uint32_t)((int32_t)spk_clamp_s8_i32(cbo) + 128);
            uint32_t cru = (uint32_t)((int32_t)spk_clamp_s8_i32(cro) + 128);

            uint32_t idx = base_cb + y_i;
            s_lut_ycbcr[idx] = yu | (cbu << 8) | (cru << 16);
            if (grid == 17u)
                s_lut17_y[idx] = (uint8_t)yu;
        }
    }
}

static void bake_beef9_all(const SpkBakeParams *bp) {
    for (uint32_t i = 0u; i < SPK_BEEF9_WORDS; ++i) s_beef9[i] = 0u;
    s_beef9[0] = 0xBEEFu;
    s_beef9[1] = 1u;

    for (uint32_t b = 0u; b < 9u; ++b) {
        float bf = (float)b * 0.125f;
        for (uint32_t g = 0u; g < 9u; ++g) {
            float gf = (float)g * 0.125f;
            for (uint32_t r = 0u; r < 9u; ++r) {
                float rf = (float)r * 0.125f;
                float out[3];
                spk_eval_rgb(&s_ctx, &s_film, bp, rf, gf, bf, out);
                uint32_t r6 = (uint32_t)(out[0] * 63.0f + 0.5f);
                uint32_t g6 = (uint32_t)(out[1] * 63.0f + 0.5f);
                uint32_t b6 = (uint32_t)(out[2] * 63.0f + 0.5f);
                if (r6 > 63u) r6 = 63u;
                if (g6 > 63u) g6 = 63u;
                if (b6 > 63u) b6 = 63u;
                uint32_t slot = BEEF9_SLOT_OFF[b * 81u + g * 9u + r];
                s_beef9[2u + slot * 2u]      = (uint16_t)((r6 & 0x3Fu) | ((b6 & 0x3Fu) << 6) | ((g6 & 0x0Fu) << 12));
                s_beef9[2u + slot * 2u + 1u] = (uint16_t)((g6 >> 4) & 0x03u);
            }
        }
    }
}

/* ============================================================================
 * Branchless 16-Pixel NEON Tetrahedral 17^3 & 33^3 Strip Kernels
 * (Plus Pre-LUT Halation Injection + Post-LUT Dye-Cloud Grain & USM!)
 * ============================================================================ */

static const uint32_t TET_OFF17[8] = {
    (306u << 16) | 289u, (306u << 16) | 289u, (306u << 16) |  17u, ( 18u << 16) |  17u,
    (290u << 16) | 289u, (290u << 16) |   1u, ( 18u << 16) |   1u, ( 18u << 16) |   1u,
};

static const uint32_t TET_OFF33[8] = {
    (1122u << 16) | 1089u, (1122u << 16) | 1089u, (1122u << 16) |   33u, (  34u << 16) |   33u,
    (1090u << 16) | 1089u, (1090u << 16) |    1u, (  34u << 16) |    1u, (  34u << 16) |    1u,
};

static inline void process_pair_scalar17(const uint32_t *p_uv, uint8_t y0, uint8_t y1,
                                         uint32_t cb_w, uint32_t cr_w, int cb_ge_cr,
                                         uint32_t d0, uint32_t d1, uint8_t *yp, int8_t *cp,
                                         int do_chroma) {
    const uint32_t *p0 = p_uv + (y0 >> 4);
    uint32_t yw0 = (y0 & 15u) + (y0 >= 248u ? 1u : 0u);
    uint32_t v0 = p0[0], v3 = p0[307], v1, v2, w1, w2, w3;
    if (cb_ge_cr) {
        if (yw0 >= cb_w)      { v1 = p0[1];   v2 = p0[18];  w1 = yw0;  w2 = cb_w; w3 = cr_w; }
        else if (yw0 >= cr_w) { v1 = p0[17];  v2 = p0[18];  w1 = cb_w; w2 = yw0;  w3 = cr_w; }
        else                  { v1 = p0[17];  v2 = p0[306]; w1 = cb_w; w2 = cr_w; w3 = yw0;  }
    } else {
        if (yw0 >= cr_w)      { v1 = p0[1];   v2 = p0[290]; w1 = yw0;  w2 = cr_w; w3 = cb_w; }
        else if (yw0 >= cb_w) { v1 = p0[289]; v2 = p0[290]; w1 = cr_w; w2 = yw0;  w3 = cb_w; }
        else                  { v1 = p0[289]; v2 = p0[306]; w1 = cr_w; w2 = cb_w; w3 = yw0;  }
    }
    uint32_t k0 = 16u - w1, k1 = w1 - w2, k2 = w2 - w3, k3 = w3;
    uint32_t ycr = (v0 & 0x00FF00FFu) * k0 + (v1 & 0x00FF00FFu) * k1 +
                   (v2 & 0x00FF00FFu) * k2 + (v3 & 0x00FF00FFu) * k3 + (d0 | (d0 << 16));
    yp[0] = (uint8_t)(ycr >> 4);
    if (do_chroma) {
        uint32_t cbv = ((v0 >> 8) & 0xFFu) * k0 + ((v1 >> 8) & 0xFFu) * k1 +
                       ((v2 >> 8) & 0xFFu) * k2 + ((v3 >> 8) & 0xFFu) * k3 + d0;
        cp[0] = (int8_t)((int32_t)(cbv >> 4) - 128);
        cp[1] = (int8_t)((int32_t)(ycr >> 20) - 128);
    }

    const uint8_t *p1b = (const uint8_t *)(p_uv + (y1 >> 4));
    uint32_t yw1 = (y1 & 15u) + (y1 >= 248u ? 1u : 0u);
    uint32_t q0 = p1b[0], q3 = p1b[307u << 2], q1, q2, u1, u2, u3;
    if (cb_ge_cr) {
        if (yw1 >= cb_w)      { q1 = p1b[4];        q2 = p1b[18u << 2];  u1 = yw1;  u2 = cb_w; u3 = cr_w; }
        else if (yw1 >= cr_w) { q1 = p1b[17u << 2]; q2 = p1b[18u << 2];  u1 = cb_w; u2 = yw1;  u3 = cr_w; }
        else                  { q1 = p1b[17u << 2]; q2 = p1b[306u << 2]; u1 = cb_w; u2 = cr_w; u3 = yw1;  }
    } else {
        if (yw1 >= cr_w)      { q1 = p1b[4];         q2 = p1b[290u << 2]; u1 = yw1;  u2 = cr_w; u3 = cb_w; }
        else if (yw1 >= cb_w) { q1 = p1b[289u << 2]; q2 = p1b[290u << 2]; u1 = cr_w; u2 = yw1;  u3 = cb_w; }
        else                  { q1 = p1b[289u << 2]; q2 = p1b[306u << 2]; u1 = cr_w; u2 = cb_w; u3 = yw1;  }
    }
    yp[1] = (uint8_t)((q0 * (16u - u1) + q1 * (u1 - u2) + q2 * (u2 - u3) + q3 * u3 + d1) >> 4);
}

static inline void process_pair_scalar33(const uint32_t *p_uv, uint8_t y0, uint8_t y1,
                                         uint32_t cb_w, uint32_t cr_w, int cb_ge_cr,
                                         uint32_t d0, uint32_t d1, uint8_t *yp, int8_t *cp,
                                         int do_chroma) {
    const uint32_t *p0 = p_uv + (y0 >> 3);
    uint32_t yw0 = (y0 & 7u) + (y0 >= 252u ? 1u : 0u);
    uint32_t v0 = p0[0], v3 = p0[1123], v1, v2, w1, w2, w3;
    if (cb_ge_cr) {
        if (yw0 >= cb_w)      { v1 = p0[1];    v2 = p0[34];   w1 = yw0;  w2 = cb_w; w3 = cr_w; }
        else if (yw0 >= cr_w) { v1 = p0[33];   v2 = p0[34];   w1 = cb_w; w2 = yw0;  w3 = cr_w; }
        else                  { v1 = p0[33];   v2 = p0[1122]; w1 = cb_w; w2 = cr_w; w3 = yw0;  }
    } else {
        if (yw0 >= cr_w)      { v1 = p0[1];    v2 = p0[1090]; w1 = yw0;  w2 = cr_w; w3 = cb_w; }
        else if (yw0 >= cb_w) { v1 = p0[1089]; v2 = p0[1090]; w1 = cr_w; w2 = yw0;  w3 = cb_w; }
        else                  { v1 = p0[1089]; v2 = p0[1122]; w1 = cr_w; w2 = cb_w; w3 = yw0;  }
    }
    uint32_t k0 = 8u - w1, k1 = w1 - w2, k2 = w2 - w3, k3 = w3;
    uint32_t ycr = (v0 & 0x00FF00FFu) * k0 + (v1 & 0x00FF00FFu) * k1 +
                   (v2 & 0x00FF00FFu) * k2 + (v3 & 0x00FF00FFu) * k3 + (d0 | (d0 << 16));
    yp[0] = (uint8_t)(ycr >> 3);
    if (do_chroma) {
        uint32_t cbv = ((v0 >> 8) & 0xFFu) * k0 + ((v1 >> 8) & 0xFFu) * k1 +
                       ((v2 >> 8) & 0xFFu) * k2 + ((v3 >> 8) & 0xFFu) * k3 + d0;
        cp[0] = (int8_t)((int32_t)(cbv >> 3) - 128);
        cp[1] = (int8_t)((int32_t)(ycr >> 19) - 128);
    }

    const uint8_t *p1b = (const uint8_t *)(p_uv + (y1 >> 3));
    uint32_t yw1 = (y1 & 7u) + (y1 >= 252u ? 1u : 0u);
    uint32_t q0 = p1b[0], q3 = p1b[1123u << 2], q1, q2, u1, u2, u3;
    if (cb_ge_cr) {
        if (yw1 >= cb_w)      { q1 = p1b[4];         q2 = p1b[34u << 2];   u1 = yw1;  u2 = cb_w; u3 = cr_w; }
        else if (yw1 >= cr_w) { q1 = p1b[33u << 2];  q2 = p1b[34u << 2];   u1 = cb_w; u2 = yw1;  u3 = cr_w; }
        else                  { q1 = p1b[33u << 2];  q2 = p1b[1122u << 2]; u1 = cb_w; u2 = cr_w; u3 = yw1;  }
    } else {
        if (yw1 >= cr_w)      { q1 = p1b[4];          q2 = p1b[1090u << 2]; u1 = yw1;  u2 = cr_w; u3 = cb_w; }
        else if (yw1 >= cb_w) { q1 = p1b[1089u << 2]; q2 = p1b[1090u << 2]; u1 = cr_w; u2 = yw1;  u3 = cb_w; }
        else                  { q1 = p1b[1089u << 2]; q2 = p1b[1122u << 2]; u1 = cr_w; u2 = cb_w; u3 = yw1;  }
    }
    yp[1] = (uint8_t)((q0 * (8u - u1) + q1 * (u1 - u2) + q2 * (u2 - u3) + q3 * u3 + d1) >> 3);
}

__attribute__((optimize("O3"), always_inline))
static inline uint8x16_t neon_even4_17(const uint32_t *lut4, const uint16_t *idx, const uint8_t *cd,
                                       uint8x8_t ek0, uint8x8_t ek1, uint8x8_t ek2, uint8x8_t ek3,
                                       uint8x8_t tbl_lo, uint8x8_t tbl_hi, uint16x8_t vd0) {
    uint32x4_t v0 = vdupq_n_u32(0u), v1 = vdupq_n_u32(0u), v2 = vdupq_n_u32(0u), v3 = vdupq_n_u32(0u);
    const uint32_t *p; uint32_t off;
    #define G17(L) p = lut4 + idx[L]; off = TET_OFF17[cd[L]]; \
        v0 = vld1q_lane_u32(p, v0, L); v1 = vld1q_lane_u32(p + (off & 0xFFFFu), v1, L); \
        v2 = vld1q_lane_u32(p + (off >> 16), v2, L); v3 = vld1q_lane_u32(p + 307u, v3, L)
    G17(0); G17(1); G17(2); G17(3);
    #undef G17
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
    return vcombine_u8(vshrn_n_u16(vaddq_u16(sl, vd0), 4), vshrn_n_u16(vaddq_u16(sh, vd0), 4));
}

__attribute__((optimize("O3"), always_inline))
static inline uint8x16_t neon_even4_33(const uint32_t *lut4, const uint16_t *idx, const uint8_t *cd,
                                       uint8x8_t ek0, uint8x8_t ek1, uint8x8_t ek2, uint8x8_t ek3,
                                       uint8x8_t tbl_lo, uint8x8_t tbl_hi, uint16x8_t vd0) {
    uint32x4_t v0 = vdupq_n_u32(0u), v1 = vdupq_n_u32(0u), v2 = vdupq_n_u32(0u), v3 = vdupq_n_u32(0u);
    const uint32_t *p; uint32_t off;
    #define G33(L) p = lut4 + idx[L]; off = TET_OFF33[cd[L]]; \
        v0 = vld1q_lane_u32(p, v0, L); v1 = vld1q_lane_u32(p + (off & 0xFFFFu), v1, L); \
        v2 = vld1q_lane_u32(p + (off >> 16), v2, L); v3 = vld1q_lane_u32(p + 1123u, v3, L)
    G33(0); G33(1); G33(2); G33(3);
    #undef G33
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
    return vcombine_u8(vshrn_n_u16(vaddq_u16(sl, vd0), 3), vshrn_n_u16(vaddq_u16(sh, vd0), 3));
}

__attribute__((optimize("O3"), noinline))
static void render_row_lut17_neon(uint8_t *y_row, int8_t *c_row, uint32_t w, uint32_t row, int do_chroma) {
    const uint32_t *const lut4 = s_lut_ycbcr;
    const uint8_t  *const luty = s_lut17_y;
    static const uint8_t BCAST_01[8] = { 0, 0, 0, 0, 1, 1, 1, 1 };
    static const uint8_t BCAST_23[8] = { 2, 2, 2, 2, 3, 3, 3, 3 };
    const uint8x8_t tbl_01 = vld1_u8(BCAST_01);
    const uint8x8_t tbl_23 = vld1_u8(BCAST_23);

    uint32_t d0 = (row & 1u) ? 14u : 2u;
    uint32_t d1 = (row & 1u) ?  6u : 10u;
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

        uint8x8_t cbw = vsub_u8(vand_u8(vcb, vdup_n_u8(15u)), vcge_u8(vcb, vdup_n_u8(248u)));
        uint8x8_t crw = vsub_u8(vand_u8(vcr, vdup_n_u8(15u)), vcge_u8(vcr, vdup_n_u8(248u)));
        uint8x8_t m_cb_cr = vand_u8(vcge_u8(cbw, crw), vdup_n_u8(2u));
        uint8x8_t cri = vshr_n_u8(vcr, 4);
        uint16x8_t uv_base = vmlal_u8(vmlal_u8(vshll_n_u8(cri, 8), cri, vdup_n_u8(33u)),
                                      vshr_n_u8(vcb, 4), vdup_n_u8(17u));

        uint8x8_t out_y1;
        {
            uint8x8_t y1w = vsub_u8(vand_u8(vy.val[1], vdup_n_u8(15u)), vcge_u8(vy.val[1], vdup_n_u8(248u)));
            uint8x8_t cd1_v = vorr_u8(vorr_u8(vand_u8(vcge_u8(y1w, cbw), vdup_n_u8(4u)), m_cb_cr),
                                      vand_u8(vcge_u8(y1w, crw), vdup_n_u8(1u)));
            uint8x8_t o_mx = vmax_u8(y1w, cbw), o_mn = vmin_u8(y1w, cbw);
            uint8x8_t o_w1 = vmax_u8(o_mx, crw), o_t = vmin_u8(o_mx, crw);
            uint8x8_t o_w2 = vmax_u8(o_mn, o_t), o_w3 = vmin_u8(o_mn, o_t);

            uint16_t idx1[8]; uint8_t cd1[8];
            vst1q_u16(idx1, vaddw_u8(uv_base, vshr_n_u8(vy.val[1], 4)));
            vst1_u8(cd1, cd1_v);

            uint8x8_t q0 = vdup_n_u8(0u), q1 = vdup_n_u8(0u), q2 = vdup_n_u8(0u), q3 = vdup_n_u8(0u);
            const uint8_t *po; uint32_t off;
            #define GO17(L) po = luty + idx1[L]; off = TET_OFF17[cd1[L]]; \
                q0 = vld1_lane_u8(po, q0, L); q1 = vld1_lane_u8(po + (off & 0xFFFFu), q1, L); \
                q2 = vld1_lane_u8(po + (off >> 16), q2, L); q3 = vld1_lane_u8(po + 307u, q3, L)
            GO17(0); GO17(1); GO17(2); GO17(3); GO17(4); GO17(5); GO17(6); GO17(7);
            #undef GO17

            uint16x8_t acc_o = vmull_u8(q0, vsub_u8(vdup_n_u8(16u), o_w1));
            acc_o = vmlal_u8(acc_o, q1, vsub_u8(o_w1, o_w2));
            acc_o = vmlal_u8(acc_o, q2, vsub_u8(o_w2, o_w3));
            acc_o = vmlal_u8(acc_o, q3, o_w3);
            out_y1 = vshrn_n_u16(vaddq_u16(acc_o, vd1), 4);
        }

        uint8x8_t y0w = vsub_u8(vand_u8(vy.val[0], vdup_n_u8(15u)), vcge_u8(vy.val[0], vdup_n_u8(248u)));
        uint8x8_t cd0_v = vorr_u8(vorr_u8(vand_u8(vcge_u8(y0w, cbw), vdup_n_u8(4u)), m_cb_cr),
                                  vand_u8(vcge_u8(y0w, crw), vdup_n_u8(1u)));
        uint8x8_t e_mx = vmax_u8(y0w, cbw), e_mn = vmin_u8(y0w, cbw);
        uint8x8_t e_w1 = vmax_u8(e_mx, crw), e_t = vmin_u8(e_mx, crw);
        uint8x8_t e_w2 = vmax_u8(e_mn, e_t), e_w3 = vmin_u8(e_mn, e_t);
        uint8x8_t ek0 = vsub_u8(vdup_n_u8(16u), e_w1), ek1 = vsub_u8(e_w1, e_w2);
        uint8x8_t ek2 = vsub_u8(e_w2, e_w3), ek3 = e_w3;

        uint16_t idx0[8]; uint8_t cd0[8];
        vst1q_u16(idx0, vaddw_u8(uv_base, vshr_n_u8(vy.val[0], 4)));
        vst1_u8(cd0, cd0_v);

        uint8x16_t lo4 = neon_even4_17(lut4, idx0, cd0, ek0, ek1, ek2, ek3, tbl_01, tbl_23, vd0);
        uint8x16_t hi4 = neon_even4_17(lut4, idx0 + 4, cd0 + 4,
                                       vext_u8(ek0, ek0, 4), vext_u8(ek1, ek1, 4),
                                       vext_u8(ek2, ek2, 4), vext_u8(ek3, ek3, 4),
                                       tbl_01, tbl_23, vd0);

        uint8x16x2_t u0 = vuzpq_u8(lo4, hi4);
        uint8x8x2_t ycr = vuzp_u8(vget_low_u8(u0.val[0]), vget_high_u8(u0.val[0]));
        uint8x8x2_t cbz = vuzp_u8(vget_low_u8(u0.val[1]), vget_high_u8(u0.val[1]));

        uint8x8x2_t y_out = {{ ycr.val[0], out_y1 }};
        vst2_u8(y_row + x, y_out);
        if (do_chroma) {
            uint8x8x2_t c_out = {{ veor_u8(cbz.val[0], vdup_n_u8(0x80u)),
                                   veor_u8(ycr.val[1], vdup_n_u8(0x80u)) }};
            vst2_u8((uint8_t *)(c_row + x), c_out);
        }
    }

    for (; x < w; x += 2u) {
        uint32_t cb_u = (uint32_t)((int32_t)c_row[x] + 128);
        uint32_t cr_u = (uint32_t)((int32_t)c_row[x + 1u] + 128);
        const uint32_t *p_uv = lut4 + (cr_u >> 4) * 289u + (cb_u >> 4) * 17u;
        uint32_t cb_w = (cb_u & 15u) + (cb_u >= 248u ? 1u : 0u);
        uint32_t cr_w = (cr_u & 15u) + (cr_u >= 248u ? 1u : 0u);
        process_pair_scalar17(p_uv, y_row[x], y_row[x + 1u], cb_w, cr_w,
                              cb_w >= cr_w, d0, d1, y_row + x, c_row + x, do_chroma);
    }
}

__attribute__((optimize("O3"), noinline))
static void render_row_lut33_neon(uint8_t *y_row, int8_t *c_row, uint32_t w, uint32_t row, int do_chroma) {
    const uint32_t *const lut4 = s_lut_ycbcr;
    static const uint8_t BCAST_01[8] = { 0, 0, 0, 0, 1, 1, 1, 1 };
    static const uint8_t BCAST_23[8] = { 2, 2, 2, 2, 3, 3, 3, 3 };
    const uint8x8_t tbl_01 = vld1_u8(BCAST_01);
    const uint8x8_t tbl_23 = vld1_u8(BCAST_23);

    uint32_t d0 = (row & 1u) ? 7u : 1u;
    uint32_t d1 = (row & 1u) ? 3u : 5u;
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

        uint8x8_t cbw = vsub_u8(vand_u8(vcb, vdup_n_u8(7u)), vcge_u8(vcb, vdup_n_u8(252u)));
        uint8x8_t crw = vsub_u8(vand_u8(vcr, vdup_n_u8(7u)), vcge_u8(vcr, vdup_n_u8(252u)));
        uint8x8_t m_cb_cr = vand_u8(vcge_u8(cbw, crw), vdup_n_u8(2u));
        uint8x8_t cri = vshr_n_u8(vcr, 3);
        uint8x8_t cbi = vshr_n_u8(vcb, 3);
        uint16x8_t uv_base = vmlal_u8(vmlal_u8(vshlq_n_u16(vmovl_u8(cri), 10),
                                               cri, vdup_n_u8(65u)),
                                      cbi, vdup_n_u8(33u));

        uint8x8_t y0w = vsub_u8(vand_u8(vy.val[0], vdup_n_u8(7u)), vcge_u8(vy.val[0], vdup_n_u8(252u)));
        uint8x8_t cd0_v = vorr_u8(vorr_u8(vand_u8(vcge_u8(y0w, cbw), vdup_n_u8(4u)), m_cb_cr),
                                  vand_u8(vcge_u8(y0w, crw), vdup_n_u8(1u)));
        uint8x8_t e_mx = vmax_u8(y0w, cbw), e_mn = vmin_u8(y0w, cbw);
        uint8x8_t e_w1 = vmax_u8(e_mx, crw), e_t = vmin_u8(e_mx, crw);
        uint8x8_t e_w2 = vmax_u8(e_mn, e_t), e_w3 = vmin_u8(e_mn, e_t);
        uint8x8_t ek0 = vsub_u8(vdup_n_u8(8u), e_w1), ek1 = vsub_u8(e_w1, e_w2);
        uint8x8_t ek2 = vsub_u8(e_w2, e_w3), ek3 = e_w3;

        uint16_t idx0[8]; uint8_t cd0[8];
        vst1q_u16(idx0, vaddw_u8(uv_base, vshr_n_u8(vy.val[0], 3)));
        vst1_u8(cd0, cd0_v);

        uint8x16_t lo4 = neon_even4_33(lut4, idx0, cd0, ek0, ek1, ek2, ek3, tbl_01, tbl_23, vd0);
        uint8x16_t hi4 = neon_even4_33(lut4, idx0 + 4, cd0 + 4,
                                       vext_u8(ek0, ek0, 4), vext_u8(ek1, ek1, 4),
                                       vext_u8(ek2, ek2, 4), vext_u8(ek3, ek3, 4),
                                       tbl_01, tbl_23, vd0);

        uint8x8_t out_y1;
        {
            uint8x8_t y1w = vsub_u8(vand_u8(vy.val[1], vdup_n_u8(7u)), vcge_u8(vy.val[1], vdup_n_u8(252u)));
            uint8x8_t cd1_v = vorr_u8(vorr_u8(vand_u8(vcge_u8(y1w, cbw), vdup_n_u8(4u)), m_cb_cr),
                                      vand_u8(vcge_u8(y1w, crw), vdup_n_u8(1u)));
            uint8x8_t o_mx = vmax_u8(y1w, cbw), o_mn = vmin_u8(y1w, cbw);
            uint8x8_t o_w1 = vmax_u8(o_mx, crw), o_t = vmin_u8(o_mx, crw);
            uint8x8_t o_w2 = vmax_u8(o_mn, o_t), o_w3 = vmin_u8(o_mn, o_t);

            uint16_t idx1[8]; uint8_t cd1[8];
            vst1q_u16(idx1, vaddw_u8(uv_base, vshr_n_u8(vy.val[1], 3)));
            vst1_u8(cd1, cd1_v);

            uint8x8_t q0 = vdup_n_u8(0u), q1 = vdup_n_u8(0u), q2 = vdup_n_u8(0u), q3 = vdup_n_u8(0u);
            const uint32_t *po; uint32_t off;
            #define GO33(L) po = lut4 + idx1[L]; off = TET_OFF33[cd1[L]]; \
                q0 = vld1_lane_u8((const uint8_t *)po, q0, L); \
                q1 = vld1_lane_u8((const uint8_t *)(po + (off & 0xFFFFu)), q1, L); \
                q2 = vld1_lane_u8((const uint8_t *)(po + (off >> 16)), q2, L); \
                q3 = vld1_lane_u8((const uint8_t *)(po + 1123u), q3, L)
            GO33(0); GO33(1); GO33(2); GO33(3); GO33(4); GO33(5); GO33(6); GO33(7);
            #undef GO33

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
        vst2_u8(y_row + x, y_out);
        if (do_chroma) {
            uint8x8x2_t c_out = {{ veor_u8(cbz.val[0], vdup_n_u8(0x80u)),
                                   veor_u8(ycr.val[1], vdup_n_u8(0x80u)) }};
            vst2_u8((uint8_t *)(c_row + x), c_out);
        }
    }

    for (; x < w; x += 2u) {
        uint32_t cb_u = (uint32_t)((int32_t)c_row[x] + 128);
        uint32_t cr_u = (uint32_t)((int32_t)c_row[x + 1u] + 128);
        const uint32_t *p_uv = lut4 + (cr_u >> 3) * 1089u + (cb_u >> 3) * 33u;
        uint32_t cb_w = (cb_u & 7u) + (cb_u >= 252u ? 1u : 0u);
        uint32_t cr_w = (cr_u & 7u) + (cr_u >= 252u ? 1u : 0u);
        process_pair_scalar33(p_uv, y_row[x], y_row[x + 1u], cb_w, cr_w,
                              cb_w >= cr_w, d0, d1, y_row + x, c_row + x, do_chroma);
    }
}

/* Process a 16-row strip on core slot `worker_slot` (0=main, 1/2=SMP workers) */
static void process_render_strip(uint32_t r0, uint32_t r1, uint32_t worker_slot, int is_33) {
    uint32_t w = s_job.w;
    uint32_t span = (w + 31u) & ~31u;
    int8_t  *prev_n = s_row_noise[worker_slot];
    uint8_t *prev_y = s_row_usm[worker_slot];
    int can_post = (w <= SPK_MAX_ROW_W) && (s_job.grain_amp > 0 || s_job.usm_q8 > 0);

    for (uint32_t row = r0; row < r1; ++row) {
        uint32_t y_row_va = s_job.y_va + row * s_job.ys;
        uint32_t c_row_idx = s_job.is_nv16 ? row : (row >> 1);
        uint32_t c_row_va = s_job.c_va + c_row_idx * s_job.cs;
        /* For NV12 (4:2:0), update chroma on the odd row AFTER both Y rows read original chroma! */
        int do_chroma = s_job.is_nv16 ? 1 : ((row & 1u) != 0u);

        if (s_job.y_cached) dcache_clean_inv_span(y_row_va, span);
        if (s_job.c_cached && (s_job.is_nv16 || (row & 1u) == 0u))
            dcache_clean_inv_span(c_row_va, span);
        if (s_job.y_cached || s_job.c_cached)
            __asm__ volatile("dsb sy" ::: "memory");

        uint8_t *y_row = (uint8_t *)(uintptr_t)y_row_va;
        int8_t  *c_row = (int8_t  *)(uintptr_t)c_row_va;

        /* 1. Pre-LUT Halation & In-Emulsion Scatter injection */
        if (s_job.do_hal)
            spk_hal_inject_row(y_row, c_row, do_chroma, w, row, s_job.h, s_hal_buf, s_job.hal_w_q8);

        /* 2. Direct-YCbCr 17^3 or 33^3 NEON Tetrahedral LUT + 2x2 Bayer Dither */
        if (is_33)
            render_row_lut33_neon(y_row, c_row, w, row, do_chroma);
        else
            render_row_lut17_neon(y_row, c_row, w, row, do_chroma);

        /* 3. Post-LUT Dye-Cloud Film Grain + Scanner USM */
        if (can_post) {
            spk_post_grain_usm_row(y_row, c_row, do_chroma, w, row, s_job.seed_base,
                                   s_job.grain_amp, s_job.grain_3x3, s_job.usm_q8,
                                   prev_n, prev_y, (row > r0) ? 1 : 0);
        }

        if (s_job.y_cached) dcache_clean_span(y_row_va, span);
        if (s_job.c_cached && do_chroma) dcache_clean_span(c_row_va, span);
    }
}

/* ============================================================================
 * Unified 3-Core SMP Worker Pool (Auto-Bypasses Cleanly on Single-Core QEMU)
 * ============================================================================ */

static void smp_run_work_loop(uint32_t worker_slot) {
    uint32_t kind = s_job.kind;
    if (kind == SPK_JOB_BAKE_LUT) {
        uint32_t grid = s_job.bake_grid;
        for (;;) {
            uint32_t cr_i = s5_atomic_fetch_add_u32(&s_job.next_idx, 1u);
            if (cr_i >= grid) break;
            bake_ycbcr_slice(cr_i, grid, &s_job.bake_p);
        }
    } else if (kind == SPK_JOB_HAL_EXTRACT) {
        for (;;) {
            uint32_t by0 = s5_atomic_fetch_add_u32(&s_job.next_idx, 8u);
            if (by0 >= SPK_HAL_H) break;
            uint32_t by1 = by0 + 8u;
            if (by1 > SPK_HAL_H) by1 = SPK_HAL_H;
            spk_hal_extract_rows(s_hal_buf, s_job.y_va, s_job.c_va,
                                 s_job.w, s_job.h, s_job.ys, s_job.cs,
                                 s_job.is_nv16, by0, by1, s_job.hal_thresh);
        }
    } else if (kind == SPK_JOB_RENDER_17 || kind == SPK_JOB_RENDER_33) {
        int is_33 = (kind == SPK_JOB_RENDER_33);
        for (;;) {
            uint32_t r0 = s5_atomic_fetch_add_u32(&s_job.next_idx, 16u);
            if (r0 >= s_job.h) break;
            uint32_t r1 = r0 + 16u;
            if (r1 > s_job.h) r1 = s_job.h;
            process_render_strip(r0, r1, worker_slot, is_33);
        }
    }
}

static void smp_worker_entry(uint32_t idx) {
    rtos_tslp_tsk_fn fn_tslp = (rtos_tslp_tsk_fn)(uintptr_t)FN_TSLP_TSK;
    if (idx > 1u) idx = 0u;
    for (;;) {
        (void)fn_tslp(-1); /* TMO_FEVR: zero CPU when idle */
        s5_atomic_or_u32(&s_job.active_mask, 1u << idx);
        __asm__ volatile("dmb sy" ::: "memory");
        if (s_job.running) {
            smp_run_work_loop(idx + 1u);
            __asm__ volatile("dsb sy" ::: "memory");
        }
        __asm__ volatile("dmb sy" ::: "memory");
        s5_atomic_and_not_u32(&s_job.active_mask, 1u << idx);
        __asm__ volatile("dsb sy" ::: "memory");
    }
}

static void smp_ensure_init(void) {
    if (s_smp_state != 0u) return;
    uint32_t max_tid = *(const volatile uint32_t *)(uintptr_t)ADDR_RTOS_MAX_TID;
    if (max_tid < 16u || max_tid > 2048u) {
        s_smp_state = 2u;
        s_smp_workers = 0u;
        return;
    }

    rtos_cre_tsk_fn fn_cre = (rtos_cre_tsk_fn)(uintptr_t)FN_CRE_TSK;
    rtos_set_aff_fn fn_aff = (rtos_set_aff_fn)(uintptr_t)FN_SET_TSK_AFFINITY;
    rtos_sta_tsk_fn fn_sta = (rtos_sta_tsk_fn)(uintptr_t)FN_STA_TSK;
    rtos_get_pri_fn fn_pri = (rtos_get_pri_fn)(uintptr_t)FN_GET_PRI;

    uint32_t pri = 64u;
    if (fn_pri(0, &pri) != 0 || pri < 8u || pri > 240u) pri = 64u;

    void *const volatile *tcb_tbl = (void *const volatile *)(uintptr_t)ADDR_RTOS_TCB_TBL;
    int32_t found[2] = { 0, 0 };
    uint32_t n_found = 0u;
    for (int32_t tid = (int32_t)max_tid; tid >= 1 && n_found < 2u; --tid) {
        if (tcb_tbl[tid - 1] == 0) found[n_found++] = tid;
    }
    if (n_found == 0u) {
        s_smp_state = 2u;
        s_smp_workers = 0u;
        return;
    }

    uint32_t c0 = s5_prof_core_id();
    if (c0 >= 3u) c0 = 0u;
    uint32_t other_cores[2] = { (c0 + 1u) % 3u, (c0 + 2u) % 3u };
    uint8_t active = 0u;
    for (uint32_t i = 0u; i < n_found; ++i) {
        S5Ctsk ctsk;
        ctsk.tskatr  = 0u;
        ctsk.exinf   = i;
        ctsk.task    = (void *)(uintptr_t)smp_worker_entry;
        ctsk.itskpri = pri;
        ctsk.stksz   = (uint32_t)sizeof(s_w_stk[0]);
        ctsk.stk     = (void *)s_w_stk[i];
        int32_t tid = found[i];
        if (fn_cre(tid, &ctsk) == 0 &&
            fn_aff(tid, 1u << other_cores[i]) == 0 &&
            fn_sta(tid, i) == 0) {
            s_w_tid[active++] = tid;
        }
    }
    s_smp_workers = active;
    s_smp_state = (active > 0u) ? 1u : 2u;
}

static void smp_dispatch_job(uint32_t kind) {
    smp_ensure_init();
    s_job.kind     = kind;
    s_job.next_idx = 0u;
    if (s_smp_workers == 0u) {
        smp_run_work_loop(0u);
        return;
    }
    __asm__ volatile("dmb sy" ::: "memory");
    s_job.running = 1u;
    __asm__ volatile("dmb sy" ::: "memory");

    rtos_wup_tsk_fn  fn_wup  = (rtos_wup_tsk_fn)(uintptr_t)FN_WUP_TSK;
    rtos_tslp_tsk_fn fn_tslp = (rtos_tslp_tsk_fn)(uintptr_t)FN_TSLP_TSK;
    for (uint32_t i = 0u; i < s_smp_workers; ++i)
        (void)fn_wup(s_w_tid[i]);

    smp_run_work_loop(0u);

    s_job.running = 0u;
    __asm__ volatile("dmb sy" ::: "memory");
    uint32_t spins = 0u;
    while (s_job.active_mask != 0u) {
        if (++spins < 4096u) {
            __asm__ volatile("yield" ::: "memory");
        } else {
            (void)fn_tslp(1);
            spins = 0u;
        }
    }
    __asm__ volatile("dsb sy" ::: "memory");
}

/* ============================================================================
 * SD Binary Asset Loading & Full In-Camera Spectral Rebuild
 * ============================================================================ */

static int load_core_asset(void) {
    if (!s_api) return 0;
    for (uint8_t d = 0u; d < 2u; ++d) {
        char path[28];
        uint32_t got = 0u;
        build_spk_path(path, d, "CORE.SPK");
        if (s_api->file_read_all(path, &s_core, (uint32_t)sizeof(s_core), &got) == 0 &&
            got == (uint32_t)sizeof(s_core) &&
            s_core.magic == SPK_MAGIC_CORE &&
            s_core.version == SPK_FMT_VERSION) {
            uint32_t crc = calc_crc32(((const uint8_t *)&s_core) + 12u, (uint32_t)sizeof(s_core) - 12u);
            if (crc == s_core.crc32 && s_core.n_films > 0u && s_core.n_prints > 0u) {
                s_loaded_drv = d;
                s_core_ok = 1u;
                return 1;
            }
        }
    }
    s_core_ok = 0u;
    return 0;
}

static int ensure_stock_assets_loaded(void) {
    if (!s_core_ok && !load_core_asset()) return 0;
    if (s_cfg.film_idx < 0 || s_cfg.film_idx >= (int32_t)s_core.n_films) s_cfg.film_idx = 0;
    if (s_cfg.print_idx < 0 || s_cfg.print_idx >= (int32_t)s_core.n_prints) s_cfg.print_idx = 0;

    if (s_loaded_film != s_cfg.film_idx) {
        char path[28];
        uint32_t got = 0u;
        build_spk_path(path, s_loaded_drv, s_core.films[s_cfg.film_idx].fname);
        if (s_api->file_read_all(path, &s_film, (uint32_t)sizeof(s_film), &got) != 0 ||
            got != (uint32_t)sizeof(s_film) || s_film.magic != SPK_MAGIC_FILM)
            return 0;
        uint32_t crc = calc_crc32(((const uint8_t *)&s_film) + 12u, (uint32_t)sizeof(s_film) - 12u);
        if (crc != s_film.crc32) return 0;
        s_loaded_film = s_cfg.film_idx;
    }

    if (s_loaded_prnt != s_cfg.print_idx) {
        char path[28];
        uint32_t got = 0u;
        build_spk_path(path, s_loaded_drv, s_core.prints[s_cfg.print_idx].fname);
        if (s_api->file_read_all(path, &s_print, (uint32_t)sizeof(s_print), &got) != 0 ||
            got != (uint32_t)sizeof(s_print) || s_print.magic != SPK_MAGIC_PRINT)
            return 0;
        uint32_t crc = calc_crc32(((const uint8_t *)&s_print) + 12u, (uint32_t)sizeof(s_print) - 12u);
        if (crc != s_print.crc32) return 0;
        s_loaded_prnt = s_cfg.print_idx;
    }
    return 1;
}

/* Resolve active camera Photo Style (RAM 0x08CC1864) -> engine input_cs (0=V-Log, 1=sRGB/709, 2=HLG) */
static uint8_t resolve_effective_input_cs(void) {
    if (s_cfg.input_cs == 1) return 0u; /* Manual V-Log */
    if (s_cfg.input_cs == 2) return 1u; /* Manual sRGB/709 */
    if (s_cfg.input_cs == 3) return 2u; /* Manual HLG */
    uint8_t ps = *(const volatile uint8_t *)(uintptr_t)ADDR_PHOTO_STYLE;
    if (ps == 0x0Au || ps == 0x0Bu) return 0u; /* V-Log */
    if (ps == 0x0Cu) return 2u;                /* HLG */
    return 1u;                                 /* Standard / Natural / Flat / Like709 / Cinelike */
}

static void cfg_to_bake_params(SpkBakeParams *bp, uint8_t eff_cs) {
    spk_default_params(bp);
    bp->input_cs         = eff_cs;
    bp->scan_film        = (uint8_t)s_cfg.scan_film;
    bp->gc_mode          = (uint8_t)s_cfg.gc_mode;
    bp->ev_x10           = (int16_t)s_cfg.ev_x10;
    bp->film_gamma_x100  = (int16_t)s_cfg.film_gamma;
    bp->dir_pct          = (int16_t)s_cfg.dir_pct;
    bp->y_shift          = (int16_t)s_cfg.y_shift;
    bp->m_shift          = (int16_t)s_cfg.m_shift;
    bp->preflash_pct     = (int16_t)s_cfg.preflash_pct;
    bp->dev_exhaust_pct  = (int16_t)s_cfg.dev_exhaust;
}

/* Re-bake LUTs from already-loaded RAM assets ONLY (zero SD I/O -> safe in CDU hot path!) */
static void rebake_from_ram(uint8_t eff_cs) {
    uint32_t t0 = s5_prof_tick_ms();
    SpkBakeParams bp;
    cfg_to_bake_params(&bp, eff_cs);
    spk_prepare_ctx(&s_ctx, &s_core, &s_film, &s_print, &bp);

    /* 1. Bake 9^3 LiveView 0xBEEF hardware table */
    bake_beef9_all(&bp);

    /* 2. Bake 17^3 or 33^3 Direct-YCbCr table across 3 Cortex-A7 cores! */
    uint32_t grid = s_cfg.grid_mode ? 33u : 17u;
    s_job.bake_grid = grid;
    byte_copy(&s_job.bake_p, &bp, (uint32_t)sizeof(bp));
    smp_dispatch_job(SPK_JOB_BAKE_LUT);

    s_active_grid  = (uint8_t)grid;
    s_baked_cs     = eff_cs;
    s_ready        = 1u;
    s_last_bake_ms = s5_prof_tick_ms() - t0;
}

static int rebuild_spectral_luts(void) {
    if (!ensure_stock_assets_loaded()) {
        s_ready = 0u;
        sync_liveview_isp();
        return 0;
    }
    rebake_from_ram(resolve_effective_input_cs());
    sync_liveview_isp();
    return 1;
}

/* ============================================================================
 * CDU Hardware JPEG Encoder Hook (0x06890D38 / 0x0677A6E6 -> 0x068243C0)
 * ============================================================================ */

static void process_cdu_frame(void *param) {
    maybe_ensure_exif_hook();
    if (!s_cfg.enabled || !s_ready || !param) return;

    const unsigned char *p = (const unsigned char *)param;
    uint32_t y_addr = get32_le(p + 0x04);
    uint32_t c_addr = get32_le(p + 0x08);
    uint32_t w      = get32_le(p + 0x20);
    uint32_t h      = get32_le(p + 0x24);
    uint32_t ys     = get32_le(p + 0x28);
    uint32_t cs     = get32_le(p + 0x2C);
    uint32_t packed = get32_le(p + 0x3C);
    uint32_t fmt_48 = get32_le(p + 0x48);

    if (packed != 0u || w < 16u || h < 16u || w > 8192u || h > 6144u || (w & 1u))
        return;
    if (ys < w || cs < w) return;

    int is_nv16 = (fmt_48 != 0u);
    uint32_t c_h = is_nv16 ? h : (h >> 1);
    int y_cached = 0, c_cached = 0;
    uint32_t y_va = cdu_addr_to_cpu_va(y_addr, ys * h, &y_cached);
    uint32_t c_va = cdu_addr_to_cpu_va(c_addr, cs * c_h, &c_cached);
    if (y_va == 0u || c_va == 0u) return;

    /* Pass-2 rate-control deduplication (NEVER double-bake!) */
    if (y_va == s_prev_y_va && c_va == s_prev_c_va && w == s_prev_w && h == s_prev_h)
        return;
    s_prev_y_va = y_va;
    s_prev_c_va = c_va;
    s_prev_w    = w;
    s_prev_h    = h;

    uint32_t t0 = s5_prof_tick_ms();
    s_job.y_va     = y_va;
    s_job.c_va     = c_va;
    s_job.w        = w;
    s_job.h        = h;
    s_job.ys       = ys;
    s_job.cs       = cs;
    s_job.y_cached = y_cached;
    s_job.c_cached = c_cached;
    s_job.is_nv16  = is_nv16;

    /* Auto-track camera Photo Style changes (zero SD I/O -> rebakes in-RAM in ~25ms!) */
    uint8_t eff_cs = resolve_effective_input_cs();
    if (eff_cs != s_baked_cs) {
        rebake_from_ram(eff_cs);
    }

    /* Only run full spatial effects (halation/grain/USM) on real photos (w >= 640);
     * tiny 160x120 EXIF thumbs get pure LUT only! */
    int is_main_photo = (w >= 640u);
    s_job.do_hal = (is_main_photo && s_cfg.hal_pct > 0) ? 1 : 0;
    if (s_job.do_hal) {
        /* Specular-only thresholds so normal white walls NEVER glow:
         *   V-Log: 188 (~0.74 = +4.2 EV), HLG: 215, sRGB/709: 230 */
        s_job.hal_thresh = (eff_cs == 0u) ? 188 : ((eff_cs == 2u) ? 215 : 230);
        /* Stock-calibrated RGB halation strength (red-dominant from Fxx.SPF!) */
        float scale = (float)s_cfg.hal_pct * 0.01f * 1.6f;
        for (uint32_t c = 0u; c < 3u; ++c) {
            float v = s_film.hal_rgb[c] * scale * 256.0f;
            if (c == 0u && v < (float)s_cfg.hal_pct * 0.9f) v = (float)s_cfg.hal_pct * 0.9f;
            if (v > 384.0f) v = 384.0f;
            s_job.hal_w_q8[c] = (uint16_t)(v + 0.5f);
        }
        /* Pass 1: Parallel 3-core highlight pyramid extraction + fast 3-pass box blur */
        if (y_cached) s_api->dcache_clean_inv(y_va, ys * h);
        smp_dispatch_job(SPK_JOB_HAL_EXTRACT);
        uint32_t sig_sc = (s_film.flags & SPK_FLAG_CINE) ? 1u : 2u;
        spk_hal_blur_pyramid(s_hal_buf, sig_sc);
    }

    s_job.grain_amp = (is_main_photo && s_cfg.grain_pct > 0) ? ((s_cfg.grain_pct * 28) / 100) : 0;
    s_job.grain_3x3 = s_cfg.grain_cloud ? 1 : 0;
    s_job.usm_q8    = (is_main_photo && s_cfg.usm_pct > 0) ? ((s_cfg.usm_pct * 220) / 100) : 0;
    s_job.seed_base = 0x53504B52u ^ (s_cdu_hits * 1664525u) ^ y_addr;

    /* Pass 2: 3-Core SMP 16-row fused Halation + NEON 17^3/33^3 LUT + Grain + USM */
    smp_dispatch_job((s_active_grid == 33u) ? SPK_JOB_RENDER_33 : SPK_JOB_RENDER_17);

    __asm__ volatile("dsb sy" ::: "memory");
    s_cdu_hits++;
    s_last_cdu_ms = s5_prof_tick_ms() - t0;
}

static uint32_t hook_cdu_enc_a(void *param) {
    process_cdu_frame(param);
    return s_orig_cdu_a ? s_orig_cdu_a(param) : 0u;
}

static uint32_t hook_cdu_enc_b(void *param) {
    process_cdu_frame(param);
    return s_orig_cdu_b ? s_orig_cdu_b(param) : 0u;
}

/* ============================================================================
 * Native EXIF ImageDescription (0x010E) Writer Hook (07_postboot3 @ 0x078B061E)
 * ============================================================================ */

static void put16_tiff(uint8_t *dst, uint16_t v, uint32_t big_endian) {
    if (big_endian == 1u) {
        dst[0] = (uint8_t)(v >> 8);
        dst[1] = (uint8_t)(v & 0xFFu);
    } else {
        dst[0] = (uint8_t)(v & 0xFFu);
        dst[1] = (uint8_t)(v >> 8);
    }
}

static void put32_tiff(uint8_t *dst, uint32_t v, uint32_t big_endian) {
    if (big_endian == 1u) {
        dst[0] = (uint8_t)(v >> 24);
        dst[1] = (uint8_t)((v >> 16) & 0xFFu);
        dst[2] = (uint8_t)((v >> 8) & 0xFFu);
        dst[3] = (uint8_t)(v & 0xFFu);
    } else {
        dst[0] = (uint8_t)(v & 0xFFu);
        dst[1] = (uint8_t)((v >> 8) & 0xFFu);
        dst[2] = (uint8_t)((v >> 16) & 0xFFu);
        dst[3] = (uint8_t)(v >> 24);
    }
}

static uint32_t format_exif_desc(char *buf, uint32_t cap) {
    uint32_t p = 0u;
    buf[0] = '\0';

    str_append(buf, &p, cap, "SpektraFilm | ");
    if (s_film.name[0])
        str_append_n(buf, &p, cap, s_film.name, 24u);
    else
        str_append(buf, &p, cap, "Film");

    if (s_cfg.scan_film) {
        str_append(buf, &p, cap, " (Scan)");
    } else {
        str_append(buf, &p, cap, " -> ");
        if (s_print.name[0])
            str_append_n(buf, &p, cap, s_print.name, 24u);
        else
            str_append(buf, &p, cap, "Print");
    }

    uint8_t cs = (s_baked_cs <= 2u) ? s_baked_cs : resolve_effective_input_cs();
    str_append(buf, &p, cap, " | CS:");
    str_append(buf, &p, cap, (cs == 0u) ? "V-Log" : ((cs == 2u) ? "HLG" : "sRGB/709"));

    str_append(buf, &p, cap, " | EV");
    int32_t ev = s_cfg.ev_x10;
    if (ev >= 0) {
        str_append(buf, &p, cap, "+");
    } else {
        str_append(buf, &p, cap, "-");
        ev = -ev;
    }
    str_append_u32(buf, &p, cap, (uint32_t)(ev / 10));
    str_append(buf, &p, cap, ".");
    str_append_u32(buf, &p, cap, (uint32_t)(ev % 10));

    str_append(buf, &p, cap, " G");
    int32_t gm = s_cfg.film_gamma;
    if (gm < 0) gm = 0;
    str_append_u32(buf, &p, cap, (uint32_t)(gm / 100));
    str_append(buf, &p, cap, ".");
    uint32_t gf = (uint32_t)(gm % 100);
    if (gf < 10u) str_append(buf, &p, cap, "0");
    str_append_u32(buf, &p, cap, gf);

    if (!s_cfg.scan_film) {
        str_append(buf, &p, cap, " Y");
        if (s_cfg.y_shift >= 0) str_append(buf, &p, cap, "+");
        str_append_i32(buf, &p, cap, s_cfg.y_shift);
        str_append(buf, &p, cap, " M");
        if (s_cfg.m_shift >= 0) str_append(buf, &p, cap, "+");
        str_append_i32(buf, &p, cap, s_cfg.m_shift);
    }
    if (s_cfg.preflash_pct != 0) {
        str_append(buf, &p, cap, " PF");
        str_append_i32(buf, &p, cap, s_cfg.preflash_pct);
    }
    if (s_cfg.dev_exhaust != 0) {
        str_append(buf, &p, cap, " DE");
        str_append_i32(buf, &p, cap, s_cfg.dev_exhaust);
    }
    if (s_cfg.dir_pct != 100) {
        str_append(buf, &p, cap, " DIR");
        str_append_i32(buf, &p, cap, s_cfg.dir_pct);
    }

    str_append(buf, &p, cap, " | Hal");
    str_append_i32(buf, &p, cap, s_cfg.hal_pct);
    str_append(buf, &p, cap, " Gr");
    str_append_i32(buf, &p, cap, s_cfg.grain_pct);
    str_append(buf, &p, cap, " USM");
    str_append_i32(buf, &p, cap, s_cfg.usm_pct);
    return p;
}

static int spktr_write_img_desc(S5TiffCtx *tiff, uint32_t entry_off,
                                S5IfdDesc *ifd_desc, S5ExifTagDesc *tag_desc,
                                uint32_t field_off) {
    (void)field_off;
    if (!tiff || !tiff->tiff_base || !ifd_desc || !tag_desc || !s_cfg.enabled || !s_ready)
        return 1; /* Skip entry -> 100% stock IFD0 */

    uint32_t len = format_exif_desc(s_exif_desc, (uint32_t)sizeof(s_exif_desc));
    if (len == 0u) return 1;

    uint32_t count = len + 1u; /* TIFF ASCII count includes NUL terminator */
    tag_desc->count = count;

    uint8_t *entry = tiff->tiff_base + entry_off;
    put16_tiff(entry + 0u, EXIF_TAG_IMAGE_DESC, tiff->endian);
    put16_tiff(entry + 2u, 2u, tiff->endian); /* TIFF ASCII */
    put32_tiff(entry + 4u, count, tiff->endian);

    if (count <= 4u) {
        for (uint32_t i = 0u; i < 4u; ++i)
            entry[8u + i] = (i < count) ? (uint8_t)s_exif_desc[i] : 0u;
    } else {
        uint32_t data_off = ifd_desc->data_off;
        put32_tiff(entry + 8u, data_off, tiff->endian);
        uint8_t *dst = tiff->tiff_base + data_off;
        for (uint32_t i = 0u; i < count; ++i)
            dst[i] = (uint8_t)s_exif_desc[i];
        if (count & 1u) {
            dst[count] = 0u;
            data_off += count + 1u;
        } else {
            data_off += count;
        }
        ifd_desc->data_off = data_off;
    }

    s_exif_hits++;
    return 0; /* Written! */
}

static void hook_exif_ifd_write(S5IfdWriterState *state, uint32_t *out_end_off) {
    if (!s_orig_ifd_wr) return;

    if (state && state->ifd_desc &&
        state->ifd_desc->table == (S5ExifTagDesc *)(uintptr_t)VA_EXIF_JPEG_IFD0_TBL &&
        state->ifd_desc->count == EXIF_JPEG_IFD0_CNT &&
        s_cfg.enabled && s_ready) {
        s_ifd0_tbl[0].tag       = EXIF_TAG_IMAGE_DESC;
        s_ifd0_tbl[0].type      = 2u;
        s_ifd0_tbl[0].count     = 0u;
        s_ifd0_tbl[0].field_off = 0u;
        s_ifd0_tbl[0].writer    = spktr_write_img_desc;
        byte_copy(&s_ifd0_tbl[1], (const void *)(uintptr_t)VA_EXIF_JPEG_IFD0_TBL,
                  EXIF_JPEG_IFD0_CNT * (uint32_t)sizeof(S5ExifTagDesc));

        state->ifd_desc->table = s_ifd0_tbl;
        state->ifd_desc->count = EXIF_JPEG_IFD0_CNT + 1u;
        s_orig_ifd_wr(state, out_end_off);
        /* Restore stock table ptr; keep actual written count for 0x07804526 next_ifd patch! */
        state->ifd_desc->table = (S5ExifTagDesc *)(uintptr_t)VA_EXIF_JPEG_IFD0_TBL;
        return;
    }

    s_orig_ifd_wr(state, out_end_off);
}

static void ensure_exif_hook(void) {
    if (!s_api) return;
    if (__sync_lock_test_and_set(&s_exif_lock, 1u) != 0u) return;

    const volatile uint32_t *p = (const volatile uint32_t *)(uintptr_t)VA_EXIF_IFD_WRITE;
    if (p[0] == EXIF_IFD_WRITE_SIG0 && p[1] == EXIF_IFD_WRITE_SIG1) {
        /* If 07_postboot3 reloaded on mode switch, retire stale hook slot first */
        if (s_exif_hook_id >= 0) {
            (void)s_api->hook_remove(s_exif_hook_id);
            s_exif_hook_id = -1;
        }
        S5HookId id = -1;
        if (s_api->hook_inline(VA_EXIF_IFD_WRITE, (void *)(uintptr_t)hook_exif_ifd_write,
                               &id, (void **)&s_orig_ifd_wr) == S5_HOOK_OK) {
            s_exif_hook_id = id;
        }
    }

    __sync_lock_release(&s_exif_lock);
}

static void maybe_ensure_exif_hook(void) {
    if (*(const volatile uint32_t *)(uintptr_t)VA_EXIF_IFD_WRITE == EXIF_IFD_WRITE_SIG0)
        ensure_exif_hook();
}

/* ============================================================================
 * KV Persistence & LumixTools Declarative UI (3 Clean L2 Tabs, <= 7 rows/tab)
 * ============================================================================ */

static void cfg_set_defaults(void) {
    s_cfg.magic       = SPK_CFG_MAGIC;
    s_cfg.enabled     = 1;
    s_cfg.film_idx    = 0;   /* Portra 400 */
    s_cfg.print_idx   = 0;   /* Portra Endura */
    s_cfg.scan_film   = 0;   /* Neg -> Print */
    s_cfg.input_cs    = 0;   /* Auto-detect from camera Photo Style (0x08CC1864)! */
    s_cfg.lv_sync     = 1;   /* Live View 9^3 ON */
    s_cfg.grid_mode   = 0;   /* 17^3 fast default (switchable to 33^3!) */
    s_cfg.gc_mode     = 0;   /* Oklch */
    s_cfg.ev_x10      = 0;
    s_cfg.film_gamma  = 100;
    s_cfg.y_shift     = 0;
    s_cfg.m_shift     = 0;
    s_cfg.preflash_pct = 0;
    s_cfg.dev_exhaust = 0;
    s_cfg.dir_pct     = 100;
    s_cfg.hal_pct     = 20;
    s_cfg.grain_pct   = 25;
    s_cfg.grain_cloud = 1;   /* 3x3 dye cloud */
    s_cfg.usm_pct     = 20;
}

static void save_cfg(void) {
    if (!s_api || !s_kv) return;
    s_cfg.magic = SPK_CFG_MAGIC;
    (void)s_api->kv_set_blob(s_kv, "cfg", &s_cfg, (uint32_t)sizeof(s_cfg));
    s_api->ui_mark_cfg_dirty();
}

static void load_cfg(void) {
    cfg_set_defaults();
    if (!s_api || !s_kv) return;
    SpkUserCfg tmp;
    uint32_t got = 0u;
    if (s_api->kv_get_blob(s_kv, "cfg", &tmp, (uint32_t)sizeof(tmp), &got) == 0 &&
        got == (uint32_t)sizeof(tmp) && tmp.magic == SPK_CFG_MAGIC) {
        byte_copy(&s_cfg, &tmp, (uint32_t)sizeof(s_cfg));
    }
}

/* Reusable enum labels (compact ASCII + existing CJK to respect 1 MB S5_DK.BIN font cap!) */
static const char *const LBL_SCAN[2]  = { "Print", "Slide/Scan" };
static const char *const LBL_CS[4]    = { "Auto", "V-Log", "sRGB/709", "HLG" };
static const char *const LBL_GRID[2]  = { "17^3 Fast", "33^3 High" };
static const char *const LBL_GC[3]    = { "Oklch", "ACES-RGC", "Off" };
static const char *const LBL_CLOUD[2] = { "Fine 1x", "Cloud 3x3" };

static const char *const LBL_FILMS[20] = {
    "Portra 400", "Portra 160", "Portra 800", "Portra800+1", "Portra800+2",
    "Ektar 100", "Gold 200", "UltraMax400", "V3 50D", "V3 250D",
    "Verita 200D", "V3 200T", "V3 500T", "Fuji 400H", "Fuji C200",
    "Fuji XTRA", "Velvia 100", "Provia 100F", "Ektachr 100", "Kodachr 64",
};

static const char *const LBL_PRINTS[8] = {
    "Portra Endr", "Supra Endr", "Ultra Endr", "Endr Prem",
    "Ektacolor", "Fuji Crystl", "Kodak 2383", "Kodak 2393",
};

/* Generic UI callbacks (ctx points directly to &s_cfg.<field>!) */
static int32_t cb_get_i32(void *ctx) {
    return ctx ? *(const int32_t *)ctx : 0;
}

static void cb_set_toggle(void *ctx, int32_t val) {
    if (ctx) *(int32_t *)ctx = val;
    save_cfg();
    sync_liveview_isp();
}

static void cb_set_film(void *ctx, int32_t val) {
    if (ctx) *(int32_t *)ctx = val;
    if (s_core_ok && val >= 0 && val < (int32_t)s_core.n_films) {
        s_cfg.print_idx = (int32_t)s_core.films[val].def_print;
        s_cfg.scan_film = (s_core.films[val].flags & SPK_FLAG_POSITIVE) ? 1 : 0;
    }
    save_cfg();
    (void)rebuild_spectral_luts();
    s_api->ui_invalidate();
}

static void cb_set_spectral(void *ctx, int32_t val) {
    if (ctx) *(int32_t *)ctx = val;
    save_cfg();
    (void)rebuild_spectral_luts();
    s_api->ui_invalidate();
}

static void cb_set_spatial(void *ctx, int32_t val) {
    if (ctx) *(int32_t *)ctx = val;
    save_cfg();
}

static void cb_action_rebake(void *ctx) {
    (void)ctx;
    if (rebuild_spectral_luts()) {
        char msg[48]; uint32_t p = 0u;
        msg[0] = '\0';
        str_append(msg, &p, sizeof(msg), "Baked ");
        str_append_u32(msg, &p, sizeof(msg), s_active_grid);
        str_append(msg, &p, sizeof(msg), "^3 in ");
        str_append_u32(msg, &p, sizeof(msg), s_last_bake_ms);
        str_append(msg, &p, sizeof(msg), "ms");
        s_api->ui_toast(msg, 1800u);
    } else {
        s_api->ui_toast("Missing A:\\SPK\\CORE.SPK", 2200u);
    }
    s_api->ui_invalidate();
}

static void fmt_ev(void *ctx, char *buf, uint32_t cap) {
    int32_t val = cb_get_i32(ctx);
    uint32_t p = 0u; buf[0] = '\0';
    if (val > 0) str_append(buf, &p, cap, "+");
    else if (val < 0) { str_append(buf, &p, cap, "-"); val = -val; }
    str_append_u32(buf, &p, cap, (uint32_t)(val / 10));
    str_append(buf, &p, cap, ".");
    str_append_u32(buf, &p, cap, (uint32_t)(val % 10));
    str_append(buf, &p, cap, " EV");
}

static void fmt_gamma(void *ctx, char *buf, uint32_t cap) {
    int32_t val = cb_get_i32(ctx);
    uint32_t p = 0u; buf[0] = '\0';
    str_append_u32(buf, &p, cap, (uint32_t)(val / 100));
    str_append(buf, &p, cap, ".");
    uint32_t f = (uint32_t)(val % 100);
    if (f < 10u) str_append(buf, &p, cap, "0");
    str_append_u32(buf, &p, cap, f);
}

static void fmt_pct(void *ctx, char *buf, uint32_t cap) {
    int32_t val = cb_get_i32(ctx);
    uint32_t p = 0u; buf[0] = '\0';
    str_append_i32(buf, &p, cap, val);
    str_append(buf, &p, cap, "%");
}

static void fmt_cc(void *ctx, char *buf, uint32_t cap) {
    int32_t val = cb_get_i32(ctx);
    uint32_t p = 0u; buf[0] = '\0';
    if (val > 0) str_append(buf, &p, cap, "+");
    str_append_i32(buf, &p, cap, val);
    str_append(buf, &p, cap, " CC");
}

static void fmt_status(void *ctx, char *buf, uint32_t cap) {
    (void)ctx;
    uint32_t p = 0u; buf[0] = '\0';
    if (!s_core_ok) {
        str_append(buf, &p, cap, "NO A:\\SPK\\CORE.SPK");
        return;
    }
    if (!s_ready) {
        str_append(buf, &p, cap, "ERR LOAD STOCK");
        return;
    }
    str_append_u32(buf, &p, cap, s_active_grid);
    str_append(buf, &p, cap, "^3 ");
    str_append(buf, &p, cap, (s_baked_cs == 0u) ? "VLG " : ((s_baked_cs == 2u) ? "HLG " : "709 "));
    str_append_u32(buf, &p, cap, s_last_bake_ms);
    str_append(buf, &p, cap, "ms H=");
    str_append_u32(buf, &p, cap, s_cdu_hits);
    str_append(buf, &p, cap, " E=");
    str_append_u32(buf, &p, cap, s_exif_hits);
}

static void ui_init_item(S5UiItemSpec *it, uint16_t id, uint8_t kind, const char *label, void *ctx) {
    for (uint32_t i = 0u; i < sizeof(*it); ++i) ((uint8_t *)it)[i] = 0u;
    it->plugin_fourcc = FOURCC_SPKR;
    it->item_id       = id;
    it->kind          = kind;
    it->flags         = S5_UI_FLAG_HIGHLIGHT_ON;
    it->label         = label;
    it->ctx           = ctx;
    it->get_val       = cb_get_i32;
}

static void register_ui(void) {
    S5UiHandle l1 = s_api->ui_add_l1_tab("SpektraFilm", FOURCC_SPKR);
    if (l1 == S5_UI_INVALID_HANDLE) return;

    /* L2 Tab 1: Stock & Pipeline (7 items) */
    S5UiHandle p1 = s_api->ui_add_l2_tab(l1, "Film Stock");
    if (p1 != S5_UI_INVALID_HANDLE) {
        S5UiItemSpec it;

        ui_init_item(&it, 1u, S5_UI_TOGGLE, "SpektraFilm", &s_cfg.enabled);
        it.set_val = cb_set_toggle;
        s_api->ui_register_item(p1, &it);

        ui_init_item(&it, 2u, S5_UI_ENUM, "Film", &s_cfg.film_idx);
        it.enum_labels = LBL_FILMS; it.enum_count = 20u; it.set_val = cb_set_film;
        s_api->ui_register_item(p1, &it);

        ui_init_item(&it, 3u, S5_UI_ENUM, "Print", &s_cfg.print_idx);
        it.enum_labels = LBL_PRINTS; it.enum_count = 8u; it.set_val = cb_set_spectral;
        s_api->ui_register_item(p1, &it);

        ui_init_item(&it, 4u, S5_UI_ENUM, "Process", &s_cfg.scan_film);
        it.enum_labels = LBL_SCAN; it.enum_count = 2u; it.set_val = cb_set_spectral;
        s_api->ui_register_item(p1, &it);

        ui_init_item(&it, 5u, S5_UI_ENUM, "Input CS", &s_cfg.input_cs);
        it.enum_labels = LBL_CS; it.enum_count = 4u; it.set_val = cb_set_spectral;
        s_api->ui_register_item(p1, &it);

        ui_init_item(&it, 6u, S5_UI_TOGGLE, "LiveView LUT", &s_cfg.lv_sync);
        it.set_val = cb_set_toggle;
        s_api->ui_register_item(p1, &it);

        ui_init_item(&it, 7u, S5_UI_ACTION, "Rebake Now", 0);
        it.get_val = 0; it.on_action = cb_action_rebake;
        s_api->ui_register_item(p1, &it);
    }

    /* L2 Tab 2: Darkroom & Enlarger (7 items) */
    S5UiHandle p2 = s_api->ui_add_l2_tab(l1, "Darkroom");
    if (p2 != S5_UI_INVALID_HANDLE) {
        S5UiItemSpec it;

        ui_init_item(&it, 11u, S5_UI_INT, "Exposure EV", &s_cfg.ev_x10);
        it.int_min = -20; it.int_max = 20; it.int_step = 2; it.int_fast_step = 5;
        it.set_val = cb_set_spectral; it.format_val = fmt_ev;
        s_api->ui_register_item(p2, &it);

        ui_init_item(&it, 12u, S5_UI_INT, "Film Gamma", &s_cfg.film_gamma);
        it.int_min = 70; it.int_max = 150; it.int_step = 5; it.int_fast_step = 10;
        it.set_val = cb_set_spectral; it.format_val = fmt_gamma;
        s_api->ui_register_item(p2, &it);

        ui_init_item(&it, 13u, S5_UI_INT, "Yellow CC", &s_cfg.y_shift);
        it.int_min = -40; it.int_max = 40; it.int_step = 5; it.int_fast_step = 10;
        it.set_val = cb_set_spectral; it.format_val = fmt_cc;
        s_api->ui_register_item(p2, &it);

        ui_init_item(&it, 14u, S5_UI_INT, "Magenta CC", &s_cfg.m_shift);
        it.int_min = -40; it.int_max = 40; it.int_step = 5; it.int_fast_step = 10;
        it.set_val = cb_set_spectral; it.format_val = fmt_cc;
        s_api->ui_register_item(p2, &it);

        ui_init_item(&it, 15u, S5_UI_INT, "Preflash", &s_cfg.preflash_pct);
        it.int_min = 0; it.int_max = 100; it.int_step = 10; it.int_fast_step = 20;
        it.set_val = cb_set_spectral; it.format_val = fmt_pct;
        s_api->ui_register_item(p2, &it);

        ui_init_item(&it, 16u, S5_UI_INT, "Dev Exhaust", &s_cfg.dev_exhaust);
        it.int_min = 0; it.int_max = 100; it.int_step = 10; it.int_fast_step = 20;
        it.set_val = cb_set_spectral; it.format_val = fmt_pct;
        s_api->ui_register_item(p2, &it);

        ui_init_item(&it, 17u, S5_UI_INT, "DIR Couplers", &s_cfg.dir_pct);
        it.int_min = 0; it.int_max = 150; it.int_step = 10; it.int_fast_step = 20;
        it.set_val = cb_set_spectral; it.format_val = fmt_pct;
        s_api->ui_register_item(p2, &it);
    }

    /* L2 Tab 3: Spatial FX, Grid & Status (7 items) */
    S5UiHandle p3 = s_api->ui_add_l2_tab(l1, "FX & Grid");
    if (p3 != S5_UI_INVALID_HANDLE) {
        S5UiItemSpec it;

        ui_init_item(&it, 21u, S5_UI_INT, "Halation", &s_cfg.hal_pct);
        it.int_min = 0; it.int_max = 100; it.int_step = 10; it.int_fast_step = 20;
        it.set_val = cb_set_spatial; it.format_val = fmt_pct;
        s_api->ui_register_item(p3, &it);

        ui_init_item(&it, 22u, S5_UI_INT, "Film Grain", &s_cfg.grain_pct);
        it.int_min = 0; it.int_max = 100; it.int_step = 10; it.int_fast_step = 20;
        it.set_val = cb_set_spatial; it.format_val = fmt_pct;
        s_api->ui_register_item(p3, &it);

        ui_init_item(&it, 23u, S5_UI_ENUM, "Grain Type", &s_cfg.grain_cloud);
        it.enum_labels = LBL_CLOUD; it.enum_count = 2u; it.set_val = cb_set_spatial;
        s_api->ui_register_item(p3, &it);

        ui_init_item(&it, 24u, S5_UI_INT, "Scanner USM", &s_cfg.usm_pct);
        it.int_min = 0; it.int_max = 100; it.int_step = 20; it.int_fast_step = 20;
        it.set_val = cb_set_spatial; it.format_val = fmt_pct;
        s_api->ui_register_item(p3, &it);

        ui_init_item(&it, 25u, S5_UI_ENUM, "LUT Grid", &s_cfg.grid_mode);
        it.enum_labels = LBL_GRID; it.enum_count = 2u; it.set_val = cb_set_spectral;
        s_api->ui_register_item(p3, &it);

        ui_init_item(&it, 26u, S5_UI_ENUM, "Gamut Comp", &s_cfg.gc_mode);
        it.enum_labels = LBL_GC; it.enum_count = 3u; it.set_val = cb_set_spectral;
        s_api->ui_register_item(p3, &it);

        ui_init_item(&it, 27u, S5_UI_INFO, "Status", 0);
        it.get_val = 0; it.format_val = fmt_status;
        s_api->ui_register_item(p3, &it);
    }
}

/* ============================================================================
 * Plugin Entry Point (s5_plugin_init)
 * ============================================================================ */

__attribute__((section(".text.s5_plugin_init")))
int s5_plugin_init(const S5CoreApi *api) {
    if (!api || api->abi_major != S5_PLUGIN_ABI_MAJOR)
        return -1;

    s_api = api;
    s_kv  = api->kv_open_self();
    load_cfg();

    S5HookId id_a = 0, id_b = 0, id_lv = 0;
    if (api->hook_bl(VA_CDU_ENC_CALL_A, (void *)(uintptr_t)hook_cdu_enc_a, &id_a, (void **)&s_orig_cdu_a) != S5_HOOK_OK)
        return -2;
    if (api->hook_bl(VA_CDU_ENC_CALL_B, (void *)(uintptr_t)hook_cdu_enc_b, &id_b, (void **)&s_orig_cdu_b) != S5_HOOK_OK)
        return -3;
    if (api->hook_bl(VA_LV_STYLE_GATE_CALL, (void *)(uintptr_t)hook_lv_style_gate, &id_lv, (void **)&s_orig_lv_gate) != S5_HOOK_OK)
        return -4;

    /* Best-effort EXIF ImageDescription hook on 07_postboot3 (auto-heals if loaded late/reloaded) */
    maybe_ensure_exif_hook();

    (void)rebuild_spectral_luts();
    register_ui();

    api->log_str("[spktr] SpektraFilm engine init ok\n");
    api->trace_push('S');
    return 0;
}
