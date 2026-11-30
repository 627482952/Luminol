/* S5_ALLOW_NEON */
/* Quasi-DGO Plugin (Manual Dual Native ISO + In-Camera 16-Bit Linear DNG Fusion): dgo.s5p (strict FAT32 8.3)
 *
 * Migrated from fixed-firmware-v2 (dual_iso.c + dng_fusion.c + cdu_neon.c DGO kernels) onto Luminol:
 *
 *   1. Manual Dual Native ISO (AUTO / FORCE LOW / FORCE HIGH):
 *        - Pure volatile RAM RMW on 0x063029D0[7:4] (Rec) & 0x063029D1[7:4] (LiveView/AE),
 *          preserving low nibbles [3:0] and restoring exact originals on AUTO / unload / dram_sleep.
 *        - Live IMX410 conversion-gain telemetry (0x08B442BA circuit, 0x08B446FC/F8 ISO).
 *   2. In-Camera 2/3-Frame .RW2 -> 16-Bit Linear DNG 1.4 Fusion:
 *        - Opt-in integer-only ARMv7 NEON (-mfpu=neon-vfpv4 -mfloat-abi=softfp, ZERO FP instructions!):
 *          dng_scale_anchor_row_neon() & 2x2 quad-coupled dng_fuse_pair_neon() (zero chroma fringe).
 *        - Allocates 1.26 MiB strip working DRAM dynamically via Luminol's 16 MiB managed DRAM heap
 *          (api->heap_alloc(WORK_SIZE, 64u) / api->heap_free), keeping static .bss < 8 KiB!
 *        - Collision-free dynamic free-TID scan (stays clear of lut17.s5p's top-down SMP pool),
 *          clean-exit transient RTOS worker returning to uiSYST dormancy, boundedly drained on deinit.
 *        - Strict FAT32 8.3 output: <drv>:\DNG\DGO00001.DNG .. DGO09999.DNG.
 *   3. Compact Live View Corner Badge & Live Synthesis Progress HUD:
 *        - Displays [LOW*]/[HIGH*]/[LCG]/[HCG] and [DNG NN%] progress bar in clean Live View.
 */
#include <stddef.h>
#include <stdint.h>
#include <arm_neon.h>
#include "s5_plugin_abi.h"
#include "common/s5_common.h"

#define FOURCC_DGO1            0x314F4744u /* "DGO1" */

/* ========================= Manual Dual Native ISO Constants ========================= */
#define DISO_ADDR_REC_MODE_U8  0x063029D0u
#define DISO_ADDR_MON_MODE_U8  0x063029D1u
#define DISO_ADDR_ACT_CIRC_U8  0x08B442BAu
#define DISO_ADDR_HYST_CIRC_U8 0x08A9486Au
#define DISO_ADDR_MON_ISO_U32  0x08B446F8u
#define DISO_ADDR_REC_ISO_U32  0x08B446FCu

#define DISO_MODE_AUTO         0
#define DISO_MODE_LOW          1
#define DISO_MODE_HIGH         2
#define DISO_MODE_COUNT        3u

/* ========================= Live View / OSD / RTOS / FS Constants ========================= */
#define VA_VA_MODE_U8          0x08AA0CA7u
#define VA_OSD_STATE_BASE      0x0B392E90u
#define VA_OSD_SCREEN_ID       0x0B392E98u
#define VA_RTOS_TICK_MS        0x08AB6394u
#define VA_RTOS_MAX_TID        0x08AA7FD4u
#define VA_RTOS_TCB_TBL        0x08E15798u

#define FN_FS_PARSE_PATH       0x06426DA7u
#define FN_FS_OPEN             0x067DC0D5u
#define FN_FS_SEEK             0x067ADAC9u
#define FN_FS_READ             0x06432F01u
#define FN_FS_WRITE            0x067302D5u
#define FN_FS_CLOSE            0x067DA161u
#define DNG_FN_FS_FIND_FIRST   0x065D3C73u
#define DNG_FN_FS_FIND_CLOSE   0x065D3D63u
#define DNG_FN_FS_MKDIR        0x065D3B3Fu
#define DNG_FN_FS_UNLINK       0x065D3985u
#define DNG_FN_WP_CHECK        0x064272F1u
#define FN_CRE_TSK             0x063BF4ADu
#define FN_STA_TSK             0x0647ED1Du
#define FN_TSLP_TSK            0x066F2485u

#define FS_MODE_READ           0x0001u /* ONLY valid read mode on real S5 FAT32/exFAT! */
#define FS_MODE_CREAT_EXCL     0x0400u
#define FS_WARN_EOF            0xA006u
#define FS_ERR_NOT_FOUND       0xA405u
#define FS_ERR_EXIST           0xA406u
#define FS_ERR_EOF             0xA407u
#define DNG_FS_ERR_NO_MORE     0xA508u

/* ========================= Quasi-DGO Fusion Constants ========================= */
#define DNG_MAX_FRAMES         3u
#define DNG_STRIP_ROWS         32u
#define DNG_MAX_RAW_W          6144u
#define DNG_MAX_ROW_BYTES      9216u
#define DNG_HEADER_BYTES       4096u
#define DNG_CALIB_ROWS         32u
#define DNG_RW2_HDR_SCAN_BYTES 8192u
#define DNG_WORKER_PRI         221u

#define DNG_ST_IDLE            0u
#define DNG_ST_RUNNING         1u
#define DNG_ST_OK              2u
#define DNG_ST_ERR             3u

#define DNG_ERR_NONE           0u
#define DNG_ERR_BUSY           1u
#define DNG_ERR_SCAN           2u
#define DNG_ERR_OPEN_IN        3u
#define DNG_ERR_PARSE          4u
#define DNG_ERR_DRAM           5u
#define DNG_ERR_MKDIR          6u
#define DNG_ERR_OPEN_OUT       7u
#define DNG_ERR_READ           8u
#define DNG_ERR_WRITE          9u
#define DNG_ERR_CLOSE         10u
#define DNG_ERR_ABORT         11u
#define DNG_ERR_TASK          12u

#define DNG_GHOST_OFF          0
#define DNG_GHOST_STD          1
#define DNG_GHOST_STRONG       2
#define DNG_GHOST_COUNT        3u

#define RGBA_PILL_BG           0x060A0E88u
#define RGBA_PILL_BD           0xA6B8CC66u
#define RGBA_GREEN             0x3CE07AFFu
#define RGBA_AMBER             0xF0AD14FFu
#define RGBA_CYAN              0x33E6F2FFu

typedef struct {
    uint32_t sensor_w;
    uint32_t sensor_h;
    uint32_t crop_top;
    uint32_t crop_left;
    uint32_t crop_bot;
    uint32_t crop_right;
    uint32_t active_w;
    uint32_t active_h;
    uint32_t cfa_pattern;
    uint32_t bps;
    uint32_t raw_off;
    uint32_t strip_bytes;
    uint32_t row_bytes;
    uint32_t white_level;
    uint32_t iso;
    uint32_t bl[3];
    uint32_t wb[3];
    uint32_t orient;
    uint32_t exp_num;
    uint32_t exp_den;
    uint32_t fnum_num;
    uint32_t fnum_den;
    char     datetime[20];
    char     lens_model[44];
    char     src_name[16];
} DngRw2Info;

typedef struct {
    uint32_t n_frames;
    uint32_t ghost_mode;
    uint32_t active_w;
    uint32_t active_h;
    uint32_t ev_span_x10;
    uint32_t ratio_q12[DNG_MAX_FRAMES];
    uint32_t ghost_pixels;
    uint32_t total_pixels;
    uint32_t err_stage;
    uint32_t err_rc;
} DngFuseResult;

typedef struct {
    DngRw2Info info[DNG_MAX_FRAMES];
    uint32_t   in_fd[DNG_MAX_FRAMES];
    int        in_open[DNG_MAX_FRAMES];
    uint32_t   out_fd;
    int        out_open;
    uint32_t   order[DNG_MAX_FRAMES];
    uint32_t   ratio_q12[DNG_MAX_FRAMES];
} DngFuseScratch;

typedef struct {
    const char *path;
    uint16_t    flags;
    uint16_t    max_cnt;
    uint32_t    skip;
    void       *filter_cb;
    uint32_t    user_arg;
} S5FsFindQuery;

typedef struct {
    char     name83[13];
    char     full_path[64];
    uint8_t  _pad[3];
    uint64_t file_size;
    uint32_t attr;
    uint16_t c_time[6];
    uint16_t m_time[6];
    uint16_t a_time[6];
} S5FsDirEntry;

_Static_assert(sizeof(S5FsFindQuery) == 20u,  "S5FsFindQuery must be 20 bytes");
_Static_assert(sizeof(S5FsDirEntry)  == 128u, "S5FsDirEntry must be 128 bytes");
_Static_assert(__builtin_offsetof(S5FsDirEntry, attr) == 0x58u, "S5FsDirEntry.attr offset");

typedef struct {
    uint32_t tskatr;
    uint32_t exinf;
    void    *task;
    uint32_t itskpri;
    uint32_t stksz;
    void    *stk;
} DngCtsk;

typedef struct {
    uint32_t best_folder_num;
    char     best_folder[16];
    uint32_t top_key[DNG_MAX_FRAMES];
    char     top_name[DNG_MAX_FRAMES][16];
    uint32_t top_cnt;
} DngScanState;

typedef uint32_t (*fs_parse_fn)(const char *path, uint32_t *out_drv, const char **out_rel, uint16_t *out_flag);
typedef uint32_t (*fs_open_fn)(uint32_t drv, uint32_t *out_fd, const char *rel, uint32_t mode);
typedef uint32_t (*fs_seek_fn)(uint32_t fd, uint32_t off, uint32_t whence);
typedef uint32_t (*fs_read_fn)(uint32_t fd, void *buf, uint32_t flags, uint32_t len, uint32_t z, uint32_t *stat);
typedef uint32_t (*fs_write_fn)(uint32_t fd, const void *buf, uint32_t flags, uint32_t len, uint32_t z, uint32_t *stat);
typedef uint32_t (*fs_close_fn)(uint32_t fd, uint32_t flags);
typedef uint32_t (*dng_find_first_fn)(uint32_t drv, const S5FsFindQuery *q, uint32_t *out_hdl,
                                      S5FsDirEntry *ent_buf, uint32_t *out_cnt, uint32_t z, uint32_t *out_extra);
typedef uint32_t (*dng_find_close_fn)(uint32_t hdl, uint32_t extra);
typedef uint32_t (*dng_fs_mkdir_fn)(uint32_t drv, const char *rel, uint32_t flags);
typedef uint32_t (*dng_fs_unlink_fn)(uint32_t drv, const char *rel, uint32_t f_ro, uint32_t mode, uint32_t flg);
typedef uint32_t (*dng_wp_check_fn)(int32_t slot);
typedef int32_t  (*dng_cre_tsk_fn)(int32_t tid, const DngCtsk *pk_ctsk);
typedef int32_t  (*dng_sta_tsk_fn)(int32_t tid, uint32_t stacd);
typedef int32_t  (*dng_tslp_tsk_fn)(int32_t tmout_ms);

/* ========================= Compact Plugin State (< 8 KiB .bss) ========================= */
static volatile uint32_t s_dgo_lock __attribute__((aligned(64))) = 0u;

static const S5CoreApi *s_api         = 0;
static S5UiHandle       s_hud_handle  = S5_UI_INVALID_HANDLE;
static uint8_t          s_deinited    = 0u;

/* Persistent UI settings */
static int32_t          s_diso_mode   = DISO_MODE_AUTO;
static int32_t          s_hud_badge   = 1;
static int32_t          s_frame_opt   = 0; /* 0 = 2 frames, 1 = 3 frames */
static int32_t          s_slot_opt    = 0; /* 0 = A:, 1 = B: */
static int32_t          s_ghost_mode  = DNG_GHOST_STD;

/* Dual ISO saved stock bytes */
static uint8_t          s_diso_saved     = 0u;
static uint8_t          s_diso_saved_rec = 0u;
static uint8_t          s_diso_saved_mon = 0u;

/* DNG runtime & worker state */
static DngFuseScratch   s_dng_sc;
static DngScanState     s_dng_scan;
static DngFuseResult    s_dng_res;
static S5FsDirEntry     s_dng_ent;
static uint32_t         s_dng_worker_stk[1024] __attribute__((aligned(8))); /* 4 KiB */
static char             s_dng_in_paths[DNG_MAX_FRAMES][48];
static char             s_dng_out_path[32];
static uint16_t         s_dng_next_idx[2] = { 1u, 1u };

static volatile uint32_t s_dng_running   = 0u;
static volatile uint32_t s_dng_abort     = 0u;
static volatile uint8_t  s_dng_state     = DNG_ST_IDLE;
static volatile uint8_t  s_dng_progress  = 0u;
static volatile uint8_t  s_dng_err_stage = DNG_ERR_NONE;
static volatile uint32_t s_dng_err_rc    = 0u;
static volatile uint16_t s_dng_out_idx   = 0u;
static volatile uint16_t s_dng_ev_x10    = 0u;
static volatile uint32_t s_dng_dt_ms     = 0u;
static int               s_work_cached   = 1;

static int32_t           s_worker_tid    = 0;
static uint8_t           s_worker_ready  = 0u;
static const volatile uint32_t *s_worker_tcb = 0;

static const char *const DISO_LABELS[DISO_MODE_COUNT] = {
    "自动 (原厂)", "强制低增益 (LOW)", "强制高增益 (HIGH)",
};
static const char *const FRAME_LABELS[2] = {
    "2帧 (双原生ISO)", "3帧 (AEB包围)",
};
static const char *const SLOT_LABELS[2] = {
    "卡槽1 (A:)", "卡槽2 (B:)",
};
static const char *const GHOST_LABELS[DNG_GHOST_COUNT] = {
    "关闭", "标准 (推荐)", "强力",
};

/* ========================= Spinlock & Byte-Wise Helpers ========================= */

static __attribute__((noinline)) int dgo_spin_lock(volatile uint32_t *lock, uint32_t max_tries) {
    for (uint32_t tries = 0u; tries < max_tries; ++tries) {
        uint32_t cur, st;
        uint32_t one = 1u;
        __asm__ volatile(
            "ldrex %0, [%3]\n\t"
            "cmp   %0, #0\n\t"
            "bne   1f\n\t"
            "strex %1, %2, [%3]\n\t"
            "b     2f\n\t"
            "1:\n\t"
            "clrex\n\t"
            "mov   %1, #1\n\t"
            "2:\n\t"
            : "=&r"(cur), "=&r"(st)
            : "r"(one), "r"(lock)
            : "cc", "memory"
        );
        if (cur == 0u && st == 0u) {
            __asm__ volatile("dmb ish" ::: "memory");
            return 1;
        }
    }
    return 0;
}

static inline void dgo_spin_unlock(volatile uint32_t *lock) {
    __asm__ volatile("dmb ish" ::: "memory");
    *lock = 0u;
    __asm__ volatile("dsb ish" ::: "memory");
}

static inline uint16_t dng_rd16(const uint8_t *p) {
    return (uint16_t)((uint32_t)p[0] | ((uint32_t)p[1] << 8));
}

static inline uint32_t dng_rd32(const uint8_t *p) {
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) |
           ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

static inline uint64_t dng_rd64(const uint8_t *p) {
    return (uint64_t)dng_rd32(p) | ((uint64_t)dng_rd32(p + 4u) << 32);
}

static inline void dng_wr16(uint8_t *p, uint16_t v) {
    p[0] = (uint8_t)(v & 0xFFu);
    p[1] = (uint8_t)((v >> 8) & 0xFFu);
}

static inline void dng_wr32(uint8_t *p, uint32_t v) {
    p[0] = (uint8_t)(v & 0xFFu);
    p[1] = (uint8_t)((v >> 8) & 0xFFu);
    p[2] = (uint8_t)((v >> 16) & 0xFFu);
    p[3] = (uint8_t)((v >> 24) & 0xFFu);
}

static uint32_t dng_strlen(const char *s) {
    uint32_t n = 0u;
    while (s && s[n]) ++n;
    return n;
}

static void dng_strcpy_n(char *dst, const char *src, uint32_t cap) {
    if (!dst || cap == 0u) return;
    uint32_t i = 0u;
    while (src && i + 1u < cap && src[i]) {
        dst[i] = src[i];
        ++i;
    }
    dst[i] = '\0';
}

static uint64_t dng_udiv64(uint64_t num, uint64_t den) {
    if (den == 0u || num < den) return 0u;
    if ((num >> 32) == 0u && (den >> 32) == 0u)
        return (uint64_t)((uint32_t)num / (uint32_t)den);
    uint64_t q = 0u, r = 0u;
    for (int i = 63; i >= 0; --i) {
        r = (r << 1) | ((num >> (uint32_t)i) & 1ULL);
        if (r >= den) {
            r -= den;
            q |= (1ULL << (uint32_t)i);
        }
    }
    return q;
}

static int32_t dng_log2_q12_milli(uint32_t ratio_q12) {
    static const uint16_t LOG2_MANT[17] = {
          0u,  87u, 170u, 248u, 322u, 392u, 459u, 524u,
        585u, 644u, 700u, 755u, 807u, 858u, 907u, 954u, 1000u
    };
    if (ratio_q12 == 0u) return 0;
    int32_t exp2 = 0;
    uint32_t m = ratio_q12;
    while (m >= 8192u) { m >>= 1; exp2++; }
    while (m < 4096u)  { m <<= 1; exp2--; }
    uint32_t frac = m - 4096u;
    uint32_t idx  = frac >> 8;
    uint32_t rem  = frac & 255u;
    uint32_t a    = LOG2_MANT[idx];
    uint32_t b    = LOG2_MANT[idx + 1u];
    uint32_t lmf  = a + (((b - a) * rem + 128u) >> 8);
    return exp2 * 1000 + (int32_t)lmf;
}

/* ========================= Pure Integer ARMv7 NEON Fusion Kernels ========================= */

static __attribute__((noinline))
void dng_scale_anchor_row_neon(const uint16_t *raw_row, uint16_t *out_row, uint32_t width,
                               uint32_t bl_even, uint32_t bl_odd, uint32_t scale_q14) {
    uint16_t bl_arr[8] __attribute__((aligned(16)));
    bl_arr[0] = (uint16_t)bl_even; bl_arr[1] = (uint16_t)bl_odd;
    bl_arr[2] = (uint16_t)bl_even; bl_arr[3] = (uint16_t)bl_odd;
    bl_arr[4] = (uint16_t)bl_even; bl_arr[5] = (uint16_t)bl_odd;
    bl_arr[6] = (uint16_t)bl_even; bl_arr[7] = (uint16_t)bl_odd;
    const uint16x8_t v_bl  = vld1q_u16(bl_arr);
    const uint32x4_t v_sc  = vdupq_n_u32(scale_q14);
    const uint32x4_t v_rnd = vdupq_n_u32(8192u);

    uint32_t x = 0u;
    for (; x + 8u <= width; x += 8u) {
        __builtin_prefetch(raw_row + x + 64u, 0, 0);
        uint16x8_t vr   = vqsubq_u16(vld1q_u16(raw_row + x), v_bl);
        uint32x4_t lo32 = vaddq_u32(vmulq_u32(vmovl_u16(vget_low_u16(vr)),  v_sc), v_rnd);
        uint32x4_t hi32 = vaddq_u32(vmulq_u32(vmovl_u16(vget_high_u16(vr)), v_sc), v_rnd);
        vst1q_u16(out_row + x, vcombine_u16(vqshrn_n_u32(lo32, 14), vqshrn_n_u32(hi32, 14)));
    }
    for (; x < width; ++x) {
        uint32_t bl = (x & 1u) ? bl_odd : bl_even;
        uint32_t v  = (raw_row[x] > bl) ? ((uint32_t)raw_row[x] - bl) : 0u;
        uint32_t s  = (v * scale_q14 + 8192u) >> 14;
        out_row[x]  = (uint16_t)(s > 65535u ? 65535u : s);
    }
}

static inline uint16x8_t dng_neon_scale_q14(uint16x8_t vlin, uint32x4_t v_sc, uint32x4_t v_rnd14) {
    uint32x4_t lo = vaddq_u32(vmulq_u32(vmovl_u16(vget_low_u16(vlin)),  v_sc), v_rnd14);
    uint32x4_t hi = vaddq_u32(vmulq_u32(vmovl_u16(vget_high_u16(vlin)), v_sc), v_rnd14);
    return vcombine_u16(vqshrn_n_u32(lo, 14), vqshrn_n_u32(hi, 14));
}

static inline uint16x8_t dng_neon_blend_u16(uint16x8_t va, uint16x8_t vk, uint16x8_t vw, uint16x8_t viw) {
    uint32x4_t lo = vmlal_u16(vmull_u16(vget_low_u16(va),  vget_low_u16(viw)),
                              vget_low_u16(vk),  vget_low_u16(vw));
    uint32x4_t hi = vmlal_u16(vmull_u16(vget_high_u16(va), vget_high_u16(viw)),
                              vget_high_u16(vk), vget_high_u16(vw));
    return vcombine_u16(vrshrn_n_u32(lo, 8), vrshrn_n_u32(hi, 8));
}

static __attribute__((noinline))
void dng_fuse_pair_neon(uint16_t *acc0, uint16_t *acc1,
                        const uint16_t *hi0, const uint16_t *hi1,
                        uint32_t width, const uint32_t params[9],
                        uint32_t *out_ghost_hits) {
    const uint32_t bl0_e        = params[0];
    const uint32_t bl0_o        = params[1];
    const uint32_t bl1_e        = params[2];
    const uint32_t bl1_o        = params[3];
    const uint32_t scale_k_q14  = params[4];
    const uint32_t knee_hi      = params[5];
    const uint32_t inv_knee_q16 = params[6];
    const uint32_t ghost_base   = params[7];
    const uint32_t ghost_shift  = params[8];
    uint32_t       ghost_hits   = 0u;

    const uint16x8_t v_bl0e  = vdupq_n_u16((uint16_t)bl0_e);
    const uint16x8_t v_bl0o  = vdupq_n_u16((uint16_t)bl0_o);
    const uint16x8_t v_bl1e  = vdupq_n_u16((uint16_t)bl1_e);
    const uint16x8_t v_bl1o  = vdupq_n_u16((uint16_t)bl1_o);
    const uint32x4_t v_sc    = vdupq_n_u32(scale_k_q14);
    const uint32x4_t v_rnd14 = vdupq_n_u32(8192u);
    const uint32x4_t v_rnd16 = vdupq_n_u32(32768u);
    const uint16x8_t v_khi   = vdupq_n_u16((uint16_t)knee_hi);
    const uint32x4_t v_invk  = vdupq_n_u32(inv_knee_q16);
    const uint16x8_t v_wmax  = vdupq_n_u16(256u);
    const uint16x8_t v_gbase = vdupq_n_u16((uint16_t)ghost_base);
    const int16x8_t  v_gsh   = vdupq_n_s16(-(int16_t)(ghost_shift & 15u));

    uint32_t x = 0u;
    for (; x + 16u <= width; x += 16u) {
        __builtin_prefetch(hi0  + x + 64u, 0, 0);
        __builtin_prefetch(hi1  + x + 64u, 0, 0);
        __builtin_prefetch(acc0 + x + 64u, 1, 0);
        __builtin_prefetch(acc1 + x + 64u, 1, 0);

        uint16x8x2_t h0 = vld2q_u16(hi0 + x);
        uint16x8x2_t h1 = vld2q_u16(hi1 + x);
        uint16x8_t l0e = vqsubq_u16(h0.val[0], v_bl0e);
        uint16x8_t l0o = vqsubq_u16(h0.val[1], v_bl0o);
        uint16x8_t l1e = vqsubq_u16(h1.val[0], v_bl1e);
        uint16x8_t l1o = vqsubq_u16(h1.val[1], v_bl1o);

        uint16x8_t lmax = vmaxq_u16(vmaxq_u16(l0e, l0o), vmaxq_u16(l1e, l1o));
        uint16x8_t rem  = vqsubq_u16(v_khi, lmax);
        uint32x4_t wl0  = vaddq_u32(vmulq_u32(vmovl_u16(vget_low_u16(rem)),  v_invk), v_rnd16);
        uint32x4_t wh0  = vaddq_u32(vmulq_u32(vmovl_u16(vget_high_u16(rem)), v_invk), v_rnd16);
        uint16x8_t vw   = vminq_u16(vcombine_u16(vqshrn_n_u32(wl0, 16), vqshrn_n_u32(wh0, 16)), v_wmax);

        uint16x8_t vk0e = dng_neon_scale_q14(l0e, v_sc, v_rnd14);
        uint16x8_t vk0o = dng_neon_scale_q14(l0o, v_sc, v_rnd14);
        uint16x8_t vk1e = dng_neon_scale_q14(l1e, v_sc, v_rnd14);
        uint16x8_t vk1o = dng_neon_scale_q14(l1o, v_sc, v_rnd14);

        uint16x8x2_t a0 = vld2q_u16(acc0 + x);
        uint16x8x2_t a1 = vld2q_u16(acc1 + x);

        if (ghost_base != 0u) {
            uint16x8_t d0e = vabdq_u16(vk0e, a0.val[0]);
            uint16x8_t d0o = vabdq_u16(vk0o, a0.val[1]);
            uint16x8_t d1e = vabdq_u16(vk1e, a1.val[0]);
            uint16x8_t d1o = vabdq_u16(vk1o, a1.val[1]);

            uint16x8_t t0e = vqaddq_u16(v_gbase, vshlq_u16(a0.val[0], v_gsh));
            uint16x8_t t0o = vqaddq_u16(v_gbase, vshlq_u16(a0.val[1], v_gsh));
            uint16x8_t t1e = vqaddq_u16(v_gbase, vshlq_u16(a1.val[0], v_gsh));
            uint16x8_t t1o = vqaddq_u16(v_gbase, vshlq_u16(a1.val[1], v_gsh));

            uint16x8_t m_any = vorrq_u16(vorrq_u16(vcgtq_u16(d0e, t0e), vcgtq_u16(d0o, t0o)),
                                         vorrq_u16(vcgtq_u16(d1e, t1e), vcgtq_u16(d1o, t1o)));
            m_any = vandq_u16(m_any, vtstq_u16(vw, vw));
            uint32x2_t m_or = vorr_u32(vreinterpret_u32_u16(vget_low_u16(m_any)),
                                       vreinterpret_u32_u16(vget_high_u16(m_any)));
            if ((vget_lane_u32(m_or, 0) | vget_lane_u32(m_or, 1)) != 0u) {
                uint16_t ws[8], d0es[8], d0os[8], d1es[8], d1os[8], t0es[8], t0os[8], t1es[8], t1os[8];
                vst1q_u16(ws,   vw);
                vst1q_u16(d0es, d0e); vst1q_u16(d0os, d0o); vst1q_u16(d1es, d1e); vst1q_u16(d1os, d1o);
                vst1q_u16(t0es, t0e); vst1q_u16(t0os, t0o); vst1q_u16(t1es, t1e); vst1q_u16(t1os, t1o);
                for (uint32_t q = 0u; q < 8u; ++q) {
                    uint32_t wq = ws[q];
                    if (wq == 0u) continue;
                    const uint32_t dq[4] = { d0es[q], d0os[q], d1es[q], d1os[q] };
                    const uint32_t tq[4] = { t0es[q], t0os[q], t1es[q], t1os[q] };
                    uint32_t w_min = wq;
                    int hit = 0;
                    for (uint32_t c = 0u; c < 4u; ++c) {
                        if (dq[c] > tq[c]) {
                            hit = 1;
                            uint32_t t2 = tq[c] * 2u;
                            uint32_t wc = (dq[c] >= t2) ? 0u : ((wq * (t2 - dq[c])) / tq[c]);
                            if (wc < w_min) w_min = wc;
                        }
                    }
                    if (hit) {
                        ws[q] = (uint16_t)w_min;
                        ghost_hits += 4u;
                    }
                }
                vw = vld1q_u16(ws);
            }
        }

        uint16x8_t viw = vsubq_u16(v_wmax, vw);
        uint16x8x2_t o0 = {{ dng_neon_blend_u16(a0.val[0], vk0e, vw, viw),
                             dng_neon_blend_u16(a0.val[1], vk0o, vw, viw) }};
        uint16x8x2_t o1 = {{ dng_neon_blend_u16(a1.val[0], vk1e, vw, viw),
                             dng_neon_blend_u16(a1.val[1], vk1o, vw, viw) }};
        vst2q_u16(acc0 + x, o0);
        vst2q_u16(acc1 + x, o1);
    }

    for (; x + 1u < width; x += 2u) {
        uint32_t l0e = (hi0[x]     > bl0_e) ? ((uint32_t)hi0[x]     - bl0_e) : 0u;
        uint32_t l0o = (hi0[x + 1] > bl0_o) ? ((uint32_t)hi0[x + 1] - bl0_o) : 0u;
        uint32_t l1e = (hi1[x]     > bl1_e) ? ((uint32_t)hi1[x]     - bl1_e) : 0u;
        uint32_t l1o = (hi1[x + 1] > bl1_o) ? ((uint32_t)hi1[x + 1] - bl1_o) : 0u;

        uint32_t vk0e = (l0e * scale_k_q14 + 8192u) >> 14; if (vk0e > 65535u) vk0e = 65535u;
        uint32_t vk0o = (l0o * scale_k_q14 + 8192u) >> 14; if (vk0o > 65535u) vk0o = 65535u;
        uint32_t vk1e = (l1e * scale_k_q14 + 8192u) >> 14; if (vk1e > 65535u) vk1e = 65535u;
        uint32_t vk1o = (l1o * scale_k_q14 + 8192u) >> 14; if (vk1o > 65535u) vk1o = 65535u;

        uint32_t lmax = l0e;
        if (l0o > lmax) lmax = l0o;
        if (l1e > lmax) lmax = l1e;
        if (l1o > lmax) lmax = l1o;

        uint32_t rem = (lmax < knee_hi) ? (knee_hi - lmax) : 0u;
        uint32_t w   = (rem * inv_knee_q16 + 32768u) >> 16;
        if (w > 256u) w = 256u;

        uint32_t a0e = acc0[x], a0o = acc0[x + 1];
        uint32_t a1e = acc1[x], a1o = acc1[x + 1];

        if (ghost_base != 0u && w != 0u) {
            const uint32_t a_q[4]  = { a0e, a0o, a1e, a1o };
            const uint32_t vk_q[4] = { vk0e, vk0o, vk1e, vk1o };
            uint32_t w_min = w;
            int hit = 0;
            for (uint32_t c = 0u; c < 4u; ++c) {
                uint32_t diff = (vk_q[c] > a_q[c]) ? (vk_q[c] - a_q[c]) : (a_q[c] - vk_q[c]);
                uint32_t tol  = ghost_base + (a_q[c] >> ghost_shift);
                if (diff > tol) {
                    hit = 1;
                    uint32_t t2 = tol * 2u;
                    uint32_t wc = (diff >= t2) ? 0u : ((w * (t2 - diff)) / tol);
                    if (wc < w_min) w_min = wc;
                }
            }
            if (hit) { w = w_min; ghost_hits += 4u; }
        }

        uint32_t iw = 256u - w;
        uint32_t o0e = (a0e * iw + vk0e * w + 128u) >> 8;
        uint32_t o0o = (a0o * iw + vk0o * w + 128u) >> 8;
        uint32_t o1e = (a1e * iw + vk1e * w + 128u) >> 8;
        uint32_t o1o = (a1o * iw + vk1o * w + 128u) >> 8;
        acc0[x]     = (uint16_t)(o0e > 65535u ? 65535u : o0e);
        acc0[x + 1] = (uint16_t)(o0o > 65535u ? 65535u : o0o);
        acc1[x]     = (uint16_t)(o1e > 65535u ? 65535u : o1e);
        acc1[x + 1] = (uint16_t)(o1o > 65535u ? 65535u : o1o);
    }

    if (out_ghost_hits)
        *out_ghost_hits += ghost_hits;
}

/* ========================= Dual Native ISO Control ========================= */

static void diso_apply_mode(int32_t req_mode) {
    uint8_t mode = (req_mode >= 0 && req_mode < (int32_t)DISO_MODE_COUNT)
                   ? (uint8_t)req_mode : (uint8_t)DISO_MODE_AUTO;
    if (!dgo_spin_lock(&s_dgo_lock, 4096u))
        return;

    volatile uint8_t *p_rec = (volatile uint8_t *)(uintptr_t)DISO_ADDR_REC_MODE_U8;
    volatile uint8_t *p_mon = (volatile uint8_t *)(uintptr_t)DISO_ADDR_MON_MODE_U8;
    if (!s_diso_saved) {
        s_diso_saved_rec = *p_rec;
        s_diso_saved_mon = *p_mon;
        s_diso_saved     = 1u;
    }

    uint8_t new_rec = (mode == DISO_MODE_AUTO)
                      ? s_diso_saved_rec
                      : (uint8_t)((s_diso_saved_rec & 0x0Fu) | ((uint32_t)(mode & 0x03u) << 4));
    uint8_t new_mon = (mode == DISO_MODE_AUTO)
                      ? s_diso_saved_mon
                      : (uint8_t)((s_diso_saved_mon & 0x0Fu) | ((uint32_t)(mode & 0x03u) << 4));
    *p_rec = new_rec;
    *p_mon = new_mon;
    __asm__ volatile("dmb ish" ::: "memory");
    if (s_api && s_api->dcache_clean)
        s_api->dcache_clean(DISO_ADDR_REC_MODE_U8, 4u);
    s_diso_mode = (int32_t)mode;
    dgo_spin_unlock(&s_dgo_lock);
}

static void diso_restore_stock(void) {
    if (!s_diso_saved)
        return;
    if (dgo_spin_lock(&s_dgo_lock, 4096u)) {
        *(volatile uint8_t *)(uintptr_t)DISO_ADDR_REC_MODE_U8 = s_diso_saved_rec;
        *(volatile uint8_t *)(uintptr_t)DISO_ADDR_MON_MODE_U8 = s_diso_saved_mon;
        __asm__ volatile("dmb ish" ::: "memory");
        if (s_api && s_api->dcache_clean)
            s_api->dcache_clean(DISO_ADDR_REC_MODE_U8, 4u);
        s_diso_mode  = DISO_MODE_AUTO;
        s_diso_saved = 0u;
        dgo_spin_unlock(&s_dgo_lock);
    }
}

/* ========================= Panasonic RW2 Parser & v6 Decoders ========================= */

static void dng_extract_basename(const char *path, char *out, uint32_t cap) {
    const char *last = path;
    for (const char *p = path; p && *p; ++p)
        if (*p == '\\' || *p == '/') last = p + 1;
    dng_strcpy_n(out, last ? last : "FRAME.RW2", cap);
}

static int dng_parse_rw2_header(const uint8_t *hdr, uint32_t hdr_len,
                                const char *path, DngRw2Info *info) {
    s5_memzero(info, sizeof(*info));
    dng_extract_basename(path, info->src_name, sizeof(info->src_name));
    info->orient   = 1u;
    info->exp_num  = 1u;  info->exp_den  = 100u;
    info->fnum_num = 28u; info->fnum_den = 10u;
    info->iso      = 100u;
    info->wb[0]    = 512u; info->wb[1] = 256u; info->wb[2] = 512u;

    if (hdr_len < 64u) return 0;
    if (hdr[0] != 'I' || hdr[1] != 'I' || hdr[2] != 0x55u || hdr[3] != 0x00u)
        return 0;

    uint32_t ifd0_off = dng_rd32(hdr + 4u);
    if (ifd0_off < 8u || ifd0_off + 2u > hdr_len) return 0;
    uint32_t n_ent = dng_rd16(hdr + ifd0_off);
    if (n_ent == 0u || n_ent > 256u || ifd0_off + 2u + n_ent * 12u > hdr_len) return 0;

    uint32_t exif_off = 0u;
    uint32_t bl_raw[3] = { 0u, 0u, 0u };
    int has_bl = 0;

    for (uint32_t i = 0u; i < n_ent; ++i) {
        const uint8_t *e = hdr + ifd0_off + 2u + i * 12u;
        uint16_t tag = dng_rd16(e + 0u);
        uint16_t typ = dng_rd16(e + 2u);
        uint32_t cnt = dng_rd32(e + 4u);
        uint32_t val = dng_rd32(e + 8u);
        uint32_t v16 = (typ == 3u && cnt == 1u) ? (val & 0xFFFFu) : val;

        switch (tag) {
        case 0x0002u: info->sensor_w    = v16; break;
        case 0x0003u: info->sensor_h    = v16; break;
        case 0x0004u: info->crop_top    = v16; break;
        case 0x0005u: info->crop_left   = v16; break;
        case 0x0006u: info->crop_bot    = v16; break;
        case 0x0007u: info->crop_right  = v16; break;
        case 0x0009u: info->cfa_pattern = v16; break;
        case 0x000Au: info->bps         = v16; break;
        case 0x000Eu: info->white_level = v16; break;
        case 0x0017u: if (v16 > 0u) info->iso = v16; break;
        case 0x001Cu: bl_raw[0] = v16; has_bl = 1; break;
        case 0x001Du: bl_raw[1] = v16; has_bl = 1; break;
        case 0x001Eu: bl_raw[2] = v16; has_bl = 1; break;
        case 0x0024u: if (v16 > 0u) info->wb[0] = v16; break;
        case 0x0025u: if (v16 > 0u) info->wb[1] = v16; break;
        case 0x0026u: if (v16 > 0u) info->wb[2] = v16; break;
        case 0x0112u: if (v16 >= 1u && v16 <= 8u) info->orient = v16; break;
        case 0x0117u: info->strip_bytes = val; break;
        case 0x0118u: info->raw_off     = val; break;
        case 0x8769u: exif_off          = val; break;
        default: break;
        }
    }

    if (info->sensor_w < 64u || info->sensor_w > DNG_MAX_RAW_W ||
        info->sensor_h < 64u || info->sensor_h > 4200u ||
        info->raw_off < 64u || info->strip_bytes == 0u)
        return 0;
    if (info->bps != 14u && info->bps != 12u)
        return 0;

    if (info->crop_bot <= info->crop_top || info->crop_bot > info->sensor_h) {
        info->crop_top = 0u; info->crop_bot = info->sensor_h;
    }
    if (info->crop_right <= info->crop_left || info->crop_right > info->sensor_w) {
        info->crop_left = 0u; info->crop_right = info->sensor_w;
    }
    info->crop_top  &= ~1u;
    info->crop_left &= ~1u;
    info->active_w   = (info->crop_right - info->crop_left) & ~1u;
    info->active_h   = (info->crop_bot   - info->crop_top)  & ~1u;
    if (info->active_w < 64u || info->active_h < 64u) return 0;

    info->row_bytes = info->strip_bytes / info->sensor_h;
    if (info->row_bytes == 0u || info->row_bytes > DNG_MAX_ROW_BYTES || (info->row_bytes & 15u) != 0u)
        return 0;
    if (info->bps == 14u) {
        if ((info->row_bytes / 16u) * 11u < info->sensor_w) return 0;
    } else {
        if ((info->row_bytes / 16u) * 14u < info->sensor_w) return 0;
    }

    uint32_t bl_ofs = (info->bps == 14u) ? 15u : 4u;
    if (has_bl) {
        for (uint32_t c = 0u; c < 3u; ++c) info->bl[c] = bl_raw[c] + bl_ofs;
    } else {
        uint32_t def_bl = (info->bps == 14u) ? 525u : 131u;
        info->bl[0] = def_bl; info->bl[1] = def_bl; info->bl[2] = def_bl;
    }

    uint32_t max_wl = (info->bps == 14u) ? 16351u : 4087u;
    if (info->white_level == 0u || info->white_level > max_wl) info->white_level = max_wl;
    if (info->cfa_pattern < 1u || info->cfa_pattern > 4u) info->cfa_pattern = 1u;

    if (exif_off >= 8u && exif_off + 2u <= hdr_len) {
        uint32_t ne = dng_rd16(hdr + exif_off);
        if (ne > 0u && ne <= 256u && exif_off + 2u + ne * 12u <= hdr_len) {
            for (uint32_t i = 0u; i < ne; ++i) {
                const uint8_t *e = hdr + exif_off + 2u + i * 12u;
                uint16_t tag = dng_rd16(e + 0u);
                uint16_t typ = dng_rd16(e + 2u);
                uint32_t cnt = dng_rd32(e + 4u);
                uint32_t val = dng_rd32(e + 8u);
                if (tag == 0x829Au && typ == 5u && cnt == 1u && val + 8u <= hdr_len) {
                    uint32_t n = dng_rd32(hdr + val), d = dng_rd32(hdr + val + 4u);
                    if (n > 0u && d > 0u) { info->exp_num = n; info->exp_den = d; }
                } else if (tag == 0x829Du && typ == 5u && cnt == 1u && val + 8u <= hdr_len) {
                    uint32_t n = dng_rd32(hdr + val), d = dng_rd32(hdr + val + 4u);
                    if (n > 0u && d > 0u) { info->fnum_num = n; info->fnum_den = d; }
                } else if (tag == 0x8827u && typ == 3u && cnt == 1u) {
                    uint32_t iso = val & 0xFFFFu;
                    if (iso > 0u && info->iso == 100u) info->iso = iso;
                } else if (tag == 0x9003u && typ == 2u && cnt >= 19u && val + 19u <= hdr_len) {
                    s5_memcpy(info->datetime, hdr + val, 19u);
                    info->datetime[19] = '\0';
                } else if (tag == 0xA434u && typ == 2u && cnt > 1u && val < hdr_len) {
                    uint32_t clen = cnt;
                    if (val + clen > hdr_len) clen = hdr_len - val;
                    if (clen >= sizeof(info->lens_model)) clen = sizeof(info->lens_model) - 1u;
                    s5_memcpy(info->lens_model, hdr + val, clen);
                    info->lens_model[clen] = '\0';
                }
            }
        }
    }
    return 1;
}

static inline uint16_t dng_clamp_u16(int32_t v, int32_t hi) {
    if (v < 0) return 0u;
    if (v > hi) return (uint16_t)hi;
    return (uint16_t)v;
}

static void dng_decode_row_v6_14(const uint8_t *src, uint32_t row_bytes,
                                 uint16_t *dst, uint32_t sensor_w) {
    uint32_t n_blks = row_bytes >> 4;
    uint32_t col = 0u;
    for (uint32_t b = 0u; b < n_blks && col < sensor_w; ++b) {
        const uint8_t *blk = src + (b << 4);
        uint64_t lo = dng_rd64(blk);
        uint64_t hi = dng_rd64(blk + 8u);

        int32_t p[11];
        p[0] = (int32_t)((hi >> 50) & 0x3FFFu);
        p[1] = (int32_t)((hi >> 36) & 0x3FFFu);

        const uint32_t sc[3] = {
            (uint32_t)((hi >> 34) & 3u),
            (uint32_t)((hi >> 2)  & 3u),
            (uint32_t)((lo >> 34) & 3u),
        };
        uint32_t d[9];
        d[0] = (uint32_t)((hi >> 24) & 0x3FFu);
        d[1] = (uint32_t)((hi >> 14) & 0x3FFu);
        d[2] = (uint32_t)((hi >> 4)  & 0x3FFu);
        d[3] = (uint32_t)(((hi & 3u) << 8) | (lo >> 56));
        d[4] = (uint32_t)((lo >> 46) & 0x3FFu);
        d[5] = (uint32_t)((lo >> 36) & 0x3FFu);
        d[6] = (uint32_t)((lo >> 24) & 0x3FFu);
        d[7] = (uint32_t)((lo >> 14) & 0x3FFu);
        d[8] = (uint32_t)((lo >> 4)  & 0x3FFu);

        for (uint32_t g = 0u; g < 3u; ++g) {
            uint32_t sh = sc[g], base_k = g * 3u;
            if (sh == 3u) {
                for (uint32_t j = 0u; j < 3u; ++j)
                    p[base_k + j + 2u] = (int32_t)dng_clamp_u16((int32_t)((d[base_k + j] << 4) + 8u), 16383);
            } else {
                for (uint32_t j = 0u; j < 3u; ++j) {
                    uint32_t k = base_k + j;
                    int32_t v = p[k] + (((int32_t)d[k] - 512) << sh);
                    p[k + 2u] = (int32_t)dng_clamp_u16(v, 16383);
                }
            }
        }
        uint32_t rem = sensor_w - col;
        uint32_t lim = (rem < 11u) ? rem : 11u;
        for (uint32_t k = 0u; k < lim; ++k) dst[col + k] = (uint16_t)p[k];
        col += 11u;
    }
}

static void dng_decode_row_v6_12(const uint8_t *src, uint32_t row_bytes,
                                 uint16_t *dst, uint32_t sensor_w) {
    uint32_t n_blks = row_bytes >> 4;
    uint32_t col = 0u;
    for (uint32_t b = 0u; b < n_blks && col < sensor_w; ++b) {
        const uint8_t *blk = src + (b << 4);
        uint64_t lo = dng_rd64(blk);
        uint64_t hi = dng_rd64(blk + 8u);

        int32_t p[14];
        p[0] = (int32_t)((hi >> 52) & 0xFFFu);
        p[1] = (int32_t)((hi >> 40) & 0xFFFu);

        uint32_t grp[4];
        grp[0] = (uint32_t)((hi >> 14) & 0x3FFFFFFu);
        grp[1] = (uint32_t)(((hi & 0x3FFFu) << 12) | (lo >> 52));
        grp[2] = (uint32_t)((lo >> 26) & 0x3FFFFFFu);
        grp[3] = (uint32_t)(lo & 0x3FFFFFFu);

        for (uint32_t g = 0u; g < 4u; ++g) {
            uint32_t sh = (grp[g] >> 24) & 3u;
            const uint32_t ds[3] = {
                (grp[g] >> 16) & 0xFFu,
                (grp[g] >> 8)  & 0xFFu,
                grp[g] & 0xFFu,
            };
            uint32_t base_k = g * 3u;
            if (sh == 3u) {
                for (uint32_t j = 0u; j < 3u; ++j)
                    p[base_k + j + 2u] = (int32_t)dng_clamp_u16((int32_t)((ds[j] << 4) + 8u), 4095);
            } else {
                for (uint32_t j = 0u; j < 3u; ++j) {
                    uint32_t k = base_k + j;
                    int32_t v = p[k] + (((int32_t)ds[j] - 128) << sh);
                    p[k + 2u] = (int32_t)dng_clamp_u16(v, 4095);
                }
            }
        }
        uint32_t rem = sensor_w - col;
        uint32_t lim = (rem < 14u) ? rem : 14u;
        for (uint32_t k = 0u; k < lim; ++k) dst[col + k] = (uint16_t)p[k];
        col += 14u;
    }
}

static void dng_decode_row(const DngRw2Info *info, const uint8_t *src, uint16_t *dst) {
    if (info->bps == 14u) dng_decode_row_v6_14(src, info->row_bytes, dst, info->sensor_w);
    else                  dng_decode_row_v6_12(src, info->row_bytes, dst, info->sensor_w);
}

static void dng_row_black_levels(const DngRw2Info *info, uint32_t row_in_active,
                                 uint32_t *out_bl_even, uint32_t *out_bl_odd) {
    static const uint8_t CH_LUT[4][4] = {
        { 0u, 1u, 1u, 2u }, { 1u, 0u, 2u, 1u }, { 1u, 2u, 0u, 1u }, { 2u, 1u, 1u, 0u },
    };
    uint32_t pat = (info->cfa_pattern >= 1u && info->cfa_pattern <= 4u) ? (info->cfa_pattern - 1u) : 0u;
    uint32_t rp  = row_in_active & 1u;
    *out_bl_even = info->bl[CH_LUT[pat][rp * 2u + 0u]];
    *out_bl_odd  = info->bl[CH_LUT[pat][rp * 2u + 1u]];
}

static uint32_t dng_nominal_ratio_q12(const DngRw2Info *a, const DngRw2Info *b) {
    uint64_t num = (uint64_t)b->exp_num * (uint64_t)a->exp_den;
    uint64_t den = (uint64_t)a->exp_num * (uint64_t)b->exp_den;
    if (num == 0u || den == 0u) return 4096u;
    while (num > (1ULL << 24) || den > (1ULL << 24)) { num >>= 1; den >>= 1; }
    if (num == 0u) num = 1u;
    if (den == 0u) den = 1u;
    num *= (uint64_t)(b->iso ? b->iso : 100u);
    den *= (uint64_t)(a->iso ? a->iso : 100u);
    while (num > (1ULL << 32) || den > (1ULL << 32)) { num >>= 1; den >>= 1; }
    if (num == 0u) num = 1u;
    if (den == 0u) den = 1u;
    uint64_t fa = (uint64_t)a->fnum_num * (uint64_t)b->fnum_den;
    uint64_t fb = (uint64_t)b->fnum_num * (uint64_t)a->fnum_den;
    if (fa > 0u && fb > 0u && fa != fb) {
        while (fa > 4096u || fb > 4096u) { fa >>= 1; fb >>= 1; }
        if (fa == 0u) fa = 1u;
        if (fb == 0u) fb = 1u;
        num = dng_udiv64(num * fa, fb);
        num = dng_udiv64(num * fa, fb);
    }
    uint64_t q12 = dng_udiv64((num << 12) + (den >> 1), den);
    if (q12 < 256u)    q12 = 256u;
    if (q12 > 262144u) q12 = 262144u;
    return (uint32_t)q12;
}

/* ========================= DNG 1.4 Header Builder ========================= */

typedef struct {
    uint8_t *buf;
    uint32_t cap;
    uint32_t ifd_off;
    uint32_t data_off;
    uint32_t count;
} DngIfdBuilder;

static uint32_t dng_ifd_alloc_data(DngIfdBuilder *b, uint32_t bytes) {
    uint32_t aligned = (b->data_off + 3u) & ~3u;
    if (aligned + bytes > b->cap) return 0u;
    b->data_off = aligned + bytes;
    return aligned;
}

static void dng_ifd_add_inline(DngIfdBuilder *b, uint16_t tag, uint16_t typ,
                               uint32_t cnt, uint32_t val_inline) {
    uint32_t pos = b->ifd_off + 2u + b->count * 12u;
    if (pos + 12u > b->cap) return;
    dng_wr16(b->buf + pos + 0u, tag);
    dng_wr16(b->buf + pos + 2u, typ);
    dng_wr32(b->buf + pos + 4u, cnt);
    dng_wr32(b->buf + pos + 8u, val_inline);
    b->count++;
}

static void dng_ifd_add_ascii(DngIfdBuilder *b, uint16_t tag, const char *str) {
    uint32_t len = dng_strlen(str) + 1u;
    if (len <= 4u) {
        uint32_t v = 0u;
        for (uint32_t i = 0u; i < len; ++i) v |= ((uint32_t)(uint8_t)str[i]) << (i * 8u);
        dng_ifd_add_inline(b, tag, 2u, len, v);
    } else {
        uint32_t off = dng_ifd_alloc_data(b, len);
        if (!off) return;
        s5_memcpy(b->buf + off, str, len);
        dng_ifd_add_inline(b, tag, 2u, len, off);
    }
}

static void dng_ifd_add_rat(DngIfdBuilder *b, uint16_t tag, uint16_t typ,
                            uint32_t n_pairs, const int32_t *num, const int32_t *den) {
    uint32_t off = dng_ifd_alloc_data(b, n_pairs * 8u);
    if (!off) return;
    for (uint32_t i = 0u; i < n_pairs; ++i) {
        dng_wr32(b->buf + off + i * 8u + 0u, (uint32_t)num[i]);
        dng_wr32(b->buf + off + i * 8u + 4u, (uint32_t)den[i]);
    }
    dng_ifd_add_inline(b, tag, typ, n_pairs, off);
}

static void dng_build_header(uint8_t hdr[DNG_HEADER_BYTES], const DngRw2Info *anchor,
                             int32_t baseline_ev_milli) {
    static const int32_t DCS5_CM1_NUM[9] = {
         9744, -3905,  -779,
        -4899, 12807,  2324,
         -798,  1630,  5827
    };
    static const int32_t DCS5_CM1_DEN[9] = {
        10000, 10000, 10000, 10000, 10000, 10000, 10000, 10000, 10000
    };
    static const uint32_t CFA_PACKED[4] = {
        0x02010100u, 0x01020001u, 0x01000201u, 0x00010102u,
    };

    s5_memzero(hdr, DNG_HEADER_BYTES);
    hdr[0] = 'I'; hdr[1] = 'I';
    dng_wr16(hdr + 2u, 42u);
    dng_wr32(hdr + 4u, 8u);

    const uint32_t EXIF_IFD_OFF = 512u;
    DngIfdBuilder b0 = { hdr, DNG_HEADER_BYTES, 8u, 768u, 0u };
    uint32_t raw_bytes = anchor->active_w * anchor->active_h * 2u;
    uint32_t cfa_idx   = (anchor->cfa_pattern >= 1u && anchor->cfa_pattern <= 4u) ? (anchor->cfa_pattern - 1u) : 0u;

    dng_ifd_add_inline(&b0, 0x00FEu, 4u, 1u, 0u);
    dng_ifd_add_inline(&b0, 0x0100u, 4u, 1u, anchor->active_w);
    dng_ifd_add_inline(&b0, 0x0101u, 4u, 1u, anchor->active_h);
    dng_ifd_add_inline(&b0, 0x0102u, 3u, 1u, 16u);
    dng_ifd_add_inline(&b0, 0x0103u, 3u, 1u, 1u);
    dng_ifd_add_inline(&b0, 0x0106u, 3u, 1u, 32803u);
    dng_ifd_add_ascii (&b0, 0x010Fu, "Panasonic");
    dng_ifd_add_ascii (&b0, 0x0110u, "DC-S5");
    dng_ifd_add_inline(&b0, 0x0111u, 4u, 1u, DNG_HEADER_BYTES);
    dng_ifd_add_inline(&b0, 0x0112u, 3u, 1u, anchor->orient);
    dng_ifd_add_inline(&b0, 0x0115u, 3u, 1u, 1u);
    dng_ifd_add_inline(&b0, 0x0116u, 4u, 1u, anchor->active_h);
    dng_ifd_add_inline(&b0, 0x0117u, 4u, 1u, raw_bytes);
    dng_ifd_add_inline(&b0, 0x011Cu, 3u, 1u, 1u);
    dng_ifd_add_ascii (&b0, 0x0131u, "Luminol Quasi-DGO 16bit");
    if (anchor->datetime[0])
        dng_ifd_add_ascii(&b0, 0x0132u, anchor->datetime);
    dng_ifd_add_inline(&b0, 0x828Du, 3u, 2u, 0x00020002u);
    dng_ifd_add_inline(&b0, 0x828Eu, 1u, 4u, CFA_PACKED[cfa_idx]);
    dng_ifd_add_inline(&b0, 0x8769u, 4u, 1u, EXIF_IFD_OFF);
    dng_ifd_add_inline(&b0, 0xC612u, 1u, 4u, 0x00000401u);
    dng_ifd_add_inline(&b0, 0xC613u, 1u, 4u, 0x00000101u);
    dng_ifd_add_ascii (&b0, 0xC614u, "Panasonic DC-S5");
    dng_ifd_add_inline(&b0, 0xC616u, 1u, 3u, 0x00020100u);
    dng_ifd_add_inline(&b0, 0xC617u, 3u, 1u, 1u);
    dng_ifd_add_inline(&b0, 0xC61Au, 4u, 1u, 0u);
    dng_ifd_add_inline(&b0, 0xC61Du, 4u, 1u, 65535u);
    dng_ifd_add_rat   (&b0, 0xC621u, 10u, 9u, DCS5_CM1_NUM, DCS5_CM1_DEN);

    int32_t asn_n[3] = { (int32_t)anchor->wb[1], 1, (int32_t)anchor->wb[1] };
    int32_t asn_d[3] = { (int32_t)(anchor->wb[0] ? anchor->wb[0] : 256u), 1,
                         (int32_t)(anchor->wb[2] ? anchor->wb[2] : 256u) };
    dng_ifd_add_rat   (&b0, 0xC628u, 5u, 3u, asn_n, asn_d);

    int32_t be_n[1] = { baseline_ev_milli };
    int32_t be_d[1] = { 1000 };
    dng_ifd_add_rat   (&b0, 0xC62Au, 10u, 1u, be_n, be_d);
    dng_ifd_add_inline(&b0, 0xC65Au, 3u, 1u, 21u);
    dng_ifd_add_ascii (&b0, 0xC68Bu, anchor->src_name);

    dng_wr16(hdr + b0.ifd_off, (uint16_t)b0.count);
    dng_wr32(hdr + b0.ifd_off + 2u + b0.count * 12u, 0u);

    DngIfdBuilder be = { hdr, DNG_HEADER_BYTES, EXIF_IFD_OFF, b0.data_off, 0u };
    int32_t exp_n[1] = { (int32_t)anchor->exp_num }, exp_d[1] = { (int32_t)anchor->exp_den };
    int32_t fn_n[1]  = { (int32_t)anchor->fnum_num }, fn_d[1] = { (int32_t)anchor->fnum_den };
    dng_ifd_add_rat   (&be, 0x829Au, 5u, 1u, exp_n, exp_d);
    dng_ifd_add_rat   (&be, 0x829Du, 5u, 1u, fn_n, fn_d);
    dng_ifd_add_inline(&be, 0x8827u, 3u, 1u, anchor->iso & 0xFFFFu);
    dng_ifd_add_inline(&be, 0x9000u, 7u, 4u, 0x31333230u);
    if (anchor->datetime[0])   dng_ifd_add_ascii(&be, 0x9003u, anchor->datetime);
    if (anchor->lens_model[0]) dng_ifd_add_ascii(&be, 0xA434u, anchor->lens_model);

    dng_wr16(hdr + be.ifd_off, (uint16_t)be.count);
    dng_wr32(hdr + be.ifd_off + 2u + be.count * 12u, 0u);
}

/* ========================= Camera FS & Managed Heap I/O ========================= */

static int dng_open_read(const char *path, uint32_t *out_fd, uint32_t *out_rc) {
    fs_parse_fn p_parse = (fs_parse_fn)(uintptr_t)FN_FS_PARSE_PATH;
    fs_open_fn  p_open  = (fs_open_fn)(uintptr_t)FN_FS_OPEN;
    uint32_t drv = 0u, fd = 0u;
    const char *rel = 0;
    uint16_t flg = 0u;
    uint32_t rc = p_parse(path, &drv, &rel, &flg);
    if (rc == 0u) rc = p_open(drv, &fd, rel, FS_MODE_READ);
    if (rc != 0u) { if (out_rc) *out_rc = rc; return 0; }
    *out_fd = fd;
    return 1;
}

static int dng_open_create(const char *path, uint32_t *out_fd, uint32_t *out_rc) {
    fs_parse_fn p_parse = (fs_parse_fn)(uintptr_t)FN_FS_PARSE_PATH;
    fs_open_fn  p_open  = (fs_open_fn)(uintptr_t)FN_FS_OPEN;
    uint32_t drv = 0u, fd = 0u;
    const char *rel = 0;
    uint16_t flg = 0u;
    uint32_t rc = p_parse(path, &drv, &rel, &flg);
    if (rc == 0u) rc = p_open(drv, &fd, rel, FS_MODE_CREAT_EXCL);
    if (rc != 0u) { if (out_rc) *out_rc = rc; return 0; }
    *out_fd = fd;
    return 1;
}

static int dng_seek_set(uint32_t fd, uint32_t off, uint32_t *out_rc) {
    fs_seek_fn p_seek = (fs_seek_fn)(uintptr_t)FN_FS_SEEK;
    uint32_t rc = p_seek(fd, off, 1u);
    if (rc != 0u) { if (out_rc) *out_rc = rc; return 0; }
    return 1;
}

static int dng_read_exact(uint32_t fd, void *buf, uint32_t len, uint32_t *out_rc) {
    fs_read_fn p_read = (fs_read_fn)(uintptr_t)FN_FS_READ;
    uint8_t *dst = (uint8_t *)buf;
    uint32_t rem = len;
    while (rem > 0u) {
        uint32_t chunk = (rem > 262144u) ? 262144u : rem;
        uint32_t va = (uint32_t)(uintptr_t)dst;
        if (s_work_cached && s_api && s_api->dcache_clean_inv)
            s_api->dcache_clean_inv(va, chunk);
        uint32_t stat[2] = { 0u, 0u };
        uint32_t rc = p_read(fd, dst, 0u, chunk, 0u, stat);
        if (s_work_cached) {
            /* Strictly DCIMVAC-only invalidate after DMA RX (NEVER DCCIMVAC!) */
            uint32_t p = va & ~63u;
            uint32_t end = (va + chunk + 63u) & ~63u;
            for (; p < end; p += 64u)
                __asm__ volatile("mcr p15, 0, %0, c7, c6, 1" :: "r"(p) : "memory");
            __asm__ volatile("dsb sy" ::: "memory");
        }
        uint32_t serr = (stat[0] >> 16) & 0xFFFFu;
        uint32_t got  = stat[1];
        if (got > chunk) { if (out_rc) *out_rc = 0xE401u; return 0; }
        if (rc != 0u || (serr != 0u && serr != FS_WARN_EOF)) {
            if (out_rc) *out_rc = rc ? rc : serr;
            return 0;
        }
        if (got == 0u) { if (out_rc) *out_rc = FS_ERR_EOF; return 0; }
        dst += got;
        rem -= got;
    }
    return 1;
}

static int dng_write_exact(uint32_t fd, const void *buf, uint32_t len, uint32_t *out_rc) {
    fs_write_fn p_write = (fs_write_fn)(uintptr_t)FN_FS_WRITE;
    const uint8_t *src = (const uint8_t *)buf;
    uint32_t rem = len;
    while (rem > 0u) {
        uint32_t chunk = (rem > 262144u) ? 262144u : rem;
        if (s_work_cached && s_api && s_api->dcache_clean)
            s_api->dcache_clean((uint32_t)(uintptr_t)src, chunk);
        uint32_t stat[2] = { 0u, 0u };
        uint32_t rc = p_write(fd, src, 0u, chunk, 0u, stat);
        uint32_t serr = (stat[0] >> 16) & 0xFFFFu;
        if (rc != 0u || stat[1] != chunk) {
            if (out_rc) *out_rc = rc ? rc : (serr ? serr : 0xFFFFu);
            return 0;
        }
        src += chunk;
        rem -= chunk;
    }
    return 1;
}

static int dng_close_fd(uint32_t fd, uint32_t *out_rc) {
    fs_close_fn p_close = (fs_close_fn)(uintptr_t)FN_FS_CLOSE;
    uint32_t rc = p_close(fd, 0u);
    if (rc != 0u) { if (out_rc) *out_rc = rc; return 0; }
    return 1;
}

/* ========================= DCIM Scan & Output Path ========================= */

static int dng_cb_find_dcf_folder(const S5FsDirEntry *ent, uint32_t ctx[2]) {
    (void)ctx;
    if (!ent || !(ent->attr & 0x10u)) return 1;
    const char *n = ent->name83;
    if (n[0] >= '0' && n[0] <= '9' && n[1] >= '0' && n[1] <= '9' && n[2] >= '0' && n[2] <= '9') {
        uint32_t num = (uint32_t)(n[0] - '0') * 100u + (uint32_t)(n[1] - '0') * 10u + (uint32_t)(n[2] - '0');
        if (num >= 100u && num >= s_dng_scan.best_folder_num) {
            s_dng_scan.best_folder_num = num;
            dng_strcpy_n(s_dng_scan.best_folder, n, sizeof(s_dng_scan.best_folder));
        }
    }
    return 1;
}

static int dng_is_rw2_name(const char *n) {
    uint32_t len = dng_strlen(n);
    if (len < 5u || len > 12u) return 0;
    const char *e = n + len - 4u;
    return (e[0] == '.' && (e[1] == 'R' || e[1] == 'r') &&
            (e[2] == 'W' || e[2] == 'w') && e[3] == '2') ? 1 : 0;
}

static uint32_t dng_parse_dcf_file_num(const char *n) {
    uint32_t val = 0u;
    for (uint32_t i = 0u; n[i] && n[i] != '.'; ++i)
        if (n[i] >= '0' && n[i] <= '9') val = val * 10u + (uint32_t)(n[i] - '0');
    return val;
}

static int dng_cb_find_latest_rw2(const S5FsDirEntry *ent, uint32_t ctx[2]) {
    (void)ctx;
    if (!ent || (ent->attr & 0x10u)) return 1;
    if (!dng_is_rw2_name(ent->name83)) return 1;
    if (ent->file_size < 1024u * 1024u) return 1;

    uint32_t key = dng_parse_dcf_file_num(ent->name83);
    if (key == 0u) {
        key = ((uint32_t)(ent->m_time[0] & 0x7Fu) << 25) |
              ((uint32_t)(ent->m_time[1] & 0x0Fu) << 21) |
              ((uint32_t)(ent->m_time[2] & 0x1Fu) << 16) |
              ((uint32_t)(ent->m_time[3] & 0x1Fu) << 11) |
              ((uint32_t)(ent->m_time[4] & 0x3Fu) << 5)  |
              ((uint32_t)(ent->m_time[5] >> 1)    & 0x1Fu);
    }

    uint32_t pos = s_dng_scan.top_cnt;
    if (pos < DNG_MAX_FRAMES) {
        s_dng_scan.top_cnt = pos + 1u;
    } else if (key <= s_dng_scan.top_key[DNG_MAX_FRAMES - 1u]) {
        return 1;
    } else {
        pos = DNG_MAX_FRAMES - 1u;
    }
    while (pos > 0u && key > s_dng_scan.top_key[pos - 1u]) {
        s_dng_scan.top_key[pos] = s_dng_scan.top_key[pos - 1u];
        dng_strcpy_n(s_dng_scan.top_name[pos], s_dng_scan.top_name[pos - 1u], 16u);
        pos--;
    }
    s_dng_scan.top_key[pos] = key;
    dng_strcpy_n(s_dng_scan.top_name[pos], ent->name83, 16u);
    return 1;
}

static int dng_scan_latest_rw2s(uint32_t drv_idx, uint32_t want_n, uint32_t *out_rc) {
    s5_memzero(&s_dng_scan, sizeof(s_dng_scan));
    fs_parse_fn       p_parse = (fs_parse_fn)(uintptr_t)FN_FS_PARSE_PATH;
    dng_find_first_fn p_find  = (dng_find_first_fn)(uintptr_t)DNG_FN_FS_FIND_FIRST;
    dng_find_close_fn p_fcls  = (dng_find_close_fn)(uintptr_t)DNG_FN_FS_FIND_CLOSE;

    const char *dcim_full = (drv_idx == 0u) ? "A:\\DCIM" : "B:\\DCIM";
    uint32_t drv = 0u;
    const char *rel = 0;
    uint16_t flg = 0u;
    uint32_t rc = p_parse(dcim_full, &drv, &rel, &flg);
    if (rc != 0u || drv == 0u) { if (out_rc) *out_rc = rc ? rc : 0xA401u; return 0; }

    s5_memzero(&s_dng_ent, sizeof(s_dng_ent));
    S5FsFindQuery q;
    q.path = "\\DCIM"; q.flags = 3u; q.max_cnt = 999u; q.skip = 0u;
    q.filter_cb = (void *)(uintptr_t)dng_cb_find_dcf_folder; q.user_arg = 0u;
    uint32_t hdl = 0u, cnt = 0u, extra = 0u;
    rc = p_find(drv, &q, &hdl, &s_dng_ent, &cnt, 0u, &extra);
    p_fcls(hdl, extra);
    if (rc != 0u && rc != DNG_FS_ERR_NO_MORE) { if (out_rc) *out_rc = rc; return 0; }
    if (s_dng_scan.best_folder[0] == '\0')    { if (out_rc) *out_rc = 0xA404u; return 0; }

    char sub_rel[32];
    dng_strcpy_n(sub_rel, "\\DCIM\\", sizeof(sub_rel));
    uint32_t sl = dng_strlen(sub_rel);
    dng_strcpy_n(sub_rel + sl, s_dng_scan.best_folder, sizeof(sub_rel) - sl);

    q.path = sub_rel; q.flags = 3u; q.max_cnt = 9999u; q.skip = 0u;
    q.filter_cb = (void *)(uintptr_t)dng_cb_find_latest_rw2; q.user_arg = 0u;
    hdl = 0u; cnt = 0u; extra = 0u;
    rc = p_find(drv, &q, &hdl, &s_dng_ent, &cnt, 0u, &extra);
    p_fcls(hdl, extra);
    if (rc != 0u && rc != DNG_FS_ERR_NO_MORE) { if (out_rc) *out_rc = rc; return 0; }
    if (s_dng_scan.top_cnt < want_n) {
        if (out_rc) *out_rc = 0xE000u | (s_dng_scan.top_cnt & 0xFFu);
        return 0;
    }

    for (uint32_t i = 0u; i < want_n; ++i) {
        char *dst = s_dng_in_paths[i];
        dst[0] = (drv_idx == 0u) ? 'A' : 'B';
        dst[1] = ':';
        dng_strcpy_n(dst + 2, sub_rel, 32u);
        uint32_t p = dng_strlen(dst);
        dst[p++] = '\\';
        dng_strcpy_n(dst + p, s_dng_scan.top_name[i], 48u - p);
    }
    return 1;
}

static int dng_pick_output_path(uint32_t drv_idx, char out_path[32], uint16_t *out_idx, uint32_t *out_rc) {
    fs_parse_fn     p_parse = (fs_parse_fn)(uintptr_t)FN_FS_PARSE_PATH;
    dng_fs_mkdir_fn p_mkdir = (dng_fs_mkdir_fn)(uintptr_t)DNG_FN_FS_MKDIR;
    fs_open_fn      p_open  = (fs_open_fn)(uintptr_t)FN_FS_OPEN;
    fs_close_fn     p_close = (fs_close_fn)(uintptr_t)FN_FS_CLOSE;

    const char *root_probe = (drv_idx == 0u) ? "A:\\DNG" : "B:\\DNG";
    uint32_t drv = 0u;
    const char *rel = 0;
    uint16_t flg = 0u;
    uint32_t rc = p_parse(root_probe, &drv, &rel, &flg);
    if (rc != 0u || drv == 0u) { if (out_rc) *out_rc = rc ? rc : 0xA401u; return 0; }

    rc = p_mkdir(drv, "\\DNG", 0u);
    if (rc != 0u && rc != FS_ERR_EXIST) { if (out_rc) *out_rc = rc; return 0; }

    uint32_t start = s_dng_next_idx[drv_idx & 1u];
    if (start < 1u || start > 9999u) start = 1u;
    for (uint32_t n = start; n <= 9999u; ++n) {
        out_path[0]  = (drv_idx == 0u) ? 'A' : 'B';
        out_path[1]  = ':'; out_path[2] = '\\';
        out_path[3]  = 'D'; out_path[4] = 'N'; out_path[5] = 'G'; out_path[6] = '\\';
        out_path[7]  = 'D'; out_path[8] = 'G'; out_path[9] = 'O'; out_path[10] = '0';
        out_path[11] = (char)('0' + (n / 1000u) % 10u);
        out_path[12] = (char)('0' + (n / 100u)  % 10u);
        out_path[13] = (char)('0' + (n / 10u)   % 10u);
        out_path[14] = (char)('0' + (n % 10u));
        out_path[15] = '.'; out_path[16] = 'D'; out_path[17] = 'N'; out_path[18] = 'G';
        out_path[19] = '\0';

        uint32_t pdrv = 0u, fd = 0u;
        const char *prel = 0;
        uint16_t pflg = 0u;
        if (p_parse(out_path, &pdrv, &prel, &pflg) != 0u) continue;
        uint32_t orc = p_open(pdrv, &fd, prel, FS_MODE_READ);
        if (orc == FS_ERR_NOT_FOUND) {
            s_dng_next_idx[drv_idx & 1u] = (uint16_t)((n < 9999u) ? (n + 1u) : 1u);
            if (out_idx) *out_idx = (uint16_t)n;
            return 1;
        }
        if (orc == 0u) p_close(fd, 0u);
    }
    if (out_rc) *out_rc = FS_ERR_EXIST;
    return 0;
}

/* ========================= Multi-Frame Linear Bayer Fusion Pipeline ========================= */

static int dng_fuse_files(uint32_t n_frames, const char *out_path, uint32_t ghost_mode, DngFuseResult *res) {
    s5_memzero(res, sizeof(*res));
    s5_memzero(&s_dng_sc, sizeof(s_dng_sc));
    res->n_frames   = n_frames;
    res->ghost_mode = ghost_mode;

    if (!s_api || !s_api->heap_alloc || !s_api->heap_free || n_frames < 2u || n_frames > DNG_MAX_FRAMES) {
        res->err_stage = DNG_ERR_PARSE;
        res->err_rc    = 0xA401u;
        return 0;
    }

    const uint32_t OFF_HDR   = 0x000000u;
    const uint32_t OFF_IN    = 0x002000u;
    const uint32_t STRIP_CAP = DNG_STRIP_ROWS * DNG_MAX_ROW_BYTES; /* 294,912 B */
    const uint32_t OFF_DEC   = OFF_IN + DNG_MAX_FRAMES * STRIP_CAP; /* 0x0DA000 */
    const uint32_t ROW_CAP   = DNG_MAX_RAW_W * 2u;                  /* 12,288 B */
    const uint32_t OFF_OUT   = OFF_DEC + DNG_MAX_FRAMES * ROW_CAP;  /* 0x0E3000 */
    const uint32_t WORK_SIZE = OFF_OUT + DNG_STRIP_ROWS * ROW_CAP;  /* 1,323,008 B */

    uint8_t *work = (uint8_t *)s_api->heap_alloc(WORK_SIZE, 64u);
    if (!work) {
        res->err_stage = DNG_ERR_DRAM;
        res->err_rc    = 0xB001u;
        return 0;
    }
    uint32_t work_va = (uint32_t)(uintptr_t)work;
    s_work_cached = (work_va >= 0x06000000u && work_va < 0x40000000u) ? 1 : 0;

    int ok = 0;
    uint32_t rc = 0u;

    for (uint32_t i = 0u; i < n_frames; ++i) {
        if (s_dng_abort) { res->err_stage = DNG_ERR_ABORT; goto cleanup; }
        if (!dng_open_read(s_dng_in_paths[i], &s_dng_sc.in_fd[i], &rc)) {
            res->err_stage = DNG_ERR_OPEN_IN; res->err_rc = rc; goto cleanup;
        }
        s_dng_sc.in_open[i] = 1;
        if (!dng_seek_set(s_dng_sc.in_fd[i], 0u, &rc) ||
            !dng_read_exact(s_dng_sc.in_fd[i], work + OFF_HDR, DNG_RW2_HDR_SCAN_BYTES, &rc)) {
            res->err_stage = DNG_ERR_READ; res->err_rc = rc; goto cleanup;
        }
        if (!dng_parse_rw2_header(work + OFF_HDR, DNG_RW2_HDR_SCAN_BYTES, s_dng_in_paths[i], &s_dng_sc.info[i])) {
            res->err_stage = DNG_ERR_PARSE; res->err_rc = 0xE100u + i; goto cleanup;
        }
        if (i > 0u) {
            const DngRw2Info *a = &s_dng_sc.info[0];
            const DngRw2Info *b = &s_dng_sc.info[i];
            if (a->active_w != b->active_w || a->active_h != b->active_h || a->cfa_pattern != b->cfa_pattern) {
                res->err_stage = DNG_ERR_PARSE; res->err_rc = 0xE200u + i; goto cleanup;
            }
        }
        s_dng_sc.order[i] = i;
    }

    for (uint32_t i = 0u; i < n_frames; ++i) {
        for (uint32_t j = i + 1u; j < n_frames; ++j) {
            uint32_t r_ij = dng_nominal_ratio_q12(&s_dng_sc.info[s_dng_sc.order[i]],
                                                  &s_dng_sc.info[s_dng_sc.order[j]]);
            if (r_ij < 4096u) {
                uint32_t tmp = s_dng_sc.order[i];
                s_dng_sc.order[i] = s_dng_sc.order[j];
                s_dng_sc.order[j] = tmp;
            }
        }
    }

    const DngRw2Info *anchor = &s_dng_sc.info[s_dng_sc.order[0]];
    const uint32_t aw = anchor->active_w;
    const uint32_t ah = anchor->active_h;
    res->active_w = aw; res->active_h = ah; res->total_pixels = aw * ah;
    s_dng_sc.ratio_q12[0] = 4096u;
    res->ratio_q12[0]     = 4096u;
    s_dng_progress        = 5u;

    uint8_t  *in_buf0  = work + OFF_IN;
    uint8_t  *in_bufk  = work + OFF_IN + STRIP_CAP;
    uint16_t *dec0_row = (uint16_t *)(void *)(work + OFF_DEC);
    uint16_t *deck_row = (uint16_t *)(void *)(work + OFF_DEC + ROW_CAP);

    for (uint32_t k = 1u; k < n_frames; ++k) {
        if (s_dng_abort) { res->err_stage = DNG_ERR_ABORT; goto cleanup; }
        uint32_t idx0 = s_dng_sc.order[0], idxk = s_dng_sc.order[k];
        const DngRw2Info *fk = &s_dng_sc.info[idxk];
        uint32_t nom_q12 = dng_nominal_ratio_q12(anchor, fk);
        uint32_t lo_q12  = (nom_q12 * 2u) / 5u;
        uint32_t hi_q12  = (nom_q12 * 5u) / 2u;
        if (lo_q12 < 1024u) lo_q12 = 1024u;

        uint32_t span0 = (anchor->white_level > anchor->bl[1]) ? (anchor->white_level - anchor->bl[1]) : 15000u;
        uint32_t spank = (fk->white_level     > fk->bl[1])     ? (fk->white_level     - fk->bl[1])     : 15000u;
        uint32_t max0  = (span0 * 75u) / 100u;
        uint32_t maxk  = (spank * 75u) / 100u;
        uint32_t min0  = (anchor->bps == 14u) ? 96u : 24u;
        uint32_t mink  = (fk->bps == 14u)     ? 192u : 48u;

        uint64_t sum0 = 0u, sumk = 0u;
        uint32_t matched = 0u;
        uint32_t step = ah / DNG_CALIB_ROWS;
        if (step < 2u) step = 2u;
        step &= ~1u;

        for (uint32_t s = 0u; s < DNG_CALIB_ROWS; ++s) {
            uint32_t ry = s * step + (step >> 1);
            if (ry >= ah) break;
            uint32_t off0 = anchor->raw_off + (anchor->crop_top + ry) * anchor->row_bytes;
            uint32_t offk = fk->raw_off     + (fk->crop_top     + ry) * fk->row_bytes;
            if (!dng_seek_set(s_dng_sc.in_fd[idx0], off0, &rc) ||
                !dng_read_exact(s_dng_sc.in_fd[idx0], in_buf0, anchor->row_bytes, &rc) ||
                !dng_seek_set(s_dng_sc.in_fd[idxk], offk, &rc) ||
                !dng_read_exact(s_dng_sc.in_fd[idxk], in_bufk, fk->row_bytes, &rc)) {
                res->err_stage = DNG_ERR_READ; res->err_rc = rc; goto cleanup;
            }
            dng_decode_row(anchor, in_buf0, dec0_row);
            dng_decode_row(fk,     in_bufk, deck_row);
            const uint16_t *p0 = dec0_row + anchor->crop_left;
            const uint16_t *pk = deck_row + fk->crop_left;

            uint32_t bl0_e, bl0_o, blk_e, blk_o;
            dng_row_black_levels(anchor, ry, &bl0_e, &bl0_o);
            dng_row_black_levels(fk,     ry, &blk_e, &blk_o);

            for (uint32_t x = 0u; x < aw; x += 2u) {
                for (uint32_t c = 0u; c < 2u; ++c) {
                    uint32_t bl0 = c ? bl0_o : bl0_e;
                    uint32_t blk = c ? blk_o : blk_e;
                    uint32_t v0  = (p0[x + c] > bl0) ? ((uint32_t)p0[x + c] - bl0) : 0u;
                    uint32_t vk  = (pk[x + c] > blk) ? ((uint32_t)pk[x + c] - blk) : 0u;
                    if (v0 >= min0 && v0 <= max0 && vk >= mink && vk <= maxk) {
                        uint32_t pr = (vk << 12) / v0;
                        if (pr >= lo_q12 && pr <= hi_q12) {
                            sum0 += v0; sumk += vk; matched++;
                        }
                    }
                }
            }
        }

        uint32_t cal_q12 = nom_q12;
        if (matched >= 1024u && sum0 > 0u) {
            uint64_t q = dng_udiv64((sumk << 12) + (sum0 >> 1), sum0);
            if (q >= 4096u && q <= 262144u) cal_q12 = (uint32_t)q;
        }
        if (cal_q12 < 4096u) cal_q12 = 4096u;
        s_dng_sc.ratio_q12[k] = cal_q12;
        res->ratio_q12[k]     = cal_q12;
    }

    int32_t ev_total_milli = dng_log2_q12_milli(s_dng_sc.ratio_q12[n_frames - 1u]);
    res->ev_span_x10 = (ev_total_milli > 0) ? (uint32_t)((ev_total_milli + 50) / 100) : 0u;
    int32_t baseline_ev_milli = (n_frames == 3u)
                                ? dng_log2_q12_milli(s_dng_sc.ratio_q12[1])
                                : (ev_total_milli / 2);
    s_dng_progress = 10u;

    if (!dng_open_create(out_path, &s_dng_sc.out_fd, &rc)) {
        res->err_stage = DNG_ERR_OPEN_OUT; res->err_rc = rc; goto cleanup;
    }
    s_dng_sc.out_open = 1;

    dng_build_header(work + OFF_HDR, anchor, baseline_ev_milli);
    if (!dng_seek_set(s_dng_sc.out_fd, 0u, &rc) ||
        !dng_write_exact(s_dng_sc.out_fd, work + OFF_HDR, DNG_HEADER_BYTES, &rc)) {
        res->err_stage = DNG_ERR_WRITE; res->err_rc = rc; goto cleanup;
    }

    uint32_t span0 = (anchor->white_level > anchor->bl[1]) ? (anchor->white_level - anchor->bl[1]) : 15826u;
    uint32_t scale0_q14 = (uint32_t)dng_udiv64((65535ULL << 14) + (span0 >> 1), (uint64_t)span0);

    uint32_t scale_k_q14[DNG_MAX_FRAMES], knee_hi_k[DNG_MAX_FRAMES], inv_knee_k[DNG_MAX_FRAMES];
    scale_k_q14[0] = scale0_q14; knee_hi_k[0] = span0; inv_knee_k[0] = 0u;
    for (uint32_t k = 1u; k < n_frames; ++k) {
        const DngRw2Info *fk = &s_dng_sc.info[s_dng_sc.order[k]];
        uint32_t spank = (fk->white_level > fk->bl[1]) ? (fk->white_level - fk->bl[1]) : 15826u;
        uint32_t klo   = (spank * 65u) / 100u;
        uint32_t khi   = (spank * 85u) / 100u;
        uint32_t kspan = (khi > klo) ? (khi - klo) : 1u;
        scale_k_q14[k] = (uint32_t)dng_udiv64(((uint64_t)scale0_q14 << 12) + (s_dng_sc.ratio_q12[k] >> 1),
                                              (uint64_t)s_dng_sc.ratio_q12[k]);
        knee_hi_k[k]   = khi;
        inv_knee_k[k]  = (256u << 16) / kspan;
    }

    uint32_t ghost_base  = (ghost_mode == DNG_GHOST_STRONG) ? 200u : ((ghost_mode == DNG_GHOST_STD) ? 360u : 0u);
    uint32_t ghost_shift = (ghost_mode == DNG_GHOST_STRONG) ? 5u : 4u;

    for (uint32_t i = 0u; i < n_frames; ++i) {
        uint32_t idx = s_dng_sc.order[i];
        uint32_t start_off = s_dng_sc.info[idx].raw_off +
                             s_dng_sc.info[idx].crop_top * s_dng_sc.info[idx].row_bytes;
        if (!dng_seek_set(s_dng_sc.in_fd[idx], start_off, &rc)) {
            res->err_stage = DNG_ERR_READ; res->err_rc = rc; goto cleanup;
        }
    }

    uint16_t *out_strip = (uint16_t *)(void *)(work + OFF_OUT);
    uint32_t  strip_idx = 0u;
    dng_tslp_tsk_fn p_tslp = (dng_tslp_tsk_fn)(uintptr_t)FN_TSLP_TSK;

    for (uint32_t y = 0u; y < ah; y += DNG_STRIP_ROWS) {
        if (s_dng_abort) { res->err_stage = DNG_ERR_ABORT; goto cleanup; }
        uint32_t rows = ah - y;
        if (rows > DNG_STRIP_ROWS) rows = DNG_STRIP_ROWS;

        for (uint32_t k = 0u; k < n_frames; ++k) {
            uint32_t idx = s_dng_sc.order[k];
            uint8_t *dst_in = work + OFF_IN + k * STRIP_CAP;
            uint32_t rbytes = rows * s_dng_sc.info[idx].row_bytes;
            if (!dng_read_exact(s_dng_sc.in_fd[idx], dst_in, rbytes, &rc)) {
                res->err_stage = DNG_ERR_READ; res->err_rc = rc; goto cleanup;
            }
        }

        for (uint32_t r = 0u; r < rows; ++r) {
            uint32_t ry = y + r;
            const uint8_t *src0 = work + OFF_IN + r * anchor->row_bytes;
            dng_decode_row(anchor, src0, dec0_row);
            uint32_t bl0_e, bl0_o;
            dng_row_black_levels(anchor, ry, &bl0_e, &bl0_o);
            dng_scale_anchor_row_neon(dec0_row + anchor->crop_left, out_strip + r * aw, aw,
                                      bl0_e, bl0_o, scale0_q14);
        }

        for (uint32_t k = 1u; k < n_frames; ++k) {
            uint32_t idxk = s_dng_sc.order[k];
            const DngRw2Info *fk = &s_dng_sc.info[idxk];
            const uint8_t *strip_k = work + OFF_IN + k * STRIP_CAP;
            uint32_t blk0_e, blk0_o, blk1_e, blk1_o;
            dng_row_black_levels(fk, y + 0u, &blk0_e, &blk0_o);
            dng_row_black_levels(fk, y + 1u, &blk1_e, &blk1_o);
            uint32_t params[9] = {
                blk0_e, blk0_o, blk1_e, blk1_o,
                scale_k_q14[k], knee_hi_k[k], inv_knee_k[k],
                ghost_base, ghost_shift
            };
            for (uint32_t r = 0u; r + 1u < rows; r += 2u) {
                dng_decode_row(fk, strip_k + (r + 0u) * fk->row_bytes, dec0_row);
                dng_decode_row(fk, strip_k + (r + 1u) * fk->row_bytes, deck_row);
                dng_fuse_pair_neon(out_strip + (r + 0u) * aw,
                                   out_strip + (r + 1u) * aw,
                                   dec0_row + fk->crop_left,
                                   deck_row + fk->crop_left,
                                   aw, params, &res->ghost_pixels);
            }
        }

        if (!dng_write_exact(s_dng_sc.out_fd, out_strip, rows * aw * 2u, &rc)) {
            res->err_stage = DNG_ERR_WRITE; res->err_rc = rc; goto cleanup;
        }

        strip_idx++;
        uint32_t pct = 10u + ((y + rows) * 88u) / ah;
        s_dng_progress = (uint8_t)(pct > 98u ? 98u : pct);
        if ((strip_idx & 3u) == 0u)
            (void)p_tslp(1);
    }

    s_dng_sc.out_open = 0;
    if (!dng_close_fd(s_dng_sc.out_fd, &rc)) {
        res->err_stage = DNG_ERR_CLOSE; res->err_rc = rc; goto cleanup;
    }
    s_dng_progress = 100u;
    ok = 1;

cleanup:
    if (s_dng_sc.out_open) {
        uint32_t dummy = 0u;
        (void)dng_close_fd(s_dng_sc.out_fd, &dummy);
        s_dng_sc.out_open = 0;
    }
    for (uint32_t i = 0u; i < n_frames; ++i) {
        if (s_dng_sc.in_open[i]) {
            uint32_t dummy = 0u;
            (void)dng_close_fd(s_dng_sc.in_fd[i], &dummy);
            s_dng_sc.in_open[i] = 0;
        }
    }
    s_api->heap_free(work);
    return ok;
}

/* ========================= Transient RTOS Worker Management ========================= */

static void dng_worker_entry(uint32_t stacd) {
    uint32_t drv_idx    = (stacd >> 0) & 1u;
    uint32_t want_n     = ((stacd >> 1) & 1u) ? 3u : 2u;
    uint32_t ghost_mode = (stacd >> 2) & 3u;
    uint32_t t0         = s5_mmio_rd32(VA_RTOS_TICK_MS);

    uint32_t err_stage = DNG_ERR_NONE;
    uint32_t err_rc    = 0u;
    uint16_t out_idx   = 0u;
    s5_memzero(&s_dng_res, sizeof(s_dng_res));

    dng_wp_check_fn p_wp = (dng_wp_check_fn)(uintptr_t)DNG_FN_WP_CHECK;
    if (p_wp((int32_t)drv_idx) == 1u) {
        err_stage = DNG_ERR_OPEN_OUT; err_rc = 0xA601u;
        goto finish;
    }
    if (!dng_scan_latest_rw2s(drv_idx, want_n, &err_rc)) {
        err_stage = DNG_ERR_SCAN;
        goto finish;
    }
    if (!dng_pick_output_path(drv_idx, s_dng_out_path, &out_idx, &err_rc)) {
        err_stage = DNG_ERR_MKDIR;
        goto finish;
    }

    if (!dng_fuse_files(want_n, s_dng_out_path, ghost_mode, &s_dng_res)) {
        err_stage = s_dng_res.err_stage ? s_dng_res.err_stage : DNG_ERR_WRITE;
        err_rc    = s_dng_res.err_rc;
        if (err_stage == DNG_ERR_WRITE || err_stage == DNG_ERR_READ ||
            err_stage == DNG_ERR_ABORT || err_stage == DNG_ERR_CLOSE) {
            fs_parse_fn p_parse = (fs_parse_fn)(uintptr_t)FN_FS_PARSE_PATH;
            dng_fs_unlink_fn p_unlk = (dng_fs_unlink_fn)(uintptr_t)DNG_FN_FS_UNLINK;
            uint32_t pdrv = 0u; const char *prel = 0; uint16_t pflg = 0u;
            if (p_parse(s_dng_out_path, &pdrv, &prel, &pflg) == 0u && pdrv != 0u)
                (void)p_unlk(pdrv, prel, 1u, 1u, 0u);
        }
    }

finish:
    s_dng_dt_ms     = s5_mmio_rd32(VA_RTOS_TICK_MS) - t0;
    s_dng_err_stage = (uint8_t)err_stage;
    s_dng_err_rc    = err_rc;
    s_dng_ev_x10    = (uint16_t)s_dng_res.ev_span_x10;
    s_dng_out_idx   = out_idx;
    if (err_stage == DNG_ERR_NONE) {
        s_dng_progress = 100u;
        s_dng_state    = DNG_ST_OK;
    } else {
        s_dng_state    = DNG_ST_ERR;
    }
    __asm__ volatile("dmb ish" ::: "memory");
    s_dng_running = 0u;
}

static int dng_worker_is_dormant(const volatile uint32_t *tcb) {
    if (!tcb) return 1;
    uint32_t tskstat = tcb[1];
    uint32_t tx_st   = tcb[15];
    uint32_t tx_susp = tcb[27];
    if (tskstat != 0x10u || (tx_st != 1u && tx_st != 2u) || tx_susp != 0u)
        return 0;
    const volatile uint32_t *cur  = (const volatile uint32_t *)(uintptr_t)0x00020040u;
    const volatile uint32_t *exec = (const volatile uint32_t *)(uintptr_t)0x0002004Cu;
    uint32_t va = (uint32_t)(uintptr_t)tcb;
    for (uint32_t c = 0u; c < 3u; ++c) {
        if (cur[c] == va || exec[c] == va) return 0;
    }
    return 1;
}

static int dng_ensure_worker_task(void) {
    if (s_worker_ready) return 1;
    uint32_t max_tid = s5_mmio_rd32(VA_RTOS_MAX_TID);
    if (max_tid < 24u || max_tid > 2048u)
        return 0;

    void *const volatile *tcb_tbl = (void *const volatile *)(uintptr_t)VA_RTOS_TCB_TBL;
    uint32_t entry_va = ((uint32_t)(uintptr_t)dng_worker_entry) | 1u;
    uint32_t stk_va   = (uint32_t)(uintptr_t)s_dng_worker_stk;

    /* Stay strictly below lut17.s5p's top-down scan (max_tid, max_tid-1) */
    int32_t start_tid = (max_tid >= 294u) ? 290 : (int32_t)(max_tid - 4u);
    int32_t free_tid  = 0;

    for (int32_t tid = start_tid; tid >= 16; --tid) {
        const volatile uint32_t *ex = (const volatile uint32_t *)tcb_tbl[tid - 1];
        if (ex != 0) {
            if (dng_worker_is_dormant(ex) &&
                ex[6] == entry_va && ex[11] == stk_va && ex[12] == sizeof(s_dng_worker_stk)) {
                s_worker_tid   = tid;
                s_worker_tcb   = ex;
                s_worker_ready = 1u;
                return 1;
            }
            continue;
        }
        if (free_tid == 0)
            free_tid = tid;
    }
    if (free_tid == 0)
        return 0;

    DngCtsk ct;
    ct.tskatr  = 0u;
    ct.exinf   = 0u;
    ct.task    = (void *)(uintptr_t)entry_va;
    ct.itskpri = DNG_WORKER_PRI;
    ct.stksz   = sizeof(s_dng_worker_stk);
    ct.stk     = (void *)(uintptr_t)stk_va;

    dng_cre_tsk_fn p_cre = (dng_cre_tsk_fn)(uintptr_t)FN_CRE_TSK;
    if (p_cre(free_tid, &ct) != 0)
        return 0;
    s_worker_tid   = free_tid;
    s_worker_tcb   = (const volatile uint32_t *)tcb_tbl[free_tid - 1];
    s_worker_ready = 1u;
    return 1;
}

/* ========================= Compact Live View Corner Badge HUD ========================= */

static inline uint8_t dgo_rd8(uint32_t va) {
    return *(const volatile uint8_t *)(uintptr_t)va;
}

static int dgo_is_clean_live_view(void) {
    if (s_api && s_api->ui_is_open && s_api->ui_is_open()) return 0;
    if (dgo_rd8(VA_VA_MODE_U8) == 2u) return 0;
    if (s5_mmio_rd16(VA_OSD_SCREEN_ID) != 0x1001u) return 0;
    if (dgo_rd8(VA_OSD_STATE_BASE + 0u) != 0u ||
        dgo_rd8(VA_OSD_STATE_BASE + 1u) != 0u ||
        dgo_rd8(VA_OSD_STATE_BASE + 2u) != 0u) return 0;
    if (s5_mmio_rd16(VA_OSD_STATE_BASE + 4u) != 0u) return 0;
    if (dgo_rd8(VA_OSD_STATE_BASE + 0x43u) != 0u ||
        dgo_rd8(VA_OSD_STATE_BASE + 0x44u) != 0u) return 0;
    return 1;
}

static void dgo_hud_render(void *ctx, int32_t vp_w, int32_t vp_h) {
    (void)ctx;
    if (s_deinited || !s_api || !s_api->gfx_fill_rrect || !s_api->gfx_draw_text)
        return;
    if (!dgo_is_clean_live_view())
        return;

    int show_iso = (s_hud_badge != 0 || s_diso_mode != DISO_MODE_AUTO) ? 1 : 0;
    int show_dng = (s_dng_state == DNG_ST_RUNNING) ? 1 : 0;
    if (!show_iso && !show_dng)
        return;

    int32_t vid_h = (vp_w * 9) / 16;
    if (vid_h > vp_h) vid_h = vp_h;
    int32_t vid_y0 = (vp_h - vid_h) / 2;
    int32_t cur_y  = vid_y0 + 8;

    if (show_iso) {
        uint8_t circ = dgo_rd8(DISO_ADDR_ACT_CIRC_U8) ? 1u : 0u;
        const char *txt = circ ? "HCG" : "LCG";
        uint8_t cid  = circ ? S5_UI_COL_AMBER : S5_UI_COL_GREEN;
        uint32_t acc = circ ? RGBA_AMBER : RGBA_GREEN;
        if (s_diso_mode == DISO_MODE_LOW)       { txt = "LOW*";  cid = S5_UI_COL_CYAN;  acc = RGBA_CYAN;  }
        else if (s_diso_mode == DISO_MODE_HIGH) { txt = "HIGH*"; cid = S5_UI_COL_AMBER; acc = RGBA_AMBER; }

        int32_t tw = s_api->gfx_measure_text ? s_api->gfx_measure_text(1u, txt) : 0;
        if (tw <= 0) tw = (int32_t)dng_strlen(txt) * 12;
        int32_t bw = tw + 24;
        int32_t bh = 30;
        int32_t bx = vp_w - bw - 18;

        s_api->gfx_fill_rrect(bx, cur_y, bw, bh, 4, RGBA_PILL_BG);
        s_api->gfx_fill_rrect(bx, cur_y, 4, bh, 2, acc);
        s_api->gfx_fill_rrect(bx - 1, cur_y - 1, bw + 2, 1, 0, RGBA_PILL_BD);
        s_api->gfx_fill_rrect(bx - 1, cur_y + bh, bw + 2, 1, 0, RGBA_PILL_BD);
        s_api->gfx_draw_text(bx + 12, cur_y + 6, 1u, cid, txt);
        cur_y += bh + 8;
    }

    if (show_dng) {
        char s[16];
        uint32_t pos = 0u;
        uint32_t pct = (s_dng_progress <= 100u) ? (uint32_t)s_dng_progress : 100u;
        s5_str_append(s, &pos, sizeof(s), "DNG ");
        s5_str_append_u32(s, &pos, sizeof(s), pct);
        s5_str_append_ch(s, &pos, sizeof(s), '%');

        int32_t bw = 136;
        int32_t bh = 30;
        int32_t bx = vp_w - bw - 18;
        s_api->gfx_fill_rrect(bx, cur_y, bw, bh, 4, RGBA_PILL_BG);
        int32_t fw = (bw * (int32_t)pct) / 100;
        if (fw > 0)
            s_api->gfx_fill_rrect(bx, cur_y + bh - 4, fw, 4, 0, RGBA_GREEN);
        s_api->gfx_draw_text(bx + 12, cur_y + 5, 1u, S5_UI_COL_WHITE, s);
    }
}

/* ========================= Lifecycle & Luminol UI Callbacks ========================= */

static void dgo_sync_hud(void) {
    if (!s_api || s_hud_handle < 0) return;
    int vis = (!s_deinited && (s_hud_badge || s_diso_mode != DISO_MODE_AUTO || s_dng_state == DNG_ST_RUNNING)) ? 1 : 0;
    (void)s_api->ui_set_hud_visible(s_hud_handle, vis);
}

static void dgo_on_deinit(void) {
    s_deinited  = 1u;
    s_dng_abort = 1u;
    __asm__ volatile("dmb ish" ::: "memory");

    /* Pure-RAM Dual ISO restore */
    diso_restore_stock();

    /* Boundedly drain transient DNG worker to full kernel dormancy */
    if (s_worker_ready) {
        dng_tslp_tsk_fn p_tslp = (dng_tslp_tsk_fn)(uintptr_t)FN_TSLP_TSK;
        for (uint32_t i = 0u; i < 400u; ++i) {
            if (!s_dng_running && dng_worker_is_dormant(s_worker_tcb))
                break;
            (void)p_tslp(5);
        }
        s_dng_running = 0u;
    }
}

static int32_t dgo_get_i32(void *ctx) {
    return *(int32_t *)ctx;
}

static void dgo_set_diso(void *ctx, int32_t v) {
    (void)ctx;
    if (v < 0) v = 0;
    if (v >= (int32_t)DISO_MODE_COUNT) v = (int32_t)(DISO_MODE_COUNT - 1u);
    diso_apply_mode(v);
    dgo_sync_hud();
    if (s_api && s_api->ui_is_open && s_api->ui_is_open())
        s_api->ui_invalidate();
}

static void dgo_set_badge(void *ctx, int32_t v) {
    *(int32_t *)ctx = v ? 1 : 0;
    dgo_sync_hud();
}

static void dgo_set_enum(void *ctx, int32_t v) {
    if (v < 0) v = 0;
    *(int32_t *)ctx = v;
}

static void dgo_fmt_live_iso(void *ctx, char *buf, uint32_t cap) {
    (void)ctx;
    uint32_t pos = 0u;
    if (!buf || cap < 8u) return;
    buf[0] = '\0';

    uint8_t circ = dgo_rd8(DISO_ADDR_ACT_CIRC_U8) ? 1u : 0u;
    uint8_t ov   = (uint8_t)(dgo_rd8(DISO_ADDR_REC_MODE_U8) >> 4);
    uint32_t iso = s5_mmio_rd32(DISO_ADDR_REC_ISO_U32);
    if (iso < 25u || iso > 409600u) iso = s5_mmio_rd32(DISO_ADDR_MON_ISO_U32);
    if (iso < 25u || iso > 409600u) iso = 0u;

    s5_str_append(buf, &pos, cap, circ ? "HCG" : "LCG");
    if (ov == 1u)      s5_str_append(buf, &pos, cap, "*L");
    else if (ov == 2u) s5_str_append(buf, &pos, cap, "*H");
    if (iso > 0u) {
        s5_str_append(buf, &pos, cap, " ISO ");
        s5_str_append_u32(buf, &pos, cap, iso);
    }
}

static void dgo_fmt_dng_status(void *ctx, char *buf, uint32_t cap) {
    (void)ctx;
    static const char STG_CH[14] = "UBSIPMDORWCAT";
    uint32_t pos = 0u;
    if (!buf || cap < 8u) return;
    buf[0] = '\0';

    if (s_dng_state == DNG_ST_RUNNING) {
        s5_str_append(buf, &pos, cap, "合成中 ");
        s5_str_append_u32(buf, &pos, cap, s_dng_progress);
        s5_str_append_ch(buf, &pos, cap, '%');
        return;
    }
    if (s_dng_state == DNG_ST_OK) {
        s5_str_append(buf, &pos, cap, "OK DGO0");
        uint32_t idx = s_dng_out_idx;
        s5_str_append_ch(buf, &pos, cap, (char)('0' + (idx / 1000u) % 10u));
        s5_str_append_ch(buf, &pos, cap, (char)('0' + (idx / 100u)  % 10u));
        s5_str_append_ch(buf, &pos, cap, (char)('0' + (idx / 10u)   % 10u));
        s5_str_append_ch(buf, &pos, cap, (char)('0' + (idx % 10u)));
        s5_str_append(buf, &pos, cap, " +");
        s5_str_append_u32(buf, &pos, cap, s_dng_ev_x10 / 10u);
        s5_str_append_ch(buf, &pos, cap, '.');
        s5_str_append_u32(buf, &pos, cap, s_dng_ev_x10 % 10u);
        s5_str_append(buf, &pos, cap, "EV");
        return;
    }
    if (s_dng_state == DNG_ST_ERR) {
        uint32_t stg = (s_dng_err_stage <= 12u) ? (uint32_t)s_dng_err_stage : 0u;
        s5_str_append(buf, &pos, cap, "失败 ");
        s5_str_append_ch(buf, &pos, cap, STG_CH[stg]);
        s5_str_append(buf, &pos, cap, ":0x");
        s5_str_append_hex16(buf, &pos, cap, (uint16_t)(s_dng_err_rc & 0xFFFFu));
        return;
    }
    s5_str_append(buf, &pos, cap, "就绪 (拍2/3张RW2后合成)");
}

static void dgo_act_start_fusion(void *ctx) {
    (void)ctx;
    if (!s_api) return;
    if (s_dng_running || s_dng_state == DNG_ST_RUNNING) {
        s_api->ui_toast("DNG正在后台合成中，请稍候", 1400u);
        return;
    }
    if (!dng_ensure_worker_task()) {
        s_dng_state     = DNG_ST_ERR;
        s_dng_err_stage = DNG_ERR_TASK;
        s_dng_err_rc    = 0xE901u;
        s_api->ui_toast("后台任务创建失败 (非RTOS环境)", 1600u);
        s_api->ui_invalidate();
        return;
    }
    if (!dng_worker_is_dormant(s_worker_tcb)) {
        s_dng_state     = DNG_ST_ERR;
        s_dng_err_stage = DNG_ERR_BUSY;
        s_dng_err_rc    = 0xE902u;
        s_api->ui_toast("上次任务尚未退出，请重试", 1400u);
        s_api->ui_invalidate();
        return;
    }

    uint32_t stacd = ((uint32_t)(s_slot_opt & 1) << 0) |
                     ((uint32_t)(s_frame_opt & 1) << 1) |
                     ((uint32_t)(s_ghost_mode & 3) << 2);
    s_dng_abort     = 0u;
    s_dng_running   = 1u;
    s_dng_state     = DNG_ST_RUNNING;
    s_dng_progress  = 1u;
    s_dng_err_stage = DNG_ERR_NONE;
    s_dng_err_rc    = 0u;
    __asm__ volatile("dmb ish" ::: "memory");

    dng_sta_tsk_fn p_sta = (dng_sta_tsk_fn)(uintptr_t)FN_STA_TSK;
    int32_t src = p_sta(s_worker_tid, stacd);
    if (src != 0) {
        s_dng_running   = 0u;
        s_dng_state     = DNG_ST_ERR;
        s_dng_err_stage = DNG_ERR_TASK;
        s_dng_err_rc    = (uint32_t)src;
        s_api->ui_toast("DNG任务启动失败", 1500u);
    } else {
        dgo_sync_hud();
        s_api->ui_toast("已启动后台16-bit DNG合成", 1500u);
    }
    s_api->ui_invalidate();
}

/* ========================= Plugin Entrypoint ========================= */

__attribute__((section(".text.s5_plugin_init")))
int s5_plugin_init(const S5CoreApi *api) {
    if (!api || api->abi_major != S5_PLUGIN_ABI_MAJOR)
        return -1;
    s_api            = api;
    s_deinited       = 0u;
    s_dgo_lock       = 0u;
    s_diso_mode      = DISO_MODE_AUTO;
    s_hud_badge      = 1;
    s_frame_opt      = 0;
    s_slot_opt       = 0;
    s_ghost_mode     = DNG_GHOST_STD;
    s_diso_saved     = 0u;
    s_dng_running    = 0u;
    s_dng_abort      = 0u;
    s_dng_state      = DNG_ST_IDLE;
    s_dng_progress   = 0u;
    s_dng_err_stage  = DNG_ERR_NONE;
    s_dng_err_rc     = 0u;
    s_worker_tid     = 0;
    s_worker_ready   = 0u;
    s_worker_tcb     = 0;
    s_hud_handle     = S5_UI_INVALID_HANDLE;

    if (api->struct_size >= (uint32_t)(offsetof(S5CoreApi, register_deinit) + sizeof(api->register_deinit)) &&
        api->register_deinit) {
        (void)api->register_deinit(dgo_on_deinit);
    }

    static const S5UiHudSpec hud_spec = {
        .plugin_fourcc = FOURCC_DGO1,
        .name          = "Quasi-DGO Badge",
        .refresh_ms    = 500u,
        .ctx           = 0,
        .on_render     = dgo_hud_render,
        .on_key        = 0,
    };
    s_hud_handle = api->ui_register_hud(&hud_spec);
    dgo_sync_hud();

    S5UiHandle l1 = api->ui_add_l1_tab("准DGO", FOURCC_DGO1);
    if (l1 < 0) return -10;

    static const S5UiItemSpec items[8] = {
        {
            .plugin_fourcc = FOURCC_DGO1, .item_id = 1u, .kind = S5_UI_ENUM,
            .flags = S5_UI_FLAG_PERSIST | S5_UI_FLAG_HIGHLIGHT_ON,
            .label = "双原生ISO锁定",
            .enum_labels = DISO_LABELS, .enum_count = DISO_MODE_COUNT,
            .ctx = &s_diso_mode, .get_val = dgo_get_i32, .set_val = dgo_set_diso,
        },
        {
            .plugin_fourcc = FOURCC_DGO1, .item_id = 2u, .kind = S5_UI_INFO,
            .flags = S5_UI_FLAG_HIGHLIGHT_ON | S5_UI_FLAG_LIVE,
            .refresh_ms = 250u,
            .label = "实时增益与ISO",
            .format_val = dgo_fmt_live_iso,
        },
        {
            .plugin_fourcc = FOURCC_DGO1, .item_id = 3u, .kind = S5_UI_TOGGLE,
            .flags = S5_UI_FLAG_PERSIST | S5_UI_FLAG_HIGHLIGHT_ON,
            .label = "取景器增益角标",
            .ctx = &s_hud_badge, .get_val = dgo_get_i32, .set_val = dgo_set_badge,
        },
        {
            .plugin_fourcc = FOURCC_DGO1, .item_id = 4u, .kind = S5_UI_ENUM,
            .flags = S5_UI_FLAG_PERSIST,
            .label = "DNG融合帧数",
            .enum_labels = FRAME_LABELS, .enum_count = 2u,
            .ctx = &s_frame_opt, .get_val = dgo_get_i32, .set_val = dgo_set_enum,
        },
        {
            .plugin_fourcc = FOURCC_DGO1, .item_id = 5u, .kind = S5_UI_ENUM,
            .flags = S5_UI_FLAG_PERSIST,
            .label = "DNG素材卡槽",
            .enum_labels = SLOT_LABELS, .enum_count = 2u,
            .ctx = &s_slot_opt, .get_val = dgo_get_i32, .set_val = dgo_set_enum,
        },
        {
            .plugin_fourcc = FOURCC_DGO1, .item_id = 6u, .kind = S5_UI_ENUM,
            .flags = S5_UI_FLAG_PERSIST,
            .label = "运动去鬼影",
            .enum_labels = GHOST_LABELS, .enum_count = DNG_GHOST_COUNT,
            .ctx = &s_ghost_mode, .get_val = dgo_get_i32, .set_val = dgo_set_enum,
        },
        {
            .plugin_fourcc = FOURCC_DGO1, .item_id = 7u, .kind = S5_UI_ACTION,
            .label = "立即合成16-bit DNG",
            .on_action = dgo_act_start_fusion,
        },
        {
            .plugin_fourcc = FOURCC_DGO1, .item_id = 8u, .kind = S5_UI_INFO,
            .flags = S5_UI_FLAG_HIGHLIGHT_ON | S5_UI_FLAG_LIVE,
            .refresh_ms = 250u,
            .label = "DNG合成状态",
            .format_val = dgo_fmt_dng_status,
        },
    };
    for (uint32_t i = 0u; i < 8u; ++i) {
        if (api->ui_register_item(l1, &items[i]) < 0)
            return -11;
    }

    api->trace_push('D');
    api->log_str("[dgo] Dual Native ISO + NEON 16-bit Linear DNG plugin ready\n");
    return 0;
}
