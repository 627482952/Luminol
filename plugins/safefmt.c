/* Safe SD Card Format (DCIM-Only) Plugin: safefmt.s5p (strict FAT32 8.3)
 *
 * Intercepts stock Card Format worker callsite 0x063EAE94 (BL 0x063EACFA) via
 * Luminol's Chained Dynamic Hook Engine (ZERO NAND reflash, ZERO static patching).
 *
 * Disassembly-verified MC801 V2.90 stack & static BSS proof (03_program.bin):
 *   - Format worker tasks (0x063EAF47, pri 0x72, TIDs 0x103/0x104/0x105 @
 *     0x063B978E..0x063B9906) and FS IPC worker tasks (0x063EAFA7, pri 0x63,
 *     TIDs 0xF7/0xF8/0xF9 @ 0x063B93CA..0x063B9518) all have stksz = 0x5000 (20,480 B).
 *   - Stock FS_RMTREE (0x065D3DCA) uses 544 B (sub sp, #0x1fc + 9 regs),
 *     0x063E4E2A uses 112 B, and recursive walker 0x063E9BE8 uses 192 B per level.
 *   - CRITICAL stock bug discovered in 0x063E9BE8 (0x063E9C14..0x063E9CD0):
 *     0x063E9BE8 indexes a static BSS path table at
 *       0x08C95AF0 + slot * 2880 + depth * 576  (ONLY 5 levels/slot: depth 0..4)
 *     with ZERO upper-bound check on depth! Recursing to depth >= 5 overflows into
 *     the next slot's buffer (and on Slot 2 smashes g_drv_handles[0..2] @ 0x08C97CB0).
 *   - Mitigation implemented below:
 *     Before invoking FS_RMTREE on \DCIM, sf_prune_deep_dcim() runs a zero-recursion
 *     iterative DFS pre-scan using a static BSS stack and stock FS_FIND_FIRST
 *     (0x065D3C72) / FS_FIND_CLOSE (0x065D3D62). Any subtree below safe depth 3 is
 *     iteratively deleted bottom-up via FS_UNLINK (0x065D3984) + FS_RMDIR (0x065D3B84).
 *     If unsafe depth >= 4 cannot be cleared (e.g. path > 61 B or depth > 12), we
 *     abort cleanly (SF_ERR_DEEP_TREE) instead of overflowing 0x08C95AF0 or stack.
 *     Guaranteed stack budget on FS_RMTREE path (depth <= 3):
 *       0x063EAF46 (24 B) + 0x063EAE48 (56 B) + sf_hook_card_format (<= 256 B)
 *       + FS_RMTREE (544 B) + 0x063E4E2A (112 B) + 4 * 192 B (768 B) = ~1,760 B
 *       (< 2 KiB + leaf driver vs 20,480 B task stack -> > 80% headroom).
 *
 * Safety contracts:
 *   - Fail-closed init: if hook_bl(0x063EAE94) fails, s5_plugin_init() returns -2
 *     immediately (never mounts a menu pretending Safe Format is active).
 *   - Passthrough to stock formatter when disabled, non-SD slot, job->mode_flags != 0,
 *     WP switch active, drive unhealthy, or FS_PARSE_PATH drv != expected drive_ctx.
 *   - Best-effort CACHE.DAT cleanup runs even on partial \DCIM delete failure to
 *     prevent ghost Playback thumbnails.
 *   - Explicitly maps card-ejected error 0xA411 and distinguishes Slot A / Slot B / Internal.
 *
 * ZERO FPU/VFP, ZERO libc/heap, strict FAT32 8.3 paths only, stack <= 256 B.
 */
#include <stddef.h>
#include "s5_plugin_abi.h"
#include "common/s5_common.h"

#define FOURCC_SFMT          0x544D4653u /* "SFMT" */

#define VA_FMT_WORKER_BL     0x063EAE94u /* BL 0x063EACFA inside async format task 0x063EAF46 */

/* Verified MC801 V2.90 03_program.bin filesystem & format tail helpers */
#define SF_FN_CHECK_DRIVE    0x0668794Bu
#define SF_FN_WP_CHECK       0x064272F1u
#define SF_FN_FS_PARSE_PATH  0x06426DA7u
#define SF_FN_FS_RMTREE      0x065D3DCBu
#define SF_FN_FS_MKDIR       0x065D3B3Fu
#define SF_FN_FS_UNLINK      0x065D3985u
#define SF_FN_FS_RMDIR       0x065D3B85u /* Thumb: FS_RMDIR(drv, rel, force_ro, flags) */
#define SF_FN_FS_FIND_FIRST  0x065D3C73u /* Thumb: FS_FIND_FIRST(drv, spec, &hnd, buf, &cnt, 0, &extra) */
#define SF_FN_FS_FIND_CLOSE  0x065D3D63u /* Thumb: FS_FIND_CLOSE(hnd, extra) */
#define SF_FN_FS_UNMOUNT     0x06426F81u
#define SF_FN_FS_REMOUNT     0x063E374Bu
#define SF_FN_FS_NOTIFY      0x063EA1EBu
#define SF_FN_FMT_RING_DONE  0x063EA801u

#define SF_ERR_DIR_NOT_FOUND 0xA404u
#define SF_ERR_NOT_FOUND     0xA405u
#define SF_ERR_EXIST         0xA406u
#define SF_ERR_DEEP_TREE     0xA407u /* Synthetic safety abort: nesting >= 4 exceeds 0x08C95AF0 / 61B limit */
#define SF_ERR_BUSY          0xA409u /* Re-entrant format on same slot already in progress */
#define SF_ERR_CARD_EJECTED  0xA411u /* Verified @ 0x063EAD24 & 0x063E4E82: SD card removed */
#define SF_ERR_NO_MORE_FILES 0xA508u
#define SF_ERR_CANCELED      0xC102u

/* Stock 0x063E9BE8 BSS buffer holds depth 0..4 (5 slots/drive); cap FS_RMTREE strictly to <= 3 */
#define SF_RMTREE_SAFE_DEPTH 3u
#define SF_MAX_ITER_DEPTH    12u
#define SF_PATH_BUF_CAP      64u /* Stock 0x063E9110 / IPC path buffer limit (including "A:" + NUL) */
#define SF_MAX_REL_LEN       59u /* Leaves room for "A:" (2 B) + "\*" (2 B) + NUL (1 B) <= 64 B */
#define SF_FILE_BATCH_MAX    16u
#define SF_MAX_ITER_OPS      4096u

typedef struct {
    uint32_t field0;
    uint32_t ring_arg;
    uint32_t slot;        /* 0=Slot 1 (A:), 1=Slot 2 (B:), 2=internal */
    void   (*cb)(void *);
    uint8_t  mode_flags;
    uint8_t  has_prog_cb;
} S5FormatJob;

typedef struct {
    uint16_t status;
    uint16_t progress;
    uint32_t pad[4];
} S5FormatRes;

typedef struct {
    const char *pattern;
    uint16_t    flags;
    uint16_t    max_count;
    uint32_t    reserved;
    void       *cb;
    void       *cb_ctx;
} SfFindSpec;

typedef struct {
    char     path[SF_PATH_BUF_CAP];
    uint16_t depth;
    uint16_t skip_dirs;
} SfDirFrame;

typedef struct SfSlotWork SfSlotWork;

typedef struct {
    SfSlotWork *work;
    const char *cur_dir;
    uint16_t    depth;
    uint16_t    skip_dirs;
    uint16_t    seen_dirs;
    uint8_t     found_dir;
    uint8_t     path_overflow;
    uint32_t    file_cnt;
    uint64_t    batch_bytes;
    char        child_dir[SF_PATH_BUF_CAP];
} SfScanCtx;

struct SfSlotWork {
    SfDirFrame dir_stk[SF_MAX_ITER_DEPTH + 1u];
    char       file_batch[SF_FILE_BATCH_MAX][SF_PATH_BUF_CAP];
    SfScanCtx  scan_ctx;
};

typedef struct __attribute__((aligned(64))) {
    volatile uint32_t in_use;
    uint32_t          pad[15];
} SfSlotGuard;

typedef void     (*orig_card_format_fn)(void *job, void *res);
typedef uint32_t (*sf_check_drive_fn)(uint32_t drv_ctx, uint32_t mode);
typedef uint32_t (*sf_wp_check_fn)(int32_t slot);
typedef uint32_t (*sf_parse_path_fn)(const char *path, uint32_t *out_drv, const char **out_rel, uint16_t *out_flag);
typedef uint32_t (*sf_rmtree_fn)(uint32_t drv, const char *rel_path, uint32_t continue_err,
                                 uint64_t *out_bytes, void *filter_cb, void *cancel_cb, uint32_t flags);
typedef uint32_t (*sf_mkdir_fn)(uint32_t drv, const char *rel_path, uint32_t flags);
typedef uint32_t (*sf_unlink_fn)(uint32_t drv, const char *rel_path, uint32_t force_ro,
                                 uint32_t mode_flag, uint32_t flags);
typedef uint32_t (*sf_rmdir_fn)(uint32_t drv, const char *rel_path, uint32_t force_ro, uint32_t flags);
typedef uint32_t (*sf_find_first_fn)(uint32_t drv, const SfFindSpec *spec, uint32_t *out_hnd,
                                     void *out_buf, uint32_t *out_cnt, uint32_t reserved, uint32_t *out_extra);
typedef uint32_t (*sf_find_close_fn)(uint32_t hnd, uint32_t extra);
typedef void     (*sf_unmount_fn)(uint32_t slot);
typedef uint32_t (*sf_remount_fn)(uint32_t drv_ctx, uint32_t slot);
typedef void     (*sf_notify_fn)(uint32_t slot);
typedef void     (*sf_ring_done_fn)(uint32_t ring_arg);

static const S5CoreApi    *s_api        = 0;
static S5HookId            s_hk_fmt     = S5_HOOK_INVALID_ID;
static orig_card_format_fn s_next_fmt   = 0;
static int32_t             s_enabled    = 1;
static uint8_t             s_hooked     = 0u;
static uint8_t             s_deinited   = 0u;

/* Per-slot dedicated BSS workspaces (Slot 0 = A:, Slot 1 = B:, ~4.1 KiB total):
 * Stock 0x063EAF47 runs separate worker tasks per slot with no global lock around 0x063EAE94.
 * Dedicated per-slot buffers + lock-free atomic re-entrancy guards allow concurrent Slot A/B
 * formats with zero shared traversal state and zero spinlocks held across blocking SD I/O. */
static SfSlotWork          s_slot_work[2];
static SfSlotGuard         s_slot_guard[2];

/* Last execution telemetry (0=none, 1=DCIM-only, 2=stock-fallback, 3=WP-passthrough, 4=off-passthrough) */
static volatile uint8_t    s_last_mode  = 0u;
static volatile uint8_t    s_last_slot  = 0u;
static volatile uint16_t   s_last_rc    = 0u;
static volatile uint32_t   s_last_kib   = 0u;
static volatile uint32_t   s_run_count  = 0u;

/* Lock-free per-slot atomic re-entrancy guard (never spins across blocking SD I/O).
 * Guaranteed legal ARMv7 STREX operands: Rd(st) != Rt(one) && Rd(st) != Rn(ptr). */
static __attribute__((noinline)) int sf_slot_try_acquire(uint32_t slot) {
    if (slot >= 2u) return 0;
    volatile uint32_t *ptr = &s_slot_guard[slot].in_use;
    for (uint32_t tries = 0u; tries < 64u; ++tries) {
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
            "mov   %1, #2\n\t"
            "2:\n\t"
            : "=&r"(cur), "=&r"(st)
            : "r"(one), "r"(ptr)
            : "cc", "memory"
        );
        if (st == 0u) {
            __asm__ volatile("dmb ish" ::: "memory");
            return 1;
        }
        if (st == 2u)
            return 0; /* Same slot already actively formatting */
    }
    return 0;
}

static inline void sf_slot_release(uint32_t slot) {
    if (slot >= 2u) return;
    __asm__ volatile("dmb ish" ::: "memory");
    s_slot_guard[slot].in_use = 0u;
    __asm__ volatile("dsb ish" ::: "memory");
}

/* Normalize low-level driver card-removal codes (0x..0C / 0x..0D) identically to stock 0x063EAD48 */
static uint32_t sf_norm_err(uint32_t rc) {
    if (rc == 0u) return 0u;
    if ((rc >> 12) != 0xAu) {
        uint32_t low = rc & 0x3Fu;
        if (low == 0x0Cu || low == 0x0Du)
            return SF_ERR_CARD_EJECTED;
    }
    return rc;
}

static uint32_t sf_rd32_u8(const uint8_t *p) {
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

static uint32_t sf_strlen_lim(const char *s, uint32_t lim) {
    uint32_t n = 0u;
    while (n < lim && s[n] != '\0') ++n;
    return n;
}

/* Join parent + "\" + child into dst (cap bytes); returns 1 on success, 0 on overflow */
static int sf_join_rel(char *dst, uint32_t cap, const char *parent, const char *child, uint32_t max_len) {
    uint32_t plen = sf_strlen_lim(parent, cap);
    uint32_t clen = sf_strlen_lim(child, cap);
    if (plen == 0u || clen == 0u || plen + 1u + clen > max_len || plen + 1u + clen >= cap)
        return 0;
    for (uint32_t i = 0u; i < plen; ++i) dst[i] = parent[i];
    dst[plen] = '\\';
    for (uint32_t i = 0u; i < clen; ++i) dst[plen + 1u + i] = child[i];
    dst[plen + 1u + clen] = '\0';
    return 1;
}

/* Extract the leaf entry name from Panasonic's 128-byte FS_FIND_FIRST callback record.
 * raw128[0x0D..0x4C] holds full path/name (up to 63 B); raw128[0x00..0x0C] holds 8.3 short name. */
static const char *sf_extract_leaf(const uint8_t *raw128) {
    const char *s = (const char *)(raw128 + 0x0Du);
    if (s[0] != '\0') {
        const char *leaf = s;
        for (uint32_t i = 0u; i < 63u && s[i] != '\0'; ++i) {
            if (s[i] == '\\') leaf = s + i + 1u;
        }
        if (leaf[0] != '\0') return leaf;
    }
    return (const char *)raw128;
}

/* Stock FS_FIND_FIRST streaming callback: returns 1 to continue, 0 to stop early */
static int sf_find_cb(const uint8_t *raw128, const uint32_t *info) {
    if (!raw128 || !info) return 0;
    SfScanCtx *sc = (SfScanCtx *)(uintptr_t)info[1];
    if (!sc) return 0;

    const char *leaf = sf_extract_leaf(raw128);
    if (leaf[0] == '\0' || (leaf[0] == '.' && (leaf[1] == '\0' || (leaf[1] == '.' && leaf[2] == '\0'))))
        return 1;

    uint32_t attr = sf_rd32_u8(raw128 + 0x58u);
    if ((attr & 0x10u) != 0u) {
        /* Subdirectory */
        if (sc->seen_dirs < sc->skip_dirs) {
            sc->seen_dirs++;
            return 1;
        }
        sc->seen_dirs++;
        if (!sf_join_rel(sc->child_dir, SF_PATH_BUF_CAP, sc->cur_dir, leaf, SF_MAX_REL_LEN)) {
            sc->path_overflow = 1u;
            return 0;
        }
        sc->found_dir = 1u;
        return 0; /* Stop scan immediately; iterative DFS will descend next */
    }

    /* Regular file: only collect for manual unlink when pruning deep subtrees (depth > SF_RMTREE_SAFE_DEPTH) */
    if (sc->depth > SF_RMTREE_SAFE_DEPTH && sc->file_cnt < SF_FILE_BATCH_MAX && sc->work) {
        if (!sf_join_rel(sc->work->file_batch[sc->file_cnt], SF_PATH_BUF_CAP, sc->cur_dir, leaf, SF_MAX_REL_LEN + 2u)) {
            sc->path_overflow = 1u;
            return 0;
        }
        uint64_t sz = ((uint64_t)sf_rd32_u8(raw128 + 0x54u) << 32) | (uint64_t)sf_rd32_u8(raw128 + 0x50u);
        sc->batch_bytes += sz;
        sc->file_cnt++;
    }
    return 1;
}

/* Zero-recursion iterative DFS depth pre-check & deep-subtree pruner for \DCIM.
 * Uses strictly per-slot workspace s_slot_work[slot] (safe for concurrent Slot A & Slot B workers).
 * Guarantees \DCIM nesting depth <= SF_RMTREE_SAFE_DEPTH (3) before calling stock FS_RMTREE
 * (0x065D3DCA -> 0x063E9BE8), preventing BOTH task-stack overflow AND 0x063E9BE8's unchecked
 * 5-level static BSS table overflow at 0x08C95AF0!
 * Returns 0 if \DCIM is proven safe for FS_RMTREE (or absent), else error code. */
static __attribute__((noinline)) uint32_t sf_prune_deep_dcim(uint32_t slot, uint32_t drv, uint64_t *io_deleted_bytes) {
    if (slot >= 2u) return SF_ERR_DEEP_TREE;
    SfSlotWork      *work         = &s_slot_work[slot];
    SfDirFrame      *dir_stk      = work->dir_stk;
    SfScanCtx       *scan_ctx     = &work->scan_ctx;
    sf_find_first_fn p_find_first = (sf_find_first_fn)(uintptr_t)SF_FN_FS_FIND_FIRST;
    sf_find_close_fn p_find_close = (sf_find_close_fn)(uintptr_t)SF_FN_FS_FIND_CLOSE;
    sf_unlink_fn     p_unlink     = (sf_unlink_fn)(uintptr_t)SF_FN_FS_UNLINK;
    sf_rmdir_fn      p_rmdir      = (sf_rmdir_fn)(uintptr_t)SF_FN_FS_RMDIR;

    static const char k_dcim[] = "\\DCIM";
    for (uint32_t i = 0u; i < sizeof(k_dcim); ++i)
        dir_stk[0].path[i] = k_dcim[i];
    dir_stk[0].depth     = 0u;
    dir_stk[0].skip_dirs = 0u;
    uint32_t sp  = 1u;
    uint32_t ops = 0u;

    while (sp > 0u) {
        if (++ops > SF_MAX_ITER_OPS)
            return SF_ERR_DEEP_TREE;

        SfDirFrame *cur = &dir_stk[sp - 1u];
        char pat[SF_PATH_BUF_CAP];
        if (!sf_join_rel(pat, sizeof(pat), cur->path, "*", SF_MAX_REL_LEN + 2u))
            return SF_ERR_DEEP_TREE;

        scan_ctx->work          = work;
        scan_ctx->cur_dir       = cur->path;
        scan_ctx->depth         = cur->depth;
        scan_ctx->skip_dirs     = (cur->depth >= SF_RMTREE_SAFE_DEPTH) ? 0u : cur->skip_dirs;
        scan_ctx->seen_dirs     = 0u;
        scan_ctx->found_dir     = 0u;
        scan_ctx->path_overflow = 0u;
        scan_ctx->file_cnt      = 0u;
        scan_ctx->batch_bytes   = 0u;
        scan_ctx->child_dir[0]  = '\0';

        SfFindSpec spec;
        spec.pattern   = pat;
        spec.flags     = 3u; /* bit0=skip ".", bit1=skip ".." */
        spec.max_count = 0u;
        spec.reserved  = 0u;
        spec.cb        = (void *)(uintptr_t)sf_find_cb;
        spec.cb_ctx    = scan_ctx;

        uint32_t hnd = 0u, found = 0u, extra = 0u;
        uint32_t rc = sf_norm_err(p_find_first(drv, &spec, &hnd, 0, &found, 0u, &extra));
        if (hnd != 0u)
            (void)p_find_close(hnd, extra);

        if (rc == SF_ERR_CARD_EJECTED)
            return SF_ERR_CARD_EJECTED;
        if (rc == SF_ERR_DIR_NOT_FOUND || rc == SF_ERR_NOT_FOUND) {
            sp--;
            continue;
        }
        if (rc != 0u && rc != SF_ERR_NO_MORE_FILES)
            return rc;
        if (scan_ctx->path_overflow)
            return SF_ERR_DEEP_TREE;

        if (scan_ctx->found_dir) {
            if (cur->depth + 1u > SF_MAX_ITER_DEPTH)
                return SF_ERR_DEEP_TREE;
            if (cur->depth < SF_RMTREE_SAFE_DEPTH)
                cur->skip_dirs++;
            SfDirFrame *nxt = &dir_stk[sp++];
            for (uint32_t i = 0u; i < SF_PATH_BUF_CAP; ++i) {
                nxt->path[i] = scan_ctx->child_dir[i];
                if (nxt->path[i] == '\0') break;
            }
            nxt->path[SF_PATH_BUF_CAP - 1u] = '\0';
            nxt->depth     = (uint16_t)(cur->depth + 1u);
            nxt->skip_dirs = 0u;
            continue;
        }

        /* No remaining child subdirectories in cur */
        if (cur->depth > SF_RMTREE_SAFE_DEPTH) {
            if (scan_ctx->file_cnt > 0u) {
                for (uint32_t i = 0u; i < scan_ctx->file_cnt; ++i) {
                    uint32_t urc = sf_norm_err(p_unlink(drv, work->file_batch[i], 1u, 1u, 0u));
                    if (urc != 0u && urc != SF_ERR_NOT_FOUND && urc != SF_ERR_DIR_NOT_FOUND)
                        return urc;
                }
                if (io_deleted_bytes)
                    *io_deleted_bytes += scan_ctx->batch_bytes;
                /* Rescan same deep dir until all file batches are unlinked */
                continue;
            }
            /* Deep subtree node is now empty: remove it bottom-up, leaving depth <= 3 safe for FS_RMTREE */
            uint32_t rrc = sf_norm_err(p_rmdir(drv, cur->path, 1u, 0u));
            if (rrc != 0u && rrc != SF_ERR_DIR_NOT_FOUND && rrc != SF_ERR_NOT_FOUND)
                return rrc;
        }
        sp--;
    }
    return 0u;
}

static void sf_hook_card_format(void *job_raw, void *res_raw) {
    if (!job_raw || !res_raw) {
        if (s_next_fmt) s_next_fmt(job_raw, res_raw);
        return;
    }

    const S5FormatJob *job = (const S5FormatJob *)job_raw;
    S5FormatRes       *res = (S5FormatRes *)res_raw;
    uint32_t slot = job->slot & 0xFFFFu;

    /* 1. Disabled, non-SD slot, or non-standard mode_flags -> delegate to stock formatter */
    if (s_deinited || !s_enabled || slot > 1u || job->mode_flags != 0u) {
        s_last_mode = 4u;
        s_last_slot = (uint8_t)(slot & 0xFFu);
        s_last_rc   = 0u;
        s_run_count++;
        if (s_next_fmt) s_next_fmt(job_raw, res_raw);
        return;
    }

    /* 2. Acquire per-slot re-entrancy guard BEFORE any drive validation or stock fallback!
     * Slot A & Slot B use isolated s_slot_work[slot] so concurrent formats on A: & B: never
     * collide and never hold spinlocks over SD I/O; meanwhile any re-entrant call on the SAME
     * slot (even during the unmount/remount window where CHECK_DRIVE would fail!) is rejected
     * immediately with SF_ERR_BUSY rather than falling back to stock destructive format. */
    if (!sf_slot_try_acquire(slot)) {
        res->status   = (uint16_t)SF_ERR_BUSY;
        res->progress = 100u;
        s_last_mode   = 1u;
        s_last_slot   = (uint8_t)slot;
        s_last_rc     = (uint16_t)SF_ERR_BUSY;
        s_last_kib    = 0u;
        s_run_count++;
        if (job->cb)
            job->cb(res_raw);
        sf_ring_done_fn p_done = (sf_ring_done_fn)(uintptr_t)SF_FN_FMT_RING_DONE;
        p_done(job->ring_arg);
        return;
    }

    /* 3. Respect hardware SD write-protect switch identically to stock 0x063EACFA */
    sf_wp_check_fn p_wp = (sf_wp_check_fn)(uintptr_t)SF_FN_WP_CHECK;
    if (p_wp((int32_t)slot) == 1u) {
        s_last_mode = 3u;
        s_last_slot = (uint8_t)slot;
        s_last_rc   = 0xA601u;
        s_run_count++;
        if (s_next_fmt) s_next_fmt(job_raw, res_raw);
        sf_slot_release(slot);
        return;
    }

    /* 4. Verify mounted healthy FS; fall back to stock format on raw/unformatted/corrupt cards */
    uint32_t drive_ctx = 0x8C2C41C0u + slot * 0x00120F10u + 0x00098ED8u;
    sf_check_drive_fn p_chk = (sf_check_drive_fn)(uintptr_t)SF_FN_CHECK_DRIVE;
    uint32_t chk_rc = sf_norm_err(p_chk(drive_ctx, 1u));
    if (chk_rc != 0u) {
        s_last_mode = 2u;
        s_last_slot = (uint8_t)slot;
        s_last_rc   = (uint16_t)(chk_rc & 0xFFFFu);
        s_run_count++;
        if (s_next_fmt) s_next_fmt(job_raw, res_raw);
        sf_slot_release(slot);
        return;
    }

    static const char *const DCIM_FULL[2] = { "A:\\DCIM", "B:\\DCIM" };
    sf_parse_path_fn p_parse = (sf_parse_path_fn)(uintptr_t)SF_FN_FS_PARSE_PATH;
    uint32_t drv = 0u;
    const char *rel = 0;
    uint16_t flag = 0u;
    uint32_t parse_rc = sf_norm_err(p_parse(DCIM_FULL[slot], &drv, &rel, &flag));
    /* Disassembly-proven (0x0642A40A + 0x063EA1C8): FS_PARSE_PATH returns drv == drive_ctx */
    if (parse_rc != 0u || drv == 0u || drv != drive_ctx) {
        s_last_mode = 2u;
        s_last_slot = (uint8_t)slot;
        s_last_rc   = (uint16_t)((parse_rc != 0u ? parse_rc : 0xA401u) & 0xFFFFu);
        s_run_count++;
        if (s_next_fmt) s_next_fmt(job_raw, res_raw);
        sf_slot_release(slot);
        return;
    }

    /* 5. DCIM-only Safe Format: preserve S5_DK.BIN, MODS\, LUT\, DNG\, S5_UD_A/B.BIN! */
    uint32_t status = 0u;
    uint64_t deleted_bytes = 0u;

    uint32_t prune_rc = sf_prune_deep_dcim(slot, drv, &deleted_bytes);
    if (prune_rc != 0u) {
        status = prune_rc;
    } else {
        uint64_t rm_bytes = 0u;
        sf_rmtree_fn p_rmtree = (sf_rmtree_fn)(uintptr_t)SF_FN_FS_RMTREE;
        uint32_t rm_rc = sf_norm_err(p_rmtree(drv, "\\DCIM", 1u, &rm_bytes, 0, 0, 0u));
        deleted_bytes += rm_bytes;
        if (rm_rc != 0u && rm_rc != SF_ERR_DIR_NOT_FOUND && rm_rc != SF_ERR_NOT_FOUND)
            status = rm_rc;
    }

    if (status == 0u) {
        sf_mkdir_fn p_mkdir = (sf_mkdir_fn)(uintptr_t)SF_FN_FS_MKDIR;
        uint32_t mk_rc = sf_norm_err(p_mkdir(drv, "\\DCIM", 0u));
        if (mk_rc != 0u && mk_rc != SF_ERR_EXIST)
            status = mk_rc;
    }

    /* Always attempt best-effort CACHE.DAT cleanup (even on partial \DCIM delete failure)
     * so stale Playback thumbnails cannot linger as ghost entries. */
    if (status != SF_ERR_CARD_EJECTED) {
        sf_unlink_fn p_unlink = (sf_unlink_fn)(uintptr_t)SF_FN_FS_UNLINK;
        (void)p_unlink(drv, "\\PRIVATE\\PANA_GRP\\PAVC\\LUMIX\\CACHE.DAT", 1u, 1u, 0u);
    }

    /* 5. Exact stock 0x063EACFA completion tail */
    res->status = (uint16_t)status;

    sf_unmount_fn p_unmount = (sf_unmount_fn)(uintptr_t)SF_FN_FS_UNMOUNT;
    p_unmount(slot);

    sf_remount_fn p_remount = (sf_remount_fn)(uintptr_t)SF_FN_FS_REMOUNT;
    uint32_t mrc = sf_norm_err(p_remount(drive_ctx, slot));
    if (mrc != 0u) {
        res->status = (uint16_t)mrc;
    } else {
        sf_notify_fn p_notify = (sf_notify_fn)(uintptr_t)SF_FN_FS_NOTIFY;
        p_notify(slot);
    }

    sf_slot_release(slot);

    res->progress = 100u;

    s_last_mode = 1u;
    s_last_slot = (uint8_t)slot;
    s_last_rc   = res->status;
    s_last_kib  = (uint32_t)(deleted_bytes >> 10);
    s_run_count++;

    if (status != SF_ERR_CANCELED && job->cb)
        job->cb(res_raw);

    sf_ring_done_fn p_done = (sf_ring_done_fn)(uintptr_t)SF_FN_FMT_RING_DONE;
    p_done(job->ring_arg);
}

static void sf_on_deinit(void) {
    s_deinited = 1u;
    s5_dmb_sy();
    if (s_api && s_hk_fmt != S5_HOOK_INVALID_ID) {
        (void)s_api->hook_remove(s_hk_fmt);
        s_hk_fmt   = S5_HOOK_INVALID_ID;
        s_next_fmt = 0;
        s_hooked   = 0u;
    }
}

static int32_t sf_get_en(void *ctx) {
    return *(int32_t *)ctx;
}

static void sf_set_en(void *ctx, int32_t v) {
    *(int32_t *)ctx = v ? 1 : 0;
    if (s_api && s_api->ui_is_open && s_api->ui_is_open()) {
        s_api->ui_toast(v ? "安全格式化已开启(仅清DCIM)" : "已关闭(将执行原厂全卡格式化!)", 1600u);
        s_api->ui_invalidate();
    }
}

static void sf_fmt_scope(void *ctx, char *buf, uint32_t cap) {
    (void)ctx;
    uint32_t pos = 0u;
    if (!buf || cap < 8u) return;
    buf[0] = '\0';
    if (!s_hooked) {
        s5_str_append(buf, &pos, cap, "Hook未挂接(将全盘清空!)");
        return;
    }
    s5_str_append(buf, &pos, cap, s_enabled ? "保留插件/LUT/配置/DNG" : "原厂全盘清空(危险)");
}

static void sf_fmt_last(void *ctx, char *buf, uint32_t cap) {
    (void)ctx;
    uint32_t pos = 0u;
    if (!buf || cap < 8u) return;
    buf[0] = '\0';
    if (!s_hooked) {
        s5_str_append(buf, &pos, cap, "Hook未挂接");
        return;
    }
    if (s_run_count == 0u) {
        s5_str_append(buf, &pos, cap, "就绪 (待机)");
        return;
    }
    const char *slot_lbl = (s_last_slot == 0u) ? "卡A " :
                           ((s_last_slot == 1u) ? "卡B " :
                            ((s_last_slot == 2u) ? "机身 " : "未知槽 "));
    s5_str_append(buf, &pos, cap, slot_lbl);
    if (s_last_mode == 1u) {
        if (s_last_rc == 0u) {
            s5_str_append(buf, &pos, cap, "安全清空 ");
            s5_str_append_u32(buf, &pos, cap, s_last_kib / 1024u);
            s5_str_append(buf, &pos, cap, "MB");
        } else if (s_last_rc == SF_ERR_CARD_EJECTED) {
            s5_str_append(buf, &pos, cap, "卡已拔出(0xA411)");
        } else if (s_last_rc == SF_ERR_DEEP_TREE) {
            s5_str_append(buf, &pos, cap, "目录过深已保护");
        } else if (s_last_rc == SF_ERR_BUSY) {
            s5_str_append(buf, &pos, cap, "同槽正忙已保护");
        } else {
            s5_str_append(buf, &pos, cap, "异常 0x");
            s5_str_append_hex16(buf, &pos, cap, s_last_rc);
        }
    } else if (s_last_mode == 2u) {
        if (s_last_rc == SF_ERR_CARD_EJECTED)
            s5_str_append(buf, &pos, cap, "卡已拔出(回退)");
        else
            s5_str_append(buf, &pos, cap, "回退原厂格式化");
    } else if (s_last_mode == 3u) {
        s5_str_append(buf, &pos, cap, "写保护锁定");
    } else {
        s5_str_append(buf, &pos, cap, "原厂透传");
    }
}

__attribute__((section(".text.s5_plugin_init")))
int s5_plugin_init(const S5CoreApi *api) {
    if (!api || api->abi_major != S5_PLUGIN_ABI_MAJOR)
        return -1;
    s_api       = api;
    s_enabled   = 1;
    s_hooked    = 0u;
    s_deinited  = 0u;
    s_last_mode = 0u;
    s_last_slot = 0u;
    s_last_rc   = 0u;
    s_last_kib  = 0u;
    s_run_count = 0u;
    s_hk_fmt    = S5_HOOK_INVALID_ID;
    s_next_fmt  = 0;
    s_slot_guard[0].in_use = 0u;
    s_slot_guard[1].in_use = 0u;

    /* Fail-closed: NEVER mount the Safe Format menu if hook installation fails!
     * Surface an immediate on-screen Core Toast + persistent ring log warning so the
     * user is explicitly alerted that stock full-card format remains active. */
    if (api->hook_bl(VA_FMT_WORKER_BL, (void *)sf_hook_card_format, &s_hk_fmt, (void **)&s_next_fmt) != S5_HOOK_OK) {
        if (api->ui_toast)
            api->ui_toast("安全格式化Hook失败(将全盘清空!)", 30000u);
        api->log_str("[safefmt] FATAL: hook_bl(0x063EAE94) failed - aborting load (stock full format active)!\n");
        return -2;
    }
    s_hooked = 1u;

    if (api->struct_size >= (uint32_t)(offsetof(S5CoreApi, register_deinit) + sizeof(api->register_deinit)) &&
        api->register_deinit) {
        (void)api->register_deinit(sf_on_deinit);
    }

    S5UiHandle l1 = api->ui_add_l1_tab("安全格式化", FOURCC_SFMT);
    if (l1 < 0) {
        sf_on_deinit();
        return -10;
    }

    static const S5UiItemSpec items[3] = {
        {
            .plugin_fourcc = FOURCC_SFMT, .item_id = 1u, .kind = S5_UI_TOGGLE,
            .flags = S5_UI_FLAG_PERSIST | S5_UI_FLAG_HIGHLIGHT_ON,
            .label = "拦截格式化 (仅清DCIM)",
            .ctx = &s_enabled, .get_val = sf_get_en, .set_val = sf_set_en,
        },
        {
            .plugin_fourcc = FOURCC_SFMT, .item_id = 2u, .kind = S5_UI_INFO,
            .flags = S5_UI_FLAG_HIGHLIGHT_ON,
            .label = "保护范围",
            .format_val = sf_fmt_scope,
        },
        {
            .plugin_fourcc = FOURCC_SFMT, .item_id = 3u, .kind = S5_UI_INFO,
            .flags = S5_UI_FLAG_HIGHLIGHT_ON | S5_UI_FLAG_LIVE,
            .refresh_ms = 500u,
            .label = "上次执行状态",
            .format_val = sf_fmt_last,
        },
    };
    for (uint32_t i = 0u; i < 3u; ++i) {
        if (api->ui_register_item(l1, &items[i]) < 0) {
            sf_on_deinit();
            return -11;
        }
    }

    api->trace_push('F');
    api->log_str("[safefmt] DCIM-only safe format plugin ready (0x063EAE94)\n");
    return 0;
}
