#ifndef S5_COMMON_SMP_POOL_H
#define S5_COMMON_SMP_POOL_H

/* ============================================================================
 * Panasonic Lumix DC-S5 (MC801 V2.9) 3-Core Cortex-A7 SMP uITRON Worker Pool
 * Header-only, freestanding, Zero-FPU, Zero-libc, -mno-unaligned-access safe.
 * Compiles cleanly for both ARMv7-A (.s5p plugins) and host tests (-DS5_HOST_TEST).
 *
 * Hardware-close design (zero overhead for 16-row NEON strip workloads):
 *   - Lazy-creates 2 pinned uITRON worker tasks on the other two Cortex-A7 cores
 *     using caller-owned static .bss stacks (zero heap allocation, auto-bypasses
 *     cleanly on single-core QEMU when ADDR_RTOS_MAX_TID == 0).
 *   - Automatic priority backoff (pri + pri_delta, default +4 in uITRON where
 *     higher number = lower priority) so post-burst background processing yields
 *     promptly to GUI & Playback zoom tasks while running 100% 3-core when idle.
 *   - Lock-free LDREX/STREX dynamic work-stealing + deadlock-free Dekker barrier
 *     (active_mask vs running) + graceful DORMANT hot-unload shutdown (ter_tsk
 *     fallback if timed out).
 *   - 0% CPU usage between shots via tslp_tsk(-1) (TMO_FEVR).
 * ============================================================================ */

#include <stdint.h>
#include "s5_plugin_abi.h"
#include "common/s5_bits.h"
#ifndef S5_HOST_TEST
#include "s5_prof.h"
#endif

/* Verified Panasonic DC-S5 (MC801 V2.9) 3-Core SMP uITRON RTOS addresses */
#define S5_VA_RTOS_MAX_TID      0x08AA7FD4u /* Max valid task ID (0 in single-core QEMU) */
#define S5_VA_RTOS_TCB_TBL      0x08E15798u /* TCB pointer table [tid - 1] */
#define S5_FN_RTOS_CRE_TSK      0x063BF4ADu /* Thumb |1 */
#define S5_FN_RTOS_SET_AFF      0x06479F67u /* Thumb |1 */
#define S5_FN_RTOS_STA_TSK      0x0647ED1Du /* Thumb |1 */
#define S5_FN_RTOS_WUP_TSK      0x0674E755u /* Thumb |1 */
#define S5_FN_RTOS_TSLP_TSK     0x066F2485u /* Thumb |1 */
#define S5_FN_RTOS_GET_PRI      0x0675B789u /* Thumb |1 */
#define S5_FN_RTOS_TER_TSK      0x0658E419u /* Thumb |1 */

typedef struct {
    uint32_t tskatr;
    uint32_t exinf;
    void    *task;
    uint32_t itskpri;
    uint32_t stksz;
    void    *stk;
} S5RtosCtsk;

typedef int32_t (*s5_rtos_cre_tsk_fn)(int32_t tid, const S5RtosCtsk *ctsk);
typedef int32_t (*s5_rtos_set_aff_fn)(int32_t tid, uint32_t core_mask);
typedef int32_t (*s5_rtos_sta_tsk_fn)(int32_t tid, uint32_t stacd);
typedef int32_t (*s5_rtos_wup_tsk_fn)(int32_t tid);
typedef int32_t (*s5_rtos_tslp_tsk_fn)(int32_t tmout_ms);
typedef int32_t (*s5_rtos_get_pri_fn)(int32_t tid, uint32_t *p_pri);
typedef int32_t (*s5_rtos_ter_tsk_fn)(int32_t tid);

/* Per-chunk work callback:
 *   user_ctx   : plugin-owned job context
 *   u0 .. u1   : half-open unit range [u0, u1) (e.g. 16-row image strip or 1 LUT Z-slice)
 *   worker_idx : 0 = calling (main) core, 1 = worker 0, 2 = worker 1 */
typedef void (*s5_smp_chunk_fn)(void *user_ctx, uint32_t u0, uint32_t u1, uint32_t worker_idx);

struct S5SmpPool;

typedef struct {
    struct S5SmpPool *pool;
    uint32_t          idx; /* 0 or 1 */
} S5SmpWorkerCtx;

typedef struct {
    uint32_t units_done[3]; /* [0]=main core, [1]=worker 0, [2]=worker 1 */
    uint32_t w_core[2];     /* Physical Cortex-A7 MPIDR core ID of worker 0/1 (9=unused) */
    uint64_t cyc_wait;      /* Cycles main core spent waiting at join barrier */
    uint8_t  smp_used;      /* 1 if SMP workers were dispatched */
    uint8_t  pad[7];
} S5SmpRunStats;

typedef struct S5SmpPool {
    /* Configuration (set by s5_smp_pool_init) */
    uint8_t        *stacks_base;  /* Caller-owned 8B-aligned static .bss [2 * stack_size] */
    uint32_t        stack_size;   /* Bytes per worker stack (e.g. 4096) */
    uint32_t        pri_delta;    /* uITRON priority backoff (default 4 -> lower priority) */

    /* Persistent worker pool state */
    uint8_t         state;        /* 0=uninit, 1=ready, 2=disabled/single-core */
    uint8_t         workers;      /* Active worker count (0..2) */
    uint8_t         pad[2];
    int32_t         w_tid[2];
    uint32_t        w_aff[2];
    uint32_t        w_pri;
    int32_t         w_rc[6];      /* [i*3 + 0=cre, 1=aff, 2=sta] diagnostic RCs */
    S5SmpWorkerCtx  w_ctx[2];

    /* Active job dispatch block (protected by caller's ticket lock / single-dispatcher) */
    s5_smp_chunk_fn job_fn;
    void           *job_ctx;
    uint32_t        job_total;
    uint32_t        job_chunk;
    volatile uint32_t next_unit;
    volatile uint32_t running;
    volatile uint32_t active_mask;
    volatile uint32_t alive_mask;
    volatile uint32_t shutdown;
    volatile uint32_t units_done[3];
    volatile uint32_t w_core[2];
} S5SmpPool;

static inline void s5_smp_pool_init(S5SmpPool *pool, void *stacks_2x,
                                    uint32_t stack_size_each, uint32_t pri_delta) {
    if (!pool) return;
    uint8_t *raw = (uint8_t *)pool;
    for (uint32_t i = 0u; i < (uint32_t)sizeof(*pool); ++i)
        raw[i] = 0u;
    pool->stacks_base = (uint8_t *)stacks_2x;
    pool->stack_size  = stack_size_each;
    pool->pri_delta   = pri_delta;
    pool->w_ctx[0].pool = pool;
    pool->w_ctx[0].idx  = 0u;
    pool->w_ctx[1].pool = pool;
    pool->w_ctx[1].idx  = 1u;
}

#ifndef S5_HOST_TEST
static void s5_smp_worker_entry(uint32_t arg) {
    if (!arg) return;
    S5SmpWorkerCtx *wctx = (S5SmpWorkerCtx *)(uintptr_t)arg;
    S5SmpPool *pool = wctx->pool;
    uint32_t   idx  = (wctx->idx > 1u) ? 0u : wctx->idx;
    if (!pool) return;

    s5_rtos_tslp_tsk_fn fn_tslp = (s5_rtos_tslp_tsk_fn)(uintptr_t)S5_FN_RTOS_TSLP_TSK;
    s5_atomic_or_u32(&pool->alive_mask, 1u << idx);
    s5_dmb_sy();

    for (;;) {
        if (pool->shutdown)
            break;
        (void)fn_tslp(-1); /* TMO_FEVR: zero CPU usage between jobs */
        if (pool->shutdown)
            break;
        s5_prof_pmu_enable();
        pool->w_core[idx] = s5_prof_core_id();
        /* Dekker barrier: announce active_mask BEFORE checking running! */
        s5_atomic_or_u32(&pool->active_mask, 1u << idx);
        s5_dmb_sy();
        if (pool->running && !pool->shutdown) {
            s5_smp_chunk_fn fn    = pool->job_fn;
            void           *ctx   = pool->job_ctx;
            uint32_t        total = pool->job_total;
            uint32_t        chunk = pool->job_chunk;
            if (fn && chunk > 0u) {
                for (;;) {
                    uint32_t u0 = s5_atomic_fetch_add_u32(&pool->next_unit, chunk);
                    if (u0 >= total) break;
                    uint32_t u1 = u0 + chunk;
                    if (u1 > total) u1 = total;
                    fn(ctx, u0, u1, idx + 1u);
                    pool->units_done[idx + 1u] += (u1 - u0);
                }
            }
            s5_dsb_sy();
        }
        s5_dmb_sy();
        s5_atomic_and_not_u32(&pool->active_mask, 1u << idx);
        s5_dsb_sy();
    }
    s5_atomic_and_not_u32(&pool->active_mask, 1u << idx);
    s5_atomic_and_not_u32(&pool->alive_mask, 1u << idx);
    s5_dsb_sy();
}

static inline void s5_smp_pool_ensure_init(S5SmpPool *pool, uint32_t cur_core) {
    if (!pool || pool->state != 0u)
        return;

    uint32_t max_tid = *(const volatile uint32_t *)(uintptr_t)S5_VA_RTOS_MAX_TID;
    if (max_tid < 16u || max_tid > 2048u || !pool->stacks_base || pool->stack_size < 1024u) {
        /* Single-core QEMU or non-RTOS environment: safely stay in 1-core mode */
        pool->state   = 2u;
        pool->workers = 0u;
        return;
    }

    s5_rtos_cre_tsk_fn fn_cre = (s5_rtos_cre_tsk_fn)(uintptr_t)S5_FN_RTOS_CRE_TSK;
    s5_rtos_set_aff_fn fn_aff = (s5_rtos_set_aff_fn)(uintptr_t)S5_FN_RTOS_SET_AFF;
    s5_rtos_sta_tsk_fn fn_sta = (s5_rtos_sta_tsk_fn)(uintptr_t)S5_FN_RTOS_STA_TSK;
    s5_rtos_get_pri_fn fn_pri = (s5_rtos_get_pri_fn)(uintptr_t)S5_FN_RTOS_GET_PRI;

    uint32_t pri = 64u;
    if (fn_pri(0, &pri) != 0 || pri < 8u || pri > 240u)
        pri = 64u;
    uint32_t w_pri = pri + pool->pri_delta;
    if (w_pri > 240u)
        w_pri = 240u;
    pool->w_pri = w_pri;

    void *const volatile *tcb_tbl = (void *const volatile *)(uintptr_t)S5_VA_RTOS_TCB_TBL;
    int32_t  found[2] = { 0, 0 };
    uint32_t n_found  = 0u;
    for (int32_t tid = (int32_t)max_tid; tid >= 1 && n_found < 2u; --tid) {
        if (tcb_tbl[tid - 1] == 0)
            found[n_found++] = tid;
    }
    if (n_found == 0u) {
        pool->state   = 2u;
        pool->workers = 0u;
        return;
    }

    uint32_t c0 = (cur_core < 3u) ? cur_core : 0u;
    uint32_t other_cores[2] = { (c0 + 1u) % 3u, (c0 + 2u) % 3u };
    uint8_t  active = 0u;

    for (uint32_t i = 0u; i < n_found; ++i) {
        pool->w_ctx[i].pool = pool;
        pool->w_ctx[i].idx  = i;
        uint32_t arg = (uint32_t)(uintptr_t)&pool->w_ctx[i];

        S5RtosCtsk ctsk;
        ctsk.tskatr  = 0u; /* TA_HLNG */
        ctsk.exinf   = arg;
        ctsk.task    = (void *)(uintptr_t)s5_smp_worker_entry;
        ctsk.itskpri = w_pri;
        ctsk.stksz   = pool->stack_size;
        ctsk.stk     = (void *)(pool->stacks_base + i * pool->stack_size);

        int32_t  tid      = found[i];
        uint32_t aff_mask = 1u << other_cores[i];
        int32_t  rc_cre   = fn_cre(tid, &ctsk);
        int32_t  rc_aff   = (rc_cre == 0) ? fn_aff(tid, aff_mask) : -99;
        int32_t  rc_sta   = (rc_cre == 0 && rc_aff == 0) ? fn_sta(tid, arg) : -99;

        pool->w_rc[i * 3u + 0u] = rc_cre;
        pool->w_rc[i * 3u + 1u] = rc_aff;
        pool->w_rc[i * 3u + 2u] = rc_sta;

        if (rc_cre == 0 && rc_aff == 0 && rc_sta == 0) {
            pool->w_tid[active] = tid;
            pool->w_aff[active] = aff_mask;
            active++;
        }
    }

    pool->workers = active;
    pool->state   = (active > 0u) ? 1u : 2u;
}
#endif /* !S5_HOST_TEST */

/* Execute [0, total_units) across up to 3 Cortex-A7 cores in dynamic chunks of chunk_size.
 * Falls back cleanly to single-core execution when smp_en==0, total_units < min_units,
 * or running in single-core QEMU / S5_HOST_TEST. */
static inline void s5_smp_pool_run(S5SmpPool *pool, int smp_en,
                                   uint32_t total_units, uint32_t chunk_size,
                                   uint32_t min_units,
                                   s5_smp_chunk_fn fn, void *user_ctx,
                                   S5SmpRunStats *out_stats) {
    if (out_stats) {
        out_stats->units_done[0] = 0u;
        out_stats->units_done[1] = 0u;
        out_stats->units_done[2] = 0u;
        out_stats->w_core[0]     = 9u;
        out_stats->w_core[1]     = 9u;
        out_stats->cyc_wait      = 0u;
        out_stats->smp_used      = 0u;
    }
    if (!fn || total_units == 0u || chunk_size == 0u)
        return;

#ifdef S5_HOST_TEST
    (void)pool;
    (void)smp_en;
    (void)min_units;
    for (uint32_t u0 = 0u; u0 < total_units; u0 += chunk_size) {
        uint32_t u1 = u0 + chunk_size;
        if (u1 > total_units) u1 = total_units;
        fn(user_ctx, u0, u1, 0u);
    }
    if (out_stats)
        out_stats->units_done[0] = total_units;
#else
    s5_dsb_sy();
    if (pool && smp_en && total_units >= min_units)
        s5_smp_pool_ensure_init(pool, s5_prof_core_id());

    if (pool && smp_en && pool->workers > 0u && total_units >= min_units) {
        pool->job_fn        = fn;
        pool->job_ctx       = user_ctx;
        pool->job_total     = total_units;
        pool->job_chunk     = chunk_size;
        pool->next_unit     = 0u;
        pool->units_done[0] = 0u;
        pool->units_done[1] = 0u;
        pool->units_done[2] = 0u;
        pool->w_core[0]     = 9u;
        pool->w_core[1]     = 9u;
        s5_dmb_sy();
        pool->running       = 1u;
        s5_dmb_sy();

        s5_rtos_wup_tsk_fn  fn_wup  = (s5_rtos_wup_tsk_fn)(uintptr_t)S5_FN_RTOS_WUP_TSK;
        s5_rtos_tslp_tsk_fn fn_tslp = (s5_rtos_tslp_tsk_fn)(uintptr_t)S5_FN_RTOS_TSLP_TSK;
        for (uint32_t i = 0u; i < pool->workers; ++i)
            (void)fn_wup(pool->w_tid[i]);

        /* Main core steals dynamic chunks in parallel with Core 1 & Core 2 */
        for (;;) {
            uint32_t u0 = s5_atomic_fetch_add_u32(&pool->next_unit, chunk_size);
            if (u0 >= total_units) break;
            uint32_t u1 = u0 + chunk_size;
            if (u1 > total_units) u1 = total_units;
            fn(user_ctx, u0, u1, 0u);
            pool->units_done[0] += (u1 - u0);
        }

        /* Close dispatch BEFORE checking active_mask (deadlock-free Dekker barrier!) */
        pool->running = 0u;
        s5_dmb_sy();

        uint64_t cyc_wait = 0u;
        uint32_t tw_prev  = s5_prof_cyc();
        uint32_t spins    = 0u;
        while (pool->active_mask != 0u) {
            if (++spins < 4096u) {
                s5_cpu_yield();
            } else {
                (void)fn_tslp(1);
                spins = 0u;
            }
            uint32_t tw_now = s5_prof_cyc();
            cyc_wait += (uint64_t)(uint32_t)(tw_now - tw_prev);
            tw_prev = tw_now;
        }
        uint32_t tw_end = s5_prof_cyc();
        cyc_wait += (uint64_t)(uint32_t)(tw_end - tw_prev);

        if (out_stats) {
            out_stats->units_done[0] = pool->units_done[0];
            out_stats->units_done[1] = pool->units_done[1];
            out_stats->units_done[2] = pool->units_done[2];
            out_stats->w_core[0]     = pool->w_core[0];
            out_stats->w_core[1]     = pool->w_core[1];
            out_stats->cyc_wait      = cyc_wait;
            out_stats->smp_used      = 1u;
        }
    } else {
        /* Single-core fast path: pass full range in one shot (zero extra loop overhead) */
        fn(user_ctx, 0u, total_units, 0u);
        if (out_stats)
            out_stats->units_done[0] = total_units;
    }
    s5_dsb_sy();
#endif
}

/* Graceful hot-unload & warm-reboot shutdown (returns workers to RTOS DORMANT). */
static inline void s5_smp_pool_shutdown(S5SmpPool *pool, const S5CoreApi *api) {
    if (!pool || pool->workers == 0u)
        return;
#ifndef S5_HOST_TEST
    pool->running  = 0u;
    pool->shutdown = 1u;
    s5_dmb_sy();

    s5_rtos_wup_tsk_fn fn_wup = (s5_rtos_wup_tsk_fn)(uintptr_t)S5_FN_RTOS_WUP_TSK;
    for (uint32_t i = 0u; i < pool->workers; ++i) {
        if (pool->w_tid[i] > 0)
            (void)fn_wup(pool->w_tid[i]);
    }

    for (uint32_t wait_ms = 0u;
         (pool->alive_mask != 0u || pool->active_mask != 0u) && wait_ms < 200u;
         wait_ms += 2u) {
        if (api && api->yield_ms)
            api->yield_ms(2u);
    }

    if (pool->alive_mask != 0u || pool->active_mask != 0u) {
        s5_rtos_ter_tsk_fn fn_ter = (s5_rtos_ter_tsk_fn)(uintptr_t)S5_FN_RTOS_TER_TSK;
        for (uint32_t i = 0u; i < pool->workers; ++i) {
            if (pool->w_tid[i] > 0)
                (void)fn_ter(pool->w_tid[i]);
        }
    } else if (api && api->yield_ms) {
        /* Give returned workers 10 ms to finish firmware 0x0640308A -> DORMANT transition */
        api->yield_ms(10u);
    }
#else
    (void)api;
#endif
    pool->workers  = 0u;
    pool->state    = 2u;
    pool->w_tid[0] = 0;
    pool->w_tid[1] = 0;
}

#endif /* S5_COMMON_SMP_POOL_H */
