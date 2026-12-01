/* Luminol Core Photo Processing Pipeline Service (s5_photo.c)
 *
 * Centralizes all still-image CDU & DAG infrastructure inside S5_DK.BIN:
 *   1. Owns the 4 shared firmware hooks (CDU A/B @ 0x0677A6E6 / 0x06890D38,
 *      Still-DAG Normal/Alt @ 0x065406CA / 0x065406A4) under Core ownership (-1)
 *      so upper plugins never touch firmware hook callsites or DAG addresses.
 *   2. Maintains `s_dag_refcount`: Still-DAG serialization + Kahn topological
 *      reorder (fixing the 0x063FD3B8 forward-scan hang) runs ONCE per capture
 *      only when refcount > 0, and bypasses with 0 overhead when 0.
 *   3. Maintains one unified CH 0/1 ticket lock (`S5CduLock`) and one 8-slot
 *      cross-channel LRU exact-once pass planner (`S5CduTracker`), dispatching
 *      registered plugin effects in exact registration (LIST.TXT) order.
 */
#include "s5_photo_abi.h"
#include "s5_plugin_abi.h"
#include "s5_sdk.h"
#include "common/s5_photo_cdu.h"

typedef struct {
    uint8_t           used;
    uint8_t           active;
    int8_t            owner_slot;
    uint8_t           pad;
    S5PhotoEffectSpec spec;
} S5PhotoSlot;

static S5PhotoSlot      s_slots[S5_PHOTO_MAX_EFFECTS];
static volatile uint32_t s_active_count       = 0u;
static volatile uint32_t s_dag_refcount       = 0u;
static volatile uint32_t s_dag_ser_hits       = 0u;
static volatile uint32_t s_cfg_gen            = 1u;
static int32_t          s_photo_loading_owner = -1;
static uint8_t          s_hooks_installed     = 0u;

static S5HookId         s_hk_cdu_a            = S5_HOOK_INVALID_ID;
static S5HookId         s_hk_cdu_b            = S5_HOOK_INVALID_ID;
static S5HookId         s_hk_dag_norm         = S5_HOOK_INVALID_ID;
static S5HookId         s_hk_dag_alt          = S5_HOOK_INVALID_ID;
static s5_cdu_enc_fn    s_next_cdu_a          = 0;
static s5_cdu_enc_fn    s_next_cdu_b          = 0;
static s5_dag_build_fn  s_next_dag_norm       = 0;
static s5_dag_build_fn  s_next_dag_alt        = 0;

/* Large planner/pass scratchpad kept in Core .bss under s_cdu_lock to protect
 * firmware CDU task stacks (zero stack bloat across all photo plugins). */
static S5CduLock        s_cdu_lock;
static S5CduTracker     s_cdu_tracker;
static S5CduRawInfo     s_cdu_raw;
static S5CduFrame       s_cdu_fr;
static S5CduPlan        s_cdu_plan;
static S5PhotoPass      s_pass;

static const S5CoreApi  s_photo_mini_api = {
    .dcache_clean     = s5_dcache_clean,
    .dcache_clean_inv = s5_dcache_clean_inv,
    .yield_ms         = s5_yield_ms,
};

#ifdef S5_HOST_TEST
static s5_photo_host_fp_fn s_host_fp_cb  = 0;
static void               *s_host_fp_ctx = 0;

void s5_photo_test_set_fp_cb(s5_photo_host_fp_fn cb, void *ctx) {
    s_host_fp_cb  = cb;
    s_host_fp_ctx = ctx;
}
#endif

static uint32_t core_cdu_fp_cb(void *ctx, int do_inv) {
#ifdef S5_HOST_TEST
    if (s_host_fp_cb)
        return s_host_fp_cb(s_host_fp_ctx, do_inv);
    (void)ctx;
    (void)do_inv;
    return 0u;
#else
    const S5CduFrame *fr = (const S5CduFrame *)ctx;
    return s5_cdu_sample_row0_fp(&s_photo_mini_api, fr->y_va, fr->c_va, fr->raw.w,
                                 fr->y_cached, fr->c_cached, do_inv);
#endif
}

static void photo_recalc_counts_locked(void) {
    uint32_t act = 0u;
    uint32_t dag = 0u;
    for (uint32_t i = 0u; i < S5_PHOTO_MAX_EFFECTS; ++i) {
        const S5PhotoSlot *sl = &s_slots[i];
        if (!sl->used || !sl->active)
            continue;
        act++;
        if ((sl->spec.flags & S5_PHOTO_FLAG_NO_DAG_SERIAL) == 0u)
            dag++;
    }
    s_active_count = act;
    s_dag_refcount = dag;
    s5_dmb_sy();
}

static void core_dag_hook_norm(void *ctx, uint32_t *out_count) {
    if (s_next_dag_norm)
        s_next_dag_norm(ctx, out_count);
    if (s_dag_refcount == 0u)
        return;
    s_dag_ser_hits += s5_still_dag_serialize_cdu(ctx, out_count);
}

static void core_dag_hook_alt(void *ctx, uint32_t *out_count) {
    if (s_next_dag_alt)
        s_next_dag_alt(ctx, out_count);
    if (s_dag_refcount == 0u)
        return;
    s_dag_ser_hits += s5_still_dag_serialize_cdu(ctx, out_count);
}

static void photo_dispatch_cdu(uint8_t site, void *param) {
    if (!param)
        return;

    uint32_t eff_min_w   = 0xFFFFu;
    uint32_t eff_min_h   = 0xFFFFu;
    int      any_dec16   = 0;
    int      any_nv12    = 0;
    int      any_active  = 0;

    for (uint32_t i = 0u; i < S5_PHOTO_MAX_EFFECTS; ++i) {
        const S5PhotoSlot *sl = &s_slots[i];
        if (!sl->used || !sl->active || !sl->spec.process)
            continue;
        any_active = 1;
        uint32_t mw = sl->spec.min_w ? (uint32_t)sl->spec.min_w : 1024u;
        uint32_t mh = sl->spec.min_h ? (uint32_t)sl->spec.min_h : 512u;
        if (mw < eff_min_w) eff_min_w = mw;
        if (mh < eff_min_h) eff_min_h = mh;
        if ((sl->spec.flags & S5_PHOTO_FLAG_DECIMATED_NV16) != 0u) any_dec16 = 1;
        if ((sl->spec.flags & S5_PHOTO_FLAG_NV12) != 0u)           any_nv12  = 1;
    }
    if (!any_active)
        return;

    s5_cdu_decode_raw(param, &s_cdu_raw);
    if (s5_cdu_validate_and_map(&s_cdu_raw, eff_min_w, eff_min_h, &s_cdu_fr) != S5_CDU_MAP_OK)
        return;
    if (!s_cdu_raw.is_nv16 && !any_nv12)
        return;

    s5_cdu_plan_pass(&s_cdu_tracker, &s_cdu_fr, s_cfg_gen, any_dec16,
                     core_cdu_fp_cb, &s_cdu_fr, &s_cdu_plan);
    if (s_cdu_plan.action == S5_CDU_ACT_SKIP_DUP ||
        s_cdu_plan.action == S5_CDU_ACT_SKIP_EST ||
        s_cdu_plan.slice_count == 0u) {
        return;
    }

    s_pass.y_va        = s_cdu_fr.y_va;
    s_pass.c_va        = s_cdu_fr.c_va;
    s_pass.y_phys      = s_cdu_fr.raw.y_addr;
    s_pass.c_phys      = s_cdu_fr.raw.c_addr;
    s_pass.w           = s_cdu_fr.raw.w;
    s_pass.h           = s_cdu_fr.bake_h;
    s_pass.raw_h       = s_cdu_fr.raw.h;
    s_pass.phys_h      = s_cdu_plan.phys_h;
    s_pass.y_stride    = s_cdu_fr.raw.y_stride;
    s_pass.c_stride    = s_cdu_fr.raw.c_stride;
    s_pass.row_span    = s_cdu_fr.row_span;
    s_pass.ch          = (uint8_t)s_cdu_fr.raw.ch;
    s_pass.site        = site;
    s_pass.is_nv16     = s_cdu_fr.raw.is_nv16;
    s_pass.is_est      = s_cdu_fr.raw.is_est;
    s_pass.decimated   = s_cdu_fr.raw.decimated;
    s_pass.est_k       = (uint8_t)s_cdu_fr.raw.est_k;
    s_pass.y_cached    = (uint8_t)(s_cdu_fr.y_cached ? 1u : 0u);
    s_pass.c_cached    = (uint8_t)(s_cdu_fr.c_cached ? 1u : 0u);
    s_pass.photo_style = s5_photo_style_read();
    s_pass.action      = (uint8_t)s_cdu_plan.action;
    s_pass.skip_step   = (uint8_t)s_cdu_plan.skip_step;
    s_pass.slice_count = (uint8_t)s_cdu_plan.slice_count;
    for (uint32_t i = 0u; i < s_cdu_plan.slice_count && i < S5_PHOTO_MAX_SLICES; ++i)
        s_pass.slices[i] = s_cdu_plan.slices[i];

    int any_modified = 0;
    int any_partial  = 0;

    for (uint32_t i = 0u; i < S5_PHOTO_MAX_EFFECTS; ++i) {
        const S5PhotoSlot *sl = &s_slots[i];
        if (!sl->used || !sl->active || !sl->spec.process)
            continue;
        uint32_t mw = sl->spec.min_w ? (uint32_t)sl->spec.min_w : 1024u;
        uint32_t mh = sl->spec.min_h ? (uint32_t)sl->spec.min_h : 512u;
        if (s_cdu_fr.raw.w < mw || s_cdu_fr.raw.h < mh)
            continue;
        if (!s_cdu_fr.raw.is_nv16 && (sl->spec.flags & S5_PHOTO_FLAG_NV12) == 0u)
            continue;
        if (s_cdu_fr.raw.decimated && (sl->spec.flags & S5_PHOTO_FLAG_DECIMATED_NV16) == 0u)
            continue;

        s_pass.modified        = 0u;
        s_pass.touched_partial = 0u;
        sl->spec.process(sl->spec.ctx, &s_pass);
        if (s_pass.modified) {
            any_modified = 1;
            if (s_pass.touched_partial)
                any_partial = 1;
        }
    }

    if (any_modified) {
        s5_dsb_sy();
        uint32_t post_fp = core_cdu_fp_cb(&s_cdu_fr, any_partial ? 1 : 0);
        s5_cdu_commit_pass(&s_cdu_tracker, &s_cdu_fr, &s_cdu_plan, s_cfg_gen, post_fp);
    }
}

static uint32_t core_cdu_hook_a(void *param) {
    if (s_active_count != 0u && param) {
        s5_cdu_lock_acquire(&s_cdu_lock, &s_photo_mini_api);
        photo_dispatch_cdu('A', param);
        s5_cdu_lock_release(&s_cdu_lock);
    }
    return s_next_cdu_a ? s_next_cdu_a(param) : 0x12Cu;
}

static uint32_t core_cdu_hook_b(void *param) {
    if (s_active_count != 0u && param) {
        s5_cdu_lock_acquire(&s_cdu_lock, &s_photo_mini_api);
        photo_dispatch_cdu('B', param);
        s5_cdu_lock_release(&s_cdu_lock);
    }
    return s_next_cdu_b ? s_next_cdu_b(param) : 0x12Cu;
}

static int photo_ensure_hooks_unlocked(void) {
    if (s_hooks_installed)
        return 0;

    /* Assign Core's shared photo hooks to owner -1 so hot-unloading an individual
     * plugin never tears down shared CDU/DAG hooks while another plugin still uses them! */
    s5_hook_set_loading_owner(-1);

    int rc_a = s5_hook_bl(S5_VA_CDU_ENC_CALL_A, (void *)core_cdu_hook_a,
                          &s_hk_cdu_a, (void **)&s_next_cdu_a);
    int rc_b = s5_hook_bl(S5_VA_CDU_ENC_CALL_B, (void *)core_cdu_hook_b,
                          &s_hk_cdu_b, (void **)&s_next_cdu_b);
    (void)s5_hook_bl(S5_VA_DAG_BUILD_NORMAL, (void *)core_dag_hook_norm,
                     &s_hk_dag_norm, (void **)&s_next_dag_norm);
    (void)s5_hook_bl(S5_VA_DAG_BUILD_ALT, (void *)core_dag_hook_alt,
                     &s_hk_dag_alt, (void **)&s_next_dag_alt);

    s5_hook_set_loading_owner(s_photo_loading_owner);

    if (rc_a != S5_HOOK_OK && rc_b != S5_HOOK_OK)
        return -1;
    s_hooks_installed = 1u;
    return 0;
}

void s5_photo_init(void) {
    __builtin_memset(s_slots, 0, sizeof(s_slots));
    s_cdu_lock.next       = 0u;
    s_cdu_lock.now        = 0u;
    s5_cdu_tracker_reset(&s_cdu_tracker);
    s_active_count        = 0u;
    s_dag_refcount        = 0u;
    s_dag_ser_hits        = 0u;
    s_cfg_gen             = 1u;
    s_photo_loading_owner = -1;
    s_hooks_installed     = 0u;
    s_hk_cdu_a            = S5_HOOK_INVALID_ID;
    s_hk_cdu_b            = S5_HOOK_INVALID_ID;
    s_hk_dag_norm         = S5_HOOK_INVALID_ID;
    s_hk_dag_alt          = S5_HOOK_INVALID_ID;
    s_next_cdu_a          = 0;
    s_next_cdu_b          = 0;
    s_next_dag_norm       = 0;
    s_next_dag_alt        = 0;
#ifdef S5_HOST_TEST
    s_host_fp_cb          = 0;
    s_host_fp_ctx         = 0;
#endif
}

void s5_photo_shutdown(void) {
    s5_cdu_lock_acquire(&s_cdu_lock, &s_photo_mini_api);
    __builtin_memset(s_slots, 0, sizeof(s_slots));
    s_active_count    = 0u;
    s_dag_refcount    = 0u;
    s_hooks_installed = 0u;
    s_hk_cdu_a        = S5_HOOK_INVALID_ID;
    s_hk_cdu_b        = S5_HOOK_INVALID_ID;
    s_hk_dag_norm     = S5_HOOK_INVALID_ID;
    s_hk_dag_alt      = S5_HOOK_INVALID_ID;
    s_next_cdu_a      = 0;
    s_next_cdu_b      = 0;
    s_next_dag_norm   = 0;
    s_next_dag_alt    = 0;
    s5_cdu_lock_release(&s_cdu_lock);
}

void s5_photo_set_loading_owner(int32_t owner_slot) {
    s_photo_loading_owner = owner_slot;
}

S5PhotoHandle s5_photo_register(const S5PhotoEffectSpec *spec) {
    if (!spec || !spec->process)
        return S5_PHOTO_INVALID_HANDLE;

    int32_t owner = s_photo_loading_owner;
#ifndef S5_HOST_TEST
    if (owner < 0)
        owner = s5_plugin_find_owner_by_pc((uintptr_t)__builtin_return_address(0));
#endif

    if (photo_ensure_hooks_unlocked() != 0)
        return S5_PHOTO_INVALID_HANDLE;

    S5PhotoHandle out = S5_PHOTO_INVALID_HANDLE;
    s5_cdu_lock_acquire(&s_cdu_lock, &s_photo_mini_api);
    for (uint32_t i = 0u; i < S5_PHOTO_MAX_EFFECTS; ++i) {
        if (!s_slots[i].used) {
            s_slots[i].used       = 1u;
            s_slots[i].active     = 1u;
            s_slots[i].owner_slot = (int8_t)owner;
            s_slots[i].spec       = *spec;
            photo_recalc_counts_locked();
            s_cfg_gen++;
            out = (S5PhotoHandle)i;
            break;
        }
    }
    s5_cdu_lock_release(&s_cdu_lock);
    return out;
}

int s5_photo_unregister(S5PhotoHandle h) {
    if (h < 0 || (uint32_t)h >= S5_PHOTO_MAX_EFFECTS)
        return -1;
    s5_cdu_lock_acquire(&s_cdu_lock, &s_photo_mini_api);
    if (!s_slots[h].used) {
        s5_cdu_lock_release(&s_cdu_lock);
        return -1;
    }
    s_slots[h].used         = 0u;
    s_slots[h].active       = 0u;
    s_slots[h].owner_slot   = -1;
    s_slots[h].spec.process = 0;
    s_slots[h].spec.ctx     = 0;
    photo_recalc_counts_locked();
    s_cfg_gen++;
    s5_cdu_lock_release(&s_cdu_lock);
    return 0;
}

int s5_photo_set_active(S5PhotoHandle h, int active) {
    if (h < 0 || (uint32_t)h >= S5_PHOTO_MAX_EFFECTS)
        return -1;
    s5_cdu_lock_acquire(&s_cdu_lock, &s_photo_mini_api);
    if (!s_slots[h].used) {
        s5_cdu_lock_release(&s_cdu_lock);
        return -1;
    }
    uint8_t next = active ? 1u : 0u;
    if (s_slots[h].active != next) {
        s_slots[h].active = next;
        photo_recalc_counts_locked();
        s_cfg_gen++;
    }
    s5_cdu_lock_release(&s_cdu_lock);
    return 0;
}

void s5_photo_notify_cfg_changed(S5PhotoHandle h) {
    (void)h;
    s5_atomic_fetch_add_u32(&s_cfg_gen, 1u);
}

void s5_photo_release_owner(int32_t owner_slot) {
    if (owner_slot < 0)
        return;
    s5_cdu_lock_acquire(&s_cdu_lock, &s_photo_mini_api);
    int changed = 0;
    for (uint32_t i = 0u; i < S5_PHOTO_MAX_EFFECTS; ++i) {
        if (s_slots[i].used && (int32_t)s_slots[i].owner_slot == owner_slot) {
            s_slots[i].used         = 0u;
            s_slots[i].active       = 0u;
            s_slots[i].owner_slot   = -1;
            s_slots[i].spec.process = 0;
            s_slots[i].spec.ctx     = 0;
            changed = 1;
        }
    }
    if (changed) {
        photo_recalc_counts_locked();
        s_cfg_gen++;
    }
    s5_cdu_lock_release(&s_cdu_lock);
}

uint32_t s5_photo_get_dag_stats(uint32_t *out_refcount) {
    if (out_refcount)
        *out_refcount = s_dag_refcount;
    return s_dag_ser_hits;
}

#ifdef S5_HOST_TEST
void s5_photo_test_cdu_dispatch(uint8_t site, void *param) {
    if (s_active_count == 0u || !param)
        return;
    s5_cdu_lock_acquire(&s_cdu_lock, &s_photo_mini_api);
    photo_dispatch_cdu(site, param);
    s5_cdu_lock_release(&s_cdu_lock);
}

uint32_t s5_photo_test_dag_dispatch(void *ctx, uint32_t *out_count) {
    if (s_dag_refcount == 0u)
        return 0u;
    uint32_t added = s5_still_dag_serialize_cdu(ctx, out_count);
    s_dag_ser_hits += added;
    return added;
}
#endif
