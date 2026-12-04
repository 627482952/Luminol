/*
 * cand_smoke_dummy.c — Minimal Zero-Cheat Candidate Plugin Reference Template
 *
 * Strictly includes ONLY `afsim_candidate_abi.h` (never afsim_types.h, never links libafsim.so).
 * Used to end-to-end test:
 *   - Candidate ABI hard isolation & `nm -u` symbol audit
 *   - Real DC-S5 406x270 pixel replay gate
 *   - Dev + 64-scenario Blind OOD + Anti-Minor-Gain rejection gate
 *   - Compute-latency closed-loop penalty
 */
#include "../core/afsim_candidate_abi.h"
#include <stdlib.h>
#include <string.h>

typedef struct {
    S5PublicCameraInfo cam;
    int32_t prev_pos;
    uint32_t prev_c;
    uint8_t wobble_dir;
    uint8_t inited;
} DummyCtx;

static int32_t clamp_i32(int32_t v, int32_t lo, int32_t hi) {
    return v < lo ? lo : (v > hi ? hi : v);
}

static void dummy_reset(S5CandidateController *self, const S5PublicCameraInfo *cam) {
    DummyCtx *c = (DummyCtx *)self->ctx;
    memset(c, 0, sizeof(*c));
    c->cam = *cam;
}

static void dummy_step(S5CandidateController *self, const S5AfObs *obs, S5LensCmd *out) {
    DummyCtx *c = (DummyCtx *)self->ctx;
    memset(out, 0, sizeof(*out));
    if (obs->blackout) {
        out->cmd_id = AF_CMD_HOLD;
        return;
    }
    int32_t lo = obs->far_lim < obs->near_lim ? obs->far_lim : obs->near_lim;
    int32_t hi = obs->far_lim > obs->near_lim ? obs->far_lim : obs->near_lim;
    int z = obs->active_zone < AFSIM_NUM_ZONES ? obs->active_zone : 24;
    uint32_t c_now = (uint32_t)obs->zones[z].hf + ((uint32_t)obs->zones[z].lf >> 1);
    if (!c->inited) {
        c->prev_pos = obs->encoder_pos;
        c->prev_c = c_now;
        c->inited = 1;
    }
    if (obs->dfd_valid && obs->dfd_conf >= 55u) {
        int32_t tgt = clamp_i32(obs->dfd_tgt_pos, lo, hi);
        int32_t err = tgt - obs->encoder_pos;
        if (err < 0) err = -err;
        if (err > 140) {
            out->cmd_id = AF_CMD_SPEED_1D;
            out->target_pos = tgt;
            out->speed_sps = c->cam.motor_vmax_sps * 8u / 10u;
            out->af_state_dbg = 3;
            c->prev_pos = obs->encoder_pos;
            c->prev_c = c_now;
            return;
        }
    }
    int32_t ds = obs->encoder_pos - c->prev_pos;
    int32_t dc = (int32_t)c_now - (int32_t)c->prev_c;
    int16_t shf = 0;
    if (ds != 0 && (dc > 80 || dc < -80)) {
        shf = (((dc > 0) == (ds > 0)) ? 1 : -1) * 90;
    }
    out->cmd_id = AF_CMD_WOBBLE_1E;
    out->wobble_dir = c->wobble_dir;
    out->wobble_amp = c->cam.wobble_min < 70u ? 70u : c->cam.wobble_min;
    if (out->wobble_amp > c->cam.wobble_max) out->wobble_amp = c->cam.wobble_max;
    out->wobble_shift = shf;
    out->af_state_dbg = 2;
    c->wobble_dir ^= 1u;
    c->prev_pos = obs->encoder_pos;
    c->prev_c = c_now;
}

static float dummy_cpu_ms(S5CandidateController *self) {
    (void)self;
    return 1.20f;
}

static void dummy_destroy(S5CandidateController *self) {
    free(self->ctx);
    self->ctx = NULL;
}

void afsim_create_candidate(S5CandidateController *out) {
    memset(out, 0, sizeof(*out));
    out->abi_version = AFSIM_CANDIDATE_ABI_VER;
    memcpy(out->id, "smoke_dummy", 12);
    out->ctx = calloc(1, sizeof(DummyCtx));
    out->reset = dummy_reset;
    out->step = dummy_step;
    out->est_cpu_ms = dummy_cpu_ms;
    out->destroy = dummy_destroy;
}
