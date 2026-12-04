/*
 * afsim_sil_target.c — Dual-Compiled (Host x86_64 + ARMv7 Cortex-A7 Thumb-2) SIL Test Harness
 *
 * Proves our Tier D Software-in-the-Loop (SIL) pipeline:
 *   1. The EXACT SAME zero-FPU, integer/fixed-point AF-C controller function compiles to:
 *        - Host x86_64 shared library (`sil_host_ctrl.so`) for Tier A batch runs
 *        - ARMv7 Cortex-A7 Thumb-2 binary (`sil_arm_ctrl.bin`) for QEMU real-firmware SIL
 *   2. Inside QEMU Cortex-A7, `sil_arm_batch_run()` iterates an entire episode (e.g. 60-300 frames)
 *      in ONE single QEMU resume, calling the compiled controller AND invoking REAL Panasonic
 *      `03_program.bin @ 0x0661143E` (lens drive staging -> `0x0661139A` -> `0x0664F5BA`),
 *      recording both `S5LensCmd` AND the staged real S5 bus RAM (`0x090C60C0..D6`)!
 */
#include "../core/afsim_candidate_abi.h"
#include <stdint.h>

/* Compact fixed-point observation record for zero-padding Host <-> ARMv7 ABI parity */
typedef struct {
    int32_t  encoder_pos;
    int32_t  prev_pos;
    int32_t  far_lim;
    int32_t  near_lim;
    int32_t  dfd_tgt_pos;
    uint32_t motor_vmax_sps;
    uint16_t zone_hf;
    uint16_t zone_lf;
    uint16_t wobble_min;
    uint16_t wobble_max;
    uint8_t  dfd_valid;
    uint8_t  dfd_conf;
    uint8_t  op_mode;
    uint8_t  blackout;
} SilCompactObs;

typedef struct {
    int32_t  prev_pos;
    int32_t  last_tgt;
    uint32_t prev_c;
    uint8_t  wobble_dir;
    uint8_t  state;
    uint8_t  inited;
    uint8_t  pad;
} SilCtrlState;

/* Captured real 03_program.bin @ 0x0661143E -> 0x0664F5BA staging record per frame */
typedef struct {
    S5LensCmd cmd;
    uint32_t  fw_cmd_id;       /* r0 passed to 0x0664F5BA by real 0x0661143E */
    int32_t   bus_tgt_60c0;    /* *(int32_t*)0x090C60C0 */
    uint32_t  bus_spd_60cc;    /* *(uint32_t*)0x090C60CC */
    uint16_t  bus_amp_60d2;    /* *(uint16_t*)0x090C60D2 */
    int16_t   bus_shf_60d4;    /* *(int16_t*)0x090C60D4 */
    uint8_t   bus_dir_60d6;    /* *(uint8_t*)0x090C60D6 */
    uint8_t   pad[3];
} SilFrameResult;

static int32_t clamp_i32(int32_t v, int32_t lo, int32_t hi) {
    if (v < lo) return lo;
    if (v > hi) return hi;
    return v;
}

/*
 * Pure Zero-FPU, integer-only reference controller shared byte-for-byte between Host and ARMv7.
 * Exercises ALL 4 real firmware lens commands: HOLD (0), ABS (0x1C), SPEED (0x1D), WOBBLE (0x1E), STOP (0x22).
 */
void sil_ctrl_step(SilCtrlState *st, const SilCompactObs *obs, S5LensCmd *out) {
    out->cmd_id = AF_CMD_HOLD;
    out->wobble_dir = 0;
    out->wobble_amp = 0;
    out->wobble_shift = 0;
    out->rel_steps = 0;
    out->target_pos = obs->encoder_pos;
    out->speed_sps = 0;
    out->af_state_dbg = 4;
    out->reserved[0] = 0; out->reserved[1] = 0; out->reserved[2] = 0;

    if (obs->blackout) {
        out->cmd_id = AF_CMD_STOP_22;
        out->af_state_dbg = 0;
        return;
    }

    int32_t lo = (obs->far_lim < obs->near_lim) ? obs->far_lim : obs->near_lim;
    int32_t hi = (obs->far_lim > obs->near_lim) ? obs->far_lim : obs->near_lim;
    uint32_t c_now = (uint32_t)obs->zone_hf + ((uint32_t)obs->zone_lf >> 1);

    if (!st->inited) {
        st->prev_pos = obs->encoder_pos;
        st->last_tgt = obs->encoder_pos;
        st->prev_c = c_now;
        st->wobble_dir = 0;
        st->state = 2;
        st->inited = 1;
    }

    if (obs->dfd_valid && obs->dfd_conf >= 45u) {
        int32_t tgt = clamp_i32(obs->dfd_tgt_pos, lo, hi);
        int32_t err = tgt - obs->encoder_pos;
        int32_t aerr = err < 0 ? -err : err;
        if (aerr > 2000) {
            out->cmd_id = AF_CMD_ABS_1C;
            out->target_pos = tgt;
            out->speed_sps = obs->motor_vmax_sps;
            out->af_state_dbg = 3;
            st->state = 3;
            st->last_tgt = tgt;
        } else if (aerr > 120) {
            uint32_t spd = (uint32_t)aerr * 30u;
            if (spd > obs->motor_vmax_sps) spd = obs->motor_vmax_sps;
            if (spd < 6000u) spd = 6000u;
            out->cmd_id = AF_CMD_SPEED_1D;
            out->target_pos = tgt;
            out->speed_sps = spd;
            out->af_state_dbg = 3;
            st->state = 3;
            st->last_tgt = tgt;
        } else {
            out->cmd_id = AF_CMD_STOP_22;
            out->af_state_dbg = 4;
            st->state = 4;
        }
    } else {
        /* Wobble probe when DFD unavailable */
        int32_t ds = obs->encoder_pos - st->prev_pos;
        int32_t dc = (int32_t)c_now - (int32_t)st->prev_c;
        int16_t shf = 0;
        if (ds != 0 && (dc > 60 || dc < -60)) {
            int32_t dir_good = ((dc > 0) == (ds > 0)) ? 1 : -1;
            shf = (int16_t)(dir_good * 120);
        }
        uint16_t amp = obs->wobble_min < 80u ? 80u : obs->wobble_min;
        if (amp > obs->wobble_max) amp = obs->wobble_max;
        out->cmd_id = AF_CMD_WOBBLE_1E;
        out->wobble_dir = st->wobble_dir;
        out->wobble_amp = amp;
        out->wobble_shift = shf;
        out->af_state_dbg = 2;
        st->wobble_dir ^= 1u;
        st->state = 2;
    }

    st->prev_pos = obs->encoder_pos;
    st->prev_c = c_now;
}

#ifdef __arm__
/*
 * ARMv7 Cortex-A7 Firmware-in-the-Loop Batch Driver.
 * Runs inside QEMU with real 03_program.bin @ 0x06280000!
 *
 * Calls real Panasonic `0x0661143E(0)` after populating real S5 AF RAM structs so that
 * `0x0661143E -> 0x0661139A -> 0x0664F5BA` executes genuine Panasonic Thumb-2 instructions
 * and packs parameters into `0x090C60C0..D6`.
 */
typedef void (*FwStageFn)(uint32_t);

/* Shared scratch mailbox where our QEMU HLE stub at 0x0664F5BA records r0 (cmd_id) */
#define SIL_LAST_FW_CMD_VA  0x07206F00u

__attribute__((section(".text.entry")))
uint32_t sil_arm_batch_run(const SilCompactObs *obs_arr, uint32_t n_frames, SilFrameResult *res_arr) {
    SilCtrlState st;
    st.prev_pos = 0; st.last_tgt = 0; st.prev_c = 0;
    st.wobble_dir = 0; st.state = 2; st.inited = 0; st.pad = 0;

    volatile uint8_t  *af_ctx_base  = (volatile uint8_t *)0x08B25CACu;
    volatile uint8_t  *wob_base     = (volatile uint8_t *)0x08B30E10u;
    volatile uint8_t  *bus_base     = (volatile uint8_t *)0x090C5D30u;
    volatile uint32_t *last_fw_cmd  = (volatile uint32_t *)SIL_LAST_FW_CMD_VA;
    FwStageFn fw_stage = (FwStageFn)(0x0661143Eu | 1u);

    for (uint32_t i = 0; i < n_frames; i++) {
        S5LensCmd cmd;
        sil_ctrl_step(&st, &obs_arr[i], &cmd);

        /* Clear bus capture slots before invoking real 0x0661143E */
        *last_fw_cmd = 0u;
        *(volatile int32_t  *)(bus_base + 0x390u) = 0;
        *(volatile uint32_t *)(bus_base + 0x39Cu) = 0;
        *(volatile uint16_t *)(bus_base + 0x3A2u) = 0;
        *(volatile int16_t  *)(bus_base + 0x3A4u) = 0;
        *(volatile uint8_t  *)(bus_base + 0x3A6u) = 0;

        /* Ensure real 0x0661143E gate [0x090C5D30+0x49C] == 0 and mode_400 == 5 (L-mount) */
        *(volatile uint8_t *)(bus_base + 0x49Cu) = 0;
        *(volatile uint8_t *)(bus_base + 0x400u) = 5;

        /* Stage request into real Panasonic 0x08B25CAC & 0x08B30E10 fields */
        uint8_t req_type = 0u;
        if (cmd.cmd_id == AF_CMD_ABS_1C) {
            req_type = 1u;
            *(volatile int32_t *)(af_ctx_base + 0x564u) = cmd.target_pos;
        } else if (cmd.cmd_id == AF_CMD_SPEED_1D) {
            req_type = 2u;
            *(volatile int32_t  *)(af_ctx_base + 0x564u) = cmd.target_pos;
            *(volatile uint32_t *)(af_ctx_base + 0x00Cu) = cmd.speed_sps;
        } else if (cmd.cmd_id == AF_CMD_WOBBLE_1E) {
            req_type = 4u;
            *(volatile uint16_t *)(wob_base + 0x00u) = cmd.wobble_amp;
            *(volatile int16_t  *)(wob_base + 0x04u) = cmd.wobble_shift;
            *(volatile uint8_t  *)(wob_base + 0x10u) = cmd.wobble_dir;
            *(volatile uint8_t  *)(wob_base + 0xC1u) = 0u;
        } else if (cmd.cmd_id == AF_CMD_STOP_22) {
            req_type = 6u;
        }
        *(volatile uint8_t *)(af_ctx_base + 0x54Bu) = req_type;

        /* Execute REAL Panasonic 03_program.bin @ 0x0661143E -> 0x0661139A -> 0x0664F5BA! */
        fw_stage(0u);

        res_arr[i].cmd          = cmd;
        res_arr[i].fw_cmd_id    = *last_fw_cmd;
        res_arr[i].bus_tgt_60c0 = *(volatile int32_t  *)(bus_base + 0x390u);
        res_arr[i].bus_spd_60cc = *(volatile uint32_t *)(bus_base + 0x39Cu);
        res_arr[i].bus_amp_60d2 = *(volatile uint16_t *)(bus_base + 0x3A2u);
        res_arr[i].bus_shf_60d4 = *(volatile int16_t  *)(bus_base + 0x3A4u);
        res_arr[i].bus_dir_60d6 = *(volatile uint8_t  *)(bus_base + 0x3A6u);
        res_arr[i].pad[0] = 0; res_arr[i].pad[1] = 0; res_arr[i].pad[2] = 0;
    }
    return n_frames;
}
#else
/* Host x86_64 reference batch runner for bit-exact comparison against ARMv7 QEMU */
uint32_t sil_host_batch_run(const SilCompactObs *obs_arr, uint32_t n_frames, S5LensCmd *cmd_arr) {
    SilCtrlState st;
    st.prev_pos = 0; st.last_tgt = 0; st.prev_c = 0;
    st.wobble_dir = 0; st.state = 2; st.inited = 0; st.pad = 0;
    for (uint32_t i = 0; i < n_frames; i++) {
        sil_ctrl_step(&st, &obs_arr[i], &cmd_arr[i]);
    }
    return n_frames;
}
#endif
