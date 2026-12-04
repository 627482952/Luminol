/*
 * afsim_sil_target.c — Dual-Compiled (Host x86_64 + ARMv7 Cortex-A7 Thumb-2) Zero-FPU Fixed-Point VP-MHE SIL Target
 *
 * Proves our Tier D Software-in-the-Loop (SIL) pipeline for the next-gen Arch-F VP-MHE + Cauchy DFD architecture:
 *   1. The EXACT SAME zero-FPU, integer/fixed-point (Q12) VP-MHE + Cauchy DFD controller compiles to:
 *        - Host x86_64 shared library (`sil_host_ctrl.so`) for reference verification
 *        - ARMv7 Cortex-A7 Thumb-2 binary (`sil_arm_ctrl.bin`) for QEMU real-firmware SIL
 *      with `-Wall -Wextra -Werror -mno-unaligned-access -mgeneral-regs-only` and stack <= 1,024 B!
 *   2. Inside QEMU Cortex-A7, `sil_arm_batch_run()` iterates an entire episode (e.g. 150 frames)
 *      in ONE single QEMU resume, running the fixed-point VP-MHE solver AND invoking REAL Panasonic
 *      `03_program.bin @ 0x0661143E` (lens drive staging -> `0x0661139A` -> `0x0664F5BA`),
 *      recording both `S5LensCmd` AND the staged real S5 bus RAM (`0x090C60C0..D6`)!
 */
#include "../core/afsim_candidate_abi.h"
#include <stdint.h>

#define SIL_MHE_WIN 6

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

/* Zero-FPU Fixed-Point VP-MHE + Cauchy DFD Controller State (compact: ~180 B for <=1024 B stack budget!) */
typedef struct {
    int32_t  h_s[SIL_MHE_WIN];
    uint16_t h_hf[SIL_MHE_WIN];
    uint16_t h_lf[SIL_MHE_WIN];
    int32_t  h_dfd_tgt[SIL_MHE_WIN];
    uint8_t  h_dfd_w[SIL_MHE_WIN];
    uint8_t  h_n;
    uint8_t  wobble_dir;
    uint8_t  state;
    uint8_t  inited;
    int32_t  s_hat;
    int32_t  v_hat_spf;   /* steps per frame (60fps fixed-point) */
    int32_t  dof_st;
    int32_t  prev_pos;
    uint32_t prev_c;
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

static int32_t abs_i32(int32_t v) {
    return v < 0 ? -v : v;
}

/* Q10 Lorentzian optical defocus basis (Zero-FPU integer counterpart to arch_f basis_hf / basis_lf) */
static uint32_t basis_hf_q10(int32_t err_st, int32_t dof_st) {
    int32_t ae = abs_i32(err_st);
    if (ae > 16 * dof_st) return 4u;
    /* u_q8 = (ae * 301) / dof_st  (~1.176 * err/dof in Q8) */
    uint32_t u = ((uint32_t)ae * 301u) / (uint32_t)(dof_st > 16 ? dof_st : 16);
    uint32_t u2 = (u * u) >> 8; /* Q8 */
    uint32_t den = 256u + u2;
    return (1024u * 256u) / den;
}

static uint32_t basis_lf_q10(int32_t err_st, int32_t dof_st) {
    int32_t ae = abs_i32(err_st);
    if (ae > 32 * dof_st) return 8u;
    /* u_q8 = (ae * 94) / dof_st  (~0.365 * err/dof in Q8) */
    uint32_t u = ((uint32_t)ae * 94u) / (uint32_t)(dof_st > 16 ? dof_st : 16);
    uint32_t u2 = (u * u) >> 8;
    uint32_t den = 256u + u2;
    return (1024u * 256u) / den;
}

/*
 * Zero-FPU Fixed-Point Variable-Projection MHE + Cauchy DFD Cost Evaluator.
 * Eliminates nuisance amplitudes (A_hf, A_lf) analytically in integer arithmetic and fuses
 * Cauchy-bounded hardware DFD measurements when valid.
 */
static uint32_t eval_vpmhe_fixed(const SilCtrlState *st, int32_t s_now, int32_t v_spf) {
    uint32_t ph[SIL_MHE_WIN], pl[SIL_MHE_WIN];
    uint32_t ph_y = 0u, ph_ph = 1u, pl_y = 0u, pl_pl = 1u;
    int32_t dof = st->dof_st;

    for (uint8_t k = 0u; k < st->h_n; k++) {
        int32_t s_star = s_now - v_spf * (int32_t)k;
        int32_t err = st->h_s[k] - s_star;
        uint32_t bh = basis_hf_q10(err, dof);
        uint32_t bl = basis_lf_q10(err, dof);
        ph[k] = bh;
        pl[k] = bl;
        ph_y  += ((uint32_t)st->h_hf[k] * bh) >> 6;
        ph_ph += (bh * bh) >> 6;
        pl_y  += ((uint32_t)st->h_lf[k] * bl) >> 6;
        pl_pl += (bl * bl) >> 6;
    }

    uint32_t a_hf = ph_y / ph_ph;
    uint32_t a_lf = pl_y / pl_pl;
    if (a_hf > 12000u) a_hf = 12000u;
    if (a_lf > 10000u) a_lf = 10000u;

    uint32_t cost = 0u;
    for (uint8_t k = 0u; k < st->h_n; k++) {
        int32_t pred_h = (int32_t)((a_hf * ph[k]) >> 10);
        int32_t pred_l = (int32_t)((a_lf * pl[k]) >> 10);
        int32_t rh = (int32_t)st->h_hf[k] - pred_h;
        int32_t rl = (int32_t)st->h_lf[k] - pred_l;
        uint32_t rh_s = (uint32_t)(abs_i32(rh) >> 4);
        uint32_t rl_s = (uint32_t)(abs_i32(rl) >> 4);
        cost += (rh_s * rh_s) + ((rl_s * rl_s) >> 1);

        /* Cauchy-bounded hardware DFD residual (saturates outliers!) */
        if (st->h_dfd_w[k] > 0u) {
            int32_t s_star = s_now - v_spf * (int32_t)k;
            int32_t de = abs_i32(s_star - st->h_dfd_tgt[k]);
            int32_t dz = dof >> 1;
            if (de > dz) {
                uint32_t rd = (uint32_t)((de - dz) * 16) / (uint32_t)(dof > 16 ? dof : 16);
                if (rd > 256u) rd = 256u;
                uint32_t rd2 = rd * rd;
                uint32_t c_dfd = (rd2 * (uint32_t)st->h_dfd_w[k]) / (128u + (rd2 >> 1));
                cost += c_dfd;
            }
        }
    }

    /* Gentle quadratic motion prior around (s_pred, v_pred) */
    int32_t s_pred = st->s_hat + st->v_hat_spf;
    uint32_t ds = (uint32_t)abs_i32(s_now - s_pred) / (uint32_t)(dof > 16 ? dof : 16);
    uint32_t dv = (uint32_t)abs_i32(v_spf - st->v_hat_spf) / (uint32_t)(dof > 16 ? dof : 16);
    if (ds > 64u) ds = 64u;
    if (dv > 64u) dv = 64u;
    cost += (ds * ds * 4u) + (dv * dv * 2u);
    return cost;
}

/*
 * Pure Zero-FPU, integer-only Arch-F VP-MHE + Cauchy DFD controller shared byte-for-byte
 * between Host x86_64 and ARMv7 Cortex-A7.
 * Exercises ALL 4 real firmware lens commands: ABS (0x1C), SPEED (0x1D), WOBBLE (0x1E), STOP (0x22).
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
    int32_t span = hi - lo;
    uint32_t c_now = (uint32_t)obs->zone_hf + ((uint32_t)obs->zone_lf >> 1);

    if (!st->inited) {
        st->h_n = 0u;
        st->s_hat = obs->encoder_pos;
        st->v_hat_spf = 0;
        st->dof_st = clamp_i32(span / 80, 120, 900);
        st->prev_pos = obs->encoder_pos;
        st->prev_c = c_now;
        st->wobble_dir = 0u;
        st->state = 2u;
        st->inited = 1u;
    }

    /* Push observation into fixed-point VP-MHE ring buffer */
    for (int k = SIL_MHE_WIN - 1; k > 0; k--) {
        st->h_s[k] = st->h_s[k - 1];
        st->h_hf[k] = st->h_hf[k - 1];
        st->h_lf[k] = st->h_lf[k - 1];
        st->h_dfd_tgt[k] = st->h_dfd_tgt[k - 1];
        st->h_dfd_w[k] = st->h_dfd_w[k - 1];
    }
    st->h_s[0] = obs->encoder_pos;
    st->h_hf[0] = obs->zone_hf > 180u ? (uint16_t)(obs->zone_hf - 180u) : 0u;
    st->h_lf[0] = obs->zone_lf > 240u ? (uint16_t)(obs->zone_lf - 240u) : 0u;
    int32_t dfd_clamped = clamp_i32(obs->dfd_tgt_pos, lo, hi);
    int32_t dfd_delta = dfd_clamped - obs->encoder_pos;
    if (obs->dfd_valid && obs->dfd_conf >= 35u && obs->dfd_conf <= 94u && abs_i32(dfd_delta) >= (st->dof_st >> 2)) {
        st->h_dfd_tgt[0] = dfd_clamped;
        st->h_dfd_w[0] = obs->dfd_conf;
    } else {
        st->h_dfd_tgt[0] = obs->encoder_pos;
        st->h_dfd_w[0] = 0u;
    }
    if (st->h_n < SIL_MHE_WIN) st->h_n++;

    /* Run compact Zero-FPU VP-MHE 2D search over (s, v) */
    int32_t s_pred = clamp_i32(st->s_hat + st->v_hat_spf, lo, hi);
    int32_t best_s = s_pred;
    int32_t best_v = st->v_hat_spf;
    if (st->h_n >= 3u) {
        static const int8_t ds_k[5] = { -3, -1, 0, 1, 3 };
        static const int8_t dv_k[3] = { -1, 0, 1 };
        uint32_t best_cost = 0xFFFFFFFFu;
        int32_t step_s = st->dof_st;
        int32_t step_v = st->dof_st >> 1;
        for (int i = 0; i < 5; i++) {
            int32_t sc = clamp_i32(s_pred + (int32_t)ds_k[i] * step_s, lo, hi);
            for (int j = 0; j < 3; j++) {
                int32_t vc = clamp_i32(st->v_hat_spf + (int32_t)dv_k[j] * step_v, -2000, 2000);
                uint32_t cost = eval_vpmhe_fixed(st, sc, vc);
                if (cost < best_cost) { best_cost = cost; best_s = sc; best_v = vc; }
            }
        }
        /* Hardware DFD signed-defocus candidate inside VP-MHE */
        if (st->h_dfd_w[0] > 0u) {
            uint32_t cost = eval_vpmhe_fixed(st, dfd_clamped, 0);
            if (cost < best_cost) { best_cost = cost; best_s = dfd_clamped; best_v = 0; }
        }
        st->s_hat = (s_pred + best_s) >> 1;
        st->v_hat_spf = (st->v_hat_spf * 2 + best_v) / 3;
    } else {
        st->s_hat = (st->h_dfd_w[0] > 0u) ? dfd_clamped : obs->encoder_pos;
    }

    if (obs->dfd_valid && obs->dfd_conf >= 45u) {
        /* Lead-compensated DFD + VP-MHE fused drive command */
        int32_t tgt = (abs_i32(dfd_delta) > 2000) ? dfd_clamped : clamp_i32((dfd_clamped * 3 + st->s_hat) >> 2, lo, hi);
        int32_t err = tgt - obs->encoder_pos;
        int32_t aerr = abs_i32(err);
        if (aerr > 2000) {
            out->cmd_id = AF_CMD_ABS_1C;
            out->target_pos = tgt;
            out->speed_sps = obs->motor_vmax_sps;
            out->af_state_dbg = 3;
            st->state = 3u;
        } else if (aerr > 120) {
            uint32_t spd = (uint32_t)aerr * 30u;
            if (spd > obs->motor_vmax_sps) spd = obs->motor_vmax_sps;
            if (spd < 6000u) spd = 6000u;
            out->cmd_id = AF_CMD_SPEED_1D;
            out->target_pos = tgt;
            out->speed_sps = spd;
            out->af_state_dbg = 3;
            st->state = 3u;
        } else {
            out->cmd_id = AF_CMD_STOP_22;
            out->af_state_dbg = 4;
            st->state = 4u;
        }
    } else {
        /* VP-MHE active-excitation wobble drive when DFD unavailable (3rd-party / NoDFD lenses!) */
        int32_t delta_mhe = (st->s_hat + st->v_hat_spf) - obs->encoder_pos;
        int32_t shf_i = clamp_i32(delta_mhe, -240, 240);
        if (shf_i == 0) {
            int32_t ds = obs->encoder_pos - st->prev_pos;
            int32_t dc = (int32_t)c_now - (int32_t)st->prev_c;
            if (ds != 0 && (dc > 60 || dc < -60)) {
                shf_i = (((dc > 0) == (ds > 0)) ? 120 : -120);
            }
        }
        uint16_t amp = obs->wobble_min < 80u ? 80u : obs->wobble_min;
        if (amp > obs->wobble_max) amp = obs->wobble_max;
        out->cmd_id = AF_CMD_WOBBLE_1E;
        out->wobble_dir = st->wobble_dir;
        out->wobble_amp = amp;
        out->wobble_shift = (int16_t)shf_i;
        out->af_state_dbg = 2;
        st->wobble_dir ^= 1u;
        st->state = 2u;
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
    st.h_n = 0u; st.wobble_dir = 0u; st.state = 2u; st.inited = 0u;
    st.s_hat = 0; st.v_hat_spf = 0; st.dof_st = 200; st.prev_pos = 0; st.prev_c = 0u;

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
    st.h_n = 0u; st.wobble_dir = 0u; st.state = 2u; st.inited = 0u;
    st.s_hat = 0; st.v_hat_spf = 0; st.dof_st = 200; st.prev_pos = 0; st.prev_c = 0u;
    for (uint32_t i = 0; i < n_frames; i++) {
        sil_ctrl_step(&st, &obs_arr[i], &cmd_arr[i]);
    }
    return n_frames;
}
#endif
