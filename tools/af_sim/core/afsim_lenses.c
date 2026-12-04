/*
 * afsim_lenses.c — Multi-Lens Physical & Protocol Plant Library (8 L-Mount Archetypes)
 *
 * Models:
 *   - Thin-lens CoC & DoF with focus breathing
 *   - Nonlinear diopter <-> encoder step curves (including inverted polarity)
 *   - 600 Hz sub-stepped 2nd-order motor kinematics (v_max, a_max, backlash, cmd latency)
 *   - Authentic 0x0661139A command execution (0x1C, 0x1D, 0x1E, 0x1F, 0x22)
 */
#include "afsim_types.h"
#include <math.h>
#include <string.h>

static const S5LensProfile k_lenses[] = {
    /* 1. LUMIX S 50mm f/1.8 — Real-HW Calibrated Anchor (golden_vid_afc.json + testP8) */
    {
        .id              = "lumix_s_50_18",
        .name            = "LUMIX S 50mm F1.8 (Calibrated)",
        .focal_mm        = 50.0f,
        .f_num_open      = 1.8f,
        .f_num_work      = 1.8f,
        .mfd_m           = 0.45f,
        .breathing_pct   = 0.04f,
        .sa_asymmetry    = 0.22f,
        .mtf_peak        = 0.96f,
        .far_lim         = 8371,
        .near_lim        = 41665,
        .curve_gamma     = 0.14f,
        .v_max_sps       = 122600.0f, /* Real HW physical slew */
        .vid_vmax_sps    = 62640.0f,  /* Measured testP8_stock_grp2 max */
        .a_max_sps2      = 2400000.0f,/* Measured p90 accel */
        .cmd_latency_ms  = 9.0f,
        .backlash_steps  = 3.0f,
        .settle_jitter   = 2.0f,
        .wobble_min      = 25,
        .wobble_max      = 816,
        .dfd_class       = DFD_CLASS_NATIVE_FULL,
        .dfd_noise_scale = 1.0f
    },
    /* 2. LUMIX S 20-60mm f/3.5-5.6 @ 20mm (Wide, deep DoF, STM motor) */
    {
        .id              = "lumix_20_60_w",
        .name            = "LUMIX S 20-60mm @ 20mm F3.5",
        .focal_mm        = 20.0f,
        .f_num_open      = 3.5f,
        .f_num_work      = 3.5f,
        .mfd_m           = 0.15f,
        .breathing_pct   = 0.06f,
        .sa_asymmetry    = 0.18f,
        .mtf_peak        = 0.90f,
        .far_lim         = 4200,
        .near_lim        = 26800,
        .curve_gamma     = 0.20f,
        .v_max_sps       = 68000.0f,
        .vid_vmax_sps    = 42000.0f,
        .a_max_sps2      = 1200000.0f,
        .cmd_latency_ms  = 11.0f,
        .backlash_steps  = 6.0f,
        .settle_jitter   = 2.5f,
        .wobble_min      = 18,
        .wobble_max      = 640,
        .dfd_class       = DFD_CLASS_NATIVE_FULL,
        .dfd_noise_scale = 1.05f
    },
    /* 3. LUMIX S 20-60mm f/3.5-5.6 @ 60mm (Dark f/5.6, near-zero SA stopped down, STM) */
    {
        .id              = "lumix_20_60_t",
        .name            = "LUMIX S 20-60mm @ 60mm F5.6",
        .focal_mm        = 60.0f,
        .f_num_open      = 5.6f,
        .f_num_work      = 5.6f,
        .mfd_m           = 0.40f,
        .breathing_pct   = 0.07f,
        .sa_asymmetry    = 0.03f,      /* Stopped down -> near-zero SA! */
        .mtf_peak        = 0.87f,
        .far_lim         = 5100,
        .near_lim        = 34500,
        .curve_gamma     = 0.18f,
        .v_max_sps       = 64000.0f,
        .vid_vmax_sps    = 38000.0f,
        .a_max_sps2      = 1050000.0f,
        .cmd_latency_ms  = 12.0f,
        .backlash_steps  = 8.0f,
        .settle_jitter   = 3.0f,
        .wobble_min      = 22,
        .wobble_max      = 720,
        .dfd_class       = DFD_CLASS_NATIVE_FULL,
        .dfd_noise_scale = 1.20f
    },
    /* 4. Sigma 85mm f/1.4 DG DN Art (Razor-thin DoF, heavy glass, NO native DFD!) */
    {
        .id              = "sigma_85_14_art",
        .name            = "Sigma 85mm F1.4 Art (3rd-Party No-DFD)",
        .focal_mm        = 85.0f,
        .f_num_open      = 1.4f,
        .f_num_work      = 1.4f,
        .mfd_m           = 0.85f,
        .breathing_pct   = 0.11f,
        .sa_asymmetry    = 0.25f,
        .mtf_peak        = 0.98f,
        .far_lim         = 6000,
        .near_lim        = 48000,
        .curve_gamma     = 0.22f,
        .v_max_sps       = 78000.0f,
        .vid_vmax_sps    = 46000.0f,
        .a_max_sps2      = 850000.0f,  /* heavy glass inertia */
        .cmd_latency_ms  = 17.0f,      /* 3rd-party protocol latency */
        .backlash_steps  = 18.0f,      /* STM gear backlash */
        .settle_jitter   = 4.0f,
        .wobble_min      = 32,
        .wobble_max      = 920,
        .dfd_class       = DFD_CLASS_NONE,
        .dfd_noise_scale = 3.0f
    },
    /* 5. LUMIX S PRO 70-200mm f/2.8 @ 200mm (Extreme tele compression, dual linear) */
    {
        .id              = "lumix_70_200_28",
        .name            = "LUMIX S PRO 70-200mm @ 200mm F2.8",
        .focal_mm        = 200.0f,
        .f_num_open      = 2.8f,
        .f_num_work      = 2.8f,
        .mfd_m           = 0.95f,
        .breathing_pct   = 0.05f,
        .sa_asymmetry    = 0.20f,
        .mtf_peak        = 0.95f,
        .far_lim         = 10000,
        .near_lim        = 62000,
        .curve_gamma     = 0.25f,
        .v_max_sps       = 165000.0f, /* fast dual-linear motor */
        .vid_vmax_sps    = 88000.0f,
        .a_max_sps2      = 3200000.0f,
        .cmd_latency_ms  = 8.0f,
        .backlash_steps  = 2.0f,
        .settle_jitter   = 2.5f,
        .wobble_min      = 30,
        .wobble_max      = 1050,
        .dfd_class       = DFD_CLASS_NATIVE_FULL,
        .dfd_noise_scale = 1.0f
    },
    /* 6. Sigma 24-70mm f/2.8 DG DN Art @ 70mm (3rd-party, NEGATIVE SA sign, coarse DFD) */
    {
        .id              = "sigma_24_70_28",
        .name            = "Sigma 24-70mm F2.8 @ 70mm (Neg-SA Coarse)",
        .focal_mm        = 70.0f,
        .f_num_open      = 2.8f,
        .f_num_work      = 2.8f,
        .mfd_m           = 0.38f,
        .breathing_pct   = 0.09f,
        .sa_asymmetry    = -0.16f,     /* OPPOSITE SA sign (over-corrected bokeh)! */
        .mtf_peak        = 0.93f,
        .far_lim         = 5500,
        .near_lim        = 44000,
        .curve_gamma     = 0.19f,
        .v_max_sps       = 84000.0f,
        .vid_vmax_sps    = 50000.0f,
        .a_max_sps2      = 1100000.0f,
        .cmd_latency_ms  = 15.0f,
        .backlash_steps  = 14.0f,
        .settle_jitter   = 3.5f,
        .wobble_min      = 28,
        .wobble_max      = 880,
        .dfd_class       = DFD_CLASS_COARSE,
        .dfd_noise_scale = 2.4f
    },
    /* 7. 100mm f/2.8 Macro (Huge stroke, heavy slow motor, extreme breathing) */
    {
        .id              = "macro_100_28",
        .name            = "100mm F2.8 Macro (Long-Throw Slow)",
        .focal_mm        = 100.0f,
        .f_num_open      = 2.8f,
        .f_num_work      = 2.8f,
        .mfd_m           = 0.25f,
        .breathing_pct   = 0.18f,
        .sa_asymmetry    = 0.15f,
        .mtf_peak        = 0.97f,
        .far_lim         = 4000,
        .near_lim        = 76000,
        .curve_gamma     = 0.30f,
        .v_max_sps       = 56000.0f,
        .vid_vmax_sps    = 36000.0f,
        .a_max_sps2      = 600000.0f,
        .cmd_latency_ms  = 14.0f,
        .backlash_steps  = 12.0f,
        .settle_jitter   = 3.0f,
        .wobble_min      = 24,
        .wobble_max      = 780,
        .dfd_class       = DFD_CLASS_NATIVE_FULL,
        .dfd_noise_scale = 1.15f
    },
    /* 8. Inverted-Encoder Stress Lens (far_lim > near_lim! Tests polarity bugs) */
    {
        .id              = "stress_inv_35_14",
        .name            = "35mm F1.4 Inverted-Encoder (No-DFD Stress)",
        .focal_mm        = 35.0f,
        .f_num_open      = 1.4f,
        .f_num_work      = 1.4f,
        .mfd_m           = 0.30f,
        .breathing_pct   = 0.08f,
        .sa_asymmetry    = 0.12f,
        .mtf_peak        = 0.92f,
        .far_lim         = 46000,     /* INVERTED: infinity at HIGH encoder value! */
        .near_lim        = 9000,      /* MFD at LOW encoder value! */
        .curve_gamma     = 0.16f,
        .v_max_sps       = 92000.0f,
        .vid_vmax_sps    = 54000.0f,
        .a_max_sps2      = 1500000.0f,
        .cmd_latency_ms  = 16.0f,
        .backlash_steps  = 16.0f,
        .settle_jitter   = 3.0f,
        .wobble_min      = 24,
        .wobble_max      = 820,
        .dfd_class       = DFD_CLASS_NONE,
        .dfd_noise_scale = 3.0f
    }
};

static const int k_num_lenses = (int)(sizeof(k_lenses) / sizeof(k_lenses[0]));

int afsim_get_lens_count(void) { return k_num_lenses; }

const S5LensProfile *afsim_get_lens(int idx) {
    if (idx < 0 || idx >= k_num_lenses) return NULL;
    return &k_lenses[idx];
}

const S5LensProfile *afsim_find_lens(const char *id) {
    if (!id) return NULL;
    for (int i = 0; i < k_num_lenses; i++) {
        if (strcmp(k_lenses[i].id, id) == 0) return &k_lenses[i];
    }
    return NULL;
}

void afsim_make_public_cam_info(const S5LensProfile *lens, const S5ScenarioSpec *sc, S5PublicCameraInfo *out) {
    memset(out, 0, sizeof(*out));
    out->far_lim        = lens->far_lim;
    out->near_lim       = lens->near_lim;
    out->focal_mm       = (uint16_t)lroundf(lens->focal_mm);
    out->av_x100        = (uint16_t)lroundf(lens->f_num_work * 100.0f);
    out->wobble_min     = lens->wobble_min;
    out->wobble_max     = lens->wobble_max;
    out->motor_vmax_sps = (uint32_t)lroundf(lens->v_max_sps);
    out->vid_vmax_sps   = (uint32_t)lroundf(lens->vid_vmax_sps);
    out->dfd_class      = (uint8_t)lens->dfd_class;
    out->op_mode        = (uint8_t)sc->op_mode;
    out->fps            = sc->fps;
}

static inline float clampf(float x, float lo, float hi) {
    return x < lo ? lo : (x > hi ? hi : x);
}

int32_t afsim_diopter_to_step(const S5LensProfile *lens, float diopter) {
    float d_max = 1.0f / lens->mfd_m;
    float u = clampf(diopter / d_max, 0.0f, 1.0f);
    float g = lens->curve_gamma;
    float mapped = (1.0f - g) * u + g * powf(u, 1.35f);
    float span = (float)(lens->near_lim - lens->far_lim);
    return (int32_t)lroundf((float)lens->far_lim + span * mapped);
}

float afsim_step_to_diopter(const S5LensProfile *lens, float step) {
    float d_max = 1.0f / lens->mfd_m;
    float span = (float)(lens->near_lim - lens->far_lim);
    if (fabsf(span) < 1.0f) return 0.0f;
    float y = clampf((step - (float)lens->far_lim) / span, 0.0f, 1.0f);
    float g = lens->curve_gamma;
    if (g <= 1e-5f) return y * d_max;
    /* Newton-Raphson inversion of (1-g)*u + g*u^1.35 = y */
    float u = y;
    for (int it = 0; it < 5; it++) {
        float u35 = (u > 1e-7f) ? powf(u, 0.35f) : 0.0f;
        float f = (1.0f - g) * u + g * u * u35 - y;
        float df = (1.0f - g) + 1.35f * g * u35;
        if (df < 1e-5f) break;
        u = clampf(u - f / df, 0.0f, 1.0f);
    }
    return u * d_max;
}

float afsim_effective_focal_mm(const S5LensProfile *lens, float focus_diopter) {
    float d_max = 1.0f / lens->mfd_m;
    float u = clampf(focus_diopter / d_max, 0.0f, 1.0f);
    return lens->focal_mm * (1.0f - lens->breathing_pct * u);
}

float afsim_signed_coc_mm(const S5LensProfile *lens, float obj_diopter, float focus_diopter) {
    /*
     * Thin-lens CoC diameter on 35mm sensor (mm):
     *   c = (f_eff^2 / N) * (D_obj - D_focus) / (1 - f_m * D_focus)
     * Positive means object is CLOSER (larger diopter) than current lens focus.
     */
    float f = afsim_effective_focal_mm(lens, focus_diopter);
    float f_m = f * 0.001f;
    float denom = 1.0f - f_m * focus_diopter;
    if (denom < 0.25f) denom = 0.25f;
    float dd = obj_diopter - focus_diopter;
    return (f * f / lens->f_num_work) * 0.001f * (dd / denom);
}

float afsim_signed_err_dof(const S5LensProfile *lens, float obj_diopter, float focus_diopter) {
    return afsim_signed_coc_mm(lens, obj_diopter, focus_diopter) / AFSIM_COC_1DOF_MM;
}

float afsim_dof_steps_at(const S5LensProfile *lens, float focus_diopter) {
    /* Steps corresponding to 1x DoF around focus_diopter */
    float f = afsim_effective_focal_mm(lens, focus_diopter);
    float f_m = f * 0.001f;
    float denom = 1.0f - f_m * focus_diopter;
    if (denom < 0.25f) denom = 0.25f;
    float dd_1dof = AFSIM_COC_1DOF_MM * lens->f_num_work * denom / (f * f * 0.001f);
    int32_t s0 = afsim_diopter_to_step(lens, focus_diopter);
    int32_t s1 = afsim_diopter_to_step(lens, focus_diopter + dd_1dof);
    float ds = fabsf((float)(s1 - s0));
    return ds < 5.0f ? 5.0f : ds;
}

/* ---- 2nd-Order Motor Plant with Backlash & Bus Latency ---- */

static inline double clamp_lens_pos(const S5LensProfile *lens, double p) {
    double lo = (double)(lens->far_lim < lens->near_lim ? lens->far_lim : lens->near_lim);
    double hi = (double)(lens->far_lim > lens->near_lim ? lens->far_lim : lens->near_lim);
    if (p < lo) return lo;
    if (p > hi) return hi;
    return p;
}

void afsim_motor_init(S5MotorPlant *m, const S5LensProfile *lens, float init_z_m, uint32_t seed) {
    memset(m, 0, sizeof(*m));
    float d0 = (init_z_m > 0.05f) ? (1.0f / init_z_m) : 0.0f;
    m->pos = (double)afsim_diopter_to_step(lens, d0);
    m->pos_frame_avg = m->pos;
    for (int i = 0; i < 4; i++) m->pos_hist[i] = m->pos;
    m->pos_hist_n = 0u;
    m->wobble_center = m->pos;
    m->rng = seed ? seed : 0x12345678u;
}

void afsim_motor_enqueue_delayed(S5MotorPlant *m, const S5LensProfile *lens,
                                 const S5LensCmd *cmd, float extra_delay_ms) {
    int next_tail = (m->q_tail + 1) % AFSIM_CMD_QUEUE_CAP;
    if (next_tail == m->q_head) {
        /* Drop oldest queued command if overflow */
        m->q_head = (m->q_head + 1) % AFSIM_CMD_QUEUE_CAP;
    }
    double total_ms = (double)lens->cmd_latency_ms + (extra_delay_ms > 0.0f ? (double)extra_delay_ms : 0.0);
    m->q[m->q_tail].exec_time_s = m->sim_time_s + total_ms * 0.001;
    m->q[m->q_tail].cmd = *cmd;
    m->q[m->q_tail].valid = 1;
    m->q_tail = next_tail;
}

static void apply_command_latch(S5MotorPlant *m, const S5LensProfile *lens, const S5LensCmd *cmd) {
    S5LensCmd c = *cmd;
    if (c.cmd_id == AF_CMD_WOBBLE_1E) {
        /* Exact firmware 0x066114CA half-shift parity */
        int16_t s = c.wobble_shift;
        int16_t half_s = c.wobble_dir ? (int16_t)(s / 2) : (int16_t)(s - (s / 2));
        if (!m->wobble_active) {
            m->wobble_center = m->pos;
            m->wobble_active = 1;
        }
        m->wobble_center = clamp_lens_pos(lens, m->wobble_center + (double)half_s);
        double dir_sign = c.wobble_dir ? 1.0 : -1.0;
        double target = clamp_lens_pos(lens, m->wobble_center + dir_sign * (double)c.wobble_amp);
        c.target_pos = (int32_t)llround(target);
        c.speed_sps = (uint32_t)lens->v_max_sps;
    } else if (c.cmd_id == AF_CMD_REL_1F) {
        m->wobble_active = 0;
        c.target_pos = (int32_t)llround(clamp_lens_pos(lens, m->pos + (double)c.rel_steps));
        c.speed_sps = (uint32_t)lens->v_max_sps;
    } else if (c.cmd_id == AF_CMD_ABS_1C) {
        m->wobble_active = 0;
        c.target_pos = (int32_t)llround(clamp_lens_pos(lens, (double)c.target_pos));
        c.speed_sps = (uint32_t)lens->v_max_sps;
    } else if (c.cmd_id == AF_CMD_SPEED_1D) {
        m->wobble_active = 0;
        c.target_pos = (int32_t)llround(clamp_lens_pos(lens, (double)c.target_pos));
        if (c.speed_sps == 0 || (float)c.speed_sps > lens->v_max_sps)
            c.speed_sps = (uint32_t)lens->v_max_sps;
    } else {
        m->wobble_active = 0;
    }
    m->active_cmd = c;
}

void afsim_motor_step_frame(S5MotorPlant *m, const S5LensProfile *lens, float dt_s) {
    const int substeps = 10; /* 600 Hz physics */
    double h = (double)dt_s / (double)substeps;
    double a_max = (double)lens->a_max_sps2;
    double v_phys = (double)lens->v_max_sps;
    double half_bl = 0.5 * (double)lens->backlash_steps;

    double pos_sum = 0.0;
    for (int k = 0; k < substeps; k++) {
        m->sim_time_s += h;
        /* Dequeue commands whose bus latency has elapsed */
        while (m->q_head != m->q_tail && m->q[m->q_head].valid &&
               m->q[m->q_head].exec_time_s <= m->sim_time_s + 1e-9) {
            apply_command_latch(m, lens, &m->q[m->q_head].cmd);
            m->q[m->q_head].valid = 0;
            m->q_head = (m->q_head + 1) % AFSIM_CMD_QUEUE_CAP;
        }

        uint8_t cid = m->active_cmd.cmd_id;
        double v_des = 0.0;
        if (cid == AF_CMD_HOLD || cid == AF_CMD_STOP_22) {
            v_des = 0.0;
        } else {
            double err = (double)m->active_cmd.target_pos - m->pos;
            double dist = fabs(err);
            double v_cap = (double)m->active_cmd.speed_sps;
            if (v_cap > v_phys) v_cap = v_phys;
            if (dist < 0.5) {
                v_des = 0.0;
            } else {
                /* Time-optimal braking curve: v_brake = sqrt(2 * a_max * dist) */
                double v_brake = sqrt(2.0 * a_max * dist);
                double v_step = dist / h;
                double v_mag = v_cap;
                if (v_brake < v_mag) v_mag = v_brake;
                if (v_step < v_mag) v_mag = v_step;
                v_des = (err > 0.0) ? v_mag : -v_mag;
            }
        }

        /* Acceleration limit */
        double dv = v_des - m->vel;
        double max_dv = a_max * h;
        if (dv > max_dv) dv = max_dv;
        if (dv < -max_dv) dv = -max_dv;
        m->vel += dv;

        double dx = m->vel * h;
        /* Mechanical backlash deadband absorption on direction change */
        if (half_bl > 0.01 && fabs(dx) > 1e-9) {
            double new_bl = m->backlash_state + dx;
            if (new_bl > half_bl) {
                dx = new_bl - half_bl;
                m->backlash_state = half_bl;
            } else if (new_bl < -half_bl) {
                dx = new_bl + half_bl;
                m->backlash_state = -half_bl;
            } else {
                m->backlash_state = new_bl;
                dx = 0.0;
            }
        }

        double prev_p = m->pos;
        m->pos = clamp_lens_pos(lens, m->pos + dx);
        if (m->pos == prev_p && fabs(dx) > 0.5) {
            m->vel = 0.0; /* hit hard end-stop */
        }
        pos_sum += m->pos;
    }
    m->pos_frame_avg = pos_sum / (double)substeps;
    m->pos_hist[3] = m->pos_hist[2];
    m->pos_hist[2] = m->pos_hist[1];
    m->pos_hist[1] = m->pos_hist[0];
    m->pos_hist[0] = m->pos_frame_avg;
    m->pos_hist_n++;
}

int32_t afsim_motor_read_encoder(S5MotorPlant *m, const S5LensProfile *lens) {
    double jitter = (double)lens->settle_jitter * (double)afsim_rng_gauss(&m->rng);
    double p = clamp_lens_pos(lens, m->pos + jitter);
    return (int32_t)llround(p);
}
