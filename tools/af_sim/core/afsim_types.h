/*
 * afsim_types.h — Internal Simulator Engine Types (Plant, Evaluator, Reference Baselines, OOD)
 *
 * Candidate plugins MUST NOT include this file — they use `afsim_candidate_abi.h` exclusively!
 */
#ifndef AFSIM_TYPES_H
#define AFSIM_TYPES_H

#include "afsim_candidate_abi.h"

#ifdef __cplusplus
extern "C" {
#endif

#define AFSIM_MAX_FRAMES    600
#define AFSIM_MAX_LENSES    16
#define AFSIM_MAX_SCENARIOS 32
#define AFSIM_OOD_COUNT     64

/* Optical standard 1x DoF CoC threshold for 35mm full-frame (mm) */
#define AFSIM_COC_1DOF_MM   0.030f

typedef enum {
    OPTICS_MODE_FAST = 0,     /* Tier A-Fast: Analytical 49-zone multi-layer OTF */
    OPTICS_MODE_2D   = 1      /* Tier A-2D: 406x270 Y-plane render + 49-zone FIR */
} S5OpticsMode;

/* Privileged ground truth (ONLY visible to evaluator, Sony PDAF sensor model, and Oracle!) */
typedef struct {
    float    subject_z_m;         /* true subject distance (m) */
    float    subject_vz_mps;      /* true radial velocity dZ/dt (m/s) */
    float    subject_x_norm;      /* normalized center X in [0..1] */
    float    subject_y_norm;      /* normalized center Y in [0..1] */
    float    subject_w_m;         /* physical subject width (m) */
    float    subject_h_m;         /* physical subject height (m) */
    float    subject_tex;         /* texture contrast [0.1..1.0] */
    float    subject_spec_slope;  /* native HF/LF spectral slope [0.45..2.2] (anti-constant cheat!) */
    float    subject_face_frac;   /* face height fraction of subject height */

    uint8_t  occ_active;          /* foreground occluder present */
    float    occ_z_m;             /* occluder distance (m) */
    float    occ_x_norm, occ_y_norm;
    float    occ_w_norm, occ_h_norm;
    float    occ_tex;
    float    occ_spec_slope;

    uint8_t  dist_active;         /* secondary distractor/person */
    float    dist_z_m;
    float    dist_x_norm, dist_y_norm;
    float    dist_w_norm, dist_h_norm;
    float    dist_tex;
    float    dist_spec_slope;

    float    bg_z_m;              /* background distance (m) */
    float    bg_tex;              /* background contrast clutter [0.1..1.0] */
    float    bg_spec_slope;

    /* Domain randomization: exposure steps, flicker, camera global pan/tilt */
    float    iso;                 /* sensor ISO (100..12800) */
    float    ae_gain;             /* AE exposure gain multiplier [0.65..1.50] (step/drift!) */
    float    flicker_amp;         /* LED flicker depth [0..0.30] */
    float    flicker_hz;          /* 100 Hz or 120 Hz */
    float    pan_x_px;            /* cumulative global camera pan offset (px) */
    float    pan_y_px;            /* cumulative global camera tilt offset (px) */
    float    pan_speed_px_s;      /* instantaneous global pan speed (px/s) */

    /* Derived ground truth in lens coordinates (computed by plant) */
    float    true_diopter;        /* 1 / subject_z_m */
    int32_t  true_target_pos;     /* exact focus encoder pos for subject_z_m */
    float    lens_diopter;        /* current true optical focus diopter (for GT scoring) */
    float    obs_lens_diopter;    /* lagged exposure-window focus diopter (for ISP contrast in hw_strict!) */
    float    coc_mm;              /* signed CoC on sensor (mm); + = subject closer than focus */
    float    err_dof;             /* signed defocus in DoF multiples (coc_mm / 0.030) */
    uint8_t  is_step_event;       /* 1 on frame of abrupt target jump / sudden entry */
    uint8_t  is_static_eval;      /* 1 when subject is static (for hunting measurement) */
    uint8_t  is_motion_eval;      /* 1 when subject is actively moving in Z */
    uint8_t  blackout;            /* 1 during stills burst blackout */
} S5WorldFrame;

/* Multi-lens physical & protocol profile (PRIVATE to plant/evaluator — never given to candidates!) */
typedef struct {
    char       id[32];
    char       name[48];
    float      focal_mm;          /* nominal focal length (mm) */
    float      f_num_open;        /* max aperture f-number */
    float      f_num_work;        /* working aperture f-number */
    float      mfd_m;             /* minimum focus distance (m) -> D_max = 1/mfd_m */
    float      breathing_pct;     /* focal length shrinkage at MFD */
    float      sa_asymmetry;      /* SIGNED front/back SA asymmetry [-0.30..+0.30] (can be neg/0!) */
    float      mtf_peak;          /* optical peak sharpness multiplier [0.75..1.0] */

    /* Nonlinear encoder mapping */
    int32_t    far_lim;           /* encoder step at infinity */
    int32_t    near_lim;          /* encoder step at MFD (may be < far_lim if inverted!) */
    float      curve_gamma;       /* nonlinearity in [0.0..0.45] */

    /* 2nd-order actuator dynamics + bus timing */
    float      v_max_sps;         /* physical max slew speed (steps/s) */
    float      vid_vmax_sps;      /* stock firmware Video AF-C speed cap (steps/s) */
    float      a_max_sps2;        /* physical max acceleration (steps/s^2) */
    float      cmd_latency_ms;    /* L-mount bus + actuator transport delay (ms) */
    float      backlash_steps;    /* mechanical reversal deadband (steps) */
    float      settle_jitter;     /* encoder read/mechanical jitter (steps rms) */
    uint16_t   wobble_min;
    uint16_t   wobble_max;

    /* DFD support class */
    S5DfdClass dfd_class;
    float      dfd_noise_scale;
} S5LensProfile;

/* Standardized scenario descriptor (PRIVATE to plant/evaluator!) */
typedef struct {
    char              id[32];
    char              name[48];
    char              track[16];  /* DYNAMIC / RACK / TRACK / STATIC / BURST / OOD */
    S5AfOperatingMode op_mode;
    uint32_t          num_frames;
    float             fps;
    float             init_focus_z_m;
    uint32_t          seed;
    void             *user_data;  /* optional OOD procedural spec */
    void (*gen_frame)(uint32_t f, float t_s, const S5LensProfile *lens, const void *ud, S5WorldFrame *out);
} S5ScenarioSpec;

/* Comprehensive lens-invariant optical KPIs */
typedef struct {
    char     controller_id[32];
    char     lens_id[32];
    char     scenario_id[32];
    char     track[16];
    char     suite[8];            /* "dev" or "ood" */
    uint32_t num_frames;

    float    hit_1dof_pct;
    float    hit_05dof_pct;
    float    rms_dof;
    float    p95_dof;
    float    motion_rms_dof;

    float    t_react_ms;
    float    t_settle_ms;
    float    wrong_way_pct;
    float    overshoot_dof;

    float    hunt_dof_p90;
    float    static_travel_dof_s;
    float    occ_false_jump_pct;
    float    static_travel_steps_s;

    float    est_cpu_ms;
    uint32_t dropped_frames;      /* frames throttled because est_cpu_ms > 1000/fps */
    uint32_t cmd_1d_cnt;
    uint32_t cmd_1e_cnt;
    uint32_t cmd_1c_cnt;
} S5EpisodeMetrics;

/* Internal controller wrapper (supports both zero-cheat candidates & privileged baselines) */
typedef struct S5Controller S5Controller;
struct S5Controller {
    char id[32];
    int  privileged; /* 0 = strict zero-cheat (S5PublicCameraInfo + S5AfObs ONLY); 1 = Sony/Oracle */
    void *ctx;
    void (*reset)(S5Controller *self, const S5PublicCameraInfo *pub_cam,
                  const S5LensProfile *priv_lens, uint32_t seed);
    void (*step)(S5Controller *self, const S5AfObs *obs, const S5WorldFrame *priv_gt, S5LensCmd *out_cmd);
    float (*est_cpu_ms)(S5Controller *self);
    void (*destroy)(S5Controller *self);
};

/* ---- Lens physics helpers (afsim_lenses.c) ---- */
int   afsim_get_lens_count(void);
const S5LensProfile *afsim_get_lens(int idx);
const S5LensProfile *afsim_find_lens(const char *id);
void  afsim_make_public_cam_info(const S5LensProfile *lens, const S5ScenarioSpec *sc, S5PublicCameraInfo *out);

int32_t afsim_diopter_to_step(const S5LensProfile *lens, float diopter);
float   afsim_step_to_diopter(const S5LensProfile *lens, float step);
float   afsim_effective_focal_mm(const S5LensProfile *lens, float focus_diopter);
float   afsim_signed_coc_mm(const S5LensProfile *lens, float obj_diopter, float focus_diopter);
float   afsim_signed_err_dof(const S5LensProfile *lens, float obj_diopter, float focus_diopter);
float   afsim_dof_steps_at(const S5LensProfile *lens, float focus_diopter);

/* ---- Motor plant (afsim_lenses.c) ---- */
#define AFSIM_CMD_QUEUE_CAP 32
typedef struct {
    double   pos;
    double   vel;
    double   pos_frame_avg;   /* mean lens position during this frame's exposure */
    double   pos_hist[4];     /* ring of recent frame-average positions for 1.5f optical lag */
    uint32_t pos_hist_n;
    double   backlash_state;
    int8_t   last_dir;
    double   wobble_center;
    int      wobble_active;

    struct {
        double    exec_time_s;
        S5LensCmd cmd;
        int       valid;
    } q[AFSIM_CMD_QUEUE_CAP];
    int      q_head;
    int      q_tail;
    S5LensCmd active_cmd;
    double   sim_time_s;
    uint32_t rng;
} S5MotorPlant;

void afsim_motor_init(S5MotorPlant *m, const S5LensProfile *lens, float init_z_m, uint32_t seed);
void afsim_motor_enqueue_delayed(S5MotorPlant *m, const S5LensProfile *lens,
                                 const S5LensCmd *cmd, float extra_delay_ms);
void afsim_motor_step_frame(S5MotorPlant *m, const S5LensProfile *lens, float dt_s);

/* ---- Optical / DFD / CDNN sensor plant (afsim_optics.c & afsim_scene2d.c) ---- */
typedef struct {
    S5OpticsMode mode;
    int      hw_strict;       /* 1 = real DC-S5 hardware fidelity (z=0..5 live, 1.5f opt lag, stale DFD) */
    uint32_t rng;
    float    prev_hf[AFSIM_NUM_ZONES];
    float    prev_lf[AFSIM_NUM_ZONES];
    int32_t  prev_enc;
    int32_t  prev_exp_enc;    /* previous exposure-window lens position for realistic 2-frame DFD */
    int      has_prev;

    /* Stale-latched DFD state matching real DC-S5 0x08B25CAC+0x708 / 0x08B26450+0x220 */
    int32_t  dfd_latched_tgt;
    uint8_t  dfd_latched_conf;
    uint8_t  dfd_latched_valid;
    uint32_t dfd_seq;
    S5ZoneStat frozen_zones[AFSIM_NUM_ZONES];
    int      frozen_inited;

    S5CdnnBox cdnn_pending;
    S5CdnnBox cdnn_latched;
    uint32_t  cdnn_ready_frame;
    uint32_t  cdnn_next_capture_frame;
    uint8_t   cdnn_roi_phase;

    /* 2D Y-plane rendering workspace (natural 1/f textures + lighting variation) */
    uint8_t  *y_buf;
    float    *work_img;
    float    *work_tmp;
    float    *tex_sub;
    float    *tex_occ;
    float    *tex_bg;
    float     sub_luma_bias;
    float     bg_luma_bias;
    float     light_grad_x;
    float     light_grad_y;
    uint32_t  y_seq;
} S5SensorPlant;

void afsim_sensor_init(S5SensorPlant *s, S5OpticsMode mode, uint32_t seed);
void afsim_sensor_free(S5SensorPlant *s);
void afsim_sensor_observe(S5SensorPlant *s,
                          const S5LensProfile *lens,
                          const S5MotorPlant *motor,
                          const S5WorldFrame *wf,
                          uint32_t frame_idx,
                          float fps,
                          S5AfOperatingMode op_mode,
                          S5AfObs *obs);

void afsim_scene2d_alloc(S5SensorPlant *s, uint32_t seed);
void afsim_scene2d_free(S5SensorPlant *s);
void afsim_scene2d_render_and_measure(S5SensorPlant *s,
                                      const S5LensProfile *lens,
                                      const S5WorldFrame *wf,
                                      uint32_t frame_idx,
                                      float t_s,
                                      S5AfObs *obs);

/* ---- Dev Scenarios (afsim_scenarios.c) ---- */
int   afsim_get_scenario_count(void);
const S5ScenarioSpec *afsim_get_scenario(int idx);
const S5ScenarioSpec *afsim_find_scenario(const char *id);

/* ---- 64-Scenario Blind OOD Holdout Suite (afsim_ood.c) ---- */
typedef struct {
    S5LensProfile  lens;
    S5ScenarioSpec sc;
    /* Procedural parameters owned by this episode */
    float    z0, z1, z2, z3;
    float    t1, t2;
    float    x0, vx, y0, vy;
    float    sub_w, sub_h, sub_tex, sub_spec;
    float    bg_z, bg_tex, bg_spec;
    float    iso, flick_amp, flick_hz;
    float    ae_step_t, ae_step_val;
    float    pan_vx, pan_vy;
    int      has_occ;
    float    occ_t0, occ_t1, occ_z, occ_tex, occ_spec;
    int      is_step_mode;
    uint32_t step_f1, step_f2;
} S5OodEpisode;

int  afsim_ood_get_count(void);
void afsim_ood_build_episode(int idx, S5OodEpisode *out);

/* ---- Reference controllers & candidate wrapper (afsim_baselines.c) ---- */
void afsim_make_stock_s5_controller(S5Controller *out);
void afsim_make_sony_pdaf_controller(S5Controller *out);
void afsim_make_physics_oracle_controller(S5Controller *out);
void afsim_wrap_candidate_controller(S5CandidateController *cand, S5Controller *out);

/* ---- Episode runner & evaluator (afsim_runner.c) ---- */
typedef struct {
    uint32_t frame_idx;
    float    t_s;
    float    true_z_m;
    float    lens_z_m;
    int32_t  true_pos;
    int32_t  enc_pos;
    float    err_dof;
    uint8_t  cmd_id;
    uint8_t  af_state;
    uint8_t  dfd_valid;
    uint8_t  occ_active;
    int32_t  dfd_tgt;
    uint16_t z_hf;
    uint16_t z_lf;
    uint8_t  cdnn_valid;
} S5FrameTraceRow;

void afsim_run_episode(S5Controller *ctrl,
                       const S5LensProfile *lens,
                       const S5ScenarioSpec *sc,
                       S5OpticsMode opt_mode,
                       int hw_strict,
                       const char *suite_tag,
                       uint32_t seed_offset,
                       S5EpisodeMetrics *out_metrics,
                       S5FrameTraceRow *out_trace,
                       uint8_t *out_sample_y);

static inline uint32_t afsim_rng_u32(uint32_t *st) {
    uint32_t x = *st ? *st : 0x9E3779B9u;
    x ^= x << 13;
    x ^= x >> 17;
    x ^= x << 5;
    *st = x;
    return x;
}

static inline float afsim_rng_f01(uint32_t *st) {
    return (float)(afsim_rng_u32(st) >> 8) * (1.0f / 16777216.0f);
}

static inline float afsim_rng_gauss(uint32_t *st) {
    float s = afsim_rng_f01(st) + afsim_rng_f01(st) + afsim_rng_f01(st)
            + afsim_rng_f01(st) + afsim_rng_f01(st) + afsim_rng_f01(st) - 3.0f;
    return s * 1.41421356f;
}

#ifdef __cplusplus
}
#endif
#endif /* AFSIM_TYPES_H */
