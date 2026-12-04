/*
 * afsim_types.h — Core ABI for Next-Gen Lumix DC-S5 AF-C Simulation & Verification
 *
 * Strictly separates:
 *   1. Zero-cheat hardware observables (`S5AfObs`) matching real MC801 V2.90 RAM/ISP/CDNN
 *   2. Universal L-Mount lens commands (`S5LensCmd`) matching real 0x0661143E -> 0x0661139A
 *   3. Ground-truth optical/3D world state (`S5WorldFrame`) quarantined in plant/evaluator
 *   4. Multi-lens physical & protocol profiles (`S5LensProfile`)
 */
#ifndef AFSIM_TYPES_H
#define AFSIM_TYPES_H

#include <stdint.h>
#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

#define AFSIM_ZONES_X       7
#define AFSIM_ZONES_Y       7
#define AFSIM_NUM_ZONES     49

/* Liveview Y-plane buffer matching real S5 0x08D30DE8 (406x270, stride 512) */
#define AFSIM_Y_W           406
#define AFSIM_Y_H           270
#define AFSIM_Y_STRIDE      512
#define AFSIM_Y_BYTES       (AFSIM_Y_H * AFSIM_Y_STRIDE)

/* CDNN coordinate space matching real S5 0x090C663C (320x212) */
#define AFSIM_CDNN_W        320
#define AFSIM_CDNN_H        212

#define AFSIM_MAX_FRAMES    600
#define AFSIM_MAX_LENSES    16
#define AFSIM_MAX_SCENARIOS 32
#define AFSIM_MAX_OBJECTS   4

/* Optical standard 1x DoF CoC threshold for 35mm full-frame (mm) */
#define AFSIM_COC_1DOF_MM   0.030f

/* Lens command IDs matching real 03_program.bin @ 0x0661139A */
typedef enum {
    AF_CMD_HOLD       = 0x00, /* No move command */
    AF_CMD_ABS_1C     = 0x1C, /* Full-speed absolute target move */
    AF_CMD_SPEED_1D   = 0x1D, /* Speed-controlled target move (target + speed_sps) */
    AF_CMD_WOBBLE_1E  = 0x1E, /* Wobble drive (amp, shift, dir) */
    AF_CMD_REL_1F     = 0x1F, /* Relative delta step */
    AF_CMD_STOP_22    = 0x22  /* Active deceleration brake */
} S5LensCmdId;

typedef enum {
    AF_MODE_VIDEO_AFC  = 0,   /* VA_BUS_HALF_SHUTTER == 0 (Priority 1) */
    AF_MODE_STILLS_AFC = 1    /* VA_BUS_HALF_SHUTTER == 1 (Priority 2, includes burst) */
} S5AfOperatingMode;

typedef enum {
    DFD_CLASS_NATIVE_FULL = 2, /* Panasonic native L-Mount DFD table */
    DFD_CLASS_COARSE      = 1, /* Coarse / generic 3rd-party DFD */
    DFD_CLASS_NONE        = 0  /* 3rd-party non-DFD lens (Sigma/etc.) */
} S5DfdClass;

typedef enum {
    OPTICS_MODE_FAST = 0,     /* Tier A-Fast: Analytical 49-zone multi-layer OTF */
    OPTICS_MODE_2D   = 1      /* Tier A-2D: 406x270 Y-plane render + 49-zone FIR */
} S5OpticsMode;

/* Universal command emitted by any AF controller (Stock, Candidate, Sony Ref, Oracle) */
typedef struct {
    uint8_t  cmd_id;          /* S5LensCmdId (0, 0x1C, 0x1D, 0x1E, 0x1F, 0x22) */
    uint8_t  wobble_dir;      /* 0 or 1 (for 0x1E) */
    uint16_t wobble_amp;      /* steps (for 0x1E) */
    int16_t  wobble_shift;    /* steps (for 0x1E, split by firmware parity) */
    int16_t  rel_steps;       /* steps (for 0x1F) */
    int32_t  target_pos;      /* encoder steps (for 0x1C / 0x1D) */
    uint32_t speed_sps;       /* steps/sec (for 0x1D) */
    uint8_t  af_state_dbg;    /* diagnostic state (0/2/3/4 or custom) */
    uint8_t  reserved[3];
} S5LensCmd;

/* Per-zone hardware CDAF/DFD stats matching 0x08B26450 (49 x 0x248) */
typedef struct {
    uint16_t hf;              /* +0x22 High-frequency contrast */
    uint16_t lf;              /* +0xB6 Low-frequency contrast */
    uint16_t sharpness;       /* +0x1EC Sharpness metric */
    uint16_t mean_luma;       /* Average Y luma in zone (0..255) */
} S5ZoneStat;

/* Subject detection box matching 0x090C663C..0x090C664D (320x212) */
typedef struct {
    int16_t  x1, y1, x2, y2;  /* 320x212 coordinates */
    uint16_t score;           /* 0..1000 */
    uint8_t  valid;           /* 1 if valid detection */
    uint8_t  cls;             /* 1=person, 2=face/head, 3=animal */
    uint16_t age_ms;          /* staleness since frame capture (71..154ms on stock CDNN) */
    uint16_t reserved;
} S5CdnnBox;

/* Zero-cheat hardware observables exposed to AF controllers each frame */
typedef struct {
    uint32_t frame_idx;
    uint32_t cam_ms;          /* 1 kHz camera tick (0x08B26380) */
    float    dt_s;            /* frame delta time (typically 1/60s) */
    uint8_t  op_mode;         /* S5AfOperatingMode */
    uint8_t  blackout;        /* 1 during stills mechanical shutter blackout frame */
    uint8_t  iso_tier;        /* 0=100, 1=400, 2=1600, 3=6400, 4=12800 */
    uint8_t  dfd_class;       /* lens DFD support class */

    /* Lens hardware state (from 0x08B25CAC / 0x08E21B80 / 0x090C5D30) */
    int32_t  encoder_pos;     /* live bus_pos (0x090C6134) */
    int32_t  prev_pos;        /* previous frame pos */
    int32_t  far_lim;         /* infinity limit (0x08B25CCC) */
    int32_t  near_lim;        /* MFD limit (0x08B25CD0) - may be < far_lim if inverted! */
    uint16_t focal_mm;        /* focal length (0x090C6700) */
    uint16_t av_x100;         /* working aperture * 100 (e.g. 180 = f/1.8) */
    uint16_t wobble_min;      /* lens wobble min steps (0x08E21B80+0xA0) */
    uint16_t wobble_max;      /* lens wobble max steps (0x08E21B80+0xAE) */
    uint32_t motor_vmax_sps;  /* advertised motor max speed (steps/s) */
    int8_t   video_spd_idx;   /* -5..+5 (0 = default) */
    uint8_t  motor_moving;    /* 1 if lens currently slewing */
    uint16_t reserved_lens;

    /* 49-zone hardware contrast array (0x08B26450) */
    S5ZoneStat zones[AFSIM_NUM_ZONES];
    uint8_t  active_zone;     /* primary zone index (0..48, default 24=center) */
    uint8_t  active_zone_cnt; /* active multi-zone count */
    uint16_t global_luma;     /* frame mean luma (0..255) */

    /* Realistic degraded DFD estimator output (zero oracle!) */
    uint8_t  dfd_valid;       /* 1 if DFD produced an estimate this frame */
    uint8_t  dfd_conf;        /* 0..100 estimated confidence (may still be wrong!) */
    int16_t  dfd_delta_est;   /* estimated step delta (clipped) */
    int32_t  dfd_tgt_pos;     /* estimated target encoder pos (0x08B26210) */

    /* Realistic 12 Hz delayed CDNN output (0x090C663C) */
    S5CdnnBox cdnn;

    /* Optional 2D liveview Y-plane pointer (406x270, stride 512) - non-NULL in OPTICS_MODE_2D */
    const uint8_t *y_plane;
    uint32_t y_seq;
} S5AfObs;

/* Privileged ground truth (ONLY visible to evaluator, Sony PDAF sensor model, and Oracle!) */
typedef struct {
    float    subject_z_m;         /* true subject distance (m) */
    float    subject_vz_mps;      /* true radial velocity dZ/dt (m/s) */
    float    subject_x_norm;      /* normalized center X in [0..1] */
    float    subject_y_norm;      /* normalized center Y in [0..1] */
    float    subject_w_m;         /* physical subject width (m) */
    float    subject_h_m;         /* physical subject height (m) */
    float    subject_tex;         /* texture contrast [0.1..1.0] */
    float    subject_face_frac;   /* face height fraction of subject height */

    uint8_t  occ_active;          /* foreground occluder present */
    float    occ_z_m;             /* occluder distance (m) */
    float    occ_x_norm, occ_y_norm;
    float    occ_w_norm, occ_h_norm;
    float    occ_tex;

    uint8_t  dist_active;         /* secondary distractor/person */
    float    dist_z_m;
    float    dist_x_norm, dist_y_norm;
    float    dist_w_norm, dist_h_norm;
    float    dist_tex;

    float    bg_z_m;              /* background distance (m) */
    float    bg_tex;              /* background contrast clutter [0.1..1.0] */

    float    iso;                 /* sensor ISO (100..12800) */
    float    flicker_amp;         /* LED flicker depth [0..0.30] */
    float    flicker_hz;          /* 100 Hz (50Hz mains) or 120 Hz (60Hz mains) */

    /* Derived ground truth in lens coordinates (computed by plant) */
    float    true_diopter;        /* 1 / subject_z_m */
    int32_t  true_target_pos;     /* exact focus encoder pos for subject_z_m */
    float    lens_diopter;        /* current true optical focus diopter */
    float    coc_mm;              /* signed CoC on sensor (mm); + = subject closer than focus */
    float    err_dof;             /* signed defocus in DoF multiples (coc_mm / 0.030) */
    uint8_t  is_step_event;       /* 1 on frame of abrupt target jump / sudden entry */
    uint8_t  is_static_eval;      /* 1 when subject is static (for hunting measurement) */
    uint8_t  is_motion_eval;      /* 1 when subject is actively moving in Z */
    uint8_t  blackout;            /* 1 during stills burst blackout */
} S5WorldFrame;

/* Multi-lens physical & protocol profile */
typedef struct {
    char       id[32];
    char       name[48];
    float      focal_mm;          /* nominal focal length (mm) */
    float      f_num_open;        /* max aperture f-number (e.g. 1.8) */
    float      f_num_work;        /* working aperture f-number */
    float      mfd_m;             /* minimum focus distance (m) -> D_max = 1/mfd_m */
    float      breathing_pct;     /* focal length shrinkage at MFD (e.g. 0.08 = 8%) */
    float      sa_asymmetry;      /* front/back spherical aberration asymmetry [0.05..0.35] */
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
    float      dfd_noise_scale;   /* 1.0 = calibrated native, 2.5+ = coarse */
} S5LensProfile;

/* Standardized scenario descriptor */
typedef struct {
    char              id[32];
    char              name[48];
    char              track[16];  /* DYNAMIC / RACK / TRACK / STATIC / BURST */
    S5AfOperatingMode op_mode;
    uint32_t          num_frames; /* typically 300 (5.0s @ 60fps) */
    float             fps;        /* 60.0 */
    float             init_focus_z_m; /* starting lens focus distance */
    uint32_t          seed;
    void (*gen_frame)(uint32_t f, float t_s, const S5LensProfile *lens, S5WorldFrame *out);
} S5ScenarioSpec;

/* Comprehensive lens-invariant optical KPIs */
typedef struct {
    char     controller_id[32];
    char     lens_id[32];
    char     scenario_id[32];
    char     track[16];
    uint32_t num_frames;

    /* Primary optical accuracy (DoF-normalized, lens-invariant!) */
    float    hit_1dof_pct;        /* % frames with |err_dof| <= 1.0 */
    float    hit_05dof_pct;       /* % frames with |err_dof| <= 0.5 */
    float    rms_dof;             /* overall RMS |err_dof| */
    float    p95_dof;             /* 95th percentile |err_dof| */
    float    motion_rms_dof;      /* RMS |err_dof| during active Z motion */

    /* Responsiveness & transient quality */
    float    t_react_ms;          /* ms after step event to move >= 0.35 DoF toward target */
    float    t_settle_ms;         /* ms after step event to stay <= 1.0 DoF */
    float    wrong_way_pct;       /* % of step/transition starts moving wrong direction */
    float    overshoot_dof;       /* max overshoot past target after crossing (DoF) */

    /* Stability & robustness */
    float    hunt_dof_p90;        /* p90 per-frame optical focus breathing on static frames */
    float    static_travel_dof_s; /* cumulative optical travel (DoF/s) on static frames */
    float    occ_false_jump_pct;  /* % of occluded frames where focus jumped >1.5 DoF toward occluder */
    float    static_travel_steps_s; /* raw encoder steps/s on static frames (for real-trace calibration) */

    /* Firmware/compute budget */
    float    est_cpu_ms;          /* estimated Cortex-A7 frame compute time (ms) */
    uint32_t cmd_1d_cnt;
    uint32_t cmd_1e_cnt;
    uint32_t cmd_1c_cnt;
} S5EpisodeMetrics;

/* Pluggable controller interface (Stock S5, Candidate Plugin, Sony PDAF Ref, Oracle) */
typedef struct S5Controller S5Controller;
struct S5Controller {
    char id[32];
    int  privileged; /* 0 = strict zero-cheat (obs only); 1 = reference baseline (Sony/Oracle) */
    void *ctx;
    void (*reset)(S5Controller *self, const S5LensProfile *lens, const S5ScenarioSpec *sc, uint32_t seed);
    void (*step)(S5Controller *self, const S5AfObs *obs, const S5WorldFrame *priv_gt, S5LensCmd *out_cmd);
    float (*est_cpu_ms)(S5Controller *self);
    void (*destroy)(S5Controller *self);
};

/* ---- Lens physics helpers (afsim_lenses.c) ---- */
int   afsim_get_lens_count(void);
const S5LensProfile *afsim_get_lens(int idx);
const S5LensProfile *afsim_find_lens(const char *id);

int32_t afsim_diopter_to_step(const S5LensProfile *lens, float diopter);
float   afsim_step_to_diopter(const S5LensProfile *lens, float step);
float   afsim_effective_focal_mm(const S5LensProfile *lens, float focus_diopter);
float   afsim_signed_coc_mm(const S5LensProfile *lens, float obj_diopter, float focus_diopter);
float   afsim_signed_err_dof(const S5LensProfile *lens, float obj_diopter, float focus_diopter);
float   afsim_dof_steps_at(const S5LensProfile *lens, float focus_diopter);

/* ---- Motor plant (afsim_lenses.c) ---- */
#define AFSIM_CMD_QUEUE_CAP 16
typedef struct {
    double   pos;             /* continuous mechanical encoder position */
    double   vel;             /* steps/s */
    double   backlash_state;  /* [-backlash/2, +backlash/2] */
    int8_t   last_dir;        /* -1, 0, +1 */
    double   wobble_center;   /* wobble virtual center */
    int      wobble_active;

    /* Delayed command pipeline (ring buffer) */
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
void afsim_motor_enqueue(S5MotorPlant *m, const S5LensProfile *lens, const S5LensCmd *cmd);
void afsim_motor_step_frame(S5MotorPlant *m, const S5LensProfile *lens, float dt_s);
int32_t afsim_motor_read_encoder(S5MotorPlant *m, const S5LensProfile *lens);

/* ---- Optical / DFD / CDNN sensor plant (afsim_optics.c & afsim_scene2d.c) ---- */
typedef struct {
    S5OpticsMode mode;
    uint32_t rng;
    float    prev_hf[AFSIM_NUM_ZONES];
    float    prev_lf[AFSIM_NUM_ZONES];
    int32_t  prev_enc;
    int      has_prev;

    /* 12 Hz CDNN latency queue */
    S5CdnnBox cdnn_pending;
    S5CdnnBox cdnn_latched;
    uint32_t  cdnn_ready_frame;
    uint32_t  cdnn_next_capture_frame;
    uint8_t   cdnn_roi_phase; /* alternates 0=full-frame, 1=2x ROI tile like real S5 */

    /* 2D Y-plane rendering workspace (allocated only in OPTICS_MODE_2D) */
    uint8_t  *y_buf;          /* AFSIM_Y_BYTES */
    float    *work_img;       /* AFSIM_Y_W * AFSIM_Y_H */
    float    *work_tmp;       /* AFSIM_Y_W * AFSIM_Y_H */
    float    *tex_sub;        /* pre-baked subject texture */
    float    *tex_occ;        /* pre-baked occluder texture */
    float    *tex_bg;         /* pre-baked background texture */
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

/* Tier A-2D internal hooks (afsim_scene2d.c) */
void afsim_scene2d_alloc(S5SensorPlant *s, uint32_t seed);
void afsim_scene2d_free(S5SensorPlant *s);
void afsim_scene2d_render_and_measure(S5SensorPlant *s,
                                      const S5LensProfile *lens,
                                      const S5WorldFrame *wf,
                                      uint32_t frame_idx,
                                      float t_s,
                                      S5AfObs *obs);

/* ---- Scenarios (afsim_scenarios.c) ---- */
int   afsim_get_scenario_count(void);
const S5ScenarioSpec *afsim_get_scenario(int idx);
const S5ScenarioSpec *afsim_find_scenario(const char *id);

/* ---- Reference controllers (afsim_baselines.c) ---- */
void afsim_make_stock_s5_controller(S5Controller *out);
void afsim_make_sony_pdaf_controller(S5Controller *out);
void afsim_make_physics_oracle_controller(S5Controller *out);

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
                       uint32_t seed_offset,
                       S5EpisodeMetrics *out_metrics,
                       S5FrameTraceRow *out_trace, /* optional, len >= sc->num_frames */
                       uint8_t *out_sample_y);     /* optional, len AFSIM_Y_BYTES */

/* Deterministic xorshift32 PRNG + Gaussian helper */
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
    /* Fast Irwin-Hall / CLT sum of 6 uniforms (~N(0,1), zero trig/log overhead) */
    float s = afsim_rng_f01(st) + afsim_rng_f01(st) + afsim_rng_f01(st)
            + afsim_rng_f01(st) + afsim_rng_f01(st) + afsim_rng_f01(st) - 3.0f;
    return s * 1.41421356f;
}

#ifdef __cplusplus
}
#endif
#endif /* AFSIM_TYPES_H */
