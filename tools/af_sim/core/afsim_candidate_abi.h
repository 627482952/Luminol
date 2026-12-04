/*
 * afsim_candidate_abi.h — Strict Zero-Cheat Public ABI for Candidate AF-C Controllers
 *
 * ANTI-CHEAT CONTRACT:
 *   1. Candidate controllers MUST include ONLY this header (NEVER afsim_types.h).
 *   2. Candidate shared libraries (.so) MUST NOT link against libafsim.so or reference
 *      internal simulator symbols (enforced by bench.py `nm -u` symbol audit!).
 *   3. Every field in `S5PublicCameraInfo` and `S5AfObs` corresponds 1:1 to a real,
 *      verified hardware/RAM register on Panasonic LUMIX DC-S5 (MC801 V2.90).
 *   4. Hidden lens/world parameters (curve_gamma, sa_asymmetry, cmd_latency_ms,
 *      backlash_steps, mfd_m, true_z_m, scenario_id) are strictly excluded.
 */
#ifndef AFSIM_CANDIDATE_ABI_H
#define AFSIM_CANDIDATE_ABI_H

#include <stdint.h>
#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

#define AFSIM_CANDIDATE_ABI_VER 2u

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
    AF_MODE_VIDEO_AFC  = 0,   /* VA_BUS_HALF_SHUTTER == 0 */
    AF_MODE_STILLS_AFC = 1    /* VA_BUS_HALF_SHUTTER == 1 (includes burst) */
} S5AfOperatingMode;

typedef enum {
    DFD_CLASS_NATIVE_FULL = 2, /* Panasonic native L-Mount DFD table */
    DFD_CLASS_COARSE      = 1, /* Coarse / generic 3rd-party DFD */
    DFD_CLASS_NONE        = 0  /* 3rd-party non-DFD lens */
} S5DfdClass;

/* Public read-only camera/lens registers available in real S5 RAM on init */
typedef struct {
    int32_t  far_lim;         /* 0x08B25CCC (infinity limit) */
    int32_t  near_lim;        /* 0x08B25CD0 (MFD limit; may be < far_lim if inverted!) */
    uint16_t focal_mm;        /* 0x090C6700 */
    uint16_t av_x100;         /* working aperture * 100 (e.g. 180 = f/1.8) */
    uint16_t wobble_min;      /* 0x08E21B80 + 0xA0 */
    uint16_t wobble_max;      /* 0x08E21B80 + 0xAE */
    uint32_t motor_vmax_sps;  /* advertised lens max speed (steps/s) */
    uint32_t vid_vmax_sps;    /* stock video speed cap (steps/s) */
    uint8_t  dfd_class;       /* S5DfdClass (from 0x090C5D30 + 0x180) */
    uint8_t  op_mode;         /* S5AfOperatingMode */
    uint16_t reserved;
    float    fps;             /* sensor AF cadence (e.g. 60.0) */
} S5PublicCameraInfo;

/* Universal command emitted by any AF controller (maps 1:1 to 0x0661143E -> 0x0661139A) */
typedef struct {
    uint8_t  cmd_id;          /* S5LensCmdId (0, 0x1C, 0x1D, 0x1E, 0x1F, 0x22) */
    uint8_t  wobble_dir;      /* 0 or 1 (for 0x1E) */
    uint16_t wobble_amp;      /* steps (for 0x1E) */
    int16_t  wobble_shift;    /* steps (for 0x1E, split by firmware parity) */
    int16_t  rel_steps;       /* steps (for 0x1F) */
    int32_t  target_pos;      /* encoder steps (for 0x1C / 0x1D) */
    uint32_t speed_sps;       /* steps/sec (for 0x1D) */
    uint8_t  af_state_dbg;    /* diagnostic state */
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
    uint16_t age_ms;          /* staleness since capture (71..154ms on stock CDNN) */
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
    uint8_t  dfd_fresh;       /* 1 ONLY on frame DFD actually updated after |ds|>=16; 0 when stale-latched! */
    uint8_t  hw_strict;       /* 1 = real DC-S5 HW fidelity (z=0..5 live sub-windows, 1.5f opt lag, stale DFD) */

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

/* Strict zero-cheat candidate controller interface (exported via `afsim_create_candidate`) */
typedef struct S5CandidateController S5CandidateController;
struct S5CandidateController {
    uint32_t abi_version;     /* MUST be set to AFSIM_CANDIDATE_ABI_VER */
    char     id[32];
    void    *ctx;
    void   (*reset)(S5CandidateController *self, const S5PublicCameraInfo *cam);
    void   (*step)(S5CandidateController *self, const S5AfObs *obs, S5LensCmd *out_cmd);
    float  (*est_cpu_ms)(S5CandidateController *self); /* Cortex-A7 frame compute cost (injected as real delay!) */
    void   (*destroy)(S5CandidateController *self);
};

/* Required symbol in candidate `.so` plugins:
 *   void afsim_create_candidate(S5CandidateController *out);
 */
typedef void (*S5CandidateCreateFn)(S5CandidateController *out);

#ifdef __cplusplus
}
#endif
#endif /* AFSIM_CANDIDATE_ABI_H */
