#ifndef SPKTR_FMT_H
#define SPKTR_FMT_H

#include <stdint.h>

/* ============================================================================
 * Compact Binary Asset Formats for In-Camera SpektraFilm Engine (FAT32 8.3)
 * Version 2: Full upstream andreavolpato/spektrafilm physical parity
 *
 * SD card layout (A:\SPK\ or B:\SPK\):
 *   CORE.SPK         (~7.0 KB) : Illuminants, CMFS, dichroics, neutral CC, matrices, glare XYZ
 *   F01.SPF..F20.SPF (~64 KB)  : Per-film spectral data, scatter/halation, 3-sublayer grain RMS,
 *                                Camera->FilmRaw 3x3 matrices, 96x96x3 fp16 Hanatos2025 tc_lut
 *   P01.SPP..P08.SPP (~5.5 KB) : Per-print spectral data + 256x3 curve + 27-float CDF model
 *
 * All files are little-endian, 4-byte aligned, and protected by IEEE 802.3 CRC32
 * computed over all bytes AFTER the 12-byte (magic, version, crc32) prefix.
 * ============================================================================ */

#define SPK_MAGIC_CORE    0x434B5053u /* "SPKC" */
#define SPK_MAGIC_FILM    0x464B5053u /* "SPKF" */
#define SPK_MAGIC_PRINT   0x504B5053u /* "SPKP" */
#define SPK_FMT_VERSION   2u

#define SPK_WL_N          81u
#define SPK_CURVE_N       256u
#define SPK_TC_N          96u
#define SPK_MAX_FILMS     20u
#define SPK_MAX_PRINTS    8u
#define SPK_NUM_ILLUMS    5u  /* 0=D55, 1=T, 2=TH-KG3, 3=D50, 4=K75P */
#define SPK_NUM_INPUT_CS  3u  /* 0=V-Log(V-Gamut), 1=sRGB/709, 2=HLG(BT.2020) */

#define SPK_ILLUM_D55     0u
#define SPK_ILLUM_T       1u
#define SPK_ILLUM_THKG3   2u
#define SPK_ILLUM_D50     3u
#define SPK_ILLUM_K75P    4u

#define SPK_FLAG_POSITIVE 0x01u
#define SPK_FLAG_CINE     0x02u

typedef struct {
    char    fname[12];    /* Strict 8.3 filename, e.g. "F01.SPF" / "P01.SPP" */
    char    label[16];    /* Short UI display name */
    uint8_t def_print;    /* Default print index (0..7) for films, 0 for prints */
    uint8_t flags;        /* SPK_FLAG_* */
    uint8_t ref_illum;    /* 0=D55, 1=T */
    uint8_t view_illum;   /* 0=D50, 1=K75P */
} SpkStockEntry;

typedef struct {
    uint32_t magic;       /* SPK_MAGIC_CORE */
    uint32_t version;     /* SPK_FMT_VERSION (2) */
    uint32_t crc32;       /* IEEE CRC32 over bytes [12 .. sizeof(SpkCoreFile)) */
    uint8_t  n_films;
    uint8_t  n_prints;
    uint8_t  n_illums;
    uint8_t  reserved;

    float    illum[SPK_NUM_ILLUMS][SPK_WL_N];          /* [5][81] */
    float    cmfs[SPK_WL_N][3];                        /* [81][3] CIE 1931 2-deg */
    float    dichroic[SPK_WL_N][3];                    /* [81][3] custom C,M,Y filters */
    float    neutral_cc[SPK_MAX_PRINTS][SPK_MAX_FILMS][3]; /* [8][20][3] Kodak CC */

    /* Pre-multiplied 3x3 row-major matrices:
     *   in_to_xyz_ref[cs][ref_idx][9] : Linear Input RGB -> XYZ adapted to D55(0) or T(1) (CAT16)
     *   xyz_view_to_srgb[view_idx][9] : XYZ under D50(0) or K75P(1) -> Linear sRGB (D65)
     *   xyz_view_to_bt2020[view_idx][9]: XYZ under D50(0) or K75P(1) -> Linear BT.2020 (D65) */
    float    in_to_xyz_ref[SPK_NUM_INPUT_CS][2][9];
    float    xyz_view_to_srgb[2][9];
    float    xyz_view_to_bt2020[2][9];
    float    view_norm_y[2];                           /* sum(L_view * CMFS_Y) for D50, K75P */
    float    view_illum_xyz[2][3];                     /* Normalized viewing illuminant XYZ (for Glare) */

    SpkStockEntry films[SPK_MAX_FILMS];
    SpkStockEntry prints[SPK_MAX_PRINTS];
} SpkCoreFile;

typedef struct {
    uint32_t magic;       /* SPK_MAGIC_FILM */
    uint32_t version;     /* SPK_FMT_VERSION (2) */
    uint32_t crc32;       /* IEEE CRC32 over bytes [12 .. sizeof(SpkFilmFile)) */
    uint8_t  film_id;
    uint8_t  flags;       /* SPK_FLAG_POSITIVE | SPK_FLAG_CINE */
    uint8_t  ref_illum;   /* 0=D55, 1=T */
    uint8_t  view_illum;  /* 0=D50, 1=K75P */

    uint8_t  def_print;
    uint8_t  ah_level;    /* 0=no, 1=weak, 2=strong antihalation */
    uint8_t  pad0[2];
    char     name[24];

    float    neg_ch_dens_log2[SPK_WL_N][3];        /* -log2(10) * channel_density (0 if NaN) */
    float    base_trans[SPK_WL_N];                 /* 10^(-base_density), 0 where invalid/NaN */
    float    density_curves[SPK_CURVE_N][3];       /* normalized (min=0) H&D curves */
    float    d_max[3];                             /* nanmax(dc_norm) */
    float    dir_m_base[9];                        /* row-major 3x3 base DIR matrix */
    float    dir_default_amount;                   /* default DIR amount */
    float    hal_rgb[3];                           /* stock default halation strengths */
    float    hal_sigma_um;                         /* stock default halation sigma (um) */
    float    scatter_core_um[3];                   /* in-emulsion Gaussian core (um), def (2.2,2.0,1.6) */
    float    scatter_tail_um[3];                   /* in-emulsion exp tail (um), def (9.3,9.7,9.1) */
    float    scatter_tail_w[3];                    /* in-emulsion tail weight, def (0.78,0.65,0.67) */
    float    d_min_grain[3];                       /* grain density_min offset */
    float    grain_layer_max[3][3];                /* 3 sublayers x 3 channels max density */
    float    grain_curve_rms[SPK_CURVE_N][3];      /* physical 3-sublayer density RMS at px_um=10 */
    float    film_raw_mat[SPK_NUM_INPUT_CS][9];    /* Camera Linear RGB -> Film Emulsion Raw (3x3) */
    float    film_raw_inv[SPK_NUM_INPUT_CS][9];    /* Film Emulsion Raw -> Camera Linear RGB (3x3) */
    uint16_t tc_lut_fp16[SPK_TC_N * SPK_TC_N * 3]; /* 96x96x3 IEEE fp16 pre-baked log2(tc_lut) */
} SpkFilmFile;

typedef struct {
    uint32_t magic;       /* SPK_MAGIC_PRINT */
    uint32_t version;     /* SPK_FMT_VERSION (2) */
    uint32_t crc32;       /* IEEE CRC32 over bytes [12 .. sizeof(SpkPrintFile)) */
    uint8_t  print_id;
    uint8_t  flags;       /* SPK_FLAG_POSITIVE | SPK_FLAG_CINE */
    uint8_t  view_illum;  /* 0=D50, 1=K75P */
    uint8_t  pad0;

    char     name[24];

    float    sens[SPK_WL_N][3];                    /* 10^(log_sensitivity), 0 where NaN */
    float    neg_ch_dens_log2[SPK_WL_N][3];        /* -log2(10) * channel_density */
    float    base_trans[SPK_WL_N];                 /* 10^(-base_density), 0 where invalid/NaN */
    float    density_curves[SPK_CURVE_N][3];       /* default fitted print curves */
    float    model_centers[3][3];                  /* 27-float 3-Gaussian CDF model */
    float    model_amplitudes[3][3];
    float    model_sigmas[3][3];
} SpkPrintFile;

#endif /* SPKTR_FMT_H */
