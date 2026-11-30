/* Host Golden-Reference CLI Runner for plugins/spktr_inc/spktr_engine.h
 * Loads out/spk/{CORE.SPK, Fxx.SPF, Pxx.SPP} and evaluates an N^3 RGB grid to raw float32 stdout/file
 * for direct DeltaE00 / RMSE verification against unmodified Python spektrafilm v0.3.4! */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "../plugins/spktr_inc/spktr_engine.h"

static SpkCoreFile  g_core;
static SpkFilmFile  g_film;
static SpkPrintFile g_print;
static SpkBakeCtx   g_ctx;

static int load_exact(const char *path, void *dst, size_t sz) {
    FILE *f = fopen(path, "rb");
    if (!f) { fprintf(stderr, "Failed to open %s\n", path); return 0; }
    size_t n = fread(dst, 1, sz, f);
    fclose(f);
    if (n != sz) {
        fprintf(stderr, "Size mismatch on %s: got %lu, expected %lu\n", path, (unsigned long)n, (unsigned long)sz);
        return 0;
    }
    return 1;
}

int main(int argc, char **argv) {
    if (argc < 6) {
        fprintf(stderr, "Usage: %s <spk_dir> <Fxx.SPF> <Pxx.SPP> <out.bin> <grid_n> [scan_film] [ev_x10] [y_shift] [m_shift] [gc_mode]\n", argv[0]);
        return 2;
    }
    char p_core[512], p_film[512], p_prnt[512];
    snprintf(p_core, sizeof(p_core), "%s/CORE.SPK", argv[1]);
    snprintf(p_film, sizeof(p_film), "%s/%s", argv[1], argv[2]);
    snprintf(p_prnt, sizeof(p_prnt), "%s/%s", argv[1], argv[3]);

    if (!load_exact(p_core, &g_core, sizeof(g_core))) return 1;
    if (!load_exact(p_film, &g_film, sizeof(g_film))) return 1;
    if (!load_exact(p_prnt, &g_print, sizeof(g_print))) return 1;

    SpkBakeParams bp;
    spk_default_params(&bp);
    int grid_n = atoi(argv[5]);
    if (argc > 6) bp.scan_film = (uint8_t)atoi(argv[6]);
    if (argc > 7) bp.ev_x10    = (int16_t)atoi(argv[7]);
    if (argc > 8) bp.y_shift   = (int16_t)atoi(argv[8]);
    if (argc > 9) bp.m_shift   = (int16_t)atoi(argv[9]);
    if (argc > 10) bp.gc_mode  = (uint8_t)atoi(argv[10]);
    if (argc > 11) bp.input_cs = (uint8_t)atoi(argv[11]);
    if (argc > 12) bp.out_mode = (uint8_t)atoi(argv[12]);

    spk_prepare_ctx(&g_ctx, &g_core, &g_film, &g_print, &bp);

    FILE *fo = fopen(argv[4], "wb");
    if (!fo) { fprintf(stderr, "Cannot open output %s\n", argv[4]); return 1; }
    float inv = 1.0f / (float)(grid_n - 1);
    for (int b = 0; b < grid_n; ++b) {
        float bf = (float)b * inv;
        for (int g = 0; g < grid_n; ++g) {
            float gf = (float)g * inv;
            for (int r = 0; r < grid_n; ++r) {
                float rf = (float)r * inv;
                float out[3];
                spk_eval_rgb(&g_ctx, &g_film, &bp, rf, gf, bf, out);
                fwrite(out, sizeof(float), 3, fo);
            }
        }
    }
    fclose(fo);
    printf("sizeof(Core)=%lu sizeof(Film)=%lu sizeof(Print)=%lu sizeof(Ctx)=%lu OK\n",
           (unsigned long)sizeof(g_core), (unsigned long)sizeof(g_film),
           (unsigned long)sizeof(g_print), (unsigned long)sizeof(g_ctx));
    return 0;
}
