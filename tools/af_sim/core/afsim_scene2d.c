/*
 * afsim_scene2d.c — Tier A-2D Fast Multi-Plane 406x270 Y-Plane Optical Synthesizer & 49-Zone FIR
 *
 * Designed for Intel Core i5-4590 (4C/4T, no GPU):
 *   - Synthesizes realistic 406x270 (stride 512) Y-plane matching real DC-S5 0x08D30DE8 buffer
 *   - Multi-plane depth compositing: Background + Distractor + Primary Subject (with face/eyes) + Occluder
 *   - Fast O(W*H) separable box-blur cascade (2-pass = triangular/Gaussian approx) scaled by true CoC
 *     with front/back spherical aberration (SA) kernel asymmetry!
 *   - Adds sensor shot/read noise & LED flicker
 *   - Computes 49-zone hardware-matched HF/LF bandpass FIR contrast DIRECTLY from the rendered pixels!
 *
 * Performance target: ~1.0-2.0 ms/frame/core -> ~2,000-3,500 sim-fps across 4 threads.
 */
#include "afsim_types.h"
#include <math.h>
#include <stdlib.h>
#include <string.h>

static inline float clampf(float x, float lo, float hi) {
    return x < lo ? lo : (x > hi ? hi : x);
}

/* Pre-bake procedural realistic multi-frequency textures (face/torso, occluder, background) */
static void bake_textures(S5SensorPlant *s, uint32_t seed) {
    const int W = AFSIM_Y_W;
    const int H = AFSIM_Y_H;
    uint32_t rng = seed ? seed : 0x2D5C3E11u;

    for (int y = 0; y < H; y++) {
        float fy = (float)y / (float)H;
        for (int x = 0; x < W; x++) {
            float fx = (float)x / (float)W;
            int idx = y * W + x;

            /* Background: architectural vertical/horizontal edges + foliage fine frequency */
            float bg = 105.0f
                     + 36.0f * sinf(fx * 6.283185f * 11.0f) * cosf(fy * 6.283185f * 5.0f)
                     + 24.0f * sinf(fx * 6.283185f * 37.0f + fy * 19.0f)
                     + 16.0f * (((x >> 2) ^ (y >> 2)) & 1 ? 1.0f : -1.0f)
                     + 6.0f * afsim_rng_gauss(&rng);
            s->tex_bg[idx] = clampf(bg, 15.0f, 240.0f);

            /* Subject: broadband clothing + skin + micro-edge detail */
            float sub = 128.0f
                      + 32.0f * sinf(fx * 6.283185f * 23.0f)
                      + 26.0f * cosf(fy * 6.283185f * 29.0f + fx * 17.0f)
                      + 18.0f * sinf((fx + fy) * 6.283185f * 53.0f)
                      + 5.0f * afsim_rng_gauss(&rng);
            s->tex_sub[idx] = clampf(sub, 20.0f, 240.0f);

            /* Occluder: sharp dark/bright vertical pole/hand edges */
            float occ = 78.0f
                      + 42.0f * sinf(fx * 6.283185f * 17.0f + 0.5f)
                      + 22.0f * cosf(fy * 6.283185f * 31.0f);
            s->tex_occ[idx] = clampf(occ, 12.0f, 235.0f);
        }
    }
}

void afsim_scene2d_alloc(S5SensorPlant *s, uint32_t seed) {
    s->y_buf    = (uint8_t *)calloc(AFSIM_Y_BYTES, 1);
    s->work_img = (float *)malloc((size_t)AFSIM_Y_W * AFSIM_Y_H * sizeof(float));
    s->work_tmp = (float *)malloc((size_t)AFSIM_Y_W * AFSIM_Y_H * sizeof(float));
    s->tex_sub  = (float *)malloc((size_t)AFSIM_Y_W * AFSIM_Y_H * sizeof(float));
    s->tex_occ  = (float *)malloc((size_t)AFSIM_Y_W * AFSIM_Y_H * sizeof(float));
    s->tex_bg   = (float *)malloc((size_t)AFSIM_Y_W * AFSIM_Y_H * sizeof(float));
    if (s->tex_bg && s->tex_sub && s->tex_occ) {
        bake_textures(s, seed);
    }
}

void afsim_scene2d_free(S5SensorPlant *s) {
    free(s->y_buf);    s->y_buf = NULL;
    free(s->work_img); s->work_img = NULL;
    free(s->work_tmp); s->work_tmp = NULL;
    free(s->tex_sub);  s->tex_sub = NULL;
    free(s->tex_occ);  s->tex_occ = NULL;
    free(s->tex_bg);   s->tex_bg = NULL;
}

/* Fast O(1)-per-pixel sliding-window separable box blur on a sub-rectangle or full frame */
static void box_blur_h(const float *src, float *dst, int W, int H, int r) {
    if (r <= 0) {
        memcpy(dst, src, (size_t)W * (size_t)H * sizeof(float));
        return;
    }
    if (r > 32) r = 32;
    float inv = 1.0f / (float)(2 * r + 1);
    for (int y = 0; y < H; y++) {
        const float *row = src + y * W;
        float *out = dst + y * W;
        float acc = row[0] * (float)(r + 1);
        for (int x = 1; x <= r; x++) {
            int cx = x < W ? x : (W - 1);
            acc += row[cx];
        }
        for (int x = 0; x < W; x++) {
            out[x] = acc * inv;
            int add_x = x + r + 1;
            int sub_x = x - r;
            if (add_x >= W) add_x = W - 1;
            if (sub_x < 0)  sub_x = 0;
            acc += row[add_x] - row[sub_x];
        }
    }
}

static void box_blur_v(const float *src, float *dst, int W, int H, int r) {
    if (r <= 0) {
        memcpy(dst, src, (size_t)W * (size_t)H * sizeof(float));
        return;
    }
    if (r > 32) r = 32;
    float inv = 1.0f / (float)(2 * r + 1);
    /* Row-major cache-friendly vertical pass using accumulator row */
    float acc_row[AFSIM_Y_W];
    for (int x = 0; x < W; x++) acc_row[x] = src[x] * (float)(r + 1);
    for (int y = 1; y <= r; y++) {
        int cy = y < H ? y : (H - 1);
        const float *row = src + cy * W;
        for (int x = 0; x < W; x++) acc_row[x] += row[x];
    }
    for (int y = 0; y < H; y++) {
        float *out = dst + y * W;
        for (int x = 0; x < W; x++) out[x] = acc_row[x] * inv;
        int add_y = y + r + 1;
        int sub_y = y - r;
        if (add_y >= H) add_y = H - 1;
        if (sub_y < 0)  sub_y = 0;
        const float *r_add = src + add_y * W;
        const float *r_sub = src + sub_y * W;
        for (int x = 0; x < W; x++) acc_row[x] += r_add[x] - r_sub[x];
    }
}

/* Convert signed defocus (DoF units) to pixel blur radius on 406x270 Y-plane (with SA asymmetry) */
static int dof_to_px_radius(const S5LensProfile *lens, float e_dof) {
    /* 1x DoF = 0.030mm CoC on 36mm sensor -> 0.030/36 * 406 = 0.34 px; 10 DoF -> ~3.4 px radius */
    float sgn = (e_dof >= 0.0f) ? 1.0f : -1.0f;
    float r_f = fabsf(e_dof) * 0.48f * (1.0f + 0.65f * lens->sa_asymmetry * sgn);
    int r = (int)lroundf(r_f);
    if (r > 24) r = 24;
    return r;
}

/* Fast local blur of a bounding box region inside img (in-place via tmp) */
static void blur_rect_inplace(float *img, float *tmp, int W, int H,
                              int x1, int y1, int x2, int y2, int r) {
    if (r <= 0) return;
    if (x1 < 0) x1 = 0;
    if (y1 < 0) y1 = 0;
    if (x2 > W) x2 = W;
    if (y2 > H) y2 = H;
    if (x2 <= x1 + 2 || y2 <= y1 + 2) return;
    if (r > 24) r = 24;
    float inv = 1.0f / (float)(2 * r + 1);

    /* Horizontal */
    for (int y = y1; y < y2; y++) {
        const float *row = img + y * W;
        float *out = tmp + y * W;
        float acc = row[x1] * (float)(r + 1);
        for (int k = 1; k <= r; k++) {
            int cx = x1 + k;
            if (cx >= x2) cx = x2 - 1;
            acc += row[cx];
        }
        for (int x = x1; x < x2; x++) {
            out[x] = acc * inv;
            int ax = x + r + 1; if (ax >= x2) ax = x2 - 1;
            int sx = x - r;     if (sx < x1)  sx = x1;
            acc += row[ax] - row[sx];
        }
    }
    /* Vertical */
    float acc_row[AFSIM_Y_W];
    for (int x = x1; x < x2; x++) acc_row[x] = tmp[y1 * W + x] * (float)(r + 1);
    for (int k = 1; k <= r; k++) {
        int cy = y1 + k; if (cy >= y2) cy = y2 - 1;
        const float *row = tmp + cy * W;
        for (int x = x1; x < x2; x++) acc_row[x] += row[x];
    }
    for (int y = y1; y < y2; y++) {
        float *out = img + y * W;
        for (int x = x1; x < x2; x++) out[x] = acc_row[x] * inv;
        int ay = y + r + 1; if (ay >= y2) ay = y2 - 1;
        int sy = y - r;     if (sy < y1)  sy = y1;
        const float *ra = tmp + ay * W;
        const float *rs = tmp + sy * W;
        for (int x = x1; x < x2; x++) acc_row[x] += ra[x] - rs[x];
    }
}

/* Paint subject/face features into img inside projected box before subject defocus blur */
static void paint_subject_layer(float *img, const float *tex_sub, int W, int H,
                                int x1, int y1, int x2, int y2,
                                float tex_scale, float face_frac, int shift_x, int shift_y) {
    int bx1 = x1 < 0 ? 0 : x1;
    int by1 = y1 < 0 ? 0 : y1;
    int bx2 = x2 > W ? W : x2;
    int by2 = y2 > H ? H : y2;
    if (bx2 <= bx1 || by2 <= by1) return;

    int bw = x2 - x1;
    int bh = y2 - y1;
    /* Head oval & eye contrast features for realistic 2D face/eye tracking */
    float head_cx = 0.5f * (float)(x1 + x2);
    float head_ry = 0.5f * face_frac * (float)bh;
    float head_rx = head_ry * 0.78f;
    float head_cy = (float)y1 + head_ry * 1.15f;

    for (int y = by1; y < by2; y++) {
        float *out = img + y * W;
        int ty = (y - shift_y) % H; if (ty < 0) ty += H;
        const float *trow = tex_sub + ty * W;
        float dy_h = ((float)y - head_cy) / (head_ry > 1.0f ? head_ry : 1.0f);
        for (int x = bx1; x < bx2; x++) {
            int tx = (x - shift_x) % W; if (tx < 0) tx += W;
            float base_v = 126.0f + (trow[tx] - 126.0f) * tex_scale;
            float dx_h = ((float)x - head_cx) / (head_rx > 1.0f ? head_rx : 1.0f);
            float d2 = dx_h * dx_h + dy_h * dy_h;
            if (d2 <= 1.0f) {
                /* Skin tone + bright/dark eyes & brow edges */
                base_v = 165.0f + (trow[tx] - 128.0f) * (0.45f * tex_scale);
                float eye_y = dy_h + 0.12f;
                float eye_l = dx_h + 0.36f;
                float eye_r = dx_h - 0.36f;
                if ((eye_l * eye_l + eye_y * eye_y * 2.2f < 0.045f) ||
                    (eye_r * eye_r + eye_y * eye_y * 2.2f < 0.045f)) {
                    base_v = 36.0f; /* dark pupils/eyes */
                } else if (fabsf(dy_h - 0.38f) < 0.08f && fabsf(dx_h) < 0.32f) {
                    base_v = 92.0f; /* mouth line */
                }
            } else if ((float)y < head_cy + head_ry && bw > 6) {
                continue; /* leave background visible around shoulders/head */
            }
            out[x] = clampf(base_v, 10.0f, 245.0f);
        }
    }
}

void afsim_scene2d_render_and_measure(S5SensorPlant *s,
                                      const S5LensProfile *lens,
                                      const S5WorldFrame *wf,
                                      uint32_t frame_idx,
                                      float t_s,
                                      S5AfObs *obs) {
    (void)frame_idx;
    const int W = AFSIM_Y_W;
    const int H = AFSIM_Y_H;
    float *img = s->work_img;
    float *tmp = s->work_tmp;

    /* 1. Render background layer scaled by bg_tex & blurred by background CoC */
    float e_bg = afsim_signed_err_dof(lens, 1.0f / (wf->bg_z_m > 0.2f ? wf->bg_z_m : 0.2f), wf->lens_diopter);
    int r_bg = dof_to_px_radius(lens, e_bg);
    for (int i = 0; i < W * H; i++) {
        img[i] = 110.0f + (s->tex_bg[i] - 110.0f) * wf->bg_tex;
    }
    if (r_bg > 0) {
        box_blur_h(img, tmp, W, H, r_bg);
        box_blur_v(tmp, img, W, H, r_bg);
    }

    /* 2. Composite distractor (if active) */
    if (wf->dist_active) {
        int dx1 = (int)((wf->dist_x_norm - 0.5f * wf->dist_w_norm) * W);
        int dy1 = (int)((wf->dist_y_norm - 0.5f * wf->dist_h_norm) * H);
        int dx2 = (int)((wf->dist_x_norm + 0.5f * wf->dist_w_norm) * W);
        int dy2 = (int)((wf->dist_y_norm + 0.5f * wf->dist_h_norm) * H);
        paint_subject_layer(img, s->tex_occ, W, H, dx1, dy1, dx2, dy2, wf->dist_tex, 0.22f, dx1, dy1);
        float e_d = afsim_signed_err_dof(lens, 1.0f / (wf->dist_z_m > 0.2f ? wf->dist_z_m : 0.2f), wf->lens_diopter);
        blur_rect_inplace(img, tmp, W, H, dx1 - 4, dy1 - 4, dx2 + 4, dy2 + 4, dof_to_px_radius(lens, e_d));
    }

    /* 3. Composite primary subject at projected size (includes lens focus breathing!) */
    float f_eff = afsim_effective_focal_mm(lens, wf->lens_diopter);
    float z = wf->subject_z_m > 0.15f ? wf->subject_z_m : 0.15f;
    float sw_n = clampf((wf->subject_w_m * f_eff) / (z * 36.0f), 0.03f, 1.2f);
    float sh_n = clampf((wf->subject_h_m * f_eff) / (z * 24.0f), 0.04f, 1.2f);
    int sx1 = (int)((wf->subject_x_norm - 0.5f * sw_n) * W);
    int sy1 = (int)((wf->subject_y_norm - 0.5f * sh_n) * H);
    int sx2 = (int)((wf->subject_x_norm + 0.5f * sw_n) * W);
    int sy2 = (int)((wf->subject_y_norm + 0.5f * sh_n) * H);
    paint_subject_layer(img, s->tex_sub, W, H, sx1, sy1, sx2, sy2,
                        wf->subject_tex, wf->subject_face_frac, sx1, sy1);
    int r_sub = dof_to_px_radius(lens, wf->err_dof);
    if (r_sub > 0) {
        /* 2-pass blur on subject ROI for smoother PSF */
        int r1 = (r_sub + 1) / 2;
        int r2 = r_sub - r1;
        blur_rect_inplace(img, tmp, W, H, sx1 - r_sub, sy1 - r_sub, sx2 + r_sub, sy2 + r_sub, r1);
        if (r2 > 0) blur_rect_inplace(img, tmp, W, H, sx1 - r_sub, sy1 - r_sub, sx2 + r_sub, sy2 + r_sub, r2);
    }

    /* 4. Composite foreground occluder (if active) */
    if (wf->occ_active) {
        int ox1 = (int)((wf->occ_x_norm - 0.5f * wf->occ_w_norm) * W);
        int oy1 = (int)((wf->occ_y_norm - 0.5f * wf->occ_h_norm) * H);
        int ox2 = (int)((wf->occ_x_norm + 0.5f * wf->occ_w_norm) * W);
        int oy2 = (int)((wf->occ_y_norm + 0.5f * wf->occ_h_norm) * H);
        int bx1 = ox1 < 0 ? 0 : ox1, by1 = oy1 < 0 ? 0 : oy1;
        int bx2 = ox2 > W ? W : ox2, by2 = oy2 > H ? H : oy2;
        for (int y = by1; y < by2; y++) {
            for (int x = bx1; x < bx2; x++) {
                img[y * W + x] = 72.0f + (s->tex_occ[y * W + x] - 72.0f) * wf->occ_tex;
            }
        }
        float e_o = afsim_signed_err_dof(lens, 1.0f / (wf->occ_z_m > 0.15f ? wf->occ_z_m : 0.15f), wf->lens_diopter);
        blur_rect_inplace(img, tmp, W, H, ox1 - 6, oy1 - 6, ox2 + 6, oy2 + 6, dof_to_px_radius(lens, e_o));
    }

    /* 5. Apply LED flicker, sensor ISO noise, and quantize into stride-512 Y-plane */
    float flick = 1.0f + wf->flicker_amp * sinf(6.2831853f * wf->flicker_hz * t_s);
    float px_noise = 1.4f * sqrtf(wf->iso / 100.0f) * (lens->f_num_work / 1.8f);
    uint64_t luma_total = 0;

    for (int y = 0; y < H; y++) {
        const float *src = img + y * W;
        uint8_t *dst = s->y_buf + y * AFSIM_Y_STRIDE;
        for (int x = 0; x < W; x++) {
            /* Fast uniform-ish 2-tap hash noise for speed */
            float n = px_noise * (afsim_rng_f01(&s->rng) - afsim_rng_f01(&s->rng)) * 2.45f;
            float v = src[x] * flick + n;
            if (v < 0.0f) v = 0.0f;
            if (v > 255.0f) v = 255.0f;
            uint8_t u8 = (uint8_t)v;
            dst[x] = u8;
            luma_total += u8;
        }
    }
    s->y_seq++;
    obs->y_plane = s->y_buf;
    obs->y_seq = s->y_seq;
    obs->global_luma = (uint16_t)(luma_total / (uint64_t)(W * H));

    /* 6. Hardware-matched 49-zone HF & LF bandpass FIR contrast measured DIRECTLY from Y-plane!
     *    HF kernel: [-1, +2, -1] (high spatial frequency, drops rapidly with CoC)
     *    LF kernel: [-1, -1, +2, +2, -1, -1] (lower spatial frequency, wider capture basin)
     */
    const int zw = W / AFSIM_ZONES_X;
    const int zh = H / AFSIM_ZONES_Y;
    for (int zy = 0; zy < AFSIM_ZONES_Y; zy++) {
        int y0 = zy * zh + 2;
        int y1 = (zy + 1) * zh - 2;
        for (int zx = 0; zx < AFSIM_ZONES_X; zx++) {
            int x0 = zx * zw + 4;
            int x1 = (zx + 1) * zw - 4;
            uint64_t hf_acc = 0;
            uint64_t lf_acc = 0;
            uint64_t lm_acc = 0;
            uint32_t cnt = 0;
            for (int y = y0; y < y1; y += 2) {
                const uint8_t *r = s->y_buf + y * AFSIM_Y_STRIDE;
                for (int x = x0; x < x1; x++) {
                    int g_hf = abs(2 * (int)r[x] - (int)r[x - 1] - (int)r[x + 1]);
                    int g_lf = abs(((int)r[x] + (int)r[x + 1]) * 2
                                 - ((int)r[x - 2] + (int)r[x - 1] + (int)r[x + 2] + (int)r[x + 3]));
                    hf_acc += (uint64_t)g_hf;
                    lf_acc += (uint64_t)g_lf;
                    lm_acc += (uint64_t)r[x];
                    cnt++;
                }
            }
            if (cnt == 0) cnt = 1;
            /* Scale into real S5 0x08B26450 range (~200..9000) */
            float hf_val = clampf(((float)hf_acc / (float)cnt) * 420.0f, 10.0f, 65000.0f);
            float lf_val = clampf(((float)lf_acc / (float)cnt) * 145.0f, 10.0f, 65000.0f);
            int idx = zy * AFSIM_ZONES_X + zx;
            obs->zones[idx].hf = (uint16_t)lroundf(hf_val);
            obs->zones[idx].lf = (uint16_t)lroundf(lf_val);
            obs->zones[idx].sharpness = (uint16_t)clampf((hf_val * 1000.0f) / (lf_val + 200.0f), 0.0f, 65000.0f);
            obs->zones[idx].mean_luma = (uint16_t)(lm_acc / cnt);
        }
    }
}
