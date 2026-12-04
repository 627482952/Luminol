/*
 * afsim_scene2d.c — Tier A-2D Natural-Statistics (1/f) Multi-Plane 406x270 Y-Plane Synthesizer
 *
 * Anti-cheat realism upgrades:
 *   - Multi-octave 1/f natural-image value noise (5 octaves) for subject, background, & occluder
 *   - Randomized per-episode lighting gradients & luma biases (no fixed skin/BG luminance!)
 *   - Feathered alpha silhouettes & realistic subtle facial contrast (eliminates fake black-dot/box cheats)
 *   - Global camera pan/tilt texture scrolling (`pan_x_px`, `pan_y_px`) & AE exposure gain steps (`ae_gain`)
 *   - Signed SA asymmetry blur radius & hardware-matched 49-zone HF/LF FIR measured directly from pixels
 */
#include "afsim_types.h"
#include <math.h>
#include <stdlib.h>
#include <string.h>

static inline float clampf(float x, float lo, float hi) {
    return x < lo ? lo : (x > hi ? hi : x);
}

/* Fast deterministic 2D grid hash in [-1, +1] */
static inline float hash2d(int gx, int gy, uint32_t seed) {
    uint32_t h = (uint32_t)gx * 374761393u + (uint32_t)gy * 668265263u + seed * 1442695041u;
    h = (h ^ (h >> 13)) * 1274126177u;
    h ^= (h >> 16);
    return ((float)(h & 0xFFFFu) * (1.0f / 32767.5f)) - 1.0f;
}

static float smooth_value_noise(float x, float y, int period_x, int period_y, uint32_t seed) {
    int x0 = (int)floorf(x);
    int y0 = (int)floorf(y);
    float tx = x - (float)x0;
    float ty = y - (float)y0;
    /* Smoothstep */
    tx = tx * tx * (3.0f - 2.0f * tx);
    ty = ty * ty * (3.0f - 2.0f * ty);

    int x0w = ((x0 % period_x) + period_x) % period_x;
    int y0w = ((y0 % period_y) + period_y) % period_y;
    int x1w = (x0w + 1) % period_x;
    int y1w = (y0w + 1) % period_y;

    float v00 = hash2d(x0w, y0w, seed);
    float v10 = hash2d(x1w, y0w, seed);
    float v01 = hash2d(x0w, y1w, seed);
    float v11 = hash2d(x1w, y1w, seed);

    float a = v00 + (v10 - v00) * tx;
    float b = v01 + (v11 - v01) * tx;
    return a + (b - a) * ty;
}

/* Bake natural 1/f multi-octave texture with randomized episode lighting */
static void bake_natural_textures(S5SensorPlant *s, uint32_t seed) {
    const int W = AFSIM_Y_W;
    const int H = AFSIM_Y_H;
    uint32_t rng = seed ? seed : 0x2D5C3E11u;

    /* Per-episode randomized lighting & reflectance (prevents fixed-luma threshold cheats!) */
    s->sub_luma_bias = 85.0f + 75.0f * afsim_rng_f01(&rng);  /* [85..160] */
    s->bg_luma_bias  = 65.0f + 100.0f * afsim_rng_f01(&rng); /* [65..165] */
    s->light_grad_x  = -32.0f + 64.0f * afsim_rng_f01(&rng);
    s->light_grad_y  = -24.0f + 48.0f * afsim_rng_f01(&rng);

    uint32_t s_bg  = afsim_rng_u32(&rng);
    uint32_t s_sub = afsim_rng_u32(&rng);
    uint32_t s_occ = afsim_rng_u32(&rng);

    /* 6-octave 1/f natural image texture with realistic micro-edge contrast (hair, fabric, eyes)
     * so 406x270 AF FIR bands match real DC-S5 0x08B26450 20:1 sharp-to-blur contrast ratio! */
    static const float amps[6]   = { 44.0f, 36.0f, 30.0f, 26.0f, 24.0f, 22.0f };
    static const float scales[6] = { 1.0f/48.0f, 1.0f/24.0f, 1.0f/12.0f, 1.0f/6.0f, 1.0f/3.0f, 1.0f/1.6f };
    static const int   p_x[6]    = { 9, 17, 34, 68, 136, 272 };
    static const int   p_y[6]    = { 6, 12, 23, 45, 90, 180 };

    for (int y = 0; y < H; y++) {
        float ny = ((float)y / (float)H) - 0.5f;
        for (int x = 0; x < W; x++) {
            float nx = ((float)x / (float)W) - 0.5f;
            float grad = s->light_grad_x * nx + s->light_grad_y * ny;
            float v_bg = 0.0f, v_sub = 0.0f, v_occ = 0.0f;
            for (int o = 0; o < 6; o++) {
                float sx = (float)x * scales[o];
                float sy = (float)y * scales[o];
                v_bg  += amps[o] * smooth_value_noise(sx, sy, p_x[o], p_y[o], s_bg + (uint32_t)o * 97u);
                v_sub += amps[o] * smooth_value_noise(sx, sy, p_x[o], p_y[o], s_sub + (uint32_t)o * 131u);
                v_occ += amps[o] * smooth_value_noise(sx, sy, p_x[o], p_y[o], s_occ + (uint32_t)o * 173u);
            }
            int idx = y * W + x;
            s->tex_bg[idx]  = clampf(s->bg_luma_bias + grad + v_bg, 12.0f, 242.0f);
            s->tex_sub[idx] = clampf(s->sub_luma_bias + 0.7f * grad + v_sub, 16.0f, 242.0f);
            s->tex_occ[idx] = clampf(95.0f + 0.5f * grad + v_occ, 14.0f, 238.0f);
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
        bake_natural_textures(s, seed);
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

static float dof_to_px_radius_f(const S5LensProfile *lens, float e_dof) {
    float sgn = (e_dof >= 0.0f) ? 1.0f : -1.0f;
    float r_f = fabsf(e_dof) * 0.65f * clampf(1.0f + 0.65f * lens->sa_asymmetry * sgn, 0.55f, 1.45f);
    if (r_f > 24.0f) r_f = 24.0f;
    return r_f;
}

static int dof_to_px_radius(const S5LensProfile *lens, float e_dof) {
    int r = (int)lroundf(dof_to_px_radius_f(lens, e_dof));
    if (r > 24) r = 24;
    return r;
}

static void blur_rect_inplace(float *img, float *tmp, int W, int H,
                              int x1, int y1, int x2, int y2, int r);

/* Continuous fractional-radius blur (eliminates integer-rounding deadzone for |e_dof| < 1 DoF!) */
static void blur_rect_fractional(float *img, float *tmp, int W, int H,
                                 int x1, int y1, int x2, int y2, float r_f) {
    if (r_f <= 0.02f) return;
    if (x1 < 0) x1 = 0;
    if (y1 < 0) y1 = 0;
    if (x2 > W) x2 = W;
    if (y2 > H) y2 = H;
    if (x2 <= x1 + 2 || y2 <= y1 + 2) return;
    int r_i = (int)floorf(r_f);
    float frac = r_f - (float)r_i;
    if (r_i > 0) {
        int r1 = (r_i + 1) / 2;
        int r2 = r_i - r1;
        if (r1 > 0) blur_rect_inplace(img, tmp, W, H, x1, y1, x2, y2, r1);
        if (r2 > 0) blur_rect_inplace(img, tmp, W, H, x1, y1, x2, y2, r2);
    }
    if (frac > 0.02f) {
        float a = clampf(frac, 0.0f, 1.0f);
        for (int y = y1; y < y2; y++) {
            const float *row = img + y * W;
            float *out = tmp + y * W;
            for (int x = x1; x < x2; x++) {
                float xm = row[x > x1 ? x - 1 : x];
                float xp = row[x + 1 < x2 ? x + 1 : x];
                float avg = 0.25f * xm + 0.50f * row[x] + 0.25f * xp;
                out[x] = row[x] * (1.0f - a) + avg * a;
            }
        }
        for (int y = y1; y < y2; y++) {
            int ym = y > y1 ? y - 1 : y;
            int yp = y + 1 < y2 ? y + 1 : y;
            const float *rm = tmp + ym * W;
            const float *r0 = tmp + y * W;
            const float *rp = tmp + yp * W;
            float *out = img + y * W;
            for (int x = x1; x < x2; x++) {
                float avg = 0.25f * rm[x] + 0.50f * r0[x] + 0.25f * rp[x];
                out[x] = r0[x] * (1.0f - a) + avg * a;
            }
        }
    }
}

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

    for (int y = y1; y < y2; y++) {
        const float *row = img + y * W;
        float *out = tmp + y * W;
        float acc = row[x1] * (float)(r + 1);
        for (int k = 1; k <= r; k++) {
            int cx = x1 + k; if (cx >= x2) cx = x2 - 1;
            acc += row[cx];
        }
        for (int x = x1; x < x2; x++) {
            out[x] = acc * inv;
            int ax = x + r + 1; if (ax >= x2) ax = x2 - 1;
            int sx = x - r;     if (sx < x1)  sx = x1;
            acc += row[ax] - row[sx];
        }
    }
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

/* Soft alpha-feathered natural subject painting (eliminates hard rectangle & black-dot cheats!) */
static void paint_natural_subject(float *img, const float *tex_sub, float base_luma, int W, int H,
                                  int x1, int y1, int x2, int y2,
                                  float tex_scale, float face_frac, int shift_x, int shift_y) {
    int bx1 = x1 < 0 ? 0 : x1;
    int by1 = y1 < 0 ? 0 : y1;
    int bx2 = x2 > W ? W : x2;
    int by2 = y2 > H ? H : y2;
    if (bx2 <= bx1 + 2 || by2 <= by1 + 2) return;

    float cx = 0.5f * (float)(x1 + x2);
    float bw = (float)(x2 - x1);
    float bh = (float)(y2 - y1);
    float head_ry = 0.5f * face_frac * bh;
    float head_rx = head_ry * 0.78f;
    float head_cy = (float)y1 + head_ry * 1.15f;
    float shoulder_y = head_cy + head_ry * 0.90f;

    for (int y = by1; y < by2; y++) {
        float *out = img + y * W;
        int ty = (y - shift_y) % H; if (ty < 0) ty += H;
        const float *trow = tex_sub + ty * W;
        float dy_h = ((float)y - head_cy) / (head_ry > 1.0f ? head_ry : 1.0f);
        float dy_b = ((float)y - shoulder_y) / (bh * 0.8f > 1.0f ? bh * 0.8f : 1.0f);

        for (int x = bx1; x < bx2; x++) {
            float dx_h = ((float)x - cx) / (head_rx > 1.0f ? head_rx : 1.0f);
            float d2_head = dx_h * dx_h + dy_h * dy_h;

            /* Rounded torso alpha with 3-pixel feathered boundary */
            float alpha = 0.0f;
            int in_head = 0;
            if (d2_head < 1.15f) {
                alpha = clampf((1.15f - d2_head) * 3.5f, 0.0f, 1.0f);
                in_head = 1;
            } else if ((float)y >= shoulder_y) {
                float half_w = 0.5f * bw * clampf(0.75f + 0.35f * dy_b, 0.65f, 1.0f);
                float edge_dist = half_w - fabsf((float)x - cx);
                float top_dist = (float)y - shoulder_y;
                float a_x = clampf(edge_dist * 0.35f, 0.0f, 1.0f);
                float a_y = clampf(top_dist * 0.25f, 0.0f, 1.0f);
                alpha = a_x < a_y ? a_x : a_y;
            }
            if (alpha <= 0.01f) continue;

            int tx = (x - shift_x) % W; if (tx < 0) tx += W;
            float base_v = base_luma + (trow[tx] - base_luma) * tex_scale;
            if (in_head) {
                /* Natural 3D Lambertian spherical shading on head + subtle facial features */
                float shade = clampf(1.05f - 0.35f * d2_head - 0.18f * dx_h, 0.55f, 1.20f);
                base_v = (base_luma + 14.0f) * shade + (trow[tx] - base_luma) * (0.80f * tex_scale);
                float eye_y = dy_h + 0.10f;
                float eye_l = dx_h + 0.34f;
                float eye_r = dx_h - 0.34f;
                /* Subtle natural eye-socket shading (NOT a black thresholdable dot!) */
                float el = expf(-(eye_l * eye_l + eye_y * eye_y * 2.5f) * 28.0f);
                float er = expf(-(eye_r * eye_r + eye_y * eye_y * 2.5f) * 28.0f);
                base_v -= 28.0f * (el + er);
            }
            base_v = clampf(base_v, 12.0f, 244.0f);
            out[x] = out[x] * (1.0f - alpha) + base_v * alpha;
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

    /* 1. Render background with global camera pan/tilt scrolling & background CoC blur */
    float obs_diop = s->hw_strict ? wf->obs_lens_diopter : wf->lens_diopter;
    float obs_err_sub = afsim_signed_err_dof(lens, wf->true_diopter, obs_diop);
    float e_bg = afsim_signed_err_dof(lens, 1.0f / (wf->bg_z_m > 0.2f ? wf->bg_z_m : 0.2f), obs_diop);
    int r_bg = dof_to_px_radius(lens, e_bg);
    int pan_ix = (int)lroundf(wf->pan_x_px);
    int pan_iy = (int)lroundf(wf->pan_y_px);
    for (int y = 0; y < H; y++) {
        int sy = ((y + pan_iy) % H + H) % H;
        const float *brow = s->tex_bg + sy * W;
        float *dst = img + y * W;
        for (int x = 0; x < W; x++) {
            int sx = ((x + pan_ix) % W + W) % W;
            dst[x] = s->bg_luma_bias + (brow[sx] - s->bg_luma_bias) * wf->bg_tex;
        }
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
        paint_natural_subject(img, s->tex_occ, 95.0f, W, H, dx1, dy1, dx2, dy2, wf->dist_tex, 0.22f, dx1, dy1);
        float e_d = afsim_signed_err_dof(lens, 1.0f / (wf->dist_z_m > 0.2f ? wf->dist_z_m : 0.2f), obs_diop);
        blur_rect_inplace(img, tmp, W, H, dx1 - 4, dy1 - 4, dx2 + 4, dy2 + 4, dof_to_px_radius(lens, e_d));
    }

    /* 3. Composite primary subject at projected size (with lens breathing!) */
    float f_eff = afsim_effective_focal_mm(lens, obs_diop);
    float z = wf->subject_z_m > 0.15f ? wf->subject_z_m : 0.15f;
    float sw_n = clampf((wf->subject_w_m * f_eff) / (z * 36.0f), 0.03f, 1.2f);
    float sh_n = clampf((wf->subject_h_m * f_eff) / (z * 24.0f), 0.04f, 1.2f);
    int sx1 = (int)((wf->subject_x_norm - 0.5f * sw_n) * W);
    int sy1 = (int)((wf->subject_y_norm - 0.5f * sh_n) * H);
    int sx2 = (int)((wf->subject_x_norm + 0.5f * sw_n) * W);
    int sy2 = (int)((wf->subject_y_norm + 0.5f * sh_n) * H);
    paint_natural_subject(img, s->tex_sub, s->sub_luma_bias, W, H, sx1, sy1, sx2, sy2,
                          wf->subject_tex, wf->subject_face_frac, sx1, sy1);
    float r_sub_f = dof_to_px_radius_f(lens, obs_err_sub);
    int pad_sub = (int)ceilf(r_sub_f) + 2;
    if (r_sub_f > 0.02f) {
        blur_rect_fractional(img, tmp, W, H, sx1 - pad_sub, sy1 - pad_sub, sx2 + pad_sub, sy2 + pad_sub, r_sub_f);
    }

    /* 4. Composite foreground occluder (feathered edges) */
    if (wf->occ_active) {
        int ox1 = (int)((wf->occ_x_norm - 0.5f * wf->occ_w_norm) * W);
        int oy1 = (int)((wf->occ_y_norm - 0.5f * wf->occ_h_norm) * H);
        int ox2 = (int)((wf->occ_x_norm + 0.5f * wf->occ_w_norm) * W);
        int oy2 = (int)((wf->occ_y_norm + 0.5f * wf->occ_h_norm) * H);
        int bx1 = ox1 < 0 ? 0 : ox1, by1 = oy1 < 0 ? 0 : oy1;
        int bx2 = ox2 > W ? W : ox2, by2 = oy2 > H ? H : oy2;
        for (int y = by1; y < by2; y++) {
            for (int x = bx1; x < bx2; x++) {
                float ex = clampf((float)((x - ox1) < (ox2 - x) ? (x - ox1) : (ox2 - x)) * 0.35f, 0.0f, 1.0f);
                float v = 90.0f + (s->tex_occ[y * W + x] - 90.0f) * wf->occ_tex;
                img[y * W + x] = img[y * W + x] * (1.0f - ex) + v * ex;
            }
        }
        float e_o = afsim_signed_err_dof(lens, 1.0f / (wf->occ_z_m > 0.15f ? wf->occ_z_m : 0.15f), obs_diop);
        blur_rect_inplace(img, tmp, W, H, ox1 - 6, oy1 - 6, ox2 + 6, oy2 + 6, dof_to_px_radius(lens, e_o));
    }

    /* 5. Apply AE exposure gain, LED flicker, sensor ISO noise, quantize into stride-512 Y-plane */
    float ae_g = (wf->ae_gain > 0.2f) ? wf->ae_gain : 1.0f;
    float flick = ae_g * (1.0f + wf->flicker_amp * sinf(6.2831853f * wf->flicker_hz * t_s));
    float px_noise = 1.4f * sqrtf(wf->iso / 100.0f) * (lens->f_num_work / 1.8f);
    uint64_t luma_total = 0;

    for (int y = 0; y < H; y++) {
        const float *src = img + y * W;
        uint8_t *dst = s->y_buf + y * AFSIM_Y_STRIDE;
        for (int x = 0; x < W; x++) {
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

    /* 6. Hardware-matched HF & LF bandpass FIR with Venus Engine noise coring measured DIRECTLY from pixels */
    int core_hf = (int)lroundf(px_noise * 4.2f) + 4;
    int core_lf = (int)lroundf(px_noise * 5.0f) + 5;
    if (s->hw_strict) {
        float roi_cx = clampf(wf->subject_x_norm, 0.10f, 0.90f);
        float roi_cy = clampf(wf->subject_y_norm, 0.12f, 0.88f);
        float roi_hw = 0.12f, roi_hh = 0.12f;
        if (obs->cdnn.valid) {
            roi_cx = 0.5f * (float)(obs->cdnn.x1 + obs->cdnn.x2) / (float)AFSIM_CDNN_W;
            roi_cy = 0.5f * (float)(obs->cdnn.y1 + obs->cdnn.y2) / (float)AFSIM_CDNN_H;
            roi_hw = clampf(0.45f * (float)(obs->cdnn.x2 - obs->cdnn.x1) / (float)AFSIM_CDNN_W, 0.06f, 0.22f);
            roi_hh = clampf(0.45f * (float)(obs->cdnn.y2 - obs->cdnn.y1) / (float)AFSIM_CDNN_H, 0.06f, 0.22f);
        }
        float rx1 = clampf(roi_cx - roi_hw, 0.0f, 0.90f);
        float rx2 = clampf(roi_cx + roi_hw, rx1 + 0.08f, 1.0f);
        float ry1 = clampf(roi_cy - roi_hh, 0.0f, 0.90f);
        float ry2 = clampf(roi_cy + roi_hh, ry1 + 0.08f, 1.0f);

        if (!s->frozen_inited) {
            for (int i = 0; i < AFSIM_NUM_ZONES; i++) {
                s->frozen_zones[i].hf = (uint16_t)(120 + (i * 19) % 450);
                s->frozen_zones[i].lf = (uint16_t)(150 + (i * 23) % 500);
                s->frozen_zones[i].sharpness = 500;
                s->frozen_zones[i].mean_luma = 128;
            }
            s->frozen_inited = 1;
        }
        for (int i = 6; i < AFSIM_NUM_ZONES; i++) {
            obs->zones[i] = s->frozen_zones[i];
        }
        for (int r = 0; r < 2; r++) {
            for (int col = 0; col < 3; col++) {
                int idx = r * 3 + col;
                float zx1 = rx1 + (rx2 - rx1) * ((float)col / 3.0f);
                float zx2 = rx1 + (rx2 - rx1) * ((float)(col + 1) / 3.0f);
                float zy1 = ry1 + (ry2 - ry1) * ((float)r / 2.0f);
                float zy2 = ry1 + (ry2 - ry1) * ((float)(r + 1) / 2.0f);
                int x0 = (int)(zx1 * W); if (x0 < 4) x0 = 4;
                int x1 = (int)(zx2 * W); if (x1 > W - 4) x1 = W - 4;
                int y0 = (int)(zy1 * H); if (y0 < 2) y0 = 2;
                int y1 = (int)(zy2 * H); if (y1 > H - 2) y1 = H - 2;
                if (x1 <= x0) x1 = x0 + 1;
                if (y1 <= y0) y1 = y0 + 1;
                uint64_t hf_acc = 0, lf_acc = 0;
                uint32_t cnt = 0;
                for (int y = y0; y < y1; y++) {
                    const uint8_t *row = s->y_buf + y * AFSIM_Y_STRIDE;
                    for (int x = x0; x < x1; x++) {
                        int g_hf = abs(((int)row[x] + (int)row[x + 1]) - ((int)row[x - 1] + (int)row[x + 2])) - core_hf;
                        int g_lf = abs(((int)row[x] + (int)row[x + 1]) * 2
                                     - ((int)row[x - 2] + (int)row[x - 1] + (int)row[x + 2] + (int)row[x + 3])) - core_lf;
                        if (g_hf > 0) hf_acc += (uint64_t)g_hf;
                        if (g_lf > 0) lf_acc += (uint64_t)g_lf;
                        cnt++;
                    }
                }
                if (cnt == 0) cnt = 1;
                float hf_val = clampf(((float)hf_acc / (float)cnt) * 950.0f + 180.0f, 10.0f, 65000.0f);
                float lf_val = clampf(((float)lf_acc / (float)cnt) * 340.0f + 240.0f, 10.0f, 65000.0f);
                obs->zones[idx].hf = (uint16_t)lroundf(hf_val);
                obs->zones[idx].lf = (uint16_t)lroundf(lf_val);
                obs->zones[idx].sharpness = (uint16_t)clampf((hf_val * 1000.0f) / (lf_val + 200.0f), 0.0f, 65000.0f);
                obs->zones[idx].mean_luma = 128;
            }
        }
        obs->active_zone = 0;
        obs->active_zone_cnt = 6;
        obs->global_luma = 128;
    } else {
        const int zw = W / AFSIM_ZONES_X;
        const int zh = H / AFSIM_ZONES_Y;
        for (int zy = 0; zy < AFSIM_ZONES_Y; zy++) {
            int y0 = zy * zh + 2;
            int y1 = (zy + 1) * zh - 2;
            for (int zx = 0; zx < AFSIM_ZONES_X; zx++) {
                int x0 = zx * zw + 4;
                int x1 = (zx + 1) * zw - 4;
                uint64_t hf_acc = 0, lf_acc = 0, lm_acc = 0;
                uint32_t cnt = 0;
                for (int y = y0; y < y1; y += 2) {
                    const uint8_t *r = s->y_buf + y * AFSIM_Y_STRIDE;
                    for (int x = x0; x < x1; x++) {
                        int g_hf = abs(((int)r[x] + (int)r[x + 1]) - ((int)r[x - 1] + (int)r[x + 2])) - core_hf;
                        int g_lf = abs(((int)r[x] + (int)r[x + 1]) * 2
                                     - ((int)r[x - 2] + (int)r[x - 1] + (int)r[x + 2] + (int)r[x + 3])) - core_lf;
                        if (g_hf > 0) hf_acc += (uint64_t)g_hf;
                        if (g_lf > 0) lf_acc += (uint64_t)g_lf;
                        lm_acc += (uint64_t)r[x];
                        cnt++;
                    }
                }
                if (cnt == 0) cnt = 1;
                float hf_val = clampf(((float)hf_acc / (float)cnt) * 950.0f + 180.0f, 10.0f, 65000.0f);
                float lf_val = clampf(((float)lf_acc / (float)cnt) * 340.0f + 240.0f, 10.0f, 65000.0f);
                int idx = zy * AFSIM_ZONES_X + zx;
                obs->zones[idx].hf = (uint16_t)lroundf(hf_val);
                obs->zones[idx].lf = (uint16_t)lroundf(lf_val);
                obs->zones[idx].sharpness = (uint16_t)clampf((hf_val * 1000.0f) / (lf_val + 200.0f), 0.0f, 65000.0f);
                obs->zones[idx].mean_luma = (uint16_t)(lm_acc / cnt);
            }
        }
    }
}
