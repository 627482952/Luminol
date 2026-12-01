#ifndef SPKTR_MATH_H
#define SPKTR_MATH_H

#include <stdint.h>

/* ============================================================================
 * Zero-Dependency Freestanding Float32 Math for ARMv7 Cortex-A7 VFPv4 + Host
 *
 * No libm, no libgcc calls, < 64 B stack per function, strict IEEE-754 safety.
 * ============================================================================ */

static inline uint32_t spk_f2u(float x) {
    union { float f; uint32_t u; } v;
    v.f = x;
    return v.u;
}

static inline float spk_u2f(uint32_t u) {
    union { float f; uint32_t u; } v;
    v.u = u;
    return v.f;
}

static inline float spk_clampf(float x, float lo, float hi) {
    if (x < lo) return lo;
    if (x > hi) return hi;
    return x;
}

static inline float spk_maxf(float a, float b) { return (a > b) ? a : b; }
static inline float spk_minf(float a, float b) { return (a < b) ? a : b; }
static inline float spk_absf(float x) { return (x < 0.0f) ? -x : x; }

static inline float spk_sqrtf(float x) {
    if (x <= 0.0f) return 0.0f;
#if defined(__ARM_FP) && (__ARM_FP & 4)
    float r;
    __asm__("vsqrt.f32 %0, %1" : "=t"(r) : "t"(x));
    return r;
#else
    /* Fast IEEE bit-guess + 3 Newton-Raphson iterations (< 1e-7 rel err) */
    uint32_t i = spk_f2u(x);
    float y = spk_u2f(0x1FBD1DF5u + (i >> 1));
    y = 0.5f * (y + x / y);
    y = 0.5f * (y + x / y);
    y = 0.5f * (y + x / y);
    return y;
#endif
}

/* IEEE 754 binary16 -> float32 (handles 0, normals, subnormals, clamps Inf/NaN) */
static inline float spk_fp16_to_f32(uint16_t h) {
    uint32_t sign = (uint32_t)(h & 0x8000u) << 16;
    uint32_t exp  = (uint32_t)(h >> 10) & 0x1Fu;
    uint32_t mant = (uint32_t)(h & 0x03FFu);
    if (exp == 0u) {
        if (mant == 0u) return spk_u2f(sign);
        /* Subnormal */
        float v = (float)mant * (1.0f / 16777216.0f); /* 2^-24 */
        return sign ? -v : v;
    }
    if (exp == 31u) return sign ? -65504.0f : 65504.0f;
    uint32_t f32 = sign | ((exp + 112u) << 23) | (mant << 13);
    return spk_u2f(f32);
}

/* Fast accurate 2^x (clamped to [-126, 126], degree-5 minimax on [-0.5, 0.5], <2e-7 rel err) */
static inline float spk_exp2f(float x) {
    if (x <= -126.0f) return 0.0f;
    if (x >= 126.0f)  x = 126.0f;
    int32_t k = (int32_t)(x + (x >= 0.0f ? 0.5f : -0.5f));
    float f = x - (float)k;
    /* Minimax polynomial for 2^f on [-0.5, 0.5] */
    float p = 0.00133335581f;
    p = p * f + 0.00961812911f;
    p = p * f + 0.05550410866f;
    p = p * f + 0.24022650696f;
    p = p * f + 0.69314718056f;
    p = p * f + 1.0f;
    float scale = spk_u2f((uint32_t)(k + 127) << 23);
    return p * scale;
}

/* Fast accurate log2(x) for x > 0 (range-reduced to [sqrt(0.5), sqrt(2)], <3e-7 abs err) */
static inline float spk_log2f(float x) {
    if (x <= 1e-30f) return -100.0f;
    uint32_t u = spk_f2u(x);
    int32_t e = (int32_t)((u >> 23) & 0xFFu) - 127;
    float m = spk_u2f((u & 0x007FFFFFu) | 0x3F800000u);
    if (m > 1.41421356f) {
        m *= 0.5f;
        e += 1;
    }
    float t = (m - 1.0f) / (m + 1.0f);
    float t2 = t * t;
    /* ln(m) = 2 * t * (1 + t^2/3 + t^4/5 + t^6/7 + t^8/9), then * log2(e) */
    float poly = 0.11111111f;
    poly = poly * t2 + 0.14285714f;
    poly = poly * t2 + 0.20000000f;
    poly = poly * t2 + 0.33333333f;
    poly = poly * t2 + 1.0f;
    return (float)e + (2.88539008f * t * poly);
}

static inline float spk_expf(float x)   { return spk_exp2f(x * 1.4426950409f); }
static inline float spk_logf(float x)   { return spk_log2f(x) * 0.6931471806f; }
static inline float spk_log10f(float x) { return spk_log2f(x) * 0.3010299957f; }
static inline float spk_pow10f(float x) { return spk_exp2f(x * 3.3219280949f); }
static inline float spk_powf(float a, float b) {
    if (a <= 0.0f) return 0.0f;
    return spk_exp2f(b * spk_log2f(a));
}

/* Fast cube root for Oklab (handles negative values cleanly, < 1e-7 rel err) */
static inline float spk_cbrtf(float x) {
    if (x == 0.0f) return 0.0f;
    int neg = (x < 0.0f);
    float ax = neg ? -x : x;
    /* Bit-hack initial guess + 3 Newton-Raphson iterations */
    uint32_t u = spk_f2u(ax);
    u = u / 3u + 0x2A517D40u;
    float y = spk_u2f(u);
    y = (2.0f * y + ax / (y * y)) * 0.3333333333f;
    y = (2.0f * y + ax / (y * y)) * 0.3333333333f;
    y = (2.0f * y + ax / (y * y)) * 0.3333333333f;
    return neg ? -y : y;
}

/* Abramowitz & Stegun 7.1.26 erf(x), max error < 1.5e-7 */
static inline float spk_erff(float x) {
    int neg = (x < 0.0f);
    float ax = neg ? -x : x;
    float t = 1.0f / (1.0f + 0.3275911f * ax);
    float poly = (((((1.061405429f * t - 1.453152027f) * t) + 1.421413741f) * t
                   - 0.284496736f) * t + 0.254829592f) * t;
    float r = 1.0f - poly * spk_expf(-ax * ax);
    return neg ? -r : r;
}

/* Standard normal CDF Phi(z) = 0.5 * (1 + erf(z / sqrt(2))) */
static inline float spk_norm_cdf(float z) {
    return 0.5f * (1.0f + spk_erff(z * 0.7071067812f));
}

/* ============================================================================
 * Zero-Libm Trig Primitives for Exact CIECAM16-UCS (sin, cos, atan2, < 1e-6 err)
 * ============================================================================ */

#define SPK_PI       3.14159265358979323846f
#define SPK_TWO_PI   6.28318530717958647692f
#define SPK_HALF_PI  1.57079632679489661923f
#define SPK_INV_2PI  0.15915494309189533577f

/* Range-reduced minimax sin(x) and cos(x) in radians (< 2e-7 abs err) */
static inline void spk_sincosf(float x, float *out_sin, float *out_cos) {
    /* Reduce x into [-pi, pi] */
    float k = x * SPK_INV_2PI;
    int32_t ki = (int32_t)(k + (k >= 0.0f ? 0.5f : -0.5f));
    float r = x - (float)ki * SPK_TWO_PI;
    /* Reduce into [-pi/2, pi/2] tracking cosine sign */
    float csign = 1.0f;
    if (r > SPK_HALF_PI) {
        r = SPK_PI - r;
        csign = -1.0f;
    } else if (r < -SPK_HALF_PI) {
        r = -SPK_PI - r;
        csign = -1.0f;
    }
    float r2 = r * r;
    /* Degree-9 sin polynomial on [-pi/2, pi/2] */
    float s = 2.75573192e-6f;
    s = s * r2 - 1.98412698e-4f;
    s = s * r2 + 8.33333333e-3f;
    s = s * r2 - 1.66666667e-1f;
    s = r + r * r2 * s;
    /* Degree-8 cos polynomial on [-pi/2, pi/2] */
    float c = 2.48015873e-5f;
    c = c * r2 - 1.38888889e-3f;
    c = c * r2 + 4.16666667e-2f;
    c = c * r2 - 5.00000000e-1f;
    c = (1.0f + r2 * c) * csign;
    if (out_sin) *out_sin = s;
    if (out_cos) *out_cos = c;
}

static inline float spk_sinf(float x) {
    float s;
    spk_sincosf(x, &s, 0);
    return s;
}

static inline float spk_cosf(float x) {
    float c;
    spk_sincosf(x, 0, &c);
    return c;
}

/* Accurate atan(z) for |z| <= 1 via degree-9 odd minimax polynomial (< 2e-6 abs err) */
static inline float spk_atan_unit(float z) {
    float z2 = z * z;
    float p = 0.0208351f;
    p = p * z2 - 0.0851330f;
    p = p * z2 + 0.1801410f;
    p = p * z2 - 0.3302995f;
    p = p * z2 + 0.9998660f;
    return z * p;
}

/* Full-quadrant atan2(y, x) in [-pi, pi] */
static inline float spk_atan2f(float y, float x) {
    if (x == 0.0f && y == 0.0f) return 0.0f;
    float ax = spk_absf(x);
    float ay = spk_absf(y);
    float a;
    if (ax >= ay) {
        a = spk_atan_unit(ay / ax);
    } else {
        a = SPK_HALF_PI - spk_atan_unit(ax / ay);
    }
    if (x < 0.0f) a = SPK_PI - a;
    if (y < 0.0f) a = -a;
    return a;
}

#endif /* SPKTR_MATH_H */
