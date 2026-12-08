/* Host Unit Tests for Luminol HDR Gain Map (hdrgm.s5p) Modules
 *
 * Build & run:
 *   cc -Wall -Wextra -Werror -O2 -I plugins tests/test_hdrgm.c -lm -o /tmp/test_hdrgm && /tmp/test_hdrgm
 */
#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include <string.h>
#include <math.h>
#include <assert.h>

#include "hdrgm_inc/hdrgm_math.h"
#include "hdrgm_inc/hdrgm_iso21496.h"
#include "hdrgm_inc/hdrgm_jpeg.h"

static void test_fixed_log2_accuracy(void) {
    double max_err = 0.0;
    for (uint32_t x = 1u; x <= 65535u; x += (x < 256u ? 1u : 13u)) {
        uint32_t got = hdrgm_log2_q12(x);
        double expected = log2((double)x) * 4096.0;
        double err_ev = fabs((double)got - expected) / 4096.0;
        if (err_ev > max_err) max_err = err_ev;
    }
    assert(max_err < 0.005);
    printf("[PASS] 1. Fixed-point log2 accuracy: max_err=%.5f EV (< 0.005 EV)\n", max_err);
}

static void test_lut_monotonicity_and_headroom(void) {
    HdrGmLut vlog_lut, hlg_lut;
    hdrgm_rebuild_luts(&vlog_lut, HDRGM_CS_VLOG, 12u); /* +3.0 EV */
    hdrgm_rebuild_luts(&hlg_lut,  HDRGM_CS_HLG,   8u); /* +2.0 EV */

    /* SDR tone curve and Gain Map must be monotonically non-decreasing */
    for (uint32_t i = 1u; i < 256u; ++i) {
        assert(vlog_lut.y_sdr[i] >= vlog_lut.y_sdr[i - 1u]);
        assert(vlog_lut.gm_u8[i] >= vlog_lut.gm_u8[i - 1u]);
        assert(hlg_lut.y_sdr[i]  >= hlg_lut.y_sdr[i - 1u]);
        assert(hlg_lut.gm_u8[i]  >= hlg_lut.gm_u8[i - 1u]);
    }
    /* Midtones (<= 0.75 linear) must have zero gain; highlights must push near 255 */
    assert(vlog_lut.gm_u8[0] == 0u);
    assert(vlog_lut.gm_u8[108] == 0u); /* 18% grey */
    assert(vlog_lut.gm_u8[255] == 255u);
    assert(hlg_lut.gm_u8[0] == 0u);
    assert(hlg_lut.gm_u8[255] >= 200u);
    printf("[PASS] 2. V-Log/HLG Tone-Map & Gain Map LUT monotonicity: "
           "VLog[108]->SDR=%u/GM=%u, VLog[255]->SDR=%u/GM=%u, HLG[255]->GM=%u\n",
           vlog_lut.y_sdr[108], vlog_lut.gm_u8[108],
           vlog_lut.y_sdr[255], vlog_lut.gm_u8[255], hlg_lut.gm_u8[255]);
}

static void test_iso21496_binary_layout(void) {
    uint8_t prim[64], gm[128];
    uint32_t plen = hdrgm_build_iso_primary_app2(prim, sizeof(prim));
    uint32_t glen = hdrgm_build_iso_gainmap_app2(gm, sizeof(gm), 12u); /* +3.0 EV = 12/4 */
    assert(plen == 36u);
    assert(glen == 93u);
    assert(prim[0] == 0xFFu && prim[1] == 0xE2u);
    assert(hdrgm_get_be16(prim + 2u) == 34u);
    assert(memcmp(prim + 4u, HDRGM_ISO_URN, HDRGM_ISO_URN_LEN) == 0);

    assert(gm[0] == 0xFFu && gm[1] == 0xE2u);
    assert(hdrgm_get_be16(gm + 2u) == 91u);
    const uint8_t *p = gm + 4u + HDRGM_ISO_URN_LEN;
    assert(hdrgm_get_be16(p + 0u) == 0u);     /* min_ver */
    assert(hdrgm_get_be16(p + 2u) == 0u);     /* writer_ver */
    assert(p[4] == 0x40u);                    /* 1-ch, use_base_colour_space */
    assert(hdrgm_get_be32(p + 13u) == 12u);   /* alt_headroom_num = 12 */
    assert(hdrgm_get_be32(p + 17u) == 4u);    /* alt_headroom_den = 4 */
    assert(hdrgm_get_be32(p + 29u) == 12u);   /* gain_map_max_num = 12 */
    assert(hdrgm_get_be32(p + 33u) == 4u);    /* gain_map_max_den = 4 */
    assert(hdrgm_get_be32(p + 45u) == 1u && hdrgm_get_be32(p + 49u) == 64u);
    printf("[PASS] 3. ISO/TS 21496-1 APP2 binary layout verified (primary=36B, gainmap=93B)\n");
}

static void test_grayscale_jpeg_encoder(void) {
    const uint32_t W = 64u, H = 48u;
    uint8_t gray[64 * 48];
    for (uint32_t y = 0u; y < H; ++y) {
        for (uint32_t x = 0u; x < W; ++x) {
            gray[y * W + x] = (uint8_t)(((x * 3u + y * 4u) > 255u) ? 255u : (x * 3u + y * 4u));
        }
    }
    HdrGmJpegEncCtx *ctx = (HdrGmJpegEncCtx *)calloc(1, sizeof(HdrGmJpegEncCtx));
    uint8_t *out = (uint8_t *)malloc(65536u);
    assert(ctx && out);

    uint32_t len = hdrgm_encode_gainmap_jpeg(ctx, gray, W, H, W, 12u, out, 65536u);
    assert(len > 500u && len < 16384u);
    assert(out[0] == 0xFFu && out[1] == 0xD8u);
    assert(out[len - 2u] == 0xFFu && out[len - 1u] == 0xD9u);

    /* Verify embedded ISO 21496-1 URN and hdrgm XMP exist inside encoded gain map */
    int found_iso = 0, found_xmp = 0, found_sof0 = 0;
    uint32_t pos = 2u;
    while (pos + 4u <= len) {
        assert(out[pos] == 0xFFu);
        uint8_t m = out[pos + 1u];
        if (m == 0xDAu) break;
        uint16_t slen = hdrgm_get_be16(out + pos + 2u);
        if (m == 0xE2u && slen > HDRGM_ISO_URN_LEN &&
            memcmp(out + pos + 4u, HDRGM_ISO_URN, HDRGM_ISO_URN_LEN) == 0) found_iso = 1;
        if (m == 0xE1u && slen > HDRGM_XMP_HDR_LEN &&
            memcmp(out + pos + 4u, HDRGM_XMP_HDR, HDRGM_XMP_HDR_LEN) == 0) found_xmp = 1;
        if (m == 0xC0u) {
            found_sof0 = 1;
            assert(hdrgm_get_be16(out + pos + 5u) == H);
            assert(hdrgm_get_be16(out + pos + 7u) == W);
            assert(out[pos + 9u] == 1u); /* 1-component grayscale */
        }
        pos += 2u + slen;
    }
    assert(found_iso && found_xmp && found_sof0);
    printf("[PASS] 4. Grayscale Baseline JPEG encoder: %ux%u -> %u B (ISO21496+XMP+SOF0 valid)\n",
           W, H, len);
    free(out);
    free(ctx);
}

static void test_panasonic_mpf_rewrite_and_idempotency(void) {
    /* Build a synthetic Panasonic DC-S5 dual-image MPF JPEG:
     *   [SOI] [APP1 EXIF mock] [APP2 MPF (2 imgs: Primary + Preview)] [SOS..EOI] [Preview SOI..EOI] */
    uint8_t src[4096];
    uint32_t pos = 0u;
    src[pos++] = 0xFFu; src[pos++] = 0xD8u; /* SOI */

    /* Mock EXIF APP1 (20 bytes total) */
    src[pos++] = 0xFFu; src[pos++] = 0xE1u;
    hdrgm_put_be16(src + pos, 18u); pos += 2u;
    memcpy(src + pos, "Exif\0\0II*\0\x08\0\0\0\0\0", 16u); pos += 16u;

    /* Native 2-image MPF APP2 (little-endian 'II', matching DC-S5) */
    uint32_t mpf_pos = pos;
    uint32_t mpf_tiff_pos = mpf_pos + 8u;
    uint32_t orig_mpf_len = 2u + 2u + 4u + 50u + 2u * 16u; /* 90 B */
    uint32_t fake_sos_body_len = 64u;
    uint32_t orig_primary_sz = mpf_pos + orig_mpf_len + fake_sos_body_len;
    uint32_t orig_preview_sz = 40u;
    uint32_t orig_preview_rel = orig_primary_sz - mpf_tiff_pos;

    uint32_t w_mpf = hdrgm_build_mpf_app2(src + pos, sizeof(src) - pos, 1,
                                          orig_primary_sz, 0u, 0u,
                                          orig_preview_sz, orig_preview_rel);
    assert(w_mpf == orig_mpf_len);
    /* Patch entry[1] type from GainMap(0) to Panasonic Preview(0x010002) */
    hdrgm_put_le32(src + mpf_tiff_pos + 50u + 16u, 0x00010002u);
    pos += w_mpf;

    /* Primary SOS + dummy entropy + EOI (64 bytes) */
    src[pos++] = 0xFFu; src[pos++] = 0xDAu;
    hdrgm_put_be16(src + pos, 8u); pos += 2u;
    memset(src + pos, 0x11, 58u); pos += 58u;
    src[pos++] = 0xFFu; src[pos++] = 0xD9u;
    assert(pos == orig_primary_sz);

    /* Native 1920x1280 Preview mock SOI..EOI (40 bytes) */
    uint32_t orig_preview_abs = pos;
    assert(orig_preview_abs == mpf_tiff_pos + orig_preview_rel);
    src[pos++] = 0xFFu; src[pos++] = 0xD8u;
    memset(src + pos, 0x22, 36u); pos += 36u;
    src[pos++] = 0xFFu; src[pos++] = 0xD9u;
    uint32_t orig_total = pos;

    /* 1. Scan original header */
    HdrGmJpegInfo info;
    assert(hdrgm_scan_jpeg_header(src, orig_total, &info) == 0);
    assert(info.valid_jpeg && info.has_mpf && !info.already_hdrgm);
    assert(info.mpf_num_imgs == 2u);
    assert(info.mpf_primary_sz == orig_primary_sz);
    assert(info.mpf_preview_sz == orig_preview_sz);
    assert(info.mpf_preview_off == orig_preview_rel);

    /* 2. Rewrite with a mock 128-byte Gain Map JPEG */
    uint8_t gm_mock[128];
    gm_mock[0] = 0xFFu; gm_mock[1] = 0xD8u;
    memset(gm_mock + 2u, 0x33, 124u);
    gm_mock[126] = 0xFFu; gm_mock[127] = 0xD9u;

    uint8_t iso_buf[64], xmp_buf[1024], mpf_buf[256], dst[8192];
    uint32_t iso_len = hdrgm_build_iso_primary_app2(iso_buf, sizeof(iso_buf));
    uint32_t xmp_len = hdrgm_build_primary_xmp_app1(xmp_buf, sizeof(xmp_buf), info.mpf_preview_sz, sizeof(gm_mock));
    uint32_t new_mpf_len = 2u + 2u + 4u + 50u + 3u * 16u; /* 106 B */
    int32_t delta = (int32_t)(new_mpf_len + xmp_len + iso_len) - (int32_t)info.mpf_seg_len;
    uint32_t new_prim_sz = (uint32_t)((int32_t)info.mpf_primary_sz + delta);
    uint32_t new_prev_rel = (uint32_t)((int32_t)info.mpf_preview_off + delta);
    uint32_t new_gm_rel   = (uint32_t)((int32_t)orig_total + delta) - info.mpf_tiff_pos;

    uint32_t got_mpf = hdrgm_build_mpf_app2(mpf_buf, sizeof(mpf_buf), 1,
                                            new_prim_sz, info.mpf_preview_sz, new_prev_rel,
                                            sizeof(gm_mock), new_gm_rel);
    assert(got_mpf == new_mpf_len);

    uint32_t dp = 0u;
    memcpy(dst + dp, src, info.mpf_seg_pos); dp += info.mpf_seg_pos;
    memcpy(dst + dp, mpf_buf, got_mpf);      dp += got_mpf;
    memcpy(dst + dp, xmp_buf, xmp_len);      dp += xmp_len;
    memcpy(dst + dp, iso_buf, iso_len);      dp += iso_len;
    uint32_t tail_off = info.mpf_seg_pos + info.mpf_seg_len;
    memcpy(dst + dp, src + tail_off, orig_total - tail_off); dp += (orig_total - tail_off);
    memcpy(dst + dp, gm_mock, sizeof(gm_mock)); dp += sizeof(gm_mock);

    /* 3. Verify every single MPF pointer lands on exact SOI..EOI! */
    uint32_t prev_abs = info.mpf_tiff_pos + new_prev_rel;
    assert(dst[prev_abs] == 0xFFu && dst[prev_abs + 1u] == 0xD8u);
    assert(dst[prev_abs + orig_preview_sz - 2u] == 0xFFu && dst[prev_abs + orig_preview_sz - 1u] == 0xD9u);

    uint32_t gm_abs = info.mpf_tiff_pos + new_gm_rel;
    assert(dst[gm_abs] == 0xFFu && dst[gm_abs + 1u] == 0xD8u);
    assert(dst[gm_abs + sizeof(gm_mock) - 2u] == 0xFFu && dst[gm_abs + sizeof(gm_mock) - 1u] == 0xD9u);
    assert(gm_abs + sizeof(gm_mock) == dp);

    /* 4. Re-scan output: must detect already_hdrgm == 1 and 3 MPF images */
    HdrGmJpegInfo info2;
    assert(hdrgm_scan_jpeg_header(dst, dp, &info2) == 0);
    assert(info2.valid_jpeg && info2.has_mpf && info2.already_hdrgm);
    assert(info2.mpf_num_imgs == 3u);
    printf("[PASS] 5. Panasonic MPF 2->3 rewrite & idempotency verified "
           "(preview@0x%X SOI..EOI OK, gainmap@0x%X SOI..EOI OK)\n", prev_abs, gm_abs);
}

int main(void) {
    test_fixed_log2_accuracy();
    test_lut_monotonicity_and_headroom();
    test_iso21496_binary_layout();
    test_grayscale_jpeg_encoder();
    test_panasonic_mpf_rewrite_and_idempotency();
    printf("ALL 5 HDRGM HOST TESTS PASSED!\n");
    return 0;
}
