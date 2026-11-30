/* Host Unit Tests for plugins/spktr_inc/spktr_recipe.h
 * Verifies streaming JSON parsing/serialization, external shared recipe aliases,
 * float fixed-point parsing, nested unknown field skipping, UTF-8 BOM, and clamping. */
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "../plugins/spktr_inc/spktr_recipe.h"

typedef struct {
    const uint8_t *data;
    uint32_t       len;
    uint32_t       pos;
    uint32_t       chunk_cap; /* force small chunking to stress streaming boundary! */
} MemRdr;

typedef struct {
    char     buf[16384];
    uint32_t len;
} MemWtr;

static int mem_read(void *ctx, void *dst, uint32_t len, uint32_t *out_read) {
    MemRdr *m = (MemRdr *)ctx;
    uint32_t rem = (m->pos < m->len) ? (m->len - m->pos) : 0u;
    uint32_t n = rem;
    if (n > len) n = len;
    if (m->chunk_cap > 0u && n > m->chunk_cap) n = m->chunk_cap;
    if (n > 0u) memcpy(dst, m->data + m->pos, n);
    m->pos += n;
    *out_read = n;
    return 0;
}

static int mem_write(void *ctx, const void *src, uint32_t len) {
    MemWtr *w = (MemWtr *)ctx;
    if (w->len + len >= sizeof(w->buf)) return -1;
    memcpy(w->buf + w->len, src, len);
    w->len += len;
    w->buf[w->len] = '\0';
    return 0;
}

int main(void) {
    uint8_t io_buf[SPK_RCP_IO_BUF_SZ];

    /* 1. Library write -> streaming 17-byte chunk read round-trip */
    SpkRecipe src[SPK_MAX_RECIPES], dst[SPK_MAX_RECIPES];
    uint32_t cnt = 0u;
    spk_rcp_init_starters(src, &cnt);
    assert(cnt == 3u);
    spk_rcp_copy_str(src[1].author, sizeof(src[1].author), "LI YU");
    src[2].ev_x10 = -7;
    src[2].y_shift = -15;
    src[2].m_shift = 20;
    src[2].grid_mode = 1u;
    src[2].grain_cloud = 0u;

    MemWtr w = { "", 0u };
    assert(spk_json_write_library(mem_write, &w, (char *)io_buf, sizeof(io_buf), src, cnt) == 0);
    assert(w.len > 200u);

    MemRdr r = { (const uint8_t *)w.buf, w.len, 0u, 17u };
    uint32_t got = spk_json_parse_recipes(mem_read, &r, io_buf, sizeof(io_buf), dst, SPK_MAX_RECIPES);
    assert(got == 3u);
    for (uint32_t i = 0u; i < 3u; ++i) {
        assert(strcmp(src[i].name, dst[i].name) == 0);
        assert(strcmp(src[i].author, dst[i].author) == 0);
        assert(src[i].film_idx == dst[i].film_idx);
        assert(src[i].print_idx == dst[i].print_idx);
        assert(src[i].ev_x10 == dst[i].ev_x10);
        assert(src[i].film_gamma == dst[i].film_gamma);
        assert(src[i].y_shift == dst[i].y_shift);
        assert(src[i].m_shift == dst[i].m_shift);
        assert(src[i].grid_mode == dst[i].grid_mode);
        assert(src[i].grain_cloud == dst[i].grain_cloud);
    }

    /* 2. Single shareable recipe write -> parse round-trip */
    MemWtr ws = { "", 0u };
    assert(spk_json_write_single(mem_write, &ws, (char *)io_buf, sizeof(io_buf), &src[1]) == 0);
    MemRdr rs = { (const uint8_t *)ws.buf, ws.len, 0u, 11u };
    got = spk_json_parse_recipes(mem_read, &rs, io_buf, sizeof(io_buf), dst, SPK_MAX_RECIPES);
    assert(got == 1u);
    assert(strcmp(dst[0].name, "Gold 200 Warm") == 0);
    assert(strcmp(dst[0].author, "LI YU") == 0);
    assert(dst[0].film_idx == 6u && dst[0].print_idx == 4u && dst[0].ev_x10 == 2);

    /* 3. External/community hand-written JSON with UTF-8 BOM, floats, short names, nested unknown objects, clamping */
    const char *ext_json =
        "\xEF\xBB\xBF{\n"
        "  \"name\": \"Sunny \\\"Day\\\"\",\n"
        "  \"meta\": { \"camera\": \"DC-S5\", \"tags\": [\"street\", {\"nested\": true}] },\n"
        "  \"film\": \"Fuji 400H\",\n"
        "  \"print\": \"Fuji Crystal\",\n"
        "  \"process\": \"print\",\n"
        "  \"input_cs\": \"V-Log\",\n"
        "  \"ev\": -0.46,\n"
        "  \"gamma\": 1.15,\n"
        "  \"yellow_cc\": 55,\n"
        "  \"magenta_cc\": -12,\n"
        "  \"halation\": 35,\n"
        "  \"grain\": 40,\n"
        "  \"grain_type\": \"fine\",\n"
        "  \"lut_grid\": 33,\n"
        "  \"gc_mode\": \"aces\"\n"
        "}\n";
    MemRdr re = { (const uint8_t *)ext_json, (uint32_t)strlen(ext_json), 0u, 7u };
    got = spk_json_parse_recipes(mem_read, &re, io_buf, sizeof(io_buf), dst, SPK_MAX_RECIPES);
    assert(got == 1u);
    assert(strcmp(dst[0].name, "Sunny \"Day\"") == 0);
    assert(dst[0].film_idx == 13u);     /* fujifilm_pro_400h */
    assert(dst[0].print_idx == 5u);     /* fujifilm_crystal_archive_typeii */
    assert(dst[0].input_cs == 1u);      /* V-Log */
    assert(dst[0].ev_x10 == -5);        /* -0.46 rounded to -0.5 */
    assert(dst[0].film_gamma == 115u);
    assert(dst[0].y_shift == 40);       /* clamped 55 -> 40 */
    assert(dst[0].m_shift == -12);
    assert(dst[0].hal_pct == 35u);
    assert(dst[0].grain_pct == 40u);
    assert(dst[0].grain_cloud == 0u);
    assert(dst[0].grid_mode == 1u);
    assert(dst[0].gc_mode == 1u);

    /* 4. Bare JSON array of external recipes */
    const char *arr_json = "[{\"name\":\"Slide Vivid\",\"film\":\"Velvia 100\",\"process\":\"scan\"},"
                           "{\"name\":\"Night Cine\",\"film\":\"kodak_vision3_500t\",\"print\":\"kodak_2383\"}]";
    MemRdr ra = { (const uint8_t *)arr_json, (uint32_t)strlen(arr_json), 0u, 9u };
    got = spk_json_parse_recipes(mem_read, &ra, io_buf, sizeof(io_buf), dst, SPK_MAX_RECIPES);
    assert(got == 2u);
    assert(strcmp(dst[0].name, "Slide Vivid") == 0 && dst[0].film_idx == 16u && dst[0].scan_film == 1u);
    assert(strcmp(dst[1].name, "Night Cine") == 0 && dst[1].film_idx == 12u && dst[1].print_idx == 6u);

    printf("[PASS] Host JSON Recipe Codec Tests (4/4): lib_bytes=%u, single_bytes=%u\n", w.len, ws.len);
    return 0;
}
