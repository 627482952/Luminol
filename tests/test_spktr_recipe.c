/* Host Unit Tests for plugins/spktr_inc/spktr_recipe.h
 * Verifies v2 defaults, streaming JSON parsing/serialization of all fields,
 * external shared recipe aliases, float fixed-point parsing, nested unknown
 * field skipping, UTF-8 BOM, and sanitizer clamping. */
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

static void assert_recipe_eq(const SpkRecipe *a, const SpkRecipe *b) {
    assert(strcmp(a->name, b->name) == 0);
    assert(strcmp(a->author, b->author) == 0);
    assert(a->film_idx == b->film_idx);
    assert(a->print_idx == b->print_idx);
    assert(a->scan_film == b->scan_film);
    assert(a->input_cs == b->input_cs);
    assert(a->gc_mode == b->gc_mode);
    assert(a->grid_mode == b->grid_mode);
    assert(a->film_fmt == b->film_fmt);
    assert(a->ev_x10 == b->ev_x10);
    assert(a->film_gamma == b->film_gamma);
    assert(a->dir_pct == b->dir_pct);
    assert(a->y_shift == b->y_shift);
    assert(a->m_shift == b->m_shift);
    assert(a->print_exp_x10 == b->print_exp_x10);
    assert(a->print_gamma == b->print_gamma);
    assert(a->print_gamma_fast == b->print_gamma_fast);
    assert(a->print_gamma_slow == b->print_gamma_slow);
    assert(a->preflash_pct == b->preflash_pct);
    assert(a->dev_exhaust == b->dev_exhaust);
    assert(a->glare_x100 == b->glare_x100);
    assert(a->scatter_pct == b->scatter_pct);
    assert(a->hal_pct == b->hal_pct);
    assert(a->boost_ev_x10 == b->boost_ev_x10);
    assert(a->grain_pct == b->grain_pct);
    assert(a->grain_cloud == b->grain_cloud);
    assert(a->usm_pct == b->usm_pct);
    assert(a->diff_family == b->diff_family);
    assert(a->diff_strength == b->diff_strength);
    assert(a->diff_scale == b->diff_scale);
    assert(a->diff_warmth == b->diff_warmth);
}

int main(void) {
    uint8_t io_buf[SPK_RCP_IO_BUF_SZ];

    /* 1. Verify v2 best-practice defaults and slug finders */
    SpkRecipe def;
    spk_rcp_set_defaults(&def);
    assert(strcmp(def.name, "Custom") == 0);
    assert(def.film_idx == 0u);
    assert(def.print_idx == 0u);
    assert(def.scan_film == 0u);
    assert(def.input_cs == 0u);         /* auto */
    assert(def.gc_mode == 0u);          /* cam16ucs */
    assert(def.grid_mode == 1u);        /* 33^3 */
    assert(def.film_fmt == 2u);         /* 35mm */
    assert(def.ev_x10 == 0);
    assert(def.film_gamma == 100u);
    assert(def.dir_pct == 100u);
    assert(def.y_shift == 0);
    assert(def.m_shift == 0);
    assert(def.print_exp_x10 == 0);
    assert(def.print_gamma == 100u);
    assert(def.print_gamma_fast == 100u);
    assert(def.print_gamma_slow == 100u);
    assert(def.preflash_pct == 0u);
    assert(def.dev_exhaust == 0u);
    assert(def.glare_x100 == 3u);       /* 0.03% */
    assert(def.scatter_pct == 100u);    /* 1.0x */
    assert(def.hal_pct == 100u);        /* 1.0x */
    assert(def.boost_ev_x10 == 0u);     /* 0.0 EV */
    assert(def.grain_pct == 100u);      /* 1.0x */
    assert(def.grain_cloud == 1u);      /* 3x3 dye cloud */
    assert(def.usm_pct == 70u);         /* 0.70 */
    assert(def.diff_family == 0u);
    assert(def.diff_strength == 2u);    /* 1/2 */
    assert(def.diff_scale == 100u);
    assert(def.diff_warmth == 0);

    assert(strcmp(SPK_GC_SLUGS[0], "cam16ucs") == 0);
    assert(strcmp(SPK_GC_SLUGS[1], "oklch") == 0);
    assert(strcmp(SPK_GC_SLUGS[2], "aces_rgc") == 0);
    assert(strcmp(SPK_GC_SLUGS[3], "off") == 0);
    assert(spk_rcp_find_gc("cam16ucs") == 0);
    assert(spk_rcp_find_gc("CAM16-UCS") == 0);
    assert(spk_rcp_find_gc("oklch") == 1);
    assert(spk_rcp_find_gc("aces_rgc") == 2);
    assert(spk_rcp_find_gc("aces") == 2);
    assert(spk_rcp_find_gc("off") == 3);
    assert(spk_rcp_find_gc("none") == 3);
    assert(spk_rcp_find_gc("bogus") == -1);

    assert(strcmp(SPK_FMT_SLUGS[0], "16mm") == 0);
    assert(strcmp(SPK_FMT_SLUGS[1], "24mm") == 0);
    assert(strcmp(SPK_FMT_SLUGS[2], "35mm") == 0);
    assert(strcmp(SPK_FMT_SLUGS[3], "60mm") == 0);
    assert(spk_rcp_find_fmt("16mm") == 0);
    assert(spk_rcp_find_fmt("24mm") == 1);
    assert(spk_rcp_find_fmt("half") == 1);
    assert(spk_rcp_find_fmt("35mm") == 2);
    assert(spk_rcp_find_fmt("60mm") == 3);
    assert(spk_rcp_find_fmt("mf") == 3);
    assert(spk_rcp_find_fmt("bogus") == -1);

    /* 2. Library write -> streaming 17-byte chunk read round-trip (ALL v2 fields!) */
    SpkRecipe src[SPK_MAX_RECIPES], dst[SPK_MAX_RECIPES];
    uint32_t cnt = 0u;
    spk_rcp_init_starters(src, &cnt);
    assert(cnt == 3u);
    /* Verify starter 0 inherits v2 defaults */
    assert(src[0].gc_mode == 0u && src[0].grid_mode == 1u && src[0].film_fmt == 2u);
    assert(src[0].glare_x100 == 3u && src[0].scatter_pct == 100u && src[0].grain_pct == 100u && src[0].usm_pct == 70u);

    /* Populate every new & existing field with distinct non-default values */
    spk_rcp_copy_str(src[1].author, sizeof(src[1].author), "LI YU");
    src[1].gc_mode = 1u;                /* oklch */
    src[1].film_fmt = 3u;               /* 60mm */
    src[1].print_exp_x10 = 6;
    src[1].print_gamma = 112u;
    src[1].print_gamma_fast = 95u;
    src[1].print_gamma_slow = 108u;
    src[1].glare_x100 = 15u;
    src[1].scatter_pct = 135u;
    src[1].boost_ev_x10 = 24u;
    src[1].grain_pct = 145u;
    src[1].usm_pct = 55u;
    src[1].diff_family = 2u;            /* black_pro_mist */
    src[1].diff_strength = 1u;          /* 1/4 */
    src[1].diff_scale = 120u;
    src[1].diff_warmth = -25;

    src[2].gc_mode = 2u;                /* aces_rgc */
    src[2].grid_mode = 0u;              /* 17^3 */
    src[2].film_fmt = 0u;               /* 16mm */
    src[2].ev_x10 = -7;
    src[2].dir_pct = 125u;
    src[2].y_shift = -15;
    src[2].m_shift = 20;
    src[2].print_exp_x10 = -11;
    src[2].print_gamma = 88u;
    src[2].print_gamma_fast = 130u;
    src[2].print_gamma_slow = 78u;
    src[2].preflash_pct = 18u;
    src[2].dev_exhaust = 32u;
    src[2].glare_x100 = 180u;
    src[2].scatter_pct = 65u;
    src[2].hal_pct = 210u;
    src[2].boost_ev_x10 = 45u;
    src[2].grain_pct = 190u;
    src[2].grain_cloud = 0u;
    src[2].usm_pct = 90u;
    src[2].diff_family = 4u;            /* cinebloom */
    src[2].diff_strength = 3u;          /* 1 */
    src[2].diff_scale = 80u;
    src[2].diff_warmth = 40;

    MemWtr w = { "", 0u };
    assert(spk_json_write_library(mem_write, &w, (char *)io_buf, sizeof(io_buf), src, cnt) == 0);
    assert(w.len > 400u);
    assert(strstr(w.buf, "\"spktr-recipes-v2\"") != NULL);
    assert(strstr(w.buf, "\"cam16ucs\"") != NULL);
    assert(strstr(w.buf, "\"film_format\"") != NULL);

    MemRdr r = { (const uint8_t *)w.buf, w.len, 0u, 17u };
    uint32_t got = spk_json_parse_recipes(mem_read, &r, io_buf, sizeof(io_buf), dst, SPK_MAX_RECIPES);
    assert(got == 3u);
    for (uint32_t i = 0u; i < 3u; ++i) {
        assert_recipe_eq(&src[i], &dst[i]);
    }

    /* 3. Single shareable recipe write -> parse round-trip */
    MemWtr ws = { "", 0u };
    assert(spk_json_write_single(mem_write, &ws, (char *)io_buf, sizeof(io_buf), &src[1]) == 0);
    assert(strstr(ws.buf, "\"spktr-recipe-v2\"") != NULL);
    MemRdr rs = { (const uint8_t *)ws.buf, ws.len, 0u, 11u };
    got = spk_json_parse_recipes(mem_read, &rs, io_buf, sizeof(io_buf), dst, SPK_MAX_RECIPES);
    assert(got == 1u);
    assert_recipe_eq(&src[1], &dst[0]);

    /* 4. External/community hand-written JSON with UTF-8 BOM, floats, aliases, nested unknown objects, clamping */
    const char *ext_json =
        "\xEF\xBB\xBF{\n"
        "  \"name\": \"Sunny \\\"Day\\\"\",\n"
        "  \"meta\": { \"camera\": \"DC-S5\", \"tags\": [\"street\", {\"nested\": true}] },\n"
        "  \"film\": \"Fuji 400H\",\n"
        "  \"print\": \"Fuji Crystal\",\n"
        "  \"process\": \"print\",\n"
        "  \"input_cs\": \"V-Log\",\n"
        "  \"gc_mode\": \"aces\",\n"
        "  \"lut_grid\": 33,\n"
        "  \"format\": \"half\",\n"
        "  \"ev\": -0.46,\n"
        "  \"gamma\": 1.15,\n"
        "  \"yellow_cc\": 55,\n"
        "  \"magenta_cc\": -12,\n"
        "  \"print_ev\": -0.75,\n"
        "  \"print_gamma\": 1.12,\n"
        "  \"print_gamma_fast\": 0.92,\n"
        "  \"print_gamma_slow\": 1.08,\n"
        "  \"glare\": 0.45,\n"
        "  \"scatter\": 1.35,\n"
        "  \"halation\": 225,\n"
        "  \"highlight_boost\": 2.4,\n"
        "  \"grain\": 175,\n"
        "  \"grain_type\": \"fine\",\n"
        "  \"usm\": 0.85\n"
        "}\n";
    MemRdr re = { (const uint8_t *)ext_json, (uint32_t)strlen(ext_json), 0u, 7u };
    got = spk_json_parse_recipes(mem_read, &re, io_buf, sizeof(io_buf), dst, SPK_MAX_RECIPES);
    assert(got == 1u);
    assert(strcmp(dst[0].name, "Sunny \"Day\"") == 0);
    assert(dst[0].film_idx == 13u);         /* fujifilm_pro_400h */
    assert(dst[0].print_idx == 5u);         /* fujifilm_crystal_archive_typeii */
    assert(dst[0].input_cs == 1u);          /* V-Log */
    assert(dst[0].gc_mode == 2u);           /* aces_rgc */
    assert(dst[0].grid_mode == 1u);         /* 33^3 */
    assert(dst[0].film_fmt == 1u);          /* 24mm / half */
    assert(dst[0].ev_x10 == -5);            /* -0.46 rounded to -0.5 */
    assert(dst[0].film_gamma == 115u);
    assert(dst[0].y_shift == 40);           /* clamped 55 -> 40 */
    assert(dst[0].m_shift == -12);
    assert(dst[0].print_exp_x10 == -8);     /* -0.75 rounded to -0.8 */
    assert(dst[0].print_gamma == 112u);
    assert(dst[0].print_gamma_fast == 92u);
    assert(dst[0].print_gamma_slow == 108u);
    assert(dst[0].glare_x100 == 45u);       /* 0.45% */
    assert(dst[0].scatter_pct == 135u);     /* 1.35x */
    assert(dst[0].hal_pct == 225u);
    assert(dst[0].boost_ev_x10 == 24u);     /* 2.4 EV */
    assert(dst[0].grain_pct == 175u);       /* 1.75x (above 100!) */
    assert(dst[0].grain_cloud == 0u);
    assert(dst[0].usm_pct == 85u);          /* 0.85 */

    /* 5. Bare JSON array + defaults inherited for omitted fields + numeric format/clamping */
    const char *arr_json =
        "[{\"name\":\"Slide Vivid\",\"film\":\"Velvia 100\",\"process\":\"scan\"},"
        "{\"name\":\"Clamp Test\",\"film_fmt\":60,\"gc_mode\":\"off\","
        "\"print_exp_x10\":-30,\"print_gamma_fast\":50,\"print_gamma_slow\":190,"
        "\"glare_x100\":250,\"scatter_pct\":240,\"boost_ev_x10\":90,\"grain_pct\":250}]";
    MemRdr ra = { (const uint8_t *)arr_json, (uint32_t)strlen(arr_json), 0u, 9u };
    got = spk_json_parse_recipes(mem_read, &ra, io_buf, sizeof(io_buf), dst, SPK_MAX_RECIPES);
    assert(got == 2u);
    assert(strcmp(dst[0].name, "Slide Vivid") == 0 && dst[0].film_idx == 16u && dst[0].scan_film == 1u);
    /* Omitted fields must inherit v2 best-practice defaults */
    assert(dst[0].gc_mode == 0u && dst[0].grid_mode == 1u && dst[0].film_fmt == 2u);
    assert(dst[0].glare_x100 == 3u && dst[0].scatter_pct == 100u && dst[0].grain_pct == 100u && dst[0].usm_pct == 70u);

    assert(strcmp(dst[1].name, "Clamp Test") == 0);
    assert(dst[1].film_fmt == 3u);          /* 60 -> 60mm */
    assert(dst[1].gc_mode == 3u);           /* off */
    assert(dst[1].print_exp_x10 == -20);    /* clamped -30 -> -20 */
    assert(dst[1].print_gamma_fast == 70u); /* clamped 50 -> 70 */
    assert(dst[1].print_gamma_slow == 150u);/* clamped 190 -> 150 */
    assert(dst[1].glare_x100 == 200u);      /* clamped 250 -> 200 */
    assert(dst[1].scatter_pct == 200u);     /* clamped 240 -> 200 */
    assert(dst[1].boost_ev_x10 == 60u);     /* clamped 90 -> 60 */
    assert(dst[1].grain_pct == 200u);       /* clamped 250 -> 200 */

    /* 6. Sanitizer bounds check */
    SpkRecipe dirty;
    spk_rcp_set_defaults(&dirty);
    dirty.name[0] = '\0';
    dirty.gc_mode = 99u;
    dirty.film_fmt = 99u;
    dirty.print_exp_x10 = 40;
    dirty.print_gamma = 20u;
    dirty.print_gamma_fast = 200u;
    dirty.print_gamma_slow = 10u;
    dirty.glare_x100 = 250u;
    dirty.scatter_pct = 250u;
    dirty.boost_ev_x10 = 99u;
    dirty.grain_pct = 250u;
    spk_rcp_sanitize(&dirty);
    assert(strcmp(dirty.name, "Recipe") == 0);
    assert(dirty.gc_mode == 3u);
    assert(dirty.film_fmt == 3u);
    assert(dirty.print_exp_x10 == 20);
    assert(dirty.print_gamma == 70u);
    assert(dirty.print_gamma_fast == 150u);
    assert(dirty.print_gamma_slow == 70u);
    assert(dirty.glare_x100 == 200u);
    assert(dirty.scatter_pct == 200u);
    assert(dirty.boost_ev_x10 == 60u);
    assert(dirty.grain_pct == 200u);

    printf("[PASS] Host JSON Recipe Codec v2 Tests (6/6): sizeof(SpkRecipe)=%u, lib_bytes=%u, single_bytes=%u\n",
           (unsigned)sizeof(SpkRecipe), w.len, ws.len);
    return 0;
}
