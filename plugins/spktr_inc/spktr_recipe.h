#ifndef SPKTR_RECIPE_H
#define SPKTR_RECIPE_H

#include <stdint.h>

/* ============================================================================
 * SpektraFilm Portable JSON Recipe Format & Streaming Zero-Heap Codec
 *
 * Strict Panasonic FAT32 8.3 filenames on SD card (contents are 100% standard JSON):
 *   - Library : A:\SPK\RECIPES.JSN  (or B:\SPK\RECIPES.JSN)
 *   - Import  : A:\SPK\IMPORT.JSN   (single recipe {...} OR library {"recipes":[...]} OR [...])
 *   - Export  : A:\SPK\R01.JSN .. A:\SPK\R24.JSN (single shareable recipe JSON)
 *
 * Design guarantees (DC-S5 DevKit Gate 3 compliant):
 *   - Zero libc, zero malloc, zero recursion (iterative skip_value), max stack < 400 B
 *   - Streaming chunk I/O (512 B caller-provided buffer -> handles arbitrarily large JSON!)
 *   - Semantic film/print slugs (e.g. "kodak_portra_400") + tolerant alias & float parsing
 * ============================================================================ */

#define SPK_MAX_RECIPES     24u
#define SPK_RCP_NAME_MAX    20u  /* up to 19 ASCII chars + NUL */
#define SPK_RCP_AUTH_MAX    16u  /* up to 15 ASCII chars + NUL */
#define SPK_RCP_IO_BUF_SZ   512u

typedef struct {
    char    name[SPK_RCP_NAME_MAX];     /* Display / EXIF recipe name */
    char    author[SPK_RCP_AUTH_MAX];   /* Optional author tag */
    uint8_t film_idx;                   /* 0..19 */
    uint8_t print_idx;                  /* 0..7 */
    uint8_t scan_film;                  /* 0=Print, 1=Slide/Scan */
    uint8_t input_cs;                   /* 0=Auto, 1=V-Log, 2=sRGB/709, 3=HLG */
    uint8_t gc_mode;                    /* 0=Oklch, 1=ACES-RGC, 2=Off */
    uint8_t grid_mode;                  /* 0=17^3, 1=33^3 */
    uint8_t grain_cloud;                /* 0=Fine 1x, 1=Cloud 3x3 */
    uint8_t hal_pct;                    /* 0..100 */
    uint8_t grain_pct;                  /* 0..100 */
    uint8_t usm_pct;                    /* 0..100 */
    uint8_t preflash_pct;               /* 0..100 */
    uint8_t dev_exhaust;                /* 0..100 */
    uint8_t dir_pct;                    /* 0..150 */
    int8_t  ev_x10;                     /* -20..+20 */
    int8_t  y_shift;                    /* -40..+40 */
    int8_t  m_shift;                    /* -40..+40 */
    uint8_t film_gamma;                 /* 70..150 */
    uint8_t reserved[3];
} SpkRecipe;

/* Streaming I/O callbacks (0 = ok, non-zero = error) */
typedef int (*spk_json_read_fn)(void *io_ctx, void *dst, uint32_t len, uint32_t *out_read);
typedef int (*spk_json_write_fn)(void *io_ctx, const void *src, uint32_t len);

/* Canonical spektrafilm v0.3.4 slugs (matching tools/pack_spektra.py) */
static const char *const SPK_FILM_SLUGS[20] = {
    "kodak_portra_400",
    "kodak_portra_160",
    "kodak_portra_800",
    "kodak_portra_800_push1",
    "kodak_portra_800_push2",
    "kodak_ektar_100",
    "kodak_gold_200",
    "kodak_ultramax_400",
    "kodak_vision3_50d",
    "kodak_vision3_250d",
    "kodak_verita_200d",
    "kodak_vision3_200t",
    "kodak_vision3_500t",
    "fujifilm_pro_400h",
    "fujifilm_c200",
    "fujifilm_xtra_400",
    "fujifilm_velvia_100",
    "fujifilm_provia_100f",
    "kodak_ektachrome_100",
    "kodak_kodachrome_64",
};

static const char *const SPK_FILM_SHORT[20] = {
    "Portra 400", "Portra 160", "Portra 800", "Portra800+1", "Portra800+2",
    "Ektar 100", "Gold 200", "UltraMax400", "V3 50D", "V3 250D",
    "Verita 200D", "V3 200T", "V3 500T", "Fuji 400H", "Fuji C200",
    "Fuji XTRA", "Velvia 100", "Provia 100F", "Ektachr 100", "Kodachr 64",
};

static const char *const SPK_PRINT_SLUGS[8] = {
    "kodak_portra_endura",
    "kodak_supra_endura",
    "kodak_ultra_endura",
    "kodak_endura_premier",
    "kodak_ektacolor_edge",
    "fujifilm_crystal_archive_typeii",
    "kodak_2383",
    "kodak_2393",
};

static const char *const SPK_PRINT_SHORT[8] = {
    "Portra Endura", "Supra Endura", "Ultra Endura", "Endura Premier",
    "Ektacolor Edge", "Fuji Crystal", "Kodak 2383", "Kodak 2393",
};

static const char *const SPK_CS_SLUGS[4] = { "auto", "vlog", "srgb709", "hlg" };
static const char *const SPK_GC_SLUGS[3] = { "oklch", "aces_rgc", "off" };

/* ============================================================================
 * Small ASCII / Clamp / Recipe Helpers
 * ============================================================================ */

static inline int32_t spk_rcp_clamp(int32_t v, int32_t lo, int32_t hi) {
    if (v < lo) return lo;
    if (v > hi) return hi;
    return v;
}

static inline char spk_rcp_lower(char c) {
    return (c >= 'A' && c <= 'Z') ? (char)(c + ('a' - 'A')) : c;
}

static inline int spk_rcp_strieq(const char *a, const char *b) {
    if (!a || !b) return 0;
    while (*a && *b) {
        if (spk_rcp_lower(*a) != spk_rcp_lower(*b)) return 0;
        a++; b++;
    }
    return (*a == '\0' && *b == '\0');
}

/* Normalized match ignoring spaces, underscores, and hyphens (for forgiving user JSON!) */
static inline int spk_rcp_norm_eq(const char *a, const char *b) {
    if (!a || !b) return 0;
    while (1) {
        while (*a == ' ' || *a == '_' || *a == '-') a++;
        while (*b == ' ' || *b == '_' || *b == '-') b++;
        if (*a == '\0' && *b == '\0') return 1;
        if (spk_rcp_lower(*a) != spk_rcp_lower(*b)) return 0;
        a++; b++;
    }
}

static inline void spk_rcp_copy_str(char *dst, uint32_t cap, const char *src) {
    if (!dst || cap == 0u) return;
    uint32_t i = 0u;
    if (src) {
        while (src[i] && i + 1u < cap) {
            char c = src[i];
            /* Restrict to safe printable ASCII */
            dst[i] = (c >= 0x20 && c <= 0x7E) ? c : ' ';
            i++;
        }
    }
    dst[i] = '\0';
}

static inline void spk_rcp_trim_trailing(char *s) {
    if (!s) return;
    uint32_t n = 0u;
    while (s[n]) n++;
    while (n > 0u && s[n - 1u] == ' ') s[--n] = '\0';
}

static inline void spk_rcp_set_defaults(SpkRecipe *r) {
    uint8_t *p = (uint8_t *)r;
    for (uint32_t i = 0u; i < (uint32_t)sizeof(*r); ++i) p[i] = 0u;
    spk_rcp_copy_str(r->name, sizeof(r->name), "Custom");
    r->film_idx     = 0u;
    r->print_idx    = 0u;
    r->scan_film    = 0u;
    r->input_cs     = 0u;
    r->gc_mode      = 0u;
    r->grid_mode    = 0u;
    r->grain_cloud  = 1u;
    r->hal_pct      = 20u;
    r->grain_pct    = 25u;
    r->usm_pct      = 20u;
    r->preflash_pct = 0u;
    r->dev_exhaust  = 0u;
    r->dir_pct      = 100u;
    r->ev_x10       = 0;
    r->y_shift      = 0;
    r->m_shift      = 0;
    r->film_gamma   = 100u;
}

static inline void spk_rcp_sanitize(SpkRecipe *r) {
    spk_rcp_trim_trailing(r->name);
    if (!r->name[0]) spk_rcp_copy_str(r->name, sizeof(r->name), "Recipe");
    spk_rcp_trim_trailing(r->author);
    r->film_idx     = (uint8_t)spk_rcp_clamp(r->film_idx, 0, 19);
    r->print_idx    = (uint8_t)spk_rcp_clamp(r->print_idx, 0, 7);
    r->scan_film    = r->scan_film ? 1u : 0u;
    r->input_cs     = (uint8_t)spk_rcp_clamp(r->input_cs, 0, 3);
    r->gc_mode      = (uint8_t)spk_rcp_clamp(r->gc_mode, 0, 2);
    r->grid_mode    = r->grid_mode ? 1u : 0u;
    r->grain_cloud  = r->grain_cloud ? 1u : 0u;
    r->hal_pct      = (uint8_t)spk_rcp_clamp(r->hal_pct, 0, 100);
    r->grain_pct    = (uint8_t)spk_rcp_clamp(r->grain_pct, 0, 100);
    r->usm_pct      = (uint8_t)spk_rcp_clamp(r->usm_pct, 0, 100);
    r->preflash_pct = (uint8_t)spk_rcp_clamp(r->preflash_pct, 0, 100);
    r->dev_exhaust  = (uint8_t)spk_rcp_clamp(r->dev_exhaust, 0, 100);
    r->dir_pct      = (uint8_t)spk_rcp_clamp(r->dir_pct, 0, 150);
    r->ev_x10       = (int8_t)spk_rcp_clamp(r->ev_x10, -20, 20);
    r->y_shift      = (int8_t)spk_rcp_clamp(r->y_shift, -40, 40);
    r->m_shift      = (int8_t)spk_rcp_clamp(r->m_shift, -40, 40);
    r->film_gamma   = (uint8_t)spk_rcp_clamp(r->film_gamma, 70, 150);
}

static inline int spk_rcp_find_film(const char *s) {
    if (!s || !s[0]) return -1;
    for (int i = 0; i < 20; ++i) {
        if (spk_rcp_norm_eq(s, SPK_FILM_SLUGS[i]) || spk_rcp_norm_eq(s, SPK_FILM_SHORT[i]))
            return i;
    }
    return -1;
}

static inline int spk_rcp_find_print(const char *s) {
    if (!s || !s[0]) return -1;
    for (int i = 0; i < 8; ++i) {
        if (spk_rcp_norm_eq(s, SPK_PRINT_SLUGS[i]) || spk_rcp_norm_eq(s, SPK_PRINT_SHORT[i]))
            return i;
    }
    return -1;
}

static inline int spk_rcp_find_cs(const char *s) {
    if (!s || !s[0]) return -1;
    if (spk_rcp_norm_eq(s, "auto")) return 0;
    if (spk_rcp_norm_eq(s, "vlog") || spk_rcp_norm_eq(s, "vgamut")) return 1;
    if (spk_rcp_norm_eq(s, "srgb709") || spk_rcp_norm_eq(s, "srgb") ||
        spk_rcp_norm_eq(s, "rec709") || spk_rcp_norm_eq(s, "709") ||
        spk_rcp_norm_eq(s, "srgb/709")) return 2;
    if (spk_rcp_norm_eq(s, "hlg") || spk_rcp_norm_eq(s, "rec2020") || spk_rcp_norm_eq(s, "bt2020")) return 3;
    return -1;
}

static inline int spk_rcp_find_gc(const char *s) {
    if (!s || !s[0]) return -1;
    if (spk_rcp_norm_eq(s, "oklch")) return 0;
    if (spk_rcp_norm_eq(s, "acesrgc") || spk_rcp_norm_eq(s, "aces")) return 1;
    if (spk_rcp_norm_eq(s, "off") || spk_rcp_norm_eq(s, "none")) return 2;
    return -1;
}

static inline void spk_rcp_init_starters(SpkRecipe *out, uint32_t *out_cnt) {
    if (!out || !out_cnt) return;
    /* Starter 1: Kodak Portra 400 Natural */
    spk_rcp_set_defaults(&out[0]);
    spk_rcp_copy_str(out[0].name, sizeof(out[0].name), "Portra 400 Std");
    out[0].film_idx = 0u; out[0].print_idx = 0u;

    /* Starter 2: Kodak Gold 200 Warm Daylight */
    spk_rcp_set_defaults(&out[1]);
    spk_rcp_copy_str(out[1].name, sizeof(out[1].name), "Gold 200 Warm");
    out[1].film_idx = 6u; out[1].print_idx = 4u;
    out[1].ev_x10 = 2; out[1].y_shift = 5; out[1].m_shift = -5;
    out[1].hal_pct = 20u; out[1].grain_pct = 30u;

    /* Starter 3: Vision3 500T -> Kodak 2383 Cine */
    spk_rcp_set_defaults(&out[2]);
    spk_rcp_copy_str(out[2].name, sizeof(out[2].name), "Cine 500T 2383");
    out[2].film_idx = 12u; out[2].print_idx = 6u;
    out[2].film_gamma = 105u; out[2].hal_pct = 30u; out[2].grain_pct = 30u;

    *out_cnt = 3u;
}

/* ============================================================================
 * Streaming Zero-Heap JSON Reader (uses caller-supplied 512 B buffer)
 * ============================================================================ */

typedef struct {
    spk_json_read_fn read_fn;
    void            *io_ctx;
    uint8_t         *buf;
    uint32_t         cap;
    uint32_t         pos;
    uint32_t         len;
    int              eof;
    int              has_peek;
    int              peek_ch;
} SpkJsonRdr;

static inline void spk_jr_init(SpkJsonRdr *r, spk_json_read_fn fn, void *ctx,
                               uint8_t *buf, uint32_t cap) {
    r->read_fn  = fn;
    r->io_ctx   = ctx;
    r->buf      = buf;
    r->cap      = cap;
    r->pos      = 0u;
    r->len      = 0u;
    r->eof      = 0;
    r->has_peek = 0;
    r->peek_ch  = -1;
}

static inline int spk_jr_getc(SpkJsonRdr *r) {
    if (r->has_peek) {
        r->has_peek = 0;
        return r->peek_ch;
    }
    if (r->pos >= r->len) {
        if (r->eof) return -1;
        uint32_t got = 0u;
        if (!r->read_fn || r->read_fn(r->io_ctx, r->buf, r->cap, &got) != 0 || got == 0u) {
            r->eof = 1;
            return -1;
        }
        r->pos = 0u;
        r->len = got;
    }
    return (int)r->buf[r->pos++];
}

static inline int spk_jr_peek(SpkJsonRdr *r) {
    if (!r->has_peek) {
        r->peek_ch  = spk_jr_getc(r);
        r->has_peek = 1;
    }
    return r->peek_ch;
}

static inline int spk_jr_skip_ws(SpkJsonRdr *r) {
    while (1) {
        int c = spk_jr_peek(r);
        if (c == ' ' || c == '\t' || c == '\r' || c == '\n') {
            (void)spk_jr_getc(r);
        } else {
            return c;
        }
    }
}

/* Parse a JSON string starting at opening '"' (consumes closing '"') */
static int spk_jr_read_string(SpkJsonRdr *r, char *out, uint32_t cap) {
    if (spk_jr_skip_ws(r) != '"') return 0;
    (void)spk_jr_getc(r);
    uint32_t n = 0u;
    while (1) {
        int c = spk_jr_getc(r);
        if (c < 0) return 0;
        if (c == '"') break;
        if (c == '\\') {
            int e = spk_jr_getc(r);
            if (e < 0) return 0;
            if (e == 'n') c = ' ';
            else if (e == 't') c = ' ';
            else if (e == 'r') continue;
            else if (e == 'u') {
                /* Skip 4 hex digits of \uXXXX -> substitute space */
                for (int k = 0; k < 4; ++k) { if (spk_jr_getc(r) < 0) return 0; }
                c = ' ';
            } else {
                c = e;
            }
        }
        if (out && n + 1u < cap)
            out[n++] = (c >= 0x20 && c <= 0x7E) ? (char)c : ' ';
    }
    if (out && cap > 0u) out[n] = '\0';
    return 1;
}

/* Parse a JSON scalar token (number / true / false / null) into ASCII buffer */
static int spk_jr_read_bare(SpkJsonRdr *r, char *out, uint32_t cap) {
    uint32_t n = 0u;
    int c = spk_jr_skip_ws(r);
    if (c < 0) return 0;
    while (1) {
        c = spk_jr_peek(r);
        if (c < 0 || c == ',' || c == '}' || c == ']' || c == ':' ||
            c == ' ' || c == '\t' || c == '\r' || c == '\n')
            break;
        (void)spk_jr_getc(r);
        if (out && n + 1u < cap) out[n++] = (char)c;
    }
    if (out && cap > 0u) out[n] = '\0';
    return (n > 0u) ? 1 : 0;
}

/* Parse decimal string as fixed-point integer scaled by 10^dec_places (e.g. "0.3" @ 1 -> 3, "1.05" @ 2 -> 105) */
static int spk_rcp_parse_fixed(const char *s, uint32_t dec_places, int32_t *out_val) {
    if (!s || !s[0]) return 0;
    int neg = 0;
    uint32_t i = 0u;
    if (s[i] == '-') { neg = 1; i++; }
    else if (s[i] == '+') { i++; }
    if (s[i] < '0' || s[i] > '9') return 0;

    int32_t whole = 0;
    while (s[i] >= '0' && s[i] <= '9') {
        if (whole < 100000) whole = whole * 10 + (int32_t)(s[i] - '0');
        i++;
    }
    int32_t frac = 0;
    uint32_t fdigits = 0u;
    int round_up = 0;
    if (s[i] == '.') {
        i++;
        while (s[i] >= '0' && s[i] <= '9') {
            if (fdigits < dec_places) {
                frac = frac * 10 + (int32_t)(s[i] - '0');
                fdigits++;
            } else if (fdigits == dec_places) {
                if (s[i] >= '5') round_up = 1;
                fdigits++;
            }
            i++;
        }
    }
    while (fdigits < dec_places) {
        frac *= 10;
        fdigits++;
    }
    int32_t scale = 1;
    for (uint32_t k = 0u; k < dec_places; ++k) scale *= 10;
    int32_t res = whole * scale + frac + round_up;
    *out_val = neg ? -res : res;
    return 1;
}

/* Iterative (zero-recursion!) JSON value skipper for unknown/nested fields */
static int spk_jr_skip_value(SpkJsonRdr *r) {
    int c = spk_jr_skip_ws(r);
    if (c < 0) return 0;
    if (c == '"') return spk_jr_read_string(r, 0, 0u);
    if (c != '{' && c != '[') {
        char dummy[32];
        return spk_jr_read_bare(r, dummy, sizeof(dummy));
    }
    int depth = 0;
    while (1) {
        c = spk_jr_getc(r);
        if (c < 0) return 0;
        if (c == '"') {
            while (1) {
                int sc = spk_jr_getc(r);
                if (sc < 0) return 0;
                if (sc == '\\') { if (spk_jr_getc(r) < 0) return 0; }
                else if (sc == '"') break;
            }
        } else if (c == '{' || c == '[') {
            depth++;
        } else if (c == '}' || c == ']') {
            depth--;
            if (depth <= 0) return 1;
        }
    }
}

static void spk_rcp_apply_kv(SpkRecipe *rcp, const char *key, const char *val, int is_str, int *got_any) {
    int32_t iv = 0;
    if (spk_rcp_strieq(key, "name") && is_str) {
        spk_rcp_copy_str(rcp->name, sizeof(rcp->name), val);
        *got_any = 1;
    } else if (spk_rcp_strieq(key, "author") && is_str) {
        spk_rcp_copy_str(rcp->author, sizeof(rcp->author), val);
    } else if (spk_rcp_strieq(key, "film") || spk_rcp_strieq(key, "film_idx")) {
        if (is_str) {
            int idx = spk_rcp_find_film(val);
            if (idx >= 0) { rcp->film_idx = (uint8_t)idx; *got_any = 1; }
        } else if (spk_rcp_parse_fixed(val, 0u, &iv)) {
            rcp->film_idx = (uint8_t)spk_rcp_clamp(iv, 0, 19);
            *got_any = 1;
        }
    } else if (spk_rcp_strieq(key, "print") || spk_rcp_strieq(key, "print_idx")) {
        if (is_str) {
            int idx = spk_rcp_find_print(val);
            if (idx >= 0) { rcp->print_idx = (uint8_t)idx; *got_any = 1; }
        } else if (spk_rcp_parse_fixed(val, 0u, &iv)) {
            rcp->print_idx = (uint8_t)spk_rcp_clamp(iv, 0, 7);
            *got_any = 1;
        }
    } else if (spk_rcp_strieq(key, "process") || spk_rcp_strieq(key, "scan_film")) {
        if (is_str) {
            rcp->scan_film = (spk_rcp_norm_eq(val, "scan") || spk_rcp_norm_eq(val, "slide") ||
                              spk_rcp_norm_eq(val, "slidescan")) ? 1u : 0u;
            *got_any = 1;
        } else if (spk_rcp_strieq(val, "true")) {
            rcp->scan_film = 1u; *got_any = 1;
        } else if (spk_rcp_strieq(val, "false")) {
            rcp->scan_film = 0u; *got_any = 1;
        } else if (spk_rcp_parse_fixed(val, 0u, &iv)) {
            rcp->scan_film = iv ? 1u : 0u; *got_any = 1;
        }
    } else if (spk_rcp_strieq(key, "input_cs")) {
        if (is_str) {
            int idx = spk_rcp_find_cs(val);
            if (idx >= 0) { rcp->input_cs = (uint8_t)idx; *got_any = 1; }
        } else if (spk_rcp_parse_fixed(val, 0u, &iv)) {
            rcp->input_cs = (uint8_t)spk_rcp_clamp(iv, 0, 3); *got_any = 1;
        }
    } else if (spk_rcp_strieq(key, "gc_mode")) {
        if (is_str) {
            int idx = spk_rcp_find_gc(val);
            if (idx >= 0) { rcp->gc_mode = (uint8_t)idx; *got_any = 1; }
        } else if (spk_rcp_parse_fixed(val, 0u, &iv)) {
            rcp->gc_mode = (uint8_t)spk_rcp_clamp(iv, 0, 2); *got_any = 1;
        }
    } else if (spk_rcp_strieq(key, "grid_mode") || spk_rcp_strieq(key, "lut_grid")) {
        if (is_str) {
            rcp->grid_mode = (spk_rcp_strieq(val, "33") || spk_rcp_strieq(val, "33^3") ||
                              spk_rcp_strieq(val, "high")) ? 1u : 0u;
        } else if (spk_rcp_parse_fixed(val, 0u, &iv)) {
            rcp->grid_mode = (iv == 1 || iv == 33) ? 1u : 0u;
        }
    } else if (spk_rcp_strieq(key, "ev_x10")) {
        if (!is_str && spk_rcp_parse_fixed(val, 0u, &iv)) {
            rcp->ev_x10 = (int8_t)spk_rcp_clamp(iv, -20, 20); *got_any = 1;
        }
    } else if (spk_rcp_strieq(key, "ev") || spk_rcp_strieq(key, "exposure_ev")) {
        if (!is_str && spk_rcp_parse_fixed(val, 1u, &iv)) {
            rcp->ev_x10 = (int8_t)spk_rcp_clamp(iv, -20, 20); *got_any = 1;
        }
    } else if (spk_rcp_strieq(key, "film_gamma")) {
        if (!is_str) {
            /* Accept either 105 (percent) or 1.05 (decimal) */
            int has_dot = 0;
            for (uint32_t k = 0u; val[k]; ++k) if (val[k] == '.') has_dot = 1;
            if (spk_rcp_parse_fixed(val, has_dot ? 2u : 0u, &iv)) {
                rcp->film_gamma = (uint8_t)spk_rcp_clamp(iv, 70, 150); *got_any = 1;
            }
        }
    } else if (spk_rcp_strieq(key, "gamma")) {
        if (!is_str && spk_rcp_parse_fixed(val, 2u, &iv)) {
            rcp->film_gamma = (uint8_t)spk_rcp_clamp(iv, 70, 150); *got_any = 1;
        }
    } else if (spk_rcp_strieq(key, "y_shift") || spk_rcp_strieq(key, "yellow_cc")) {
        if (!is_str && spk_rcp_parse_fixed(val, 0u, &iv)) {
            rcp->y_shift = (int8_t)spk_rcp_clamp(iv, -40, 40); *got_any = 1;
        }
    } else if (spk_rcp_strieq(key, "m_shift") || spk_rcp_strieq(key, "magenta_cc")) {
        if (!is_str && spk_rcp_parse_fixed(val, 0u, &iv)) {
            rcp->m_shift = (int8_t)spk_rcp_clamp(iv, -40, 40); *got_any = 1;
        }
    } else if (spk_rcp_strieq(key, "preflash_pct") || spk_rcp_strieq(key, "preflash")) {
        if (!is_str && spk_rcp_parse_fixed(val, 0u, &iv)) {
            rcp->preflash_pct = (uint8_t)spk_rcp_clamp(iv, 0, 100); *got_any = 1;
        }
    } else if (spk_rcp_strieq(key, "dev_exhaust")) {
        if (!is_str && spk_rcp_parse_fixed(val, 0u, &iv)) {
            rcp->dev_exhaust = (uint8_t)spk_rcp_clamp(iv, 0, 100); *got_any = 1;
        }
    } else if (spk_rcp_strieq(key, "dir_pct") || spk_rcp_strieq(key, "dir")) {
        if (!is_str && spk_rcp_parse_fixed(val, 0u, &iv)) {
            rcp->dir_pct = (uint8_t)spk_rcp_clamp(iv, 0, 150); *got_any = 1;
        }
    } else if (spk_rcp_strieq(key, "hal_pct") || spk_rcp_strieq(key, "halation")) {
        if (!is_str && spk_rcp_parse_fixed(val, 0u, &iv)) {
            rcp->hal_pct = (uint8_t)spk_rcp_clamp(iv, 0, 100); *got_any = 1;
        }
    } else if (spk_rcp_strieq(key, "grain_pct") || spk_rcp_strieq(key, "grain")) {
        if (!is_str && spk_rcp_parse_fixed(val, 0u, &iv)) {
            rcp->grain_pct = (uint8_t)spk_rcp_clamp(iv, 0, 100); *got_any = 1;
        }
    } else if (spk_rcp_strieq(key, "grain_cloud") || spk_rcp_strieq(key, "grain_type")) {
        if (is_str) {
            rcp->grain_cloud = (spk_rcp_norm_eq(val, "fine") || spk_rcp_norm_eq(val, "fine1x")) ? 0u : 1u;
        } else if (spk_rcp_strieq(val, "true")) {
            rcp->grain_cloud = 1u;
        } else if (spk_rcp_strieq(val, "false")) {
            rcp->grain_cloud = 0u;
        } else if (spk_rcp_parse_fixed(val, 0u, &iv)) {
            rcp->grain_cloud = iv ? 1u : 0u;
        }
    } else if (spk_rcp_strieq(key, "usm_pct") || spk_rcp_strieq(key, "usm")) {
        if (!is_str && spk_rcp_parse_fixed(val, 0u, &iv)) {
            rcp->usm_pct = (uint8_t)spk_rcp_clamp(iv, 0, 100); *got_any = 1;
        }
    }
}

/* Parse a single JSON recipe object `{ ... }` (consumes `{` and `}`) */
static int spk_jr_parse_recipe_obj(SpkJsonRdr *r, SpkRecipe *out) {
    if (spk_jr_skip_ws(r) != '{') return 0;
    (void)spk_jr_getc(r);

    spk_rcp_set_defaults(out);
    int got_any = 0;

    while (1) {
        int c = spk_jr_skip_ws(r);
        if (c < 0) return 0;
        if (c == '}') { (void)spk_jr_getc(r); break; }
        if (c == ',') { (void)spk_jr_getc(r); continue; }

        char key[24];
        if (!spk_jr_read_string(r, key, sizeof(key))) return 0;
        if (spk_jr_skip_ws(r) != ':') return 0;
        (void)spk_jr_getc(r);

        int vc = spk_jr_skip_ws(r);
        if (vc == '"') {
            char val[48];
            if (!spk_jr_read_string(r, val, sizeof(val))) return 0;
            spk_rcp_apply_kv(out, key, val, 1, &got_any);
        } else if (vc == '{' || vc == '[') {
            if (!spk_jr_skip_value(r)) return 0;
        } else {
            char val[32];
            if (!spk_jr_read_bare(r, val, sizeof(val))) return 0;
            spk_rcp_apply_kv(out, key, val, 0, &got_any);
        }
    }

    if (!got_any) return 0;
    spk_rcp_sanitize(out);
    return 1;
}

/* Parse an array `[ {...}, {...} ]` of recipe objects (consumes `[` and `]`) */
static uint32_t spk_jr_parse_recipe_array(SpkJsonRdr *r, SpkRecipe *out, uint32_t max_out) {
    if (spk_jr_skip_ws(r) != '[') return 0u;
    (void)spk_jr_getc(r);

    uint32_t cnt = 0u;
    while (1) {
        int c = spk_jr_skip_ws(r);
        if (c < 0) break;
        if (c == ']') { (void)spk_jr_getc(r); break; }
        if (c == ',') { (void)spk_jr_getc(r); continue; }

        if (c == '{' && cnt < max_out) {
            if (spk_jr_parse_recipe_obj(r, &out[cnt]))
                cnt++;
        } else {
            if (!spk_jr_skip_value(r)) break;
        }
    }
    return cnt;
}

/* Top-level universal JSON recipe loader:
 *   Supports:
 *     1. Library object: { "schema":"spktr-recipes-v1", "recipes": [ {...}, ... ] }
 *     2. Single recipe : { "schema":"spktr-recipe-v1", "name":"...", "film":"...", ... }
 *     3. Bare array    : [ {...}, ... ]
 * Returns number of valid recipes parsed (0..max_out). */
static uint32_t spk_json_parse_recipes(spk_json_read_fn read_fn, void *io_ctx,
                                       uint8_t *io_buf, uint32_t io_buf_cap,
                                       SpkRecipe *out, uint32_t max_out) {
    if (!read_fn || !io_buf || io_buf_cap < 64u || !out || max_out == 0u) return 0u;

    SpkJsonRdr r;
    spk_jr_init(&r, read_fn, io_ctx, io_buf, io_buf_cap);

    /* Skip optional UTF-8 BOM (EF BB BF) */
    if (spk_jr_peek(&r) == 0xEF) {
        (void)spk_jr_getc(&r);
        if (spk_jr_peek(&r) == 0xBB) (void)spk_jr_getc(&r);
        if (spk_jr_peek(&r) == 0xBF) (void)spk_jr_getc(&r);
    }

    int first = spk_jr_skip_ws(&r);
    if (first == '[') {
        return spk_jr_parse_recipe_array(&r, out, max_out);
    }
    if (first != '{') return 0u;
    (void)spk_jr_getc(&r);

    /* Walk top-level object: if "recipes":[...] is found, parse array;
     * otherwise accumulate direct fields into out[0] as a single recipe! */
    SpkRecipe single;
    spk_rcp_set_defaults(&single);
    int single_got = 0;
    uint32_t arr_cnt = 0u;
    int saw_recipes_arr = 0;

    while (1) {
        int c = spk_jr_skip_ws(&r);
        if (c < 0) break;
        if (c == '}') { (void)spk_jr_getc(&r); break; }
        if (c == ',') { (void)spk_jr_getc(&r); continue; }

        char key[24];
        if (!spk_jr_read_string(&r, key, sizeof(key))) break;
        if (spk_jr_skip_ws(&r) != ':') break;
        (void)spk_jr_getc(&r);

        int vc = spk_jr_skip_ws(&r);
        if (spk_rcp_strieq(key, "recipes") && vc == '[') {
            saw_recipes_arr = 1;
            arr_cnt = spk_jr_parse_recipe_array(&r, out, max_out);
        } else if (vc == '"') {
            char val[48];
            if (!spk_jr_read_string(&r, val, sizeof(val))) break;
            spk_rcp_apply_kv(&single, key, val, 1, &single_got);
        } else if (vc == '{' || vc == '[') {
            if (!spk_jr_skip_value(&r)) break;
        } else {
            char val[32];
            if (!spk_jr_read_bare(&r, val, sizeof(val))) break;
            spk_rcp_apply_kv(&single, key, val, 0, &single_got);
        }
    }

    if (saw_recipes_arr) return arr_cnt;
    if (single_got) {
        spk_rcp_sanitize(&single);
        uint8_t *d = (uint8_t *)&out[0];
        const uint8_t *s = (const uint8_t *)&single;
        for (uint32_t i = 0u; i < (uint32_t)sizeof(SpkRecipe); ++i) d[i] = s[i];
        return 1u;
    }
    return 0u;
}

/* ============================================================================
 * Streaming Zero-Heap JSON Writer (512 B caller-supplied buffer)
 * ============================================================================ */

typedef struct {
    spk_json_write_fn write_fn;
    void             *io_ctx;
    char             *buf;
    uint32_t          cap;
    uint32_t          pos;
    int               err;
} SpkJsonWtr;

static inline void spk_jw_flush(SpkJsonWtr *w) {
    if (w->err || w->pos == 0u) return;
    if (!w->write_fn || w->write_fn(w->io_ctx, w->buf, w->pos) != 0)
        w->err = 1;
    w->pos = 0u;
}

static inline void spk_jw_putc(SpkJsonWtr *w, char c) {
    if (w->err) return;
    if (w->pos >= w->cap) spk_jw_flush(w);
    if (!w->err) w->buf[w->pos++] = c;
}

static inline void spk_jw_raw(SpkJsonWtr *w, const char *s) {
    while (s && *s && !w->err) spk_jw_putc(w, *s++);
}

static inline void spk_jw_str(SpkJsonWtr *w, const char *s) {
    spk_jw_putc(w, '"');
    while (s && *s && !w->err) {
        char c = *s++;
        if (c == '"' || c == '\\') spk_jw_putc(w, '\\');
        spk_jw_putc(w, (c >= 0x20 && c <= 0x7E) ? c : ' ');
    }
    spk_jw_putc(w, '"');
}

static inline void spk_jw_i32(SpkJsonWtr *w, int32_t v) {
    if (v < 0) { spk_jw_putc(w, '-'); v = -v; }
    char tmp[12];
    uint32_t n = 0u;
    uint32_t u = (uint32_t)v;
    do { tmp[n++] = (char)('0' + (u % 10u)); u /= 10u; } while (u > 0u);
    while (n > 0u) spk_jw_putc(w, tmp[--n]);
}

static inline void spk_jw_kv_str(SpkJsonWtr *w, const char *k, const char *v, int comma) {
    spk_jw_str(w, k); spk_jw_raw(w, ": "); spk_jw_str(w, v);
    if (comma) spk_jw_raw(w, ", ");
}

static inline void spk_jw_kv_i32(SpkJsonWtr *w, const char *k, int32_t v, int comma) {
    spk_jw_str(w, k); spk_jw_raw(w, ": "); spk_jw_i32(w, v);
    if (comma) spk_jw_raw(w, ", ");
}

static void spk_jw_write_recipe_body(SpkJsonWtr *w, const SpkRecipe *r, int with_schema) {
    const char *film_s  = SPK_FILM_SLUGS[spk_rcp_clamp(r->film_idx, 0, 19)];
    const char *print_s = SPK_PRINT_SLUGS[spk_rcp_clamp(r->print_idx, 0, 7)];
    const char *cs_s    = SPK_CS_SLUGS[spk_rcp_clamp(r->input_cs, 0, 3)];
    const char *gc_s    = SPK_GC_SLUGS[spk_rcp_clamp(r->gc_mode, 0, 2)];

    spk_jw_raw(w, "{");
    if (with_schema) spk_jw_kv_str(w, "schema", "spktr-recipe-v1", 1);
    spk_jw_kv_str(w, "name", r->name, 1);
    if (r->author[0]) spk_jw_kv_str(w, "author", r->author, 1);
    spk_jw_kv_str(w, "film", film_s, 1);
    spk_jw_kv_str(w, "print", print_s, 1);
    spk_jw_kv_str(w, "process", r->scan_film ? "scan" : "print", 1);
    spk_jw_kv_str(w, "input_cs", cs_s, 1);
    spk_jw_kv_i32(w, "ev_x10", r->ev_x10, 1);
    spk_jw_kv_i32(w, "film_gamma", r->film_gamma, 1);
    spk_jw_kv_i32(w, "y_shift", r->y_shift, 1);
    spk_jw_kv_i32(w, "m_shift", r->m_shift, 1);
    spk_jw_kv_i32(w, "preflash_pct", r->preflash_pct, 1);
    spk_jw_kv_i32(w, "dev_exhaust", r->dev_exhaust, 1);
    spk_jw_kv_i32(w, "dir_pct", r->dir_pct, 1);
    spk_jw_kv_str(w, "gc_mode", gc_s, 1);
    spk_jw_kv_str(w, "lut_grid", r->grid_mode ? "33" : "17", 1);
    spk_jw_kv_i32(w, "hal_pct", r->hal_pct, 1);
    spk_jw_kv_i32(w, "grain_pct", r->grain_pct, 1);
    spk_jw_kv_str(w, "grain_type", r->grain_cloud ? "cloud" : "fine", 1);
    spk_jw_kv_i32(w, "usm_pct", r->usm_pct, 0);
    spk_jw_raw(w, "}");
}

/* Write full recipe library JSON (`A:\SPK\RECIPES.JSN`) */
static int spk_json_write_library(spk_json_write_fn write_fn, void *io_ctx,
                                  char *io_buf, uint32_t io_buf_cap,
                                  const SpkRecipe *list, uint32_t count) {
    if (!write_fn || !io_buf || io_buf_cap < 64u) return -1;
    SpkJsonWtr w = { write_fn, io_ctx, io_buf, io_buf_cap, 0u, 0 };
    spk_jw_raw(&w, "{\n  \"schema\": \"spktr-recipes-v1\",\n  \"recipes\": [\n");
    for (uint32_t i = 0u; i < count; ++i) {
        spk_jw_raw(&w, "    ");
        spk_jw_write_recipe_body(&w, &list[i], 0);
        spk_jw_raw(&w, (i + 1u < count) ? ",\n" : "\n");
    }
    spk_jw_raw(&w, "  ]\n}\n");
    spk_jw_flush(&w);
    return w.err ? -1 : 0;
}

/* Write single shareable recipe JSON (`A:\SPK\R01.JSN`..`R24.JSN`) */
static int spk_json_write_single(spk_json_write_fn write_fn, void *io_ctx,
                                 char *io_buf, uint32_t io_buf_cap,
                                 const SpkRecipe *rcp) {
    if (!write_fn || !io_buf || io_buf_cap < 64u || !rcp) return -1;
    SpkJsonWtr w = { write_fn, io_ctx, io_buf, io_buf_cap, 0u, 0 };
    spk_jw_write_recipe_body(&w, rcp, 1);
    spk_jw_raw(&w, "\n");
    spk_jw_flush(&w);
    return w.err ? -1 : 0;
}

#endif /* SPKTR_RECIPE_H */
