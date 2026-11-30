/* Strictly Explicit LIST.TXT Multi-Plugin Relocatable Loader ("S5P1")
 *
 * Rules enforced:
 *   1. Reads ONLY A:\MODS\LIST.TXT (fallback B:\MODS\LIST.TXT).
 *   2. NEVER auto-scans directories: a .s5p file NOT listed in LIST.TXT is NEVER loaded!
 *   3. Loads, relocates (R_ARM_ABS32), CRC32-verifies, I-Cache-syncs, and calls
 *      s5_plugin_init(core_api) in the EXACT line order of LIST.TXT.
 *   4. A corrupted/missing entry is recorded as failed and skipped without blocking valid mods.
 */
#include "s5_plugin_abi.h"
#include "s5_sdk.h"

#define S5_LEDGER_MAGIC 0x474C5053u /* "SPLG" */

S5PluginLedger g_plugin_ledger;

static const S5CoreApi *s_core_api = 0;
static char             s_list_buf[2048];
static uint8_t          s_io_buf[8192] __attribute__((aligned(32)));

static uint32_t plg_crc32_update(uint32_t crc, const uint8_t *buf, uint32_t len) {
    return s5_crc32_update(crc, buf, len);
}

static uint32_t plg_strlen(const char *s) {
    uint32_t n = 0u;
    while (s[n]) n++;
    return n;
}

static int plg_streq_ci(const char *a, const char *b) {
    while (*a && *b) {
        char ca = (*a >= 'a' && *a <= 'z') ? (char)(*a - 32) : *a;
        char cb = (*b >= 'a' && *b <= 'z') ? (char)(*b - 32) : *b;
        if (ca != cb) return 0;
        a++; b++;
    }
    return (*a == '\0' && *b == '\0');
}

static void plg_strcpy_lim(char *dst, const char *src, uint32_t max_len) {
    uint32_t i = 0u;
    while (i + 1u < max_len && src[i]) {
        dst[i] = src[i];
        i++;
    }
    dst[i] = '\0';
}

void s5_plugin_trace_clear(void) {
    g_plugin_ledger.trace_len = 0u;
    for (uint32_t i = 0u; i < S5_PLUGIN_TRACE_MAX; ++i)
        g_plugin_ledger.trace_buf[i] = '\0';
}

void s5_plugin_trace_push(char tag) {
    if (g_plugin_ledger.trace_len + 1u < S5_PLUGIN_TRACE_MAX) {
        g_plugin_ledger.trace_buf[g_plugin_ledger.trace_len++] = tag;
        g_plugin_ledger.trace_buf[g_plugin_ledger.trace_len] = '\0';
    }
}

void s5_plugin_mgr_init(const S5CoreApi *api) {
    s_core_api = api;
    uint8_t *p = (uint8_t *)&g_plugin_ledger;
    for (uint32_t i = 0u; i < sizeof(g_plugin_ledger); ++i) p[i] = 0u;
    g_plugin_ledger.magic = S5_LEDGER_MAGIC;
}

static uint32_t plg_fs_read_exact(uint32_t fd, uint8_t *dst, uint32_t len) {
    uint32_t off = 0u;
    while (off < len) {
        uint32_t chunk = (len - off > sizeof(s_io_buf)) ? (uint32_t)sizeof(s_io_buf) : (len - off);
        s5_dcache_clean_inv((uint32_t)(uintptr_t)s_io_buf, chunk);
        uint32_t stat[2] = { 0u, 0u };
        if (s5_fw_fs_read(fd, s_io_buf, 0u, chunk, 0u, stat) != 0u || stat[1] == 0u)
            break;
        s5_dcache_clean_inv((uint32_t)(uintptr_t)s_io_buf, stat[1]);
        __builtin_memcpy(dst + off, s_io_buf, stat[1]);
        off += stat[1];
        if (stat[1] < chunk) break;
    }
    return off;
}

typedef struct {
    uint32_t base;
    uint32_t end;
    uint32_t cursor;
} S5ArenaSeg;

/* Best-fit segment selection across all 3 safe 03_program tail RWX arenas (1,268 KB total:
 * Arena 0 392 KB + Arena 1 768 KB + Arena 2 108 KB).
 * Keeps larger contiguous segments unfragmented for heavyweight plugins regardless of LIST.TXT order! */
static int plg_pick_arena_seg(S5ArenaSeg *segs, uint32_t count, uint32_t peak_bytes, uint32_t *out_load_base) {
    int best_idx = -1;
    uint32_t best_rem = 0xFFFFFFFFu;
    uint32_t best_base = 0u;
    for (uint32_t i = 0u; i < count; ++i) {
        uint32_t cand = (segs[i].cursor + 31u) & ~31u;
        if (cand >= segs[i].end) continue;
        uint32_t rem = segs[i].end - cand;
        if (rem >= peak_bytes && rem < best_rem) {
            best_rem = rem;
            best_idx = (int)i;
            best_base = cand;
        }
    }
    if (best_idx >= 0 && out_load_base)
        *out_load_base = best_base;
    return best_idx;
}

static int plg_load_one(uint8_t drive_idx, uint8_t slot_idx, const char *name,
                        S5ArenaSeg *segs, uint32_t seg_count, S5PluginRecord *rec) {
    plg_strcpy_lim(rec->name, name, S5_PLUGIN_NAME_MAX);
    rec->status = S5_PLG_ERR_OPEN;

    /* Build path "A:\MODS\<name>" or "B:\MODS\<name>" */
    char path[64];
    path[0] = (drive_idx == 0u) ? 'A' : 'B';
    path[1] = ':'; path[2] = '\\'; path[3] = 'M'; path[4] = 'O'; path[5] = 'D'; path[6] = 'S'; path[7] = '\\';
    plg_strcpy_lim(path + 8, name, sizeof(path) - 8u);

    uint32_t drv = 0u, fd = 0u;
    const char *rel = 0;
    uint16_t flag = 0u;
    if (s5_fw_fs_parse_path(path, &drv, &rel, &flag) != 0u ||
        s5_fw_fs_open(drv, &fd, rel, S5_FS_MODE_READ) != 0u) {
        return -1;
    }

    S5PluginHeader hdr;
    if (plg_fs_read_exact(fd, (uint8_t *)&hdr, (uint32_t)sizeof(hdr)) != sizeof(hdr)) {
        s5_fw_fs_close(fd, 0u);
        rec->status = S5_PLG_ERR_HDR;
        return -1;
    }

    if (hdr.magic != S5_PLUGIN_HDR_MAGIC ||
        hdr.abi_major != S5_PLUGIN_ABI_MAJOR ||
        hdr.payload_size == 0u ||
        (hdr.payload_size & 3u) != 0u ||
        hdr.entry_off >= hdr.payload_size ||
        !(hdr.entry_off & 1u) ||
        hdr.reloc_count > 1024u) {
        s5_fw_fs_close(fd, 0u);
        rec->status = S5_PLG_ERR_HDR;
        return -1;
    }

    if (hdr.payload_size > S5_PLUGIN_ARENA_TOTAL_SIZE ||
        hdr.bss_size > S5_PLUGIN_ARENA_TOTAL_SIZE - hdr.payload_size) {
        s5_fw_fs_close(fd, 0u);
        rec->status = S5_PLG_ERR_OOM;
        return -1;
    }

    uint32_t reloc_bytes = hdr.reloc_count * 4u;
    uint32_t image_bytes = hdr.payload_size + hdr.bss_size;
    /* Need space for max(image_bytes, payload_size + reloc_bytes) inside chosen arena segment */
    uint32_t peak_bytes = (hdr.payload_size + reloc_bytes > image_bytes)
                            ? (hdr.payload_size + reloc_bytes) : image_bytes;
    uint32_t load_base = 0u;
    int seg_idx = plg_pick_arena_seg(segs, seg_count, peak_bytes, &load_base);
    if (seg_idx < 0) {
        s5_fw_fs_close(fd, 0u);
        rec->status = S5_PLG_ERR_OOM;
        return -1;
    }

    uint8_t *dst = (uint8_t *)(uintptr_t)load_base;
    if (plg_fs_read_exact(fd, dst, hdr.payload_size) != hdr.payload_size) {
        s5_fw_fs_close(fd, 0u);
        rec->status = S5_PLG_ERR_HDR;
        return -1;
    }

    /* Read relocation table directly after payload (before .bss zeroing) */
    uint32_t *relocs = (uint32_t *)(uintptr_t)(load_base + hdr.payload_size);
    if (reloc_bytes > 0u && plg_fs_read_exact(fd, (uint8_t *)relocs, reloc_bytes) != reloc_bytes) {
        s5_fw_fs_close(fd, 0u);
        rec->status = S5_PLG_ERR_HDR;
        return -1;
    }
    s5_fw_fs_close(fd, 0u);

    /* Verify IEEE CRC32 over [payload || relocs] BEFORE mutating words! */
    uint32_t crc = 0xFFFFFFFFu;
    crc = plg_crc32_update(crc, dst, hdr.payload_size);
    if (reloc_bytes > 0u)
        crc = plg_crc32_update(crc, (const uint8_t *)relocs, reloc_bytes);
    crc = ~crc;
    if (crc != hdr.crc32) {
        rec->status = S5_PLG_ERR_CRC;
        return -1;
    }

    /* Validate & apply R_ARM_ABS32 relocations (all offsets must be 4B-aligned within payload) */
    for (uint32_t i = 0u; i < hdr.reloc_count; ++i) {
        uint32_t r_off = relocs[i];
        if ((r_off & 3u) != 0u || r_off + 4u > hdr.payload_size) {
            rec->status = S5_PLG_ERR_RELOC;
            return -1;
        }
        uint32_t *word = (uint32_t *)(uintptr_t)(load_base + r_off);
        *word += load_base;
    }

    /* Zero .bss (also wipes the temporary reloc table!) */
    uint32_t clear_tail = (hdr.bss_size > reloc_bytes) ? hdr.bss_size : reloc_bytes;
    __builtin_memset(dst + hdr.payload_size, 0, clear_tail);

    s5_icache_sync_smp(load_base, image_bytes);

    rec->load_base    = load_base;
    rec->payload_size = hdr.payload_size;
    rec->bss_size     = hdr.bss_size;
    rec->crc32        = crc;

    /* Commit arena allocation BEFORE init so nested calls never overlap */
    segs[seg_idx].cursor = (load_base + image_bytes + 31u) & ~31u;

    s5_ui_set_loading_owner((int32_t)slot_idx);
    s5_kv_set_loading_owner(name);
    s5_plugin_init_fn init_fn = (s5_plugin_init_fn)(uintptr_t)(load_base + hdr.entry_off);
    int rc = init_fn(s_core_api);
    s5_kv_set_loading_owner(0);
    s5_ui_set_loading_owner(-1);
    rec->init_rc = rc;
    if (rc != 0) {
        s5_ui_rollback_owner((int32_t)slot_idx);
        rec->status = S5_PLG_ERR_INIT;
        return -1;
    }
    rec->status = S5_PLG_OK;
    return 0;
}

int s5_plugin_mgr_load_list(void) {
    if (!s_core_api) return -1;

    static const char *const LIST_PATHS[2] = { "A:\\MODS\\LIST.TXT", "B:\\MODS\\LIST.TXT" };
    uint32_t list_len = 0u;
    int found_drv = -1;

    for (int d = 0; d < 2; ++d) {
        if (s5_file_read_all(LIST_PATHS[d], s_list_buf, (uint32_t)(sizeof(s_list_buf) - 1u), &list_len) == S5_OK) {
            found_drv = d;
            break;
        }
    }

    /* STRICT EXPLICIT-ONLY: No LIST.TXT -> load 0 plugins & prune all non-system mod data! */
    if (found_drv < 0) {
        g_plugin_ledger.list_found = 0u;
        (void)s5_kv_prune_disabled(0, 0u);
        return 0;
    }

    s_list_buf[list_len] = '\0';
    g_plugin_ledger.list_found = 1u;
    g_plugin_ledger.list_drive = (uint8_t)found_drv;

    /* Skip optional UTF-8 BOM (EF BB BF) */
    uint32_t pos = 0u;
    if (list_len >= 3u &&
        (uint8_t)s_list_buf[0] == 0xEFu &&
        (uint8_t)s_list_buf[1] == 0xBBu &&
        (uint8_t)s_list_buf[2] == 0xBFu) {
        pos = 3u;
    }

    /* Pass 1: Parse & deduplicate ALL enabled mod names from LIST.TXT first */
    const char *enabled_ptrs[S5_PLUGIN_MAX_COUNT];
    while (pos < list_len && g_plugin_ledger.listed_count < S5_PLUGIN_MAX_COUNT) {
        uint32_t line_start = pos;
        while (pos < list_len && s_list_buf[pos] != '\n' && s_list_buf[pos] != '\r') pos++;
        uint32_t line_end = pos;
        while (pos < list_len && (s_list_buf[pos] == '\n' || s_list_buf[pos] == '\r')) pos++;

        /* Trim leading/trailing spaces & tabs */
        while (line_start < line_end && (s_list_buf[line_start] == ' ' || s_list_buf[line_start] == '\t')) line_start++;
        while (line_end > line_start && (s_list_buf[line_end - 1u] == ' ' || s_list_buf[line_end - 1u] == '\t')) line_end--;

        if (line_start >= line_end || s_list_buf[line_start] == '#')
            continue;

        /* Extract clean filename & reject path traversal characters */
        uint32_t nlen = line_end - line_start;
        if (nlen >= S5_PLUGIN_NAME_MAX) continue;
        char fname[S5_PLUGIN_NAME_MAX];
        int bad = 0;
        for (uint32_t i = 0u; i < nlen; ++i) {
            char c = s_list_buf[line_start + i];
            if (c == '/' || c == '\\' || c == ':') bad = 1;
            if (c == '.' && i + 1u < nlen && s_list_buf[line_start + i + 1u] == '.') bad = 1;
            fname[i] = c;
        }
        fname[nlen] = '\0';
        if (bad || plg_strlen(fname) == 0u) continue;

        /* Deduplicate identical plugin entries */
        int dup = 0;
        for (uint32_t k = 0u; k < g_plugin_ledger.listed_count; ++k) {
            if (plg_streq_ci(g_plugin_ledger.records[k].name, fname)) { dup = 1; break; }
        }
        if (dup) continue;

        uint8_t idx = g_plugin_ledger.listed_count++;
        plg_strcpy_lim(g_plugin_ledger.records[idx].name, fname, S5_PLUGIN_NAME_MAX);
        enabled_ptrs[idx] = g_plugin_ledger.records[idx].name;
    }

    /* Strategy A: Immediately delete all saved user data for mods NOT listed in LIST.TXT
     * (and atomically scrub both A/B slots on SD) BEFORE plugins run s5_plugin_init()! */
    (void)s5_kv_prune_disabled(enabled_ptrs, g_plugin_ledger.listed_count);

    /* Pass 2: Load, relocate, verify, and initialize each listed plugin in exact LIST.TXT order */
    S5ArenaSeg arenas[S5_PLUGIN_ARENA_SEG_COUNT] = {
        { S5_PLUGIN_ARENA_ADDR,  S5_PLUGIN_ARENA_ADDR  + S5_PLUGIN_ARENA_SIZE,  S5_PLUGIN_ARENA_ADDR  },
        { S5_PLUGIN_ARENA1_ADDR, S5_PLUGIN_ARENA1_ADDR + S5_PLUGIN_ARENA1_SIZE, S5_PLUGIN_ARENA1_ADDR },
        { S5_PLUGIN_ARENA2_ADDR, S5_PLUGIN_ARENA2_ADDR + S5_PLUGIN_ARENA2_SIZE, S5_PLUGIN_ARENA2_ADDR },
    };
    for (uint8_t idx = 0u; idx < g_plugin_ledger.listed_count; ++idx) {
        if (plg_load_one((uint8_t)found_drv, idx, g_plugin_ledger.records[idx].name,
                         arenas, S5_PLUGIN_ARENA_SEG_COUNT, &g_plugin_ledger.records[idx]) == 0) {
            g_plugin_ledger.loaded_count++;
        } else {
            g_plugin_ledger.failed_count++;
        }
    }

    uint32_t total_used = 0u;
    for (uint32_t s = 0u; s < S5_PLUGIN_ARENA_SEG_COUNT; ++s)
        total_used += (arenas[s].cursor - arenas[s].base);
    g_plugin_ledger.arena_used_bytes = total_used;
    return (int)g_plugin_ledger.loaded_count;
}
