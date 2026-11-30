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

typedef struct {
    uint32_t base;
    uint32_t end;
    uint32_t cursor;
} S5ArenaSeg;

typedef struct {
    uint32_t            load_base;
    uint32_t            alloc_size; /* 128B-aligned reserved capacity for zero-leak hot-reload reuse */
    uint8_t             seg_idx;
    uint8_t             active;
    uint8_t             pad[2];
    s5_plugin_deinit_fn deinit_fn;
} S5PluginSlotMeta;

static const S5CoreApi *s_core_api = 0;
static char             s_list_buf[2048];
static uint8_t          s_io_buf[8192] __attribute__((aligned(32)));
static S5ArenaSeg       s_arenas[S5_PLUGIN_ARENA_SEG_COUNT];
static S5PluginSlotMeta s_slot_meta[S5_PLUGIN_MAX_COUNT];
static int32_t          s_loading_slot = -1;

static void plg_reset_arenas(void) {
    s_arenas[0].base   = S5_PLUGIN_ARENA_ADDR;
    s_arenas[0].end    = S5_PLUGIN_ARENA_ADDR  + S5_PLUGIN_ARENA_SIZE;
    s_arenas[0].cursor = S5_PLUGIN_ARENA_ADDR;

    s_arenas[1].base   = S5_PLUGIN_ARENA1_ADDR;
    s_arenas[1].end    = S5_PLUGIN_ARENA1_ADDR + S5_PLUGIN_ARENA1_SIZE;
    s_arenas[1].cursor = S5_PLUGIN_ARENA1_ADDR;

    s_arenas[2].base   = S5_PLUGIN_ARENA2_ADDR;
    s_arenas[2].end    = S5_PLUGIN_ARENA2_ADDR + S5_PLUGIN_ARENA2_SIZE;
    s_arenas[2].cursor = S5_PLUGIN_ARENA2_ADDR;
}

static void plg_recalc_ledger_counts(void) {
    uint8_t loaded = 0u;
    uint8_t failed = 0u;
    for (uint32_t i = 0u; i < g_plugin_ledger.listed_count; ++i) {
        uint8_t st = g_plugin_ledger.records[i].status;
        if (st == S5_PLG_OK) loaded++;
        else if (st != S5_PLG_UNLOADED) failed++;
    }
    g_plugin_ledger.loaded_count = loaded;
    g_plugin_ledger.failed_count = failed;

    uint32_t total_used = 0u;
    for (uint32_t s = 0u; s < S5_PLUGIN_ARENA_SEG_COUNT; ++s)
        total_used += (s_arenas[s].cursor - s_arenas[s].base);
    g_plugin_ledger.arena_used_bytes = total_used;
}

uint32_t s5_plugin_arena_free_bytes(void) {
    uint32_t free_b = 0u;
    for (uint32_t s = 0u; s < S5_PLUGIN_ARENA_SEG_COUNT; ++s) {
        uint32_t cur = (s_arenas[s].cursor + 127u) & ~127u;
        if (cur < s_arenas[s].end)
            free_b += (s_arenas[s].end - cur);
    }
    return free_b;
}

int s5_plugin_register_deinit(s5_plugin_deinit_fn deinit_fn) {
    if (s_loading_slot < 0 || (uint32_t)s_loading_slot >= S5_PLUGIN_MAX_COUNT)
        return S5_ERR_INVAL;
    s_slot_meta[s_loading_slot].deinit_fn = deinit_fn;
    return S5_OK;
}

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
    s_loading_slot = -1;
    uint8_t *p = (uint8_t *)&g_plugin_ledger;
    for (uint32_t i = 0u; i < sizeof(g_plugin_ledger); ++i) p[i] = 0u;
    uint8_t *m = (uint8_t *)s_slot_meta;
    for (uint32_t i = 0u; i < sizeof(s_slot_meta); ++i) m[i] = 0u;
    plg_reset_arenas();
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

/* Best-fit segment selection across all 3 safe 03_program tail RWX arenas (1,012 KB total:
 * Arena 0 392 KB + Arena 1 512 KB + Arena 2 108 KB; top 256 KB of Arena 1 reserved for DevLink RX).
 * 128-byte aligned to satisfy DMA / cache-line / NEON alignment invariants. */
static int plg_pick_arena_seg(S5ArenaSeg *segs, uint32_t count, uint32_t peak_bytes, uint32_t *out_load_base) {
    int best_idx = -1;
    uint32_t best_rem = 0xFFFFFFFFu;
    uint32_t best_base = 0u;
    for (uint32_t i = 0u; i < count; ++i) {
        uint32_t cand = (segs[i].cursor + 127u) & ~127u;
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

    uint32_t alloc_size = (peak_bytes + 127u) & ~127u;
    /* Commit arena allocation BEFORE init so nested calls never overlap */
    segs[seg_idx].cursor = (load_base + alloc_size + 127u) & ~127u;
    s_slot_meta[slot_idx].load_base  = load_base;
    s_slot_meta[slot_idx].alloc_size = alloc_size;
    s_slot_meta[slot_idx].seg_idx    = (uint8_t)seg_idx;
    s_slot_meta[slot_idx].active     = 1u;
    s_slot_meta[slot_idx].deinit_fn  = 0;

    s_loading_slot = (int32_t)slot_idx;
    s5_hook_set_loading_owner((int32_t)slot_idx);
    s5_ui_set_loading_owner((int32_t)slot_idx);
    s5_kv_set_loading_owner(name);
    s5_plugin_init_fn init_fn = (s5_plugin_init_fn)(uintptr_t)(load_base + hdr.entry_off);
    int rc = init_fn(s_core_api);
    s5_kv_set_loading_owner(0);
    s5_ui_set_loading_owner(-1);
    s5_hook_set_loading_owner(-1);
    s_loading_slot = -1;
    rec->init_rc = rc;
    if (rc != 0) {
        (void)s5_hook_remove_owner((int32_t)slot_idx);
        s5_ui_rollback_owner((int32_t)slot_idx);
        s_slot_meta[slot_idx].active    = 0u;
        s_slot_meta[slot_idx].deinit_fn = 0;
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
    plg_reset_arenas();
    for (uint8_t idx = 0u; idx < g_plugin_ledger.listed_count; ++idx) {
        (void)plg_load_one((uint8_t)found_drv, idx, g_plugin_ledger.records[idx].name,
                           s_arenas, S5_PLUGIN_ARENA_SEG_COUNT, &g_plugin_ledger.records[idx]);
    }

    plg_recalc_ledger_counts();
    return (int)g_plugin_ledger.loaded_count;
}

/* ============================================================================
 * Hot-Unload & RAM Hot-Reload (Luminol DevLink — zero SD swap, zero reboot!)
 * ============================================================================ */

static int plg_find_slot_by_name(const char *name) {
    if (!name || !name[0]) return -1;
    for (uint32_t i = 0u; i < g_plugin_ledger.listed_count; ++i) {
        if (plg_streq_ci(g_plugin_ledger.records[i].name, name))
            return (int)i;
    }
    return -1;
}

static void plg_unload_slot_internal(uint32_t slot, int keep_mem_reservation) {
    if (slot >= S5_PLUGIN_MAX_COUNT) return;
    S5PluginSlotMeta *m = &s_slot_meta[slot];
    S5PluginRecord *rec = &g_plugin_ledger.records[slot];

    if (m->active) {
        /* 1. Detach UI items/pages/HUDs and hooks FIRST so no new callers enter old code */
        s5_ui_rollback_owner((int32_t)slot);
        (void)s5_hook_remove_owner((int32_t)slot);

        /* 2. Quiesce 2+ frames so any in-flight hook/render on another core exits cleanly */
        s5_yield_ms(40u);

        /* 3. Invoke optional plugin deinit() to restore any patched firmware data tables */
        if (m->deinit_fn) {
            m->deinit_fn();
            m->deinit_fn = 0;
        }

        /* 4. Zero old code + .bss and flush I-cache */
        if (m->load_base != 0u && m->alloc_size > 0u) {
            __builtin_memset((void *)(uintptr_t)m->load_base, 0, m->alloc_size);
            s5_icache_sync_smp(m->load_base, m->alloc_size);
        }
        m->active = 0u;
    }

    /* Reclaim tail of arena segment if this slot was at the tip and caller does not reuse it */
    if (!keep_mem_reservation && m->load_base != 0u && m->alloc_size > 0u &&
        m->seg_idx < S5_PLUGIN_ARENA_SEG_COUNT) {
        S5ArenaSeg *seg = &s_arenas[m->seg_idx];
        uint32_t slot_end = (m->load_base + m->alloc_size + 127u) & ~127u;
        if (seg->cursor == slot_end) {
            seg->cursor = m->load_base;
            m->load_base = 0u;
            m->alloc_size = 0u;
        }
    }

    rec->status = S5_PLG_UNLOADED;
    plg_recalc_ledger_counts();
    s5_ui_invalidate();
}

int s5_plugin_unload(const char *name) {
    int slot = plg_find_slot_by_name(name);
    if (slot < 0) return S5_ERR_INVAL;
    plg_unload_slot_internal((uint32_t)slot, 0);
    return S5_OK;
}

int s5_plugin_hot_load(const char *name, const uint8_t *s5p_buf, uint32_t s5p_len,
                       uint32_t *out_slot, uint32_t *out_load_base, int32_t *out_init_rc) {
    if (out_slot) *out_slot = 0xFFFFFFFFu;
    if (out_load_base) *out_load_base = 0u;
    if (out_init_rc) *out_init_rc = 0;

    if (!s_core_api || !name || !name[0] || !s5p_buf || s5p_len < (uint32_t)sizeof(S5PluginHeader))
        return (int)S5_PLG_ERR_HDR;

    /* Reject path separators / overly long names */
    uint32_t nlen = plg_strlen(name);
    if (nlen == 0u || nlen >= S5_PLUGIN_NAME_MAX)
        return (int)S5_PLG_ERR_HDR;
    for (uint32_t i = 0u; i < nlen; ++i) {
        char c = name[i];
        if (c == '/' || c == '\\' || c == ':') return (int)S5_PLG_ERR_HDR;
    }

    /* Step 1: Parse & verify entire S5P1 header + CRC32 BEFORE unloading any live plugin! */
    S5PluginHeader hdr;
    __builtin_memcpy(&hdr, s5p_buf, sizeof(hdr));
    if (hdr.magic != S5_PLUGIN_HDR_MAGIC ||
        hdr.abi_major != S5_PLUGIN_ABI_MAJOR ||
        hdr.payload_size == 0u ||
        (hdr.payload_size & 3u) != 0u ||
        hdr.entry_off >= hdr.payload_size ||
        !(hdr.entry_off & 1u) ||
        hdr.reloc_count > 1024u) {
        return (int)S5_PLG_ERR_HDR;
    }

    uint32_t reloc_bytes = hdr.reloc_count * 4u;
    if (hdr.payload_size > S5_PLUGIN_ARENA_TOTAL_SIZE ||
        hdr.bss_size > S5_PLUGIN_ARENA_TOTAL_SIZE - hdr.payload_size ||
        s5p_len < (uint32_t)sizeof(S5PluginHeader) + hdr.payload_size + reloc_bytes) {
        return (int)S5_PLG_ERR_HDR;
    }

    const uint8_t *src_payload = s5p_buf + sizeof(S5PluginHeader);
    const uint8_t *src_relocs  = src_payload + hdr.payload_size;
    uint32_t crc = 0xFFFFFFFFu;
    crc = plg_crc32_update(crc, src_payload, hdr.payload_size);
    if (reloc_bytes > 0u)
        crc = plg_crc32_update(crc, src_relocs, reloc_bytes);
    crc = ~crc;
    if (crc != hdr.crc32)
        return (int)S5_PLG_ERR_CRC;

    /* Pre-validate all relocation offsets before touching any active plugin */
    for (uint32_t i = 0u; i < hdr.reloc_count; ++i) {
        uint32_t r_off = 0u;
        __builtin_memcpy(&r_off, src_relocs + i * 4u, 4u);
        if ((r_off & 3u) != 0u || r_off + 4u > hdr.payload_size)
            return (int)S5_PLG_ERR_RELOC;
    }

    uint32_t image_bytes = hdr.payload_size + hdr.bss_size;
    uint32_t need_bytes  = (image_bytes + 127u) & ~127u;

    /* Step 2: Find existing slot (hot-reload!) or allocate a new ledger slot */
    int existing_slot = plg_find_slot_by_name(name);
    uint32_t slot = 0u;
    if (existing_slot >= 0) {
        slot = (uint32_t)existing_slot;
    } else {
        /* Prefer reusing an UNLOADED slot if ledger is full, else append */
        int free_slot = -1;
        if (g_plugin_ledger.listed_count < S5_PLUGIN_MAX_COUNT) {
            free_slot = (int)g_plugin_ledger.listed_count++;
        } else {
            for (uint32_t i = 0u; i < S5_PLUGIN_MAX_COUNT; ++i) {
                if (g_plugin_ledger.records[i].status == S5_PLG_UNLOADED) {
                    free_slot = (int)i;
                    break;
                }
            }
        }
        if (free_slot < 0)
            return (int)S5_PLG_ERR_OOM;
        slot = (uint32_t)free_slot;
    }

    /* Step 3: Cleanly unload old instance (preserving its RAM slot if large enough!) */
    int can_reuse = (s_slot_meta[slot].load_base != 0u && s_slot_meta[slot].alloc_size >= need_bytes);
    if (s_slot_meta[slot].active || existing_slot >= 0) {
        plg_unload_slot_internal(slot, can_reuse);
    }

    uint32_t load_base = 0u;
    uint32_t alloc_size = need_bytes;
    int seg_idx = -1;
    if (can_reuse) {
        load_base  = s_slot_meta[slot].load_base;
        alloc_size = s_slot_meta[slot].alloc_size;
        seg_idx    = (int)s_slot_meta[slot].seg_idx;
    } else {
        seg_idx = plg_pick_arena_seg(s_arenas, S5_PLUGIN_ARENA_SEG_COUNT, need_bytes, &load_base);
        if (seg_idx < 0) {
            plg_strcpy_lim(g_plugin_ledger.records[slot].name, name, S5_PLUGIN_NAME_MAX);
            g_plugin_ledger.records[slot].status = S5_PLG_ERR_OOM;
            plg_recalc_ledger_counts();
            return (int)S5_PLG_ERR_OOM;
        }
        s_arenas[seg_idx].cursor = (load_base + alloc_size + 127u) & ~127u;
    }

    /* Step 4: Copy payload, apply R_ARM_ABS32 relocs, zero .bss, sync 4-core I-Cache */
    uint8_t *dst = (uint8_t *)(uintptr_t)load_base;
    __builtin_memcpy(dst, src_payload, hdr.payload_size);
    for (uint32_t i = 0u; i < hdr.reloc_count; ++i) {
        uint32_t r_off = 0u;
        __builtin_memcpy(&r_off, src_relocs + i * 4u, 4u);
        uint32_t *word = (uint32_t *)(uintptr_t)(load_base + r_off);
        *word += load_base;
    }
    if (hdr.bss_size > 0u)
        __builtin_memset(dst + hdr.payload_size, 0, hdr.bss_size);
    s5_icache_sync_smp(load_base, image_bytes);

    S5PluginRecord *rec = &g_plugin_ledger.records[slot];
    plg_strcpy_lim(rec->name, name, S5_PLUGIN_NAME_MAX);
    rec->load_base    = load_base;
    rec->payload_size = hdr.payload_size;
    rec->bss_size     = hdr.bss_size;
    rec->crc32        = crc;

    s_slot_meta[slot].load_base  = load_base;
    s_slot_meta[slot].alloc_size = alloc_size;
    s_slot_meta[slot].seg_idx    = (uint8_t)seg_idx;
    s_slot_meta[slot].active     = 1u;
    s_slot_meta[slot].deinit_fn  = 0;

    /* Step 5: Execute s5_plugin_init(core_api) with full owner tracking */
    s_loading_slot = (int32_t)slot;
    s5_hook_set_loading_owner((int32_t)slot);
    s5_ui_set_loading_owner((int32_t)slot);
    s5_kv_set_loading_owner(rec->name);
    s5_plugin_init_fn init_fn = (s5_plugin_init_fn)(uintptr_t)(load_base + hdr.entry_off);
    int rc = init_fn(s_core_api);
    s5_kv_set_loading_owner(0);
    s5_ui_set_loading_owner(-1);
    s5_hook_set_loading_owner(-1);
    s_loading_slot = -1;

    rec->init_rc = rc;
    if (out_slot) *out_slot = slot;
    if (out_load_base) *out_load_base = load_base;
    if (out_init_rc) *out_init_rc = rc;

    if (rc != 0) {
        (void)s5_hook_remove_owner((int32_t)slot);
        s5_ui_rollback_owner((int32_t)slot);
        s_slot_meta[slot].active    = 0u;
        s_slot_meta[slot].deinit_fn = 0;
        rec->status = S5_PLG_ERR_INIT;
        plg_recalc_ledger_counts();
        return (int)S5_PLG_ERR_INIT;
    }

    rec->status = S5_PLG_OK;
    plg_recalc_ledger_counts();
    s5_ui_invalidate();
    return (int)S5_PLG_OK;
}
