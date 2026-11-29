/* 28-Slot Custom Camera SFX & DMA-Safe Focus Mute Plugin: sfx.s5p (strict FAT32 8.3)
 *
 * Purely dynamic SD-card plugin for Panasonic Lumix DC-S5 (MC801 V2.9) DevKit:
 *   - 0 bytes modified in NAND, ZERO touches to 0x0F000000 (20_osdover.bin FDL Font!)
 *   - All PCM buffers live strictly inside this plugin's own 32B-aligned .bss inside the
 *     authorized plugin arena (0x07208000..0x07266FFF), flushed with data-only dcache_clean()
 *   - DMA-Safe Focus Beep Mute (slots 1/2/3): points addr/addr2 to a 32 KiB 32B-aligned
 *     all-zero static buffer while PRESERVING stock entry.size (zeroing size wedges the
 *     audio DMA completion timer; zeroing addr causes a bus fault)
 *   - Built-in pure-integer RIFF/WAVE parser: 16-bit mono/stereo downmix + 16.16 fixed-point
 *     linear resampler to 44,100 Hz mono s16le with mandatory 2,048 B silent DMA overrun tail
 *   - Strict FAT32 8.3 paths: A:\SFX\00.WAV..27.WAV (fallback A:\SFX\DEF.WAV, then B:\SFX\...)
 *   - Warm-reboot safe: hooks 0x0644F9BE (dram_sleep) ahead of Core teardown to restore all
 *     28 stock sound table entries atomically in pure RAM (zero SD I/O during shutdown)
 */
#include "s5_plugin_abi.h"

#define FOURCC_SFX              0x58465353u /* "SSFX" */

/* Verified MC801 V2.9 03_program.bin audio & power-off addresses (outside all 47 redlines) */
#define VA_SOUND_TABLE          0x06E35100u /* 28 x 32B sound descriptor table */
#define VA_AUDIO_PLAY_EX        0x0647994Cu /* void fn(uint32_t sound_id, uint32_t arg) */
#define VA_POWER_OFF_DRAM_SLEEP 0x0644F9BEu /* dram_sleep power-off entry */

#define SFX_SLOT_COUNT          28u
#define SFX_TARGET_RATE         44100u
#define SFX_TAIL_BYTES          2048u       /* Mandatory silent tail for ID 1/2/3 2x ring DMA */
#define SFX_BLK_SIZE            1024u       /* 1 KiB allocation granularity */

/* Static .bss budgets (32B aligned, zero touches to 0x0F000000 osdover; sized to
 * coexist cleanly with 33^3 lut17.s5p + v_patch.s5p + neontst.s5p inside 380 KiB arena):
 *   32 KiB DMA-safe silence (> 2 * 0x3880 + 2048 = 30,976 B max focus ring DMA)
 *   80 KiB custom PCM pool (80 x 1 KiB blocks, ~0.93s total 44.1 kHz 16-bit mono)
 *   32 KiB WAV read staging buffer (strictly separate from live PCM pool) */
#define SFX_SILENCE_BYTES       (32u * 1024u)
#define SFX_POOL_BLOCKS         80u
#define SFX_POOL_BYTES          (SFX_POOL_BLOCKS * SFX_BLK_SIZE)
#define SFX_WAV_MAX_BYTES       (32u * 1024u)

typedef struct {
    uint32_t id;
    uint32_t addr;
    uint32_t addr2;
    uint32_t pad0;
    uint32_t pad1;
    uint32_t size;
    uint32_t cfg_ptr;
    uint32_t flags;
} S5SoundEntry;

typedef struct {
    uint16_t channels;
    uint16_t bits;
    uint32_t sample_rate;
    uint32_t data_off;
    uint32_t data_bytes;
} WavInfo;

typedef void (*audio_play_ex_fn)(uint32_t id, uint32_t arg);
typedef void (*power_off_fn)(void);

/* ============================================================================
 * Static Relocatable State (.bss — small stack, Zero-FPU, Zero-libc)
 * ============================================================================ */
static const S5CoreApi *s_api = 0;
static S5KvHandle       s_kv  = S5_KV_INVALID_HANDLE;

static S5HookId         s_hk_power_off   = S5_HOOK_INVALID_ID;
static power_off_fn     s_next_power_off = 0;

/* 32-byte aligned DMA-safe buffers strictly inside plugin arena */
static uint8_t s_silence_pcm[SFX_SILENCE_BYTES] __attribute__((aligned(32)));
static uint8_t s_pcm_pool[SFX_POOL_BYTES]       __attribute__((aligned(32)));
static uint8_t s_wav_stage[SFX_WAV_MAX_BYTES]   __attribute__((aligned(32)));

/* Stock snapshot & block allocator metadata */
static S5SoundEntry s_stock_tbl[SFX_SLOT_COUNT];
static uint8_t      s_stock_saved = 0u;
static uint8_t      s_blk_owner[SFX_POOL_BLOCKS]; /* 0xFF = free, 0..27 = slot id */
static uint32_t     s_slot_pcm_addr[SFX_SLOT_COUNT];
static uint32_t     s_slot_pcm_size[SFX_SLOT_COUNT];
static uint8_t      s_slot_has_custom[SFX_SLOT_COUNT];

/* User-configurable state (persisted via S5_UI_FLAG_PERSIST + KV) */
static int32_t      s_mute_focus = 0; /* 1 = DMA-safe mute focus beeps (slots 1, 2, 3) */
static int32_t      s_auto_load  = 0; /* 1 = auto-load custom WAVs from SD on boot */
static int32_t      s_sel_order  = 0; /* index into SLOT_ORDER (0..27) */

/* Common-first slot order (focus beeps & e-shutter first) */
static const uint8_t SLOT_ORDER[SFX_SLOT_COUNT] = {
    1u, 2u, 3u, 20u, 21u, 22u, 11u, 12u, 13u, 0u,
    14u, 15u, 16u, 17u, 18u, 19u, 24u, 8u, 10u, 9u,
    4u, 5u, 6u, 7u, 23u, 25u, 26u, 27u,
};

/* Labels strictly use GB2312 Level-1 Hanzi + ASCII (0 extra bytes in S5_DK.BIN font pack!) */
static const char *const SLOT_ENUM_LABELS[SFX_SLOT_COUNT] = {
    "01 对焦音1", "02 对焦音2", "03 对焦音3",
    "20 电快单1", "21 电快单2", "22 电快单3",
    "11 电快连1", "12 电快连2", "13 电快连3",
    "00 自拍音",
    "14 慢门开1", "15 慢门开2", "16 慢门开3",
    "17 慢门闭1", "18 慢门闭2", "19 慢门闭3",
    "24 定时音",  "08 短单音",  "10 双音尾",  "09 长单音",
    "04 警告音",  "05 状态长",  "06 录制音",  "07 长完成",
    "23 极短音",  "25 备用25",  "26 备用26",  "27 循环警",
};

/* ============================================================================
 * Pure-Integer Helpers (Zero-FPU, Zero-libgcc, Unaligned-Safe)
 * ============================================================================ */

static uint16_t rd_u16le(const uint8_t *p) {
    return (uint16_t)p[0] | ((uint16_t)p[1] << 8);
}

static uint32_t rd_u32le(const uint8_t *p) {
    return (uint32_t)p[0]
         | ((uint32_t)p[1] << 8)
         | ((uint32_t)p[2] << 16)
         | ((uint32_t)p[3] << 24);
}

static void mem_zero(void *dst, uint32_t n) {
    uint8_t *p = (uint8_t *)dst;
    for (uint32_t i = 0u; i < n; ++i) p[i] = 0u;
}

static void str_append(char *dst, uint32_t *pos, uint32_t cap, const char *s) {
    while (*s && *pos + 1u < cap) dst[(*pos)++] = *s++;
    if (*pos < cap) dst[*pos] = '\0';
}

static void str_append_u32(char *dst, uint32_t *pos, uint32_t cap, uint32_t v) {
    char tmp[12];
    uint32_t n = 0u;
    if (v == 0u) {
        if (*pos + 1u < cap) dst[(*pos)++] = '0';
        if (*pos < cap) dst[*pos] = '\0';
        return;
    }
    while (v > 0u && n < sizeof(tmp)) {
        tmp[n++] = (char)('0' + (v % 10u));
        v /= 10u;
    }
    while (n > 0u && *pos + 1u < cap)
        dst[(*pos)++] = tmp[--n];
    if (*pos < cap) dst[*pos] = '\0';
}

/* Pure bitwise (a * b) / d without __aeabi_uldivmod */
static uint32_t mul_div_u32(uint32_t a, uint32_t b, uint32_t d) {
    if (d == 0u) return 0u;
    uint64_t num = (uint64_t)a * (uint64_t)b;
    uint32_t q = 0u;
    uint64_t rem = 0u;
    for (int i = 63; i >= 0; --i) {
        rem = (rem << 1) | ((num >> (uint32_t)i) & 1u);
        if (rem >= (uint64_t)d) {
            rem -= (uint64_t)d;
            if (i < 32) q |= (1u << (uint32_t)i);
        }
    }
    return q;
}

static uint32_t selected_slot_id(void) {
    int32_t idx = s_sel_order;
    if (idx < 0 || idx >= (int32_t)SFX_SLOT_COUNT) idx = 0;
    return (uint32_t)SLOT_ORDER[idx];
}

static int is_focus_beep_slot(uint32_t slot) {
    return (slot >= 1u && slot <= 3u);
}

/* ============================================================================
 * Sound Table Access, DMA-Safe Mute & Pool Allocator
 * ============================================================================ */

static void sfx_clean_entry(uint32_t slot) {
    if (s_api && slot < SFX_SLOT_COUNT) {
        s_api->dcache_clean(VA_SOUND_TABLE + slot * (uint32_t)sizeof(S5SoundEntry),
                            (uint32_t)sizeof(S5SoundEntry));
    }
}

static void sfx_snapshot_stock(void) {
    if (s_stock_saved) return;
    const volatile S5SoundEntry *tbl = (const volatile S5SoundEntry *)(uintptr_t)VA_SOUND_TABLE;
    for (uint32_t i = 0u; i < SFX_SLOT_COUNT; ++i) {
        s_stock_tbl[i].id      = tbl[i].id;
        s_stock_tbl[i].addr    = tbl[i].addr;
        s_stock_tbl[i].addr2   = tbl[i].addr2;
        s_stock_tbl[i].pad0    = tbl[i].pad0;
        s_stock_tbl[i].pad1    = tbl[i].pad1;
        s_stock_tbl[i].size    = tbl[i].size;
        s_stock_tbl[i].cfg_ptr = tbl[i].cfg_ptr;
        s_stock_tbl[i].flags   = tbl[i].flags;
    }
    for (uint32_t b = 0u; b < SFX_POOL_BLOCKS; ++b)
        s_blk_owner[b] = 0xFFu;
    mem_zero(s_silence_pcm, SFX_SILENCE_BYTES);
    if (s_api) s_api->dcache_clean((uint32_t)(uintptr_t)s_silence_pcm, SFX_SILENCE_BYTES);
    s_stock_saved = 1u;
}

static void sfx_pool_free_slot(uint32_t slot) {
    for (uint32_t b = 0u; b < SFX_POOL_BLOCKS; ++b) {
        if (s_blk_owner[b] == (uint8_t)slot)
            s_blk_owner[b] = 0xFFu;
    }
    s_slot_has_custom[slot] = 0u;
    s_slot_pcm_addr[slot]   = 0u;
    s_slot_pcm_size[slot]   = 0u;
}

static uint32_t sfx_pool_used_blocks(void) {
    uint32_t n = 0u;
    for (uint32_t b = 0u; b < SFX_POOL_BLOCKS; ++b) {
        if (s_blk_owner[b] != 0xFFu) n++;
    }
    return n;
}

static uint32_t sfx_custom_count(void) {
    uint32_t n = 0u;
    for (uint32_t i = 0u; i < SFX_SLOT_COUNT; ++i) {
        if (s_slot_has_custom[i]) n++;
    }
    return n;
}

/* First-fit contiguous block allocator inside s_pcm_pool[] */
static uint8_t *sfx_pool_alloc(uint32_t slot, uint32_t total_bytes) {
    uint32_t need_blks = (total_bytes + SFX_BLK_SIZE - 1u) / SFX_BLK_SIZE;
    if (need_blks == 0u || need_blks > SFX_POOL_BLOCKS)
        return 0;

    /* Temporarily mark current slot's blocks free for in-place reuse if contiguous */
    uint32_t run = 0u;
    uint32_t start = 0u;
    for (uint32_t b = 0u; b < SFX_POOL_BLOCKS; ++b) {
        if (s_blk_owner[b] == 0xFFu || s_blk_owner[b] == (uint8_t)slot) {
            if (run == 0u) start = b;
            run++;
            if (run == need_blks) {
                sfx_pool_free_slot(slot);
                for (uint32_t k = 0u; k < need_blks; ++k)
                    s_blk_owner[start + k] = (uint8_t)slot;
                return &s_pcm_pool[start * SFX_BLK_SIZE];
            }
        } else {
            run = 0u;
        }
    }
    return 0;
}

/* Apply effective (custom / muted / stock) pointer & size for one slot */
static void sfx_sync_slot_hw(uint32_t slot) {
    if (!s_stock_saved || slot >= SFX_SLOT_COUNT) return;
    volatile S5SoundEntry *tbl = (volatile S5SoundEntry *)(uintptr_t)VA_SOUND_TABLE;
    uint32_t sil_va = (uint32_t)(uintptr_t)s_silence_pcm;

    if (s_mute_focus && is_focus_beep_slot(slot)) {
        /* DMA-Safe mute: valid 32B-aligned all-zero PCM + preserve non-zero stock length! */
        uint32_t keep_sz = s_stock_tbl[slot].size;
        if (keep_sz == 0u || keep_sz * 2u + SFX_TAIL_BYTES > SFX_SILENCE_BYTES)
            keep_sz = 0x3880u;
        tbl[slot].addr  = sil_va;
        tbl[slot].addr2 = (s_stock_tbl[slot].addr2 != 0u) ? sil_va : 0u;
        tbl[slot].size  = keep_sz;
    } else if (s_slot_has_custom[slot] && s_slot_pcm_addr[slot] != 0u && s_slot_pcm_size[slot] > 0u) {
        tbl[slot].addr  = s_slot_pcm_addr[slot];
        tbl[slot].addr2 = (s_stock_tbl[slot].addr2 != 0u) ? s_slot_pcm_addr[slot] : 0u;
        tbl[slot].size  = s_slot_pcm_size[slot];
    } else {
        tbl[slot].addr  = s_stock_tbl[slot].addr;
        tbl[slot].addr2 = s_stock_tbl[slot].addr2;
        tbl[slot].size  = s_stock_tbl[slot].size;
    }
    sfx_clean_entry(slot);
}

static void sfx_restore_all_stock_ram(void) {
    if (!s_stock_saved) return;
    volatile S5SoundEntry *tbl = (volatile S5SoundEntry *)(uintptr_t)VA_SOUND_TABLE;
    for (uint32_t i = 0u; i < SFX_SLOT_COUNT; ++i) {
        tbl[i].addr  = s_stock_tbl[i].addr;
        tbl[i].addr2 = s_stock_tbl[i].addr2;
        tbl[i].size  = s_stock_tbl[i].size;
        sfx_pool_free_slot(i);
    }
    if (s_api) {
        s_api->dcache_clean(VA_SOUND_TABLE, SFX_SLOT_COUNT * (uint32_t)sizeof(S5SoundEntry));
    }
}

/* ============================================================================
 * Pure-Integer RIFF/WAVE Parser & 16.16 Linear Resampler (44,100 Hz Mono s16le)
 * ============================================================================ */

static int parse_wav_header(const uint8_t *buf, uint32_t len, WavInfo *info) {
    mem_zero(info, (uint32_t)sizeof(*info));
    if (len < 44u) return -1;
    if (rd_u32le(buf + 0u) != 0x46464952u || /* "RIFF" */
        rd_u32le(buf + 8u) != 0x45564157u)   /* "WAVE" */
        return -2;

    uint32_t pos = 12u;
    int got_fmt = 0, got_data = 0;
    while (pos + 8u <= len) {
        uint32_t cid  = rd_u32le(buf + pos);
        uint32_t csz  = rd_u32le(buf + pos + 4u);
        uint32_t body = pos + 8u;
        if (cid == 0x20746D66u && csz >= 16u && body + 16u <= len) { /* "fmt " */
            uint16_t afmt   = rd_u16le(buf + body + 0u);
            info->channels  = rd_u16le(buf + body + 2u);
            info->sample_rate = rd_u32le(buf + body + 4u);
            info->bits      = rd_u16le(buf + body + 14u);
            if (afmt != 1u || info->bits != 16u ||
                (info->channels != 1u && info->channels != 2u) ||
                info->sample_rate < 8000u || info->sample_rate > 96000u)
                return -3;
            got_fmt = 1;
        } else if (cid == 0x61746164u) { /* "data" */
            info->data_off   = body;
            info->data_bytes = csz;
            got_data = 1;
            break;
        }
        uint32_t step = 8u + ((csz + 1u) & ~1u);
        if (step < 8u || pos + step <= pos) break;
        pos += step;
    }
    return (got_fmt && got_data && info->data_bytes >= 2u) ? 0 : -4;
}

static int16_t read_mono_sample(const uint8_t *pcm, uint32_t frame_idx, uint16_t ch) {
    if (ch == 1u)
        return (int16_t)rd_u16le(pcm + frame_idx * 2u);
    int32_t l = (int16_t)rd_u16le(pcm + frame_idx * 4u);
    int32_t r = (int16_t)rd_u16le(pcm + frame_idx * 4u + 2u);
    return (int16_t)((l + r) >> 1);
}

static int sfx_apply_wav_mem(uint32_t slot, const uint8_t *wav_data, uint32_t wav_len) {
    sfx_snapshot_stock();
    if (slot >= SFX_SLOT_COUNT || !wav_data || wav_len < 44u)
        return -1;

    WavInfo wi;
    if (parse_wav_header(wav_data, wav_len, &wi) != 0)
        return -2;
    if (wi.data_off >= wav_len)
        return -3;
    uint32_t avail = wav_len - wi.data_off;
    if (wi.data_bytes > avail)
        wi.data_bytes = avail;

    uint32_t frame_bytes = (uint32_t)wi.channels * 2u;
    uint32_t in_frames   = wi.data_bytes / frame_bytes;
    if (in_frames == 0u)
        return -4;

    uint32_t out_samples = mul_div_u32(in_frames, SFX_TARGET_RATE, wi.sample_rate);
    if (out_samples == 0u) out_samples = 1u;

    /* Clamp to max samples that fit in pool with mandatory 2 KiB silent DMA overrun tail */
    uint32_t max_samples = (SFX_POOL_BYTES - SFX_TAIL_BYTES) / 2u;
    if (out_samples > max_samples)
        out_samples = max_samples;

    uint32_t pcm_bytes  = out_samples * 2u;
    uint32_t need_bytes = pcm_bytes + SFX_TAIL_BYTES;
    uint8_t *dst_raw    = sfx_pool_alloc(slot, need_bytes);
    if (!dst_raw)
        return -5; /* Insufficient contiguous pool RAM */

    int16_t *dst = (int16_t *)(void *)dst_raw;
    const uint8_t *src = wav_data + wi.data_off;
    if (wi.sample_rate == SFX_TARGET_RATE) {
        for (uint32_t i = 0u; i < out_samples; ++i)
            dst[i] = read_mono_sample(src, i, wi.channels);
    } else {
        uint32_t step_fp = mul_div_u32(wi.sample_rate, 65536u, SFX_TARGET_RATE);
        uint32_t pos_fp  = 0u;
        for (uint32_t i = 0u; i < out_samples; ++i) {
            uint32_t f0   = pos_fp >> 16;
            uint32_t frac = pos_fp & 0xFFFFu;
            if (f0 >= in_frames) f0 = in_frames - 1u;
            uint32_t f1 = (f0 + 1u < in_frames) ? (f0 + 1u) : f0;
            int32_t s0  = read_mono_sample(src, f0, wi.channels);
            int32_t s1  = read_mono_sample(src, f1, wi.channels);
            dst[i] = (int16_t)(s0 + (((s1 - s0) * (int32_t)frac) >> 16));
            pos_fp += step_fp;
        }
    }

    /* Mandatory 2,048-byte zero silent tail to prevent DMA overrun crackle */
    mem_zero(dst_raw + pcm_bytes, SFX_TAIL_BYTES);
    uint32_t clean_span = ((need_bytes + SFX_BLK_SIZE - 1u) / SFX_BLK_SIZE) * SFX_BLK_SIZE;
    if (s_api)
        s_api->dcache_clean((uint32_t)(uintptr_t)dst_raw, clean_span);

    s_slot_pcm_addr[slot]   = (uint32_t)(uintptr_t)dst_raw;
    s_slot_pcm_size[slot]   = pcm_bytes;
    s_slot_has_custom[slot] = 1u;
    sfx_sync_slot_hw(slot);
    return 0;
}

/* Build strict FAT32 8.3 path: "<drv>:\SFX\<XX>.WAV" or "<drv>:\SFX\DEF.WAV" */
static int sfx_load_slot_sd(uint32_t slot, int allow_def_fallback) {
    if (!s_api || slot >= SFX_SLOT_COUNT) return -1;
    char path[20];
    uint32_t rd = 0u;

    /* 1. Try slot-specific A:\SFX\XX.WAV then B:\SFX\XX.WAV */
    for (uint32_t d = 0u; d < 2u; ++d) {
        path[0]  = (d == 0u) ? 'A' : 'B';
        path[1]  = ':';  path[2]  = '\\'; path[3]  = 'S';
        path[4]  = 'F';  path[5]  = 'X';  path[6]  = '\\';
        path[7]  = (char)('0' + (slot / 10u));
        path[8]  = (char)('0' + (slot % 10u));
        path[9]  = '.';  path[10] = 'W';  path[11] = 'A';
        path[12] = 'V';  path[13] = '\0';
        if (s_api->file_read_all(path, s_wav_stage, SFX_WAV_MAX_BYTES, &rd) == 0 && rd >= 44u)
            return sfx_apply_wav_mem(slot, s_wav_stage, rd);
    }

    /* 2. Optional fallback: A:\SFX\DEF.WAV then B:\SFX\DEF.WAV */
    if (allow_def_fallback) {
        for (uint32_t d = 0u; d < 2u; ++d) {
            path[0]  = (d == 0u) ? 'A' : 'B';
            path[1]  = ':';  path[2]  = '\\'; path[3]  = 'S';
            path[4]  = 'F';  path[5]  = 'X';  path[6]  = '\\';
            path[7]  = 'D';  path[8]  = 'E';  path[9]  = 'F';
            path[10] = '.';  path[11] = 'W';  path[12] = 'A';
            path[13] = 'V';  path[14] = '\0';
            if (s_api->file_read_all(path, s_wav_stage, SFX_WAV_MAX_BYTES, &rd) == 0 && rd >= 44u)
                return sfx_apply_wav_mem(slot, s_wav_stage, rd);
        }
    }
    return -10;
}

static uint32_t sfx_load_all_sd(void) {
    uint32_t loaded = 0u;
    for (uint32_t i = 0u; i < SFX_SLOT_COUNT; ++i) {
        if (sfx_load_slot_sd(i, 0) == 0)
            loaded++;
    }
    return loaded;
}

/* ============================================================================
 * Power-Off Warm-Reboot Hook (0x0644F9BE dram_sleep, pure RAM, zero SD I/O)
 * ============================================================================ */

static void hook_sfx_power_off(void) {
    sfx_restore_all_stock_ram();
    if (s_next_power_off)
        s_next_power_off();
}

/* ============================================================================
 * Declarative UI Callbacks
 * ============================================================================ */

static int32_t sfx_get_i32(void *ctx) {
    return *(int32_t *)ctx;
}

static void sfx_set_mute_focus(void *ctx, int32_t v) {
    *(int32_t *)ctx = v ? 1 : 0;
    for (uint32_t id = 1u; id <= 3u; ++id)
        sfx_sync_slot_hw(id);
    if (s_api) s_api->ui_invalidate();
}

static void sfx_set_auto_load(void *ctx, int32_t v) {
    int32_t nv = v ? 1 : 0;
    int32_t prev = *(int32_t *)ctx;
    *(int32_t *)ctx = nv;
    if (nv && !prev)
        (void)sfx_load_all_sd();
    if (s_api) s_api->ui_invalidate();
}

static void sfx_set_sel_slot(void *ctx, int32_t v) {
    if (v < 0) v = 0;
    if (v >= (int32_t)SFX_SLOT_COUNT) v = (int32_t)(SFX_SLOT_COUNT - 1u);
    *(int32_t *)ctx = v;
    if (s_api) s_api->ui_invalidate();
}

static void sfx_fmt_pool_status(void *ctx, char *buf, uint32_t max_len) {
    (void)ctx;
    uint32_t pos = 0u;
    if (max_len < 8u) return;
    buf[0] = '\0';
    str_append_u32(buf, &pos, max_len, sfx_custom_count());
    str_append(buf, &pos, max_len, "槽 ");
    str_append_u32(buf, &pos, max_len, sfx_pool_used_blocks());
    str_append(buf, &pos, max_len, "/");
    str_append_u32(buf, &pos, max_len, SFX_POOL_BLOCKS);
    str_append(buf, &pos, max_len, "KB");
}

static void sfx_fmt_slot_state(void *ctx, char *buf, uint32_t max_len) {
    (void)ctx;
    uint32_t pos = 0u;
    uint32_t slot = selected_slot_id();
    if (max_len < 8u) return;
    buf[0] = '\0';
    if (s_mute_focus && is_focus_beep_slot(slot)) {
        str_append(buf, &pos, max_len, "已静音(安全)");
    } else if (s_slot_has_custom[slot]) {
        str_append(buf, &pos, max_len, "自定义 ");
        str_append_u32(buf, &pos, max_len, (s_slot_pcm_size[slot] + 1023u) / 1024u);
        str_append(buf, &pos, max_len, "KB");
    } else {
        str_append(buf, &pos, max_len, "原厂 ");
        str_append_u32(buf, &pos, max_len, (s_stock_tbl[slot].size + 1023u) / 1024u);
        str_append(buf, &pos, max_len, "KB");
    }
}

static void sfx_act_load_all(void *ctx) {
    (void)ctx;
    uint32_t n = sfx_load_all_sd();
    if (s_api) {
        s_api->ui_invalidate();
        s_api->ui_toast(n > 0u ? "已加载卡内自定义提示音" : "未找到卡内提示音文件", 1600u);
    }
}

static void sfx_act_restore_all(void *ctx) {
    (void)ctx;
    s_mute_focus = 0;
    sfx_restore_all_stock_ram();
    if (s_api) {
        s_api->ui_mark_cfg_dirty();
        s_api->ui_invalidate();
        s_api->ui_toast("已恢复全部28槽原厂提示音", 1600u);
    }
}

static void sfx_act_load_cur(void *ctx) {
    (void)ctx;
    uint32_t slot = selected_slot_id();
    int rc = sfx_load_slot_sd(slot, 1);
    if (s_api) {
        s_api->ui_invalidate();
        if (rc == 0)
            s_api->ui_toast("当前槽位提示音已更新", 1500u);
        else if (rc == -5)
            s_api->ui_toast("提示音内存池空间不足", 1600u);
        else if (rc == -10)
            s_api->ui_toast("未找到对应WAV提示音文件", 1600u);
        else
            s_api->ui_toast("WAV格式不支持(仅16位PCM)", 1600u);
    }
}

static void sfx_act_preview_cur(void *ctx) {
    (void)ctx;
    uint32_t slot = selected_slot_id();
    audio_play_ex_fn play = (audio_play_ex_fn)(uintptr_t)(VA_AUDIO_PLAY_EX | 1u);
    play(slot, 0u);
    if (s_api)
        s_api->ui_toast("已触发当前槽位试听", 1200u);
}

static void sfx_act_restore_cur(void *ctx) {
    (void)ctx;
    uint32_t slot = selected_slot_id();
    sfx_pool_free_slot(slot);
    sfx_sync_slot_hw(slot);
    if (s_api) {
        s_api->ui_invalidate();
        s_api->ui_toast("当前槽位已恢复原厂提示音", 1500u);
    }
}

/* ============================================================================
 * Plugin Entry Point
 * ============================================================================ */

__attribute__((section(".text.s5_plugin_init")))
int s5_plugin_init(const S5CoreApi *api) {
    if (!api || api->abi_major != S5_PLUGIN_ABI_MAJOR)
        return -1;
    s_api = api;
    s_kv  = api->kv_open_self();

    /* 1. Snapshot stock 28-slot sound table & prepare 32 KiB zero silence buffer */
    sfx_snapshot_stock();

    /* 2. Hook 0x0644F9BE (dram_sleep) ahead of Core teardown to guarantee stock restore */
    if (s_api->hook_inline(VA_POWER_OFF_DRAM_SLEEP, (void *)hook_sfx_power_off,
                           &s_hk_power_off, (void **)&s_next_power_off) != S5_HOOK_OK) {
        s_api->log_str("[sfx] WARN: power_off hook failed\n");
        return -2;
    }

    /* 3. Register Luminol UI tab: "提示音" -> "对焦与全局" / "28槽管理" */
    S5UiHandle l1 = s_api->ui_add_l1_tab("提示音", FOURCC_SFX);
    if (l1 < 0) return -10;

    S5UiHandle l2_global = s_api->ui_add_l2_tab(l1, "对焦与全局");
    if (l2_global < 0) return -11;

    static const S5UiItemSpec global_items[5] = {
        {
            .plugin_fourcc = FOURCC_SFX, .item_id = 1u, .kind = S5_UI_TOGGLE,
            .flags = S5_UI_FLAG_PERSIST | S5_UI_FLAG_HIGHLIGHT_ON,
            .label = "对焦提示音静音",
            .ctx = &s_mute_focus, .get_val = sfx_get_i32, .set_val = sfx_set_mute_focus,
        },
        {
            .plugin_fourcc = FOURCC_SFX, .item_id = 2u, .kind = S5_UI_TOGGLE,
            .flags = S5_UI_FLAG_PERSIST | S5_UI_FLAG_HIGHLIGHT_ON,
            .label = "开机加载卡提示音",
            .ctx = &s_auto_load, .get_val = sfx_get_i32, .set_val = sfx_set_auto_load,
        },
        {
            .plugin_fourcc = FOURCC_SFX, .item_id = 3u, .kind = S5_UI_INFO,
            .flags = S5_UI_FLAG_HIGHLIGHT_ON,
            .label = "提示音内存占用",
            .format_val = sfx_fmt_pool_status,
        },
        {
            .plugin_fourcc = FOURCC_SFX, .item_id = 4u, .kind = S5_UI_ACTION,
            .label = "加载全部SD提示音",
            .on_action = sfx_act_load_all,
        },
        {
            .plugin_fourcc = FOURCC_SFX, .item_id = 5u, .kind = S5_UI_ACTION,
            .label = "恢复全部原厂音",
            .on_action = sfx_act_restore_all,
        },
    };
    for (uint32_t i = 0u; i < 5u; ++i) {
        if (s_api->ui_register_item(l2_global, &global_items[i]) < 0)
            return -12;
    }

    S5UiHandle l2_slots = s_api->ui_add_l2_tab(l1, "28槽管理");
    if (l2_slots < 0) return -20;

    static const S5UiItemSpec slot_items[5] = {
        {
            .plugin_fourcc = FOURCC_SFX, .item_id = 10u, .kind = S5_UI_ENUM,
            .flags = S5_UI_FLAG_HIGHLIGHT_ON,
            .label = "选择提示音槽位",
            .enum_labels = SLOT_ENUM_LABELS, .enum_count = SFX_SLOT_COUNT,
            .ctx = &s_sel_order, .get_val = sfx_get_i32, .set_val = sfx_set_sel_slot,
        },
        {
            .plugin_fourcc = FOURCC_SFX, .item_id = 11u, .kind = S5_UI_INFO,
            .flags = S5_UI_FLAG_HIGHLIGHT_ON,
            .label = "当前槽位状态",
            .format_val = sfx_fmt_slot_state,
        },
        {
            .plugin_fourcc = FOURCC_SFX, .item_id = 12u, .kind = S5_UI_ACTION,
            .label = "加载当前槽WAV",
            .on_action = sfx_act_load_cur,
        },
        {
            .plugin_fourcc = FOURCC_SFX, .item_id = 13u, .kind = S5_UI_ACTION,
            .label = "试听当前槽位",
            .on_action = sfx_act_preview_cur,
        },
        {
            .plugin_fourcc = FOURCC_SFX, .item_id = 14u, .kind = S5_UI_ACTION,
            .label = "恢复当前槽原厂",
            .on_action = sfx_act_restore_cur,
        },
    };
    for (uint32_t i = 0u; i < 5u; ++i) {
        if (s_api->ui_register_item(l2_slots, &slot_items[i]) < 0)
            return -21;
    }

    s_api->trace_push('S');
    s_api->log_str("[sfx] 28-slot custom SFX & DMA-safe focus mute ready\n");
    return 0;
}
