#ifndef S5_DEVKIT_ABI_H
#define S5_DEVKIT_ABI_H

#include <stdint.h>

/* ============================================================================
 * Lumix DC-S5 (MC801 V2.9) Clean-Slate DevKit ABI v3
 * Built strictly on top of lumix-s5-safe-updater (47/48 partitions 0-byte diff!)
 *
 * Non-colliding 03_program.bin tail RWX cave map (0x070DC95C..0x07267000):
 *   0x070DD000..0x070F7FFF (108 KB) : Plugin Arena 2 (pre-gate 03_program tail cave, 100% 0xFF)
 *   0x070F8000..0x070F9FFF (  8 KB) : LOCKED — lumix-s5-safe-updater In-Camera Gate v2.1 (5,224 B)
 *   0x070FA000..0x070FBFFF (  8 KB) : Stage-1 Minimal Bootstrapper (ZERO hardcoded feature hooks!)
 *   0x070FC000..0x070FFFFF ( 16 KB) : S5BootstrapEnv (+0x0000), Spinlock (+0x0100), 2KB DMA (+0x0400)
 *   0x07100000..0x0713FFFF (256 KB) : Hot-pluggable SD module A:\S5_DK.BIN (~37KB payload + ~84KB bss, official FDL font)
 *   0x07140000..0x071BFFFF (512 KB) : Plugin Arena 1 (contiguous RWX reclaimed from 1MB Core slot tail)
 *   0x071C0000..0x071FFFFF (256 KB) : DevLink USB-C PTP RX staging buffer (exclusive, non-arena)
 *   0x07200000..0x07201FFF (  8 KB) : Reserved App/UI shared runtime state (unused, cleared at build)
 *   0x07202000..0x07203FFF (  8 KB) : S5BootGuard (+0x00) & 4KB diagnostic ring log (+0x40)
 *                                     (safely inside 03_program cave — avoids 20_osdover @ 0x0F000000!)
 *   0x07204000..0x07204FFF (  4 KB) : Low-VA Dynamic Hook Trampoline Pool (128 x 32B slots; engine caps at 64)
 *   0x07205000..0x07266FFF (392 KB) : Plugin Arena 0 primary (total 3-segment arena = 1,012 KB RWX)
 *
 * High-VA Dynamic Hook Trampoline Pool & Media Caves (07_postboot3.bin tail — 0 bytes patched in NAND!):
 *   0x879F7900..0x879FB8FF ( 16 KB) : High-VA Dynamic Hook Trampoline Pool (512 x 32B slots; engine caps at 64)
 *   0x079FC000..0x07D7BFFF (3.50MB) : SFX 28-slot 48 kHz PCM & silence pool (0x079FC000..0x07D7BFFF)
 *   0x07D7C000..0x07EE6FFF (1.42MB) : Official-menu RGB565 wallpaper pool (0x07D7C000..0x07EE6FFF)
 * ============================================================================ */

#define S5_SAFE_GATE_ADDR         0x070F8000u
#define S5_LOADER_CODE_ADDR       0x070FA000u
#define S5_BOOT_ENV_ADDR          0x070FC000u
#define S5_LOADER_LOCK_ADDR       0x070FC100u
#define S5_LOADER_DMA_BUF_ADDR    0x070FC400u
#define S5_LOADER_DMA_BUF_SIZE    2048u
#define S5_MOD_LOAD_ADDR          0x07100000u
#define S5_MOD_MAX_SIZE           0x00040000u  /* 256 KiB Core budget (0x07100000..0x0713FFFF) */
#define S5_APP_STATE_ADDR         0x07200000u
#define S5_BOOT_GUARD_ADDR        0x07202000u
#define S5_PERSIST_LOG_ADDR       0x07202040u
#define S5_LOW_TRAMP_POOL_ADDR    0x07204000u
#define S5_LOW_TRAMP_POOL_SIZE    0x00001000u
#define S5_HIGH_TRAMP_POOL_ADDR   0x879F7900u
#define S5_HIGH_TRAMP_POOL_SIZE   0x00004000u

#define S5_DK_HDR_MAGIC           0x4B443553u  /* "S5DK" */
#define S5_DK_ENV_MAGIC           0x334B4453u  /* "SDK3" */
#define S5_DK_ABI_MAJOR           3u
#define S5_DK_ABI_MINOR           0u
#define S5_BOOT_GUARD_MAGIC       0x47423553u  /* "S5BG" */
#define S5_BOOT_GUARD_MAX_FAILS   2u

#define S5_LOAD_OK                0u
#define S5_LOAD_ERR_NOT_FOUND     1u
#define S5_LOAD_ERR_BAD_HDR       2u
#define S5_LOAD_ERR_BAD_CRC       3u
#define S5_LOAD_ERR_IO            4u
#define S5_LOAD_ERR_SAFE_MODE     5u

typedef struct {
    uint32_t magic;            /* S5_BOOT_GUARD_MAGIC */
    uint32_t consecutive_fail; /* incremented before entry, cleared to 0 after entry returns 0 */
    uint32_t total_boots;
    uint32_t last_crc32;
} S5BootGuard;

/* Ultra-clean Stage-1 -> SD Module bootstrap environment (ZERO hardcoded app callbacks!) */
typedef struct {
    uint32_t magic;            /* +0x00: S5_DK_ENV_MAGIC ("SDK3") */
    uint16_t abi_major;        /* +0x04: 3 */
    uint16_t abi_minor;        /* +0x06: 0 */
    uint32_t struct_size;      /* +0x08: sizeof(S5BootstrapEnv) */
    uint8_t  loaded;           /* +0x0C: 1 once S5_DEVKIT.BIN init succeeded */
    uint8_t  safe_mode;        /* +0x0D: 1 if boot-loop breaker tripped -> stock only */
    uint8_t  load_err;         /* +0x0E: S5_LOAD_* */
    uint8_t  drive_idx;        /* +0x0F: 0='A', 1='B' */
    uint32_t probe_attempts;   /* +0x10: supports hot-insert retry */
    uint32_t mod_size;         /* +0x14 */
    uint32_t mod_crc32;        /* +0x18 */
    /* Low-level hardware primitives shared by Stage-1 loader */
    void     (*dcache_clean)(uint32_t addr, uint32_t bytes);
    void     (*dcache_clean_inv)(uint32_t addr, uint32_t bytes);
    void     (*icache_sync_smp)(uint32_t addr, uint32_t bytes);
    uint32_t (*crc32)(const uint8_t *buf, uint32_t len);
    void    *dma_bounce_buf;
    uint32_t dma_bounce_size;
} S5BootstrapEnv;

/* 32-byte binary header at offset 0 of A:\S5_DEVKIT.BIN / B:\S5_DEVKIT.BIN */
typedef struct {
    uint32_t magic;        /* S5_DK_HDR_MAGIC ("S5DK") */
    uint32_t abi_major;    /* S5_DK_ABI_MAJOR (3) */
    uint32_t load_addr;    /* must equal S5_MOD_LOAD_ADDR (0x07100000) */
    uint32_t entry_addr;   /* Thumb address (|1) of s5_devkit_main(volatile S5BootstrapEnv *env) */
    uint32_t payload_size; /* 4-byte padded bytes following this 32B header */
    uint32_t bss_size;     /* bytes to zero at load_addr + payload_size */
    uint32_t crc32;        /* IEEE 802.3 CRC32 over payload[0..payload_size) */
    uint32_t flags;        /* reserved, 0 */
} S5DevKitHeader;

typedef int (*s5_devkit_entry_fn)(volatile S5BootstrapEnv *env);

#endif /* S5_DEVKIT_ABI_H */
