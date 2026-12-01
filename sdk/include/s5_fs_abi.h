#ifndef S5_FS_ABI_H
#define S5_FS_ABI_H

#include <stdint.h>

/* ============================================================================
 * Panasonic Lumix DC-S5 Native Directory Enumeration ABI (FAT32 + exFAT)
 *
 * Backed by stock firmware s5_fw_fs_find_first (0x065D3C72) and
 * s5_fw_fs_find_close (0x065D3D62). Works uniformly on <=32 GB FAT32 SDHC
 * and >=64 GB exFAT SDXC cards with 0 B .bss overhead (callback streaming).
 * ============================================================================ */

#define S5_DIR_ATTR_RDONLY  0x01u
#define S5_DIR_ATTR_HIDDEN  0x02u
#define S5_DIR_ATTR_SYSTEM  0x04u
#define S5_DIR_ATTR_VOLUME  0x08u
#define S5_DIR_ATTR_DIR     0x10u
#define S5_DIR_ATTR_ARCHIVE 0x20u

#define S5_DIR_NAME_MAX     64u

typedef struct {
    char     name[S5_DIR_NAME_MAX]; /* Entry basename (NUL-terminated; preserves >12-char exFAT names) */
    uint64_t size;                  /* File size in bytes (0 for directories) */
    uint32_t attr;                  /* Bitmask of S5_DIR_ATTR_* (S5_DIR_ATTR_DIR = 0x10) */
    uint16_t year;                  /* Modification timestamp */
    uint16_t month;
    uint16_t day;
    uint16_t hour;
    uint16_t minute;
    uint16_t second;
} S5DirEntry;

/* Invoked once per entry in the enumerated directory.
 * Return non-zero (1) to continue enumeration, or 0 to stop early.
 * NOTE: fs_io_lock is held during enumeration; do NOT call s5_file_* / s5_dir_list from inside cb. */
typedef int (*s5_dir_cb)(const S5DirEntry *entry, void *ctx);

#endif /* S5_FS_ABI_H */
