#ifndef S5_SDK_H
#define S5_SDK_H

#include <stdint.h>
#include "s5_devkit_abi.h"
#include "s5_fw_api.h"
#include "s5_redlines.h"
#include "s5_hook.h"

#define S5_OK        (0)
#define S5_ERR_INVAL (-1)
#define S5_ERR_IO    (-5)

typedef enum {
    S5_KEY_NONE   = 0u,
    S5_KEY_UP     = 3u,
    S5_KEY_DOWN   = 4u,
    S5_KEY_LEFT   = 5u,
    S5_KEY_RIGHT  = 6u,
    S5_KEY_CENTER = 7u,
    S5_KEY_BACK   = 15u,
} s5_key_t;

void s5_dcache_clean(uint32_t addr, uint32_t bytes);
void s5_dcache_clean_inv(uint32_t addr, uint32_t bytes);
void s5_icache_sync_smp(uint32_t addr, uint32_t bytes);
void s5_yield_ms(uint32_t ms);

void s5_file_mkdir_parents(const char *path);
int s5_file_stream_open(const char *path, int create_dirs, uint32_t *out_fd);
int s5_file_stream_write(uint32_t fd, const void *data, uint32_t len);
uint32_t s5_file_stream_read(uint32_t fd, void *dst, uint32_t len);
void s5_file_stream_close(uint32_t fd);
int s5_file_write_all(const char *path, const void *data, uint32_t len);
int s5_file_read_chunk(const char *path, uint32_t offset, void *dst, uint32_t max_len,
                       uint32_t *out_read, uint32_t *out_eof);
int s5_file_read_all(const char *path, void *dst, uint32_t max_len, uint32_t *out_read);
int s5_file_validate_83(const char *path);
int s5_file_open(const char *path, uint32_t write_mode, uint32_t *out_fd);
int s5_file_read(uint32_t fd, void *dst, uint32_t len, uint32_t *out_read);
int s5_file_write(uint32_t fd, const void *src, uint32_t len, uint32_t *out_written);
int s5_file_close(uint32_t fd);

void s5_gfx_rect_rgba8(int32_t x, int32_t y, int32_t w, int32_t h,
                       uint8_t r, uint8_t g, uint8_t b, uint8_t a);

s5_key_t s5_decode_phys_key(const uint32_t *pkt);
void     s5_log_str(const char *msg);
uint32_t s5_log_read_linear(char *dst, uint32_t cap, uint32_t *out_seq);
uint32_t s5_crc32_update(uint32_t crc, const uint8_t *buf, uint32_t len);
uint32_t s5_crc32_fast(const uint8_t *buf, uint32_t len);

#endif /* S5_SDK_H */
