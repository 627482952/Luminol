#ifndef S5_COMMON_BITS_H
#define S5_COMMON_BITS_H

/* Header-only byte-order, MMIO/RAM volatile access, and barrier helpers.
 * Strict -mno-unaligned-access safe; compiles cleanly for both ARMv7-A and S5_HOST_TEST. */

#include <stdint.h>

static inline void s5_dmb_sy(void) {
#ifdef S5_HOST_TEST
    __sync_synchronize();
#else
    __asm__ volatile("dmb sy" ::: "memory");
#endif
}

static inline uint16_t s5_rd_u16le(const uint8_t *p) {
    return (uint16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}

static inline uint32_t s5_rd_u32le(const uint8_t *p) {
    return (uint32_t)p[0]
         | ((uint32_t)p[1] << 8)
         | ((uint32_t)p[2] << 16)
         | ((uint32_t)p[3] << 24);
}

static inline void s5_wr_u16le(uint8_t *p, uint16_t v) {
    p[0] = (uint8_t)(v & 0xFFu);
    p[1] = (uint8_t)((v >> 8) & 0xFFu);
}

static inline void s5_wr_u32le(uint8_t *p, uint32_t v) {
    p[0] = (uint8_t)(v & 0xFFu);
    p[1] = (uint8_t)((v >> 8) & 0xFFu);
    p[2] = (uint8_t)((v >> 16) & 0xFFu);
    p[3] = (uint8_t)((v >> 24) & 0xFFu);
}

static inline uint16_t s5_mmio_rd16(uint32_t va) {
    return *(const volatile uint16_t *)(uintptr_t)va;
}

static inline uint32_t s5_mmio_rd32(uint32_t va) {
    return *(const volatile uint32_t *)(uintptr_t)va;
}

static inline void s5_mmio_wr16(uint32_t va, uint16_t v) {
    *(volatile uint16_t *)(uintptr_t)va = v;
}

static inline void s5_mmio_wr32(uint32_t va, uint32_t v) {
    *(volatile uint32_t *)(uintptr_t)va = v;
}

#endif /* S5_COMMON_BITS_H */
