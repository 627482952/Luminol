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

static inline void s5_dsb_sy(void) {
#ifdef S5_HOST_TEST
    __sync_synchronize();
#else
    __asm__ volatile("dsb sy" ::: "memory");
#endif
}

static inline void s5_cpu_yield(void) {
#ifdef S5_HOST_TEST
    __sync_synchronize();
#else
    __asm__ volatile("yield" ::: "memory");
#endif
}

#ifndef S5_ATOMICS_DEFINED
#define S5_ATOMICS_DEFINED 1
static inline uint32_t s5_atomic_fetch_add_u32(volatile uint32_t *ptr, uint32_t val) {
#ifdef S5_HOST_TEST
    return __sync_fetch_and_add(ptr, val);
#else
    uint32_t old, tmp, st;
    __asm__ volatile(
        "1:\n\t"
        "ldrex %0, [%3]\n\t"
        "add   %1, %0, %4\n\t"
        "strex %2, %1, [%3]\n\t"
        "cmp   %2, #0\n\t"
        "bne   1b\n\t"
        : "=&r"(old), "=&r"(tmp), "=&r"(st)
        : "r"(ptr), "r"(val)
        : "cc", "memory");
    return old;
#endif
}

static inline void s5_atomic_or_u32(volatile uint32_t *ptr, uint32_t mask) {
#ifdef S5_HOST_TEST
    (void)__sync_fetch_and_or(ptr, mask);
#else
    uint32_t tmp, st;
    __asm__ volatile(
        "1:\n\t"
        "ldrex %0, [%2]\n\t"
        "orr   %0, %0, %3\n\t"
        "strex %1, %0, [%2]\n\t"
        "cmp   %1, #0\n\t"
        "bne   1b\n\t"
        : "=&r"(tmp), "=&r"(st)
        : "r"(ptr), "r"(mask)
        : "cc", "memory");
#endif
}

static inline void s5_atomic_and_not_u32(volatile uint32_t *ptr, uint32_t mask) {
#ifdef S5_HOST_TEST
    (void)__sync_fetch_and_and(ptr, ~mask);
#else
    uint32_t tmp, st;
    __asm__ volatile(
        "1:\n\t"
        "ldrex %0, [%2]\n\t"
        "bic   %0, %0, %3\n\t"
        "strex %1, %0, [%2]\n\t"
        "cmp   %1, #0\n\t"
        "bne   1b\n\t"
        : "=&r"(tmp), "=&r"(st)
        : "r"(ptr), "r"(mask)
        : "cc", "memory");
#endif
}
#endif /* S5_ATOMICS_DEFINED */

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
