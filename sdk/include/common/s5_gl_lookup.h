#ifndef S5_GL_LOOKUP_H
#define S5_GL_LOOKUP_H

/* ============================================================================
 * DC-S5 (MC801 V2.90) Native EGL 1.4 / OpenGL ES 1.1 / OpenVG 1.1 DMP Symbol Table
 *
 * Verified directly in 03_program.bin @ 0x070D58E4..0x070D7A3C (125 entries of
 * `{const char *name, uint32_t thumb_fn}` covering egl*, gl*OES, and vg*DMP).
 * Header-only, zero Core .bss/.text cost, Zero-FPU, freestanding.
 * ============================================================================ */

#include <stdint.h>

#define S5_FW_GL_SYMTAB_START 0x070D58E4u
#define S5_FW_GL_SYMTAB_END   0x070D7A3Cu
#define S5_FW_PROG_VA_LO      0x06280000u
#define S5_FW_PROG_VA_HI      0x07267000u

typedef struct {
    uint32_t name_va;
    uint32_t fn_va;
} S5FwGlSymEntry;

static inline int s5_gl_streq(const char *a, const char *b) {
    if (!a || !b) return 0;
    while (*a && *b) {
        if (*a++ != *b++) return 0;
    }
    return (*a == '\0' && *b == '\0');
}

/* Resolve any native egl* / gl* / vg*DMP symbol by exact ASCII name.
 * Returns Thumb function pointer (bit 0 set) or 0 if not found. */
static inline uintptr_t s5_fw_gl_lookup(const char *name) {
    if (!name || !name[0]) return 0u;
    const volatile S5FwGlSymEntry *cur =
        (const volatile S5FwGlSymEntry *)(uintptr_t)S5_FW_GL_SYMTAB_START;
    const volatile S5FwGlSymEntry *end =
        (const volatile S5FwGlSymEntry *)(uintptr_t)S5_FW_GL_SYMTAB_END;
    for (; cur < end; ++cur) {
        uint32_t nva = cur->name_va;
        uint32_t fva = cur->fn_va;
        if (nva < S5_FW_PROG_VA_LO || nva >= S5_FW_PROG_VA_HI)
            continue;
        if (fva < S5_FW_PROG_VA_LO || fva >= S5_FW_PROG_VA_HI)
            continue;
        const char *sym = (const char *)(uintptr_t)nva;
        if (s5_gl_streq(sym, name))
            return (uintptr_t)(fva | 1u);
    }
    return 0u;
}

#endif /* S5_GL_LOOKUP_H */
