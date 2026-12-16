/*
 * ps3recomp - the SPU reserved-line bitmap, for inline store paths
 *
 * Every guest store asks whether an SPU has reserved its 128-byte line
 * (spu_coherency.h). The PPU store paths test the bitmap here, inline, rather
 * than through a call into spu_coherency.c.
 *
 * g_spu_coh_bits is NULL until an SPU reserves its first line, so a title that
 * runs no SPU code pays one load and branch per store. It is one merged
 * definition per program (selectany / weak): a target that links the store
 * paths without spu_coherency.c, such as the PPU loader fixtures, sees NULL
 * and never a reserved line.
 */

#ifndef SPU_COH_BITMAP_H
#define SPU_COH_BITMAP_H

#include <stdint.h>

/* selectany (a COMDAT "any": one definition kept, every object sees the same
 * variable) under MSVC and MinGW. MinGW's weak definition is a PE weak external
 * whose default is a per-object `.weak.<name>.<object>` symbol; linking C++
 * objects that reach it through the .refptr indirection ended with the symbol
 * undefined. */
#if defined(_MSC_VER) || defined(__MINGW32__)
#  define SPU_COH_SHARED __declspec(selectany)
#else
#  define SPU_COH_SHARED __attribute__((weak))
#endif

#ifdef __cplusplus
extern "C" {
#endif

#define SPU_COH_LINE_SHIFT  7   /* 128-byte lines */

/* One bit per line over the 32-bit guest address space; spu_coherency.c
 * publishes it on the first reservation and only ever sets bits. */
SPU_COH_SHARED const unsigned char* g_spu_coh_bits = 0;

static inline int spu_coh_line_reserved(uint32_t addr)
{
    const unsigned char* bits = g_spu_coh_bits;
    if (!bits) return 0;
    const uint32_t line = addr >> SPU_COH_LINE_SHIFT;
    return (bits[line >> 3] >> (line & 7)) & 1;
}

/* Is any line of [ea, ea + size) reserved? The same answer as asking
 * spu_coh_line_reserved for each line of the span, read from the bitmap bytes
 * the span covers: 17 of them for a 16 KiB transfer, instead of 129 calls. A
 * DMA PUT asks twice (before and after its copy), and the FMOD mixer puts
 * about 190 buffers of 8-16 KiB per audio block. */
static inline int spu_coh_span_reserved(uint32_t ea, uint32_t size)
{
    const unsigned char* bits = g_spu_coh_bits;
    if (!bits || !size) return 0;
    const uint32_t l0 = ea >> SPU_COH_LINE_SHIFT;
    const uint32_t l1 = (ea + size - 1u) >> SPU_COH_LINE_SHIFT;
    if (l1 < l0) {   /* wraps the address space: line by line, as the callers walk it */
        const uint32_t a1 = (ea + size - 1u) & ~127u;
        for (uint32_t a = ea & ~127u; ; a += 128u) {
            if ((bits[(a >> SPU_COH_LINE_SHIFT) >> 3] >> ((a >> SPU_COH_LINE_SHIFT) & 7)) & 1) return 1;
            if (a == a1) return 0;
        }
    }
    const uint32_t b0 = l0 >> 3, b1 = l1 >> 3;
    const unsigned m0 = (0xFFu << (l0 & 7)) & 0xFFu;   /* lines l0.. of the first byte */
    const unsigned m1 = 0xFFu >> (7u - (l1 & 7));      /* lines ..l1 of the last byte */
    if (b0 == b1) return (bits[b0] & m0 & m1) != 0;
    if (bits[b0] & m0) return 1;
    for (uint32_t b = b0 + 1u; b < b1; b++)
        if (bits[b]) return 1;
    return (bits[b1] & m1) != 0;
}

#ifdef __cplusplus
}
#endif

#endif /* SPU_COH_BITMAP_H */
