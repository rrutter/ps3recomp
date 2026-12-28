/* fast_memcmp.h: a memory compare of our own (HS_MEMCMP, fast_memcmp.c).
 *
 * Why (PS5 flights 220 to 240, level 5-1): the console's library compare is slow (nearly all its samples lie on one
 * instruction) and costs about 1.1 ms a flip on the render thread, 0.3 on main and 2.6 over the job workers and helpers.
 *
 * Same answer as the C library's: 0 for equal, else the first differing byte of a minus that of b (as unsigned char).
 * Never reads outside [a, a+n) and [b, b+n): a tail shorter than a vector is read as the last full vector INSIDE the range,
 * overlapping bytes already found equal. Every answer is made from the bytes that were loaded and compared, never from a
 * second read: another thread may be writing one of the buffers (a reserved line). */
#ifndef PS3_FAST_MEMCMP_H
#define PS3_FAST_MEMCMP_H
#if defined(__x86_64__) || defined(_M_X64)
#include <stddef.h>
#include <stdint.h>
#include <immintrin.h>
#define PS3_FMC __attribute__((target("avx2"), always_inline)) static inline
PS3_FMC int ps3_fmc_v32(__m256i x, __m256i y, unsigned m)      /* m: the bytes that are equal, not all */
{
    unsigned char p[32], q[32]; const unsigned i = (unsigned)__builtin_ctz(~m);
    _mm256_storeu_si256((__m256i*)p, x); _mm256_storeu_si256((__m256i*)q, y);
    return (int)p[i] - (int)q[i];
}
PS3_FMC int ps3_fmc_u64(uint64_t x, uint64_t y)                /* x != y */
{
    const unsigned s = (unsigned)__builtin_ctzll(x ^ y) & ~7u;
    return (int)(x >> s & 255u) - (int)(y >> s & 255u);
}
__attribute__((target("avx2"))) static inline int ps3_memcmp_fast(const void* va, const void* vb, size_t n)
{
    const unsigned char *a = (const unsigned char*)va, *b = (const unsigned char*)vb;
#define PS3_FMC_32(o) do { const __m256i x = _mm256_loadu_si256((const __m256i*)(a + (o))), y = _mm256_loadu_si256((const __m256i*)(b + (o))); \
        const unsigned m = (unsigned)_mm256_movemask_epi8(_mm256_cmpeq_epi8(x, y)); if (m != 0xFFFFFFFFu) return ps3_fmc_v32(x, y, m); } while (0)
#define PS3_FMC_8(o) do { uint64_t x, y; __builtin_memcpy(&x, a + (o), 8); __builtin_memcpy(&y, b + (o), 8); if (x != y) return ps3_fmc_u64(x, y); } while (0)
#define PS3_FMC_4(o) do { uint32_t x, y; __builtin_memcpy(&x, a + (o), 4); __builtin_memcpy(&y, b + (o), 4); if (x != y) return ps3_fmc_u64(x, y); } while (0)
    if (n >= 32) {
        size_t i = 0;
        for (; n - i >= 128; i += 128) { PS3_FMC_32(i); PS3_FMC_32(i + 32); PS3_FMC_32(i + 64); PS3_FMC_32(i + 96); }
        for (; n - i >= 32; i += 32) PS3_FMC_32(i);
        if (i < n) PS3_FMC_32(n - 32);
        return 0;
    }
    if (n >= 8) {
        size_t i = 0;
        for (; n - i >= 8; i += 8) PS3_FMC_8(i);
        if (i < n) PS3_FMC_8(n - 8);
        return 0;
    }
    if (n >= 4) { PS3_FMC_4(0); if (n > 4) PS3_FMC_4(n - 4); return 0; }
    for (size_t i = 0; i < n; i++) { const int x = a[i], y = b[i]; if (x != y) return x - y; }
    return 0;
}
#endif
#endif
