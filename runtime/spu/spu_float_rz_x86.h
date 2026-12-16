/* SPU single precision on x86 with the host's own round toward zero (MXCSR), the x86 form of
 * the arm64 SPU_FLOAT_RZ path (spu_helpers.h, spu__rz_fa). Included by the AVX2 and SSE4.1
 * float blocks of spu_helpers.h; their fa/fs/fm/fma/fms/fnms take this path when the thread
 * runs with SPU_MXCSR_RZ, which spu_float_mode_enter (spu_channels.c) sets around the runs
 * of the images named in SPU_FLOAT_RZ_IMAGES (or of every image, SPU_FLOAT_RZ=1).
 *
 * With RZ + flush-to-zero + denormals-are-zero, one native single op per vector rounds like
 * the SPU: a product of singles and a fused multiply-add (FMA3) are rounded once, toward zero;
 * a denormal operand reads as zero. What is left of the exact emulation is the range check (a
 * lane whose result reaches FLT_MAX, Inf or NaN -- extended-range operands, overflow -- is
 * redone exactly, one by one) and the +0 rule (a result of biased exponent 0 is +0; a zero
 * product is +0, or the addend for fma). The same rules as the arm64 path.
 *
 * The common case costs the op, the range test and one compare for the +0 rule: with FTZ and
 * DAZ a native result of biased exponent 0 can only be +0 or -0, a zero or denormal operand
 * multiplies as zero, and an fma's zero or denormal addend adds as zero, so a product of
 * finite operands needs no operand tests at all. The zero-product rule only differs from the
 * native op where the other operand, or the addend, has exponent 255 (Inf/NaN patterns, big
 * finite numbers to an SPU) or the addend passes through at FLT_MAX; all of those fail the
 * range test, and only then are the operand tests made (SPU_XRZ_OLD=1 at build time: the
 * earlier form, operand tests on every op).
 *
 * SPU_FLOAT_RZ_VERIFY=1: every lane is also computed by the integer reference (spu__fa_lane
 * etc.) and mismatches are counted and reported ([spu-rz] lines). */
#ifndef SPU_FLOAT_RZ_X86_H
#define SPU_FLOAT_RZ_X86_H
#include <immintrin.h>
#include <stdio.h>
#include <stdlib.h>

#define SPU_MXCSR_RZ 0xFFC0u   /* exceptions masked (0x1F80) | RZ (0x6000) | FTZ (0x8000) | DAZ (0x0040) */
#define SPU__XRZ_INLINE static inline __attribute__((always_inline))
#define SPU__XRZ_SLOW   static __attribute__((noinline, cold, unused))

/* Only sources built with -DSPU_FLOAT_RZ_IMAGE (an image chosen for it, e.g. through the port's
 * HS_SPU_IMAGE_OPTS) carry the gate: everything else pays nothing, not even the mode read. */
#if defined(__FMA__) && defined(SPU_FLOAT_RZ_IMAGE) && !defined(SPU_FAST_FLOAT_ONLY)
/* Is this thread in the SPU mode? The mode only changes outside generated code, so one read
 * serves a whole function. It is a const function, not an inline asm, so that the compiler
 * does keep one result for the function and lifts the read out of loops: an asm statement is
 * run again for every float op of a loop, and stmxcsr is slow on AMD Zen (about 15 cycles on
 * the Zen 2 of the PS5: on HS flight 86, 17% of the FMOD mixer thread's samples sat right
 * behind one, 73% of those of its dot-product loop). Not for a function that changes the
 * mode itself between two float ops. */
#if defined(SPU_FLOAT_RZ_ALWAYS)
/* A source that only ever runs in the SPU mode (a job module the job runner enters the mode
 * for, WWSJOB_RZ_MODS): no mode read, and neither the native-float nor the emulated forms
 * are built into it. */
#define spu__xrz_on() 1
#else
static __attribute__((const, noinline, unused)) int spu__xrz_on(void) {
    unsigned v;
    __asm__ volatile("stmxcsr %0" : "=m"(v));
    return (v & ~0x3Fu) == SPU_MXCSR_RZ;
}
#endif
#if defined(_WIN32)
#  define SPU_XRZ_SHARED __declspec(selectany)
#else
#  define SPU_XRZ_SHARED __attribute__((weak))
#endif
SPU_XRZ_SHARED int g_spu_rz_verify = -1;
SPU_XRZ_SHARED unsigned long long g_spu_rz_ops, g_spu_rz_bad;
SPU__XRZ_SLOW int spu__xrz_verify_init(void) {
    const char* e = getenv("SPU_FLOAT_RZ_VERIFY");
    g_spu_rz_verify = (e && e[0] == '1') ? 1 : 0;
    if (g_spu_rz_verify) fprintf(stderr, "[spu-rz] SPU_FLOAT_RZ_VERIFY: every native float op checked\n");
    return g_spu_rz_verify;
}
SPU__XRZ_INLINE int spu__xrz_verify(void) {
    int v = g_spu_rz_verify;
    if (__builtin_expect(v < 0, 0)) v = spu__xrz_verify_init();
    return v;
}
/* kind 0 fa, 1 fm, 2 fma */
SPU__XRZ_SLOW void spu__xrz_check(int kind, __m128i r, __m128i a, __m128i b, __m128i c, uint32_t n1, uint32_t n2) {
    uint32_t R[4], A[4], B[4], C[4];
    _mm_storeu_si128((__m128i*)R, r); _mm_storeu_si128((__m128i*)A, a);
    _mm_storeu_si128((__m128i*)B, b); _mm_storeu_si128((__m128i*)C, c);
    for (int i = 0; i < 4; i++) {
        const uint32_t ref = kind == 0 ? spu__fa_lane(A[i], B[i] ^ n1)
                           : kind == 1 ? spu__fm_lane(A[i], B[i])
                           : spu__fma_lane(A[i], B[i], C[i], n1, n2);
        const unsigned long long n = __atomic_add_fetch(&g_spu_rz_ops, 1, __ATOMIC_RELAXED);
        if (ref != R[i]) {
            const unsigned long long k = __atomic_add_fetch(&g_spu_rz_bad, 1, __ATOMIC_RELAXED);
            if (k <= 16)
                fprintf(stderr, "[spu-rz] MISMATCH %s a=%08X b=%08X c=%08X neg=%X/%X: native %08X exact %08X\n",
                        kind == 0 ? "fa" : kind == 1 ? "fm" : "fma", A[i], B[i], C[i], n1, n2, R[i], ref);
        }
        if ((n & ((1ull << 26) - 1)) == 0)
            fprintf(stderr, "[spu-rz] verify: %llu lanes checked, %llu mismatched\n", n,
                    (unsigned long long)__atomic_load_n(&g_spu_rz_bad, __ATOMIC_RELAXED));
    }
}
/* all-ones in the lanes the SPU reads as zero (biased exponent 0) */
SPU__XRZ_INLINE __m128i spu__xrz_z(__m128i x) {
    return _mm_cmpeq_epi32(_mm_and_si128(x, _mm_set1_epi32(0x7F800000)), _mm_setzero_si128());
}
/* r with every word of biased exponent 0 (zero, flushed) made +0 */
SPU__XRZ_INLINE __m128i spu__xrz_flush(__m128i r) { return _mm_andnot_si128(spu__xrz_z(r), r); }
/* The same for a native result under FTZ + DAZ, where such a word is +0 or -0 (a NaN lane
 * compares unequal and stays, as above). */
SPU__XRZ_INLINE __m128i spu__xrz_flush_res(__m128 r) {
    return _mm_castps_si128(_mm_andnot_ps(_mm_cmpeq_ps(r, _mm_setzero_ps()), r));
}
/* the lanes a native result stands for: magnitude below FLT_MAX (Inf and NaN fail) */
SPU__XRZ_INLINE __m128i spu__xrz_inrange(__m128 r) {
    const __m128 a = _mm_andnot_ps(_mm_set1_ps(-0.0f), r);
    return _mm_castps_si128(_mm_cmplt_ps(a, _mm_set1_ps(0x1.fffffep127f)));
}
SPU__XRZ_INLINE int spu__xrz_all4(__m128i m) { return _mm_movemask_ps(_mm_castsi128_ps(m)) == 0xF; }
SPU__XRZ_INLINE __m128i spu__xrz_ld(u128 a) { return _mm_loadu_si128((const __m128i*)a._u32); }
SPU__XRZ_INLINE u128 spu__xrz_st(__m128i v) { u128 r; _mm_storeu_si128((__m128i*)r._u32, v); return r; }
SPU__XRZ_SLOW __m128i spu__xrz_fa_fix(__m128i r, __m128i ok, __m128i a, __m128i b, uint32_t negb) {
    uint32_t R[4], A[4], B[4]; const int m = _mm_movemask_ps(_mm_castsi128_ps(ok));
    _mm_storeu_si128((__m128i*)R, r); _mm_storeu_si128((__m128i*)A, a); _mm_storeu_si128((__m128i*)B, b);
    for (int i = 0; i < 4; i++) if (!(m >> i & 1)) R[i] = spu__fa_lane(A[i], B[i] ^ negb);
    return _mm_loadu_si128((const __m128i*)R);
}
SPU__XRZ_SLOW __m128i spu__xrz_fm_fix(__m128i r, __m128i ok, __m128i a, __m128i b) {
    uint32_t R[4], A[4], B[4]; const int m = _mm_movemask_ps(_mm_castsi128_ps(ok));
    _mm_storeu_si128((__m128i*)R, r); _mm_storeu_si128((__m128i*)A, a); _mm_storeu_si128((__m128i*)B, b);
    for (int i = 0; i < 4; i++) if (!(m >> i & 1)) R[i] = spu__fm_lane(A[i], B[i]);
    return _mm_loadu_si128((const __m128i*)R);
}
SPU__XRZ_SLOW __m128i spu__xrz_fma_fix(__m128i r, __m128i ok, __m128i a, __m128i b, __m128i c,
                                       uint32_t negp, uint32_t negc) {
    uint32_t R[4], A[4], B[4], C[4]; const int m = _mm_movemask_ps(_mm_castsi128_ps(ok));
    _mm_storeu_si128((__m128i*)R, r); _mm_storeu_si128((__m128i*)A, a);
    _mm_storeu_si128((__m128i*)B, b); _mm_storeu_si128((__m128i*)C, c);
    for (int i = 0; i < 4; i++) if (!(m >> i & 1)) R[i] = spu__fma_lane(A[i], B[i], C[i], negp, negc);
    return _mm_loadu_si128((const __m128i*)R);
}
/* The empty asm on an operand keeps the compiler from folding the op at build time (in the
 * default rounding mode) when both operands happen to be constants. */
SPU__XRZ_INLINE u128 spu__xrz_fa(u128 a, u128 b, uint32_t negb) {
    const __m128i x = spu__xrz_ld(a), yb = spu__xrz_ld(b), y = _mm_xor_si128(yb, _mm_set1_epi32((int)negb));
    __m128 fx = _mm_castsi128_ps(x);
    __asm__("" : "+x"(fx));
    const __m128 s = _mm_add_ps(fx, _mm_castsi128_ps(y));
    const __m128i ok = spu__xrz_inrange(s);
#ifdef SPU_XRZ_OLD
    __m128i r = spu__xrz_flush(_mm_castps_si128(s));
#else
    __m128i r = spu__xrz_flush_res(s);
#endif
    if (!spu__xrz_all4(ok)) r = spu__xrz_fa_fix(r, ok, x, yb, negb);
    if (__builtin_expect(spu__xrz_verify(), 0)) spu__xrz_check(0, r, x, yb, yb, negb, 0);
    return spu__xrz_st(r);
}
SPU__XRZ_INLINE u128 spu__xrz_fm(u128 a, u128 b) {
    const __m128i x = spu__xrz_ld(a), y = spu__xrz_ld(b);
    __m128 fx = _mm_castsi128_ps(x);
    __asm__("" : "+x"(fx));
    const __m128 s = _mm_mul_ps(fx, _mm_castsi128_ps(y));
#ifdef SPU_XRZ_OLD
    const __m128i zp = _mm_or_si128(spu__xrz_z(x), spu__xrz_z(y));          /* zero product */
    const __m128i ok = _mm_or_si128(spu__xrz_inrange(s), zp);
    __m128i r = _mm_andnot_si128(zp, spu__xrz_flush(_mm_castps_si128(s)));
    if (!spu__xrz_all4(ok)) r = spu__xrz_fm_fix(r, ok, x, y);
#else
    __m128i ok = spu__xrz_inrange(s);
    __m128i r = spu__xrz_flush_res(s);         /* a zero product is +0 or -0 here: +0 */
    if (__builtin_expect(!spu__xrz_all4(ok), 0)) {
        const __m128i zp = _mm_or_si128(spu__xrz_z(x), spu__xrz_z(y));      /* zero product */
        ok = _mm_or_si128(ok, zp);
        r = _mm_andnot_si128(zp, r);
        if (!spu__xrz_all4(ok)) r = spu__xrz_fm_fix(r, ok, x, y);
    }
#endif
    if (__builtin_expect(spu__xrz_verify(), 0)) spu__xrz_check(1, r, x, y, y, 0, 0);
    return spu__xrz_st(r);
}
SPU__XRZ_INLINE u128 spu__xrz_fma(u128 a, u128 b, u128 c, uint32_t negp, uint32_t negc) {
    const __m128i xa = spu__xrz_ld(a), y = spu__xrz_ld(b), zc = spu__xrz_ld(c);
    __m128 fx = _mm_castsi128_ps(_mm_xor_si128(xa, _mm_set1_epi32((int)negp)));
    __asm__("" : "+x"(fx));
#ifdef SPU_XRZ_OLD
    const __m128i zp = _mm_or_si128(spu__xrz_z(xa), spu__xrz_z(y));         /* zero product */
    const __m128i zi = _mm_andnot_si128(spu__xrz_z(zc), _mm_xor_si128(zc, _mm_set1_epi32((int)negc)));  /* zero: +0 */
    const __m128 s = _mm_fmadd_ps(fx, _mm_castsi128_ps(y), _mm_castsi128_ps(zi));
    const __m128i ok = _mm_or_si128(spu__xrz_inrange(s), zp);
    __m128i r = _mm_blendv_epi8(spu__xrz_flush(_mm_castps_si128(s)), zi, zp);
    if (!spu__xrz_all4(ok)) r = spu__xrz_fma_fix(r, ok, xa, y, zc, negp, negc);
#else
    /* The addend as it stands: a zero or denormal one adds as zero whatever its sign (the sum
     * is then the product, or a zero the +0 rule covers), and a zero product leaves the addend. */
    const __m128i ci = _mm_xor_si128(zc, _mm_set1_epi32((int)negc));
    const __m128 s = _mm_fmadd_ps(fx, _mm_castsi128_ps(y), _mm_castsi128_ps(ci));
    __m128i ok = spu__xrz_inrange(s);
    __m128i r = spu__xrz_flush_res(s);
    if (__builtin_expect(!spu__xrz_all4(ok), 0)) {
        const __m128i zp = _mm_or_si128(spu__xrz_z(xa), spu__xrz_z(y));     /* zero product */
        const __m128i zi = _mm_andnot_si128(spu__xrz_z(zc), ci);            /* zero: +0 */
        ok = _mm_or_si128(ok, zp);
        r = _mm_blendv_epi8(r, zi, zp);
        if (!spu__xrz_all4(ok)) r = spu__xrz_fma_fix(r, ok, xa, y, zc, negp, negc);
    }
#endif
    if (__builtin_expect(spu__xrz_verify(), 0)) spu__xrz_check(2, r, xa, y, zc, negp, negc);
    return spu__xrz_st(r);
}
#define SPU__XRZ_GATE_FA(a, b, negb)          if (spu__xrz_on()) return spu__xrz_fa(a, b, negb)
#define SPU__XRZ_GATE_FM(a, b)                if (spu__xrz_on()) return spu__xrz_fm(a, b)
#define SPU__XRZ_GATE_FMA(a, b, c, np, nc)    if (spu__xrz_on()) return spu__xrz_fma(a, b, c, np, nc)
#else   /* not an RZ image, or no FMA3: the exact forms only */
#define SPU__XRZ_GATE_FA(a, b, negb)          ((void)0)
#define SPU__XRZ_GATE_FM(a, b)                ((void)0)
#define SPU__XRZ_GATE_FMA(a, b, c, np, nc)    ((void)0)
#endif
#endif /* SPU_FLOAT_RZ_X86_H */
