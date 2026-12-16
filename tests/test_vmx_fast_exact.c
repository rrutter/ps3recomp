/* The SSE forms of runtime/ppu/ppu_vmx.h against their references, byte for byte:
 *   vperm, vsldoi (all 16 counts), lvsl, lvsr        against the *_ref byte loops
 *   vaddfp, vsubfp, vmaddfp, vnmsubfp, vrefp, vrsqrtefp  against *_ref, VSCR[NJ] off and on
 *
 * The float lanes are drawn with a heavy bias to what decides the fast path: zeros,
 * denormals, the smallest normals, infinities, NaNs (quiet, signalling, both signs),
 * huge values (overflow to infinity, 1/x denormal), exact and near cancellations.
 * The count of ops that left the fast path is printed, so a run shows both that the
 * fast path was taken and that the reference path was reached.
 *
 * Build with the flags of the code under test, for example (the PS5's):
 *   clang -O2 -march=znver2 -ffp-contract=off -Iruntime/ppu tests/test_vmx_fast_exact.c -lm
 *   test_vmx_fast_exact [million vectors per op, default 20]
 * Exit status 0 = no difference. */
#include <stdio.h>
#include <stdint.h>
#include <string.h>
#include <math.h>
#include <stdlib.h>

static unsigned long long g_slow;
#define VMX__SLOW_HOOK g_slow++
#include "../runtime/ppu/ppu_vmx.h"

#if defined(PPU_VMX_SCALAR) || !defined(__SSE4_1__) || defined(PPU_VMX_LEGACY) || defined(PPU_VMX_VERIFY)
#error build with SSE4.1 and without PPU_VMX_SCALAR / PPU_VMX_LEGACY / PPU_VMX_VERIFY: the fast forms are what is tested
#endif

static uint64_t st = 0x243F6A8885A308D3ull;
static uint64_t rnd64(void) { uint64_t z = (st += 0x9E3779B97F4A7C15ull);
    z = (z ^ (z >> 30)) * 0xBF58476D1CE4E5B9ull; z = (z ^ (z >> 27)) * 0x94D049BB133111EBull; return z ^ (z >> 31); }
static uint32_t rnd(void) { return (uint32_t)(rnd64() >> 16); }
static float F(uint32_t u) { float x; memcpy(&x, &u, 4); return x; }
static uint32_t U(float x) { uint32_t u; memcpy(&u, &x, 4); return u; }

static uint32_t lane(void)
{
    const uint32_t s = rnd() & 0x80000000u;
    switch (rnd() % 20) {
    case 0:  return s;                                              /* zero */
    case 1:  return s | (rnd() & 0x007FFFFFu);                      /* denormal (or zero) */
    case 2:  return s | 0x00000001u;                                /* smallest denormal */
    case 3:  return s | 0x007FFFFFu;                                /* largest denormal */
    case 4:  return s | 0x00800000u | (rnd() & 0xFu);               /* smallest normals */
    case 5:  return s | 0x7F800000u;                                /* infinity */
    case 6:  return s | 0x7F800001u | (rnd() & 0x007FFFFFu);        /* NaN, any payload */
    case 7:  return s | 0x7FC00000u;                                /* default QNaN, either sign */
    case 8:  return s | 0x7F000000u | (rnd() & 0x007FFFFFu);        /* huge: sums overflow, 1/x is denormal */
    case 9:  return s | 0x7F7FFFFFu;                                /* FLT_MAX */
    case 10: return s | ((0x01u + rnd() % 3) << 23) | (rnd() & 0x007FFFFFu);   /* just above denormal: differences go denormal */
    case 11: return s | 0x3F800000u;                                /* 1.0 */
    case 12: case 13: case 14: case 15:
             return s | ((0x60u + rnd() % 0x40u) << 23) | (rnd() & 0x007FFFFFu);   /* ordinary game values */
    default: return rnd();                                          /* any bits */
    }
}
static void put(uint8_t* v, int i, uint32_t x) { v[4 * i] = (uint8_t)(x >> 24); v[4 * i + 1] = (uint8_t)(x >> 16); v[4 * i + 2] = (uint8_t)(x >> 8); v[4 * i + 3] = (uint8_t)x; }
static uint32_t get(const uint8_t* v, int i) { return (uint32_t)v[4 * i] << 24 | (uint32_t)v[4 * i + 1] << 16 | (uint32_t)v[4 * i + 2] << 8 | v[4 * i + 3]; }

static unsigned long long bad;
static void report(const char* op, int nj, const uint8_t* a, const uint8_t* b, const uint8_t* c, const uint8_t* f, const uint8_t* w)
{
    if (++bad > 12) return;
    printf("MISMATCH %s nj=%d\n", op, nj);
    for (int i = 0; i < 4; i++)
        printf("  lane %d: a %08X b %08X c %08X  fast %08X ref %08X\n", i, a ? get(a, i) : 0, b ? get(b, i) : 0, c ? get(c, i) : 0, get(f, i), get(w, i));
}

/* related operands: cancellations and exact products, which random lanes almost never give */
static void relate(uint8_t* A, uint8_t* B, uint8_t* C, long n)
{
    for (int i = 0; i < 4; i++) {
        const uint32_t a = get(A, i), c = get(C, i);
        switch ((n + i) % 8) {
        case 0: put(B, i, a); break;                                     /* a - a, a + a */
        case 1: put(B, i, a ^ 0x80000000u); break;                       /* a + (-a) */
        case 2: put(B, i, a ^ (rnd() & 7u)); break;                      /* near cancellation */
        case 3: put(B, i, U(F(a) * F(c))); break;                        /* b = a*c rounded: fused a*c - b is tiny */
        case 4: put(B, i, U(F(a) * F(c)) ^ 0x80000000u); break;
        default: break;
        }
    }
}

int main(int argc, char** argv)
{
    const long count = (argc > 1 ? atol(argv[1]) : 20L) * 1000000L;
    uint8_t A[16], B[16], C[16], f[16], w[16];

    /* ---- byte moves ---- */
    unsigned long long n = 0;
    for (long i = 0; i < count; i++) {
        for (int k = 0; k < 16; k += 8) { uint64_t x = rnd64(); memcpy(A + k, &x, 8); x = rnd64(); memcpy(B + k, &x, 8); x = rnd64(); memcpy(C + k, &x, 8); }
        if (i % 4 == 1) for (int k = 0; k < 16; k++) C[k] &= 0x1F;
        vmx_vperm(f, A, B, C); vmx_vperm_ref(w, A, B, C);
        if (memcmp(f, w, 16)) report("vperm", 0, A, B, C, f, w);
        if (i % 3 == 0) {            /* the destination aliasing each source */
            uint8_t t[16], u[16];
            memcpy(t, A, 16); vmx_vperm(t, t, B, C); if (memcmp(t, w, 16)) report("vperm d=a", 0, A, B, C, t, w);
            memcpy(t, B, 16); vmx_vperm(t, A, t, C); if (memcmp(t, w, 16)) report("vperm d=b", 0, A, B, C, t, w);
            memcpy(t, C, 16); vmx_vperm(t, A, B, t); if (memcmp(t, w, 16)) report("vperm d=c", 0, A, B, C, t, w);
            memcpy(t, A, 16); vmx_vperm_ref(u, A, A, A); vmx_vperm(t, t, t, t); if (memcmp(t, u, 16)) report("vperm d=a=b=c", 0, A, A, A, t, u);
        }
        n++;
#define SL(sh) case sh: vmx_vsldoi(f, A, B, sh); break;
        const int sh = (int)(i & 15);
        switch (sh) { SL(0) SL(1) SL(2) SL(3) SL(4) SL(5) SL(6) SL(7) SL(8) SL(9) SL(10) SL(11) SL(12) SL(13) SL(14) SL(15) }
        vmx_vsldoi_ref(w, A, B, (unsigned)sh);
        if (memcmp(f, w, 16)) report("vsldoi", sh, A, B, 0, f, w);
        { uint8_t t[16]; memcpy(t, A, 16);          /* d = a = b, the commonest lifted form (a rotate) */
          switch (sh) {
#undef SL
#define SL(sh) case sh: vmx_vsldoi(t, t, t, sh); break;
          SL(0) SL(1) SL(2) SL(3) SL(4) SL(5) SL(6) SL(7) SL(8) SL(9) SL(10) SL(11) SL(12) SL(13) SL(14) SL(15) }
          vmx_vsldoi_ref(w, A, A, (unsigned)sh);
          if (memcmp(t, w, 16)) report("vsldoi d=a=b", sh, A, A, 0, t, w); }
    }
    for (uint64_t ea = 0; ea < 4096; ea++) {
        const uint64_t e = ea < 2048 ? ea : rnd64();
        vmx_lvsl(f, e); vmx_lvsl_ref(w, e); if (memcmp(f, w, 16)) report("lvsl", (int)(e & 15), 0, 0, 0, f, w);
        vmx_lvsr(f, e); vmx_lvsr_ref(w, e); if (memcmp(f, w, 16)) report("lvsr", (int)(e & 15), 0, 0, 0, f, w);
    }
    printf("moves: vperm %llu (+ aliased), vsldoi %llu (16 counts, + aliased), lvsl/lvsr 4096 each: %llu mismatches\n", n, n, bad);

    /* ---- floats ---- */
    static const char* const names[6] = { "vaddfp", "vsubfp", "vmaddfp", "vnmsubfp", "vrefp", "vrsqrtefp" };
    for (int op = 0; op < 6; op++) {
        unsigned long long slow0 = g_slow, ops = 0, bad0 = bad;
        for (int nj = 0; nj < 2; nj++) {
            const uint32_t vscr = nj ? VMX_NJ : 0u;
            for (long i = 0; i < count; i++) {
                for (int k = 0; k < 4; k++) { put(A, k, lane()); put(B, k, lane()); put(C, k, lane()); }
                if (i % 3 == 0) relate(A, B, C, i);
                if (i % 5 == 0)      /* an all-ordinary vector: the fast path's own territory */
                    for (int k = 0; k < 4; k++) {
                        put(A, k, (rnd() & 0x807FFFFFu) | ((0x70u + rnd() % 0x20u) << 23));
                        put(B, k, (rnd() & 0x807FFFFFu) | ((0x70u + rnd() % 0x20u) << 23));
                        put(C, k, (rnd() & 0x807FFFFFu) | ((0x70u + rnd() % 0x20u) << 23));
                    }
                if (i % 5 == 1)      /* no denormal and no NaN going in, but zeros, infinities and huge values:
                                      * what the lean test newly keeps on the fast path (inf in, inf or zero out) */
                    for (int k = 0; k < 4; k++) {
                        uint8_t* const V[3] = { A, B, C };
                        for (int v = 0; v < 3; v++) {
                            const uint32_t s = rnd() & 0x80000000u;
                            uint32_t x;
                            switch (rnd() % 8) {
                            case 0: x = s; break;
                            case 1: x = s | 0x7F800000u; break;
                            case 2: x = s | 0x7F000000u | (rnd() & 0x007FFFFFu); break;
                            case 3: x = s | 0x7F7FFFFFu; break;
                            case 4: x = s | 0x00800000u | (rnd() & 0x007FFFFFu); break;
                            default: x = s | ((0x70u + rnd() % 0x20u) << 23) | (rnd() & 0x007FFFFFu); break;
                            }
                            if ((op == 5) && (rnd() & 3)) x &= 0x7FFFFFFFu;   /* rsqrt: mostly non-negative */
                            put(V[v], k, x);
                        }
                    }
                switch (op) {
                case 0: vmx_vaddfp(f, A, B, vscr); vmx_vaddfp_ref(w, A, B, vscr); break;
                case 1: vmx_vsubfp(f, A, B, vscr); vmx_vsubfp_ref(w, A, B, vscr); break;
                case 2: vmx_vmaddfp(f, A, B, C, vscr); vmx_vmaddfp_ref(w, A, B, C, vscr); break;
                case 3: vmx_vnmsubfp(f, A, B, C, vscr); vmx_vnmsubfp_ref(w, A, B, C, vscr); break;
                case 4: vmx_vrefp(f, B, vscr); vmx_vrefp_ref(w, B, vscr); break;
                default: vmx_vrsqrtefp(f, B, vscr); vmx_vrsqrtefp_ref(w, B, vscr); break;
                }
                ops++;
                if (memcmp(f, w, 16)) report(names[op], nj, A, B, op == 2 || op == 3 ? C : 0, f, w);
            }
        }
        printf("%-9s %llu vectors (NJ off and on): fast path %llu, reference path %llu, mismatches %llu\n",
               names[op], ops, ops - (g_slow - slow0), g_slow - slow0, bad - bad0);
    }
#if !defined(__FMA__)
    printf("note: built without FMA, so vmaddfp / vnmsubfp have no fast path in this build\n");
#endif
    printf(bad ? "FAILED: %llu mismatches\n" : "ok: 0 mismatches\n", bad);
    return bad ? 1 : 0;
}
