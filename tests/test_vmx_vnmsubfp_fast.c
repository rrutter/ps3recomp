/* vmx_vnmsubfp (the SSE/FMA fast path, runtime/ppu/ppu_vmx.h) against
 * vmx_vnmsubfp_ref, all four lanes bit for bit, with VSCR NJ off and on.
 *
 * The inputs are random words, words limited to a mid exponent range, exact
 * cancellations (b = a*c exactly, small significands: the result is an exact
 * zero, whose sign is the case the fast path used to send to the reference),
 * near cancellations, and +-0 operands. Build with FMA and SSE4.1:
 *
 *   cc -O2 -mfma -msse4.1 -Iruntime/ppu tests/test_vmx_vnmsubfp_fast.c -lm
 *   test_vmx_vnmsubfp_fast [count]     default 20 million vectors
 */
#include <stdio.h>
#include <stdint.h>
#include <string.h>
#include <math.h>
#include <stdlib.h>
#include "../runtime/ppu/ppu_vmx.h"

static uint64_t st = 0x9E3779B97F4A7C15ull;
static uint32_t rnd(void) { st ^= st << 13; st ^= st >> 7; st ^= st << 17; return (uint32_t)st; }
static float f(uint32_t u) { float x; memcpy(&x, &u, 4); return x; }
static uint32_t U(float x) { uint32_t u; memcpy(&u, &x, 4); return u; }

static void lane(uint32_t* a, uint32_t* b, uint32_t* c, long i)
{
    *a = rnd(); *b = rnd(); *c = rnd();
    switch (i % 6) {
    case 1: case 2:   /* mid range: the fast path's own territory */
        *a = (*a & 0x80FFFFFF) | ((0x60 + (rnd() % 0x40)) << 23);
        *b = (*b & 0x80FFFFFF) | ((0x60 + (rnd() % 0x40)) << 23);
        *c = (*c & 0x80FFFFFF) | ((0x60 + (rnd() % 0x40)) << 23);
        break;
    case 3: {         /* exact cancellation: 12-bit significands, b = a*c exactly */
        const float x = (float)(int)((rnd() & 0xFFF) + 1) * (rnd() & 1 ? -1.0f : 1.0f) / 64.0f;
        const float y = (float)(int)((rnd() & 0xFFF) + 1) * (rnd() & 1 ? -1.0f : 1.0f) / 64.0f;
        *a = U(x); *c = U(y); *b = U(x * y);
        break; }
    case 4:           /* near cancellation */
        *a = (*a & 0x80FFFFFF) | ((0x70 + (rnd() % 0x20)) << 23);
        *c = (*c & 0x80FFFFFF) | ((0x70 + (rnd() % 0x20)) << 23);
        *b = U(f(*a) * f(*c)) ^ (rnd() & 0xF);
        break;
    case 5:           /* +-0 operands */
        if (rnd() & 1) *a = rnd() & 0x80000000u;
        if (rnd() & 1) *b = rnd() & 0x80000000u;
        if (rnd() & 1) *c = rnd() & 0x80000000u;
        break;
    }
}

int main(int argc, char** argv)
{
    const long count = argc > 1 ? atol(argv[1]) : 20000000L;
    unsigned long long n = 0, bad = 0, zeros = 0;
    for (int nj = 0; nj < 2; nj++) {
        const uint32_t vscr = nj ? 0x00010000u : 0u;   /* NJ (non-Java) mode bit */
        for (long i = 0; i < count; i++) {
            uint8_t A[16], B[16], C[16], R1[16], R2[16];
            for (int k = 0; k < 4; k++) {
                uint32_t a, b, c; lane(&a, &b, &c, i * 4 + k);
                vmx_sw(A, k, a); vmx_sw(B, k, b); vmx_sw(C, k, c);
            }
            vmx_vnmsubfp(R1, A, B, C, vscr);
            vmx_vnmsubfp_ref(R2, A, B, C, vscr);
            n++;
            for (int k = 0; k < 4; k++) {
                const uint32_t r1 = vmx_w(R1, k), r2 = vmx_w(R2, k);
                if ((r2 & 0x7FFFFFFFu) == 0) zeros++;
                if (r1 != r2 && !(isnan(f(r1)) && isnan(f(r2)))) {
                    if (bad < 8) printf("nj=%d lane %d: a %08x b %08x c %08x: fast %08x ref %08x\n",
                                        nj, k, vmx_w(A, k), vmx_w(B, k), vmx_w(C, k), r1, r2);
                    bad++;
                }
            }
        }
    }
    printf("vnmsubfp fast vs ref: %llu vectors, %llu zero lanes, %llu lane mismatches -> %s\n",
           n, zeros, bad, bad ? "FAIL" : "PASS");
    return bad ? 1 : 0;
}
