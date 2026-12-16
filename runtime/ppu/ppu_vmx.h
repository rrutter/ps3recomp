/* ppu_vmx.h -- exact VMX (AltiVec) semantics for lifted PPU code.
 *
 * Vector registers are held big-endian (byte 0 = the most significant byte,
 * element 0 = the leftmost element), exactly as lvx loads them. Every helper
 * computes into a temporary first, so the destination may alias any source.
 *
 * Semantics follow PowerISA 2.02 VMX as RPCS3's PPU interpreter implements it
 * with its accuracy options on (the oracle of tests/conformance/ppu):
 *   - saturating ops OR the SAT bit (VSCR 0x00000001) into *vscr;
 *   - VSCR[NJ] (0x00010000) flushes denormal float inputs and results to zero;
 *   - a NaN operand propagates (A, then B, then C) with its quiet bit set; a NaN
 *     produced from non-NaN operands is the default QNaN 0x7FC00000.
 * Each helper is the whole instruction, so the lifter emits one call per op.
 */
#ifndef PPU_VMX_H
#define PPU_VMX_H

#include <stdint.h>
#include <string.h>
#include <math.h>

#ifdef __cplusplus
extern "C" {
#endif

/* A check build (PPU_VMX_VERIFY, see below) also counts the helpers that are still
 * per-lane scalar code: 6 compares, 7 vminfp / vmaxfp, 8 int <-> float conversions. */
#if defined(PPU_VMX_VERIFY)
void ppu_vmx_verify_tick(int kind);
#define VMX__CENSUS(k) ppu_vmx_verify_tick(k)
#else
#define VMX__CENSUS(k) ((void)0)
#endif

#define VMX_SAT 0x00000001u
#define VMX_NJ  0x00010000u
#define VMX_INL static inline

/* ---- element access (big-endian) ---- */
VMX_INL uint16_t vmx_h(const uint8_t* v, int i) { return (uint16_t)(v[2 * i] << 8 | v[2 * i + 1]); }
VMX_INL uint32_t vmx_w(const uint8_t* v, int i) {
    return (uint32_t)v[4 * i] << 24 | (uint32_t)v[4 * i + 1] << 16 | (uint32_t)v[4 * i + 2] << 8 | v[4 * i + 3];
}
VMX_INL void vmx_sh(uint8_t* v, int i, uint16_t x) { v[2 * i] = (uint8_t)(x >> 8); v[2 * i + 1] = (uint8_t)x; }
VMX_INL void vmx_sw(uint8_t* v, int i, uint32_t x) {
    v[4 * i] = (uint8_t)(x >> 24); v[4 * i + 1] = (uint8_t)(x >> 16); v[4 * i + 2] = (uint8_t)(x >> 8); v[4 * i + 3] = (uint8_t)x;
}
VMX_INL float    vmx_f(uint32_t u) { float f; memcpy(&f, &u, 4); return f; }
VMX_INL uint32_t vmx_u(float f) { uint32_t u; memcpy(&u, &f, 4); return u; }

#define VMX_D  void* d_
#define VMX_A  const void* a_
#define VMX_B  const void* b_
#define VMX_C  const void* c_
#define VMX_ARGS_PREP const uint8_t* a = (const uint8_t*)a_; (void)a; \
    const uint8_t* b = (const uint8_t*)b_; (void)b; uint8_t r[16]
#define VMX_OUT memcpy(d_, r, 16)

/* ---- saturation ---- */
VMX_INL int32_t vmx_sat_s(int64_t x, int64_t lo, int64_t hi, uint32_t* vscr) {
    if (x < lo) { *vscr |= VMX_SAT; return (int32_t)lo; }
    if (x > hi) { *vscr |= VMX_SAT; return (int32_t)hi; }
    return (int32_t)x;
}
VMX_INL uint32_t vmx_sat_u(int64_t x, int64_t hi, uint32_t* vscr) {
    if (x < 0) { *vscr |= VMX_SAT; return 0; }
    if (x > hi) { *vscr |= VMX_SAT; return (uint32_t)hi; }
    return (uint32_t)x;
}

/* ---- float helpers ---- */
VMX_INL uint32_t vmx_flush(uint32_t x, uint32_t vscr) {
    return ((vscr & VMX_NJ) && (x & 0x7F800000u) == 0) ? (x & 0x80000000u) : x;
}
VMX_INL int vmx_isnan(uint32_t x) { return (x & 0x7FFFFFFFu) > 0x7F800000u; }
VMX_INL uint32_t vmx_fix(uint32_t r) { return vmx_isnan(r) ? 0x7FC00000u : r; }
/* NaN precedence: A, B (quieted), else the fixed result */
VMX_INL uint32_t vmx_vnan2(uint32_t r, uint32_t a, uint32_t b) {
    if (vmx_isnan(a)) return a | 0x7FC00000u;
    if (vmx_isnan(b)) return b | 0x7FC00000u;
    return vmx_fix(r);
}
VMX_INL uint32_t vmx_vnan1(uint32_t r, uint32_t b) {
    if (vmx_isnan(b)) return b | 0x7FC00000u;
    return vmx_fix(r);
}

/* ======================================================================
 * integer element-wise
 * ==================================================================== */

#define VMX_BIN(name, cnt, get, set, expr) \
VMX_INL void name(VMX_D, VMX_A, VMX_B) { VMX_ARGS_PREP; \
    for (int i = 0; i < cnt; i++) { uint64_t x = get(a, i), y = get(b, i); (void)x; (void)y; set(r, i, expr); } VMX_OUT; }
VMX_INL uint8_t vmx_b(const uint8_t* v, int i) { return v[i]; }
VMX_INL void vmx_sb(uint8_t* v, int i, uint8_t x) { v[i] = x; }

/* rotates / shifts: count from the low bits of the matching element of B */
VMX_BIN(vmx_vrlb, 16, vmx_b, vmx_sb, (uint8_t)((x << (y & 7)) | (x >> ((8 - (y & 7)) & 7))))
VMX_BIN(vmx_vrlh, 8, vmx_h, vmx_sh, (uint16_t)((x << (y & 15)) | (x >> ((16 - (y & 15)) & 15))))
VMX_BIN(vmx_vrlw, 4, vmx_w, vmx_sw, (uint32_t)((x << (y & 31)) | (x >> ((32 - (y & 31)) & 31))))
VMX_BIN(vmx_vslb, 16, vmx_b, vmx_sb, (uint8_t)(x << (y & 7)))
VMX_BIN(vmx_vslh, 8, vmx_h, vmx_sh, (uint16_t)(x << (y & 15)))
VMX_BIN(vmx_vslw, 4, vmx_w, vmx_sw, (uint32_t)(x << (y & 31)))
VMX_BIN(vmx_vsrb, 16, vmx_b, vmx_sb, (uint8_t)(x >> (y & 7)))
VMX_BIN(vmx_vsrh, 8, vmx_h, vmx_sh, (uint16_t)(x >> (y & 15)))
VMX_BIN(vmx_vsrw, 4, vmx_w, vmx_sw, (uint32_t)(x >> (y & 31)))
VMX_BIN(vmx_vsrab, 16, vmx_b, vmx_sb, (uint8_t)((int8_t)x >> (y & 7)))
VMX_BIN(vmx_vsrah, 8, vmx_h, vmx_sh, (uint16_t)((int16_t)x >> (y & 15)))
VMX_BIN(vmx_vsraw, 4, vmx_w, vmx_sw, (uint32_t)((int32_t)x >> (y & 31)))

/* averages: (a + b + 1) >> 1 without overflow */
VMX_BIN(vmx_vavgub, 16, vmx_b, vmx_sb, (uint8_t)((x + y + 1) >> 1))
VMX_BIN(vmx_vavguh, 8, vmx_h, vmx_sh, (uint16_t)((x + y + 1) >> 1))
VMX_BIN(vmx_vavguw, 4, vmx_w, vmx_sw, (uint32_t)((x + y + 1) >> 1))
VMX_BIN(vmx_vavgsb, 16, vmx_b, vmx_sb, (uint8_t)(((int64_t)(int8_t)x + (int8_t)y + 1) >> 1))
VMX_BIN(vmx_vavgsh, 8, vmx_h, vmx_sh, (uint16_t)(((int64_t)(int16_t)x + (int16_t)y + 1) >> 1))
VMX_BIN(vmx_vavgsw, 4, vmx_w, vmx_sw, (uint32_t)(((int64_t)(int32_t)x + (int32_t)y + 1) >> 1))

/* carry / borrow out */
VMX_BIN(vmx_vaddcuw, 4, vmx_w, vmx_sw, (uint32_t)((x + y) >> 32))
VMX_BIN(vmx_vsubcuw, 4, vmx_w, vmx_sw, (uint32_t)(x >= y))

/* saturating add / sub */
#define VMX_SATOP(name, cnt, get, set, expr) \
VMX_INL void name(VMX_D, VMX_A, VMX_B, uint32_t* vscr) { VMX_ARGS_PREP; \
    for (int i = 0; i < cnt; i++) { uint64_t x = get(a, i), y = get(b, i); set(r, i, expr); } VMX_OUT; }
VMX_SATOP(vmx_vaddubs, 16, vmx_b, vmx_sb, (uint8_t)vmx_sat_u((int64_t)x + (int64_t)y, 0xFF, vscr))
VMX_SATOP(vmx_vadduhs, 8, vmx_h, vmx_sh, (uint16_t)vmx_sat_u((int64_t)x + (int64_t)y, 0xFFFF, vscr))
VMX_SATOP(vmx_vadduws, 4, vmx_w, vmx_sw, (uint32_t)vmx_sat_u((int64_t)x + (int64_t)y, 0xFFFFFFFFll, vscr))
VMX_SATOP(vmx_vaddsbs, 16, vmx_b, vmx_sb, (uint8_t)vmx_sat_s((int64_t)(int8_t)x + (int8_t)y, -128, 127, vscr))
VMX_SATOP(vmx_vaddshs, 8, vmx_h, vmx_sh, (uint16_t)vmx_sat_s((int64_t)(int16_t)x + (int16_t)y, -32768, 32767, vscr))
VMX_SATOP(vmx_vaddsws, 4, vmx_w, vmx_sw, (uint32_t)vmx_sat_s((int64_t)(int32_t)x + (int32_t)y, INT32_MIN, INT32_MAX, vscr))
VMX_SATOP(vmx_vsububs, 16, vmx_b, vmx_sb, (uint8_t)vmx_sat_u((int64_t)x - (int64_t)y, 0xFF, vscr))
VMX_SATOP(vmx_vsubuhs, 8, vmx_h, vmx_sh, (uint16_t)vmx_sat_u((int64_t)x - (int64_t)y, 0xFFFF, vscr))
VMX_SATOP(vmx_vsubuws, 4, vmx_w, vmx_sw, (uint32_t)vmx_sat_u((int64_t)x - (int64_t)y, 0xFFFFFFFFll, vscr))
VMX_SATOP(vmx_vsubsbs, 16, vmx_b, vmx_sb, (uint8_t)vmx_sat_s((int64_t)(int8_t)x - (int8_t)y, -128, 127, vscr))
VMX_SATOP(vmx_vsubshs, 8, vmx_h, vmx_sh, (uint16_t)vmx_sat_s((int64_t)(int16_t)x - (int16_t)y, -32768, 32767, vscr))
VMX_SATOP(vmx_vsubsws, 4, vmx_w, vmx_sw, (uint32_t)vmx_sat_s((int64_t)(int32_t)x - (int32_t)y, INT32_MIN, INT32_MAX, vscr))

/* even / odd multiplies: element i of the result is the product of source
 * element 2i (even) or 2i+1 (odd), big-endian numbering */
#define VMX_MUL(name, n, get, set, cast, par) \
VMX_INL void name(VMX_D, VMX_A, VMX_B) { VMX_ARGS_PREP; \
    for (int i = 0; i < n; i++) { int64_t x = (cast)get(a, 2 * i + par), y = (cast)get(b, 2 * i + par); set(r, i, x * y); } VMX_OUT; }
VMX_MUL(vmx_vmuleub, 8, vmx_b, vmx_sh, uint8_t, 0)
VMX_MUL(vmx_vmuloub, 8, vmx_b, vmx_sh, uint8_t, 1)
VMX_MUL(vmx_vmulesb, 8, vmx_b, vmx_sh, int8_t, 0)
VMX_MUL(vmx_vmulosb, 8, vmx_b, vmx_sh, int8_t, 1)
VMX_MUL(vmx_vmuleuh, 4, vmx_h, vmx_sw, uint16_t, 0)
VMX_MUL(vmx_vmulouh, 4, vmx_h, vmx_sw, uint16_t, 1)
VMX_MUL(vmx_vmulesh, 4, vmx_h, vmx_sw, int16_t, 0)
VMX_MUL(vmx_vmulosh, 4, vmx_h, vmx_sw, int16_t, 1)

/* ---- multiply-add / multiply-sum (VA-form) ---- */
VMX_INL void vmx_vmhaddshs(VMX_D, VMX_A, VMX_B, VMX_C, uint32_t* vscr) { VMX_ARGS_PREP; const uint8_t* c = (const uint8_t*)c_;
    for (int i = 0; i < 8; i++) {
        int64_t p = ((int64_t)(int16_t)vmx_h(a, i) * (int16_t)vmx_h(b, i)) >> 15;
        vmx_sh(r, i, (uint16_t)vmx_sat_s(p + (int16_t)vmx_h(c, i), -32768, 32767, vscr));
    } VMX_OUT; }
VMX_INL void vmx_vmhraddshs(VMX_D, VMX_A, VMX_B, VMX_C, uint32_t* vscr) { VMX_ARGS_PREP; const uint8_t* c = (const uint8_t*)c_;
    for (int i = 0; i < 8; i++) {
        int64_t p = ((int64_t)(int16_t)vmx_h(a, i) * (int16_t)vmx_h(b, i) + 0x4000) >> 15;
        vmx_sh(r, i, (uint16_t)vmx_sat_s(p + (int16_t)vmx_h(c, i), -32768, 32767, vscr));
    } VMX_OUT; }
VMX_INL void vmx_vmladduhm(VMX_D, VMX_A, VMX_B, VMX_C) { VMX_ARGS_PREP; const uint8_t* c = (const uint8_t*)c_;
    for (int i = 0; i < 8; i++) vmx_sh(r, i, (uint16_t)(vmx_h(a, i) * vmx_h(b, i) + vmx_h(c, i))); VMX_OUT; }
VMX_INL void vmx_vmsumubm(VMX_D, VMX_A, VMX_B, VMX_C) { VMX_ARGS_PREP; const uint8_t* c = (const uint8_t*)c_;
    for (int i = 0; i < 4; i++) { uint32_t s = vmx_w(c, i);
        for (int j = 0; j < 4; j++) s += (uint32_t)a[4 * i + j] * b[4 * i + j];
        vmx_sw(r, i, s); } VMX_OUT; }
VMX_INL void vmx_vmsummbm(VMX_D, VMX_A, VMX_B, VMX_C) { VMX_ARGS_PREP; const uint8_t* c = (const uint8_t*)c_;
    for (int i = 0; i < 4; i++) { uint32_t s = vmx_w(c, i);
        for (int j = 0; j < 4; j++) s += (uint32_t)((int32_t)(int8_t)a[4 * i + j] * (int32_t)b[4 * i + j]);
        vmx_sw(r, i, s); } VMX_OUT; }
VMX_INL void vmx_vmsumuhm(VMX_D, VMX_A, VMX_B, VMX_C) { VMX_ARGS_PREP; const uint8_t* c = (const uint8_t*)c_;
    for (int i = 0; i < 4; i++) vmx_sw(r, i, vmx_w(c, i) + (uint32_t)vmx_h(a, 2 * i) * vmx_h(b, 2 * i)
                                                        + (uint32_t)vmx_h(a, 2 * i + 1) * vmx_h(b, 2 * i + 1));
    VMX_OUT; }
VMX_INL void vmx_vmsumuhs(VMX_D, VMX_A, VMX_B, VMX_C, uint32_t* vscr) { VMX_ARGS_PREP; const uint8_t* c = (const uint8_t*)c_;
    for (int i = 0; i < 4; i++) {
        int64_t s = (int64_t)vmx_w(c, i) + (int64_t)vmx_h(a, 2 * i) * vmx_h(b, 2 * i)
                  + (int64_t)vmx_h(a, 2 * i + 1) * vmx_h(b, 2 * i + 1);
        vmx_sw(r, i, vmx_sat_u(s, 0xFFFFFFFFll, vscr)); } VMX_OUT; }
VMX_INL void vmx_vmsumshm(VMX_D, VMX_A, VMX_B, VMX_C) { VMX_ARGS_PREP; const uint8_t* c = (const uint8_t*)c_;
    for (int i = 0; i < 4; i++) vmx_sw(r, i, (uint32_t)((int32_t)vmx_w(c, i)
        + (int32_t)(int16_t)vmx_h(a, 2 * i) * (int16_t)vmx_h(b, 2 * i)
        + (int32_t)(int16_t)vmx_h(a, 2 * i + 1) * (int16_t)vmx_h(b, 2 * i + 1)));
    VMX_OUT; }
VMX_INL void vmx_vmsumshs(VMX_D, VMX_A, VMX_B, VMX_C, uint32_t* vscr) { VMX_ARGS_PREP; const uint8_t* c = (const uint8_t*)c_;
    for (int i = 0; i < 4; i++) {
        int64_t s = (int64_t)(int32_t)vmx_w(c, i) + (int64_t)(int16_t)vmx_h(a, 2 * i) * (int16_t)vmx_h(b, 2 * i)
                  + (int64_t)(int16_t)vmx_h(a, 2 * i + 1) * (int16_t)vmx_h(b, 2 * i + 1);
        vmx_sw(r, i, (uint32_t)vmx_sat_s(s, INT32_MIN, INT32_MAX, vscr)); } VMX_OUT; }

/* ---- sums across ---- */
VMX_INL void vmx_vsum4ubs(VMX_D, VMX_A, VMX_B, uint32_t* vscr) { VMX_ARGS_PREP;
    for (int i = 0; i < 4; i++) { int64_t s = vmx_w(b, i);
        for (int j = 0; j < 4; j++) s += a[4 * i + j];
        vmx_sw(r, i, vmx_sat_u(s, 0xFFFFFFFFll, vscr)); } VMX_OUT; }
VMX_INL void vmx_vsum4sbs(VMX_D, VMX_A, VMX_B, uint32_t* vscr) { VMX_ARGS_PREP;
    for (int i = 0; i < 4; i++) { int64_t s = (int32_t)vmx_w(b, i);
        for (int j = 0; j < 4; j++) s += (int8_t)a[4 * i + j];
        vmx_sw(r, i, (uint32_t)vmx_sat_s(s, INT32_MIN, INT32_MAX, vscr)); } VMX_OUT; }
VMX_INL void vmx_vsum4shs(VMX_D, VMX_A, VMX_B, uint32_t* vscr) { VMX_ARGS_PREP;
    for (int i = 0; i < 4; i++) {
        int64_t s = (int64_t)(int32_t)vmx_w(b, i) + (int16_t)vmx_h(a, 2 * i) + (int16_t)vmx_h(a, 2 * i + 1);
        vmx_sw(r, i, (uint32_t)vmx_sat_s(s, INT32_MIN, INT32_MAX, vscr)); } VMX_OUT; }
VMX_INL void vmx_vsum2sws(VMX_D, VMX_A, VMX_B, uint32_t* vscr) { VMX_ARGS_PREP;
    memset(r, 0, 16);
    for (int i = 0; i < 2; i++) {
        int64_t s = (int64_t)(int32_t)vmx_w(a, 2 * i) + (int32_t)vmx_w(a, 2 * i + 1) + (int32_t)vmx_w(b, 2 * i + 1);
        vmx_sw(r, 2 * i + 1, (uint32_t)vmx_sat_s(s, INT32_MIN, INT32_MAX, vscr)); } VMX_OUT; }
VMX_INL void vmx_vsumsws(VMX_D, VMX_A, VMX_B, uint32_t* vscr) { VMX_ARGS_PREP;
    memset(r, 0, 16);
    int64_t s = (int32_t)vmx_w(b, 3);
    for (int i = 0; i < 4; i++) s += (int32_t)vmx_w(a, i);
    vmx_sw(r, 3, (uint32_t)vmx_sat_s(s, INT32_MIN, INT32_MAX, vscr)); VMX_OUT; }

/* ---- packs: A's elements fill the high half, B's the low half ---- */
#define VMX_PACK(name, n, get, set, conv) \
VMX_INL void name(VMX_D, VMX_A, VMX_B, uint32_t* vscr) { VMX_ARGS_PREP; (void)vscr; \
    for (int i = 0; i < n; i++) { int64_t x = get(a, i); set(r, i, conv); } \
    for (int i = 0; i < n; i++) { int64_t x = get(b, i); set(r, n + i, conv); } VMX_OUT; }
VMX_PACK(vmx_vpkuhum, 8, vmx_h, vmx_sb, (uint8_t)x)
VMX_PACK(vmx_vpkuwum, 4, vmx_w, vmx_sh, (uint16_t)x)
VMX_PACK(vmx_vpkuhus, 8, vmx_h, vmx_sb, (uint8_t)vmx_sat_u(x, 0xFF, vscr))
VMX_PACK(vmx_vpkuwus, 4, vmx_w, vmx_sh, (uint16_t)vmx_sat_u(x, 0xFFFF, vscr))
VMX_PACK(vmx_vpkshus, 8, vmx_h, vmx_sb, (uint8_t)vmx_sat_u((int16_t)x, 0xFF, vscr))
VMX_PACK(vmx_vpkswus, 4, vmx_w, vmx_sh, (uint16_t)vmx_sat_u((int32_t)x, 0xFFFF, vscr))
VMX_PACK(vmx_vpkshss, 8, vmx_h, vmx_sb, (uint8_t)vmx_sat_s((int16_t)x, -128, 127, vscr))
VMX_PACK(vmx_vpkswss, 4, vmx_w, vmx_sh, (uint16_t)vmx_sat_s((int32_t)x, -32768, 32767, vscr))
VMX_PACK(vmx_vpkpx, 4, vmx_w, vmx_sh, (uint16_t)(((x >> 24) & 1) << 15 | ((x >> 19) & 0x1F) << 10 |
                                                 ((x >> 11) & 0x1F) << 5 | ((x >> 3) & 0x1F)))

/* ---- unpacks (sign-extend; pixel 1:5:5:5 -> 8:8:8:8) ---- */
VMX_INL void vmx_vupkpx(VMX_D, VMX_B, int lo) { const uint8_t* b = (const uint8_t*)b_; uint8_t r[16];
    for (int i = 0; i < 4; i++) { uint16_t h = vmx_h(b, i + 4 * lo);
        r[4 * i] = (h & 0x8000) ? 0xFF : 0; r[4 * i + 1] = (h >> 10) & 0x1F;
        r[4 * i + 2] = (h >> 5) & 0x1F; r[4 * i + 3] = h & 0x1F; } VMX_OUT; }
VMX_INL void vmx_vupksb(VMX_D, VMX_B, int lo) { const uint8_t* b = (const uint8_t*)b_; uint8_t r[16];
    for (int i = 0; i < 8; i++) vmx_sh(r, i, (uint16_t)(int16_t)(int8_t)b[i + 8 * lo]); VMX_OUT; }
VMX_INL void vmx_vupksh(VMX_D, VMX_B, int lo) { const uint8_t* b = (const uint8_t*)b_; uint8_t r[16];
    for (int i = 0; i < 4; i++) vmx_sw(r, i, (uint32_t)(int32_t)(int16_t)vmx_h(b, i + 4 * lo)); VMX_OUT; }

/* ---- whole-vector shifts ---- */
/* vsl / vsr: RPCS3 shifts each byte by that byte's own count (B byte & 7),
 * funnelling bits in from the neighbour; with all counts equal (the ISA's
 * defined case) this is the 128-bit shift. */
VMX_INL void vmx_vsl(VMX_D, VMX_A, VMX_B) { VMX_ARGS_PREP;
    for (int i = 0; i < 16; i++) { int s = b[i] & 7; uint8_t nx = i < 15 ? a[i + 1] : 0;
        r[i] = (uint8_t)((a[i] << s) | (s ? nx >> (8 - s) : 0)); } VMX_OUT; }
VMX_INL void vmx_vsr(VMX_D, VMX_A, VMX_B) { VMX_ARGS_PREP;
    for (int i = 0; i < 16; i++) { int s = b[i] & 7; uint8_t pv = i > 0 ? a[i - 1] : 0;
        r[i] = (uint8_t)((a[i] >> s) | (s ? pv << (8 - s) : 0)); } VMX_OUT; }
/* vslo / vsro: by octets, count from bits 1:4 of B's last byte */
VMX_INL void vmx_vslo(VMX_D, VMX_A, VMX_B) { VMX_ARGS_PREP; int n = (b[15] >> 3) & 15;
    for (int i = 0; i < 16; i++) r[i] = i + n < 16 ? a[i + n] : 0; VMX_OUT; }
VMX_INL void vmx_vsro(VMX_D, VMX_A, VMX_B) { VMX_ARGS_PREP; int n = (b[15] >> 3) & 15;
    for (int i = 0; i < 16; i++) r[i] = i - n >= 0 ? a[i - n] : 0; VMX_OUT; }

/* ======================================================================
 * byte moves: vperm, vsldoi, lvsl, lvsr
 * ====================================================================
 * These move raw big-endian bytes, so nothing is byte-swapped. The *_ref forms
 * are what the lifter used to write inline at every site (a byte loop into a
 * temporary, then a 16-byte copy: ~175 host instructions for a vperm, and a
 * 16-byte reload of bytes just stored one by one). The SSE forms further down
 * give the same bytes with two shuffles and a blend (vperm), one palignr
 * (vsldoi) or one byte add (lvsl / lvsr). tests/test_vmx_fast_exact.c compares
 * them on random vectors; a PPU_VMX_VERIFY build compares every op a running
 * game executes. PPU_VMX_LEGACY=1 builds the *_ref forms (the switch back). */
VMX_INL void vmx_vperm_ref(VMX_D, VMX_A, VMX_B, VMX_C) { VMX_ARGS_PREP; const uint8_t* c = (const uint8_t*)c_;
    for (int i = 0; i < 16; i++) { uint8_t sel = c[i] & 0x1F; r[i] = (sel < 16) ? a[sel] : b[sel - 16]; } VMX_OUT; }
/* bytes sh .. sh+15 of A:B; sh is the instruction's 4-bit immediate */
VMX_INL void vmx_vsldoi_ref(VMX_D, VMX_A, VMX_B, unsigned sh) {
    uint8_t tmp[32]; memcpy(tmp, a_, 16); memcpy(tmp + 16, b_, 16); memcpy(d_, tmp + (sh & 15), 16); }
/* the permute control vectors for an unaligned load at ea: lvsl = {b, b+1, ..., b+15} with
 * b = ea & 15; lvsr the same with b = 16 - (ea & 15) */
VMX_INL void vmx_lvsl_ref(VMX_D, uint64_t ea) { uint8_t b = (uint8_t)(ea & 0xF);
    for (int i = 0; i < 16; i++) ((uint8_t*)d_)[i] = (uint8_t)(b + i); }
VMX_INL void vmx_lvsr_ref(VMX_D, uint64_t ea) { uint8_t b = (uint8_t)(16 - (ea & 0xF));
    for (int i = 0; i < 16; i++) ((uint8_t*)d_)[i] = (uint8_t)(b + i); }

/* ======================================================================
 * floating point
 * ==================================================================== */

#define VMX_FBIN(name, op, flush_in) \
VMX_INL void name(VMX_D, VMX_A, VMX_B, uint32_t vscr) { VMX_ARGS_PREP; \
    if (!(flush_in)) VMX__CENSUS(7);                /* vmaxfp / vminfp */ \
    for (int i = 0; i < 4; i++) { uint32_t x = vmx_w(a, i), y = vmx_w(b, i); \
        if (flush_in) { x = vmx_flush(x, vscr); y = vmx_flush(y, vscr); } \
        uint32_t z = vmx_u(op); vmx_sw(r, i, vmx_flush(vmx_vnan2(z, x, y), vscr)); } VMX_OUT; }

VMX_INL float vmx_maxf(float x, float y) {
    if (x != x || y != y) return x + y;
    if (x == 0 && y == 0) return signbit(x) ? y : x;      /* max(-0,+0) = +0 */
    return x > y ? x : y;
}
VMX_INL float vmx_minf(float x, float y) {
    if (x != x || y != y) return x + y;
    if (x == 0 && y == 0) return signbit(x) ? x : y;      /* min(-0,+0) = -0 */
    return x < y ? x : y;
}
VMX_FBIN(vmx_vaddfp_ref, vmx_f(x) + vmx_f(y), 1)
VMX_FBIN(vmx_vsubfp_ref, vmx_f(x) - vmx_f(y), 1)
VMX_FBIN(vmx_vmaxfp, vmx_maxf(vmx_f(x), vmx_f(y)), 0)
VMX_FBIN(vmx_vminfp, vmx_minf(vmx_f(x), vmx_f(y)), 0)

/* Fused multiply-add without a libm call per lane. Without -mfma, fmaf is a
 * software routine on MinGW, and vmaddfp/vnmsubfp called it once per lane. The
 * product of two floats is exact in double, so s = x*z + y has one double
 * rounding; rounding s to float then equals the correctly rounded fused result
 * unless s sits exactly on a float rounding midpoint (low 29 bits 0x10000000)
 * or outside the normal float range (zero, subnormal, overflow, inf, NaN).
 * Those rare cases still call fmaf, so every lane is bit-identical to fmaf.
 * ASSUMPTION: the host rounding mode is round-to-nearest (nothing in the
 * runtime changes MXCSR). */
VMX_INL float vmx_fmaf(float x, float z, float y) {
#if defined(__FMA__) || defined(__ARM_FEATURE_FMA)
    return fmaf(x, z, y);   /* one instruction with -mfma / arm64 fmadd */
#else
    const double s = (double)x * (double)z + (double)y;
    uint64_t u; memcpy(&u, &s, sizeof u);
    const uint32_t e = (uint32_t)(u >> 52) & 0x7FFu;
    if ((u & 0x1FFFFFFFull) != 0x10000000ull && e - (1023u - 126u) < 254u)
        return (float)s;
    return fmaf(x, z, y);
#endif
}
VMX_INL void vmx_vmaddfp_ref(VMX_D, VMX_A, VMX_B, VMX_C, uint32_t vscr) { VMX_ARGS_PREP; const uint8_t* c = (const uint8_t*)c_;
    for (int i = 0; i < 4; i++) {
        float x = vmx_f(vmx_flush(vmx_w(a, i), vscr)), y = vmx_f(vmx_flush(vmx_w(b, i), vscr)),
              z = vmx_f(vmx_flush(vmx_w(c, i), vscr));
        vmx_sw(r, i, vmx_flush(vmx_fix(vmx_u(vmx_fmaf(x, z, y))), vscr)); } VMX_OUT; }
VMX_INL void vmx_vnmsubfp_ref(VMX_D, VMX_A, VMX_B, VMX_C, uint32_t vscr) { VMX_ARGS_PREP; const uint8_t* c = (const uint8_t*)c_;
    for (int i = 0; i < 4; i++) {
        float x = vmx_f(vmx_flush(vmx_w(a, i), vscr)), y = vmx_f(vmx_flush(vmx_w(b, i), vscr)),
              z = vmx_f(vmx_flush(vmx_w(c, i), vscr));
        vmx_sw(r, i, vmx_flush(vmx_fix(vmx_u(-vmx_fmaf(x, z, -y))), vscr)); } VMX_OUT; }

#define VMX_FUN(name, expr, flush_in, nanmode) \
VMX_INL void name(VMX_D, VMX_B, uint32_t vscr) { const uint8_t* b = (const uint8_t*)b_; uint8_t r[16]; \
    for (int i = 0; i < 4; i++) { uint32_t y = vmx_w(b, i); if (flush_in) y = vmx_flush(y, vscr); \
        float f = vmx_f(y); uint32_t z = vmx_u(expr); \
        vmx_sw(r, i, nanmode == 2 ? vmx_flush(vmx_vnan1(z, y), vscr) : vmx_fix(z)); } VMX_OUT; }
VMX_FUN(vmx_vrefp_ref, 1.0f / f, 1, 2)
VMX_FUN(vmx_vrsqrtefp_ref, 1.0f / sqrtf(f), 1, 2)
VMX_FUN(vmx_vexptefp, exp2f(f), 0, 1)
VMX_FUN(vmx_vlogefp, log2f(f), 0, 1)
VMX_FUN(vmx_vrfin, nearbyintf(f), 0, 2)      /* host default rounding: to nearest even */
VMX_FUN(vmx_vrfiz, truncf(f), 0, 2)
VMX_FUN(vmx_vrfip, ceilf(f), 1, 2)
VMX_FUN(vmx_vrfim, floorf(f), 1, 2)

/* ---- SIMD fast paths (x86 SSE4.1; FMA for vmaddfp/vnmsubfp) ----
 * The scalar helpers above are the exact semantics and stay as *_ref. These
 * compute four lanes at once and keep the result only when it is certain to be
 * the reference's; otherwise the whole op is redone by *_ref, so every result
 * is bit-identical to it (NJ flushing, NaN propagation and the default QNaN
 * included). Game vector math almost never leaves the fast path.
 *
 * When the host result IS the reference's. The reference flushes denormal
 * inputs (VSCR[NJ]), computes the IEEE result, replaces a NaN result (by a
 * quieted NaN operand or the default QNaN) and flushes a denormal result. So
 * with no denormal input, and a result that is neither a NaN nor a denormal,
 * nothing but the IEEE operation happened, and the host's add / sub / fused
 * multiply-add / divide / square root is that operation. Infinities need no
 * test of their own: an infinite input gives an infinite result (the same in
 * both) or a NaN (inf - inf, inf * 0: caught as a NaN result), and a NaN input
 * always gives a NaN result. 1/inf and 1/sqrt(inf) are exact zeros in both.
 * The test is therefore: any input lane denormal, or any result lane denormal
 * or NaN -> reference. (Until 2026-12-08 every input and the result were each
 * tested for denormal OR infinity OR NaN, eight instructions a value, three or
 * four values an op: more test than arithmetic. PPU_VMX_LEGACY=1 builds that
 * test again.) tests/test_vmx_fast_exact.c runs every op against its *_ref.
 *
 * PPU_VMX_SCALAR=1 at compile time keeps the scalar versions only. */
#if !defined(PPU_VMX_SCALAR) && defined(__SSE4_1__)
#include <immintrin.h>
/* The fast paths are always inlined at their ~21.6k call sites; the exact
 * fallbacks (rare: a denormal, infinite or NaN lane) stay out of line in cold
 * wrappers. Before, the inlined fallback made each fast path too big to
 * inline, so every VMX float op was an out-of-line call (one shared copy, which
 * the in-game profiler charged to the lifted function placed before it,
 * func_00013554). Same arithmetic, only the code placement changes. */
#define VMX_FAST static inline __attribute__((always_inline))
#define VMX_COLD static __attribute__((noinline, cold))
#ifndef VMX__SLOW_HOOK
#define VMX__SLOW_HOOK          /* a test counts the ops that left the fast path */
#endif
VMX_COLD void vmx__slow_vaddfp(VMX_D, VMX_A, VMX_B, uint32_t vscr) { VMX__SLOW_HOOK; vmx_vaddfp_ref(d_, a_, b_, vscr); }
VMX_COLD void vmx__slow_vsubfp(VMX_D, VMX_A, VMX_B, uint32_t vscr) { VMX__SLOW_HOOK; vmx_vsubfp_ref(d_, a_, b_, vscr); }
VMX_COLD void vmx__slow_vrefp(VMX_D, VMX_B, uint32_t vscr) { VMX__SLOW_HOOK; vmx_vrefp_ref(d_, b_, vscr); }
VMX_COLD void vmx__slow_vrsqrtefp(VMX_D, VMX_B, uint32_t vscr) { VMX__SLOW_HOOK; vmx_vrsqrtefp_ref(d_, b_, vscr); }
VMX_COLD void vmx__slow_vmaddfp(VMX_D, VMX_A, VMX_B, VMX_C, uint32_t vscr) { VMX__SLOW_HOOK; vmx_vmaddfp_ref(d_, a_, b_, c_, vscr); }
VMX_COLD void vmx__slow_vnmsubfp(VMX_D, VMX_A, VMX_B, VMX_C, uint32_t vscr) { VMX__SLOW_HOOK; vmx_vnmsubfp_ref(d_, a_, b_, c_, vscr); }
VMX_FAST __m128i vmx__bswap_mask(void) { return _mm_setr_epi8(3,2,1,0, 7,6,5,4, 11,10,9,8, 15,14,13,12); }
VMX_FAST __m128 vmx__ld(const void* p) {
    return _mm_castsi128_ps(_mm_shuffle_epi8(_mm_loadu_si128((const __m128i*)p), vmx__bswap_mask()));
}
VMX_FAST void vmx__st(void* p, __m128 v) {
    _mm_storeu_si128((__m128i*)p, _mm_shuffle_epi8(_mm_castps_si128(v), vmx__bswap_mask()));
}
#if defined(PPU_VMX_LEGACY)
/* nonzero when any lane is denormal, infinite or NaN (exponent 0 with a
 * nonzero mantissa, or exponent 255) */
VMX_FAST int vmx__special(__m128 v) {
    const __m128i i = _mm_castps_si128(v);
    const __m128i e = _mm_and_si128(i, _mm_set1_epi32(0x7F800000));
    const __m128i m = _mm_and_si128(i, _mm_set1_epi32(0x007FFFFF));
    const __m128i den = _mm_andnot_si128(_mm_cmpeq_epi32(m, _mm_setzero_si128()), _mm_cmpeq_epi32(e, _mm_setzero_si128()));
    const __m128i inf = _mm_cmpeq_epi32(e, _mm_set1_epi32(0x7F800000));
    return _mm_movemask_ps(_mm_castsi128_ps(_mm_or_si128(den, inf)));
}
#define VMX__BAD1(b, r)       (vmx__special(b) | vmx__special(r))
#define VMX__BAD2(a, b, r)    (vmx__special(a) | vmx__special(b) | vmx__special(r))
#define VMX__BAD3(a, b, c, r) (vmx__special(a) | vmx__special(b) | vmx__special(c) | vmx__special(r))
#else
/* A lane's key: 2x - 1 in 32 bits (the doubling drops the sign). Unsigned, a denormal's key
 * is 1 .. 0x00FFFFFD, a zero's 0xFFFFFFFF, any other value's at least 0x00FFFFFF; so the
 * smallest key of several values says whether one of them is a denormal. */
VMX_FAST __m128i vmx__key(__m128 v) {
    const __m128i i = _mm_castps_si128(v);
    return _mm_sub_epi32(_mm_add_epi32(i, i), _mm_set1_epi32(1));
}
/* nonzero when a lane of kmin is a denormal's key, or a lane of the result r is a NaN */
VMX_FAST int vmx__bad(__m128i kmin, __m128 r) {
    const __m128i den = _mm_cmpeq_epi32(_mm_min_epu32(kmin, _mm_set1_epi32(0x00FFFFFE)), kmin);
    return _mm_movemask_ps(_mm_or_ps(_mm_castsi128_ps(den), _mm_cmpunord_ps(r, r)));
}
#define VMX__BAD1(b, r)       vmx__bad(_mm_min_epu32(vmx__key(b), vmx__key(r)), r)
#define VMX__BAD2(a, b, r)    vmx__bad(_mm_min_epu32(_mm_min_epu32(vmx__key(a), vmx__key(b)), vmx__key(r)), r)
#define VMX__BAD3(a, b, c, r) vmx__bad(_mm_min_epu32(_mm_min_epu32(vmx__key(a), vmx__key(b)), \
                                                     _mm_min_epu32(vmx__key(c), vmx__key(r))), r)
#endif
VMX_FAST void vmx__f_vaddfp(VMX_D, VMX_A, VMX_B, uint32_t vscr) {
    const __m128 a = vmx__ld(a_), b = vmx__ld(b_), r = _mm_add_ps(a, b);
    if (VMX__BAD2(a, b, r)) { vmx__slow_vaddfp(d_, a_, b_, vscr); return; }
    vmx__st(d_, r);
}
VMX_FAST void vmx__f_vsubfp(VMX_D, VMX_A, VMX_B, uint32_t vscr) {
    const __m128 a = vmx__ld(a_), b = vmx__ld(b_), r = _mm_sub_ps(a, b);
    if (VMX__BAD2(a, b, r)) { vmx__slow_vsubfp(d_, a_, b_, vscr); return; }
    vmx__st(d_, r);
}
VMX_FAST void vmx__f_vrefp(VMX_D, VMX_B, uint32_t vscr) {
    const __m128 b = vmx__ld(b_), r = _mm_div_ps(_mm_set1_ps(1.0f), b);
    if (VMX__BAD1(b, r)) { vmx__slow_vrefp(d_, b_, vscr); return; }
    vmx__st(d_, r);
}
VMX_FAST void vmx__f_vrsqrtefp(VMX_D, VMX_B, uint32_t vscr) {
    const __m128 b = vmx__ld(b_), r = _mm_div_ps(_mm_set1_ps(1.0f), _mm_sqrt_ps(b));
    /* a negative input gives a NaN and leaves the fast path */
    if (VMX__BAD1(b, r)) { vmx__slow_vrsqrtefp(d_, b_, vscr); return; }
    vmx__st(d_, r);
}
#if defined(__FMA__)
VMX_FAST void vmx__f_vmaddfp(VMX_D, VMX_A, VMX_B, VMX_C, uint32_t vscr) {   /* a*c + b */
    const __m128 a = vmx__ld(a_), b = vmx__ld(b_), c = vmx__ld(c_), r = _mm_fmadd_ps(a, c, b);
    if (VMX__BAD3(a, b, c, r)) { vmx__slow_vmaddfp(d_, a_, b_, c_, vscr); return; }
    vmx__st(d_, r);
}
VMX_FAST void vmx__f_vnmsubfp(VMX_D, VMX_A, VMX_B, VMX_C, uint32_t vscr) {  /* -(a*c - b) */
    /* -(a*c - b) as written: one fused a*c - b, then the sign flipped. That is
     * the instruction's own definition, zero signs included (an exact zero
     * comes out -0, where b - a*c gives +0), and round-to-nearest is
     * symmetric, so every other result is unchanged. Zero results used to take
     * the exact path, and w = 0 lanes made that common (swarm q_ppu_runtime.md
     * #2). Special values still do. */
    const __m128 a = vmx__ld(a_), b = vmx__ld(b_), c = vmx__ld(c_);
    const __m128 r = _mm_xor_ps(_mm_fmsub_ps(a, c, b), _mm_set1_ps(-0.0f));
    if (VMX__BAD3(a, b, c, r)) { vmx__slow_vnmsubfp(d_, a_, b_, c_, vscr); return; }
    vmx__st(d_, r);
}
#else
VMX_FAST void vmx__f_vmaddfp(VMX_D, VMX_A, VMX_B, VMX_C, uint32_t vscr) { vmx__slow_vmaddfp(d_, a_, b_, c_, vscr); }
VMX_FAST void vmx__f_vnmsubfp(VMX_D, VMX_A, VMX_B, VMX_C, uint32_t vscr) { vmx__slow_vnmsubfp(d_, a_, b_, c_, vscr); }
#endif

/* the byte moves (see vmx_vperm_ref above). Every source is loaded before the store, so
 * the destination may alias any of them, as with the temporary of the *_ref forms. */
VMX_FAST void vmx__f_vperm(VMX_D, VMX_A, VMX_B, VMX_C) {
    const __m128i va = _mm_loadu_si128((const __m128i*)a_), vb = _mm_loadu_si128((const __m128i*)b_);
    /* pshufb takes bits 3:0 of a control byte and zeroes the lane when bit 7 is set; the
     * guest's control bytes may carry anything in bits 7:5, so they are cleared first */
    const __m128i vc = _mm_and_si128(_mm_loadu_si128((const __m128i*)c_), _mm_set1_epi8(0x1F));
    const __m128i ra = _mm_shuffle_epi8(va, vc);          /* a[sel & 15] */
    const __m128i rb = _mm_shuffle_epi8(vb, vc);          /* b[sel & 15] = b[sel - 16] */
    const __m128i m  = _mm_and_si128(_mm_slli_epi16(vc, 3), _mm_set1_epi8((char)0x80));   /* bit 4 -> bit 7 */
    _mm_storeu_si128((__m128i*)d_, _mm_blendv_epi8(ra, rb, m));
}
/* a macro: palignr's count is an immediate, and it is a literal at every lifted site */
#define VMX__F_VSLDOI(d_, a_, b_, sh) do { \
    const __m128i vmx__va = _mm_loadu_si128((const __m128i*)(a_)), vmx__vb = _mm_loadu_si128((const __m128i*)(b_)); \
    _mm_storeu_si128((__m128i*)(d_), _mm_alignr_epi8(vmx__vb, vmx__va, (sh) & 15)); } while (0)
VMX_FAST void vmx__f_lvs(VMX_D, unsigned b) {
    _mm_storeu_si128((__m128i*)d_, _mm_add_epi8(_mm_setr_epi8(0,1,2,3, 4,5,6,7, 8,9,10,11, 12,13,14,15), _mm_set1_epi8((char)b)));
}
VMX_FAST void vmx__f_lvsl(VMX_D, uint64_t ea) { vmx__f_lvs(d_, (unsigned)(ea & 0xF)); }
VMX_FAST void vmx__f_lvsr(VMX_D, uint64_t ea) { vmx__f_lvs(d_, 16u - (unsigned)(ea & 0xF)); }

#if defined(PPU_VMX_VERIFY)
/* A check build: every op the game executes is computed by the fast form AND by the
 * reference, compared byte for byte (ppu_vmx_verify_fail on a difference), and the
 * reference's result is the one stored. The host program provides the two functions
 * (the Heavenly Sword port: port/ext/hs_vmx_verify.cpp). Slow; never a flight build. */
void ppu_vmx_verify_fail(const char* op, const void* fast, const void* ref, const void* a, const void* b, const void* c);
void ppu_vmx_verify_tick(int kind);     /* 0 vperm, 1 vsldoi, 2 lvsl/lvsr, 3 add/sub, 4 madd/nmsub, 5 refp/rsqrte */
#define VMX_CHK static __attribute__((noinline, unused))
#define VMX__CHK(op, kind, A, B, C) do { if (memcmp(f, w, 16)) ppu_vmx_verify_fail(op, f, w, A, B, C); \
    ppu_vmx_verify_tick(kind); memcpy(d_, w, 16); } while (0)
VMX_CHK void vmx_vaddfp(VMX_D, VMX_A, VMX_B, uint32_t vscr) { uint8_t f[16], w[16];
    vmx__f_vaddfp(f, a_, b_, vscr); vmx_vaddfp_ref(w, a_, b_, vscr); VMX__CHK("vaddfp", 3, a_, b_, 0); }
VMX_CHK void vmx_vsubfp(VMX_D, VMX_A, VMX_B, uint32_t vscr) { uint8_t f[16], w[16];
    vmx__f_vsubfp(f, a_, b_, vscr); vmx_vsubfp_ref(w, a_, b_, vscr); VMX__CHK("vsubfp", 3, a_, b_, 0); }
VMX_CHK void vmx_vrefp(VMX_D, VMX_B, uint32_t vscr) { uint8_t f[16], w[16];
    vmx__f_vrefp(f, b_, vscr); vmx_vrefp_ref(w, b_, vscr); VMX__CHK("vrefp", 5, b_, 0, 0); }
VMX_CHK void vmx_vrsqrtefp(VMX_D, VMX_B, uint32_t vscr) { uint8_t f[16], w[16];
    vmx__f_vrsqrtefp(f, b_, vscr); vmx_vrsqrtefp_ref(w, b_, vscr); VMX__CHK("vrsqrtefp", 5, b_, 0, 0); }
VMX_CHK void vmx_vmaddfp(VMX_D, VMX_A, VMX_B, VMX_C, uint32_t vscr) { uint8_t f[16], w[16];
    vmx__f_vmaddfp(f, a_, b_, c_, vscr); vmx_vmaddfp_ref(w, a_, b_, c_, vscr); VMX__CHK("vmaddfp", 4, a_, b_, c_); }
VMX_CHK void vmx_vnmsubfp(VMX_D, VMX_A, VMX_B, VMX_C, uint32_t vscr) { uint8_t f[16], w[16];
    vmx__f_vnmsubfp(f, a_, b_, c_, vscr); vmx_vnmsubfp_ref(w, a_, b_, c_, vscr); VMX__CHK("vnmsubfp", 4, a_, b_, c_); }
VMX_CHK void vmx_vperm(VMX_D, VMX_A, VMX_B, VMX_C) { uint8_t f[16], w[16];
    vmx__f_vperm(f, a_, b_, c_); vmx_vperm_ref(w, a_, b_, c_); VMX__CHK("vperm", 0, a_, b_, c_); }
VMX_CHK void vmx_lvsl(VMX_D, uint64_t ea) { uint8_t f[16], w[16];
    vmx__f_lvsl(f, ea); vmx_lvsl_ref(w, ea); VMX__CHK("lvsl", 2, &ea, 0, 0); }
VMX_CHK void vmx_lvsr(VMX_D, uint64_t ea) { uint8_t f[16], w[16];
    vmx__f_lvsr(f, ea); vmx_lvsr_ref(w, ea); VMX__CHK("lvsr", 2, &ea, 0, 0); }
/* inline: the palignr under test is the one a flight build has at this site */
#define vmx_vsldoi(dd, aa, bb, sh) do { uint8_t f[16], w[16]; void* const d_ = (dd); \
    VMX__F_VSLDOI(f, (aa), (bb), (sh)); vmx_vsldoi_ref(w, (aa), (bb), (sh)); VMX__CHK("vsldoi", 1, (aa), (bb), 0); } while (0)
#elif defined(PPU_VMX_LEGACY)
#define vmx_vaddfp    vmx__f_vaddfp      /* the fast paths with the pre-2026-12-08 special test */
#define vmx_vsubfp    vmx__f_vsubfp
#define vmx_vrefp     vmx__f_vrefp
#define vmx_vrsqrtefp vmx__f_vrsqrtefp
#define vmx_vmaddfp   vmx__f_vmaddfp
#define vmx_vnmsubfp  vmx__f_vnmsubfp
#define vmx_vperm     vmx_vperm_ref
#define vmx_vsldoi    vmx_vsldoi_ref
#define vmx_lvsl      vmx_lvsl_ref
#define vmx_lvsr      vmx_lvsr_ref
#else
#define vmx_vaddfp    vmx__f_vaddfp
#define vmx_vsubfp    vmx__f_vsubfp
#define vmx_vrefp     vmx__f_vrefp
#define vmx_vrsqrtefp vmx__f_vrsqrtefp
#define vmx_vmaddfp   vmx__f_vmaddfp
#define vmx_vnmsubfp  vmx__f_vnmsubfp
#define vmx_vperm     vmx__f_vperm
#define vmx_vsldoi    VMX__F_VSLDOI
#define vmx_lvsl      vmx__f_lvsl
#define vmx_lvsr      vmx__f_lvsr
#endif
#else
#define vmx_vaddfp vmx_vaddfp_ref
#define vmx_vsubfp vmx_vsubfp_ref
#define vmx_vrefp vmx_vrefp_ref
#define vmx_vrsqrtefp vmx_vrsqrtefp_ref
#define vmx_vmaddfp vmx_vmaddfp_ref
#define vmx_vnmsubfp vmx_vnmsubfp_ref
#define vmx_vperm vmx_vperm_ref
#define vmx_vsldoi vmx_vsldoi_ref
#define vmx_lvsl vmx_lvsl_ref
#define vmx_lvsr vmx_lvsr_ref
#endif

/* dcbt / dcbtst: a prefetch of the 128-byte guest cache block that holds ea (two host
 * lines). A hint only: nothing the program can observe. The lifter used to drop it; the
 * original code places these in its hottest loops (Havok's job handlers in Heavenly Sword).
 * PPU_DCBT_NOP=1 (or PPU_VMX_LEGACY) drops it again. vm_base is the lifted code's own. */
#if (defined(__SSE__) || defined(_M_X64) || defined(__x86_64__)) && !defined(PPU_DCBT_NOP) && !defined(PPU_VMX_LEGACY)
#include <xmmintrin.h>
#define PPU_DCBT(ea) do { const char* ppu__p = (const char*)vm_base + ((uint32_t)(ea) & ~127u); \
    _mm_prefetch(ppu__p, _MM_HINT_T0); _mm_prefetch(ppu__p + 64, _MM_HINT_T0); } while (0)
#else
#define PPU_DCBT(ea) ((void)0)
#endif

/* int <-> float with a 2^uimm scale. uimm is 5 bits, so 2^-uimm and 2^uimm are
 * normal floats and the scaling is exact: the same results as ldexpf, without
 * a libm call per lane (which also kept these helpers out of line). */
VMX_INL float vmx_pow2(int e) { return vmx_f((uint32_t)(127 + e) << 23); }
VMX_INL void vmx_vcfux(VMX_D, VMX_B, unsigned uimm) { const uint8_t* b = (const uint8_t*)b_; uint8_t r[16]; VMX__CENSUS(8);
    const float s = vmx_pow2(-(int)(uimm & 31u));
    for (int i = 0; i < 4; i++) vmx_sw(r, i, vmx_u((float)vmx_w(b, i) * s)); VMX_OUT; }
VMX_INL void vmx_vcfsx(VMX_D, VMX_B, unsigned uimm) { const uint8_t* b = (const uint8_t*)b_; uint8_t r[16]; VMX__CENSUS(8);
    const float s = vmx_pow2(-(int)(uimm & 31u));
    for (int i = 0; i < 4; i++) vmx_sw(r, i, vmx_u((float)(int32_t)vmx_w(b, i) * s)); VMX_OUT; }
VMX_INL void vmx_vctsxs(VMX_D, VMX_B, unsigned uimm, uint32_t* vscr) { const uint8_t* b = (const uint8_t*)b_; uint8_t r[16]; VMX__CENSUS(8);
    for (int i = 0; i < 4; i++) { float f = vmx_f(vmx_w(b, i)) * vmx_pow2((int)(uimm & 31u)); int32_t v;
        if (f != f) v = 0;
        else if (f < -2147483648.0f) { v = INT32_MIN; *vscr |= VMX_SAT; }
        else if (f >= 2147483648.0f) { v = INT32_MAX; *vscr |= VMX_SAT; }
        else v = (int32_t)f;
        vmx_sw(r, i, (uint32_t)v); } VMX_OUT; }
VMX_INL void vmx_vctuxs(VMX_D, VMX_B, unsigned uimm, uint32_t* vscr) { const uint8_t* b = (const uint8_t*)b_; uint8_t r[16]; VMX__CENSUS(8);
    for (int i = 0; i < 4; i++) { float f = vmx_f(vmx_w(b, i)) * vmx_pow2((int)(uimm & 31u)); uint32_t v;
        if (f != f) v = 0;
        else if (f < 0.0f) { v = 0; *vscr |= VMX_SAT; }
        else if (f >= 4294967296.0f) { v = 0xFFFFFFFFu; *vscr |= VMX_SAT; }
        else v = (uint32_t)f;
        vmx_sw(r, i, v); } VMX_OUT; }

/* ---- compares; record forms return the CR6 nibble [all, 0, none, 0] ---- */
#define VMX_CMP(name, cnt, get, set, test) \
VMX_INL uint32_t name(VMX_D, VMX_A, VMX_B) { VMX_ARGS_PREP; int all = 1, none = 1; VMX__CENSUS(6); \
    for (int i = 0; i < cnt; i++) { uint64_t x = get(a, i), y = get(b, i); (void)x; (void)y; int t = (test); \
        all &= t; none &= !t; set(r, i, t ? ~0ull : 0); } VMX_OUT; return (uint32_t)(all << 3 | none << 1); }
VMX_INL void vmx_sb64(uint8_t* v, int i, uint64_t x) { v[i] = (uint8_t)x; }
VMX_INL void vmx_sh64(uint8_t* v, int i, uint64_t x) { vmx_sh(v, i, (uint16_t)x); }
VMX_INL void vmx_sw64(uint8_t* v, int i, uint64_t x) { vmx_sw(v, i, (uint32_t)x); }
VMX_CMP(vmx_vcmpequb, 16, vmx_b, vmx_sb64, x == y)
VMX_CMP(vmx_vcmpequh, 8, vmx_h, vmx_sh64, x == y)
VMX_CMP(vmx_vcmpequw, 4, vmx_w, vmx_sw64, x == y)
VMX_CMP(vmx_vcmpgtub, 16, vmx_b, vmx_sb64, x > y)
VMX_CMP(vmx_vcmpgtuh, 8, vmx_h, vmx_sh64, x > y)
VMX_CMP(vmx_vcmpgtuw, 4, vmx_w, vmx_sw64, x > y)
VMX_CMP(vmx_vcmpgtsb, 16, vmx_b, vmx_sb64, (int8_t)x > (int8_t)y)
VMX_CMP(vmx_vcmpgtsh, 8, vmx_h, vmx_sh64, (int16_t)x > (int16_t)y)
VMX_CMP(vmx_vcmpgtsw, 4, vmx_w, vmx_sw64, (int32_t)x > (int32_t)y)
VMX_CMP(vmx_vcmpeqfp, 4, vmx_w, vmx_sw64, vmx_f((uint32_t)x) == vmx_f((uint32_t)y))
VMX_CMP(vmx_vcmpgefp, 4, vmx_w, vmx_sw64, vmx_f((uint32_t)x) >= vmx_f((uint32_t)y))
VMX_CMP(vmx_vcmpgtfp, 4, vmx_w, vmx_sw64, vmx_f((uint32_t)x) > vmx_f((uint32_t)y))
/* vcmpbfp: bit 31 = !(a <= b), bit 30 = !(a >= -b); CR6 EQ = every lane in bounds */
VMX_INL uint32_t vmx_vcmpbfp(VMX_D, VMX_A, VMX_B) { VMX_ARGS_PREP; int inb = 1;
    for (int i = 0; i < 4; i++) { float x = vmx_f(vmx_w(a, i)), y = vmx_f(vmx_w(b, i));
        uint32_t v = (!(x <= y) ? 0x80000000u : 0) | (!(x >= -y) ? 0x40000000u : 0);
        inb &= v == 0; vmx_sw(r, i, v); } VMX_OUT; return (uint32_t)(inb << 1); }

#ifdef __cplusplus
}
#endif
#endif /* PPU_VMX_H */
