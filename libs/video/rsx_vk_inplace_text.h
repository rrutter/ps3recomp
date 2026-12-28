/* The shader text of geometry read in place, shared by the renderer (rsx_vk_inplace.h) and the start-up probe
 * (rsx_geo_probe.c), so the probe tests the very decode the renderer uses. Why it is exact: rsx_vk_inplace.h. */
#ifndef RSX_VK_INPLACE_TEXT_H
#define RSX_VK_INPLACE_TEXT_H
#include <stdio.h>
#include "ps3emu/ps3types.h"

static const char kInpHelpers[] =
    "[[vk::binding(0, 1)]] ByteAddressBuffer _gb;\n"
    "[[vk::binding(1, 1)]] ByteAddressBuffer _gm;\n"
    "[[vk::push_constant]] cbuffer _GeoPush { uint4 _ga[4]; uint4 _gx; };\n"
    "uint _bs(uint w) { return (w >> 24) | ((w >> 8) & 0xFF00u) | ((w << 8) & 0xFF0000u) | (w << 24); }\n"
    "float _dv(int s, uint h, uint l) { float x = (float)s; precise float p = x * asfloat(h);"
    " precise float q = x * asfloat(l); precise float r = p + q; return r; }\n"
    "int _i16(uint v) { return ((int)(v << 16)) >> 16; }\n"
    "float _f1(uint v) { return _dv(_i16(v), 0x38000000u, 0x30800100u); }\n"
    "float _f3(uint v) { uint s = (v & 0x8000u) << 16; uint e = (v >> 10) & 31u; uint m = v & 0x3FFu;\n"
    "    uint n = (e == 31u) ? (s | 0x7F800000u | (m << 13)) : (s | ((e + 112u) << 23) | (m << 13));\n"
    "    return asfloat((e == 0u) ? s : n); }\n"
    "float _f4(uint v) { return _dv((int)(v & 255u), 0x3B800000u, 0x37808081u); }\n"
    "float _f5(uint v) { return (float)_i16(v); }\n"
    "float _f7(uint v) { return (float)(v & 255u); }\n"
    "uint _at(uint p, uint id) { return ((p & 0x3FFFFFFu) << 2) + id * ((p >> 26) << 2); }\n"
    "uint _am(uint p, uint id) { return _at(p, id) & 0xFFFFFFFu; }\n";

/* "    <lhs> = <decode of slot k at vertex _id>;" */
static int vk_inp_put_fetch(char* o, size_t cap, u32 k, u32 fmt, const char* lhs)
{
    static const char xyzw[] = "xyzw";
    const u32 type = fmt & 15u, size = (fmt >> 4) & 7u;
    const char* const buf = (fmt & 128u) ? "_gm" : "_gb";       /* bit 7: a raw copy of main memory */
    char a[64];
    snprintf(a, sizeof a, (fmt & 128u) ? "_am(_ga[%u].%c, _id)" : "_at(_ga[%u].%c, _id)", k >> 2, xyzw[k & 3u]);
    if (type == 6u)
        return snprintf(o, cap, "    { uint w = _bs(%s.Load(%s)); %s = float4(_dv(((int)(w << 21)) >> 21, 0x3A800000u, 0x35802008u),"
                                " _dv(((int)(w << 10)) >> 21, 0x3A800000u, 0x35802008u), _dv(((int)w) >> 22, 0x3B000000u, 0x36804020u), 1.0); }\n", buf, a, lhs);
    char c[4][40];
    for (u32 i = 0; i < 4; i++) snprintf(c[i], sizeof c[i], "%s", i == 3 ? "1.0" : "0.0");
    if (type == 2u) {
        for (u32 i = 0; i < size; i++) snprintf(c[i], sizeof c[i], "asfloat(_bs(w.%c))", xyzw[i]);
        if (size == 1u) snprintf(c[0], sizeof c[0], "asfloat(_bs(w))");
        char n[4] = ""; if (size > 1u) snprintf(n, sizeof n, "%u", size);
        return snprintf(o, cap, "    { uint%s w = %s.Load%s(%s); %s = float4(%s, %s, %s, %s); }\n", n, buf, n, a, lhs, c[0], c[1], c[2], c[3]);
    }
    if (type == 4u || type == 7u) {
        for (u32 i = 0; i < size; i++) snprintf(c[i], sizeof c[i], "_f%u(w >> %u)", type, i * 8u);
        return snprintf(o, cap, "    { uint w = %s.Load(%s); %s = float4(%s, %s, %s, %s); }\n", buf, a, lhs, c[0], c[1], c[2], c[3]);
    }
    /* 16-bit components: 1 S1, 3 SF, 5 S32K */
    for (u32 i = 0; i < size; i++)
        snprintf(c[i], sizeof c[i], "_f%u(w%s >> %u)", type, size > 2u ? (i < 2u ? ".x" : ".y") : "", (i & 1u) ? 0u : 16u);
    if (size > 2u)
        return snprintf(o, cap, "    { uint2 w = %s.Load2(%s); w.x = _bs(w.x); w.y = _bs(w.y); %s = float4(%s, %s, %s, %s); }\n", buf, a, lhs, c[0], c[1], c[2], c[3]);
    return snprintf(o, cap, "    { uint w = _bs(%s.Load(%s)); %s = float4(%s, %s, %s, %s); }\n", buf, a, lhs, c[0], c[1], c[2], c[3]);
}

/* The check: compare the decoded bits with the expected ones, keep the first 256 differences. */
static const char kInpCheckTail[] =
    "[[vk::binding(2, 1)]] ByteAddressBuffer _ex;\n"
    "[[vk::binding(3, 1)]] RWByteAddressBuffer _rs;\n"
    "struct CkOut { float4 pos : SV_Position; [[vk::builtin(\"PointSize\")]] float psz : PSIZE; };\n"
    "void _cmp(uint vi, uint id, uint slot, float4 got) {\n"
    "    uint4 g = asuint(got); uint4 e = _ex.Load4(_gx.x + vi * _gx.z + slot * 16u);\n"
    "    if (g.x != e.x || g.y != e.y || g.z != e.z || g.w != e.w) {\n"
    "        uint n; _rs.InterlockedAdd(0u, 1u, n);\n"
    "        if (n < 256u) { uint o = 64u + n * 48u; _rs.Store4(o, uint4(_gx.w, vi, id, slot)); _rs.Store4(o + 16u, g); _rs.Store4(o + 32u, e); }\n"
    "    }\n"
    "}\n"
    "CkOut main(uint _vi : SV_VertexID) {\n"
    "    uint _id = _vi;\n"
    "    if (_gx.y != 0xFFFFFFFFu) _id = _ex.Load(_gx.y + _vi * 4u);\n"
    "    uint _n; _rs.InterlockedAdd(4u, 1u, _n);\n"
    "    float4 _v;\n";
#endif
