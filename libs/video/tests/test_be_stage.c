/* The drawing stage's ring (rsx_be_stage.h) against a backend that only keeps books: the same made-up pictures through the
 * plain table, through the ring on one thread, and through it on two, must give the same calls with the same bytes.
 *   test_be_stage <seed> <pictures> <0|1|2 = RSX_STAGE> ...     prints one hash line; the caller compares.
 * Built with -fsanitize=thread it is the thread check. */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#ifdef _WIN32
#include <windows.h>
#else
#include "../../../runtime/platform/win32_compat.h"
#endif
#include "../rsx_draw_engine.h"

#define OBJ 2048u
typedef struct { u8 kind, snap; u32 w, h, remap, fmt, of, zsnap; u64 content; } fobj;       /* 1 colour 2 depth 3 texture 4 view 5 pipeline */
static struct {
    fobj o[OBJ]; u32 cur; u64 h; u64 calls, draws, bad, presents, idles;
    u32 rt[4], nrt, z, pipe; const u8* vs; const u8* ps; u32 vsb, psb; u64 groups;
    u32 tex[16], tmask; u32 pipes; u32 pipe_used[64];
    u8 geo[1 << 20]; u32 geo_n;
    u32 done_ref, passed_ref, seen_ref; int in_backend;
} F;
static u64 mix(u64 h, u64 v) { h ^= v; h *= 0x9E3779B97F4A7C15ull; return h ^ (h >> 31); }
static u64 mixb(u64 h, const void* p, size_t n) { const u8* b = (const u8*)p; for (size_t i = 0; i < n; i++) h = (h ^ b[i]) * 1099511628211ull; return mix(h, n); }
static void one(u64 v) { F.h = mix(F.h, v); F.calls++; }
static u32 f_alloc(u8 kind) { for (u32 k = 0; k < OBJ - 1; k++) { const u32 i = 1 + (F.cur + k) % (OBJ - 1); if (!F.o[i].kind) { F.cur = i % (OBJ - 1); memset(&F.o[i], 0, sizeof F.o[i]); F.o[i].kind = kind; return i; } } return 0; }
static void f_rel(u32 h) { if (h >= OBJ) { F.bad++; return; } if (F.o[h].kind == 1) for (u32 i = 1; i < OBJ; i++) if (F.o[i].kind == 4 && F.o[i].of == h) F.o[i].kind = 0; if (F.o[h].kind == 2 && F.o[h].zsnap) F.o[F.o[h].zsnap].kind = 0; F.o[h].kind = 0; }
static u32 f_texc(void* u, rsx_be_format f, u32 w, u32 h, u32 m, u32 fa, u32 r, u32 rf) { (void)u; const u32 i = f_alloc(3); one(1); one(i); one((u64)f << 32 | w); one((u64)h << 32 | m); one((u64)fa << 32 | r); one(rf); return i; }
static void f_texu(void* u, u32 t, u32 fa, u32 m, u32 w, u32 h, const void* p, u32 rb, u32 rows) { (void)u; if (F.o[t].kind != 3) F.bad++; F.h = mixb(F.h, p, (size_t)rb * rows); F.o[t].content = F.h; one((u64)t << 32 | fa); one((u64)m << 32 | w); one(h); }
static void f_texr(void* u, u32 t) { (void)u; one(3); one(t); f_rel(t); }
static u32 f_colc(void* u, rsx_be_format f, u32 w, u32 h, const void* s, u32 rb) { (void)u; const u32 i = f_alloc(1); F.o[i].w = w; F.o[i].h = h; one(4); one(i); one((u64)f << 32 | w); if (s) F.h = mixb(F.h, s, (size_t)rb * h); return i; }
static void f_colr(void* u, u32 s) { (void)u; if (F.o[s].kind != 1) F.bad++; one(5); one(s); f_rel(s); }
static void f_colw(void* u, u32 s, u32 x, u32 y, u32 w, u32 h, const void* p, u32 rb) { (void)u; if (F.o[s].kind != 1) F.bad++; one(6); one(s); one((u64)x << 32 | y); one(w); F.h = mixb(F.h, p, (size_t)rb * h); }
static u32 f_view(void* u, u32 s, u32 remap, u32 fmt) { (void)u; if (s >= OBJ || F.o[s].kind != 1) return 0; for (u32 i = 1; i < OBJ; i++) if (F.o[i].kind == 4 && F.o[i].of == s && F.o[i].remap == remap && F.o[i].fmt == fmt) return i; const u32 i = f_alloc(4); F.o[i].of = s; F.o[i].remap = remap; F.o[i].fmt = fmt; one(7); one(i); one(s); one((u64)remap << 32 | fmt); return i; }
static u32 f_zc(void* u, u32 w, u32 h) { (void)u; const u32 i = f_alloc(2); F.o[i].w = w; F.o[i].h = h; one(8); one(i); return i; }
static void f_zr(void* u, u32 z) { (void)u; if (F.o[z].kind != 2) F.bad++; one(9); one(z); f_rel(z); }
static u32 f_zs(void* u, u32 z, u32 w, u32 h) { (void)u; if (F.o[z].kind != 2) return 0; if (w > F.o[z].w) w = F.o[z].w; if (h > F.o[z].h) h = F.o[z].h; u32 s = F.o[z].zsnap; if (!s || F.o[s].w != w || F.o[s].h != h) { if (s) F.o[s].kind = 0; s = f_alloc(3); F.o[s].w = w; F.o[s].h = h; F.o[z].zsnap = s; } one(10); one((u64)z << 32 | s); return s; }
static u32 f_csr(void* u, u32 s, u32 w, u32 h) { (void)u; if (F.o[s].kind != 1 || F.o[s].snap || !w || !h || w > F.o[s].w || h > F.o[s].h) return 0; const u32 i = f_alloc(1); F.o[i].snap = 1; F.o[i].w = w; F.o[i].h = h; one(11); one((u64)s << 32 | i); return i; }
static u32 f_cs(void* u, u32 s) { return F.o[s].kind == 1 ? f_csr(u, s, F.o[s].w, F.o[s].h) : 0; }
static u32 f_pc(void* u, const char* a, const char* b, const rsx_be_render_state* rs, const rsx_vertex_layout_plan* l, u32 st, rsx_be_format f, u32 n) { (void)u; (void)rs; (void)l; F.h = mixb(F.h, a, strlen(a)); F.h = mixb(F.h, b, strlen(b)); one((u64)st << 32 | n); one(f); return ++F.pipes; }
static void f_pr(void* u, u32 p) { (void)u; one(12); one(p); }
static void f_bt(void* u, const u32* s, u32 n, u32 z) { (void)u; for (u32 i = 0; i < n; i++) F.rt[i] = s[i]; F.nrt = n; F.z = z; }
static void f_bp(void* u, u32 p) { (void)u; F.pipe = p; }
static void f_bv(void* u, const void* d, u32 n) { (void)u; F.vs = (const u8*)d; F.vsb = n; F.groups = 0; }
static void f_rows(void* u, u64 g) { (void)u; F.groups = g; }
static void f_bps(void* u, const void* d, u32 n) { (void)u; F.ps = (const u8*)d; F.psb = n; }
static void f_btx(void* u, const u32* t, const rsx_be_sampler_desc* s, u32 m) { (void)u; F.tmask = m; for (u32 i = 0; i < 16; i++) if (m >> i & 1) { F.tex[i] = t[i]; F.h = mixb(F.h, &s[i], sizeof s[i]); } }
static void f_vp(void* u, float x, float y, float w, float h) { (void)u; const float v[4] = { x, y, w, h }; F.h = mixb(F.h, v, 16); }
static void f_sc(void* u, u32 x, u32 y, u32 w, u32 h) { (void)u; const u32 v[4] = { x, y, w, h }; F.h = mixb(F.h, v, 16); }
static void f_st(void* u, u32 r) { (void)u; one(r); }
static void f_bl(void* u, const float c[4]) { (void)u; F.h = mixb(F.h, c, 16); }
static void f_bias(void* u, float a, float b, u32 c) { (void)u; const float v[2] = { a, b }; F.h = mixb(F.h, v, 8); one(c); }
static void f_state(void)
{
    one(20); F.draws++;
    for (u32 i = 0; i < F.nrt; i++) { if (F.rt[i] >= OBJ || F.o[F.rt[i]].kind != 1) F.bad++; one(F.rt[i]); }
    if (F.z && F.o[F.z].kind != 2) F.bad++;
    one((u64)F.z << 32 | F.pipe);
    if (F.vs && F.vsb) { for (u32 g = 0; g < 64; g++) if (!F.groups || (F.groups >> g & 1)) F.h = mixb(F.h, F.vs + g * 128, 128); F.h = mixb(F.h, F.vs + 8192, F.vsb - 8192); }
    if (F.ps && F.psb) F.h = mixb(F.h, F.ps, F.psb);
    for (u32 i = 0; i < 16; i++) if (F.tmask >> i & 1) { const u32 t = F.tex[i]; if (t >= OBJ || !F.o[t].kind) F.bad++; one((u64)i << 32 | t); }
}
static void f_draw(void* u, rsx_topology t, const void* v, u32 n, u32 st, const u32* ix, u32 ni) { (void)u; f_state(); one(t); F.h = mixb(F.h, v, (size_t)n * st); if (ix) F.h = mixb(F.h, ix, (size_t)ni * 4); }
static void f_dres(void* u, rsx_topology t, u32 vo, u32 n, u32 st, u32 io, u32 ni) { (void)u; f_state(); one(t); F.h = mixb(F.h, F.geo + vo, (size_t)n * st); (void)io; one(ni); }
static void f_dinp(void* u, rsx_topology t, const rsx_be_inplace* d, const u32* l, u32 n) { (void)u; f_state(); one(t); one(d->n_raw); for (u32 i = 0; i < d->n_raw; i++) F.h = mixb(F.h, d->range[i].p, d->range[i].bytes); if (l) F.h = mixb(F.h, l, (size_t)n * 4); }
static void f_chk(void* u, const rsx_be_inplace* d, const void* e, u32 st, const u32* ids, u32 n) { (void)u; one(21); one(d->n_raw); for (u32 i = 0; i < d->n_raw; i++) F.h = mixb(F.h, d->range[i].p, d->range[i].bytes); F.h = mixb(F.h, e, (size_t)st * n); F.h = mixb(F.h, ids, (size_t)n * 4); }
static int f_rdy(void* u) { (void)u; return 1; }
static int f_have(void* u, u32 p, rsx_topology t, const rsx_be_inplace* d) { (void)u; (void)p; (void)t; (void)d; return 1; }
static void f_cc(void* u, u32 s, const float c[4]) { (void)u; if (F.o[s].kind != 1) F.bad++; one(22); one(s); F.h = mixb(F.h, c, 16); }
static void f_cz(void* u, u32 z, u32 fl, float d, u8 s) { (void)u; if (F.o[z].kind != 2) F.bad++; one(23); one((u64)z << 32 | fl); F.h = mixb(F.h, &d, 4); one(s); }
static void f_present(void* u, u32 s) { (void)u; if (F.o[s].kind != 1) F.bad++; one(24); one(s); F.presents++; __atomic_store_n(&F.done_ref, F.passed_ref, __ATOMIC_RELEASE); }
static void f_read(void* u, u32 s, u32 x, u32 y, u32 w, u32 h, void* out, u32 p) { (void)u; if (F.o[s].kind != 1) F.bad++; one(25); one(s); (void)x; (void)y; (void)w; for (u32 i = 0; i < h * p; i++) ((u8*)out)[i] = (u8)(F.h >> (i & 7) * 8); }
static void f_sub(void* u, u32 r) { (void)u; (void)r; F.idles++; __atomic_store_n(&F.done_ref, F.passed_ref, __ATOMIC_RELEASE); }
static int f_ga(void* u, u32 n, u32* off, void** p) { (void)u; const u32 k = (n + 255) & ~255u; u32 o = __atomic_fetch_add(&F.geo_n, k, __ATOMIC_RELAXED); if (o + k > sizeof F.geo) return -1; *off = o; *p = F.geo + o; return 0; }
static void f_gf(void* u, u32 off, u32 n) { (void)u; one(26); one((u64)off << 32 | n); }

static void stg_hook_present(const rsx_draw_backend* r, u32 s, int host) { (void)host; r->present(r->user, s); }
static void stg_hook_thread(int start) { (void)start; }
static int stg_hook_want(void) { return -1; }
static unsigned long long stg_hook_driver_wait(void) { return 0; }
/* the mapped constants: given back a few hundred draws later, as a card would; the bytes are read (hashed) at the draw and at the return */
static void stg_cb_release(u64 to); static u64 T_from, T_end[300], T_n; static int T_on;
static u64 stg_hook_cb_early(void) { return 0; }
static u8* stg_hook_cb_open(u32 bytes, u32* align) { *align = 64; return (u8*)malloc(bytes); }
static void stg_hook_cb_bind(const u8* vs, u32 voff, u32 vsb, const u8* ps, u32 poff, u32 psb, u64 from, u64 to)
{
    (void)voff; (void)poff; f_bv(NULL, vs, vsb); f_bps(NULL, ps, psb);
    const u64 old = T_end[T_n % 300u]; T_end[T_n++ % 300u] = to; T_from = from; T_on = 1; if (old) stg_cb_release(old);
}
static void stg_hook_cb_flush(void) { memset(T_end, 0, sizeof T_end); if (T_on) stg_cb_release(T_from); }
void rsx_draw_engine_set_staged(int on) { (void)on; F.passed_ref = F.seen_ref; }
#include "../rsx_be_stage.h"

static const rsx_draw_backend T = { .submit_and_wait = f_sub, .texture_create = f_texc, .texture_upload = f_texu, .texture_release = f_texr, .color_target_create = f_colc,
    .color_target_release = f_colr, .color_target_write = f_colw, .surface_view = f_view, .depth_target_create = f_zc, .depth_target_release = f_zr, .depth_snapshot = f_zs,
    .pipeline_create = f_pc, .pipeline_release = f_pr, .bind_targets = f_bt, .bind_pipeline = f_bp, .bind_vs_constants = f_bv, .bind_ps_constants = f_bps, .vs_constant_rows = f_rows,
    .bind_textures = f_btx, .set_viewport = f_vp, .set_scissor = f_sc, .set_stencil_ref = f_st, .set_blend_color = f_bl, .set_depth_bias = f_bias, .draw = f_draw,
    .clear_color = f_cc, .clear_depth_stencil = f_cz, .present = f_present, .readback = f_read, .color_snapshot = f_cs, .color_snapshot_rect = f_csr, .geom_alloc = f_ga, .geom_free = f_gf,
    .draw_resident = f_dres, .inplace_ready = f_rdy, .draw_inplace = f_dinp, .check_inplace = f_chk, .inplace_have = f_have };

#ifndef _WIN32
void ps3_gpu_range_note(void) {}      /* runtime/spu/spu_vm_pagemap.c, not wanted here */
void ps3_gpu_range_did(void) {}
#endif
static u32 rs = 1; static u32 rnd(u32 n) { rs ^= rs << 13; rs ^= rs >> 17; rs ^= rs << 5; return n ? rs % n : rs; }
static void fill(void* p, size_t n) { u32 x = rnd(0); for (size_t i = 0; i < n; i++) { ((u8*)p)[i] = (u8)(x >> 11); x = x * 1664525u + 1013904223u; } }
static void pass_ref(u64 a, u64 b) { (void)b; F.passed_ref = (u32)a; }

int main(int argc, char** argv)
{
    rs = argc > 1 ? (u32)atoi(argv[1]) * 7919u + 1u : 1u; const u32 pics = argc > 2 ? (u32)atoi(argv[2]) : 200u;
#ifdef _WIN32
    if (argc > 3) SetEnvironmentVariableA("RSX_STAGE", argv[3]), _putenv_s("RSX_STAGE", argv[3]);
#else
    if (argc > 3) setenv("RSX_STAGE", argv[3], 1);
#endif
    const rsx_draw_backend* b = stg_table(&T); void* U = b->user;
    stg_start();
    static u8 vs[8192 + 48], ps[4096], big[6u << 20], back[4096]; static u32 idx[4096];
    u32 col[6], z[3], tx[24], pipe[8], fb[6] = { 0 }, zs[3] = { 0 }; u64 seen = 0;
    float zero[4] = { 0, 0, 0, 1 };
    for (u32 i = 0; i < 6; i++) col[i] = b->color_target_create(U, RSX_BE_FMT_R8G8B8A8, 64, 64, i & 1 ? big : NULL, 256);
    for (u32 i = 0; i < 3; i++) z[i] = b->depth_target_create(U, 64 << i, 64);
    for (u32 i = 0; i < 24; i++) tx[i] = b->texture_create(U, RSX_BE_FMT_R8G8B8A8, 16, 16, 1, 1, i, 5);
    for (u32 i = 0; i < 8; i++) { char s[16]; snprintf(s, sizeof s, "p%u", i); pipe[i] = b->pipeline_create(U, s, "ps", NULL, NULL, 16, RSX_BE_FMT_R8G8B8A8, 1); }
    for (u32 f = 0; f < pics; f++) {
        const u32 nd = rnd(9) == 0 ? 0 : 1 + rnd(400);
        for (u32 d = 0; d < nd; d++) {
            const u32 what = rnd(200), t = rnd(6), k = rnd(3);
            if (what == 0) { if (fb[t]) b->texture_release(U, fb[t]); fb[t] = 0; b->color_target_release(U, col[t]); col[t] = b->color_target_create(U, RSX_BE_FMT_R8G8B8A8, 32 + rnd(64), 32 + rnd(64), NULL, 0); }
            else if (what == 1) { const u32 old = zs[k]; b->depth_target_release(U, z[k]); if (old) b->texture_release(U, old); zs[k] = 0; z[k] = b->depth_target_create(U, 40 + rnd(90), 64); }
            else if (what == 2) { b->texture_release(U, tx[t]); tx[t] = b->texture_create(U, RSX_BE_FMT_R8G8B8A8, 16, 16, 1, 1, f, d); }
            else if (what < 6) { const u32 n = rnd(40) ? 1024u : 5u << 20; fill(big, 1024); b->texture_upload(U, tx[rnd(24)], 0, 0, 16, 16, big, n / 16, 16); }
            else if (what == 6) { fill(big, 256 * 8); b->color_target_write(U, col[t], 1, 2, 64, 8, big, 256); }
            else if (what == 7) { b->readback(U, col[t], 0, 0, 16, 16, back, 64); seen = mixb(seen, back, 1024); }
            else if (what == 8) b->clear_color(U, col[t], zero);
            else if (what == 9) b->clear_depth_stencil(U, z[k], 3, 1.0f, (u8)d);
            else if (what == 10) { const u32 n = b->color_snapshot(U, col[t]); if (fb[t]) b->texture_release(U, fb[t]); fb[t] = n; }
            else if (what == 11) { const u32 n = b->depth_snapshot(U, z[k], 20 + rnd(3) * 50, 64); if (zs[k] && zs[k] != n) b->texture_release(U, zs[k]); zs[k] = n; }
            else if (what == 12) { F.seen_ref++; if (b->in_order) b->in_order(U, pass_ref, F.seen_ref, 0); else pass_ref(F.seen_ref, 0); }
            else if (what == 13 && b->in_order) { b->submit_and_wait(U, 0); for (u32 n = 0; __atomic_load_n(&F.done_ref, __ATOMIC_ACQUIRE) < 1u && n < 1u; n++) {} }
            else if (what == 14) { const u32 p = rnd(8); b->pipeline_release(U, pipe[p]); pipe[p] = b->pipeline_create(U, "again", "ps", NULL, NULL, 16, RSX_BE_FMT_R8G8B8A8, 1); }
            u32 tex[16] = { 0 }; rsx_be_sampler_desc sm[16]; memset(sm, 0, sizeof sm); u32 m = 0;
            for (u32 i = 0; i < 16; i++) if (rnd(3) == 0) {
                const u32 w = rnd(8); u32 h = tx[rnd(24)];
                if (w == 0) h = b->surface_view(U, col[(t + 1) % 6], rnd(4), 5);
                else if (w == 1 && fb[t]) h = b->surface_view(U, fb[t], rnd(3), 5);
                else if (w == 2 && zs[k]) h = zs[k];
                else if (w == 3) h = col[(t + 2) % 6];
                tex[i] = h; m |= 1u << i; memset(&sm[i], (int)rnd(200), sizeof sm[i]);
            }
            fill(vs, sizeof vs); fill(ps, 256); const u32 rt[4] = { col[t], col[(t + 3) % 6], 0, 0 };
            b->bind_targets(U, rt, 1 + rnd(2), rnd(4) ? z[k] : 0); b->bind_pipeline(U, pipe[rnd(8)]);
            b->bind_vs_constants(U, vs, sizeof vs); b->vs_constant_rows(U, rnd(6) ? (u64)rnd(0) << 32 | rnd(0) : rnd(2) ? ~0ull : 0ull);
            b->bind_ps_constants(U, ps, 16u * rnd(17)); b->bind_textures(U, tex, sm, m);
            b->set_viewport(U, 0, 0, (float)d, 1); b->set_scissor(U, d, 0, 1, 1); b->set_stencil_ref(U, d); b->set_blend_color(U, zero); b->set_depth_bias(U, 1, (float)f, 24);
            const u32 how = rnd(4), n = 1 + rnd(300);
            for (u32 i = 0; i < n; i++) idx[i] = rnd(0);
            if (how == 0) { fill(big, n * 16); b->draw(U, RSX_TOPOLOGY_TRIANGLES, big, n, 16, rnd(2) ? idx : NULL, n); }
            else if (how == 1) { u32 off = 0; void* p = NULL; if (F.geo_n + 8192 < sizeof F.geo && !b->geom_alloc(U, n * 16, &off, &p)) { fill(p, n * 16); b->draw_resident(U, RSX_TOPOLOGY_TRIANGLES, off, n, 16, 0, 0); if (rnd(2)) b->geom_free(U, off, n * 16); } }
            else { rsx_be_inplace g; memset(&g, 0, sizeof g); g.nslots = 3; g.type[0] = (u8)rnd(8); g.n_raw = rnd(3); fill(big, 4096); for (u32 i = 0; i < g.n_raw; i++) { g.range[i].p = big + i * 100; g.range[i].bytes = 1 + rnd(3000); g.range[i].ea = i; }
                if (how == 2) { if (!b->inplace_have(U, pipe[0], RSX_TOPOLOGY_TRIANGLES, &g)) {} b->draw_inplace(U, RSX_TOPOLOGY_TRIANGLES, &g, rnd(2) ? idx : NULL, n); }
                else { b->draw(U, RSX_TOPOLOGY_TRIANGLES, big, n, 16, NULL, 0); b->check_inplace(U, &g, big, 16, idx, n); } }
            memset(big, 0xDD, 4096); memset(vs, 0xDD, sizeof vs); memset(ps, 0xDD, sizeof ps);         /* nothing may still point here */
        }
        b->present(U, col[f % 6]);
    }
    if (b->shutdown) b->shutdown(U);
    printf("hash %016llX read %016llX calls %llu draws %llu presents %llu bad %llu\n", (unsigned long long)F.h, (unsigned long long)seen, (unsigned long long)F.calls, (unsigned long long)F.draws, (unsigned long long)F.presents, (unsigned long long)F.bad);
    return F.bad != 0;
}
