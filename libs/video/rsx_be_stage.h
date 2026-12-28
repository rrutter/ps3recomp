/* The render thread in two stages (RSX_STAGE): the reading stage walks the command stream and works the draws out, the
 * drawing stage makes the backend's calls. The cut is the engine's table of backend calls (rsx_draw_backend): the engine
 * gets the table below instead of the real one, every call is written into a ring with its arguments and the bytes they
 * point to, and the drawing stage makes the same calls in the same order on the real table.
 *
 * Included by rsx_vulkan_backend.c only (and by tests/test_be_stage.c with a table of its own). The includer has
 * rsx_draw_engine.h and the Win32 names (win32_compat.h off Windows) and defines, before the include:
 *   static void stg_hook_present(const rsx_draw_backend* r, u32 surface, int host);
 *       a present on the drawing stage; host: the host asked for it (rsx_vulkan_backend_present), both halves at once
 *   static void stg_hook_thread(int start);       the drawing stage's thread begins / ends
 *   static int stg_hook_want(void);               1 / 0: on / off wanted from the next picture on, -1: nothing said (tests)
 *   static u64 stg_hook_driver_wait(void);        ticks the drawing stage has waited for the driver so far
 *   static u8* stg_hook_cb_open(u32 bytes, u32* align);     a constants buffer both stages see (RSX_STAGE_CB), NULL: not possible
 *   static void stg_hook_cb_bind(const u8* vs, u32 voff, u32 vsb, const u8* ps, u32 poff, u32 psb, u64 from, u64 to);
 *       in place of bind_vs_constants and bind_ps_constants: the blocks lie in that buffer; the stretch from..to is in use
 *       until the card is done with the last draw that reads it. The backend then calls stg_cb_release(to).
 *   static void stg_hook_cpu(int cpu);            the calling thread on that processor alone; -1: where it was
 *   static u64 stg_hook_process_100ns(void);      processor time of the whole program, 0 = not known
 *   static void stg_hook_cb_flush(void);          everything drawn so far is submitted, waited for and given back
 *
 * RSX_STAGE=0  (default) nothing of this: the engine has the real table
 *          =1  the ring, played at once by the same thread (a test of the records alone)
 *          =2  the drawing stage on a thread of its own
 * RSX_STAGE_AB=<s>     turns of s seconds, on and off, changed at a present with the ring empty
 * RSX_STAGE_AHEAD=0|1  0 (default): the present is waited for, as today: the reading stage never works on a picture before
 *                      the one before is with the display. 1: it goes on, but at most one present is behind.
 * RSX_STAGE_MB=<n>     the ring's size (default 64); RSX_STAGE_SPIN=<us> looks that long before sleeping (default 20);
 * RSX_STAGE_WAKE=<n>   wakes the drawing stage after n records (default 128)
 * RSX_STAGE_STATES=<state>|<state>|...  with RSX_STAGE_AB=<s>: that many seconds of each state in turn, for ever. A state is off, or on with any of
 *                      ,spin=<us> ,wake=<n> ,cpu=<n> (the drawing stage on that processor alone) ,cb=0|1 (constants in place; needs RSX_STAGE_CB=1).
 *                      What a state does not say is as the RSX_STAGE_... settings have it. Unset: on and off, as before.
 * RSX_STAGE_CHECK=1    both stages hash every call with its bytes, compared at each present
 * RSX_STAGE_PLANT=1    a test of the check: every 100,000th draw's constants are spoiled on the way
 * RSX_STAGE_POISON=1   constant rows the vertex program does not read are filled with set bits on the drawing stage
 * RSX_STAGE_JITTER=1   random pauses in either stage
 * RSX_STAGE_CB=1       (default 0) the constants do not go through the ring: the reading stage writes the rows a draw reads
 *                      once, into a mapped buffer (RSX_STAGE_CB_MB, default 64), the ring carries where they are.
 * RSX_STAGE_CB_AB=<s>  that in turns, beside RSX_STAGE itself steady. With the check, the bytes are hashed out of the buffer when
 *                      the draw is made, and once more when the card is done with them; RSX_STAGE_PLANT=4 spoils a byte between.
 *
 * Who owns what
 *   the ring's write end, the numbers given out (v_*, obj), have[].asked   the reading stage
 *   v_real, the blocks, everything inside the real backend                 the drawing stage
 *   CALL records: the reading stage's own memory, lent until the record is played (it waits)
 * A direct turn (off) uses both sides from the reading stage, with the ring empty and the other thread asleep.
 *
 * Handles. What is made seldom (textures, targets, pipelines) is made by a CALL and keeps the real number. What is asked for
 * in every picture (views, snapshots) gets a number here, STG_V | n, and the drawing stage keeps the real one beside it. */
#ifndef PS3RECOMP_RSX_BE_STAGE_H
#define PS3RECOMP_RSX_BE_STAGE_H

#define STG_V       0x80000000u
#define STG_REAL    2048u                   /* real handles are below (VK_ENG_MAX_OBJ) */
#define STG_VIRT    8192u
#define STG_HAVE    8192u                   /* programs of the in-place kind, a power of two */
#define STG_PIPES   8193u
#define STG_VS_MAX  (520u * 16u)
#define STG_PS_MAX  65536u
#define STG_CBQ     8192u                   /* check: constants in use, a power of two */
#define STG_ALIGN(n) (((u32)(n) + 15u) & ~15u)

enum { SO_SKIP = 1, SO_STATE, SO_DRAW, SO_DRAW_RES, SO_DRAW_INP, SO_CHECK_INP, SO_WARM_INP, SO_CLEAR_COLOR, SO_CLEAR_DS, SO_PRESENT,
       SO_SUBMIT, SO_VIEW, SO_CSNAP, SO_ZSNAP, SO_REL_TEX, SO_REL_COLOR, SO_REL_DEPTH, SO_REL_PIPE, SO_UPLOAD, SO_CWRITE,
       SO_GEOM_FREE, SO_FN, SO_ASK, SO_CALL, SO_N };
enum { SW_CREATE = 0, SW_READBACK, SW_SUBMIT, SW_QUESTION, SW_BIG, SW_END, SW_N };        /* why the reading stage waited for an empty ring */
static const char* const s_stg_why[SW_N] = { "something made", "read back", "submit and wait", "question", "too big for the ring", "turn or end" };
enum { SB_TARGETS = 1, SB_PIPE = 2, SB_VS = 4, SB_ROWS = 8, SB_PS = 16, SB_TEX = 32, SB_VTEX = 64, SB_VP = 128, SB_SC = 256,
       SB_STENCIL = 512, SB_DB = 1024, SB_BLEND = 2048, SB_BIAS = 4096 };

typedef struct { u32 bytes, op, st, pad; } stg_rec;         /* bytes: all of it; st: of the state in front of the call */
typedef struct {
    u32 set, rt[RSX_BE_MAX_COLOR_TARGETS], nrt, depth, pipeline;
    u32 vs_bytes, ps_bytes, tex_mask, vtex_mask;
    u64 groups;
    float vp[4]; u32 sc[4];
    float db[2], blend[4], bias[2];
    u32 bias_bits, stencil, vs_sent, cb;                    /* cb: the constants lie in the mapped buffer, from cb_a to cb_b */
    u32 cb_vs, cb_ps; u64 cb_a, cb_b;
} stg_state;
typedef struct { u32 h; rsx_be_sampler_desc s; } stg_tex;

typedef struct { u8 kind, snap; u32 w, h; u32 view0, zsnap, zw, zh; } stg_obj;                    /* kind: 1 colour 2 depth */
typedef struct { u8 kind; u32 owner, remap, fmt, next; } stg_virt;                                /* kind: 1 view 2 snapshot */
typedef struct { u64 k0, k1; u32 pipeline, asked; u32 ready; } stg_have;

typedef void (*stg_fn)(u64, u64);
extern volatile unsigned g_stats_turn;      /* spu_workload.c: 0 = no turns of different lengths */

static struct {
    int mode, run, want, ahead, check, plant, poison, jitter;
    double ab;
    u32 spin_us, wake_n;
    u32 spin_d; int cpu_d;                  /* the state in force: how long the drawing stage looks at an empty ring, its processor (-1: any) */
    struct { int on, cpu, cb; u32 spin, wake; char name[48]; } sts[8]; u32 n_sts; int cur;
    const rsx_draw_backend* r;
    rsx_draw_backend be;                    /* what the engine is given */
    u8* buf; u64 cap;
    /* the reading stage */
    u64 w, seen_r; u32 unwoken, rec_at_bytes; u8* rec_at;
    stg_state st; const void* vs; const void* ps;
    stg_tex tex[RSX_BE_MAX_TEXTURES], vtex[RSX_BE_MAX_VERTEX_TEXTURES];
    stg_obj obj[STG_REAL + STG_VIRT]; stg_virt virt[STG_VIRT]; u32 v_next, v_live;
    int zsnap_ok, geo_seen;
    u8 cold[STG_PIPES];
    stg_have have[STG_HAVE]; u32 n_have;
    u32 pic; u64 prev_present; int host;
    u64 hr; u32 nr; u32 rnd_r; u64 draws;
    double turn_t0;
    /* counters: reading stage */
    struct { u64 recs, bytes, state, vs, raw, full, full_t, wait[SW_N], wait_t[SW_N], pres_t, wakes, no_number, ring_max, ring_sum, views_new, asks, not_ready, cb, cb_full, cb_full_t, cb_max; u32 pics; } c;
    int cb_want, cb_on; double cb_ab; u8* cb; u64 cb_size, cb_w; u32 cb_align; int cb_wrote;        /* the mapped constants (RSX_STAGE_CB): written up to cb_w */
    /* shared */
    char pad0[64];
    u64 pub;                                /* written up to here (release) */
    char pad1[64];
    u64 rd;                                 /* played up to here */
    char pad2[64];
    u32 asleep, pwait; u64 ptarget; u32 quit, parked;
    u64 cb_done;                            /* given back up to here */
    char pad3[64];
    CRITICAL_SECTION m; CONDITION_VARIABLE c_data, c_room;
    HANDLE th; int locks;
    /* the drawing stage */
    u32 v_real[STG_VIRT];
    _Alignas(64) u8 vsblk[STG_VS_MAX]; _Alignas(64) u8 psblk[STG_PS_MAX];
    u64 hd; u32 nd; u32 rnd_d;
    u64 cpu_last;
    struct { u64 awake, cpu, lain, busy, sleeps, timeouts, mismatch, compared, failed, dead, planted, cb_looked, cb_changed, cb_missed; } d;
    struct { u64 h, a, b, groups; u32 vs, ps, vsb, psb, sent; } cbq[STG_CBQ]; u32 cbq_r, cbq_w; u64 cb_seen;
    long long qpf;
} s_stg;

static long long stg_now(void) { LARGE_INTEGER t; QueryPerformanceCounter(&t); return t.QuadPart; }
static double stg_ms(u64 ticks) { return (double)ticks * 1000.0 / (double)s_stg.qpf; }
static u64 stg_mix(u64 h, u64 v) { h ^= v; h *= 0x9E3779B97F4A7C15ull; return h ^ (h >> 29); }
static u64 stg_mixb(u64 h, const void* p, size_t n)
{
    const u8* b = (const u8*)p; u64 v;
    h = stg_mix(h, n);
    for (; n >= 8; b += 8, n -= 8) { memcpy(&v, b, 8); h = stg_mix(h, v); }
    if (n) { v = 0; memcpy(&v, b, n); h = stg_mix(h, v); }
    return h;
}
static u32 stg_rnd(u32* s) { u32 x = *s ? *s : 2463534242u; x ^= x << 13; x ^= x >> 17; x ^= x << 5; return *s = x; }
#define STG_INC(x) __atomic_fetch_add(&(x), 1ull, __ATOMIC_RELAXED)
#define STG_GET(x) ((unsigned long long)__atomic_load_n(&(x), __ATOMIC_RELAXED))
static void stg_pause(u32* s)
{
    const u32 x = stg_rnd(s);
    if ((x & 4095u) == 0) Sleep(1 + ((x >> 12) & 3u));
    else if ((x & 127u) == 0) { const long long t = stg_now() + s_stg.qpf / 20000; while (stg_now() < t) YieldProcessor(); }
}

/* ---- the calls' hash, the same functions on both sides ---- */
static u64 stg_h_state(u64 h, const stg_state* s, const u8* vs, const u8* ps, const stg_tex* tex, const stg_tex* vtex)
{
    h = stg_mix(h, 0x5747ull << 32 | s->set);
    if (s->set & SB_TARGETS) { h = stg_mix(h, (u64)s->nrt << 32 | s->depth); h = stg_mixb(h, s->rt, sizeof s->rt); }
    if (s->set & SB_PIPE) h = stg_mix(h, s->pipeline);
    if (s->set & SB_VS) {
        h = stg_mix(h, s->vs_bytes);
        if (vs && s->vs_sent != s->vs_bytes) {              /* the rows that are read, then the rows behind the table */
            for (u32 g = 0; g < 64u; g++) if ((s->groups >> g) & 1u) h = stg_mixb(h, vs + g * 128u, 128u);
            h = stg_mixb(h, vs + 8192u, s->vs_bytes - 8192u);
        } else if (vs) h = stg_mixb(h, vs, s->vs_bytes);
    }
    if (s->set & SB_ROWS) h = stg_mix(h, s->groups);
    if ((s->set & SB_PS) && ps) h = stg_mixb(h, ps, s->ps_bytes);
    if (s->set & SB_TEX) { h = stg_mix(h, s->tex_mask); for (u32 u = 0; u < RSX_BE_MAX_TEXTURES; u++) if ((s->tex_mask >> u) & 1u) h = stg_mixb(h, &tex[u], sizeof tex[u]); }
    if (s->set & SB_VTEX) { h = stg_mix(h, s->vtex_mask); for (u32 u = 0; u < RSX_BE_MAX_VERTEX_TEXTURES; u++) if ((s->vtex_mask >> u) & 1u) h = stg_mixb(h, &vtex[u], sizeof vtex[u]); }
    if (s->set & SB_VP) h = stg_mixb(h, s->vp, sizeof s->vp);
    if (s->set & SB_SC) h = stg_mixb(h, s->sc, sizeof s->sc);
    if (s->set & SB_STENCIL) h = stg_mix(h, s->stencil);
    if (s->set & SB_DB) h = stg_mixb(h, s->db, sizeof s->db);
    if (s->set & SB_BLEND) h = stg_mixb(h, s->blend, sizeof s->blend);
    if (s->set & SB_BIAS) { h = stg_mixb(h, s->bias, sizeof s->bias); h = stg_mix(h, s->bias_bits); }
    return h;
}
static u64 stg_h_args(u64 h, u32 op, const u32* a, u32 n) { return stg_mixb(stg_mix(h, 0x4F50ull << 32 | op), a, (size_t)n * 4u); }
static u64 stg_h_inp(u64 h, const rsx_be_inplace* d)
{
    h = stg_mix(h, (u64)d->nslots << 32 | d->n_raw);
    h = stg_mixb(h, d->type, d->nslots); h = stg_mixb(h, d->size, d->nslots); h = stg_mixb(h, d->raw, d->nslots);
    h = stg_mixb(h, d->addr, (size_t)d->nslots * 4u);
    const u32 a[8] = { d->indexed, d->restart, d->index_offset, d->first, d->count, d->quads, d->index_raw, 0 };
    h = stg_mixb(h, a, sizeof a);
    for (u32 i = 0; i < d->n_raw; i++) { h = stg_mix(h, d->range[i].ea); h = stg_mixb(h, d->range[i].p, d->range[i].bytes); }
    return h;
}
#define STG_HR(expr) do { if (s_stg.check) { s_stg.hr = (expr); s_stg.nr++; } } while (0)
#define STG_HD(expr) do { if (s_stg.check) { s_stg.hd = (expr); s_stg.nd++; } } while (0)

/* ---- the drawing stage ---- */
static u32 stg_m(u32 h)                     /* the real handle */
{
    if (!(h & STG_V)) return h;
    const u32 r = s_stg.v_real[h & (STG_VIRT - 1u)];
    if (!r) STG_INC(s_stg.d.dead);
    return r;
}
/* The check reads out of the mapped buffer, which is write-combined: 16 bytes at a time without the cache a picture takes over a
 * second. Streaming loads fetch 64 at once. Both ends are aligned to 16. */
#if defined(__x86_64__) || defined(_M_X64)
#include <smmintrin.h>
__attribute__((target("sse4.1"))) static void stg_wc_get(u8* d, const u8* s, u32 n)
{
    _mm_mfence();
    for (u32 i = 0; i < n; i += 16u) _mm_store_si128((__m128i*)(void*)(d + i), _mm_stream_load_si128((__m128i*)(uintptr_t)(s + i)));
}
#else
static void stg_wc_get(u8* d, const u8* s, u32 n) { memcpy(d, s, n); }
#endif
/* The rows of one draw's blocks, fetched to the same places of a copy in ordinary memory. */
static void stg_cb_fetch(u8* dv, u8* dp, const u8* vs, const u8* ps, u32 vsb, u32 psb, u32 sent, u64 groups)
{
    if (sent != vsb) {
        for (u32 g = 0; g < 64u; g++) if ((groups >> g) & 1u) stg_wc_get(dv + g * 128u, vs + g * 128u, 128u);
        stg_wc_get(dv + 8192u, vs + 8192u, STG_ALIGN(vsb - 8192u));
    } else stg_wc_get(dv, vs, STG_ALIGN(vsb));
    stg_wc_get(dp, ps, STG_ALIGN(psb));
}
/* The constants of one draw as they lie in the mapped buffer: the rows that are read, the rows behind the table, the pixel block. */
static u64 stg_h_cb(const u8* vs, const u8* ps, u32 vsb, u32 psb, u32 sent, u64 groups)
{
    u64 h = 0x4342ull;
    if (sent != vsb) {
        for (u32 g = 0; g < 64u; g++) if ((groups >> g) & 1u) h = stg_mixb(h, vs + g * 128u, 128u);
        h = stg_mixb(h, vs + 8192u, vsb - 8192u);
    } else h = stg_mixb(h, vs, vsb);
    return stg_mixb(h, ps, psb);
}
/* The card is done with every draw whose constants end at `to` or before (drawing stage; the backend knows, by its fences). */
static void stg_cb_release(u64 to)
{
    if (!s_stg.cb || (long long)(to - s_stg.cb_done) <= 0) return;
    if (s_stg.check) for (; s_stg.cbq_r != s_stg.cbq_w; s_stg.cbq_r++) {
        const u32 i = s_stg.cbq_r & (STG_CBQ - 1u);
        if ((long long)(s_stg.cbq[i].b - to) > 0) break;
        s_stg.d.cb_looked++;
        stg_cb_fetch(s_stg.vsblk, s_stg.psblk, s_stg.cb + s_stg.cbq[i].vs, s_stg.cb + s_stg.cbq[i].ps, s_stg.cbq[i].vsb, s_stg.cbq[i].psb, s_stg.cbq[i].sent, s_stg.cbq[i].groups);
        if (stg_h_cb(s_stg.vsblk, s_stg.psblk, s_stg.cbq[i].vsb, s_stg.cbq[i].psb, s_stg.cbq[i].sent, s_stg.cbq[i].groups) != s_stg.cbq[i].h)
            if (STG_INC(s_stg.d.cb_changed) < 12u) fprintf(stderr, "[stage] CONSTANTS CHANGED while the card could still read them (at %llu)\n", (unsigned long long)s_stg.cbq[i].a);
    }
    __atomic_store_n(&s_stg.cb_done, to, __ATOMIC_RELEASE);
}
static void stg_play_state(const u8* p)
{
    const rsx_draw_backend* r = s_stg.r;
    stg_state s; memcpy(&s, p, sizeof s); p += STG_ALIGN(sizeof s);
    u32 tex[RSX_BE_MAX_TEXTURES] = { 0 }, vtex[RSX_BE_MAX_VERTEX_TEXTURES] = { 0 };
    rsx_be_sampler_desc ts[RSX_BE_MAX_TEXTURES], vs[RSX_BE_MAX_VERTEX_TEXTURES];
    stg_tex th[RSX_BE_MAX_TEXTURES], vh[RSX_BE_MAX_VERTEX_TEXTURES];
    memset(ts, 0, sizeof ts); memset(vs, 0, sizeof vs);
    const u8* vsrc = NULL; const u8* psrc = NULL;
    if ((s.set & SB_TEX)) for (u32 u = 0; u < RSX_BE_MAX_TEXTURES; u++) if ((s.tex_mask >> u) & 1u) { memcpy(&th[u], p, sizeof th[u]); p += sizeof th[u]; tex[u] = th[u].h; ts[u] = th[u].s; }
    if ((s.set & SB_VTEX)) for (u32 u = 0; u < RSX_BE_MAX_VERTEX_TEXTURES; u++) if ((s.vtex_mask >> u) & 1u) { memcpy(&vh[u], p, sizeof vh[u]); p += sizeof vh[u]; vtex[u] = vh[u].h; vs[u] = vh[u].s; }
    if (s.cb) { vsrc = s_stg.cb + s.cb_vs; psrc = s_stg.cb + s.cb_ps; }
    else if ((s.set & SB_VS) && s.vs_bytes) {
        vsrc = s_stg.vsblk;
        if (s.vs_sent == s.vs_bytes) { memcpy(s_stg.vsblk, p, s.vs_bytes); p += s.vs_bytes; }
        else {
            if (s_stg.poison) memset(s_stg.vsblk, 0xFF, 8192u);
            for (u32 g = 0; g < 64u; ) {
                if (!((s.groups >> g) & 1u)) { g++; continue; }
                u32 e = g + 1u; while (e < 64u && ((s.groups >> e) & 1u)) e++;
                memcpy(s_stg.vsblk + g * 128u, p, (size_t)(e - g) * 128u); p += (e - g) * 128u; g = e;
            }
            memcpy(s_stg.vsblk + 8192u, p, s.vs_bytes - 8192u); p += s.vs_bytes - 8192u;
        }
    }
    if (!s.cb && (s.set & SB_PS) && s.ps_bytes) { memcpy(s_stg.psblk, p, s.ps_bytes); psrc = s_stg.psblk; }
    if (s.cb && s_stg.check) {
        stg_cb_fetch(s_stg.vsblk, s_stg.psblk, vsrc, psrc, s.vs_bytes, s.ps_bytes, s.vs_sent, s.groups);
        STG_HD(stg_h_state(s_stg.hd, &s, s_stg.vsblk, s_stg.psblk, th, vh));
    } else STG_HD(stg_h_state(s_stg.hd, &s, vsrc, psrc, th, vh));
    if (s.cb && s_stg.check) {
        if (s_stg.cbq_w - s_stg.cbq_r >= STG_CBQ) s_stg.d.cb_missed++;
        else {
            const u32 i = s_stg.cbq_w++ & (STG_CBQ - 1u);
            s_stg.cbq[i].a = s.cb_a; s_stg.cbq[i].b = s.cb_b; s_stg.cbq[i].vs = s.cb_vs; s_stg.cbq[i].ps = s.cb_ps; s_stg.cbq[i].vsb = s.vs_bytes; s_stg.cbq[i].psb = s.ps_bytes;
            s_stg.cbq[i].sent = s.vs_sent; s_stg.cbq[i].groups = s.groups; s_stg.cbq[i].h = stg_h_cb(s_stg.vsblk, s_stg.psblk, s.vs_bytes, s.ps_bytes, s.vs_sent, s.groups);
            if (s_stg.plant == 4 && ++s_stg.cb_seen % 50000u == 0) { s_stg.cb[s.cb_ps] ^= 1u; s_stg.d.planted++; }
        }
    }
    if (s.set & SB_TARGETS) {
        u32 rt[RSX_BE_MAX_COLOR_TARGETS]; for (u32 i = 0; i < RSX_BE_MAX_COLOR_TARGETS; i++) rt[i] = i < s.nrt ? stg_m(s.rt[i]) : 0u;
        r->bind_targets(r->user, rt, s.nrt, stg_m(s.depth));
    }
    if (s.set & SB_PIPE) r->bind_pipeline(r->user, s.pipeline);
    if (s.cb) stg_hook_cb_bind(vsrc, s.cb_vs, s.vs_bytes, psrc, s.cb_ps, s.ps_bytes, s.cb_a, s.cb_b);
    else if (s.set & SB_VS) r->bind_vs_constants(r->user, vsrc, s.vs_bytes);
    if (s.set & SB_ROWS) r->vs_constant_rows(r->user, s.groups);
    if (!s.cb && (s.set & SB_PS)) r->bind_ps_constants(r->user, psrc, s.ps_bytes);
    if (s.set & SB_TEX) { for (u32 u = 0; u < RSX_BE_MAX_TEXTURES; u++) if (tex[u]) tex[u] = stg_m(tex[u]); r->bind_textures(r->user, tex, ts, s.tex_mask); }
    if (s.set & SB_VTEX) { for (u32 u = 0; u < RSX_BE_MAX_VERTEX_TEXTURES; u++) if (vtex[u]) vtex[u] = stg_m(vtex[u]); r->bind_vertex_textures(r->user, vtex, vs, s.vtex_mask); }
    if (s.set & SB_VP) r->set_viewport(r->user, s.vp[0], s.vp[1], s.vp[2], s.vp[3]);
    if (s.set & SB_SC) r->set_scissor(r->user, s.sc[0], s.sc[1], s.sc[2], s.sc[3]);
    if (s.set & SB_STENCIL) r->set_stencil_ref(r->user, s.stencil);
    if (s.set & SB_DB) r->set_depth_bounds(r->user, s.db[0], s.db[1]);
    if (s.set & SB_BLEND) r->set_blend_color(r->user, s.blend);
    if (s.set & SB_BIAS) r->set_depth_bias(r->user, s.bias[0], s.bias[1], s.bias_bits);
}
/* Records with bytes behind their numbers: a[] first (STG_ALIGN), then the bytes, each part from a multiple of 16. */
static const u8* stg_play_inp(const u8* q, rsx_be_inplace* d)
{
    memcpy(d, q, sizeof *d); q += STG_ALIGN(sizeof *d);
    for (u32 i = 0; i < d->n_raw; i++) { d->range[i].p = q; q += STG_ALIGN(d->range[i].bytes); }
    return q;
}
static void stg_play(const stg_rec* rec)
{
    const rsx_draw_backend* r = s_stg.r;
    const u8* p = (const u8*)rec + STG_ALIGN(sizeof *rec);
    if (s_stg.jitter) stg_pause(&s_stg.rnd_d);
    if (rec->st) stg_play_state(p);
    p += rec->st;
    u32 a[12];
#define STG_ARGS(n) memcpy(a, p, (n) * 4u)
    switch (rec->op) {
    case SO_SKIP: case SO_STATE: break;
    case SO_DRAW: {
        STG_ARGS(5); const u8* q = p + STG_ALIGN(20);
        const u32 vb = a[1] * a[2]; const u32* ix = a[3] ? (const u32*)(q + STG_ALIGN(vb)) : NULL;
        STG_HD(stg_mixb(stg_mixb(stg_h_args(s_stg.hd, SO_DRAW, a, 5), q, vb), ix, (size_t)a[4] * 4u));
        r->draw(r->user, (rsx_topology)a[0], q, a[1], a[2], ix, a[4]);
        break; }
    case SO_DRAW_RES:
        STG_ARGS(6); STG_HD(stg_h_args(s_stg.hd, SO_DRAW_RES, a, 6));
        r->draw_resident(r->user, (rsx_topology)a[0], a[1], a[2], a[3], a[4], a[5]);
        break;
    case SO_DRAW_INP: {
        STG_ARGS(3); rsx_be_inplace d; const u8* q = stg_play_inp(p + STG_ALIGN(12), &d);
        STG_HD(stg_mixb(stg_h_inp(stg_h_args(s_stg.hd, SO_DRAW_INP, a, 3), &d), q, (size_t)a[2] * 4u));
        r->draw_inplace(r->user, (rsx_topology)a[0], &d, a[1] ? (const u32*)q : NULL, a[2]);
        break; }
    case SO_CHECK_INP: {
        STG_ARGS(2); rsx_be_inplace d; const u8* q = stg_play_inp(p + STG_ALIGN(8), &d);
        const u8* ids = q + STG_ALIGN(a[0] * a[1]);
        STG_HD(stg_mixb(stg_mixb(stg_h_inp(stg_h_args(s_stg.hd, SO_CHECK_INP, a, 2), &d), q, (size_t)a[0] * a[1]), ids, (size_t)a[1] * 4u));
        r->check_inplace(r->user, &d, q, a[0], (const u32*)ids, a[1]);
        break; }
    case SO_WARM_INP: { STG_ARGS(1); rsx_be_inplace d; memcpy(&d, p + STG_ALIGN(4), sizeof d); r->warm_inplace(r->user, (rsx_topology)a[0], &d); break; }
    case SO_CLEAR_COLOR: {
        STG_ARGS(5); float c[4]; memcpy(c, a + 1, 16); STG_HD(stg_h_args(s_stg.hd, SO_CLEAR_COLOR, a, 5));
        r->clear_color(r->user, stg_m(a[0]), c);
        break; }
    case SO_CLEAR_DS: {
        STG_ARGS(4); float z; memcpy(&z, a + 2, 4); STG_HD(stg_h_args(s_stg.hd, SO_CLEAR_DS, a, 4));
        r->clear_depth_stencil(r->user, stg_m(a[0]), a[1], z, (u8)a[3]);
        break; }
    case SO_PRESENT: {
        STG_ARGS(4); u64 h; memcpy(&h, p + 16, 8);
        if (s_stg.check) {
            STG_INC(s_stg.d.compared);
            if (h != s_stg.hd || a[2] != s_stg.nd) {
                if (STG_INC(s_stg.d.mismatch) < 12u) fprintf(stderr, "[stage] CALLS DIFFER in picture %u: written %u calls %016llX, played %u calls %016llX\n", a[3], a[2], (unsigned long long)h, s_stg.nd, (unsigned long long)s_stg.hd);
                s_stg.hd = h;
            }
            s_stg.nd = 0;
        }
        stg_hook_present(r, stg_m(a[0]), (int)a[1]);
        break; }
    case SO_SUBMIT: STG_ARGS(1); STG_HD(stg_h_args(s_stg.hd, SO_SUBMIT, a, 1)); r->submit_and_wait(r->user, a[0]); break;
    case SO_VIEW: {
        STG_ARGS(4); STG_HD(stg_h_args(s_stg.hd, SO_VIEW, a, 4));
        const u32 s = stg_m(a[0]), v = s ? r->surface_view(r->user, s, a[1], a[2]) : 0u;
        if (!v) { if (STG_INC(s_stg.d.failed) < 12u) fprintf(stderr, "[stage] a view of %08X could not be made\n", a[0]); }
        s_stg.v_real[a[3] & (STG_VIRT - 1u)] = v;
        break; }
    case SO_CSNAP: {
        STG_ARGS(5); STG_HD(stg_h_args(s_stg.hd, SO_CSNAP, a, 5));
        const u32 s = stg_m(a[0]), v = a[1] ? r->color_snapshot_rect(r->user, s, a[2], a[3]) : r->color_snapshot(r->user, s);
        if (!v) { if (STG_INC(s_stg.d.failed) < 12u) fprintf(stderr, "[stage] a copy of target %08X could not be made\n", a[0]); }
        s_stg.v_real[a[4] & (STG_VIRT - 1u)] = v;
        break; }
    case SO_ZSNAP: {
        STG_ARGS(4); STG_HD(stg_h_args(s_stg.hd, SO_ZSNAP, a, 4));
        const u32 v = r->depth_snapshot(r->user, stg_m(a[0]), a[1], a[2]);
        if (!v) { if (STG_INC(s_stg.d.failed) < 12u) fprintf(stderr, "[stage] a copy of depth target %08X could not be made\n", a[0]); }
        s_stg.v_real[a[3] & (STG_VIRT - 1u)] = v;
        break; }
    case SO_REL_TEX: STG_ARGS(1); STG_HD(stg_h_args(s_stg.hd, SO_REL_TEX, a, 1)); r->texture_release(r->user, stg_m(a[0])); break;
    case SO_REL_COLOR: STG_ARGS(1); STG_HD(stg_h_args(s_stg.hd, SO_REL_COLOR, a, 1)); r->color_target_release(r->user, a[0]); break;
    case SO_REL_DEPTH: STG_ARGS(1); STG_HD(stg_h_args(s_stg.hd, SO_REL_DEPTH, a, 1)); r->depth_target_release(r->user, a[0]); break;
    case SO_REL_PIPE: STG_ARGS(1); STG_HD(stg_h_args(s_stg.hd, SO_REL_PIPE, a, 1)); r->pipeline_release(r->user, a[0]); break;
    case SO_UPLOAD: {
        STG_ARGS(7); const u8* q = p + STG_ALIGN(28); STG_HD(stg_mixb(stg_h_args(s_stg.hd, SO_UPLOAD, a, 7), q, (size_t)a[5] * a[6]));
        r->texture_upload(r->user, a[0], a[1], a[2], a[3], a[4], q, a[5], a[6]);
        break; }
    case SO_CWRITE: {
        STG_ARGS(6); const u8* q = p + STG_ALIGN(24); STG_HD(stg_mixb(stg_h_args(s_stg.hd, SO_CWRITE, a, 6), q, (size_t)a[4] * a[5]));
        r->color_target_write(r->user, stg_m(a[0]), a[1], a[2], a[3], a[4], q, a[5]);
        break; }
    case SO_GEOM_FREE: STG_ARGS(2); STG_HD(stg_h_args(s_stg.hd, SO_GEOM_FREE, a, 2)); r->geom_free(r->user, a[0], a[1]); break;
    case SO_FN: { stg_fn fn; u64 v[2]; memcpy(&fn, p, sizeof fn); memcpy(v, p + 16, 16); fn(v[0], v[1]); break; }
    case SO_ASK: {
        STG_ARGS(3); rsx_be_inplace d; memcpy(&d, p + STG_ALIGN(12), sizeof d);
        if (r->inplace_have(r->user, a[1], (rsx_topology)a[2], &d)) __atomic_store_n(&s_stg.have[a[0]].ready, 1u, __ATOMIC_RELEASE);
        break; }
    case SO_CALL: { void (*fn)(void*); void* arg; memcpy(&fn, p, sizeof fn); memcpy(&arg, p + 16, sizeof arg); STG_HD(stg_mix(s_stg.hd, SO_CALL)); fn(arg); break; }
    default: fprintf(stderr, "[stage] record %u is none\n", rec->op); break;
    }
#undef STG_ARGS
}
/* Everything written so far. Returns 0 when there was nothing. */
static int stg_play_ready(void)
{
    u64 rd = s_stg.rd; const u64 to = __atomic_load_n(&s_stg.pub, __ATOMIC_ACQUIRE);
    if (rd == to) return 0;
    while (rd != to) {
        const stg_rec* rec = (const stg_rec*)(s_stg.buf + (rd & (s_stg.cap - 1u)));
        const u32 n = rec->bytes;
        stg_play(rec);
        rd += n;
        __atomic_store_n(&s_stg.rd, rd, __ATOMIC_SEQ_CST);
        if (__atomic_load_n(&s_stg.pwait, __ATOMIC_SEQ_CST) && (long long)(rd - __atomic_load_n(&s_stg.ptarget, __ATOMIC_ACQUIRE)) >= 0) {
            EnterCriticalSection(&s_stg.m); WakeAllConditionVariable(&s_stg.c_room); LeaveCriticalSection(&s_stg.m);
        }
    }
    return 1;
}
/* A thread's processor time so far, 100 ns. */
static u64 stg_cpu_self(void)
{
    FILETIME a, b, k, u;
    if (!GetThreadTimes(GetCurrentThread(), &a, &b, &k, &u)) return 0;
    return (((u64)k.dwHighDateTime << 32) | k.dwLowDateTime) + (((u64)u.dwHighDateTime << 32) | u.dwLowDateTime);
}
static DWORD WINAPI stg_thread(LPVOID arg)
{
    (void)arg;
    stg_hook_thread(1);
    int cpu = -1; long long cpu_t = 0;
    for (;;) {
        const long long t0 = stg_now();
        int any = 0;
        while (stg_play_ready()) any = 1;
        const long long t1 = stg_now();
        if (any) __atomic_fetch_add(&s_stg.d.busy, (u64)(t1 - t0), __ATOMIC_RELAXED);
        int found = 0;
        const long long spin = s_stg.qpf * (long long)__atomic_load_n(&s_stg.spin_d, __ATOMIC_RELAXED) / 1000000;
        if (any && spin) while (stg_now() - t1 < spin) { if (__atomic_load_n(&s_stg.pub, __ATOMIC_ACQUIRE) != s_stg.rd) { found = 1; break; } YieldProcessor(); }
        if (any && spin) __atomic_fetch_add(&s_stg.d.awake, (u64)(stg_now() - t1), __ATOMIC_RELAXED);
        if (t1 - cpu_t > s_stg.qpf / 100) { cpu_t = t1; __atomic_store_n(&s_stg.d.cpu, stg_cpu_self(), __ATOMIC_RELAXED); }       /* a system call: a hundred times a second */
        { const int want = __atomic_load_n(&s_stg.cpu_d, __ATOMIC_ACQUIRE); if (want != cpu) { cpu = want; stg_hook_cpu(cpu); } }
        if (found) continue;
        EnterCriticalSection(&s_stg.m);
        __atomic_store_n(&s_stg.asleep, 1u, __ATOMIC_SEQ_CST);
        if (__atomic_load_n(&s_stg.pub, __ATOMIC_SEQ_CST) == s_stg.rd) {
            if (s_stg.quit) { LeaveCriticalSection(&s_stg.m); break; }
            __atomic_fetch_add(&s_stg.d.sleeps, 1ull, __ATOMIC_RELAXED);
            /* a few records may be written without a wake (RSX_STAGE_WAKE), so not for ever while a turn is on */
            if (!SleepConditionVariableCS(&s_stg.c_data, &s_stg.m, s_stg.parked ? INFINITE : 4u)) {
                __atomic_fetch_add(&s_stg.d.timeouts, 1ull, __ATOMIC_RELAXED);
                if (__atomic_load_n(&s_stg.pub, __ATOMIC_ACQUIRE) != s_stg.rd) __atomic_fetch_add(&s_stg.d.lain, 1ull, __ATOMIC_RELAXED);      /* fewer than a wake's records lay there */
            }
        }
        __atomic_store_n(&s_stg.asleep, 0u, __ATOMIC_SEQ_CST);
        LeaveCriticalSection(&s_stg.m);
    }
    stg_hook_thread(0);
    return 0;
}

/* ---- the reading stage: the ring ---- */
static void stg_wake(void)
{
    s_stg.unwoken = 0;
    __atomic_thread_fence(__ATOMIC_SEQ_CST);
    if (!__atomic_load_n(&s_stg.asleep, __ATOMIC_SEQ_CST)) return;
    s_stg.c.wakes++;
    EnterCriticalSection(&s_stg.m); WakeAllConditionVariable(&s_stg.c_data); LeaveCriticalSection(&s_stg.m);
}
/* Until the drawing stage has played up to `to`. Sleeps. */
static u64 stg_wait(u64 to)
{
    if (s_stg.mode == 1) { stg_play_ready(); return 0; }
    if ((long long)(__atomic_load_n(&s_stg.rd, __ATOMIC_ACQUIRE) - to) >= 0) return 0;
    const long long t0 = stg_now(), spin = s_stg.qpf * (long long)s_stg.spin_us / 1000000;
    stg_wake();
    while (stg_now() - t0 < spin) { if ((long long)(__atomic_load_n(&s_stg.rd, __ATOMIC_ACQUIRE) - to) >= 0) return (u64)(stg_now() - t0); YieldProcessor(); }
    EnterCriticalSection(&s_stg.m);
    __atomic_store_n(&s_stg.ptarget, to, __ATOMIC_RELEASE);
    __atomic_store_n(&s_stg.pwait, 1u, __ATOMIC_SEQ_CST);
    while ((long long)(__atomic_load_n(&s_stg.rd, __ATOMIC_SEQ_CST) - to) < 0) {
        if (SleepConditionVariableCS(&s_stg.c_room, &s_stg.m, 20u)) continue;
#ifdef _WIN32
        /* This thread owns the window. Should the driver, called from the other one, send it a message, it is answered here. */
        LeaveCriticalSection(&s_stg.m);
        { MSG msg; PeekMessageA(&msg, NULL, 0, 0, PM_NOREMOVE | PM_QS_SENDMESSAGE); }
        EnterCriticalSection(&s_stg.m);
#endif
        WakeAllConditionVariable(&s_stg.c_data);
    }
    __atomic_store_n(&s_stg.pwait, 0u, __ATOMIC_SEQ_CST);
    LeaveCriticalSection(&s_stg.m);
    return (u64)(stg_now() - t0);
}
static void stg_publish(int now)
{
#if defined(__x86_64__) || defined(_M_X64)
    if (s_stg.cb_wrote) { __asm__ volatile("sfence" ::: "memory"); s_stg.cb_wrote = 0; }       /* the mapped memory is write-combined: its bytes go out before the record */
#endif
    __atomic_store_n(&s_stg.pub, s_stg.w, __ATOMIC_RELEASE);
    if (s_stg.mode == 1) { stg_play_ready(); return; }
    if (now || ++s_stg.unwoken >= s_stg.wake_n) stg_wake();
}
static u32 stg_max(void) { return (u32)(s_stg.cap / 4u); }
/* Room for a record of at most n bytes, all in one piece. */
static u8* stg_room(u32 n)
{
    const u64 at = s_stg.w & (s_stg.cap - 1u), tail = s_stg.cap - at;
    const u64 need = tail < n ? tail + n : n;
    if (s_stg.cap - (s_stg.w - s_stg.seen_r) < need) {
        s_stg.seen_r = __atomic_load_n(&s_stg.rd, __ATOMIC_ACQUIRE);
        if (s_stg.cap - (s_stg.w - s_stg.seen_r) < need) {
            __atomic_store_n(&s_stg.pub, s_stg.w, __ATOMIC_RELEASE);
            s_stg.c.full++;
            u64 to = s_stg.w + need - s_stg.cap;
            const u64 quarter = s_stg.w - s_stg.cap / 4u * 3u;          /* some room at once, not record by record */
            if ((long long)(quarter - to) > 0) to = quarter;
            s_stg.c.full_t += stg_wait(to);
            s_stg.seen_r = __atomic_load_n(&s_stg.rd, __ATOMIC_ACQUIRE);
        }
    }
    if (tail < n) {
        stg_rec* k = (stg_rec*)(s_stg.buf + at);
        k->bytes = (u32)tail; k->op = SO_SKIP; k->st = 0; k->pad = 0;
        s_stg.w += tail;
    }
    return s_stg.buf + (s_stg.w & (s_stg.cap - 1u));
}
static u32 stg_state_bytes(void)
{
    if (!s_stg.st.set) return 0;
    stg_state* s = &s_stg.st;
    u32 n = STG_ALIGN(sizeof *s);
    if (s->set & SB_TEX) n += (u32)__builtin_popcount(s->tex_mask) * (u32)sizeof(stg_tex);
    if (s->set & SB_VTEX) n += (u32)__builtin_popcount(s->vtex_mask) * (u32)sizeof(stg_tex);
    s->vs_sent = 0;
    if ((s->set & SB_VS) && s->vs_bytes) {
        const u32 all = s->vs_bytes;
        s->vs_sent = (s->set & SB_ROWS) && s->groups && all > 8192u ? (u32)__builtin_popcountll(s->groups) * 128u + (all - 8192u) : all;
        if ((s->set & SB_ROWS) && s->groups == ~0ull) s->vs_sent = all;
        if (!s->cb) n += s->vs_sent;
    }
    if (!s->cb && (s->set & SB_PS)) n += s->ps_bytes;
    return STG_ALIGN(n);
}
static void stg_call(void (*fn)(void*), void* arg, int why);
static void stg_do_cb_flush(void* p) { (void)p; stg_hook_cb_flush(); }
/* A place in the mapped buffer for this draw's constants. The table's unread rows in front take no room: the block's start lies
 * that much earlier, over other draws' rows. No room: everything written so far is drawn, waited for and given back. */
static void stg_cb_take(void)
{
    stg_state* s = &s_stg.st;
    const u32 al = s_stg.cb_align, need = SB_VS | SB_PS;
    s->cb = 0;
    if ((s->set & need) != need || !s->vs_bytes || !s->ps_bytes) return;
    const int rows = (s->set & SB_ROWS) && s->groups && s->groups != ~0ull && s->vs_bytes > 8192u;
    const u32 front = rows ? (u32)__builtin_ctzll(s->groups) * 128u / al * al : 0u;
    for (int tries = 0; ; tries++) {
        u64 a = s_stg.cb_w; u32 at = (u32)(a & (s_stg.cb_size - 1u));
        u32 lead = front < at ? front : at;                                 /* both multiples of the alignment */
        u32 len = (s->vs_bytes - lead + al - 1u) / al * al + (s->ps_bytes + al - 1u) / al * al;
        if (at + len > s_stg.cb_size) { a += s_stg.cb_size - at; at = 0; lead = 0; len = (s->vs_bytes + al - 1u) / al * al + (s->ps_bytes + al - 1u) / al * al; }
        const u64 used = a + len - __atomic_load_n(&s_stg.cb_done, __ATOMIC_ACQUIRE);
        if (used <= s_stg.cb_size) {
            s->cb = 1; s->cb_a = a; s->cb_b = a + len; s->cb_vs = at - lead; s->cb_ps = at + (s->vs_bytes - lead + al - 1u) / al * al;
            s_stg.cb_w = a + len; if (used > s_stg.c.cb_max) s_stg.c.cb_max = used;
            return;
        }
        if (tries) return;                                                  /* through the ring, then */
        const u32 set = s->set; s->set = 0;                                 /* the call must not take this draw's state with it */
        const u64 w0 = s_stg.c.wait[SW_SUBMIT], t0 = s_stg.c.wait_t[SW_SUBMIT];
        stg_call(stg_do_cb_flush, NULL, SW_SUBMIT);
        s_stg.c.cb_full += s_stg.c.wait[SW_SUBMIT] - w0; s_stg.c.cb_full_t += s_stg.c.wait_t[SW_SUBMIT] - t0;
        s_stg.c.wait[SW_SUBMIT] = w0; s_stg.c.wait_t[SW_SUBMIT] = t0;
        s->set = set;
    }
}
static void stg_put_state(u8* p)
{
    stg_state* s = &s_stg.st;
    const u8* vs = (const u8*)s_stg.vs; u8* const v0 = p;
    STG_HR(stg_h_state(s_stg.hr, s, s->vs_bytes ? vs : NULL, s->ps_bytes ? (const u8*)s_stg.ps : NULL, s_stg.tex, s_stg.vtex));
    memcpy(p, s, sizeof *s); p += STG_ALIGN(sizeof *s);
    if (s->set & SB_TEX) for (u32 u = 0; u < RSX_BE_MAX_TEXTURES; u++) if ((s->tex_mask >> u) & 1u) { memcpy(p, &s_stg.tex[u], sizeof(stg_tex)); p += sizeof(stg_tex); }
    if (s->set & SB_VTEX) for (u32 u = 0; u < RSX_BE_MAX_VERTEX_TEXTURES; u++) if ((s->vtex_mask >> u) & 1u) { memcpy(p, &s_stg.vtex[u], sizeof(stg_tex)); p += sizeof(stg_tex); }
    if (s->cb) {
        u8* const d = s_stg.cb + s->cb_vs;
        if (s->vs_sent == s->vs_bytes) memcpy(d, vs, s->vs_bytes);
        else {
            for (u32 g = 0; g < 64u; ) {
                if (!((s->groups >> g) & 1u)) { g++; continue; }
                u32 e = g + 1u; while (e < 64u && ((s->groups >> e) & 1u)) e++;
                memcpy(d + g * 128u, vs + g * 128u, (size_t)(e - g) * 128u); g = e;
            }
            memcpy(d + 8192u, vs + 8192u, s->vs_bytes - 8192u);
        }
        memcpy(s_stg.cb + s->cb_ps, s_stg.ps, s->ps_bytes);
        s_stg.cb_wrote = 1; s_stg.c.cb += s->vs_sent + s->ps_bytes;
        if (s_stg.plant == 1 && ++s_stg.draws % 100000u == 0) { s_stg.cb[s->cb_ps] ^= 1u; s_stg.d.planted++; }
        s_stg.c.state += (u64)(p - v0); s->set = 0; s->cb = 0;
        return;
    }
    if ((s->set & SB_VS) && s->vs_bytes) {
        u8* const c0 = p;
        if (s->vs_sent == s->vs_bytes) { memcpy(p, vs, s->vs_bytes); p += s->vs_bytes; }
        else {
            for (u32 g = 0; g < 64u; ) {
                if (!((s->groups >> g) & 1u)) { g++; continue; }
                u32 e = g + 1u; while (e < 64u && ((s->groups >> e) & 1u)) e++;
                memcpy(p, vs + g * 128u, (size_t)(e - g) * 128u); p += (e - g) * 128u; g = e;
            }
            memcpy(p, vs + 8192u, s->vs_bytes - 8192u); p += s->vs_bytes - 8192u;
        }
        s_stg.c.vs += s->vs_sent;
        if (s_stg.plant == 1 && ++s_stg.draws % 100000u == 0) { c0[0] ^= 1u; s_stg.d.planted++; }
    }
    if ((s->set & SB_PS) && s->ps_bytes) memcpy(p, s_stg.ps, s->ps_bytes);
    s_stg.c.state += (u64)(p - v0);
    s->set = 0;
}
/* Begins a record: the state collected so far, then `n` bytes for the call. */
static u8* stg_begin(u32 op, u32 n)
{
    if (s_stg.jitter) stg_pause(&s_stg.rnd_r);
    if (s_stg.cb_on) stg_cb_take(); else s_stg.st.cb = 0;
    const u32 st = stg_state_bytes(), all = STG_ALIGN(sizeof(stg_rec)) + st + STG_ALIGN(n);
    u8* p = stg_room(all);
    stg_rec* rec = (stg_rec*)p;
    rec->bytes = all; rec->op = op; rec->st = st; rec->pad = 0;
    p += STG_ALIGN(sizeof(stg_rec));
    if (st) stg_put_state(p);
    s_stg.rec_at_bytes = all;
    return p + st;
}
static void stg_end(int now)
{
    s_stg.w += s_stg.rec_at_bytes;
    s_stg.c.recs++; s_stg.c.bytes += s_stg.rec_at_bytes;
    stg_publish(now);
}
/* n: words of a[]; with no bytes behind them */
static void stg_put(u32 op, const u32* a, u32 n, int now)
{
    u8* p = stg_begin(op, n * 4u);
    memcpy(p, a, (size_t)n * 4u);
    STG_HR(stg_h_args(s_stg.hr, op, a, n));
    stg_end(now);
}
/* fn(arg) on the drawing stage after everything written so far; returns when it is done. */
static void stg_call(void (*fn)(void*), void* arg, int why)
{
    u8* p = stg_begin(SO_CALL, 32u);
    memset(p, 0, 32); memcpy(p, &fn, sizeof fn); memcpy(p + 16, &arg, sizeof arg);
    STG_HR(stg_mix(s_stg.hr, SO_CALL));
    stg_end(1);
    s_stg.c.wait[why]++; s_stg.c.wait_t[why] += stg_wait(s_stg.w);
}
static void stg_none(void* p) { (void)p; }

/* ---- the reading stage: the table the engine gets ---- */
#define STG_R  const rsx_draw_backend* const r = s_stg.r; (void)user
#define STG_BIT(b) do { if (s_stg.st.set & (b)) { stg_begin(SO_STATE, 0); stg_end(0); } s_stg.st.set |= (b); } while (0)

static void px_bind_targets(void* user, const u32* s, u32 n, u32 depth)
{
    STG_R;
    if (!s_stg.run) { u32 rt[RSX_BE_MAX_COLOR_TARGETS] = { 0 }; for (u32 i = 0; i < n && i < RSX_BE_MAX_COLOR_TARGETS; i++) rt[i] = stg_m(s[i]); r->bind_targets(r->user, rt, n, stg_m(depth)); return; }
    STG_BIT(SB_TARGETS);
    for (u32 i = 0; i < RSX_BE_MAX_COLOR_TARGETS; i++) s_stg.st.rt[i] = i < n ? s[i] : 0u;
    s_stg.st.nrt = n; s_stg.st.depth = depth;
}
static void px_bind_pipeline(void* user, u32 p)
{
    STG_R;
    if (!s_stg.run) { s_stg.st.pipeline = p; r->bind_pipeline(r->user, p); return; }
    STG_BIT(SB_PIPE); s_stg.st.pipeline = p;
}
static void px_bind_vs_constants(void* user, const void* data, u32 bytes)
{
    STG_R;
    if (!s_stg.run) { r->bind_vs_constants(r->user, data, bytes); return; }
    STG_BIT(SB_VS);
    if (bytes > STG_VS_MAX) bytes = STG_VS_MAX;
    s_stg.vs = data; s_stg.st.vs_bytes = data ? bytes : 0u; s_stg.st.groups = 0;
}
static void px_vs_constant_rows(void* user, u64 groups)
{
    STG_R;
    if (!s_stg.run) { r->vs_constant_rows(r->user, groups); return; }
    STG_BIT(SB_ROWS); s_stg.st.groups = groups;
}
static void px_bind_ps_constants(void* user, const void* data, u32 bytes)
{
    STG_R;
    if (!s_stg.run) { r->bind_ps_constants(r->user, data, bytes); return; }
    STG_BIT(SB_PS);
    if (bytes > STG_PS_MAX) bytes = STG_PS_MAX;
    s_stg.ps = data; s_stg.st.ps_bytes = data ? bytes : 0u;
}
static void px_bind_textures(void* user, const u32* t, const rsx_be_sampler_desc* s, u32 mask)
{
    STG_R;
    if (!s_stg.run) {
        u32 m[RSX_BE_MAX_TEXTURES] = { 0 };
        for (u32 u = 0; u < RSX_BE_MAX_TEXTURES; u++) if ((mask >> u) & 1u) m[u] = stg_m(t[u]);
        r->bind_textures(r->user, m, s, mask); return;
    }
    STG_BIT(SB_TEX);
    mask &= (1u << RSX_BE_MAX_TEXTURES) - 1u;
    s_stg.st.tex_mask = mask;
    for (u32 u = 0; u < RSX_BE_MAX_TEXTURES; u++) if ((mask >> u) & 1u) { s_stg.tex[u].h = t[u]; s_stg.tex[u].s = s[u]; }
}
static void px_bind_vertex_textures(void* user, const u32* t, const rsx_be_sampler_desc* s, u32 mask)
{
    STG_R;
    if (!s_stg.run) {
        u32 m[RSX_BE_MAX_VERTEX_TEXTURES] = { 0 };
        for (u32 u = 0; u < RSX_BE_MAX_VERTEX_TEXTURES; u++) if ((mask >> u) & 1u) m[u] = stg_m(t[u]);
        r->bind_vertex_textures(r->user, m, s, mask); return;
    }
    STG_BIT(SB_VTEX);
    mask &= (1u << RSX_BE_MAX_VERTEX_TEXTURES) - 1u;
    s_stg.st.vtex_mask = mask;
    for (u32 u = 0; u < RSX_BE_MAX_VERTEX_TEXTURES; u++) if ((mask >> u) & 1u) { s_stg.vtex[u].h = t[u]; s_stg.vtex[u].s = s[u]; }
}
static void px_set_viewport(void* user, float x, float y, float w, float h)
{
    STG_R;
    if (!s_stg.run) { r->set_viewport(r->user, x, y, w, h); return; }
    STG_BIT(SB_VP); float* v = s_stg.st.vp; v[0] = x; v[1] = y; v[2] = w; v[3] = h;
}
static void px_set_scissor(void* user, u32 x, u32 y, u32 w, u32 h)
{
    STG_R;
    if (!s_stg.run) { r->set_scissor(r->user, x, y, w, h); return; }
    STG_BIT(SB_SC); u32* v = s_stg.st.sc; v[0] = x; v[1] = y; v[2] = w; v[3] = h;
}
static void px_set_stencil_ref(void* user, u32 v) { STG_R; if (!s_stg.run) { r->set_stencil_ref(r->user, v); return; } STG_BIT(SB_STENCIL); s_stg.st.stencil = v; }
static void px_set_depth_bounds(void* user, float a, float b) { STG_R; if (!s_stg.run) { r->set_depth_bounds(r->user, a, b); return; } STG_BIT(SB_DB); s_stg.st.db[0] = a; s_stg.st.db[1] = b; }
static void px_set_blend_color(void* user, const float c[4]) { STG_R; if (!s_stg.run) { r->set_blend_color(r->user, c); return; } STG_BIT(SB_BLEND); memcpy(s_stg.st.blend, c, 16); }
static void px_set_depth_bias(void* user, float slope, float units, u32 bits)
{
    STG_R;
    if (!s_stg.run) { r->set_depth_bias(r->user, slope, units, bits); return; }
    STG_BIT(SB_BIAS); s_stg.st.bias[0] = slope; s_stg.st.bias[1] = units; s_stg.st.bias_bits = bits;
}

/* draws */
typedef struct { u32 op, topo, n, stride, n2; const void* v; const u32* i; const rsx_be_inplace* d; } stg_big;
static void stg_big_draw(void* p)           /* on the drawing stage, from the reading stage's memory */
{
    const stg_big* b = (const stg_big*)p; const rsx_draw_backend* r = s_stg.r;
    if (b->op == SO_DRAW) r->draw(r->user, (rsx_topology)b->topo, b->v, b->n, b->stride, b->i, b->n2);
    else if (b->op == SO_DRAW_INP) r->draw_inplace(r->user, (rsx_topology)b->topo, b->d, b->i, b->n2);
    else r->check_inplace(r->user, b->d, b->v, b->stride, b->i, b->n);
}
static void px_draw(void* user, rsx_topology topo, const void* v, u32 n, u32 stride, const u32* idx, u32 ni)
{
    STG_R;
    if (!s_stg.run) { r->draw(r->user, topo, v, n, stride, idx, ni); return; }
    if (!idx) ni = 0;
    const u64 all = 64ull + (u64)n * stride + (u64)ni * 4u;
    if (!v || all > stg_max()) { stg_big b = { SO_DRAW, (u32)topo, n, stride, ni, v, idx, NULL }; stg_call(stg_big_draw, &b, SW_BIG); return; }
    const u32 vb = n * stride, a[5] = { (u32)topo, n, stride, idx != NULL, ni };
    u8* p = stg_begin(SO_DRAW, STG_ALIGN(20) + STG_ALIGN(vb) + ni * 4u);
    memcpy(p, a, sizeof a); p += STG_ALIGN(20);
    memcpy(p, v, vb); if (ni) memcpy(p + STG_ALIGN(vb), idx, (size_t)ni * 4u);
    STG_HR(stg_mixb(stg_mixb(stg_h_args(s_stg.hr, SO_DRAW, a, 5), v, vb), idx, (size_t)ni * 4u));
    s_stg.c.raw += (u64)vb + ni * 4u;
    stg_end(0);
}
static void px_draw_resident(void* user, rsx_topology topo, u32 voff, u32 n, u32 stride, u32 ioff, u32 ni)
{
    STG_R;
    if (!s_stg.run) { r->draw_resident(r->user, topo, voff, n, stride, ioff, ni); return; }
    const u32 a[6] = { (u32)topo, voff, n, stride, ioff, ni };
    stg_put(SO_DRAW_RES, a, 6, 0);
}
static u64 stg_inp_bytes(const rsx_be_inplace* d) { u64 n = STG_ALIGN(sizeof *d); for (u32 i = 0; i < d->n_raw; i++) n += STG_ALIGN(d->range[i].bytes); return n; }
static u8* stg_put_inp(u8* p, const rsx_be_inplace* d)
{
    memcpy(p, d, sizeof *d); p += STG_ALIGN(sizeof *d);
    for (u32 i = 0; i < d->n_raw; i++) { memcpy(p, d->range[i].p, d->range[i].bytes); p += STG_ALIGN(d->range[i].bytes); s_stg.c.raw += d->range[i].bytes; }
    return p;
}
static void px_draw_inplace(void* user, rsx_topology topo, const rsx_be_inplace* d, const u32* list, u32 n)
{
    STG_R;
    if (!s_stg.run) { r->draw_inplace(r->user, topo, d, list, n); return; }
    if (!list) n = 0;
    const u64 all = 64u + stg_inp_bytes(d) + (u64)n * 4u;
    if (all > stg_max()) { stg_big b = { SO_DRAW_INP, (u32)topo, 0, 0, n, NULL, list, d }; stg_call(stg_big_draw, &b, SW_BIG); return; }
    const u32 a[3] = { (u32)topo, list != NULL, n };
    u8* p = stg_begin(SO_DRAW_INP, (u32)all - 48u);
    memcpy(p, a, sizeof a);
    p = stg_put_inp(p + STG_ALIGN(12), d);
    if (n) memcpy(p, list, (size_t)n * 4u);
    STG_HR(stg_mixb(stg_h_inp(stg_h_args(s_stg.hr, SO_DRAW_INP, a, 3), d), list, (size_t)n * 4u));
    stg_end(0);
}
static void px_check_inplace(void* user, const rsx_be_inplace* d, const void* expected, u32 stride, const u32* ids, u32 n)
{
    STG_R;
    if (!s_stg.run) { r->check_inplace(r->user, d, expected, stride, ids, n); return; }
    const u64 all = 64u + stg_inp_bytes(d) + STG_ALIGN((u64)n * stride) + (u64)n * 4u;
    if (all > stg_max()) { stg_big b = { SO_CHECK_INP, 0, n, stride, 0, expected, ids, d }; stg_call(stg_big_draw, &b, SW_BIG); return; }
    const u32 a[2] = { stride, n };
    u8* p = stg_begin(SO_CHECK_INP, (u32)all - 48u);
    memcpy(p, a, sizeof a);
    p = stg_put_inp(p + STG_ALIGN(8), d);
    memcpy(p, expected, (size_t)n * stride); memcpy(p + STG_ALIGN(n * stride), ids, (size_t)n * 4u);
    STG_HR(stg_mixb(stg_mixb(stg_h_inp(stg_h_args(s_stg.hr, SO_CHECK_INP, a, 2), d), expected, (size_t)n * stride), ids, (size_t)n * 4u));
    stg_end(0);
}
static void px_warm_inplace(void* user, rsx_topology topo, const rsx_be_inplace* d)
{
    STG_R;
    if (!s_stg.run) { r->warm_inplace(r->user, topo, d); return; }
    const u32 a[1] = { (u32)topo };
    u8* p = stg_begin(SO_WARM_INP, STG_ALIGN(4) + sizeof *d);
    memcpy(p, a, 4); memcpy(p + STG_ALIGN(4), d, sizeof *d);
    stg_end(0);
}
static int px_inplace_cold(void* user)
{
    STG_R;
    if (!s_stg.run) return r->inplace_cold(r->user);
    const u32 p = s_stg.st.pipeline;
    if (!p || p >= STG_PIPES || s_stg.cold[p]) return 0;
    s_stg.cold[p] = 1;
    return 1;
}

/* questions */
typedef struct { int ret; const char* when; } stg_q;
static void stg_do_ready(void* p) { ((stg_q*)p)->ret = s_stg.r->inplace_ready(s_stg.r->user); }
static void stg_do_walk(void* p) { s_stg.r->inplace_walk(s_stg.r->user, ((stg_q*)p)->when); }
static int px_inplace_ready(void* user)
{
    STG_R; static int asked;
    if (!s_stg.run || asked) return r->inplace_ready(r->user);      /* answered once, it only reads a flag from then on */
    stg_q q = { 0, NULL }; stg_call(stg_do_ready, &q, SW_QUESTION); asked = 1;
    return q.ret;
}
static void px_inplace_walk(void* user, const char* when)
{
    STG_R;
    if (!s_stg.run) { r->inplace_walk(r->user, when); return; }
    stg_q q = { 0, when }; stg_call(stg_do_walk, &q, SW_QUESTION);
}
/* Is the in-place program there? The drawing stage answers through the ring; until it has said yes the draw goes today's way,
 * as it does while the program is being made. */
static int px_inplace_have(void* user, u32 pipeline, rsx_topology topo, const rsx_be_inplace* d)
{
    STG_R;
    if (!s_stg.run) return r->inplace_have(r->user, pipeline, topo, d);
    u8 k[32]; memset(k, 0, sizeof k);
    for (u32 i = 0; i < d->nslots && i < RSX_BE_INPLACE_SLOTS; i++) k[i] = (u8)(d->type[i] | d->size[i] << 4 | (d->raw[i] ? 128u : 0u));
    k[16] = (u8)d->nslots; k[17] = d->indexed != 0; k[18] = d->restart != 0; k[19] = (u8)topo;
    const u64 k0 = stg_mixb(pipeline, k, sizeof k), k1 = stg_mixb(~(u64)pipeline, k, sizeof k);
    u32 at = (u32)(k0 >> 20) & (STG_HAVE - 1u);
    for (;; at = (at + 1u) & (STG_HAVE - 1u)) {
        stg_have* e = &s_stg.have[at];
        if (!e->pipeline) {
            if (s_stg.n_have >= STG_HAVE / 4u * 3u) return 0;
            s_stg.n_have++; e->k0 = k0; e->k1 = k1; e->pipeline = pipeline; e->asked = 0; e->ready = 0;
        } else if (e->k0 != k0 || e->k1 != k1 || e->pipeline != pipeline) continue;
        if (__atomic_load_n(&e->ready, __ATOMIC_ACQUIRE)) return 1;
        s_stg.c.not_ready++;
        if (e->asked != s_stg.pic + 1u) {                           /* once a picture */
            e->asked = s_stg.pic + 1u; s_stg.c.asks++;
            const u32 a[3] = { at, pipeline, (u32)topo };
            u8* p = stg_begin(SO_ASK, STG_ALIGN(12) + sizeof *d);
            memcpy(p, a, sizeof a); memcpy(p + STG_ALIGN(12), d, sizeof *d);
            stg_end(0);
        }
        return 0;
    }
}
static void px_inplace_report(void* user) { STG_R; r->inplace_report(r->user); }                   /* counters, read only */
static void px_inplace_counts(void* user, u64 out[6]) { STG_R; r->inplace_counts(r->user, out); }

/* numbers given here */
static stg_obj* stg_o(u32 h)
{
    const u32 i = h & STG_V ? STG_REAL + (h & (STG_VIRT - 1u)) : h;
    return h && i < STG_REAL + STG_VIRT ? &s_stg.obj[i] : NULL;
}
static u32 stg_number(u8 kind)
{
    for (u32 k = 0; k < STG_VIRT - 1u; k++) {
        const u32 n = 1u + (s_stg.v_next + k) % (STG_VIRT - 1u);
        if (s_stg.virt[n].kind) continue;
        s_stg.v_next = n % (STG_VIRT - 1u);
        memset(&s_stg.virt[n], 0, sizeof s_stg.virt[n]); s_stg.virt[n].kind = kind;
        memset(&s_stg.obj[STG_REAL + n], 0, sizeof s_stg.obj[0]);
        s_stg.v_live++;
        return STG_V | n;
    }
    s_stg.c.no_number++;
    return 0;
}
static void stg_number_free(u32 h)
{
    const u32 n = h & (STG_VIRT - 1u);
    if (s_stg.virt[n].kind) { s_stg.virt[n].kind = 0; s_stg.v_live--; }
    memset(&s_stg.obj[STG_REAL + n], 0, sizeof s_stg.obj[0]);
}
static void stg_forget(u32 h)               /* an object goes, and with a colour target its views (vk_eng_release) */
{
    stg_obj* o = stg_o(h);
    if (o && o->kind == 1) for (u32 v = o->view0; v; ) { const u32 nx = s_stg.virt[v].next; stg_number_free(STG_V | v); v = nx; }
    if (h & STG_V) {
        stg_virt* v = &s_stg.virt[h & (STG_VIRT - 1u)];
        if (v->kind == 1) { stg_obj* w = stg_o(v->owner); u32* at = w ? &w->view0 : NULL; while (at && *at && *at != (h & (STG_VIRT - 1u))) at = &s_stg.virt[*at].next; if (at && *at) *at = v->next; }
        else if (v->kind == 2 && v->owner) { stg_obj* z = stg_o(v->owner); if (z && z->zsnap == h) z->zsnap = 0; }
        stg_number_free(h);
    } else if (o) memset(o, 0, sizeof *o);
}
static u32 px_surface_view(void* user, u32 surface, u32 remap, u32 fmt)
{
    STG_R;
    stg_obj* o = stg_o(surface);
    if (!o || o->kind != 1) return 0;
    for (u32 v = o->view0; v; v = s_stg.virt[v].next) if (s_stg.virt[v].remap == remap && s_stg.virt[v].fmt == fmt) return STG_V | v;
    const u32 h = stg_number(1);
    if (!h) return 0;
    stg_virt* v = &s_stg.virt[h & (STG_VIRT - 1u)];
    v->owner = surface; v->remap = remap; v->fmt = fmt; v->next = o->view0; o->view0 = h & (STG_VIRT - 1u);
    s_stg.c.views_new++;
    if (!s_stg.run) {
        const u32 real = r->surface_view(r->user, stg_m(surface), remap, fmt);
        s_stg.v_real[h & (STG_VIRT - 1u)] = real;
        if (!real) { stg_forget(h); return 0; }
        return h;
    }
    const u32 a[4] = { surface, remap, fmt, h };
    stg_put(SO_VIEW, a, 4, 0);
    return h;
}
static u32 stg_color_copy(u32 surface, int rect, u32 w, u32 hh)
{
    const rsx_draw_backend* const r = s_stg.r;
    const stg_obj* o = stg_o(surface);
    if (!o || o->kind != 1 || o->snap) return 0;                    /* where vk_eng_color_snapshot_rect says no */
    if (!rect) { w = o->w; hh = o->h; }
    if (!w || !hh || w > o->w || hh > o->h) return 0;
    const u32 h = stg_number(2);
    if (!h) return 0;
    stg_obj* n = stg_o(h); n->kind = 1; n->snap = 1; n->w = w; n->h = hh;
    if (!s_stg.run) {
        const u32 real = rect ? r->color_snapshot_rect(r->user, stg_m(surface), w, hh) : r->color_snapshot(r->user, stg_m(surface));
        s_stg.v_real[h & (STG_VIRT - 1u)] = real;
        if (!real) { stg_forget(h); return 0; }
        return h;
    }
    const u32 a[5] = { surface, (u32)rect, w, hh, h };
    stg_put(SO_CSNAP, a, 5, 0);
    return h;
}
static u32 px_color_snapshot(void* user, u32 surface) { (void)user; return stg_color_copy(surface, 0, 0, 0); }
static u32 px_color_snapshot_rect(void* user, u32 surface, u32 w, u32 h) { (void)user; return stg_color_copy(surface, 1, w, h); }
/* One texture for each depth target, filled again as long as the size stays (vk_eng_depth_snapshot). */
static u32 px_depth_snapshot(void* user, u32 depth, u32 w, u32 hh)
{
    STG_R;
    stg_obj* z = stg_o(depth);
    if (!z || z->kind != 2) return 0;
    if (w > z->w) w = z->w;
    if (hh > z->h) hh = z->h;
    if (!w || !hh) return 0;
    u32 h = z->zsnap; const int fresh = !h || z->zw != w || z->zh != hh;
    if (fresh) { h = stg_number(2); if (!h) return 0; s_stg.virt[h & (STG_VIRT - 1u)].owner = depth; }
    if (!s_stg.run) s_stg.v_real[h & (STG_VIRT - 1u)] = r->depth_snapshot(r->user, depth, w, hh);
    else {
        const u32 a[4] = { depth, w, hh, h };
        stg_put(SO_ZSNAP, a, 4, 0);
        if (!s_stg.zsnap_ok) { stg_call(stg_none, NULL, SW_CREATE); s_stg.zsnap_ok = s_stg.v_real[h & (STG_VIRT - 1u)] != 0; }     /* can this card do it at all? */
    }
    if ((!s_stg.run || !s_stg.zsnap_ok) && !s_stg.v_real[h & (STG_VIRT - 1u)]) { if (fresh) stg_number_free(h); return 0; }
    if (fresh) { z->zsnap = h; z->zw = w; z->zh = hh; }
    return h;
}

/* made seldom: by a call */
typedef struct { u32 ret; rsx_be_format fmt; u32 w, h, a, b, c, d; const void* p; const void* q; const void* s; const void* l; int rc; } stg_mk;
static void stg_do_tex(void* p) { stg_mk* m = (stg_mk*)p; const rsx_draw_backend* r = s_stg.r; m->ret = r->texture_create(r->user, m->fmt, m->w, m->h, m->a, m->b, m->c, m->d); }
static void stg_do_color(void* p) { stg_mk* m = (stg_mk*)p; const rsx_draw_backend* r = s_stg.r; m->ret = r->color_target_create(r->user, m->fmt, m->w, m->h, m->p, m->a); }
static void stg_do_depth(void* p) { stg_mk* m = (stg_mk*)p; const rsx_draw_backend* r = s_stg.r; m->ret = r->depth_target_create(r->user, m->w, m->h); }
static void stg_do_pipe(void* p) { stg_mk* m = (stg_mk*)p; const rsx_draw_backend* r = s_stg.r; m->ret = r->pipeline_create(r->user, (const char*)m->p, (const char*)m->q, (const rsx_be_render_state*)m->s, (const rsx_vertex_layout_plan*)m->l, m->a, m->fmt, m->b); }
static u32 px_texture_create(void* user, rsx_be_format fmt, u32 w, u32 h, u32 mips, u32 faces, u32 remap, u32 rsx_fmt)
{
    STG_R;
    if (!s_stg.run) return r->texture_create(r->user, fmt, w, h, mips, faces, remap, rsx_fmt);
    stg_mk m = { 0, fmt, w, h, mips, faces, remap, rsx_fmt, NULL, NULL, NULL, NULL, 0 };
    stg_call(stg_do_tex, &m, SW_CREATE);
    return m.ret;
}
static u32 px_color_target_create(void* user, rsx_be_format fmt, u32 w, u32 h, const void* seed, u32 row)
{
    STG_R;
    stg_mk m = { 0, fmt, w, h, row, 0, 0, 0, seed, NULL, NULL, NULL, 0 };
    if (!s_stg.run) m.ret = r->color_target_create(r->user, fmt, w, h, seed, row); else stg_call(stg_do_color, &m, SW_CREATE);
    stg_obj* o = m.ret ? stg_o(m.ret) : NULL;
    if (o) { memset(o, 0, sizeof *o); o->kind = 1; o->w = w; o->h = h; }
    return m.ret;
}
static u32 px_depth_target_create(void* user, u32 w, u32 h)
{
    STG_R;
    stg_mk m = { 0, RSX_BE_FMT_NONE, w, h, 0, 0, 0, 0, NULL, NULL, NULL, NULL, 0 };
    if (!s_stg.run) m.ret = r->depth_target_create(r->user, w, h); else stg_call(stg_do_depth, &m, SW_CREATE);
    stg_obj* o = m.ret ? stg_o(m.ret) : NULL;
    if (o) { memset(o, 0, sizeof *o); o->kind = 2; o->w = w; o->h = h; }
    return m.ret;
}
static u32 px_pipeline_create(void* user, const char* vs, const char* ps, const rsx_be_render_state* rs, const rsx_vertex_layout_plan* l, u32 stride, rsx_be_format fmt, u32 n)
{
    STG_R;
    if (!s_stg.run) return r->pipeline_create(r->user, vs, ps, rs, l, stride, fmt, n);
    stg_mk m = { 0, fmt, 0, 0, stride, n, 0, 0, vs, ps, rs, l, 0 };
    stg_call(stg_do_pipe, &m, SW_CREATE);
    return m.ret;
}
static void stg_release(u32 op, u32 h, void (*real)(void*, u32))
{
    if (!s_stg.run) real(s_stg.r->user, stg_m(h)); else stg_put(op, &h, 1, 0);
    if (op != SO_REL_PIPE) stg_forget(h);
}
static void px_texture_release(void* user, u32 h) { STG_R; if (h) stg_release(SO_REL_TEX, h, r->texture_release); }
static void px_color_target_release(void* user, u32 h) { STG_R; if (h) stg_release(SO_REL_COLOR, h, r->color_target_release); }
static void px_depth_target_release(void* user, u32 h) { STG_R; if (h) stg_release(SO_REL_DEPTH, h, r->depth_target_release); }
static void px_pipeline_release(void* user, u32 h)
{
    STG_R;
    if (!h) return;
    stg_release(SO_REL_PIPE, h, r->pipeline_release);
    if (h < STG_PIPES) s_stg.cold[h] = 0;
    /* Its answers must go: the number may come back for another. The table has no holes, so all of it is asked anew. An
     * answer still on its way would mark a wrong place, so the ring is emptied first. */
    int any = 0; for (u32 i = 0; s_stg.n_have && i < STG_HAVE && !any; i++) any = s_stg.have[i].pipeline == h;
    if (any) { if (s_stg.run) stg_call(stg_none, NULL, SW_CREATE); memset(s_stg.have, 0, sizeof s_stg.have); s_stg.n_have = 0; }
}

/* bytes the other way */
typedef struct { u32 s, x, y, w, h, pitch, face, rows; void* out; const void* in; int rc; } stg_rw;
static void stg_do_read(void* p) { stg_rw* m = (stg_rw*)p; s_stg.r->readback(s_stg.r->user, stg_m(m->s), m->x, m->y, m->w, m->h, m->out, m->pitch); }
static void stg_do_zread(void* p) { stg_rw* m = (stg_rw*)p; m->rc = s_stg.r->depth_readback(s_stg.r->user, m->s, m->x, m->y, m->w, m->h, (float*)m->out, m->pitch); }
static void stg_do_upload(void* p) { stg_rw* m = (stg_rw*)p; s_stg.r->texture_upload(s_stg.r->user, m->s, m->face, m->x, m->w, m->h, m->in, m->pitch, m->rows); }
static void stg_do_cwrite(void* p) { stg_rw* m = (stg_rw*)p; s_stg.r->color_target_write(s_stg.r->user, stg_m(m->s), m->x, m->y, m->w, m->h, m->in, m->pitch); }
static void px_readback(void* user, u32 s, u32 x, u32 y, u32 w, u32 h, void* out, u32 pitch)
{
    STG_R;
    if (!s_stg.run) { r->readback(r->user, stg_m(s), x, y, w, h, out, pitch); return; }
    stg_rw m = { s, x, y, w, h, pitch, 0, 0, out, NULL, 0 }; stg_call(stg_do_read, &m, SW_READBACK);
}
static int px_depth_readback(void* user, u32 s, u32 x, u32 y, u32 w, u32 h, float* out, u32 pitch)
{
    STG_R;
    if (!s_stg.run) return r->depth_readback(r->user, s, x, y, w, h, out, pitch);
    stg_rw m = { s, x, y, w, h, pitch, 0, 0, out, NULL, -1 }; stg_call(stg_do_zread, &m, SW_READBACK);
    return m.rc;
}
static void px_texture_upload(void* user, u32 t, u32 face, u32 mip, u32 w, u32 h, const void* src, u32 row, u32 rows)
{
    STG_R;
    if (!s_stg.run) { r->texture_upload(r->user, t, face, mip, w, h, src, row, rows); return; }
    const u64 n = (u64)row * rows;
    if (!src || n + 64u > stg_max()) { stg_rw m = { t, mip, 0, w, h, row, face, rows, NULL, src, 0 }; stg_call(stg_do_upload, &m, SW_BIG); return; }
    const u32 a[7] = { t, face, mip, w, h, row, rows };
    u8* p = stg_begin(SO_UPLOAD, STG_ALIGN(28) + (u32)n);
    memcpy(p, a, sizeof a); memcpy(p + STG_ALIGN(28), src, (size_t)n);
    STG_HR(stg_mixb(stg_h_args(s_stg.hr, SO_UPLOAD, a, 7), src, (size_t)n));
    stg_end(0);
}
static void px_color_target_write(void* user, u32 s, u32 x, u32 y, u32 w, u32 h, const void* rows, u32 row)
{
    STG_R;
    if (!s_stg.run) { r->color_target_write(r->user, stg_m(s), x, y, w, h, rows, row); return; }
    const u64 n = (u64)row * h;
    if (!rows || n + 64u > stg_max()) { stg_rw m = { s, x, y, w, h, row, 0, 0, NULL, rows, 0 }; stg_call(stg_do_cwrite, &m, SW_BIG); return; }
    const u32 a[6] = { s, x, y, w, h, row };
    u8* p = stg_begin(SO_CWRITE, STG_ALIGN(24) + (u32)n);
    memcpy(p, a, sizeof a); memcpy(p + STG_ALIGN(24), rows, (size_t)n);
    STG_HR(stg_mixb(stg_h_args(s_stg.hr, SO_CWRITE, a, 6), rows, (size_t)n));
    stg_end(0);
}

/* geometry kept on the card: the place is given here (the backend locks its free space), given back through the ring, so that a
 * place is free again only when the drawing stage is past every draw that reads it, and the card after it */
typedef struct { u32 bytes, off; void* ptr; int rc; } stg_ga;
static void stg_do_alloc(void* p) { stg_ga* m = (stg_ga*)p; m->rc = s_stg.r->geom_alloc(s_stg.r->user, m->bytes, &m->off, &m->ptr); }
static int px_geom_alloc(void* user, u32 bytes, u32* off, void** ptr)
{
    STG_R;
    if (s_stg.run && !s_stg.geo_seen) {     /* the first one makes the buffer */
        stg_ga m = { bytes, 0, NULL, -1 }; stg_call(stg_do_alloc, &m, SW_CREATE); s_stg.geo_seen = 1;
        if (!m.rc) { *off = m.off; *ptr = m.ptr; }
        return m.rc;
    }
    return r->geom_alloc(r->user, bytes, off, ptr);
}
static void px_geom_free(void* user, u32 off, u32 bytes) { STG_R; if (!s_stg.run) { r->geom_free(r->user, off, bytes); return; } const u32 a[2] = { off, bytes }; stg_put(SO_GEOM_FREE, a, 2, 0); }
static u32 px_geom_refused(void* user, u32* a, u32* b) { STG_R; return r->geom_refused(r->user, a, b); }
static u32 px_geom_freed(void* user) { STG_R; return r->geom_freed(r->user); }
static int px_geom_again(void* user, u32 vb, u32 ib, u32* vo, void** vp, u32* io, void** ip) { STG_R; return r->geom_again(r->user, vb, ib, vo, vp, io, ip); }

static void px_clear_color(void* user, u32 s, const float c[4])
{
    STG_R;
    if (!s_stg.run) { r->clear_color(r->user, stg_m(s), c); return; }
    u32 a[5]; a[0] = s; memcpy(a + 1, c, 16); stg_put(SO_CLEAR_COLOR, a, 5, 0);
}
static void px_clear_depth_stencil(void* user, u32 d, u32 flags, float z, u8 st)
{
    STG_R;
    if (!s_stg.run) { r->clear_depth_stencil(r->user, stg_m(d), flags, z, st); return; }
    u32 a[4] = { d, flags, 0, st }; memcpy(a + 2, &z, 4); stg_put(SO_CLEAR_DS, a, 4, 0);
}
static void px_submit_and_wait(void* user, u32 reason)
{
    STG_R;
    if (!s_stg.run) { r->submit_and_wait(r->user, reason); return; }
    stg_put(SO_SUBMIT, &reason, 1, 1);
    /* 0: a game thread waits for the card (rsx_draw_engine_serve_gpu); it looks at the reference itself */
    if (reason) { s_stg.c.wait[SW_SUBMIT]++; s_stg.c.wait_t[SW_SUBMIT] += stg_wait(s_stg.w); }
}
static void px_in_order(void* user, stg_fn fn, u64 a, u64 b)
{
    (void)user;
    if (!s_stg.run) { fn(a, b); return; }
    const u64 v[2] = { a, b };
    u8* p = stg_begin(SO_FN, 32u);
    memset(p, 0, 16); memcpy(p, &fn, sizeof fn); memcpy(p + 16, v, 16);
    stg_end(0);
}

static void stg_say(void)
{
    static long long t0; static u64 busy0, sl0, to0, drv0, aw0, cp0, pr0, la0;
    const u64 drv = stg_hook_driver_wait();
    const long long now = stg_now();
    if (!t0) t0 = now;
    if (now - t0 < s_stg.qpf) return;
    const double s = (double)(now - t0) / (double)s_stg.qpf, f = s_stg.c.pics ? (double)s_stg.c.pics : 1.0;
    const u64 busy = __atomic_load_n(&s_stg.d.busy, __ATOMIC_RELAXED), sl = __atomic_load_n(&s_stg.d.sleeps, __ATOMIC_RELAXED), to = __atomic_load_n(&s_stg.d.timeouts, __ATOMIC_RELAXED);
    fprintf(stderr, "[stage] %s: %.2f s, %u pictures; a picture: %.0f records, %.2f MB (state %.2f with %.2f of constants, geometry %.2f); drawing stage %.2f ms, %.2f of it waiting for the driver; the most in the ring %.2f MB, full %llu times, %.2f ms; waited for the present %.2f ms",
            s_stg.run ? "on" : "off", s, s_stg.c.pics, (double)s_stg.c.recs / f, (double)s_stg.c.bytes / f / 1048576.0, (double)s_stg.c.state / f / 1048576.0, (double)s_stg.c.vs / f / 1048576.0, (double)s_stg.c.raw / f / 1048576.0,
            stg_ms(busy - busy0) / f, stg_ms(drv - drv0) / f, (double)s_stg.c.ring_max / 1048576.0, (unsigned long long)s_stg.c.full, stg_ms(s_stg.c.full_t) / f, stg_ms(s_stg.c.pres_t) / f);
    for (u32 i = 0; i < SW_N; i++) if (s_stg.c.wait[i]) fprintf(stderr, ", %s %llu, %.2f ms", s_stg_why[i], (unsigned long long)s_stg.c.wait[i], stg_ms(s_stg.c.wait_t[i]) / f);
    fprintf(stderr, "; drawing stage slept %.1f times (%.1f by the clock), woken %.1f; new views %llu, program asked for %llu, not there %llu; since the start: pictures compared %llu, CALLS DIFFER %llu, planted %llu, COULD NOT BE MADE %llu, without a real object %llu, no number %llu\n",
            (double)(sl - sl0) / f, (double)(to - to0) / f, (double)s_stg.c.wakes / f, (unsigned long long)s_stg.c.views_new, (unsigned long long)s_stg.c.asks, (unsigned long long)s_stg.c.not_ready,
            STG_GET(s_stg.d.compared), STG_GET(s_stg.d.mismatch), STG_GET(s_stg.d.planted), STG_GET(s_stg.d.failed), STG_GET(s_stg.d.dead), (unsigned long long)s_stg.c.no_number);
    if (s_stg.cb) fprintf(stderr, "[stage-cb] %s: %.2f MB of constants a picture written in place, at most %.2f of %.0f MB in use; no room %llu times, %.2f ms; since the start: looked at again %llu, CHANGED %llu, not looked at %llu, given back too early %llu\n",
            s_stg.cb_on ? "on" : "off", (double)s_stg.c.cb / f / 1048576.0, (double)s_stg.c.cb_max / 1048576.0, (double)s_stg.cb_size / 1048576.0, (unsigned long long)s_stg.c.cb_full, stg_ms(s_stg.c.cb_full_t) / f,
            STG_GET(s_stg.d.cb_looked), STG_GET(s_stg.d.cb_changed), STG_GET(s_stg.d.cb_missed), (unsigned long long)stg_hook_cb_early());
    if (s_stg.mode == 2) {
        const u64 aw = __atomic_load_n(&s_stg.d.awake, __ATOMIC_RELAXED), cp = __atomic_load_n(&s_stg.d.cpu, __ATOMIC_RELAXED), pr = stg_hook_process_100ns(), la = __atomic_load_n(&s_stg.d.lain, __ATOMIC_RELAXED);
        fprintf(stderr, "[stage-cpu] state %d %s: a picture: drawing %.2f ms, waiting awake %.2f, its processor time %.2f; behind at the present %.0f KB; slept %.1f, signals %.1f, ended by the 4 ms limit %.2f, of these with records lying there %.2f; the whole program %.2f processors busy\n", s_stg.cur, s_stg.n_sts ? s_stg.sts[s_stg.cur].name : s_stg.run ? "on" : "off",
                stg_ms(busy - busy0) / f, stg_ms(aw - aw0) / f, (double)(cp - cp0) / 1e4 / f, (double)s_stg.c.ring_sum / f / 1024.0, (double)(sl - sl0) / f, (double)s_stg.c.wakes / f, (double)(to - to0) / f, (double)(la - la0) / f, pr0 && pr > pr0 ? (double)(pr - pr0) / 1e7 / s : 0.0);
        aw0 = aw; cp0 = cp; pr0 = pr; la0 = la;
    }
    { const u64 nn = s_stg.c.no_number; memset(&s_stg.c, 0, sizeof s_stg.c); s_stg.c.no_number = nn; }
    t0 = now; busy0 = busy; sl0 = sl; to0 = to; drv0 = drv;
}
static void stg_switch(int on)              /* the ring is empty */
{
    if (on == s_stg.run) return;
    if (!on) stg_call(stg_none, NULL, SW_END);
    EnterCriticalSection(&s_stg.m); s_stg.parked = !on; WakeAllConditionVariable(&s_stg.c_data); LeaveCriticalSection(&s_stg.m);
    s_stg.hr = s_stg.hd = 0; s_stg.nr = s_stg.nd = 0; s_stg.st.set = 0; s_stg.prev_present = s_stg.w;
    s_stg.run = on;
    rsx_draw_engine_set_staged(on && s_stg.mode == 2);
    fprintf(stderr, "[stage-ab] %s\n", on ? "on" : "off");
}
/* The next state of the list: the ring is empty or no more than a present behind. */
static void stg_state_go(int k)
{
    s_stg.cur = k;
    s_stg.wake_n = s_stg.sts[k].wake;
    __atomic_store_n(&s_stg.spin_d, s_stg.sts[k].spin, __ATOMIC_RELAXED);
    __atomic_store_n(&s_stg.cpu_d, s_stg.sts[k].cpu, __ATOMIC_RELEASE);
    s_stg.cb_on = s_stg.cb && s_stg.sts[k].cb;
    s_stg.want = s_stg.sts[k].on;
    fprintf(stderr, "[stage-ab] state %d %s\n", k, s_stg.sts[k].name);
    __atomic_fetch_add(&g_stats_turn, 1u, __ATOMIC_RELEASE);        /* the reports that count per turn close here */
}
static void stg_states_read(const char* e)
{
    while (e && *e && s_stg.n_sts < 8u) {
        const char* z = strchr(e, '|'); size_t n = z ? (size_t)(z - e) : strlen(e); char* t = s_stg.sts[s_stg.n_sts].name;
        if (n >= sizeof s_stg.sts[0].name) n = sizeof s_stg.sts[0].name - 1;
        memcpy(t, e, n); t[n] = 0;
        const char* p; const u32 k = s_stg.n_sts++;
        s_stg.sts[k].on = !strncmp(t, "on", 2);
        s_stg.sts[k].spin = (p = strstr(t, "spin=")) ? (u32)atoi(p + 5) : s_stg.spin_us;
        s_stg.sts[k].wake = (p = strstr(t, "wake=")) ? (u32)atoi(p + 5) : s_stg.wake_n;
        s_stg.sts[k].cpu = (p = strstr(t, "cpu=")) ? atoi(p + 4) : -1;
        s_stg.sts[k].cb = (p = strstr(t, "cb=")) ? atoi(p + 3) != 0 : s_stg.cb_want;
        if (s_stg.sts[k].wake < 1u) s_stg.sts[k].wake = 1u;
        e = z ? z + 1 : NULL;
    }
}
static void px_present(void* user, u32 surface)
{
    STG_R;
    const int host = s_stg.host;
    if (!s_stg.run) stg_hook_present(r, stg_m(surface), host);
    else {
        u8* p = stg_begin(SO_PRESENT, 32u);                         /* state first: it is part of the hash that goes along */
        const u32 a[4] = { surface, (u32)host, s_stg.nr, s_stg.pic };
        memcpy(p, a, sizeof a); memcpy(p + 16, &s_stg.hr, 8); memset(p + 24, 0, 8);
        s_stg.nr = 0;
        stg_end(1);
        const u64 fill = s_stg.w - __atomic_load_n(&s_stg.rd, __ATOMIC_ACQUIRE);
        if (fill > s_stg.c.ring_max) s_stg.c.ring_max = fill;
        s_stg.c.ring_sum += fill;
        s_stg.c.pres_t += stg_wait(s_stg.ahead ? s_stg.prev_present : s_stg.w);
        s_stg.prev_present = s_stg.w;
    }
    s_stg.pic++; s_stg.c.pics++;
    if (s_stg.ab > 0.0 && s_stg.n_sts) {
        const double now = (double)stg_now() / (double)s_stg.qpf;
        if (s_stg.turn_t0 == 0.0) s_stg.turn_t0 = now;
        const int k = (int)((long long)((now - s_stg.turn_t0) / s_stg.ab) % (long long)s_stg.n_sts);
        if (k != s_stg.cur) stg_state_go(k);
    } else if (s_stg.ab > 0.0) {
        const double now = (double)stg_now() / (double)s_stg.qpf;
        if (s_stg.turn_t0 == 0.0) s_stg.turn_t0 = now;
        s_stg.want = !((long long)((now - s_stg.turn_t0) / s_stg.ab) & 1);
    }
    { const int w = stg_hook_want(); if (w >= 0) s_stg.want = w; }
    if (s_stg.cb && s_stg.cb_ab > 0.0) {
        const double now = (double)stg_now() / (double)s_stg.qpf;
        if (s_stg.turn_t0 == 0.0) s_stg.turn_t0 = now;
        const int on = !((long long)((now - s_stg.turn_t0) / s_stg.cb_ab) & 1);
        if (on != s_stg.cb_on) { s_stg.cb_on = on; fprintf(stderr, "[stage-cb-ab] %s\n", on ? "on" : "off"); }
    }
    if (s_stg.mode == 2 && !s_stg.th) s_stg.want = 0;            /* the thread never started: no turn may switch the ring on */
    if (s_stg.want != s_stg.run) stg_switch(s_stg.want);
    stg_say();
}
static int px_init(void* user, u32 w, u32 h) { STG_R; return r->init ? r->init(r->user, w, h) : 0; }
static void px_shutdown(void* user)
{
    STG_R;
    if (s_stg.run) { stg_call(stg_none, NULL, SW_END); s_stg.run = 0; rsx_draw_engine_set_staged(0); }
    if (s_stg.th) {
        EnterCriticalSection(&s_stg.m); s_stg.quit = 1; WakeAllConditionVariable(&s_stg.c_data); LeaveCriticalSection(&s_stg.m);
        WaitForSingleObject(s_stg.th, INFINITE); CloseHandle(s_stg.th); s_stg.th = NULL;
    }
    if (r->shutdown) r->shutdown(r->user);
    if (s_stg.locks) { DeleteCriticalSection(&s_stg.m); s_stg.locks = 0; }
    free(s_stg.buf); s_stg.buf = NULL; s_stg.mode = 0;
}
static int stg_env(const char* name, int def) { const char* e = getenv(name); return e && *e ? atoi(e) : def; }

/* The table for the engine: the real one, or with RSX_STAGE this file's. */
static const rsx_draw_backend* stg_table(const rsx_draw_backend* real)
{
    const int mode = stg_env("RSX_STAGE", 0);
    if (mode != 1 && mode != 2) return real;
    if (real->texture_create_3d || real->depth_as_color || real->clear_color_rect || real->clear_depth_stencil_rect || real->depth_snapshot_into) {
        fprintf(stderr, "[stage] this backend has calls the ring does not know: off\n"); return real;
    }
    memset(&s_stg, 0, sizeof s_stg);
    { LARGE_INTEGER f; QueryPerformanceFrequency(&f); s_stg.qpf = f.QuadPart; }
    const int mb = stg_env("RSX_STAGE_MB", 64);
    s_stg.cap = 1ull << 20; while (s_stg.cap < (u64)(mb < 1 ? 1 : mb) << 20) s_stg.cap *= 2u;
    s_stg.buf = (u8*)malloc((size_t)s_stg.cap + 64u);
    if (!s_stg.buf) { fprintf(stderr, "[stage] no memory for the ring: off\n"); return real; }
    s_stg.r = real; s_stg.mode = mode;
    s_stg.ab = getenv("RSX_STAGE_AB") ? atof(getenv("RSX_STAGE_AB")) : 0.0;
    s_stg.ahead = stg_env("RSX_STAGE_AHEAD", 0) != 0;
    s_stg.check = stg_env("RSX_STAGE_CHECK", 0) != 0; s_stg.plant = stg_env("RSX_STAGE_PLANT", 0);
    s_stg.cb_want = stg_env("RSX_STAGE_CB", 0) != 0; s_stg.cb_ab = getenv("RSX_STAGE_CB_AB") ? atof(getenv("RSX_STAGE_CB_AB")) : 0.0;
    s_stg.poison = stg_env("RSX_STAGE_POISON", 0) != 0; s_stg.jitter = stg_env("RSX_STAGE_JITTER", 0) != 0;
    s_stg.spin_us = (u32)stg_env("RSX_STAGE_SPIN", 20); s_stg.wake_n = (u32)stg_env("RSX_STAGE_WAKE", 128);
    s_stg.spin_d = s_stg.spin_us; s_stg.cpu_d = stg_env("RSX_STAGE_CPU", -1);
    stg_states_read(getenv("RSX_STAGE_STATES"));
    s_stg.rnd_r = 88172645u; s_stg.rnd_d = 521288629u;
    rsx_draw_backend* b = &s_stg.be;
    *b = *real;
#define STG_SET(f) b->f = real->f ? px_##f : NULL
    STG_SET(submit_and_wait); STG_SET(texture_create); STG_SET(texture_upload); STG_SET(texture_release);
    STG_SET(color_target_create); STG_SET(color_target_release); STG_SET(color_target_write); STG_SET(surface_view);
    STG_SET(depth_target_create); STG_SET(depth_target_release); STG_SET(depth_snapshot); STG_SET(pipeline_create); STG_SET(pipeline_release);
    STG_SET(bind_targets); STG_SET(bind_pipeline); STG_SET(bind_vs_constants); STG_SET(bind_ps_constants); STG_SET(vs_constant_rows);
    STG_SET(bind_textures); STG_SET(bind_vertex_textures); STG_SET(set_viewport); STG_SET(set_scissor); STG_SET(set_stencil_ref);
    STG_SET(set_depth_bounds); STG_SET(set_blend_color); STG_SET(set_depth_bias); STG_SET(draw); STG_SET(clear_color); STG_SET(clear_depth_stencil);
    STG_SET(present); STG_SET(readback); STG_SET(depth_readback); STG_SET(color_snapshot); STG_SET(color_snapshot_rect);
    STG_SET(geom_alloc); STG_SET(geom_free); STG_SET(geom_refused); STG_SET(geom_freed); STG_SET(geom_again); STG_SET(draw_resident);
    STG_SET(inplace_ready); STG_SET(draw_inplace); STG_SET(check_inplace); STG_SET(inplace_report); STG_SET(inplace_cold); STG_SET(warm_inplace);
    STG_SET(inplace_have); STG_SET(inplace_counts); STG_SET(inplace_walk);
#undef STG_SET
    b->init = px_init; b->shutdown = px_shutdown; b->in_order = px_in_order;
    InitializeCriticalSection(&s_stg.m); InitializeConditionVariable(&s_stg.c_data); InitializeConditionVariable(&s_stg.c_room); s_stg.locks = 1;
    return b;
}
/* After the engine and the backend are up. */
static void stg_start(void)
{
    if (!s_stg.mode) return;
    if (s_stg.mode == 2) {
        s_stg.parked = 1;
        if (stg_env("RSX_STAGE_PLANT", 0) != 2)                  /* 2: test, as if the thread could not start */
        s_stg.th = CreateThread(NULL, 16u << 20, stg_thread, NULL, 0x00010000u /* STACK_SIZE_PARAM_IS_A_RESERVATION */, NULL);     /* it makes pipelines: the translator goes deep */
        if (!s_stg.th) { fprintf(stderr, "[stage] the thread did not start: everything goes today's way\n"); s_stg.want = 0; return; }
    }
    if (s_stg.cb_want) {
        const int mb = stg_env("RSX_STAGE_CB_MB", 64);
        s_stg.cb_size = 1ull << 20; while (s_stg.cb_size < (u64)(mb < 1 ? 1 : mb) << 20) s_stg.cb_size *= 2u;
        s_stg.cb = stg_hook_cb_open((u32)s_stg.cb_size, &s_stg.cb_align); s_stg.cb_on = s_stg.cb != NULL;
        if (s_stg.cb) fprintf(stderr, "[stage] constants straight into a mapped buffer of %u MB%s\n", (u32)(s_stg.cb_size >> 20), s_stg.cb_ab > 0.0 ? ", in turns" : "");
        else fprintf(stderr, "[stage] no mapped buffer for the constants: they go through the ring\n");
    }
    s_stg.want = 1;
    if (s_stg.n_sts) stg_state_go(0);
    for (u32 k = 0; k < s_stg.n_sts; k++) fprintf(stderr, "[stage] state %u: %s | drawing stage %s, looks at an empty ring for %u us, woken after %u records, processor %d, constants in place %d\n",
            k, s_stg.sts[k].name, s_stg.sts[k].on ? "on" : "off", s_stg.sts[k].spin, s_stg.sts[k].wake, s_stg.sts[k].cpu, s_stg.cb && s_stg.sts[k].cb);
    fprintf(stderr, "[stage] mode %d (%s), ring %u MB%s%s%s%s%s\n", s_stg.mode, s_stg.mode == 1 ? "ring, one thread" : "drawing stage on its own thread", (u32)(s_stg.cap >> 20),
            s_stg.ahead ? ", one present may be behind" : "", s_stg.check ? ", calls compared" : "", s_stg.poison ? ", rows not read are spoiled" : "", s_stg.jitter ? ", random pauses" : "", s_stg.ab > 0.0 ? ", in turns" : "");
    stg_switch(s_stg.want);
}
#endif
