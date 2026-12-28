/*
 * ps3recomp - platform-neutral RSX draw engine (see rsx_draw_engine.h)
 *
 * The orchestration carried across from libs/video/rsx_live_draw.c, the
 * NV4097 -> D3D12 engine a title has shipped on. Line numbers in the comments
 * below are that file's, so the two can be read side by side; the file itself
 * is vendored and stays exactly as it is.
 *
 * What is deliberately left out, because it is not renderer behaviour a title
 * needs: the shader disk cache, movie mode and its compositor, the a010
 * probe, and every YZ_PERF_PROFILE block.
 */
#include "rsx_draw_engine.h"

#include "rsx_fp_decompiler.h"
#include "rsx_primitives.h"
#include "rsx_restart_cuts.h"
#include "rsx_tiling.h"
#include "rsx_vertex_formats.h"
#include "rsx_vp_decompiler.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include "ps3emu/log_first.h"
#include "../../runtime/memory/vm_watch.h"
#include "../../runtime/memory/vm_swatch.h"
#ifndef _WIN32
#include <setjmp.h>
#include <signal.h>
#endif
/* cellGcmSys.c: bumped at every point guest memory the RSX reads may change
 * (eng_vc_range_hash) */
extern volatile unsigned g_rsx_sync_epoch;
/* four-lane 64-bit content hash, defined with the vertex cache */
static u64 eng_vc_hash(u64 h, const u8* p, u64 n);

/* Guest memory and the RSX offset resolvers, declared the way every backend
 * that reads guest data declares them (rsx_vertex_fetch.h). */
extern u8* vm_base;
u32 cellGcmResolveLocated(int local, u32 offset);
/* cellGcmSys.c: the display buffers registered before the engine came up. */
void cellGcm_replay_display_buffers_to_engine(void);
/* Non-zero only when the offset's page is in the IO table, so a caller can
 * tell IO-mapped main memory from "assume VRAM". */
u32 cellGcmResolveIO(u32 offset);
/* The guest VM's OOB guard: the size a host backed, or 0 for "the whole 32-bit
 * space is backed and no check is needed" (runtime/memory/vm.h). */
extern u32 ppu_vm_size;

/* ------------------------------------------------------------------------- */

#define ENG_MAX_SURFACES   256  /* capacity; in use: s_surf_max (PS3RECOMP_RSX_SURFACES, default 128) */
#define ENG_MAX_ZDEPTHS    256  /* capacity; in use: s_zeta_max (PS3RECOMP_RSX_ZETAS, default 128) */
#define ENG_MAX_TEXTURES   RSX_DRAW_ENGINE_TEXTURE_CACHE
#define ENG_MAX_VTEXTURES  64
#define ENG_MAX_PIPELINES  8192
#define ENG_PIPELINE_INDEX 16384u        /* open-addressed key index, 2x the table */
#define ENG_VP_MEMO        64   /* was 8: thrashed like the FP memo (swarm/rsx_program_analysis.md) */
#define ENG_MAX_BATCHES    256
#define ENG_VERT_STRIDE    (RSX_DSP_NUM_VERTEX_ATTR * 16u)
#define ENG_INVALID        0xFFFFFFFFu
/* Guest textures larger than this are a misdecoded register, not an image;
 * rsx_live_draw.c rejects the same 4096 bound (2033). */
#define ENG_MAX_TEX_DIM    4096u
/* A surface declaration beyond this is a guest pointer read as clip
 * dimensions. rsx_live_draw.c's surface-guard (2625) preserves the existing
 * target rather than destroying a live one. */
#define ENG_MAX_SURFACE_DIM 8192u

/* VPConst: the transform constants, vp_posscale, vp_posoffset, and the Metal
 * translator's vp_pointsize row (rsx_vp_decompiler.h). */
#define ENG_VP_CB_BYTES    ((RSX_DSP_NUM_CONSTANTS + 3) * 16u)
#define ENG_FP_MAX_BYTES   0x10000u

#define M_ALPHA_TEST_ENABLE   0x0304
#define M_ALPHA_FUNC          0x0308
#define M_ALPHA_REF           0x030C
#define M_BLEND_ENABLE        0x0310
#define M_BLEND_SFACTOR       0x0314
#define M_BLEND_DFACTOR       0x0318
#define M_BLEND_COLOR         0x031C
#define M_BLEND_EQUATION      0x0320
#define M_BLEND_COLOR2        0x037C
#define M_COLOR_MASK          0x0324
#define M_STENCIL_TEST_ENABLE 0x0328
#define M_STENCIL_MASK        0x032C
#define M_STENCIL_FUNC        0x0330
#define M_STENCIL_FUNC_REF    0x0334
#define M_STENCIL_FUNC_MASK   0x0338
#define M_STENCIL_OP_FAIL     0x033C
#define M_STENCIL_OP_ZFAIL    0x0340
#define M_STENCIL_OP_ZPASS    0x0344
#define M_TWO_SIDED_STENCIL   0x0348
#define M_BACK_STENCIL_FUNC   0x0350
#define M_BACK_STENCIL_OP_FAIL  0x035C
#define M_BACK_STENCIL_OP_ZFAIL 0x0360
#define M_BACK_STENCIL_OP_ZPASS 0x0364
#define M_DEPTH_BOUNDS_ENABLE 0x0380
#define M_DEPTH_BOUNDS_MIN    0x0384
#define M_DEPTH_BOUNDS_MAX    0x0388
#define M_SCISSOR_HORIZONTAL  0x08C0
#define M_SCISSOR_VERTICAL    0x08C4
#define M_DEPTH_FUNC          0x0A6C
#define M_DEPTH_WRITE         0x0A70
#define M_DEPTH_TEST_ENABLE   0x0A74
#define M_ZSTENCIL_CLEAR      0x1D8C
#define M_POLY_OFFSET_POINT   0x0A60
#define M_POLY_OFFSET_LINE    0x0A64
#define M_POLY_OFFSET_FILL    0x0A68
#define M_POLY_OFFSET_FACTOR  0x0A78
#define M_POLY_OFFSET_BIAS    0x0A7C
#define M_ZMIN_MAX_CONTROL    0x1D78
/* Point state. NV4097_SET_POINT_SIZE 0x1EE0 is an f32 in pixels;
 * NV4097_SET_VERTEX_ATTRIB_OUTPUT_MASK 0x1FF4 (the NV40 VP_RESULT_EN) has a
 * bit per vertex-program output, and RSX_VP_OUTPUT_MASK_POINT_SIZE is the
 * point-size output's. Sources are listed at the vp_pointsize row,
 * rsx_vp_decompiler.h. */
#define M_POINT_SIZE            0x1EE0
#define M_VERTEX_OUTPUT_MASK    0x1FF4

/* ---- module state -------------------------------------------------------- */

typedef struct {
    u32 location, offset;
    u32 w, h;
    u32 pitch;              /* guest bytes per row, from SET_SURFACE_PITCH */
    u32 aa_grid;            /* samples per pixel, aa_sx | aa_sy << 8          */
    rsx_be_format fmt;
    u32 handle;
    u32 feedback;          /* last immutable own-target copy, engine-owned */
    u64 feedback_pass;     /* g.pass_serial that copy may still be shared in, or 0 */
    u32 sub, sub_w, sub_h; /* last corner copy (eng_subrect_copy), engine-owned */
    u64 sub_serial;        /* color_serial it was taken at                      */
    u64 color_serial;       /* g.write_serial of the last colour write, or 0 */
    int guest_dirty;        /* rendered since guest memory last got a copy   */
    u32 last_use;           /* g.frames when last bound, sampled or presented */
    /* The target this address had before its format or size last changed,
     * kept for a switch back (eng_surface_get; PS3RECOMP_ENG_TARGET_TWIN). */
    u32 alt_handle, alt_w, alt_h, alt_aa;
    rsx_be_format alt_fmt;
} eng_surface;

typedef struct {
    u32 location, offset;
    u32 w, h;
    u32 handle;
    u32 snapshot;          /* sampleable copy, or 0                        */
    u32 snap_w, snap_h;    /* the region that copy holds                    */
    int cleared;
    int had_write;
    int snapshot_valid;
    u64 depth_serial;      /* g.write_serial of the last depth write or clear */
    int guest_dirty;       /* written since guest memory last got a copy     */
    u32 zfmt, pitch;       /* SURFACE_FORMAT depth field and zeta pitch then */
    u32 used_w, used_h;    /* the clip that write went through              */
    u32 conv;              /* depth_as_color of the depth at conv_serial, or 0 */
    u32 conv_w, conv_h, conv_fmt;
    u64 conv_serial;
    u32 last_use;          /* g.frames when last bound or sampled             */
    u32 ext_w, ext_h;      /* the largest clip it was bound with: past it,
                            * nothing was drawn or cleared (eng_clear_rect) */
    u32 dbz_copy;          /* float copy for the emulated depth-bounds test */
    u32 dbz_w, dbz_h;
    u64 dbz_serial;        /* depth_serial that copy holds                 */
    u32 dbz_pass;          /* s_dbz_pass_id when that copy was taken       */

} eng_zdepth;

typedef struct {
    u32 location, offset, format, width, height, pitch, remap, cubemap;
    u32 handle;
    u64 content_hash;
    u64 sparse_hash;            /* eng_texture_sparse_hash, the per-frame check */
    u32 last_full_frame;        /* g.frames of the last full content hash */
    u32 last_hash_frame;
    u64 last_use_serial;
    u32 depth;                  /* slices of a 3D texture, else 1 */
    u32 levels;                 /* SET_TEXTURE_FORMAT mipmap count it was built with */
    int rewritten;              /* guest bytes rewritten by the engine itself */
    u32 span, span_levels;      /* eng_texture_span(_3d) of the key with span_levels mips; span 0: not kept */
    /* PS3RECOMP_ENG_TEX_WATCH (see eng_texw): the software write watch on this texture's bytes */
    u32 wepoch;                 /* vm_swatch_arm's epoch, 0 = not watched */
    u32 wea, wbytes;            /* the guest range it covers */
    u32 wframe;                 /* g.frames when it was armed */
    u16 wstable;                /* per-frame checks in a row that found the bytes unchanged */
    u8  wtrust;                 /* the watch is believed: a full hash taken under it matched */
    u8  wnever;                 /* the bytes changed under an unbroken watch once: never watched again */

} eng_texture;

typedef struct {
    u64 key;
    u32 handle;
    u8 fixed;
    u16 tex_used;           /* units the pixel program samples */
    u64 vc_groups;          /* vp_c rows the vertex shader can read, 8 rows a bit; 0 = any */
    u64 fp_hash;            /* eng_fp_debug_hash of the guest fragment program */
} eng_pipeline;

typedef struct { u32 first, count; } eng_batch;

/* A vertex program's identity hash, remembered with the exact bytes it was
 * computed from: the transform program changes only on upload, but every
 * draw re-derives the pipeline key from it. */
typedef struct {
    const u8* uc;
    u32 bytes;
    u64 seed, hash;
    u8 copy[RSX_DSP_VP_INSTR * 16u];
} eng_vp_memo;

typedef struct {
    u32 location, offset, pitch, width, height;
    int valid;
} eng_display_buffer;

static struct {
    const rsx_draw_backend* be;
    int ready;
    int default_on;
    u32 width, height;

    rsx_dispatch rsx;
    rsx_dsp_texture decoded_textures[RSX_DSP_NUM_TEXTURES];
    u32 decoded_textures_valid;

    eng_surface surfaces[ENG_MAX_SURFACES];
    u32 n_surfaces;
    eng_zdepth zdepths[ENG_MAX_ZDEPTHS];
    u32 n_zdepths;
    eng_texture textures[ENG_MAX_TEXTURES];
    u32 n_textures;
    eng_pipeline pipelines[ENG_MAX_PIPELINES];
    u32 n_pipelines;
    u16 pipeline_index[ENG_PIPELINE_INDEX];   /* pipelines[] slot + 1, 0 = empty */
    eng_vp_memo vp_memo[ENG_VP_MEMO];
    u32 vp_memo_next;
    eng_display_buffer display_buffers[8];

    u32 frames;
    u64 texture_use_serial;
    u32 guest_draws;
    u32 last_guest_draws;
    u32 last_present_surface;
    u32 last_flip_buffer;
    u64 write_serial;       /* orders colour and depth writes to one address */
    /* The pass the engine is in: a run of draws and clears into one unchanged
     * colour target set and zeta (eng_pass_note). pass_serial is bumped when
     * that set changes; an own-target feedback copy is shared inside one. */
    u64 pass_serial;
    u32 pass_n, pass_targets[RSX_BE_MAX_COLOR_TARGETS];
    u32 pass_zloc, pass_zoff;

    /* staging: decoded texture levels, the constant blocks, the index list */
    u8* tex_staging;
    u32 tex_staging_cap;
    u8* vp_cb;
    u8* fp_cb;
    u32 fp_cb_cap;
    u32* indices;
    u32 index_cap;

    rsx_fp_constant_block fp_constants;
} g;

/* The decompilers' HLSL. The VP decompiler builds bodies up to 192 KB. */
static char s_vs_hlsl[256 * 1024];
static char s_ps_hlsl[256 * 1024];

/* The draw accumulator: one BEGIN_END group's batches, references and cuts. */
static struct {
    eng_batch arr[ENG_MAX_BATCHES];
    u32 n_arr;
    eng_batch idx[ENG_MAX_BATCHES];
    u32 n_idx;
    u32 n_packets;

    rsx_vertex_ref* refs;
    u32 n_refs, cap_refs, n_source_refs;
    int refs_remapped;
    rsx_vertex_remap ref_remap;

    u32* cuts;
    u32 n_cuts, cap_cuts;

    u8* verts;
    u64 verts_cap;
    u32 n_verts;

    /* Canonical ATTR0..15 float4 snapshots for register-based vertices.
     * Bounded separately from compact GPU staging; never fetch stale arrays. */
    float (*immediate)[RSX_DSP_NUM_VERTEX_ATTR][4];
    u32 n_immediate, cap_immediate;

    rsx_vertex_layout_plan layout;
    rsx_vertex_fetch_plan fetch_plan;
    int fetch_ok;

    /* INLINE_ARRAY stream for this group, when the vertices came down the
     * FIFO rather than from a vertex array. */
    const u8* inl;
    u32 inl_bytes;
    u32 inline_dropped_at_begin;
} dc;

/* ---- guest memory -------------------------------------------------------- */

/* rsx_dsp_* locations are RSX_LOCATION_LOCAL = 0 / _MAIN = 1;
 * cellGcmResolveLocated's argument is the opposite sense (1 = local), and
 * getting that backwards resolves every VRAM object through the IO table. */
static rsx_vertex_guest_ptr_fn s_guest_reader;
static void* s_guest_user;

void rsx_draw_engine_set_guest_memory(rsx_vertex_guest_ptr_fn reader, void* user)
{
    s_guest_reader = reader;
    s_guest_user = user;
}

static const u8* eng_guest_ptr(void* user, u32 location, u32 offset,
                               u32 min_bytes)
{
    (void)user;
    if (!min_bytes || min_bytes > (256u << 20)) return NULL;
    if (s_guest_reader) return s_guest_reader(s_guest_user, location, offset, min_bytes);
    if (!vm_base) return NULL;
    const u32 ea = cellGcmResolveLocated(location == RSX_LOCATION_LOCAL, offset);
    if (!ea) return NULL;
    if (ppu_vm_size && (u64)ea + min_bytes > ppu_vm_size) return NULL;
    return vm_base + ea;
}

/* Guest memory as the engine reaches it, for the tiled range copies (rsx_tiling.h). */
static u8* eng_tiled_ptr(void* user, u32 location, u32 offset, u32 len)
{
    return (u8*)eng_guest_ptr(user, location, offset, len);
}

/* a tiled store of the engine's: a write no store table sees (vm_swatch.h) */
static void eng_tiled_store(void* user, u8* dst, const u8* src, u32 len)
{
    (void)user;
    memcpy(dst, src, len);
    vm_note_host_write(dst, len);
}
static const rsx_tiled_mem s_eng_mem = { eng_tiled_ptr, eng_tiled_store, NULL };

/* Whether [offset, offset + len) touches a tile bound over main memory. */
static int eng_tiled(u32 location, u32 offset, u32 len)
{
    rsx_tile t;
    return rsx_tiling_find(location, offset, len, &t);
}

static u8* s_detiled;
static u32 s_detiled_cap;

/* Guest bytes as the RSX reads them: through the tiling where a tile bound
 * over main memory covers them, as they lie elsewhere. The result lasts
 * until the next call. */
static const u8* eng_guest_linear(u32 location, u32 offset, u32 len)
{
    const u8* raw = eng_guest_ptr(NULL, location, offset, len);
    if (!raw || !eng_tiled(location, offset, len)) return raw;
    if (s_detiled_cap < len) {
        u8* n = (u8*)realloc(s_detiled, len);
        if (!n) return NULL;
        s_detiled = n;
        s_detiled_cap = len;
    }
    rsx_tiled_read(&s_eng_mem, location, offset, s_detiled, len);
    return s_detiled;
}

/* Detiled copies the vertex, index and program fetches of one draw read
 * (eng_fetch_ptr). The fetch plan keeps pointers into them for the whole
 * draw, so a chunk never moves; all are reused from the next draw on. */
#define ENG_ARENA_CHUNK (1u << 20)
typedef struct eng_arena_chunk {
    struct eng_arena_chunk* next;
    u32 cap, used;
    u8 data[];
} eng_arena_chunk;
static eng_arena_chunk* s_arena;

static u8* eng_arena_alloc(u32 bytes)
{
    bytes = (bytes + 15u) & ~15u;
    for (eng_arena_chunk* c = s_arena; c; c = c->next)
        if (c->cap - c->used >= bytes) {
            u8* p = c->data + c->used;
            c->used += bytes;
            return p;
        }
    const u32 cap = bytes > ENG_ARENA_CHUNK ? bytes : ENG_ARENA_CHUNK;
    eng_arena_chunk* c = (eng_arena_chunk*)malloc(sizeof(*c) + cap);
    if (!c) return NULL;
    c->next = s_arena;
    c->cap = cap;
    c->used = bytes;
    s_arena = c;
    return c->data;
}

static void eng_arena_reset(void)
{
    for (eng_arena_chunk* c = s_arena; c; c = c->next) c->used = 0;
}

/* [offset, offset + len) read through the tiling into the arena; what
 * guest memory does not back reads as zero. */
static const u8* eng_fetch_detiled(u32 location, u32 offset, u32 len)
{
    if ((u64)offset + len > 0x100000000ull) len = (u32)(0x100000000ull - offset);
    u8* p = len ? eng_arena_alloc(len) : NULL;
    if (p) rsx_tiled_read(&s_eng_mem, location, offset, p, len);
    return p;
}

/* eng_guest_ptr for the vertex, index and program fetches: a range that
 * touches a tiled main-memory region comes back detiled, valid until the
 * next draw. */
static const u8* eng_fetch_ptr(void* user, u32 location, u32 offset, u32 min_bytes)
{
    const u8* raw = eng_guest_ptr(user, location, offset, min_bytes);
    if (!raw || !eng_tiled(location, offset, min_bytes)) return raw;
    return eng_fetch_detiled(location, offset, min_bytes);
}

/* RSX_RFIX_TIME=1: the pipeline lookup's pieces, in ticks (printed with "[rtime]"). */
#if defined(__x86_64__) || defined(_M_X64)
#  if defined(_MSC_VER)
#    include <intrin.h>
#  else
#    include <x86intrin.h>
#  endif
#  define ENG_PTICKS() ((u64)__rdtsc())
#else
#  define ENG_PTICKS() ((u64)0)
#endif
extern int g_rsx_rtime_on;
static u64 s_rtime_pipe, s_rtime_progs, s_rtime_key, s_rtime_rsh;

/* PS3RECOMP_ENG_PIPE_MEMO=1: the pipeline lookup reuses what did not change
 * since an earlier draw -- the values derived from the sixteen texture units
 * (while no texture register changed value: s_tex_gen), the vertex program's
 * hash and branch-bit test (while no program word changed: rsx_dispatch.vp_gen)
 * and the render-state hash (same fields, same seed). The key is the same
 * number as before. =2: every reused value is also computed the long way and
 * compared ("[pipe memo]" counts them). 0 / unset: the long way only. */
static u32 s_tex_gen = 1;   /* bumped whenever a fragment texture register changes value */

/* PS3RECOMP_ENG_TEX_ONCE=1 (render item R4; 0 / unset: as before): a draw's
 * texture bookkeeping is done once per change instead of once per draw.
 *  - A fragment unit whose texture came straight from the texture cache (no
 *    render target and no depth target at its address) is bound again from a
 *    memo keyed by what its registers decode to, while no surface, depth
 *    target or cache entry changed address or handle (s_table_gen) and the
 *    cache entry has had this frame's content check.
 *    The memo path does what the long path does for such a unit and nothing
 *    else: the same sampler, the same handle, the same use-serial bump.
 *  - The four vertex texture units are decoded once per register change
 *    (s_vtex_gen) instead of eight times a draw.
 *  - A cache entry keeps its byte span (a pure function of its key and mip
 *    count), which the bind needed only to return 0 for a layout with none.
 * =2: nothing is reused; every answer the memos would have given is compared
 * with the long path's ("[tex-once] ... MISMATCHES").
 * RSX_TEX_AB=<seconds>: on/off turns by the wall clock ("[tex-ab] on|off"). */
static u32 s_vtex_gen = 1;
static u32 s_table_gen = 1;
static int s_tex_once_mode = -1, s_tex_once_off;
static struct { u64 binds, hits, checks, mism; } s_texonce;
static int eng_tex_once(void)
{
    if (s_tex_once_mode < 0) {
        const char* e = getenv("PS3RECOMP_ENG_TEX_ONCE");
        s_tex_once_mode = e ? atoi(e) : 0;
        if (s_tex_once_mode < 0 || s_tex_once_mode > 2) s_tex_once_mode = 0;
        if (s_tex_once_mode)
            fprintf(stderr, "[tex-once] texture bookkeeping once per change%s\n",
                    s_tex_once_mode == 2 ? " (check mode: nothing reused, every memo answer compared)" : "");
    }
    return s_tex_once_off ? 0 : s_tex_once_mode;
}
static void eng_tex_once_mismatch(const char* what, u32 unit, u32 a, u32 b)
{
    if (s_texonce.mism++ < 12)
        fprintf(stderr, "[tex-once] MISMATCH: %s, unit %u: memo 0x%X, long path 0x%X\n", what, unit, a, b);
}
static void eng_tex_once_forget(void)
{
    s_vtex_gen++;
    s_table_gen++;
}

static int eng_pipe_memo_mode(void)
{
    static int mode = -1;
    if (mode < 0) {
        const char* e = getenv("PS3RECOMP_ENG_PIPE_MEMO");
        mode = e ? atoi(e) : 0;
        if (mode < 0 || mode > 2) mode = 0;
        if (mode) fprintf(stderr, "[pipe memo] pipeline lookup reuses unchanged inputs%s\n", mode == 2 ? " (every value checked)" : "");
    }
    return mode;
}
static void eng_pm_check(int same, const char* what)
{
    static u32 checked, bad;
    checked++;
    if (!same) bad++;
    if (!(checked & 0xFFFFFu) || (!same && bad <= 8))
        fprintf(stderr, "[pipe memo] %u values checked, %u MISMATCHES%s%s\n", checked, bad, same ? "" : " -- ", same ? "" : what);
}

static u64 eng_fnv1a(const void* data, u32 n, u64 hash)
{
    const u8* p = (const u8*)data;
    for (u32 i = 0; i < n; i++) { hash ^= p[i]; hash *= 1099511628211ull; }
    return hash;
}

/* eng_fnv1a(uc, bytes, seed) for a vertex program, reused while the bytes
 * are unchanged. A byte compare is far cheaper than the byte-serial hash. */
static u64 eng_vp_hash(const u8* uc, u32 bytes, u64 seed)
{
    if (bytes > sizeof g.vp_memo[0].copy) return eng_fnv1a(uc, bytes, seed);
    /* s_gen[i]: the vp_gen at which entry i's copy was last seen equal to the
     * program words; while it stands the words are those bytes (only for a
     * pointer into g.rsx.vp, which is what vp_gen counts changes of). */
    static u32 s_gen[ENG_VP_MEMO];
    const int pm = eng_pipe_memo_mode() &&
        uc >= (const u8*)g.rsx.vp && uc + bytes <= (const u8*)g.rsx.vp + sizeof g.rsx.vp;
    for (u32 i = 0; i < ENG_VP_MEMO; i++) {
        eng_vp_memo* m = &g.vp_memo[i];
        if (!(m->uc == uc && m->bytes == bytes && m->seed == seed)) continue;
        if (pm && s_gen[i] == g.rsx.vp_gen) {
            if (eng_pipe_memo_mode() == 2) eng_pm_check(!memcmp(m->copy, uc, bytes), "vertex program bytes");
            return m->hash;
        }
        if (!memcmp(m->copy, uc, bytes)) { s_gen[i] = g.rsx.vp_gen; return m->hash; }
    }
    const u32 mi = g.vp_memo_next++ % ENG_VP_MEMO;
    s_gen[mi] = g.rsx.vp_gen;
    eng_vp_memo* m = &g.vp_memo[mi];
    m->uc = uc;
    m->bytes = bytes;
    m->seed = seed;
    memcpy(m->copy, uc, bytes);
    m->hash = eng_fnv1a(uc, bytes, seed);
    return m->hash;
}

static u32 eng_pipeline_slot(u64 key)
{
    return (u32)((key ^ (key >> 29)) * 0x9E3779B97F4A7C15ull >> 40) & (ENG_PIPELINE_INDEX - 1u);
}

/* ---- render state -------------------------------------------------------- */

/* PS3RECOMP_ENG_DEPTH_CLAMP=0: always clip at the near and far planes, as
 * before SET_ZMIN_MAX_CONTROL was honoured. */
static int eng_depth_clamp_on(void)
{
    static int on = -1;
    if (on < 0) {
        const char* e = getenv("PS3RECOMP_ENG_DEPTH_CLAMP");
        on = !(e && *e && atoi(e) == 0);
    }
    return on;
}

void rsx_draw_engine_decode_render_state(const rsx_dispatch* rsx,
                                         rsx_be_render_state* rs)
{
    memset(rs, 0, sizeof(*rs));
    rs->alpha_test_enable = rsx_dsp_reg(rsx, M_ALPHA_TEST_ENABLE) & 1;
    rs->alpha_func   = rsx_dsp_reg(rsx, M_ALPHA_FUNC);
    rs->alpha_ref_raw = rsx_dsp_reg(rsx, M_ALPHA_REF);
    rsx_dsp_surface sf;
    rsx_dsp_get_surface(rsx, &sf);
    rs->alpha_ref_format = sf.color_format;
    rs->rt_fp16 = sf.color_format == RSX_SURFACE_FMT_F_W16Z16Y16X16;
    rs->blend_enable = rsx_dsp_reg(rsx, M_BLEND_ENABLE) & 1;
    const u32 sfac = rsx_dsp_reg(rsx, M_BLEND_SFACTOR);
    const u32 dfac = rsx_dsp_reg(rsx, M_BLEND_DFACTOR);
    const u32 eq   = rsx_dsp_reg(rsx, M_BLEND_EQUATION);
    rs->sf_rgb = sfac & 0xFFFF; rs->sf_a = sfac >> 16;
    rs->df_rgb = dfac & 0xFFFF; rs->df_a = dfac >> 16;
    rs->eq_rgb = eq & 0xFFFF;   rs->eq_a = eq >> 16;
    rs->depth_test  = rsx_dsp_reg(rsx, M_DEPTH_TEST_ENABLE) & 1;
    rs->depth_write = rsx_dsp_reg(rsx, M_DEPTH_WRITE) & 1;
    rs->depth_func  = rsx_dsp_reg(rsx, M_DEPTH_FUNC);
    rs->cull_enable = rsx_dsp_reg(rsx, 0x183C) & 1;
    rs->cull_face   = rsx_dsp_reg(rsx, 0x1830);
    rs->front_face  = rsx_dsp_reg(rsx, 0x1834);
    /* The RAW register: a game-written 0 is a real "write no colour channel"
     * (a depth-prime pass), and rsx_dispatch_init seeds the nv40 reset value
     * so never-written reads as all-on. */
    rs->color_mask  = rsx_dsp_reg(rsx, M_COLOR_MASK);
    rs->color_mask_mrt = rsx_dsp_reg(rsx, 0x0370) & 0xFFF0u;
    rs->blend_mrt      = rsx_dsp_reg(rsx, 0x036C) & 0xEu;
    rs->stencil_enable    = rsx_dsp_reg(rsx, M_STENCIL_TEST_ENABLE) & 1;
    rs->stencil_two_sided = rsx_dsp_reg(rsx, M_TWO_SIDED_STENCIL) & 1;
    rs->s_func       = rsx_dsp_reg(rsx, M_STENCIL_FUNC);
    rs->s_func_mask  = rsx_dsp_reg(rsx, M_STENCIL_FUNC_MASK) & 0xFF;
    rs->s_write_mask = rsx_dsp_reg(rsx, M_STENCIL_MASK) & 0xFF;
    rs->s_fail       = rsx_dsp_reg(rsx, M_STENCIL_OP_FAIL);
    rs->s_zfail      = rsx_dsp_reg(rsx, M_STENCIL_OP_ZFAIL);
    rs->s_zpass      = rsx_dsp_reg(rsx, M_STENCIL_OP_ZPASS);
    rs->bs_func      = rsx_dsp_reg(rsx, M_BACK_STENCIL_FUNC);
    rs->bs_fail      = rsx_dsp_reg(rsx, M_BACK_STENCIL_OP_FAIL);
    rs->bs_zfail     = rsx_dsp_reg(rsx, M_BACK_STENCIL_OP_ZFAIL);
    rs->bs_zpass     = rsx_dsp_reg(rsx, M_BACK_STENCIL_OP_ZPASS);
    rs->depth_bounds_test = rsx_dsp_reg(rsx, M_DEPTH_BOUNDS_ENABLE) & 1;
    /* SET_ZMIN_MAX_CONTROL (cellGcmSetZMinMaxControl): bits 0-3 clip at the
     * near and far planes, 4-7 clamp the depth, 8-11 clip ignoring W; reset
     * value 1 (rsx_dispatch_init). As RPCS3's Vulkan renderer: clamp when the
     * clamp is on or near/far clipping is off. Shadow-map passes draw their
     * casters this way ("pancaking"): a caster between the light and the
     * cascade's near plane lands on depth 0 instead of being cut away, so
     * clipped, the shadows of tall objects vanish from the near cascade. */
    {
        const u32 z = rsx_dsp_reg(rsx, M_ZMIN_MAX_CONTROL);
        rs->depth_clamp = eng_depth_clamp_on() && ((z & 0xF0u) != 0 || (z & 0x0Fu) == 0);
    }
}

u64 rsx_draw_engine_hash_render_state(const rsx_be_render_state* rs, u64 hash)
{
#define ENG_HASH_FIELD(name) hash = eng_fnv1a(&rs->name, sizeof(rs->name), hash)
    /* The alpha REFERENCE is deliberately absent: it lives in the fragment
     * constant block, so a title animating a fade must not compile a new
     * pipeline per frame. Enable and compare mode still select a variant.
     * Every field is listed by name so struct padding can never be identity
     * (rsx_live_draw.c:3151-3185). */
    ENG_HASH_FIELD(alpha_test_enable);
    ENG_HASH_FIELD(alpha_func);
    ENG_HASH_FIELD(blend_enable);
    ENG_HASH_FIELD(sf_rgb);
    ENG_HASH_FIELD(df_rgb);
    ENG_HASH_FIELD(sf_a);
    ENG_HASH_FIELD(df_a);
    ENG_HASH_FIELD(eq_rgb);
    ENG_HASH_FIELD(eq_a);
    ENG_HASH_FIELD(depth_test);
    ENG_HASH_FIELD(depth_write);
    ENG_HASH_FIELD(depth_func);
    ENG_HASH_FIELD(cull_enable);
    ENG_HASH_FIELD(cull_face);
    ENG_HASH_FIELD(front_face);
    ENG_HASH_FIELD(color_mask);
    ENG_HASH_FIELD(color_mask_mrt);
    ENG_HASH_FIELD(blend_mrt);
    ENG_HASH_FIELD(rt_fp16);
    ENG_HASH_FIELD(stencil_enable);
    ENG_HASH_FIELD(stencil_two_sided);
    ENG_HASH_FIELD(s_func);
    ENG_HASH_FIELD(s_func_mask);
    ENG_HASH_FIELD(s_write_mask);
    ENG_HASH_FIELD(s_fail);
    ENG_HASH_FIELD(s_zfail);
    ENG_HASH_FIELD(s_zpass);
    ENG_HASH_FIELD(bs_func);
    ENG_HASH_FIELD(bs_fail);
    ENG_HASH_FIELD(bs_zfail);
    ENG_HASH_FIELD(bs_zpass);
    ENG_HASH_FIELD(depth_bounds_test);
    ENG_HASH_FIELD(depth_clamp);
#undef ENG_HASH_FIELD
    return hash;
}

/* ---- topology expansion -------------------------------------------------- */

/* Every expansion is bounded by the restart cuts, so a strip that the guest
 * broke with the sentinel index gets no connecting triangle across the break.
 * Missing that decode is what upstream's aa7fb63 records as "the exploded
 * spiky mesh that occluded the scene". */
u32 rsx_draw_engine_topology_index_count(u32 primitive, u32 source_refs,
                                         const u32* cuts, u32 cut_count)
{
    const u32 segments = cut_count + 1;
    switch (primitive) {
    case RSX_PRIMITIVE_TRIANGLES:
        return source_refs - source_refs % 3u;
    case RSX_PRIMITIVE_TRIANGLE_STRIP:
    case RSX_PRIMITIVE_TRIANGLE_FAN:
    case RSX_PRIMITIVE_POLYGON: {
        u32 total = 0;
        for (u32 s = 0; s < segments; s++) {
            u32 begin, count;
            rsx_restart_segment_bounds(cuts, cut_count, source_refs, s,
                                       &begin, &count);
            (void)begin;
            if (count >= 3) total += (count - 2) * 3;
        }
        return total;
    }
    case RSX_PRIMITIVE_QUAD_STRIP: {
        /* Two vertices per quad after the first pair, so a segment of n
         * carries (n - 2) / 2 quads and an odd trailing vertex is dropped. */
        u32 total = 0;
        for (u32 s = 0; s < segments; s++) {
            u32 begin, count;
            rsx_restart_segment_bounds(cuts, cut_count, source_refs, s,
                                       &begin, &count);
            (void)begin;
            if (count >= 4) total += ((count - 2u) / 2u) * 6u;
        }
        return total;
    }
    case RSX_PRIMITIVE_QUADS:
        return (source_refs / 4u) * 6u;
    default:
        return 0;
    }
}

static u32 eng_topology_vertex(const u32* occurrence_to_unique, u32 occurrence)
{
    return occurrence_to_unique ? occurrence_to_unique[occurrence] : occurrence;
}

void rsx_draw_engine_write_topology_indices(u32 primitive, u32 source_refs,
                                            const u32* cuts, u32 cut_count,
                                            const u32* occurrence_to_unique,
                                            u32* indices)
{
    u32 write = 0;
    const u32 segments = cut_count + 1;
    switch (primitive) {
    case RSX_PRIMITIVE_TRIANGLES: {
        const u32 count = source_refs - source_refs % 3u;
        for (u32 o = 0; o < count; o++)
            indices[write++] = eng_topology_vertex(occurrence_to_unique, o);
        break;
    }
    case RSX_PRIMITIVE_TRIANGLE_STRIP:
        for (u32 s = 0; s < segments; s++) {
            u32 begin, count;
            rsx_restart_segment_bounds(cuts, cut_count, source_refs, s,
                                       &begin, &count);
            if (count < 3) continue;
            /* Odd triangles swap their first two vertices, so the whole strip
             * keeps one winding. */
            for (u32 i = 0; i + 2 < count; i++) {
                indices[write++] = eng_topology_vertex(
                    occurrence_to_unique, begin + i + (i & 1u));
                indices[write++] = eng_topology_vertex(
                    occurrence_to_unique, begin + i + 1u - (i & 1u));
                indices[write++] = eng_topology_vertex(
                    occurrence_to_unique, begin + i + 2u);
            }
        }
        break;
    /* A polygon is a convex fan around its own first vertex, which is what
     * both of this tree's other renderers make of one. */
    case RSX_PRIMITIVE_TRIANGLE_FAN:
    case RSX_PRIMITIVE_POLYGON:
        for (u32 s = 0; s < segments; s++) {
            u32 begin, count;
            rsx_restart_segment_bounds(cuts, cut_count, source_refs, s,
                                       &begin, &count);
            if (count < 3) continue;
            for (u32 i = 1; i + 1 < count; i++) {
                indices[write++] = eng_topology_vertex(occurrence_to_unique, begin);
                indices[write++] = eng_topology_vertex(occurrence_to_unique, begin + i);
                indices[write++] = eng_topology_vertex(occurrence_to_unique, begin + i + 1u);
            }
        }
        break;
    case RSX_PRIMITIVE_QUAD_STRIP:
        for (u32 s = 0; s < segments; s++) {
            u32 begin, count;
            rsx_restart_segment_bounds(cuts, cut_count, source_refs, s,
                                       &begin, &count);
            if (count < 4) continue;
            /* Every quad is split along the diagonal between the two pairs,
             * so each one keeps the strip's winding without alternating the
             * way a triangle strip has to; a cut simply starts the pairing
             * again from the segment's own first vertex. This is the
             * expansion the vtable path's emit_vertices performs. */
            for (u32 q = 0; q + 3 < count; q += 2) {
                indices[write++] = eng_topology_vertex(occurrence_to_unique, begin + q);
                indices[write++] = eng_topology_vertex(occurrence_to_unique, begin + q + 1u);
                indices[write++] = eng_topology_vertex(occurrence_to_unique, begin + q + 2u);
                indices[write++] = eng_topology_vertex(occurrence_to_unique, begin + q + 1u);
                indices[write++] = eng_topology_vertex(occurrence_to_unique, begin + q + 3u);
                indices[write++] = eng_topology_vertex(occurrence_to_unique, begin + q + 2u);
            }
        }
        break;
    case RSX_PRIMITIVE_QUADS:
        for (u32 q = 0; q < source_refs / 4u; q++) {
            const u32 base = q * 4u;
            indices[write++] = eng_topology_vertex(occurrence_to_unique, base);
            indices[write++] = eng_topology_vertex(occurrence_to_unique, base + 1u);
            indices[write++] = eng_topology_vertex(occurrence_to_unique, base + 2u);
            indices[write++] = eng_topology_vertex(occurrence_to_unique, base + 2u);
            indices[write++] = eng_topology_vertex(occurrence_to_unique, base + 3u);
            indices[write++] = eng_topology_vertex(occurrence_to_unique, base);
        }
        break;
    default:
        break;
    }
}

/* Does this primitive become an indexed triangle list, and is the index buffer
 * needed at all? rsx_vertex_topology_plan answers that for the reference
 * engine, whose own expansion stops at quads. Quad strips and polygons are
 * this engine's, so their two cases are decided here rather than in the
 * shared helper, which the vendored rsx_live_draw.c also calls. */
static int eng_topology_rebuild(u32 primitive, int refs_remapped, int* indexed)
{
    if (primitive == RSX_PRIMITIVE_QUAD_STRIP ||
        primitive == RSX_PRIMITIVE_POLYGON) {
        (void)refs_remapped;
        *indexed = 1;
        return 1;
    }
    return rsx_vertex_topology_plan(primitive, refs_remapped, indexed);
}

/* ---- surfaces ------------------------------------------------------------ */

static rsx_be_format eng_surface_format(u32 color_format)
{
    switch (color_format & 0x1Fu) {
    case RSX_SURFACE_FMT_F_W16Z16Y16X16: return RSX_BE_FMT_R16G16B16A16F;
    case 0x0C: return RSX_BE_FMT_R32G32B32A32F;
    case 0x0D: return RSX_BE_FMT_R32F;
    default:   return RSX_BE_FMT_R8G8B8A8;
    }
}

/* Decode the guest's own bytes behind a colour surface into host R,G,B,A rows
 * so a freshly created target starts with what the title CPU-initialised it
 * to. Returns the staging pointer, or NULL when the bytes are unreadable or
 * the format is not one the decoder handles. */
static const void* eng_surface_seed(u32 location, u32 offset, u32 w, u32 h,
                                    rsx_be_format fmt, u32* out_row_bytes)
{
    *out_row_bytes = 0;
    if (fmt != RSX_BE_FMT_R8G8B8A8) return NULL;
    /* Only a surface in IO-mapped MAIN memory is seeded. RSX local memory is
     * reserved and not backed by this tree's guest VM -- runtime/memory/vm.h
     * maps the whole space PROT_NONE and commits main memory and the stacks,
     * leaving a runner to commit what its own title needs -- so reading a VRAM
     * surface's backing would fault long before it could help. Both halves are
     * checked: the DMA context says which space the offset is in, and the IO
     * table says the page is really mapped. */
    if (location != RSX_LOCATION_MAIN ||
        (!s_guest_reader && !cellGcmResolveIO(offset))) return NULL;
    rsx_tex_layout tl;
    /* A8R8G8B8 with the LN bit: a surface is linear, never swizzled. */
    rsx_texture_layout(0x85u | 0x20u, w, h, &tl);
    if (!tl.face_bytes || !tl.dst_row_bytes) return NULL;
    const u8* src = eng_guest_linear(location, offset, tl.face_bytes);
    if (!src) return NULL;
    const u32 bytes = tl.dst_row_bytes * tl.rows;
    if (g.tex_staging_cap < bytes) {
        u8* n = (u8*)realloc(g.tex_staging, bytes);
        if (!n) return NULL;
        g.tex_staging = n;
        g.tex_staging_cap = bytes;
    }
    rsx_texture_decode(g.tex_staging, tl.dst_row_bytes, src, w, h, &tl,
                       rsx_texture_argb_is_rgba());
    *out_row_bytes = tl.dst_row_bytes;
    return g.tex_staging;
}

/* The surface and zeta tables keep every target a title has rendered to, and
 * nothing used to take an entry out. A title that runs through enough scenes
 * fills both 64-entry tables, and a target created after that got no slot: a
 * shadow map was rendered nowhere and read back as zeros from guest memory, so
 * every shadow it casts was lost. A full table now gives up the entry used
 * longest ago, if that was before the previous frame; anything this frame or
 * the last one used stays, and with nothing older the table is too small for
 * the frame and the caller gets no slot, as before. What an evicted target
 * held and guest memory never got is gone, as it is for any address the
 * engine never saw. Returns the slot, or ENG_INVALID. */
/* Table sizes in use. 2-10 Shen's escape filled the 64-entry surface table with
 * every entry in use (PS5 flight 117, log 126), the suspect for its broken main
 * view (washed out or black while an inset camera is up): 128 fixes it on the PC
 * (run/shen64 vs shen128, no overflow at 128). PS3RECOMP_RSX_SURFACES /
 * PS3RECOMP_RSX_ZETAS = 1..256 (read at init); 64 = the old size. */
static u32 s_surf_max = 128, s_zeta_max = 128;
#define ENG_EVICT_MIN_AGE 2u
static u32 eng_oldest_slot(const char* what, const u32* last_use, size_t stride, u32 n, u32 keep)
{
    u32 best = ENG_INVALID, best_use = 0;
    for (u32 i = 0; i < n; i++) {
        const u32 use = *(const u32*)((const u8*)last_use + i * stride);
        if (i == keep || g.frames - use < ENG_EVICT_MIN_AGE) continue;
        if (best == ENG_INVALID || use < best_use) { best = i; best_use = use; }
    }
    static u32 evict_logs = 0, full_logs = 0;
    /* every no-slot event, past the 8 logged lines: at 1, 2, 4, 8 ... */
    static u32 none_total = 0;
    if (best == ENG_INVALID && !(++none_total & (none_total - 1)))
        fprintf(stderr, "[rsx engine] %s table full with nothing to evict: %u times so far (table %u, frame %u)\n",
                what, none_total, n, g.frames);
    if (best != ENG_INVALID ? PS3_LOG_FIRST(evict_logs, 4) : PS3_LOG_FIRST(full_logs, 8))
        fprintf(stderr, "[rsx engine] %s table full: %s\n", what,
                best == ENG_INVALID ? "every entry was used this frame or the last, none evicted"
                                    : "evicting the least recently used");
    return best;
}

/* PS3RECOMP_RSX_TARGET_CHURN=1 (diagnostic, off by default; read at engine
 * init): count colour and depth target creations per guest address,
 * aggregated by transition (kind, location, offset, old format and size ->
 * new format and size; a first creation at an address shows "new"), and
 * print the busiest twelve with per-second rates every two seconds and once
 * more at shutdown. A title that re-creates the same target every frame
 * shows up here as a steady rate. Numbers only. */
#define ENG_CHURN_ROWS 256u
#define ENG_CHURN_NONE 0xFFFFFFFFu
typedef struct {
    u32 kind, location, offset, ofmt, ow, oh, nfmt, nw, nh;
    unsigned long long n;
} eng_churn_row;
static int s_churn_on;
static eng_churn_row s_churn[ENG_CHURN_ROWS];
static unsigned long long s_churn_creates, s_churn_releases, s_churn_flips, s_churn_t0;

static unsigned long long eng_churn_now_ns(void)
{
    struct timespec ts;
#if defined(_WIN32)
    timespec_get(&ts, TIME_UTC);
#else
    clock_gettime(CLOCK_MONOTONIC, &ts);
#endif
    return (unsigned long long)ts.tv_sec * 1000000000ull + (unsigned long long)ts.tv_nsec;
}

static void eng_churn_reset(unsigned long long now)
{
    memset(s_churn, 0, sizeof s_churn);
    s_churn_creates = s_churn_releases = s_churn_flips = 0;
    s_churn_t0 = now;
}

/* Prints and resets when two seconds have passed, or always when `final`. */
static void eng_churn_report(int final)
{
    if (!s_churn_on) return;
    const unsigned long long now = eng_churn_now_ns();
    if (!final && now - s_churn_t0 < 2000000000ull) return;
    if (final && !s_churn_creates && !s_churn_flips) return;
    double secs = (double)(now - s_churn_t0) / 1e9;
    if (secs < 1e-3) secs = 1e-3;
    fprintf(stderr, "[target churn] %.1f s: engine flips=%llu creates=%llu (%.1f/s) releases=%llu (%.1f/s)\n",
            secs, s_churn_flips, s_churn_creates, (double)s_churn_creates / secs,
            s_churn_releases, (double)s_churn_releases / secs);
    for (int k = 0; k < 12; k++) {
        int best = -1;
        for (u32 i = 0; i < ENG_CHURN_ROWS; i++)
            if (s_churn[i].n && (best < 0 || s_churn[i].n > s_churn[best].n)) best = (int)i;
        if (best < 0) break;
        const eng_churn_row* r = &s_churn[best];
        if (r->ofmt == ENG_CHURN_NONE)
            fprintf(stderr, "[target churn]   %s %u:0x%08X new -> fmt %u %ux%u: %llu (%.1f/s)\n",
                    r->kind ? "depth" : "color", r->location, r->offset,
                    r->nfmt, r->nw, r->nh, r->n, (double)r->n / secs);
        else
            fprintf(stderr, "[target churn]   %s %u:0x%08X fmt %u %ux%u -> fmt %u %ux%u: %llu (%.1f/s)\n",
                    r->kind ? "depth" : "color", r->location, r->offset,
                    r->ofmt, r->ow, r->oh, r->nfmt, r->nw, r->nh, r->n, (double)r->n / secs);
        s_churn[best].n = 0;
    }
    eng_churn_reset(now);
}

/* A target was created at (location, offset). `ofmt` is ENG_CHURN_NONE when
 * no target of this address was replaced; `released` when an old target
 * (of this or an evicted address) was released for it. */
static void eng_churn_note(u32 kind, u32 location, u32 offset, u32 ofmt, u32 ow, u32 oh,
                           u32 nfmt, u32 nw, u32 nh, int released)
{
    if (!s_churn_on) return;
    eng_churn_report(0);   /* on time, whether or not flips reach the engine */
    s_churn_creates++;
    if (released) s_churn_releases++;
    for (u32 i = 0; i < ENG_CHURN_ROWS; i++) {
        eng_churn_row* r = &s_churn[i];
        if (!r->n) {
            *r = (eng_churn_row){kind, location, offset, ofmt, ow, oh, nfmt, nw, nh, 1};
            return;
        }
        if (r->kind == kind && r->location == location && r->offset == offset &&
            r->ofmt == ofmt && r->ow == ow && r->oh == oh &&
            r->nfmt == nfmt && r->nw == nw && r->nh == nh) { r->n++; return; }
    }
    /* Table full: the totals above still count it. */
}

/* The colour target for this (location, offset), created or reallocated when
 * the size or format moved. Returns a slot index, or ENG_INVALID.
 * rsx_live_draw.c's surface_get (2605-2690).
 *
 * A smaller clip on the same rows is the same memory, not a new surface: with
 * the same format and pitch, RSX draws into the top-left of what is already
 * there. God of War: Ascension renders its scene into a 1280x720 target, then
 * runs a 640x360 pass at the same address and pitch and copies the full
 * 1280x720 out for its SPU anti-aliasing; recreating the target at 640x360
 * lost the scene and left that quarter of the frame black.
 *
 * Only on the same sample grid, though: an antialiased target is stored at
 * sample resolution, so the same memory declared without antialiasing is a
 * different layout, and drawing it into the larger target would squeeze the
 * frame into its left part. */
static int eng_twin_on(void)
{ static int v = -1; if (v < 0) { const char* e = getenv("PS3RECOMP_ENG_TARGET_TWIN"); v = !(e && *e == '0'); } return v; }
static u32 eng_surface_get(u32 location, u32 offset, u32 want_w, u32 want_h,
                          rsx_be_format want_fmt, u32 pitch, u32 aa_grid)
{
    if (!want_w) want_w = g.width;
    if (!want_h) want_h = g.height;

    u32 slot = s_surf_max;
    for (u32 i = 0; i < g.n_surfaces; i++)
        if (g.surfaces[i].location == location && g.surfaces[i].offset == offset) {
            const eng_surface* s = &g.surfaces[i];
            if (s->fmt == want_fmt &&
                ((s->w == want_w && s->h == want_h) ||
                 (pitch && s->pitch == pitch && s->aa_grid == aa_grid &&
                  s->w >= want_w && s->h >= want_h))) {
                g.surfaces[i].last_use = g.frames;
                return i;
            }
            slot = i;
            break;
        }

    /* Never destroy a usable render target because one malformed command
     * decoded a guest pointer as clip dimensions. */
    if (want_w > ENG_MAX_SURFACE_DIM || want_h > ENG_MAX_SURFACE_DIM) {
        static u32 logs = 0;
        if (PS3_LOG_FIRST(logs, 8))
            fprintf(stderr, "[rsx engine] rejected implausible surface 0x%X %ux%u;"
                            " keeping the %s target\n", offset, want_w, want_h,
                    slot < s_surf_max ? "existing" : "absent");
        return slot < s_surf_max ? slot : ENG_INVALID;
    }
    /* Heavenly Sword draws one 1280x720 address as two formats, switching
     * twice a frame (PS3RECOMP_RSX_TARGET_CHURN=1: ~100 creates and releases
     * a second). Each switch built a new image and destroyed the old one, and
     * a destroy waits for the GPU to go idle. The previous target is kept
     * instead, and a switch back to it clears it as a fresh one would be --
     * a surface no guest memory seeds starts transparent black -- in the
     * batch, with no wait. Seeded surfaces take the old path.
     * PS3RECOMP_ENG_TARGET_TWIN=0: create and release every time. */
    if (slot < s_surf_max && eng_twin_on() &&
        !(want_fmt == RSX_BE_FMT_R8G8B8A8 && location == RSX_LOCATION_MAIN)) {
        eng_surface* s = &g.surfaces[slot];
        if (s->alt_handle && s->alt_fmt == want_fmt && s->alt_w == want_w &&
            s->alt_h == want_h && s->alt_aa == aa_grid) {
            if (s_churn_on)
                eng_churn_note(0, location, offset, (u32)s->fmt, s->w, s->h,
                               (u32)want_fmt, want_w, want_h, 1);
            if (s->feedback) { g.be->texture_release(g.be->user, s->feedback); s->feedback = 0; }
            s->feedback_pass = 0;
            if (s->sub) { g.be->texture_release(g.be->user, s->sub); s->sub = 0; }
            s->sub_serial = 0;
            const u32 h0 = s->handle, w0 = s->w, hh0 = s->h, aa0 = s->aa_grid;
            const rsx_be_format f0 = s->fmt;
            s->handle = s->alt_handle; s->fmt = want_fmt; s->w = want_w; s->h = want_h;
            s_table_gen++;
            s->aa_grid = aa_grid;
            s->alt_handle = h0; s->alt_fmt = f0; s->alt_w = w0; s->alt_h = hh0; s->alt_aa = aa0;
            const float zero[4] = { 0.0f, 0.0f, 0.0f, 0.0f };
            g.be->clear_color(g.be->user, s->handle, zero);
            s->color_serial = 0;
            s->guest_dirty = 0;
            s->last_use = g.frames;
            return slot;
        }
    }
    int evicted = 0;
    if (slot == s_surf_max) {
        if (g.n_surfaces < s_surf_max) {
            slot = g.n_surfaces;
        } else {
            slot = eng_oldest_slot("surface", &g.surfaces[0].last_use, sizeof(eng_surface),
                                   g.n_surfaces, g.last_present_surface);
            if (slot == ENG_INVALID) return ENG_INVALID;
            evicted = 1;
        }
    }

    u32 seed_row = 0;
    const void* seed = eng_surface_seed(location, offset, want_w, want_h,
                                        want_fmt, &seed_row);
    const u32 handle = g.be->color_target_create(g.be->user, want_fmt,
                                                 want_w, want_h, seed, seed_row);
    if (!handle)
        return (!evicted && slot < g.n_surfaces && g.surfaces[slot].handle) ? slot : ENG_INVALID;

    eng_surface* s = &g.surfaces[slot];
    if (s_churn_on) {
        const int same = slot < g.n_surfaces && s->handle &&
                         s->location == location && s->offset == offset;
        eng_churn_note(0, location, offset, same ? (u32)s->fmt : ENG_CHURN_NONE,
                       same ? s->w : 0, same ? s->h : 0, (u32)want_fmt, want_w, want_h,
                       slot < g.n_surfaces && s->handle != 0);
    }
    if (s->feedback) { g.be->texture_release(g.be->user, s->feedback); s->feedback = 0; }
    s->feedback_pass = 0;
    if (s->sub) { g.be->texture_release(g.be->user, s->sub); s->sub = 0; }
    s->sub_serial = 0;
    {
        const int same_addr = slot < g.n_surfaces && s->handle &&
                              s->location == location && s->offset == offset;
        if (s->alt_handle && (!same_addr || eng_twin_on())) {
            /* replaced below by the outgoing target, or the address changed */
            g.be->color_target_release(g.be->user, s->alt_handle);
            s->alt_handle = 0;
        }
        if (s->handle && same_addr && eng_twin_on()) {
            s->alt_handle = s->handle; s->alt_fmt = s->fmt;
            s->alt_w = s->w; s->alt_h = s->h; s->alt_aa = s->aa_grid;
        } else if (s->handle) {
            g.be->color_target_release(g.be->user, s->handle);
        }
    }
    s->location = location; s->offset = offset;
    s->w = want_w; s->h = want_h; s->fmt = want_fmt; s->aa_grid = aa_grid;
    s->handle = handle;
    s_table_gen++;
    s->color_serial = 0;
    s->guest_dirty = 0;
    s->last_use = g.frames;
    if (slot == g.n_surfaces) g.n_surfaces++;
    { static u32 logs = 0; if (PS3_LOG_FIRST(logs, 16))
        fprintf(stderr, "[rsx engine] surface %u:0x%08X %ux%u fmt %d%s\n",
                location, offset, want_w, want_h, (int)want_fmt,
                seed ? " (seeded from guest memory)" : ""); }
    return slot;
}

/* The colour targets SET_SURFACE_COLOR_TARGET names, as slots into
 * g.surfaces, with A first. One for an ordinary draw; an MRT set adds B, C
 * and D, each created at target A's size and format, which is the rule the
 * vtable path's target_for binds by. Resolution stops at the first member
 * that cannot be created, as that path stops at the first gap. Returns how
 * many were resolved, or 0. */
static u32 eng_current_target_set(u32 slots[RSX_BE_MAX_COLOR_TARGETS])
{
    rsx_dsp_surface sf;
    rsx_dsp_get_surface(&g.rsx, &sf);
    /* SET_SURFACE_COLOR_TARGET 2 selects B alone; every other value starts at
     * A, and the MRT selectors add B, C and D on top of it. */
    const u32 sel = (sf.color_target == CELL_GCM_SURFACE_TARGET_1) ? 1u : 0u;
    const rsx_be_format fmt = eng_surface_format(sf.color_format);
    const u32 aa_grid = sf.aa_sx | (sf.aa_sy << 8);
    const u32 first = eng_surface_get(sf.color_location[sel], sf.color_offset[sel],
                                      sf.clip_w, sf.clip_h, fmt, sf.color_pitch[sel], aa_grid);
    if (first == ENG_INVALID) return 0;
    g.surfaces[first].pitch = sf.color_pitch[sel];
    slots[0] = first;
    u32 n = 1;

    static const u32 mrt_from[3] = {
        CELL_GCM_SURFACE_TARGET_MRT1, CELL_GCM_SURFACE_TARGET_MRT2,
        CELL_GCM_SURFACE_TARGET_MRT3
    };
    for (u32 i = 0; i < 3; i++) {
        if (sf.color_target < mrt_from[i]) break;
        /* At A's size, which may be larger than the clip (see above): the
         * framebuffer takes A's extent, and every attachment must cover it. */
        const u32 slot = eng_surface_get(sf.color_location[i + 1],
                                         sf.color_offset[i + 1],
                                         g.surfaces[first].w, g.surfaces[first].h, fmt,
                                         sf.color_pitch[i + 1], aa_grid);
        if (slot == ENG_INVALID) break;
        g.surfaces[slot].pitch = sf.color_pitch[i + 1];
        /* A set naming one buffer twice would attach the same target twice,
         * which no host API allows. */
        int seen = 0;
        for (u32 k = 0; k < n; k++) if (slots[k] == slot) seen = 1;
        if (seen) break;
        slots[n++] = slot;
    }
    return n;
}

/* ---- coherence with guest memory around 2D transfers ------------------- */

/* Bytes per pixel of a surface a 2D transfer can touch: A8R8G8B8, and the
 * FP16 RGBA target an HDR pass renders into (Twisted Metal copies its bloom
 * out of one for the SPU post-FX). 0 for any other format. */
static u32 eng_transfer_bpp(rsx_be_format fmt)
{
    switch (fmt) {
    case RSX_BE_FMT_R8G8B8A8:      return 4u;
    case RSX_BE_FMT_R16G16B16A16F: return 8u;
    default:                       return 0u;
    }
}

/* The surface holding guest bytes [offset, offset + pitch * h), with the byte
 * position of `offset` inside its row (*xb) and its row (*y). Only a surface
 * laid out with the transfer's own pitch qualifies: another pitch puts the
 * rows elsewhere. The CLOSEST base at or below the address wins: surfaces'
 * guest ranges overlap, and an FP16 target right after an RGBA8 one must not
 * resolve into the RGBA8 one's rows (rsx_live_draw.c's resolve takes the same
 * rule, and its comment records copying out of a stale surface at 0x0 before
 * it did). */
static u32 eng_surface_at(u32 location, u32 offset, u32 pitch, u32* xb, u32* y)
{
    u32 best = ENG_INVALID;
    for (u32 i = 0; i < g.n_surfaces; i++) {
        const eng_surface* s = &g.surfaces[i];
        if (!s->handle || s->location != location || offset < s->offset) continue;
        const u32 bpp = eng_transfer_bpp(s->fmt);
        if (!bpp || s->pitch != pitch) continue;
        const u32 d = offset - s->offset;
        if (d / pitch >= s->h || d % pitch >= s->w * bpp) continue;
        if (best != ENG_INVALID && g.surfaces[best].offset > s->offset) continue;
        best = i;
        *xb = d % pitch;
        *y = d / pitch;
    }
    return best;
}

static u8* s_coherence_rows;
static u32 s_coherence_cap;

/* RSX_ENGINE_COHERENCE_LOG=<n>: log the first n transfers the engine syncs,
 * with how many non-zero pixels moved -- the question when a composite comes
 * out black is whether the GPU surface had anything in it. */
static int eng_coherence_log(void)
{
    static int left = -1;
    if (left < 0) { const char* e = getenv("RSX_ENGINE_COHERENCE_LOG"); left = e ? atoi(e) : 0; }
    return left > 0 ? left-- : 0;
}

/* Pixels of `bpp` bytes whose colour (the first three quarters: R,G,B) is
 * not all zero. */
static u32 eng_nonzero_pixels(const u8* rows, u32 n, u32 bpp)
{
    u32 k = 0;
    for (u32 i = 0; i < n; i++, rows += bpp) {
        u8 any = 0;
        for (u32 b = 0; b < bpp * 3u / 4u; b++) any |= rows[b];
        k += any != 0;
    }
    return k;
}

static u8* eng_coherence_buffer(u32 bytes)
{
    if (s_coherence_cap < bytes) {
        u8* n = (u8*)realloc(s_coherence_rows, bytes);
        if (!n) return NULL;
        s_coherence_rows = n;
        s_coherence_cap = bytes;
    }
    return s_coherence_rows;
}

/* One row of 32-bit pixels between the backend's R,G,B,A and the guest's
 * A8R8G8B8 bytes (or straight through with TEX_RGBA). Copied a byte at a
 * time, with the TEX_RGBA test inside the loop, these two conversions were
 * about a quarter of the FIFO thread's time while Twisted Metal booted; at
 * the -O2 the runtime builds with, GCC vectorises neither form. Each pixel is
 * one 32-bit rotate instead: bytes s0..s3 load as s0 | s1<<8 | s2<<16 | s3<<24
 * on a little-endian host (ps3emu/endian.h), so rotating left by 8 gives
 * s3,s0,s1,s2 (to the guest) and right by 8 gives s1,s2,s3,s0 (from it). */
static void eng_row_convert(u8* dst, const u8* src, u32 w, int rgba, int to_guest)
{
    if (rgba) { memcpy(dst, src, (size_t)w * 4u); return; }
    for (u32 c = 0; c < w; c++) {
        u32 v;
        memcpy(&v, src + (size_t)c * 4u, 4);
        v = to_guest ? (v << 8) | (v >> 24) : (v >> 8) | (v << 24);
        memcpy(dst + (size_t)c * 4u, &v, 4);
    }
}

void rsx_draw_engine_guest_read(u32 location, u32 offset, u32 pitch, u32 w, u32 h)
{
    g_rsx_sync_epoch++;          /* it writes guest memory */
    if (!g.ready || !g.be->readback || !pitch || !w || !h) return;
    u32 xb = 0, y = 0;
    const u32 slot = eng_surface_at(location, offset, pitch, &xb, &y);
    if (slot == ENG_INVALID) {
        if (eng_coherence_log())
            fprintf(stderr, "[rsx engine] guest_read %u:0x%08X %ux%u: no surface\n",
                    location, offset, w, h);
        return;
    }
    const eng_surface* s = &g.surfaces[slot];
    const u32 bpp = eng_transfer_bpp(s->fmt);
    /* The transfer counts 32-bit pixels, so w * 4 bytes per row; an FP16
     * surface pixel is two of them. Read back every surface pixel those bytes
     * touch, then store exactly the bytes. */
    u32 bytes = w * 4u;
    if (xb + bytes > s->w * bpp) bytes = s->w * bpp - xb;
    if (y + h > s->h) h = s->h - y;
    const u32 x = xb / bpp, skip = xb % bpp;
    const u32 n = (skip + bytes + bpp - 1u) / bpp;
    u8* rows = eng_coherence_buffer(n * bpp * h);
    if (!rows) return;
    g.be->submit_and_wait(g.be->user, RSX_BE_FLUSH_GUEST_REFERENCE);
    g.be->readback(g.be->user, s->handle, x, y, n, h, rows, n * bpp);
    if (eng_coherence_log())
        fprintf(stderr, "[rsx engine] guest_read %u:0x%08X %ux%u <- surface 0x%08X (%u bpp) at %u,%u:"
                        " %u non-zero pixels\n", location, offset, w, h, s->offset, bpp, x, y,
                eng_nonzero_pixels(rows, n * h, bpp));
    const int rgba = rsx_texture_argb_is_rgba();
    for (u32 r = 0; r < h; r++) {
        u8* dst = (u8*)eng_guest_ptr(NULL, location, offset + r * pitch, bytes);
        if (!dst) return;
        u8* src = rows + (size_t)r * n * bpp;
        if (bpp == 8u) {
            /* R,G,B,A halves, each stored big-endian: the layout
             * rsx_texture_decode reads W16_Z16_Y16_X16_FLOAT from. */
            for (u32 c = 0; c < n * 4u; c++) {
                const u8 t = src[2 * c]; src[2 * c] = src[2 * c + 1]; src[2 * c + 1] = t;
            }
        } else if (!rgba) {
            eng_row_convert(src, src, n, 0, 1);   /* in place: one pixel per load/store */
        }
        if (rsx_tiling_active()) rsx_tiled_write(&s_eng_mem, location, offset + r * pitch, src + skip, bytes);
        else                   { memcpy(dst, src + skip, bytes);
                                   vm_note_host_write(dst, bytes); }   /* a write no store table sees (vm_swatch.h) */
    }
}

void rsx_draw_engine_guest_wrote(u32 location, u32 offset, u32 pitch, u32 w, u32 h)
{
    if (!g.ready || !g.be->color_target_write || !pitch || !w || !h) return;
    u32 x = 0, y = 0;
    const u32 slot = eng_surface_at(location, offset, pitch, &x, &y);
    /* color_target_write takes R,G,B,A bytes: an A8R8G8B8 surface only. */
    if (slot == ENG_INVALID || g.surfaces[slot].fmt != RSX_BE_FMT_R8G8B8A8) {
        if (eng_coherence_log())
            fprintf(stderr, "[rsx engine] guest_wrote %u:0x%08X %ux%u: no A8R8G8B8 surface\n",
                    location, offset, w, h);
        return;
    }
    x /= 4u;
    const eng_surface* s = &g.surfaces[slot];
    if (x + w > s->w) w = s->w - x;
    if (y + h > s->h) h = s->h - y;
    u8* rows = eng_coherence_buffer(w * 4u * h);
    if (!rows) return;
    const int rgba = rsx_texture_argb_is_rgba();
    for (u32 r = 0; r < h; r++) {
        const u8* src = eng_guest_linear(location, offset + r * pitch, w * 4u);
        if (!src) return;
        eng_row_convert(rows + (size_t)r * w * 4u, src, w, rgba, 0);
    }
    if (eng_coherence_log())
        fprintf(stderr, "[rsx engine] guest_wrote %u:0x%08X %ux%u -> surface 0x%08X at %u,%u:"
                        " %u non-zero pixels\n", location, offset, w, h, s->offset, x, y,
                eng_nonzero_pixels(rows, w * h, 4u));
    g.be->color_target_write(g.be->user, s->handle, x, y, w, h, rows, w * 4u);
    g.surfaces[slot].feedback_pass = 0;   /* a shared own-target copy no longer shows the target */
}

static u32 eng_current_surface(void)
{
    u32 slots[RSX_BE_MAX_COLOR_TARGETS];
    return eng_current_target_set(slots) ? slots[0] : ENG_INVALID;
}

/* ---- per-zeta depth ------------------------------------------------------ */

/* One depth target per guest zeta address. Sharing a single resource across a
 * title's shadow, scene and post passes cross-contaminates later depth tests;
 * upstream's ef3271b records that as "the black player-character mass". */
static void eng_zdepth_extend(eng_zdepth* z, u32 rt_w, u32 rt_h)
{
    if (!rt_w) rt_w = g.width;
    if (!rt_h) rt_h = g.height;
    if (rt_w > z->ext_w) z->ext_w = rt_w < z->w ? rt_w : z->w;
    if (rt_h > z->ext_h) z->ext_h = rt_h < z->h ? rt_h : z->h;
}

static u32 eng_zdepth_get(u32 location, u32 offset, u32 rt_w, u32 rt_h)
{
    /* The attachment must cover the whole canvas: an early pass declaring a
     * smaller clip than the live viewport otherwise gets a target the host
     * API rejects when a later, larger pass binds it. */
    u32 want_w = rt_w > g.width ? rt_w : g.width;
    u32 want_h = rt_h > g.height ? rt_h : g.height;
    if (want_w > ENG_MAX_SURFACE_DIM || want_h > ENG_MAX_SURFACE_DIM)
        return ENG_INVALID;

    u32 slot = s_zeta_max;
    for (u32 i = 0; i < g.n_zdepths; i++) {
        eng_zdepth* z = &g.zdepths[i];
        if (z->location == location && z->offset == offset) {
            if (z->w >= want_w && z->h >= want_h) {
                z->last_use = g.frames;
                eng_zdepth_extend(z, rt_w, rt_h);
                return i;
            }
            slot = i;
            if (want_w < z->w) want_w = z->w;
            if (want_h < z->h) want_h = z->h;
            break;
        }
    }
    int evicted = 0;
    if (slot == s_zeta_max) {
        if (g.n_zdepths < s_zeta_max) {
            slot = g.n_zdepths;
        } else {
            slot = eng_oldest_slot("zeta", &g.zdepths[0].last_use, sizeof(eng_zdepth),
                                   g.n_zdepths, ENG_INVALID);
            if (slot == ENG_INVALID) return ENG_INVALID;
            evicted = 1;
        }
    }

    const u32 handle = g.be->depth_target_create(g.be->user, want_w, want_h);
    if (!handle)
        return (!evicted && slot < g.n_zdepths && g.zdepths[slot].handle) ? slot : ENG_INVALID;

    eng_zdepth* z = &g.zdepths[slot];
    if (s_churn_on) {
        const int same = slot < g.n_zdepths && z->handle &&
                         z->location == location && z->offset == offset;
        eng_churn_note(1, location, offset, same ? 0u : ENG_CHURN_NONE,
                       same ? z->w : 0, same ? z->h : 0, 0u, want_w, want_h,
                       slot < g.n_zdepths && z->handle != 0);
    }
    /* The old size's snapshot goes with it: it can never be valid again. */
    if (z->handle) g.be->depth_target_release(g.be->user, z->handle);
    if (z->conv) g.be->texture_release(g.be->user, z->conv);
    if (z->snapshot) g.be->texture_release(g.be->user, z->snapshot);
    if (z->dbz_copy && g.be->texture_release) g.be->texture_release(g.be->user, z->dbz_copy);
    z->dbz_copy = 0; z->dbz_w = z->dbz_h = 0; z->dbz_serial = 0;
    z->conv = 0;
    z->location = location; z->offset = offset;
    z->w = want_w; z->h = want_h;
    z->handle = handle;
    s_table_gen++;
    z->snapshot = 0;
    z->cleared = 0;
    z->had_write = 0;
    z->snapshot_valid = 0;
    z->depth_serial = 0;
    z->guest_dirty = 0;
    z->last_use = g.frames;
    z->ext_w = z->ext_h = 0;
    eng_zdepth_extend(z, rt_w, rt_h);

    if (slot == g.n_zdepths) g.n_zdepths++;
    return slot;
}

/* A depth target read back as a texture, but only once the pass has executed
 * a depth-WRITING draw: a write-enable bit alone does not prove the pass
 * produced a usable depth map, and a clear-only zeta falls through to guest
 * memory instead (rsx_live_draw.c:6016-6018, 6265-6269). */
static u32 eng_zdepth_snapshot(u32 slot, u32 tex_w, u32 tex_h)
{
    eng_zdepth* z = &g.zdepths[slot];
    if (!z->handle || !z->had_write) return 0;
    /* The texture covers the top-left tex_w x tex_h of the zeta. The host
     * depth target is at least canvas-sized (eng_zdepth_get), so a 128x160
     * shadow map lives in the corner of a 1280x720 image; resolving all of it
     * stretched the texture's normalized coordinates over the whole canvas
     * and the lookups landed outside the map. The snapshot is the region the
     * texture names, copied 1:1 from the top-left (as the Vulkan backend's
     * copy already does). */
    const u32 w = (tex_w && tex_w < z->w) ? tex_w : z->w;
    const u32 h = (tex_h && tex_h < z->h) ? tex_h : z->h;
    if (z->snapshot_valid && z->snapshot && z->snap_w == w && z->snap_h == h)
        return z->snapshot;
    if (!g.be->depth_snapshot) return 0;
    const u32 tex = g.be->depth_snapshot(g.be->user, z->handle, w, h);
    if (!tex) return 0;
    /* The stale copy goes. A depth clear invalidates the snapshot and the
     * next read takes a new one, so a shadow map cleared and read every frame
     * used to leak one backend texture a frame per depth target, until the
     * backend's object table filled and new textures came back as 0. The
     * Metal backend keeps a released object until no recorded draw can still
     * name it; the Vulkan one hands back the same handle, refilled. */
    if (z->snapshot && z->snapshot != tex && g.be->texture_release)
        g.be->texture_release(g.be->user, z->snapshot);
    z->snapshot = tex;
    z->snap_w = w;
    z->snap_h = h;
    z->snapshot_valid = 1;
    return tex;
}

/* PS3RECOMP_ENG_DEPTH_VIA_GUEST=1 (read at engine init): a depth target read
 * as A8R8G8B8 or DEPTH16 goes through guest memory even when the backend can
 * convert it itself (eng_zdepth_as_color). */
static int s_depth_via_guest;

/* A Z24S8 depth target read as a linear A8R8G8B8 texture of its own pitch:
 * a deferred renderer rebuilding depth from the bytes. Storing it into guest
 * memory for that (eng_zdepth_to_guest) waits for the GPU, converts on the CPU
 * and decodes and uploads the texture again, every time the depth changed:
 * at several reads a frame that is most of the FIFO thread. The backend
 * converts it on the GPU instead, in command order, into the texels the
 * decode would give, and the unit samples a view of that with its own
 * crossbar. Guest memory is left as it was (guest_dirty stays set for any
 * other reader). That holds for the zeta still bound too: a title may read
 * its depth with depth writes off and the zeta left in place, and the
 * conversion, in command order, takes the depth as the draws so far left it,
 * which is what the store reads back.
 * A Z16 depth target read as a linear DEPTH16 texture of its own pitch, a
 * shadow map, takes the same way: without it every read of a freshly
 * rendered shadow map is a wait for the GPU plus a decode and an upload of
 * up to 2 MB. Returns the view, or 0 for the store through guest memory. */
static u32 eng_zdepth_as_color(u32 slot, const rsx_dsp_texture* t)
{
    eng_zdepth* z = &g.zdepths[slot];
    const u32 base_fmt = t->format & RSX_TEX_FMT_BASE_MASK & ~(u32)RSX_TEX_FMT_UNNORM;
    const int z16 = z->zfmt == 1u;      /* SURFACE_FORMAT Z16 */
    const int bytes = base_fmt == RSX_TEX_FMT_A8R8G8B8 && !z16 && !rsx_texture_argb_is_rgba();
    const int d16 = base_fmt == RSX_TEX_FMT_DEPTH16 && z16;
    if (s_depth_via_guest || !g.be->depth_as_color || !g.be->surface_view ||
        !z->handle || !(bytes || d16) || !(t->format & RSX_TEX_FMT_LINEAR) ||
        t->cubemap || t->dimension == 3 || t->mipmaps > 1)
        return 0;
    const u32 used_w = z->used_w < z->w ? z->used_w : z->w;
    const u32 used_h = z->used_h < z->h ? z->used_h : z->h;
    if (!t->width || !t->height || t->width > used_w || t->height > used_h ||
        t->pitch != z->pitch)
        return 0;
    if (!z->conv || z->conv_serial != z->depth_serial || z->conv_fmt != base_fmt ||
        z->conv_w != t->width || z->conv_h != t->height) {
        const u32 tex = g.be->depth_as_color(g.be->user, z->handle, t->width, t->height,
                                             base_fmt);
        if (!tex) return 0;
        if (z->conv) g.be->texture_release(g.be->user, z->conv);
        z->conv = tex;
        z->conv_w = t->width; z->conv_h = t->height; z->conv_fmt = base_fmt;
        z->conv_serial = z->depth_serial;
    }
    return g.be->surface_view(g.be->user, z->conv, t->remap & 0xFFFFu, t->format);
}

/* ---- textures ------------------------------------------------------------ */

static rsx_be_format eng_texfmt(rsx_texfmt f)
{
    switch (f) {
    case RSX_TEXFMT_R8:              return RSX_BE_FMT_R8;
    case RSX_TEXFMT_R8G8:            return RSX_BE_FMT_R8G8;
    case RSX_TEXFMT_R8G8B8A8:        return RSX_BE_FMT_R8G8B8A8;
    case RSX_TEXFMT_BC1:             return RSX_BE_FMT_BC1;
    case RSX_TEXFMT_BC2:             return RSX_BE_FMT_BC2;
    case RSX_TEXFMT_BC3:             return RSX_BE_FMT_BC3;
    case RSX_TEXFMT_R16:             return RSX_BE_FMT_R16;
    case RSX_TEXFMT_R16G16:          return RSX_BE_FMT_R16G16;
    case RSX_TEXFMT_R16G16F:         return RSX_BE_FMT_R16G16F;
    case RSX_TEXFMT_R16G16B16A16F:   return RSX_BE_FMT_R16G16B16A16F;
    case RSX_TEXFMT_R32F:            return RSX_BE_FMT_R32F;
    case RSX_TEXFMT_R32G32B32A32F:   return RSX_BE_FMT_R32G32B32A32F;
    default:                         return RSX_BE_FMT_R8;
    }
}

/* How many guest bytes a texture occupies: the whole mip chain, times six for
 * a cube map. That is what the content hash has to cover, or a title
 * animating one face or one lower level keeps its stale upload. */
static u32 eng_texture_span(u32 fmt, u32 w, u32 h, u32 levels, u32 pitch, int cube)
{
    if (cube) return rsx_texture_cube_face_stride(fmt, w, h, levels, pitch) * 6u;
    rsx_tex_level lv[RSX_MAX_TEXTURE_LEVELS];
    const u32 n = rsx_texture_mip_chain(fmt, w, h, levels, pitch, lv);
    if (!n) return 0;
    return lv[n - 1].offset + lv[n - 1].tl.face_bytes;
}

/* A 3D texture: each level is `depth` slices (halving with the level), one
 * face_bytes each -- consecutive for a linear image, one Morton block for a
 * swizzled one. */
static u32 eng_texture_span_3d(u32 fmt, u32 w, u32 h, u32 depth, u32 levels, u32 pitch)
{
    rsx_tex_level lv[RSX_MAX_TEXTURE_LEVELS];
    const u32 n = rsx_texture_mip_chain(fmt, w, h, levels, pitch, lv);
    if (!n) return 0;
    u32 total = 0, d = depth ? depth : 1u;
    for (u32 m = 0; m < n; m++) { total += lv[m].tl.face_bytes * d; if (d > 1) d >>= 1; }
    return total;
}

/* Slice z of a swizzled 3D level, de-interleaved into row-major rows of
 * w * bpp bytes, so the 2D decode can convert it as a linear image. */
static void eng_deswizzle_3d_slice(u8* dst, const u8* src, u32 w, u32 h, u32 d, u32 z, u32 bpp)
{
    u32 lw = 0, lh = 0, ld = 0;
    while ((1u << lw) < w) lw++;
    while ((1u << lh) < h) lh++;
    while ((1u << ld) < d) ld++;
    for (u32 y = 0; y < h; y++)
        for (u32 x = 0; x < w; x++)
            memcpy(dst + ((size_t)y * w + x) * bpp,
                   src + (size_t)rsx_swizzle_offset_3d(x, y, z, lw, lh, ld) * bpp, bpp);
}

/* Slice z of a block-compressed 3D level in NVIDIA's VTC layout
 * (https://registry.khronos.org/OpenGL/extensions/NV/NV_texture_compression_vtc.txt),
 * into dst in plain S3TC order. Slices go in groups of four, and each 4x4x4
 * block is four consecutive 4x4 blocks, one per layer; the d % 4 slices left
 * over form a last group of 4x4x1, 4x4x2 or 4x4x3 blocks. So block i of slice
 * z is at (4 * floor(z / 4) * blocks + i * n + z % 4) * block_bytes, n the
 * layer count of z's group. For full groups that is the spec's blockIndex; for
 * the last group the spec's formula stores the slices one after another, which
 * contradicts its prose for d % 4 >= 2, and the prose is followed. `blocks` is
 * the blocks in one slice. Only a volume whose width and height are powers of
 * two is stored this way; any other is slice after slice. */
static void eng_unvtc_3d_slice(u8* dst, const u8* src, u32 blocks, u32 d, u32 z, u32 block_bytes)
{
    const u32 group = z & ~3u;
    const u32 n = group + 4 <= d ? 4 : d - group;
    const u8* base = src + (size_t)group * blocks * block_bytes;
    for (u32 i = 0; i < blocks; i++)
        memcpy(dst + (size_t)i * block_bytes,
               base + ((size_t)i * n + (z & 3)) * block_bytes, block_bytes);
}

/* One hash per cached texture per presented frame. Word-at-a-time FNV over
 * the whole span is deliberately cheap: this is a mutation detector, not a
 * content id (rsx_live_draw.c:2002-2026). */
static u64 eng_texture_content_hash(u32 location, u32 offset, u32 span,
                                    int* readable)
{
    /* in tiled main memory, every byte the texture's texels are stored in */
    if (rsx_tiling_active()) rsx_tiling_footprint(location, offset, span, &offset, &span);
    const u8* src = span ? eng_guest_ptr(NULL, location, offset, span) : NULL;
    if (!src) { *readable = 0; return 0; }
    /* the vertex cache's four-lane hash: ~4x the bytes per cycle of the
     * single FNV chain this was, the same 64-bit strength */
    *readable = 1;
    return eng_vc_hash(1469598103934665603ull, src, span);
}

/* The cheap per-frame change check: 64 bytes out of every 2 KB, plus the
 * last 64. A rewrite of the whole texture (a video frame, a UI redraw, a
 * streamed replacement) changes it at once; a small write between the
 * sampled blocks is left to the full hash, which every texture still gets
 * every ENG_TEXHASH_FULL_EVERY frames. */
static u32 s_check_mask = 15u;          /* mode 3 of both watches checks one skipped hash in this many + 1 (PS3RECOMP_ENG_CHECK_EVERY) */
/* PS3RECOMP_ENG_TEX_WATCH=1|2|3 (needs PS3RECOMP_ENG_RANGE_WATCH_SOFT): a cached texture whose bytes
 * the per-frame check found unchanged ENG_TEXW_STABLE frames in a row is put under the software write
 * watch (runtime/memory/vm_swatch.h). Two or more frames later, with the watch unbroken, one full hash
 * taken under it must equal the stored one; from then on, while no write to those bytes is noted, the
 * per-frame sparse check and the periodic full hash are skipped. =2: every skipped check takes the full
 * hash anyway and compares; =3: every 16th. RSX_TEXW_AB=<s>: on/off turns ("[texw-ab]"); an off turn
 * hashes as before and keeps the watches. Writers the stores' table does not see must call
 * vm_swatch_note: the engine's own stores of render targets into guest memory and the 2D transfers do. */
#define ENG_TEXW_STABLE         16u
static int s_texw_mode = -1, s_texw_off;
static struct { u64 skipped, skipped_bytes, armed, broken, unseen, checked, mism, sample; } s_texw;
static int eng_texw(void);
static void eng_texw_frame(void);

#define ENG_TEXHASH_STRIDE      2048u
#define ENG_TEXHASH_FULL_EVERY  8u          /* a power of two */
#define ENG_TEXHASH_SMALL       16384u      /* at or below: full every frame */
static u64 eng_texture_sparse_hash(u32 location, u32 offset, u32 span,
                                   int* readable)
{
    if (rsx_tiling_active()) rsx_tiling_footprint(location, offset, span, &offset, &span);
    const u8* src = span ? eng_guest_ptr(NULL, location, offset, span) : NULL;
    if (!src) { *readable = 0; return 0; }
    u64 hash = 1469598103934665603ull;
    for (u32 i = 0; i + 64 <= span; i += ENG_TEXHASH_STRIDE)
        for (u32 k = 0; k < 64; k += 8) {
            u64 word;
            memcpy(&word, src + i + k, sizeof(word));
            hash = (hash ^ word) * 1099511628211ull;
        }
    for (u32 i = span > 64 ? span - 64 : 0; i < span; i++)
        hash = (hash ^ src[i]) * 1099511628211ull;
    *readable = 1;
    return hash;
}

/* Whether a cached texture gets the full hash at this use: always when it
 * is small or under PS3RECOMP_ENG_TEXHASH_FULL=1 (the old behaviour, read
 * at engine init), otherwise once ENG_TEXHASH_FULL_EVERY frames have passed
 * since its last one. New entries start staggered by slot, so the full
 * hashes of a scene's textures spread over the frames instead of landing on
 * the same one. */
static int s_texhash_full_always;
static int eng_texture_full_rehash(u32 span, u32 last_full_frame)
{
    return s_texhash_full_always || span <= ENG_TEXHASH_SMALL ||
           (u32)(g.frames - last_full_frame) >= ENG_TEXHASH_FULL_EVERY;
}

static int eng_staging_reserve(u32 bytes)
{
    if (g.tex_staging_cap >= bytes) return 1;
    u8* n = (u8*)realloc(g.tex_staging, bytes);
    if (!n) return 0;
    g.tex_staging = n;
    g.tex_staging_cap = bytes;
    return 1;
}

/* Decode a guest texture out of guest memory and hand every face and level to
 * the backend. Returns the backend handle, or 0. `into`, when nonzero, is an
 * existing 2D texture of exactly this key to rewrite instead of creating one
 * (rsx_draw_backend.texture_upload_ordered). */
static u32 eng_texture_upload(u32 location, u32 offset, u32 fmt, u32 w, u32 h,
                              u32 levels, u32 pitch, int cube, u32 remap, u32 depth,
                              u32 into)
{
    rsx_tex_level lv[RSX_MAX_TEXTURE_LEVELS];
    const u32 nlv = rsx_texture_mip_chain(fmt, w, h, levels, pitch, lv);
    if (!nlv || !lv[0].tl.face_bytes) return 0;
    /* A volume: every slice of every level decoded and uploaded on its own.
     * inFAMOUS 2's occlusion volumes read an 8x8x8 cone LUT; uploaded as its
     * first slice and sampled in 2D it darkened whole boxes round every prop.
     * A DXT volume too: a retail title's explosion smoke is a 256x256x16 DXT5
     * animation, and its first 64 KB read as one 2D image (four slices'
     * blocks interleaved) drew dark squares where the smoke was. */
    if (!into && depth > 1 && !cube && g.be->texture_create_3d && g.be->texture_upload_3d &&
        (lv[0].tl.compressed || lv[0].tl.bytes_per_texel)) {
        const u32 span = eng_texture_span_3d(fmt, w, h, depth, levels, pitch);
        const u8* src = eng_guest_linear(location, offset, span);
        if (!src) return 0;
        const u32 handle = g.be->texture_create_3d(g.be->user, eng_texfmt(lv[0].tl.fmt),
                                                   w, h, depth, nlv, remap, fmt);
        if (!handle) return 0;
        const u8* level_src = src;
        u32 d = depth;
        for (u32 m = 0; m < nlv; m++) {
            const rsx_tex_layout* tl = &lv[m].tl;
            const int vtc = tl->compressed && !(lv[m].w & (lv[m].w - 1u)) &&
                            !(lv[m].h & (lv[m].h - 1u));
            const u32 lin_bytes = tl->swizzled ? tl->row_bytes * tl->rows : 0u;
            if (!eng_staging_reserve(tl->dst_row_bytes * tl->rows + lin_bytes)) {
                g.be->texture_release(g.be->user, handle);
                return 0;
            }
            for (u32 z = 0; z < d; z++) {
                if (vtc) {
                    /* Block rows go up as they are (rsx_texture_decode only copies them). */
                    eng_unvtc_3d_slice(g.tex_staging, level_src, tl->face_bytes / tl->block_bytes, d, z,
                                       tl->block_bytes);
                } else if (tl->swizzled) {
                    u8* lin = g.tex_staging + tl->dst_row_bytes * tl->rows;
                    eng_deswizzle_3d_slice(lin, level_src, lv[m].w, lv[m].h, d, z, tl->bytes_per_texel);
                    rsx_tex_layout ltl = *tl; ltl.swizzled = 0;
                    rsx_texture_decode(g.tex_staging, tl->dst_row_bytes, lin, lv[m].w, lv[m].h,
                                       &ltl, rsx_texture_argb_is_rgba());
                } else {
                    rsx_texture_decode(g.tex_staging, tl->dst_row_bytes,
                                       level_src + (size_t)z * tl->face_bytes, lv[m].w, lv[m].h,
                                       tl, rsx_texture_argb_is_rgba());
                }
                g.be->texture_upload_3d(g.be->user, handle, z, m, lv[m].w, lv[m].h,
                                        g.tex_staging, tl->dst_row_bytes);
            }
            level_src += (size_t)tl->face_bytes * d;
            if (d > 1) d >>= 1;
        }
        return handle;
    }
    const u32 faces = cube ? 6u : 1u;
    const u32 face_stride = cube
        ? rsx_texture_cube_face_stride(fmt, w, h, levels, pitch) : 0u;
    const u32 span = eng_texture_span(fmt, w, h, levels, pitch, cube);
    const u8* src = eng_guest_linear(location, offset, span);
    if (!src) return 0;

    const u32 handle = into ? into
        : g.be->texture_create(g.be->user, eng_texfmt(lv[0].tl.fmt), w, h, nlv, faces, remap, fmt);
    if (!handle) return 0;

    for (u32 f = 0; f < faces; f++) {
        const u8* face = src + (size_t)f * face_stride;
        for (u32 m = 0; m < nlv; m++) {
            const rsx_tex_layout* tl = &lv[m].tl;
            if (!eng_staging_reserve(tl->dst_row_bytes * tl->rows)) {
                if (!into) g.be->texture_release(g.be->user, handle);
                return 0;
            }
            rsx_texture_decode(g.tex_staging, tl->dst_row_bytes,
                               face + lv[m].offset, lv[m].w, lv[m].h, tl,
                               rsx_texture_argb_is_rgba());
            g.be->texture_upload(g.be->user, handle, f, m, lv[m].w, lv[m].h,
                                 g.tex_staging, tl->dst_row_bytes, tl->rows);
        }
    }
    return handle;
}

/* The cache slot for a texture unit's bytes, keyed on where they are and what
 * the registers say they are. An already-cached entry is re-hashed at most
 * once per presented frame and re-decoded when the guest changed it, which is
 * what makes an animated UI or a video texture update at all. A miss with the
 * cache full evicts the least recently used entry rather than returning
 * nothing: returning white "made the recovered orphanage render as flat
 * green/black geometry" (rsx_live_draw.c:2326-2334). */
/* ix_out: the cache entry the handle came from (ENG_INVALID: none). */
static u32 eng_texture_slot_ix(u32 location, u32 offset, u32 fmt, u32 w, u32 h,
                               u32 levels, u32 pitch, int cube, u32 remap, u32 depth, u32* ix_out)
{
    if (ix_out) *ix_out = ENG_INVALID;
    if (!w || !h || w > ENG_MAX_TEX_DIM || h > ENG_MAX_TEX_DIM) return 0;
    if (!depth) depth = 1;
    /* PS3RECOMP_ENG_TEX_ONCE: the span is worked out after the lookup, and not
     * at all for an entry that kept it for this mip count. */
    const int once = eng_tex_once();
    u32 span = 0;
    if (!once) {
        span = depth > 1 ? eng_texture_span_3d(fmt, w, h, depth, levels, pitch)
                         : eng_texture_span(fmt, w, h, levels, pitch, cube);
        if (!span) return 0;
    }

    /* A scene binds the same few hundred textures every frame, and a linear
     * scan of the whole cache per bind averaged several hundred entries.
     * Remember where each key was last found; a remembered slot is used only
     * if its entry still matches, otherwise the scan runs as before. Keys are
     * unique in the cache, so the result is the same either way. */
    static u16 s_slot_memo[4096];
    const u32 memo = (offset >> 4 ^ offset >> 16 ^ fmt * 0x9E37u ^ w * 31u ^ h ^
                      location << 11) & 4095u;
#define ENG_TEXTURE_KEY_MATCHES(e) ((e)->location == location && (e)->offset == offset && \
        (e)->format == fmt && (e)->width == w && (e)->height == h && \
        (e)->pitch == pitch && (e)->remap == remap && \
        (e)->cubemap == (u32)(cube != 0) && (e)->depth == depth)
    eng_texture* hit = NULL;
    if (s_slot_memo[memo] < g.n_textures && ENG_TEXTURE_KEY_MATCHES(&g.textures[s_slot_memo[memo]])) {
        hit = &g.textures[s_slot_memo[memo]];
    } else {
        for (u32 i = 0; i < g.n_textures; i++)
            if (ENG_TEXTURE_KEY_MATCHES(&g.textures[i])) {
                hit = &g.textures[i];
                s_slot_memo[memo] = (u16)i;
                break;
            }
    }
#undef ENG_TEXTURE_KEY_MATCHES
    if (once) {
        const int kept = hit && hit->span && hit->span_levels == levels;
        if (kept && once == 1) {
            span = hit->span;
        } else {
            span = depth > 1 ? eng_texture_span_3d(fmt, w, h, depth, levels, pitch)
                             : eng_texture_span(fmt, w, h, levels, pitch, cube);
            if (kept) {
                s_texonce.checks++;
                if (span != hit->span) eng_tex_once_mismatch("texture span", 0, hit->span, span);
            }
            if (!span) return 0;
        }
    }
    if (hit) {
        eng_texture* e = hit;
        e->span = span; e->span_levels = levels;
        if (ix_out) *ix_out = (u32)(hit - g.textures);
        if (e->handle && e->last_hash_frame != g.frames) {
            /* Every cached texture used to be hashed in full every frame;
             * in a big scene that is hundreds of MB a second for the few
             * that change. Now the sparse check every frame, and the full
             * hash when it differs, when this entry's turn has come, for a
             * small texture, or after a write the engine saw. */
            int readable = 0;
            u64 hash = e->content_hash;
            const int tw = eng_texw();
            u32 wea = 0, wbytes = 0;
            int intact = 0, confirm = 0;
            if (tw && !e->wnever) {
                u32 fo = offset, fs = span;
                if (rsx_tiling_active()) rsx_tiling_footprint(location, offset, span, &fo, &fs);
                const u8* wp = fs ? eng_guest_ptr(NULL, location, fo, fs) : NULL;
                const u64 gofs = wp ? (u64)(uintptr_t)wp - (u64)(uintptr_t)vm_base : ~0ull;
                if (gofs < 0x100000000ull && gofs + fs <= 0x100000000ull) { wea = (u32)gofs; wbytes = fs; }
                intact = wbytes && e->wepoch && e->wea == wea && e->wbytes == wbytes &&
                         vm_swatch_clean_since(wea, wbytes, e->wepoch);
                if (e->wepoch && !intact) { e->wepoch = 0; e->wtrust = 0; e->wstable = 0; s_texw.broken++; }
                if (intact && e->wtrust && !e->rewritten && !s_texw_off) {
                    int keep = 1;
                    if (tw == 2 || (tw == 3 && !(++s_texw.sample & s_check_mask))) {
                        int rd = 0;
                        const u64 full = eng_texture_content_hash(location, offset, span, &rd);
                        s_texw.checked++;
                        /* a write that landed while it was being read is not a mismatch */
                        if (rd && full != e->content_hash && vm_swatch_clean_since(wea, wbytes, e->wepoch)) {
                            if (s_texw.mism++ < 8)
                                fprintf(stderr, "[texwatch] MISMATCH: texture %u:%08X %ux%u fmt %02X (guest 0x%08X +%u) changed under a clean watch\n",
                                        location, offset, w, h, fmt, wea, wbytes);
                            e->wepoch = 0; e->wtrust = 0; e->wstable = 0; e->wnever = 1;
                            intact = 0; keep = 0;
                        }
                    }
                    if (keep) {
                        s_texw.skipped++; s_texw.skipped_bytes += wbytes;
                        e->last_hash_frame = g.frames;
                        e->last_use_serial = ++g.texture_use_serial;
                        return e->handle;
                    }
                }
                /* arm before the bytes are read: a write from here on is noted */
                if (!e->wepoch && !e->wnever && wbytes && e->wstable >= ENG_TEXW_STABLE && !e->rewritten && !s_texw_off) {
                    e->wepoch = vm_swatch_arm(wea, wbytes);
                    e->wea = wea; e->wbytes = wbytes; e->wframe = g.frames; e->wtrust = 0;
                    if (e->wepoch) s_texw.armed++;
                } else if (intact && !e->wtrust && !e->rewritten && (u32)(g.frames - e->wframe) >= 2u) {
                    confirm = 1;        /* this read is under a watch armed frames ago: hash it all */
                }
            }
            const int was_rewritten = e->rewritten;
            const u64 sparse = eng_texture_sparse_hash(location, offset, span,
                                                       &readable);
            /* The engine just stored a surface or depth target over these
             * bytes: they are new, so upload without hashing them all. The
             * stored hash becomes unknown and the next ordinary check
             * re-uploads once rather than miss a change. */
            if (e->rewritten && readable) {
                hash = ~e->content_hash;
                e->rewritten = 0;
            } else if (readable && (sparse != e->sparse_hash || confirm ||
                             eng_texture_full_rehash(span, e->last_full_frame))) {
                hash = eng_texture_content_hash(location, offset, span, &readable);
                e->last_full_frame = g.frames;
            }
            if (tw && !e->wnever) {
                const int same = readable && !was_rewritten && sparse == e->sparse_hash && hash == e->content_hash;
                if (same) {
                    if (e->wstable < 0xFFFFu) e->wstable++;
                    if (confirm) e->wtrust = 1;
                } else {
                    /* The bytes changed. A watch armed earlier that still notes no write was got by:
                     * a writer that does not report (or a store racing the arming). Counted, and this
                     * texture is not watched again. */
                    if (intact && readable && !was_rewritten && vm_swatch_clean_since(wea, wbytes, e->wepoch)) {
                        if (e->wtrust) {
                            if (s_texw.mism++ < 8)
                                fprintf(stderr, "[texwatch] MISMATCH: texture %u:%08X %ux%u fmt %02X (guest 0x%08X +%u) changed under a clean watch (off turn)\n",
                                        location, offset, w, h, fmt, wea, wbytes);
                        } else s_texw.unseen++;
                        e->wnever = 1;
                    }
                    e->wstable = 0; e->wepoch = 0; e->wtrust = 0;
                }
            }
            if (readable) e->sparse_hash = sparse;
            e->last_hash_frame = g.frames;
            if (readable && hash != e->content_hash) {
                /* In place when the backend orders the upload after the draws
                 * that sampled the old bytes; a volume keeps create-and-swap,
                 * and so does a different mip count (the key does not hold it,
                 * and the levels to upload would not all exist). */
                const u32 into = (g.be->texture_upload_ordered && depth <= 1 &&
                                  e->levels == levels) ? e->handle : 0u;
                const u32 fresh = eng_texture_upload(location, offset, fmt, w, h,
                                                     levels, pitch, cube, remap, depth, into);
                if (fresh && !into) {
                    g.be->texture_release(g.be->user, e->handle);
                    e->handle = fresh;
                    e->levels = levels;
                    s_table_gen++;
                }
                if (fresh) e->content_hash = hash;
            }
        }
        e->last_use_serial = ++g.texture_use_serial;
        return e->handle;
    }

    u32 index;
    u32 evicted = 0;
    if (g.n_textures < ENG_MAX_TEXTURES) {
        index = g.n_textures++;
    } else {
        index = 0;
        for (u32 i = 1; i < g.n_textures; i++)
            if (g.textures[i].last_use_serial < g.textures[index].last_use_serial)
                index = i;
        evicted = g.textures[index].handle;
    }

    eng_texture e;
    memset(&e, 0, sizeof(e));
    e.location = location; e.offset = offset; e.format = fmt;
    e.width = w; e.height = h; e.pitch = pitch;
    e.remap = remap; e.cubemap = (u32)(cube != 0); e.depth = depth; e.levels = levels;
    e.span = span; e.span_levels = levels;
    e.last_hash_frame = g.frames;
    e.last_full_frame = g.frames - (index & (ENG_TEXHASH_FULL_EVERY - 1u));
    e.last_use_serial = ++g.texture_use_serial;
    { int readable = 0;
      e.content_hash = eng_texture_content_hash(location, offset, span, &readable);
      e.sparse_hash = eng_texture_sparse_hash(location, offset, span, &readable); }
    e.handle = eng_texture_upload(location, offset, fmt, w, h, levels, pitch,
                                  cube, remap, depth, 0u);
    if (e.handle && evicted) g.be->texture_release(g.be->user, evicted);
    if (e.handle || !evicted) {
        g.textures[index] = e;
        s_table_gen++;
        if (ix_out && e.handle) *ix_out = index;
    }
    return e.handle;
}

static u32 eng_texture_slot(u32 location, u32 offset, u32 fmt, u32 w, u32 h,
                            u32 levels, u32 pitch, int cube, u32 remap, u32 depth)
{
    return eng_texture_slot_ix(location, offset, fmt, w, h, levels, pitch, cube, remap, depth, NULL);
}

/* ---- surfaces read through guest memory --------------------------------- */

/* A texture may name a surface's bytes in a format the surface was not
 * rendered in: a deferred renderer reads its D24S8 depth buffer as A8R8G8B8
 * to rebuild positions, samples its Z16 shadow map as DEPTH16, and reads back
 * as X32_FLOAT a float it packed into an RGBA8 target. On RSX that is only
 * memory. Here the surface is stored into guest memory in its own layout --
 * the bytes RSX would have left there -- and the texture is then decoded from
 * guest memory like any other, so every format the decoder knows reads them
 * the way RSX would. A surface is stored at most once per write to it. */

/* Re-hash, on their next use rather than next frame, the cached textures that
 * start inside [offset, offset + bytes): their bytes changed within this one. */
static void eng_textures_touch(u32 location, u32 offset, u32 bytes)
{
    for (u32 i = 0; i < g.n_textures; i++) {
        eng_texture* e = &g.textures[i];
        if (e->location == location && e->offset >= offset && e->offset - offset < bytes) {
            e->last_hash_frame = g.frames - 1u;
            e->last_full_frame = g.frames - ENG_TEXHASH_FULL_EVERY;   /* hash it all */
            e->rewritten = 1;
            e->wepoch = 0; e->wtrust = 0; e->wstable = 0;
        }
    }
}

/* Formats that read an RGBA8 surface's 32-bit pixels as something else: the
 * host image cannot be sampled as them, the guest bytes can. */
static int eng_format_reinterprets_rgba8(u32 base_fmt)
{
    switch (base_fmt) {
    case RSX_TEX_FMT_DEPTH24_D8:
    case 0x91u:     /* DEPTH24_D8_FLOAT */
    case 0x92u:     /* DEPTH16          */
    case 0x93u:     /* DEPTH16_FLOAT    */
    case 0x95u:     /* Y16_X16          */
    case 0x9Cu:     /* X32_FLOAT        */
    case 0x9Fu:     /* Y16_X16_FLOAT    */
        return 1;
    default:
        return 0;
    }
}

/* Store a colour surface into guest memory, A,R,G,B per pixel at its own
 * pitch. Returns 0 when it cannot, and the caller samples as before. */
static int eng_surface_to_guest(u32 slot)
{
    eng_surface* s = &g.surfaces[slot];
    if (!s->guest_dirty) return 1;
    /* guest_read counts 32-bit units: an FP16 pixel is two of them */
    const u32 units = s->fmt == RSX_BE_FMT_R8G8B8A8 ? 1u
                    : s->fmt == RSX_BE_FMT_R16G16B16A16F ? 2u : 0u;
    if (!units || s->pitch < s->w * 4u * units || !g.be->readback)
        return 0;
    rsx_draw_engine_guest_read(s->location, s->offset, s->pitch, s->w * units, s->h);
    s->guest_dirty = 0;
    eng_textures_touch(s->location, s->offset, s->pitch * s->h);
    return 1;
}

static float* s_depth_rows;
static u32 s_depth_cap;

/* One row of depth values, clamped to [0, 1] (NaN to 0), quantized and stored
 * big-endian: Z16 as 16 bits, Z24S8 as 24 bits of depth and a zero stencil
 * byte. The format test is hoisted out of the pixel loops and the clamps are
 * selects, so both loops vectorize; a large depth target can be read back
 * several times a frame. */
static void eng_depth_row_to_guest(u8* dst, const float* src, u32 w, u32 bpp)
{
    if (bpp == 2u) {
        for (u32 c = 0; c < w; c++) {
            float d = src[c];
            d = d > 0.0f ? d : 0.0f;
            d = d < 1.0f ? d : 1.0f;
            /* Exactly round(d * 0xFFFF), as depth_as_color takes it: in
             * float the product rounds first and a value within 0.002 of a
             * half could go the other way. */
            const u32 v = (u32)((double)d * 65535.0 + 0.5);
            dst[2u * c] = (u8)(v >> 8); dst[2u * c + 1u] = (u8)v;
        }
        return;
    }
    for (u32 c = 0; c < w; c++) {
        float d = src[c];
        d = d > 0.0f ? d : 0.0f;
        d = d < 1.0f ? d : 1.0f;
        /* Float32 rounding at this magnitude can turn depth 1 into
         * 0x1000000. Quantize in double before storing the 24-bit value. */
        const u32 v = (u32)((double)d * 16777215.0 + 0.5);
        dst[4u * c] = (u8)(v >> 16); dst[4u * c + 1u] = (u8)(v >> 8);
        dst[4u * c + 2u] = (u8)v; dst[4u * c + 3u] = 0;
    }
}

/* Store a depth target into guest memory as its zeta format lays it out:
 * Z16 as one big-endian 16-bit value, Z24S8 as a big-endian word with the
 * depth in the top 24 bits. The stencil byte is written as 0: the host depth
 * target keeps no stencil to copy. Returns 0 when it cannot. */
static int eng_zdepth_to_guest(u32 slot)
{
    eng_zdepth* z = &g.zdepths[slot];
    if (!z->guest_dirty) return 1;
    if (!g.be->depth_readback || !z->handle) return 0;
    g_rsx_sync_epoch++;          /* it writes guest memory */
    const u32 bpp = (z->zfmt == 1u) ? 2u : 4u;      /* SURFACE_FORMAT Z16 = 1 */
    const u32 w = z->used_w < z->w ? z->used_w : z->w;
    const u32 h = z->used_h < z->h ? z->used_h : z->h;
    if (!w || !h || z->pitch < w * bpp) return 0;
    if (s_depth_cap < w * h) {
        float* n = (float*)realloc(s_depth_rows, (size_t)w * h * sizeof(float));
        if (!n) return 0;
        s_depth_rows = n;
        s_depth_cap = w * h;
    }
    g.be->submit_and_wait(g.be->user, RSX_BE_FLUSH_GUEST_REFERENCE);
    if (g.be->depth_readback(g.be->user, z->handle, 0, 0, w, h, s_depth_rows,
                             w * (u32)sizeof(float)) != 0)
        return 0;
    /* Rows of a zeta in tiled main memory are built here and stored through the tiling. */
    const int tiled = eng_tiled(z->location, z->offset, z->pitch * h);
    static u8* tile_row;
    static u32 tile_row_cap;
    if (tiled && tile_row_cap < w * bpp) {
        u8* n = (u8*)realloc(tile_row, w * bpp);
        if (!n) return 0;
        tile_row = n;
        tile_row_cap = w * bpp;
    }
    for (u32 r = 0; r < h; r++) {
        u8* const row = tiled ? tile_row
                              : (u8*)eng_guest_ptr(NULL, z->location, z->offset + r * z->pitch, w * bpp);
        if (!row) return 0;
        eng_depth_row_to_guest(row, s_depth_rows + (size_t)r * w, w, bpp);
        if (tiled) rsx_tiled_write(&s_eng_mem, z->location, z->offset + r * z->pitch, row, w * bpp);
        else       vm_note_host_write(row, w * bpp);                   /* a write no store table sees (vm_swatch.h) */
    }
    z->guest_dirty = 0;
    eng_textures_touch(z->location, z->offset, z->pitch * h);
    if (eng_coherence_log())
        fprintf(stderr, "[rsx engine] depth 0x%08X (%s, pitch %u) %ux%u stored to guest memory\n",
                z->offset, bpp == 2u ? "Z16" : "Z24S8", z->pitch, w, h);
    return 1;
}

/* A depth write or clear through the current zeta, recorded with what the
 * guest-memory copy needs to lay it out. */
static void eng_zdepth_wrote(u32 slot, const rsx_dsp_surface* sf)
{
    eng_zdepth* z = &g.zdepths[slot];
    z->depth_serial = ++g.write_serial;
    z->guest_dirty = 1;
    z->zfmt = sf->depth_format;
    z->pitch = sf->zeta_pitch;
    z->used_w = sf->clip_w ? sf->clip_w : g.width;
    z->used_h = sf->clip_h ? sf->clip_h : g.height;
}

static void eng_surfaces_wrote(const u32* targets, u32 n_targets)
{
    const u64 serial = ++g.write_serial;
    for (u32 i = 0; i < n_targets; i++) {
        g.surfaces[targets[i]].color_serial = serial;
        g.surfaces[targets[i]].guest_dirty = 1;
    }
}

/* SET_TEXTURE_FILTER's min field is [18:16] (1 NEAREST, 2 LINEAR, then 3..6,
 * the four combinations of a nearest/linear minification with a
 * nearest/linear mip filter) and mag [26:24]; SET_TEXTURE_CONTROL0 carries
 * max LOD at [18:7] and min LOD at [30:19], both 4.8 fixed point. RSX's LOD
 * bias, SET_TEXTURE_FILTER [12:0], is not applied: the reference engine
 * leaves it at zero too. */
/* SET_TEXTURE_BORDER_COLOR as rsx_be_sampler_desc.border. The colour is
 * ARGB; a depth texture compares against its low 24 bits as depth. inFAMOUS
 * 2's sun shadow maps (DEPTH24_D8, wrap BORDER, a depth compare) set
 * 0x00FFFFFF, depth 1.0, so a lookup outside the map compares against the far
 * plane; read as transparent black it compared against 0 instead and flipped
 * the shadow term for everything the map does not cover.
 * PS3RECOMP_ENG_BORDER=0: always transparent black, the old behaviour. */
static u8 eng_border_class(u32 format, u32 border)
{
    static int on = -1;
    if (on < 0) { const char* e = getenv("PS3RECOMP_ENG_BORDER"); on = e ? atoi(e) : 1; }
    if (!on) return 0u;
    const u32 base = format & 0x9Fu;               /* without the LN/UN bits */
    if (base >= 0x90u && base <= 0x93u)            /* DEPTH24_D8(_FLOAT), DEPTH16(_FLOAT) */
        return (border & 0x00FFFFFFu) == 0x00FFFFFFu ? 2u : 0u;   /* 1.0 -> white, 0 -> black */
    if (border == 0x00000000u) return 0u;
    if (border == 0xFF000000u) return 1u;
    if (border == 0xFFFFFFFFu) return 2u;
    return 3u;                                     /* not expressible: edge clamp */
}

static void eng_decode_sampler(u32 filter, u32 wrap, u32 control0,
                               rsx_be_sampler_desc* out)
{
    const u32 minf = (filter >> 16) & 7u;
    const u32 magf = (filter >> 24) & 7u;
    { /* the convolution filters (min 7, mag 4) and anything else unusual */
      static u32 seen[16]; static int ns;
      if ((magf != 1u && magf != 2u) || minf == 7u || minf == 0u) {
          int k = 0; for (; k < ns; k++) if (seen[k] == filter) break;
          if (k == ns && ns < 16) {
              seen[ns++] = filter;
              fprintf(stderr, "[rsx engine] texture filter 0x%08X: min %u mag %u kernel %u\n",
                      filter, minf, magf, (filter >> 13) & 3u);
          }
      } }
    out->min_linear  = (u8)(minf == 2 || minf == 4 || minf == 6);
    out->mag_linear  = (u8)(magf == 2);
    out->mip_present = (u8)(minf >= 3);
    out->mip_linear  = (u8)(minf == 5 || minf == 6);
    out->wrap_s = (u8)(wrap & 0xFu);
    out->wrap_t = (u8)((wrap >> 8) & 0xFu);
    out->wrap_r = (u8)((wrap >> 16) & 0xFu);
    out->min_lod = (float)((control0 >> 19) & 0xFFFu) / 256.0f;
    out->max_lod = out->mip_present ? (float)((control0 >> 7) & 0xFFFu) / 256.0f
                                    : 0.0f;
    if (out->max_lod < out->min_lod) out->max_lod = out->min_lod;
}

/* Test-only accounting for the pure register decode, with an uncached oracle.
 * This seam is absent from normal builds. */
#ifdef RSX_DRAW_ENGINE_TEXTURE_DECODE_TEST
static int s_texture_decode_bypass;
static u64 s_texture_decodes;
void rsx_draw_engine_test_texture_decode_bypass(int bypass)
{ s_texture_decode_bypass = bypass; s_texture_decodes = 0; }
u64 rsx_draw_engine_test_texture_decodes(void) { return s_texture_decodes; }
#endif

/* A texture descriptor depends only on its eight-word register block and
 * SIZE1 word. Keep this pure decode across draws; guest content, aliases,
 * uploads and bindings are still checked at every normal consumption point.
 * All writes to these registers enter through rsx_draw_engine_method. */
static void eng_texture_decode_invalidate(u32 method, u32 arg)
{
    u32 unit;
    if (method >= 0x1A00u && method < 0x1C00u)
        unit = (method - 0x1A00u) >> 5;
    else if (method >= 0x1840u && method < 0x1880u)
        unit = (method - 0x1840u) >> 2;
    else {
        /* the vertex texture units' register blocks (M_VERTEX_TEXTURE, 4 x 0x20) */
        if (method >= 0x0900u && method < 0x0980u && rsx_dsp_reg(&g.rsx, method) != arg) s_vtex_gen++;
        return;
    }
    if (rsx_dsp_reg(&g.rsx, method) != arg) {
        g.decoded_textures_valid &= ~(1u << unit);
        s_tex_gen++;
    }
}

static void eng_get_texture(u32 unit, rsx_dsp_texture* out)
{
#ifdef RSX_DRAW_ENGINE_TEXTURE_DECODE_TEST
    if (s_texture_decode_bypass == 1) {
        s_texture_decodes++;
        rsx_dsp_get_texture(&g.rsx, unit, out);
        return;
    }
#endif
    if (!(g.decoded_textures_valid & (1u << unit))) {
#ifdef RSX_DRAW_ENGINE_TEXTURE_DECODE_TEST
        s_texture_decodes++;
#endif
        rsx_dsp_get_texture(&g.rsx, unit, &g.decoded_textures[unit]);
        g.decoded_textures_valid |= 1u << unit;
    }
    *out = g.decoded_textures[unit];
}

#ifdef RSX_DRAW_ENGINE_TEXTURE_DECODE_TEST
void rsx_draw_engine_test_get_texture(u32 unit, rsx_dsp_texture* out)
{ eng_get_texture(unit, out); }
#endif

/* ---- pipelines ----------------------------------------------------------- */

/* The four vertex texture units, decoded once per change of their registers
 * (PS3RECOMP_ENG_TEX_ONCE; all writes to them enter through
 * rsx_draw_engine_method, which bumps s_vtex_gen when a value changes). */
static struct {
    u32 gen;                                    /* 0: never filled (s_vtex_gen starts at 1) */
    u32 mask;
    rsx_dsp_vertex_texture vt[RSX_DSP_NUM_VERTEX_TEXTURES];
} s_vtex_memo;

static void eng_vtex_memo_fill(void)
{
    if (s_vtex_memo.gen == s_vtex_gen) return;
    s_vtex_memo.mask = 0;
    for (u32 u = 0; u < RSX_DSP_NUM_VERTEX_TEXTURES; u++) {
        rsx_dsp_get_vertex_texture(&g.rsx, u, &s_vtex_memo.vt[u]);
        if (s_vtex_memo.vt[u].enabled && s_vtex_memo.vt[u].width && s_vtex_memo.vt[u].height)
            s_vtex_memo.mask |= 1u << u;
    }
    s_vtex_memo.gen = s_vtex_gen;
}

static void eng_get_vertex_texture(u32 u, rsx_dsp_vertex_texture* out)
{
    const int once = eng_tex_once();
    if (once == 1) { eng_vtex_memo_fill(); *out = s_vtex_memo.vt[u]; return; }
    rsx_dsp_get_vertex_texture(&g.rsx, u, out);
    if (once == 2) {
        eng_vtex_memo_fill();
        s_texonce.checks++;
        if (memcmp(out, &s_vtex_memo.vt[u], sizeof *out))
            eng_tex_once_mismatch("vertex texture decode", u, s_vtex_memo.vt[u].offset, out->offset);
    }
}

static u32 eng_vtex_mask(void)
{
    const int once = eng_tex_once();
    if (once == 1) { eng_vtex_memo_fill(); return s_vtex_memo.mask; }
    u32 mask = 0;
    for (u32 u = 0; u < RSX_DSP_NUM_VERTEX_TEXTURES; u++) {
        rsx_dsp_vertex_texture vt;
        rsx_dsp_get_vertex_texture(&g.rsx, u, &vt);
        if (vt.enabled && vt.width && vt.height) mask |= 1u << u;
    }
    if (once == 2) {
        eng_vtex_memo_fill();
        s_texonce.checks++;
        if (mask != s_vtex_memo.mask) eng_tex_once_mismatch("vertex texture mask", 0, s_vtex_memo.mask, mask);
    }
    return mask;
}

/* Units addressed in texels (RSX_TEX_FMT_UNNORM), with each one's size in
 * dim. No host sampling mode is unnormalised for these, so the fragment
 * program divides the coordinates instead, and the divisor makes the sizes
 * pipeline identity (rsx_live_draw.c keys them the same way). */
static u32 eng_unnorm_units(u32 dim[RSX_DSP_NUM_TEXTURES][3])
{
    u32 mask = 0;
    for (u32 u = 0; u < RSX_DSP_NUM_TEXTURES; u++) {
        rsx_dsp_texture t;
        eng_get_texture(u, &t);
        dim[u][0] = dim[u][1] = dim[u][2] = 0;
        if (!t.enabled || !(t.format & RSX_TEX_FMT_UNNORM) || !t.width || !t.height)
            continue;
        mask |= 1u << u;
        dim[u][0] = t.width;
        dim[u][1] = t.height;
        dim[u][2] = t.depth;
    }
    return mask;
}

/* Units bound to a 3D texture (SET_TEXTURE_FORMAT dimension 3 with a
 * depth), declared Texture3D and sampled with three coordinates. Only when
 * the backend can create one: otherwise the first slice stays a 2D texture
 * and the program samples it in 2D, as before. */
static u32 eng_volume_mask(void)
{
    if (!g.be->texture_create_3d || !g.be->texture_upload_3d) return 0;
    u32 mask = 0;
    for (u32 u = 0; u < RSX_DSP_NUM_TEXTURES; u++) {
        rsx_dsp_texture t;
        eng_get_texture(u, &t);
        if (t.enabled && !t.cubemap && t.dimension == 3 && t.depth > 1 && t.width && t.height)
            mask |= 1u << u;
    }
    return mask;
}

static u32 eng_cube_mask(void)
{
    u32 mask = 0;
    for (u32 u = 0; u < RSX_DSP_NUM_TEXTURES; u++) {
        rsx_dsp_texture t;
        eng_get_texture(u, &t);
        /* A cube face is square by construction, so a non-square image
         * cannot be one; the fragment program is compiled against this mask
         * and a texturecube slot filled with a 2D texture is a validation
         * failure, not a wrong pixel. */
        if (t.enabled && t.cubemap && t.width && t.width == t.height)
            mask |= 1u << u;
    }
    return mask;
}

/* Are both of the guest's own programs resident? One answer, used by the
 * layout and by the pipeline, because they must not disagree: the built-in
 * program declares all sixteen inputs, so narrowing the layout for it would
 * leave the pipeline's vertex descriptor short of what the shader reads. */
/* ---- program memo ---------------------------------------------------------
 * A draw asked for its programs three times, and every time the fragment
 * program was walked to its END bit, then fingerprinted twice byte by byte
 * (rsx_fp_structural_hash), and the vertex program's inputs re-analysed --
 * ~12% of the RSX thread for the same few programs, draw after draw.
 *
 * Per draw: eng_guest_programs' answer is kept until the next draw
 * (s_progs, reset in sink_end). Across draws: a fragment program at a given
 * address is remembered with a copy of its bytes and which 16-byte slots are
 * inline constants (the game patches those per draw); a later draw at that
 * address compares the INSTRUCTION slots only and, if they match, reuses the
 * size and both structural hashes -- the values a fresh walk would produce.
 * The vertex program's input analysis is reused while the program words are
 * unchanged (rsx_dispatch.vp_gen) and start at the same instruction.
 * PS3RECOMP_ENG_PROG_MEMO=0: no memo. */
#define ENG_FP_MEMO 128u   /* a frame cycles through more than 16 FPs: 16 thrashed (swarm/rsx_program_analysis.md) */
#define ENG_FP_MEMO_BYTES 4096u
static struct {
    u32 loc, off, size, used;
    u64 shash_basis;               /* rsx_fp_structural_hash(.., FNV basis) */
    u32 tex_units;                 /* rsx_fp_texture_units, when units_ok */
    u32 gamma_cand, expand_cand;   /* the gamma / expand walks with every mask set, when units_ok */
    int units_ok;                  /* its walk reads only the compared slots */
    u8 bytes[ENG_FP_MEMO_BYTES];
    u8 is_const[ENG_FP_MEMO_BYTES / 16u];
} *s_fp_memo;
static u32 s_fp_memo_clock;
static int s_fp_memo_cur = -1;     /* the entry the current draw's FP matched */
static struct { int valid; const u8* vp; u32 vp_instrs; const u8* fp; u32 fp_size; int ok; } s_progs;

static int eng_prog_memo_on(void)
{
    static int on = -1;
    if (on < 0) {
        const char* e = getenv("PS3RECOMP_ENG_PROG_MEMO");
        on = !(e && *e == '0');
        if (on) { s_fp_memo = calloc(ENG_FP_MEMO, sizeof *s_fp_memo); if (!s_fp_memo) on = 0; }
    }
    return on;
}

/* The memo entry for the fragment program at loc:off whose instruction slots
 * match `p` (readable for at least 16 bytes; its size is not yet known), or -1. */
/* rsx_fp_texture_units for the current draw's fragment program: from its
 * memo entry when that entry's walk agreed with the compared slots (the
 * result then depends on nothing else), else walked as before. Two calls a
 * draw (depth bounds, pipeline key). PS3RECOMP_ENG_PROG_MEMO=2 also checks
 * the cached value against a fresh walk. */
static u32 eng_fp_texture_units(const u8* fp_uc, u32 fp_size)
{
    if (s_fp_memo_cur >= 0 && s_fp_memo && s_fp_memo[s_fp_memo_cur].size == fp_size &&
        s_fp_memo[s_fp_memo_cur].units_ok) {
        const u32 u = s_fp_memo[s_fp_memo_cur].tex_units;
        static int vfy = -1; static u32 checked, bad;
        if (vfy < 0) { const char* e = getenv("PS3RECOMP_ENG_PROG_MEMO"); vfy = e && *e == '2'; }
        if (vfy) {
            checked++;
            if (rsx_fp_texture_units(fp_uc, fp_size) != u) bad++;
            if ((checked & 0x3FFFFu) == 0 || (bad && bad < 4))
                fprintf(stderr, "[prog memo] texture units verify: %u checked, %u mismatches\n", checked, bad);
        }
        return u;
    }
    return rsx_fp_texture_units(fp_uc, fp_size);
}

/* The memo's keys, apart: a scan reads 128 x 12 bytes instead of touching
 * 128 entries of ~4.4 KB (a new cache line and page each, every draw). Written
 * only in eng_fp_memo_put, beside the entry's own copy; zero = empty, as the
 * calloc'd entries are. A (loc, off) is in the memo once at most, so the first
 * key that matches decides, as the scan over the entries did -- and the entry
 * the previous lookup found is tried first (swarm q_rsx_draw_engine.md #2). */
static struct { u32 loc, off, size; } s_fp_key[ENG_FP_MEMO];
static int s_fp_last = -1;
/* PS3RECOMP_ENG_PROG_CONTENT=1: a program at an address the memo does not know
 * is looked for by its text before it is walked. The game writes a patched
 * copy of a program at a fresh address for about a third of the prologue's
 * draws (PS3RECOMP_ENG_PROG_STATS), and each of those took the whole miss
 * path: size walk, victim scan, slot map, copy, structural hash, three unit
 * walks. s_fp_head holds each entry's first instruction (slot 0 is never a
 * constant slot); an entry whose head equals the new program's is compared
 * with eng_fp_memo_cmp, the compare an address hit already rests on: every
 * instruction slot up to the entry's size equal means the walk, the size and
 * every derived value are equal, wherever the bytes sit. The entry then moves
 * to the new address (still one entry per address: none had it). */
static struct { u64 a, b; } s_fp_head[ENG_FP_MEMO];
static int eng_fp_content_on(void)
{
    static int on = -1;
    if (on < 0) { const char* e = getenv("PS3RECOMP_ENG_PROG_CONTENT"); on = e && *e == '1'; }
    return on;
}
/* PS3RECOMP_ENG_PROG_STATS=1: what the lookups do ("[prog stats]" every 65536 lookups). */
static struct { int on; u32 calls, hit_last, hit_scan, hit_text, miss_addr, miss_text, miss_big, tiled, none; } s_fp_st = { -1, 0,0,0,0,0,0,0,0,0 };
static int eng_fp_stats_on(void)
{
    if (s_fp_st.on < 0) { const char* e = getenv("PS3RECOMP_ENG_PROG_STATS"); s_fp_st.on = e && *e == '1'; }
    return s_fp_st.on;
}
static int eng_fp_memo_cmp(u32 i, u32 loc, u32 off);
static int eng_fp_memo_find(u32 loc, u32 off)
{
    if (s_fp_last >= 0 && s_fp_key[s_fp_last].size &&
        s_fp_key[s_fp_last].loc == loc && s_fp_key[s_fp_last].off == off) {
        const int r = eng_fp_memo_cmp((u32)s_fp_last, loc, off);
        if (s_fp_st.on > 0) { if (r >= 0) s_fp_st.hit_last++; else s_fp_st.miss_text++; }
        return r;
    }
    for (u32 i = 0; i < ENG_FP_MEMO; i++) {
        if (!s_fp_key[i].size || s_fp_key[i].loc != loc || s_fp_key[i].off != off) continue;
        const int r = eng_fp_memo_cmp(i, loc, off);
        if (s_fp_st.on > 0) { if (r >= 0) s_fp_st.hit_scan++; else s_fp_st.miss_text++; }
        return r;
    }
    if (eng_fp_content_on()) {
        const u8* p = eng_guest_ptr(NULL, loc, off, 16);
        if (p) {
            u64 a, b;
            memcpy(&a, p, 8); memcpy(&b, p + 8, 8);
            for (u32 i = 0; i < ENG_FP_MEMO; i++) {
                if (!s_fp_key[i].size || s_fp_head[i].a != a || s_fp_head[i].b != b) continue;
                if (eng_fp_memo_cmp(i, loc, off) < 0) continue;
                s_fp_memo[i].loc = loc; s_fp_memo[i].off = off;
                s_fp_key[i].loc = loc; s_fp_key[i].off = off;
                if (s_fp_st.on > 0) s_fp_st.hit_text++;
                return (int)i;
            }
        }
    }
    if (s_fp_st.on > 0) s_fp_st.miss_addr++;
    return -1;
}
static int eng_fp_memo_cmp(u32 i, u32 loc, u32 off)
{
    {
        const u8* p = eng_guest_ptr(NULL, loc, off, s_fp_memo[i].size);
        if (!p) return -1;
        const u32 n = s_fp_memo[i].size / 16u;
        u32 k = 0;
        while (k < n) {
            if (s_fp_memo[i].is_const[k]) { k++; continue; }
            u32 run = k;
            while (run < n && !s_fp_memo[i].is_const[run]) run++;
            if (memcmp(p + k * 16u, s_fp_memo[i].bytes + k * 16u, (run - k) * 16u)) return -1;
            k = run;
        }
        s_fp_memo[i].used = ++s_fp_memo_clock;
        s_fp_last = (int)i;
        return (int)i;
    }
}

static void eng_fp_memo_put(u32 loc, u32 off, const u8* p, u32 size)
{
    if (size > ENG_FP_MEMO_BYTES || !size) { if (s_fp_st.on > 0 && size) s_fp_st.miss_big++; return; }
    u32 slot = 0;
    for (u32 i = 1; i < ENG_FP_MEMO; i++)
        if (s_fp_memo[i].used < s_fp_memo[slot].used) slot = i;
    for (u32 i = 0; i < ENG_FP_MEMO; i++)
        if (s_fp_memo[i].loc == loc && s_fp_memo[i].off == off) { slot = i; break; }
    memset(s_fp_memo[slot].is_const, 0, sizeof s_fp_memo[slot].is_const);
    for (u32 o = 0; o + 16u <= size; ) {
        const u32 w1 = rsx_fp_read_word(p + o + 4), w2 = rsx_fp_read_word(p + o + 8),
                  w3 = rsx_fp_read_word(p + o + 12);
        o += 16u;
        /* exactly the walk rsx_fp_structural_hash makes */
        if (rsx_fp_instruction_has_constant(w1, w2, w3) && o + 16u <= size) {
            s_fp_memo[slot].is_const[o / 16u] = 1;
            o += 16u;
        }
    }
    memcpy(s_fp_memo[slot].bytes, p, size);
    s_fp_memo[slot].loc = loc; s_fp_memo[slot].off = off; s_fp_memo[slot].size = size;
    s_fp_key[slot].loc = loc; s_fp_key[slot].off = off; s_fp_key[slot].size = size;
    memcpy(&s_fp_head[slot].a, p, 8); memcpy(&s_fp_head[slot].b, p + 8, 8);   /* size >= 16 */
    s_fp_memo[slot].shash_basis = rsx_fp_structural_hash(p, size, 1469598103934665603ull);
    s_fp_memo[slot].tex_units = rsx_fp_texture_units_checked(p, size, s_fp_memo[slot].is_const,
                                                              &s_fp_memo[slot].units_ok);
    { static const u8 all[RSX_DSP_NUM_TEXTURES] = {1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1};
      s_fp_memo[slot].gamma_cand  = rsx_fp_texture_gamma_units(p, size, all);
      s_fp_memo[slot].expand_cand = rsx_fp_texture_expand_units(p, size, all); }
    s_fp_memo[slot].used = ++s_fp_memo_clock;
    s_fp_memo_cur = (int)slot;
}

/* rsx_fp_texture_gamma_units / _expand_units for the current draw. Each walk
 * picks the units a TEX-family instruction samples and keeps those whose mask
 * is nonzero; the masks decide nothing else. So the walk with every mask set,
 * kept in the memo entry, ANDed with this draw's nonzero masks, is the same
 * answer -- when the entry's walk read only the compared slots (units_ok).
 * Two walks a draw saved. PS3RECOMP_ENG_PROG_MEMO=2 checks against the walk. */
static u32 eng_fp_masked_units(const u8* fp_uc, u32 fp_size, const u8 masks[RSX_DSP_NUM_TEXTURES], int expand)
{
    if (s_fp_memo_cur >= 0 && s_fp_memo && s_fp_memo[s_fp_memo_cur].size == fp_size &&
        s_fp_memo[s_fp_memo_cur].units_ok) {
        u32 nz = 0;
        for (u32 u = 0; u < RSX_DSP_NUM_TEXTURES; u++) if (masks[u]) nz |= 1u << u;
        const u32 r = nz & (expand ? s_fp_memo[s_fp_memo_cur].expand_cand : s_fp_memo[s_fp_memo_cur].gamma_cand);
        static int vfy = -1; static u32 checked, bad;
        if (vfy < 0) { const char* e = getenv("PS3RECOMP_ENG_PROG_MEMO"); vfy = e && *e == '2'; }
        if (vfy) {
            checked++;
            const u32 w = expand ? rsx_fp_texture_expand_units(fp_uc, fp_size, masks)
                                 : rsx_fp_texture_gamma_units(fp_uc, fp_size, masks);
            if (w != r) bad++;
            if ((checked & 0x3FFFFu) == 0 || (bad && bad < 4))
                fprintf(stderr, "[prog memo] gamma/expand verify: %u checked, %u mismatches\n", checked, bad);
        }
        return r;
    }
    return expand ? rsx_fp_texture_expand_units(fp_uc, fp_size, masks)
                  : rsx_fp_texture_gamma_units(fp_uc, fp_size, masks);
}

static int eng_guest_programs_uncached(const u8** out_vp, u32* out_vp_instrs,
                                       const u8** out_fp, u32* out_fp_size);
static int eng_guest_programs(const u8** out_vp, u32* out_vp_instrs,
                              const u8** out_fp, u32* out_fp_size)
{
    if (!eng_prog_memo_on())
        return eng_guest_programs_uncached(out_vp, out_vp_instrs, out_fp, out_fp_size);
    if (!s_progs.valid) {
        const u64 t0 = g_rsx_rtime_on ? ENG_PTICKS() : 0;
        s_progs.ok = eng_guest_programs_uncached(&s_progs.vp, &s_progs.vp_instrs,
                                                 &s_progs.fp, &s_progs.fp_size);
        s_progs.valid = 1;
        if (g_rsx_rtime_on) s_rtime_progs += ENG_PTICKS() - t0;
    }
    if (out_vp) *out_vp = s_progs.vp;
    if (out_vp_instrs) *out_vp_instrs = s_progs.vp_instrs;
    if (out_fp) *out_fp = s_progs.fp;
    if (out_fp_size) *out_fp_size = s_progs.fp_size;
    return s_progs.ok;
}

static int eng_guest_programs_uncached(const u8** out_vp, u32* out_vp_instrs,
                                       const u8** out_fp, u32* out_fp_size)
{
    const u8* vp_uc = NULL;
    u32 vp_instrs = 0;
    const u32 start = rsx_dsp_vp_start(&g.rsx);
    if (start < RSX_DSP_VP_INSTR) {
        vp_uc = (const u8*)(g.rsx.vp + start * 4);
        vp_instrs = rsx_vp_program_size_instrs(
            vp_uc, (RSX_DSP_VP_INSTR - start) * 16u);
    }

    /* A zero SET_SHADER_PROGRAM is "none", not "the program at offset 0": the
     * register carries the location in its low two bits, so a real program can
     * never read back as zero. */
    const u8* fp_uc = NULL;
    u32 fp_size = 0;
    if (rsx_dsp_reg(&g.rsx, 0x08E4)) {
        u32 fp_loc = 0;
        const u32 fp_off = rsx_dsp_fragment_program(&g.rsx, &fp_loc);
        fp_uc = eng_guest_ptr(NULL, fp_loc, fp_off, 16);
        /* in tiled main memory: as far as the size scan may look, detiled */
        const int fp_tiled = fp_uc && eng_tiled(fp_loc, fp_off, ENG_FP_MAX_BYTES);
        if (fp_tiled) fp_uc = eng_fetch_detiled(fp_loc, fp_off, ENG_FP_MAX_BYTES);
        s_fp_memo_cur = -1;
        const int memo = fp_uc && !fp_tiled && s_fp_memo;
        if (eng_fp_stats_on()) {
            if (fp_tiled) s_fp_st.tiled++; else if (!memo) s_fp_st.none++;
            if (!(++s_fp_st.calls & 0xFFFFu)) {
                fprintf(stderr, "[prog stats] of 65536 lookups: %u hit the last entry, %u hit by scan, %u found by text, %u new, "
                        "%u known address with other text, %u too large to keep, %u tiled, %u unreadable\n",
                        s_fp_st.hit_last, s_fp_st.hit_scan, s_fp_st.hit_text, s_fp_st.miss_addr, s_fp_st.miss_text,
                        s_fp_st.miss_big, s_fp_st.tiled, s_fp_st.none);
                s_fp_st.hit_last = s_fp_st.hit_scan = s_fp_st.hit_text = s_fp_st.miss_addr = s_fp_st.miss_text = 0;
                s_fp_st.miss_big = s_fp_st.tiled = s_fp_st.none = 0;
            }
        }
        const int hit = memo ? eng_fp_memo_find(fp_loc, fp_off) : -1;
        if (hit >= 0) {
            s_fp_memo_cur = hit;
            fp_size = s_fp_memo[hit].size;
            fp_uc = eng_guest_ptr(NULL, fp_loc, fp_off, fp_size);
            { /* PS3RECOMP_ENG_PROG_MEMO=2: verify every hit against a fresh walk */
              static int vfy = -1; static u32 checked, bad;
              if (vfy < 0) { const char* e = getenv("PS3RECOMP_ENG_PROG_MEMO"); vfy = e && *e == '2'; }
              if (vfy && fp_uc) {
                  const u32 sz = rsx_fp_program_size(fp_uc, ENG_FP_MAX_BYTES);
                  const u64 sh = rsx_fp_structural_hash(fp_uc, sz, 1469598103934665603ull);
                  checked++;
                  if (sz != fp_size || sh != s_fp_memo[hit].shash_basis) bad++;
                  if ((checked & 0x3FFFFu) == 0 || (bad && bad < 4))
                      fprintf(stderr, "[prog memo] verify: %u hits checked, %u mismatches\n", checked, bad);
              } }
        } else {
            fp_size = fp_uc ? rsx_fp_program_size(fp_uc, ENG_FP_MAX_BYTES) : 0;
            if (fp_size && !fp_tiled) fp_uc = eng_guest_ptr(NULL, fp_loc, fp_off, fp_size);
            if (memo && fp_uc && fp_size) eng_fp_memo_put(fp_loc, fp_off, fp_uc, fp_size);
        }
        if (!fp_uc) fp_size = 0;
    }

    if (out_vp) *out_vp = vp_uc;
    if (out_vp_instrs) *out_vp_instrs = vp_instrs;
    if (out_fp) *out_fp = fp_uc;
    if (out_fp_size) *out_fp_size = fp_size;
    return vp_instrs && fp_size;
}

/* The layout the active vertex program actually reads. An uncertain analysis
 * falls back to all sixteen registers (rsx_live_draw.c:3625-3643). */
static void eng_vertex_layout(rsx_vertex_layout_plan* layout)
{
    u32 mask = 0xFFFFu;
    const u8* uc = NULL;
    u32 instrs = 0;
    if (eng_guest_programs(&uc, &instrs, NULL, NULL)) {
        static u32 m_gen = 0xFFFFFFFFu, m_start, m_instrs, m_mask;
        const u32 start = rsx_dsp_vp_start(&g.rsx);
        if (s_fp_memo && m_gen == g.rsx.vp_gen && m_start == start && m_instrs == instrs) {
            mask = m_mask;
        } else {
            rsx_vp_input_analysis analysis = { 0xFFFFu, 0 };
            if (rsx_vp_analyze_inputs(uc, instrs * 16u, &analysis) == (int)instrs &&
                analysis.exact && analysis.input_mask)
                mask = analysis.input_mask;
            m_gen = g.rsx.vp_gen; m_start = start; m_instrs = instrs; m_mask = mask;
        }
    }
    rsx_vertex_layout_plan_init(layout, mask);
}

/* What a draw runs before a title has loaded programs of its own.
 *
 * The reference engine has no fallback and drops such a draw, because a title
 * always has both programs resident by the time it draws anything. A general
 * toolkit does not get to assume that: the host harness's fixed-function modes
 * are exactly this case, and so is the first frame of a title that clears and
 * flips before its first SET_TRANSFORM_PROGRAM. It is written in the same HLSL
 * shape the decompilers emit -- ATTRn inputs, the COLOR0/TEXCOORD varyings, the
 * VPConst block and the viewport epilogue -- so it goes through the one
 * pipeline_create the backend already implements rather than needing a second
 * entry point for a built-in shader.
 *
 * Vertex constant rows 0..3 are the transform when the guest programmed them
 * and identity when it did not: an all-zero matrix would collapse every vertex
 * onto the origin. */
static const char* const kEngFixedVS =
"struct VSInput {\n"
"    float4 a0:ATTR0;  float4 a1:ATTR1;  float4 a2:ATTR2;  float4 a3:ATTR3;\n"
"    float4 a4:ATTR4;  float4 a5:ATTR5;  float4 a6:ATTR6;  float4 a7:ATTR7;\n"
"    float4 a8:ATTR8;  float4 a9:ATTR9;  float4 a10:ATTR10; float4 a11:ATTR11;\n"
"    float4 a12:ATTR12; float4 a13:ATTR13; float4 a14:ATTR14; float4 a15:ATTR15;\n"
"};\n"
"struct VSOutput {\n"
"    float4 pos:SV_Position; float4 col0:COLOR0; float4 col1:COLOR1;\n"
"    float4 fog:FOG;\n"
"    float4 t0:TEXCOORD0; float4 t1:TEXCOORD1; float4 t2:TEXCOORD2; float4 t3:TEXCOORD3;\n"
"    float4 t4:TEXCOORD4; float4 t5:TEXCOORD5; float4 t6:TEXCOORD6; float4 t7:TEXCOORD7;\n"
"    float4 t8:TEXCOORD8; float4 t9:TEXCOORD9;\n"
RSX_VP_HLSL_PSIZE_MEMBER
"};\n"
"cbuffer VPConst : register(b0) {\n"
"    float4 vp_c[512];\n"
"    float4 vp_posscale;\n"
"    float4 vp_posoffset;\n"
RSX_VP_HLSL_PSIZE_ROW
"};\n"
RSX_VP_HLSL_PSIZE_FUNC
"VSOutput main(VSInput input) {\n"
"    float4 _p = float4(dot(vp_c[0], input.a0), dot(vp_c[1], input.a0),\n"
"                       dot(vp_c[2], input.a0), dot(vp_c[3], input.a0));\n"
"    float _m = dot(abs(vp_c[0]), 1.0) + dot(abs(vp_c[1]), 1.0)\n"
"             + dot(abs(vp_c[2]), 1.0) + dot(abs(vp_c[3]), 1.0);\n"
"    if (_m == 0.0) _p = input.a0;\n"
"    VSOutput Out;\n"
"    Out.pos = float4(_p.xyz * vp_posscale.xyz + _p.w * vp_posoffset.xyz, _p.w);\n"
"    Out.col0 = input.a3; Out.col1 = float4(0,0,0,1); Out.fog = (float4)0;\n"
"    Out.t0 = input.a8; Out.t1 = (float4)0; Out.t2 = (float4)0; Out.t3 = (float4)0;\n"
"    Out.t4 = (float4)0; Out.t5 = (float4)0; Out.t6 = (float4)0; Out.t7 = (float4)0;\n"
"    Out.t8 = (float4)0; Out.t9 = (float4)0;\n"
/* No vertex program, so no o[6]: always the guest's register, whatever the
 * output mask a previous program left says. */
RSX_VP_HLSL_PSIZE_STORE("vp_pointsize.x")
"    return Out;\n"
"}\n";

static const char* const kEngFixedPS =
"struct PSInput {\n"
"    float4 position : SV_POSITION; float4 col0 : COLOR0; float4 col1 : COLOR1;\n"
"    float4 fog : FOG;\n"
"    float4 tc0:TEXCOORD0; float4 tc1:TEXCOORD1; float4 tc2:TEXCOORD2; float4 tc3:TEXCOORD3;\n"
"    float4 tc4:TEXCOORD4; float4 tc5:TEXCOORD5; float4 tc6:TEXCOORD6; float4 tc7:TEXCOORD7;\n"
"};\n"
"float4 main(PSInput input) : SV_TARGET { return input.col0; }\n";

/* The texture units a translated pixel program samples. Every sampling call
 * the decompiler emits names its unit's sampler, rsx_samp[N], whatever the
 * texture's own spelling (rsx_tex[N] or, with a cube unit, rsx_texN); the
 * declaration's rsx_samp[16] is out of range and so not counted. */
static u32 eng_sampled_units(const char* ps)
{
    u32 mask = 0;
    for (const char* q = ps; (q = strstr(q, "rsx_samp[")) != NULL; q += 9) {
        const unsigned long u = strtoul(q + 9, NULL, 10);
        if (u < RSX_BE_MAX_TEXTURES) mask |= 1u << u;
    }
    return mask;
}

/* The pipeline for this draw, built once per distinct key. A negative result
 * is cached too (handle 0), so a program pair that will not translate is not
 * retried on every draw of every frame. `out_tex_used` gets the units the
 * pixel program samples: all of them for the built-in pair, which keeps
 * every enabled unit bound as before. */
/* Up to 16 comma-separated hex hashes from an environment variable. */
static u32 eng_parse_hash_list(const char* name, u64 out[16])
{
    const char* e = getenv(name);
    u32 n = 0;
    while (e && *e && n < 16) {
        char* end;
        const u64 v = strtoull(e, &end, 16);
        if (end == e) break;
        if (v) out[n++] = v;
        if (*end != ',') break;
        e = end + 1;
    }
    return n;
}

/* The per-draw fragment-program debug knobs; nonzero drops the draw.
 *
 * RSX_ENGINE_SKIP_FP=<hex>[,<hex>...] drops every draw through those
 * fragment programs: which pass paints a wrong smear, halo or black band is
 * found by removing passes one at a time.
 *
 * RSX_ENGINE_REGDUMP_FP=<hex>[,<hex>...] prints the non-zero words of the
 * whole RSX register file at the first draw through each of those programs,
 * so the state of a broken pass can be diffed register by register against a
 * working one -- which state it sets that the engine does not honour. */
static int eng_debug_fp(u64 fp_hash, u32 pipeline)
{
    static int init;
    static u64 skip[16], dump[16];
    static u32 n_skip, n_dump, dumped;
    if (!init) {
        init = 1;
        n_skip = eng_parse_hash_list("RSX_ENGINE_SKIP_FP", skip);
        n_dump = eng_parse_hash_list("RSX_ENGINE_REGDUMP_FP", dump);
    }
    for (u32 i = 0; i < n_dump; i++) {
        if (dump[i] != fp_hash || (dumped & (1u << i))) continue;
        dumped |= 1u << i;
        fprintf(stderr, "[rsx regdump] fp %016llx pipe %u frame %u begin\n",
                (unsigned long long)fp_hash, pipeline, g.frames);
        for (u32 r = 0; r < RSX_DSP_NUM_REGS; r++)
            if (g.rsx.regs[r])
                fprintf(stderr, "[rsx regdump] 0x%04X = 0x%08X\n", r * 4u, g.rsx.regs[r]);
        fprintf(stderr, "[rsx regdump] fp %016llx end\n", (unsigned long long)fp_hash);
    }
    for (u32 i = 0; i < n_skip; i++)
        if (skip[i] == fp_hash) return 1;
    return 0;
}

/* User clip planes. NV4097_SET_USER_CLIP_PLANE_CONTROL (0x1478) holds one
 * 4-bit op per plane (bits 0..23, planes 0..5): 0 disabled, 1 ENABLE_LT, 2
 * ENABLE_GE. The vertex program writes the six distances into o[5].yzw and
 * o[6].yzw (o[5].x is fog, o[6].x the point size). As RPCS3 does
 * (fill_user_clip_data + the VP reg_table): GE keeps d >= 0 (factor +1), LT
 * keeps d <= 0 (factor -1), a disabled plane never clips. A planar
 * reflection clips its mirrored scene at the mirror plane this way; ignored,
 * everything behind the plane was drawn into the reflection.
 * Returns the op per plane, two bits each (0 = no plane enabled), the form
 * rsx_vp_apply_user_clip takes. PS3RECOMP_ENG_USER_CLIP=0 ignores the
 * register (the old behaviour). */
static u32 eng_user_clip_key(void)
{
    static int on = -1;
    if (on < 0) { const char* e = getenv("PS3RECOMP_ENG_USER_CLIP"); on = e ? atoi(e) : 1; }
    if (!on) return 0;
    const u32 ctl = rsx_dsp_reg(&g.rsx, 0x1478u);
    u32 key = 0;
    for (u32 p = 0; p < 6; p++) {
        const u32 op = (ctl >> (p * 4u)) & 0xFu;
        if (op == 1u || op == 2u) key |= op << (p * 2u);
    }
    return key;
}

/* A guest fragment program's name for the debug knobs: its structural hash
 * (inline constants excluded) seeded with the FNV offset basis, the value
 * RSX_FP_DEBUG matches in the decompiler. Unlike a backend pipeline handle it
 * does not depend on the order programs are first drawn in, so a program
 * found in one run is named the same in the next. 0 for the built-in one. */
static u64 eng_fp_debug_hash(const u8* fp_uc, u32 fp_size)
{
    if (!fp_uc || !fp_size) return 0;
    if (s_fp_memo_cur >= 0 && s_fp_memo && s_fp_memo[s_fp_memo_cur].size == fp_size)
        return s_fp_memo[s_fp_memo_cur].shash_basis;
    return rsx_fp_structural_hash(fp_uc, fp_size, 1469598103934665603ull);
}

/* The depth-bounds test (SET_DEPTH_BOUNDS_TEST_ENABLE 0x0380, MIN 0x0384,
 * MAX 0x0388) on a backend without one (no set_depth_bounds: Metal). A
 * fragment survives only where the depth ALREADY STORED at its pixel lies in
 * [min, max]; the fragment's own depth plays no part. Deferred renderers
 * bound their light volumes and per-cascade shadow passes with it; ignored,
 * those passes reach every pixel their geometry covers. The fragment program
 * does the test instead: a float copy of the depth buffer, taken before the
 * draw (so a bounded draw that also writes depth is tested against the
 * depth before it, as one draw on the hardware is), goes on a texture unit
 * the program does not sample, and rsx_fp_apply_depth_bounds reads it at the
 * pixel and discards. The bounds go in the float4 after fp_alpha. A bound of
 * [0, 1] is no bound. s_dbz says what eng_pipeline_get, the texture binding
 * and the constants need for the current draw. The modes are below
 * (eng_depth_bounds_mode). */
static struct { u32 unit; u32 copy; float mn, mx; } s_dbz;   /* unit + 1, or 0 */

/* PS3RECOMP_ENG_DEPTH_BOUNDS, for a backend without a depth-bounds test of
 * its own. Each snapshot is a pass of its own on a tile-based GPU: Metal ends
 * the render pass it falls in, stores and reloads every attachment around a
 * resolve pass, so its count is the cost.
 *   0: off. The test is ignored, as before the emulation existed.
 *   1 (the default): exact. A new snapshot whenever depth was written since
 *      the last one, into the same texture where the backend can
 *      (depth_snapshot_into) rather than a new allocation each time.
 *   2: per pass. At most one snapshot per render pass (a run of draws on the
 *      same colour targets and zeta), taken at its first bounded draw: depth
 *      written later in the same pass is not seen by its later bounded
 *      draws. Exact for the usual deferred shape (geometry writes depth,
 *      then bounded lights or material passes that do not), and it bounds
 *      the cost at one pass split per pass.
 * s_dbz_mode is file-level so the GPU test can switch modes in one process. */
static int s_dbz_mode = -1;
static int eng_depth_bounds_mode(void)
{
    if (s_dbz_mode < 0) {
        const char* e = getenv("PS3RECOMP_ENG_DEPTH_BOUNDS");
        const int v = e && *e ? atoi(e) : 1;   /* default: exact */
        s_dbz_mode = v == 0 || v == 2 ? v : 1;
    }
    return s_dbz_mode;
}
static int eng_depth_bounds_on(void) { return eng_depth_bounds_mode() != 0; }

/* The render pass a draw belongs to, for mode 2: its colour targets and zeta.
 * Tracked on every draw (so returning to an earlier target set is a new
 * pass) and restarted at every present. */
static u64 s_dbz_pass_key;
static u32 s_dbz_pass_id;
static void eng_dbz_pass_note(const u32* targets, u32 n_targets, u32 zslot)
{
    u64 k = eng_fnv1a(targets, n_targets * sizeof *targets, 1469598103934665603ull);
    k = eng_fnv1a(&zslot, sizeof zslot, k);
    if (k != s_dbz_pass_key) { s_dbz_pass_key = k; s_dbz_pass_id++; }
}

/* RSX_ENG_DBZ_STATS=1: what the emulation costs, per frame, averaged and
 * printed every 60 frames: draws with the test on, those whose bounds were
 * the whole range (skipped), snapshots taken and reused, and the distinct
 * non-trivial bounds the frames used (up to 8 listed). */
static struct {
    int on; u32 flips, draws, trivial, snaps, reused;
    u32 n_pairs; float pairs[8][2];
} s_dbz_stats = { -1 };
static void eng_dbz_stats_pair(float mn, float mx)
{
    for (u32 i = 0; i < s_dbz_stats.n_pairs; i++)
        if (s_dbz_stats.pairs[i][0] == mn && s_dbz_stats.pairs[i][1] == mx) return;
    if (s_dbz_stats.n_pairs < 8) {
        s_dbz_stats.pairs[s_dbz_stats.n_pairs][0] = mn;
        s_dbz_stats.pairs[s_dbz_stats.n_pairs][1] = mx;
        s_dbz_stats.n_pairs++;
    }
}
static void eng_dbz_stats_frame(void)
{
    if (s_dbz_stats.on < 0) s_dbz_stats.on = getenv("RSX_ENG_DBZ_STATS") ? 1 : 0;
    if (!s_dbz_stats.on || ++s_dbz_stats.flips < 60) return;
    const float n = (float)s_dbz_stats.flips;
    fprintf(stderr, "[rsx engine dbz] per frame over %u frames: bounded draws %.1f, whole-range %.1f, "
            "snapshots %.1f, reused %.1f; bounds seen:", s_dbz_stats.flips,
            s_dbz_stats.draws / n, s_dbz_stats.trivial / n, s_dbz_stats.snaps / n, s_dbz_stats.reused / n);
    for (u32 i = 0; i < s_dbz_stats.n_pairs; i++)
        fprintf(stderr, " [%.4f,%.4f]", s_dbz_stats.pairs[i][0], s_dbz_stats.pairs[i][1]);
    fprintf(stderr, "%s\n", s_dbz_stats.n_pairs == 8 ? " ..." : "");
    s_dbz_stats.flips = s_dbz_stats.draws = s_dbz_stats.trivial = 0;
    s_dbz_stats.snaps = s_dbz_stats.reused = s_dbz_stats.n_pairs = 0;
}

static void eng_depth_bounds_prepare(u32 zslot, const rsx_be_render_state* rs,
                                     const u32* targets, u32 n_targets)
{
    eng_dbz_pass_note(targets, n_targets, zslot);
    s_dbz.unit = 0; s_dbz.copy = 0;
    if (g.be->set_depth_bounds || !g.be->depth_snapshot || !rs->depth_bounds_test ||
        zslot == ENG_INVALID || !eng_depth_bounds_on())
        return;
    float mn, mx;
    { const u32 a = rsx_dsp_reg(&g.rsx, M_DEPTH_BOUNDS_MIN), b = rsx_dsp_reg(&g.rsx, M_DEPTH_BOUNDS_MAX);
      memcpy(&mn, &a, 4); memcpy(&mx, &b, 4); }
    /* Saturated into the depth range, as the hardware does (RPCS3
     * clamp_depth_bounds_value); NaN reads as 0. */
    mn = mn > 0.0f ? (mn < 1.0f ? mn : 1.0f) : 0.0f;
    mx = mx > 0.0f ? (mx < 1.0f ? mx : 1.0f) : 0.0f;
    if (s_dbz_stats.on > 0) s_dbz_stats.draws++;
    if (mn <= 0.0f && mx >= 1.0f) { if (s_dbz_stats.on > 0) s_dbz_stats.trivial++; return; }
    if (s_dbz_stats.on > 0) eng_dbz_stats_pair(mn, mx);
    const u8* vp_uc = NULL; const u8* fp_uc = NULL; u32 vp_instrs = 0, fp_size = 0;
    if (!eng_guest_programs(&vp_uc, &vp_instrs, &fp_uc, &fp_size)) return;
    /* A unit the program neither samples nor has declared as a cube or a
     * volume (rsx_fp_apply_depth_bounds reads it as a Texture2D). */
    const u32 busy = eng_fp_texture_units(fp_uc, fp_size) | eng_cube_mask() | eng_volume_mask();
    int unit = -1;
    for (int u = RSX_BE_MAX_TEXTURES - 1; u >= 0 && unit < 0; u--)
        if (!((busy >> u) & 1u)) unit = u;
    eng_zdepth* z = &g.zdepths[zslot];
    if (unit < 0 || !z->handle) {
        static u32 said;
        if (PS3_LOG_FIRST(said, 4))
            fprintf(stderr, "[rsx engine] depth bounds %.4f..%.4f not applied: %s\n",
                    mn, mx, unit < 0 ? "no free texture unit" : "no depth target");
        return;
    }
    const int same_size = z->dbz_copy && z->dbz_w == z->w && z->dbz_h == z->h;
    const int current = same_size &&
        (z->dbz_serial == z->depth_serial ||
         (eng_depth_bounds_mode() == 2 && z->dbz_pass == s_dbz_pass_id));
    if (!current) {
        if (s_dbz_stats.on > 0) s_dbz_stats.snaps++;
        u32 tex = 0;
        if (same_size && g.be->depth_snapshot_into)   /* reuse the copy's texture */
            tex = g.be->depth_snapshot_into(g.be->user, z->handle, z->dbz_copy);
        if (!tex) tex = g.be->depth_snapshot(g.be->user, z->handle, z->w, z->h);
        if (!tex) return;
        if (z->dbz_copy && z->dbz_copy != tex && g.be->texture_release)
            g.be->texture_release(g.be->user, z->dbz_copy);
        z->dbz_copy = tex; z->dbz_w = z->w; z->dbz_h = z->h;
        z->dbz_serial = z->depth_serial;
        z->dbz_pass = s_dbz_pass_id;
    }
    else if (s_dbz_stats.on > 0) s_dbz_stats.reused++;
    s_dbz.unit = (u32)unit + 1u; s_dbz.copy = z->dbz_copy;
    s_dbz.mn = mn; s_dbz.mx = mx;
}

/* The transform-constant rows a vertex shader can read, from its own source
 * text, as groups of 8 rows (bit g = rows 8g..8g+7): every use of the table is
 * written vp_c[<subscript>], so the rows named by the literal subscripts are
 * all it reads. 0 = the whole table: a computed subscript (relative
 * addressing), a use that is not a subscript, or no use found. The text is
 * what the backend compiles, patches included (user clip planes, the built-in
 * shader), so nothing reads the table behind this scan's back. */
static u64 eng_vs_const_rows(const char* hlsl)
{
    u64 groups = 0;
    for (const char* q = hlsl; (q = strstr(q, "vp_c")) != NULL; q += 4) {
        const char prev = q > hlsl ? q[-1] : ' ';
        const char next = q[4];
        /* part of a longer name (vp_clip..., my_vp_c): another identifier */
        if (prev == '_' || (prev >= '0' && prev <= '9') || (prev >= 'a' && prev <= 'z') || (prev >= 'A' && prev <= 'Z')) continue;
        if (next == '_' || (next >= '0' && next <= '9') || (next >= 'a' && next <= 'z') || (next >= 'A' && next <= 'Z')) continue;
        if (next != '[') return 0;                                   /* the table as a whole */
        if (q - hlsl >= 7 && !memcmp(q - 7, "float4 ", 7)) continue; /* its declaration */
        const char* d = q + 5;
        u32 row = 0, digits = 0;
        while (*d >= '0' && *d <= '9' && digits < 6) { row = row * 10u + (u32)(*d - '0'); d++; digits++; }
        if (!digits || *d != ']' || row >= RSX_DSP_NUM_CONSTANTS) return 0;   /* computed, or outside the table */
        groups |= 1ull << (row >> 3);
    }
    return groups;
}
static u64 s_pipe_vc_groups;   /* of the pipeline eng_pipeline_get last returned */

/* What the pipeline key takes from the sixteen texture units. */
typedef struct {
    u32 cube, vol, shadow_mask, unnorm_mask, gamma_units, expand_units;
    rsx_fp_shadow_desc shadow[RSX_DSP_NUM_TEXTURES];
    u8 gamma_masks[RSX_DSP_NUM_TEXTURES], expand_masks[RSX_DSP_NUM_TEXTURES];
    u32 unnorm_dim[RSX_DSP_NUM_TEXTURES][3];
} eng_pipe_tex;

/* The long way: every unit decoded for each of the five questions, every draw. */
static void eng_pipe_tex_long(int fixed, int diag, u32 sampled_units, const u8* fp_uc, u32 fp_size, eng_pipe_tex* o)
{
    memset(o, 0, sizeof *o);
    o->cube = eng_cube_mask();
    o->vol = eng_volume_mask();
    for (u32 u = 0; u < RSX_DSP_NUM_TEXTURES; u++) {
        if (!(sampled_units & (1u << u))) continue;
        rsx_dsp_texture t;
        eng_get_texture(u, &t);
        rsx_fp_shadow_desc_from_texture(&o->shadow[u], t.format, t.dimension,
            t.cubemap, t.mipmaps, t.filter, t.wrap, t.control0);
        if (o->shadow[u].enabled) o->shadow_mask |= 1u << u;
    }
    if (diag & 4) { memset(o->shadow, 0, sizeof o->shadow); o->shadow_mask = 0; }
    if (!fixed) for (u32 u = 0; u < RSX_DSP_NUM_TEXTURES; ++u) {
        rsx_dsp_texture t; eng_get_texture(u, &t);
        if (t.enabled && !(diag & 1)) o->gamma_masks[u] = rsx_texture_gamma_mask(t.format, t.remap, t.filter, t.wrap);
    }
    o->gamma_units = fixed ? 0 : eng_fp_masked_units(fp_uc, fp_size, o->gamma_masks, 0);
    for (u32 u = 0; u < RSX_DSP_NUM_TEXTURES; ++u)
        if (!(o->gamma_units & (1u << u))) o->gamma_masks[u] = 0;
    /* Texture sign expansion: SET_TEXTURE_ADDRESS's UNSIGNED_REMAP_BIASED
     * asks that every fetch come back re-centred to -1..1. Same rule as
     * gamma: only units the program samples count. */
    if (!fixed) for (u32 u = 0; u < RSX_DSP_NUM_TEXTURES; ++u) {
        rsx_dsp_texture t; eng_get_texture(u, &t);
        if (t.enabled) o->expand_masks[u] = rsx_texture_expand_mask(t.format, t.remap, t.filter, t.wrap);
    }
    o->expand_units = fixed ? 0 : eng_fp_masked_units(fp_uc, fp_size, o->expand_masks, 1);
    for (u32 u = 0; u < RSX_DSP_NUM_TEXTURES; ++u)
        if (!(o->expand_units & (1u << u))) o->expand_masks[u] = 0;
    /* Shadow helpers normalize against the bound resource themselves. Only
     * sampled ordinary UN units need baked dimensions or cache identity. */
    o->unnorm_mask = eng_unnorm_units(o->unnorm_dim) &
        (fixed ? 0xFFFFu : sampled_units) & ~o->shadow_mask;
    for (u32 u = 0; u < RSX_DSP_NUM_TEXTURES; u++)
        if (!(o->unnorm_mask & (1u << u)))
            o->unnorm_dim[u][0] = o->unnorm_dim[u][1] = o->unnorm_dim[u][2] = 0;
}

/* The same answers from one decode of the units per change of a texture
 * register: everything above is a pure function of the sixteen decoded units
 * (and of diag, which never changes), then of this draw's program. */
static void eng_pipe_tex_memo(int fixed, int diag, u32 sampled_units, const u8* fp_uc, u32 fp_size, eng_pipe_tex* o)
{
    static struct {
        u32 gen, cube, vol, shadow_en, unnorm_raw;
        rsx_fp_shadow_desc shadow[RSX_DSP_NUM_TEXTURES];
        u8 gamma[RSX_DSP_NUM_TEXTURES], expand[RSX_DSP_NUM_TEXTURES];
        u32 dim[RSX_DSP_NUM_TEXTURES][3];
    } m;                                        /* gen 0: never filled (s_tex_gen starts at 1) */
    if (m.gen != s_tex_gen) {
        m.cube = eng_cube_mask();
        m.vol = eng_volume_mask();
        m.shadow_en = 0;
        for (u32 u = 0; u < RSX_DSP_NUM_TEXTURES; u++) {
            rsx_dsp_texture t;
            eng_get_texture(u, &t);
            rsx_fp_shadow_desc_from_texture(&m.shadow[u], t.format, t.dimension,
                t.cubemap, t.mipmaps, t.filter, t.wrap, t.control0);
            if (m.shadow[u].enabled) m.shadow_en |= 1u << u;
            m.gamma[u] = (t.enabled && !(diag & 1)) ? rsx_texture_gamma_mask(t.format, t.remap, t.filter, t.wrap) : 0;
            m.expand[u] = t.enabled ? rsx_texture_expand_mask(t.format, t.remap, t.filter, t.wrap) : 0;
        }
        m.unnorm_raw = eng_unnorm_units(m.dim);
        m.gen = s_tex_gen;
    }
    memset(o, 0, sizeof *o);
    o->cube = m.cube;
    o->vol = m.vol;
    if (!(diag & 4)) {
        o->shadow_mask = m.shadow_en & sampled_units;
        for (u32 u = 0; u < RSX_DSP_NUM_TEXTURES; u++)
            if (sampled_units & (1u << u)) o->shadow[u] = m.shadow[u];
    }
    if (!fixed) {
        memcpy(o->gamma_masks, m.gamma, sizeof o->gamma_masks);
        o->gamma_units = eng_fp_masked_units(fp_uc, fp_size, o->gamma_masks, 0);
        memcpy(o->expand_masks, m.expand, sizeof o->expand_masks);
        o->expand_units = eng_fp_masked_units(fp_uc, fp_size, o->expand_masks, 1);
    }
    for (u32 u = 0; u < RSX_DSP_NUM_TEXTURES; ++u) {
        if (!(o->gamma_units & (1u << u))) o->gamma_masks[u] = 0;
        if (!(o->expand_units & (1u << u))) o->expand_masks[u] = 0;
    }
    o->unnorm_mask = m.unnorm_raw & (fixed ? 0xFFFFu : sampled_units) & ~o->shadow_mask;
    for (u32 u = 0; u < RSX_DSP_NUM_TEXTURES; u++)
        if (o->unnorm_mask & (1u << u)) {
            o->unnorm_dim[u][0] = m.dim[u][0]; o->unnorm_dim[u][1] = m.dim[u][1]; o->unnorm_dim[u][2] = m.dim[u][2];
        }
}

/* rsx_vp_uses_branch_bits walks the vertex program: kept while no program word
 * changed and the program starts and ends where it did. */
static int eng_vp_branch_bits_used(const u8* vp_uc, u32 vp_instrs)
{
    static u32 m_gen, m_instrs; static const u8* m_uc; static int m_val, m_ok;
    const int mode = eng_pipe_memo_mode();
    if (!mode) return rsx_vp_uses_branch_bits(vp_uc, vp_instrs * 16u);
    if (m_ok && m_gen == g.rsx.vp_gen && m_uc == vp_uc && m_instrs == vp_instrs) {
        if (mode == 2) eng_pm_check(m_val == rsx_vp_uses_branch_bits(vp_uc, vp_instrs * 16u), "branch bits");
        return m_val;
    }
    m_val = rsx_vp_uses_branch_bits(vp_uc, vp_instrs * 16u);
    m_gen = g.rsx.vp_gen; m_uc = vp_uc; m_instrs = vp_instrs; m_ok = 1;
    return m_val;
}

/* rsx_draw_engine_hash_render_state(rs, seed), kept for the last few (state,
 * seed) pairs: equal fields and an equal seed hash to the same number. */
static u64 eng_rs_hash(const rsx_be_render_state* rs, u64 seed)
{
    enum { N = 8 };
    static struct { rsx_be_render_state rs; u64 seed, hash; int ok; } m[N];
    static u32 last, next;
    const int mode = eng_pipe_memo_mode();
    if (!mode) return rsx_draw_engine_hash_render_state(rs, seed);
    for (u32 k = 0; k < N; k++) {
        const u32 i = (last + k) % N;
        if (!m[i].ok || m[i].seed != seed || memcmp(&m[i].rs, rs, sizeof *rs)) continue;
        last = i;
        if (mode == 2) eng_pm_check(m[i].hash == rsx_draw_engine_hash_render_state(rs, seed), "render-state hash");
        return m[i].hash;
    }
    const u32 i = next++ % N;
    m[i].rs = *rs; m[i].seed = seed; m[i].ok = 1;
    m[i].hash = rsx_draw_engine_hash_render_state(rs, seed);
    last = i;
    return m[i].hash;
}

/* RSX_PIPE_CENSUS=1 (counting only, off when unset): how many draws could have left the pipeline lookup out. A draw counts
 * as "inputs unchanged" when everything eng_pipeline_get reads for the key is what it was at the draw before, by the change
 * counters where there are some (they may move for a value that comes back: "same pipeline all the same" is that gap). */
typedef struct { u32 tex_gen, vp_gen, vp_instrs, fp_size, fp_ctrl, fmt_1fec, prim_0208, vtex, branch, ucp, dbz, aa, sprite, lmask, lstride, rt_fmt, rt_n, fixed; u64 shash; const u8* vp; rsx_be_render_state rs; } eng_pipe_in;
static void eng_pipe_census(const eng_pipe_in* in, u64 key)
{
    static eng_pipe_in last; static u64 last_key, n, same, key_same, cgen_same, all_same, why[8]; static u32 last_cgen;
    const int tex = in->tex_gen == last.tex_gen, vp = in->vp_gen == last.vp_gen && in->vp == last.vp && in->vp_instrs == last.vp_instrs;
    const int fp = in->shash == last.shash && in->fp_size == last.fp_size && in->fixed == last.fixed, rs = !memcmp(&in->rs, &last.rs, sizeof in->rs);
    const int lay = in->lmask == last.lmask && in->lstride == last.lstride;
    const int reg = in->fp_ctrl == last.fp_ctrl && in->fmt_1fec == last.fmt_1fec && in->prim_0208 == last.prim_0208 && in->vtex == last.vtex && in->branch == last.branch &&
                    in->ucp == last.ucp && in->dbz == last.dbz && in->aa == last.aa && in->sprite == last.sprite && in->rt_fmt == last.rt_fmt && in->rt_n == last.rt_n;
    const int ok = tex && vp && fp && rs && lay && reg, ks = key == last_key, cs = g.rsx.constants_gen == last_cgen;
    n++; same += ok; key_same += ks; cgen_same += cs; all_same += ok && cs;
    if (ok && !ks) why[7]++;                      /* must stay 0: an input is missing from the list */
    if (ks && !ok) { why[0] += !tex; why[1] += !vp; why[2] += !fp; why[3] += !rs; why[4] += !lay; why[5] += !reg; }
    if (!tex && vp && fp && rs && lay && reg) why[6]++;
    last = *in; last_key = key; last_cgen = g.rsx.constants_gen;
    if (n == 200000u) {
        fprintf(stderr, "[pipe census] of %llu draws: inputs unchanged %.1f%%, same pipeline as the draw before %.1f%%, vertex constants unchanged %.1f%%, both unchanged %.1f%%; "
                "same pipeline but an input moved: textures %.1f%%, vertex program %.1f%%, fragment program %.1f%%, render state %.1f%%, layout %.1f%%, other registers %.1f%%; "
                "only the textures moved %.1f%%; UNCHANGED BUT ANOTHER PIPELINE %llu\n", (unsigned long long)n, 100.0 * same / n, 100.0 * key_same / n, 100.0 * cgen_same / n, 100.0 * all_same / n,
                100.0 * why[0] / n, 100.0 * why[1] / n, 100.0 * why[2] / n, 100.0 * why[3] / n, 100.0 * why[4] / n, 100.0 * why[5] / n, 100.0 * why[6] / n, (unsigned long long)why[7]);
        n = same = key_same = cgen_same = all_same = 0; memset(why, 0, sizeof why);
    }
}

/* RSX_PIPE_SKIP=1 (off when unset): a draw whose inputs are those of the draw before keeps that draw's pipeline. The game's
 * programs are still looked at and the constants inside the fragment program still collected at every draw; left out are the
 * values taken from the textures, the hashes and the search in the table. =2: decides the same way, then goes the long way
 * all the same, uses that answer and counts differences. RSX_PIPE_SKIP_AB=<s>: on and off in turns. RSX_PIPE_SKIP_PLANT
 * (test, with =2): 1 forgets to look at the textures, 2 at the render state, 3 at the fragment program: must be found. */
static struct {
    int mode, now, plant; double ab, t0;
    int have; eng_pipe_in in; u32 handle, tex_used; int fixed; u64 fp_hash, groups;
    u32 frame; u64 n, skipped, checked, wrong;
} s_pskip = { .mode = -1 };
static int eng_pskip_same(const eng_pipe_in* a, const eng_pipe_in* b)
{
    return (a->tex_gen == b->tex_gen || s_pskip.plant == 1) && a->vp_gen == b->vp_gen && a->vp == b->vp && a->vp_instrs == b->vp_instrs
        && ((a->shash == b->shash && a->fp_size == b->fp_size) || s_pskip.plant == 3) && a->fixed == b->fixed
        && a->fp_ctrl == b->fp_ctrl && a->fmt_1fec == b->fmt_1fec && a->prim_0208 == b->prim_0208 && a->vtex == b->vtex && a->branch == b->branch
        && a->ucp == b->ucp && a->dbz == b->dbz && a->aa == b->aa && a->sprite == b->sprite && a->lmask == b->lmask && a->lstride == b->lstride
        && a->rt_fmt == b->rt_fmt && a->rt_n == b->rt_n && (!memcmp(&a->rs, &b->rs, sizeof a->rs) || s_pskip.plant == 2);
}
static double eng_now_ms(void);
static int eng_pskip_on(void)
{
    if (s_pskip.mode < 0) {
        const char* e = getenv("RSX_PIPE_SKIP"); s_pskip.mode = e ? atoi(e) : 0;
        e = getenv("RSX_PIPE_SKIP_AB"); s_pskip.ab = e ? atof(e) : 0.0;
        e = getenv("RSX_PIPE_SKIP_PLANT"); s_pskip.plant = e && s_pskip.mode == 2 ? atoi(e) : 0;
        s_pskip.now = s_pskip.mode != 0;
        if (s_pskip.mode) fprintf(stderr, "[pipe skip] mode %d%s%s\n", s_pskip.mode, s_pskip.ab > 0.0 ? ", in turns" : "", s_pskip.plant ? ", one input left out on purpose" : "");
    }
    if (s_pskip.mode && s_pskip.ab > 0.0 && s_pskip.frame != g.frames) {
        const double at = eng_now_ms() / 1000.0;
        s_pskip.frame = g.frames; if (s_pskip.t0 == 0.0) s_pskip.t0 = at;
        const int on = !((long long)((at - s_pskip.t0) / s_pskip.ab) & 1);
        if (on != s_pskip.now) { s_pskip.now = on; s_pskip.have = 0; fprintf(stderr, "[pipe-skip-ab] %s\n", on ? "on" : "off"); }
    }
    return s_pskip.now;
}

static u32 eng_pipeline_get(const rsx_vertex_layout_plan* layout,
                            const rsx_be_render_state* rs,
                            rsx_be_format rt_fmt, u32 rt_count, int* out_fixed,
                            u32* out_tex_used, u64* out_fp_hash)
{
    *out_fixed = 1;
    s_pipe_vc_groups = 0;
    *out_tex_used = 0;
    *out_fp_hash = 0;
    const u8* vp_uc = NULL;
    const u8* fp_uc = NULL;
    u32 vp_instrs = 0, fp_size = 0;
    /* No resident program pair means the built-in one; see kEngFixedVS. */
    const int fixed = !eng_guest_programs(&vp_uc, &vp_instrs, &fp_uc, &fp_size);

    /* RSX_ENG_DIAG (diagnostic, default 0): bit0 no texture gamma, bit1 no
     * sRGB output, bit2 no shadow compare -- one A/B at a time. */
    static int diag = -1;
    if (diag < 0) { const char* e = getenv("RSX_ENG_DIAG"); diag = e ? atoi(e) : 0; }
    const u32 fp_ctrl  = rsx_dsp_shader_control(&g.rsx);
    const u32 srgb_output = !fixed && !(diag & 2) && rsx_fp_srgb_output_enabled(
        rsx_dsp_reg(&g.rsx, 0x1FECu), fp_ctrl,
        rsx_dsp_reg(&g.rsx, 0x0208u) & 0x1Fu);
    const u32 vtex_mask = eng_vtex_mask();
    /* BRB/CLB outcomes are baked into the program: the branch bits are
     * identity only for a program that tests them. */
    const int vp_branch_bits_used = !fixed && eng_vp_branch_bits_used(vp_uc, vp_instrs);
    const u32 vp_branch_bits = vp_branch_bits_used ? rsx_dsp_reg(&g.rsx, 0x1FF8u) : 0;
    const u32 ucp = fixed ? 0 : eng_user_clip_key();
    const u32 dbz = fixed ? 0 : s_dbz.unit;   /* eng_depth_bounds_prepare: unit + 1 */

    /* the draw before's answer, if nothing it was made from has moved (RSX_PIPE_SKIP) */
    eng_pipe_in si; int si_ok = 0, si_hit = 0;
    if (eng_pskip_on()) {
        s_pskip.n++;
        if (fixed || (s_fp_memo_cur >= 0 && s_fp_memo && s_fp_memo[s_fp_memo_cur].size == fp_size && s_fp_memo[s_fp_memo_cur].shash_basis)) {
            rsx_dsp_surface ss; rsx_dsp_get_surface(&g.rsx, &ss);
            const u32 sc = !fixed && g.rsx.current_primitive == 1u ? rsx_dsp_reg(&g.rsx, 0x1EE8u) : 0u;
            memset(&si, 0, sizeof si);
            si.tex_gen = s_tex_gen; si.vp_gen = g.rsx.vp_gen; si.vp = vp_uc; si.vp_instrs = vp_instrs; si.fp_size = fp_size; si.fixed = (u32)fixed;
            si.shash = fixed ? 0 : s_fp_memo[s_fp_memo_cur].shash_basis;
            si.fp_ctrl = fp_ctrl; si.fmt_1fec = rsx_dsp_reg(&g.rsx, 0x1FECu); si.prim_0208 = rsx_dsp_reg(&g.rsx, 0x0208u) & 0x1Fu; si.vtex = vtex_mask; si.branch = vp_branch_bits;
            si.ucp = ucp; si.dbz = dbz; si.aa = (ss.aa_sx ? ss.aa_sx : 1u) << 8 | (ss.aa_sy ? ss.aa_sy : 1u); si.sprite = (sc & 1u) ? (sc >> 8) & 0xFFu : 0u;
            si.lmask = layout->mask; si.lstride = layout->stride; si.rt_fmt = (u32)rt_fmt; si.rt_n = rt_count; si.rs = *rs;
            si_ok = 1;
            si_hit = s_pskip.have && eng_pskip_same(&si, &s_pskip.in);
        }
        if (si_hit) s_pskip.skipped++;
        if (s_pskip.n == 200000u) {
            fprintf(stderr, "[pipe skip] of %llu draws: lookup left out %.1f%%; since the start: checked %llu, ANOTHER PIPELINE %llu\n",
                    (unsigned long long)s_pskip.n, 100.0 * (double)s_pskip.skipped / (double)s_pskip.n, (unsigned long long)s_pskip.checked, (unsigned long long)s_pskip.wrong);
            s_pskip.n = s_pskip.skipped = 0;
        }
        if (si_hit && s_pskip.mode != 2) {
            g.fp_constants.count = 0;
            if (!fixed && rsx_fp_collect_constants(fp_uc, fp_size, &g.fp_constants) < 0) return 0;
            *out_fixed = s_pskip.fixed; *out_tex_used = s_pskip.tex_used; *out_fp_hash = s_pskip.fp_hash; s_pipe_vc_groups = s_pskip.groups;
            return s_pskip.handle;
        }
    }

    const u32 sampled_units = fixed ? 0 : eng_fp_texture_units(fp_uc, fp_size);
    eng_pipe_tex pt;
    { const int pm = eng_pipe_memo_mode();
      if (pm) eng_pipe_tex_memo(fixed, diag, sampled_units, fp_uc, fp_size, &pt);
      if (pm != 1) {
          eng_pipe_tex lg;
          eng_pipe_tex_long(fixed, diag, sampled_units, fp_uc, fp_size, &lg);
          if (pm) eng_pm_check(!memcmp(&lg, &pt, sizeof pt), "texture-derived values");
          pt = lg;
      } }
    const u32 cube_mask = pt.cube, vol_mask = pt.vol, shadow_mask = pt.shadow_mask;
    const u32 gamma_units = pt.gamma_units, expand_units = pt.expand_units, unnorm_mask = pt.unnorm_mask;

    g.fp_constants.count = 0;
    if (!fixed && rsx_fp_collect_constants(fp_uc, fp_size, &g.fp_constants) < 0)
        return 0;

    /* An antialiased target is held at its sample grid; WPOS must still count
     * pixels (rsx_fp_apply_wpos_grid). */
    rsx_dsp_surface sf;
    rsx_dsp_get_surface(&g.rsx, &sf);
    const u32 wpos_grid[2] = { sf.aa_sx ? sf.aa_sx : 1u, sf.aa_sy ? sf.aa_sy : 1u };
    const int wpos_scaled = !fixed && (wpos_grid[0] > 1u || wpos_grid[1] > 1u);

    /* Identity: the vertex program's own bytes, the fragment program's
     * STRUCTURE (its inline constants are hoisted into the buffered block, so
     * a constant change must not be a new pipeline), the export-width bit of
     * SHADER_CONTROL, the cube and vertex-texture masks, the input layout,
     * and the structural render state. */
    /* Point sprites: a point draw with NV4097_SET_POINT_SPRITE_CONTROL (0x1EE8)
     * bit 0 set replaces the texture coordinates in bits 8..15 with the
     * position inside the sprite (rsx_fp_apply_point_sprite). Heavenly Sword's
     * particles run with 0x101 (TC0). Without it every pixel of a particle
     * sampled one texel. Pipeline identity, so only for sprite draws. */
    u32 sprite_mask = 0;
    if (!fixed && g.rsx.current_primitive == 1u) {
        const u32 c = rsx_dsp_reg(&g.rsx, 0x1EE8u);
        if (c & 1u) sprite_mask = (c >> 8) & 0xFFu;
    }
    const u64 tk0 = g_rsx_rtime_on ? ENG_PTICKS() : 0;
    u64 key = 1469598103934665603ull;
    if (sprite_mask) {
        const u32 tag = 0x53505200u | sprite_mask;   /* "SPR" + mask */
        key = eng_fnv1a(&tag, sizeof tag, key);
    }
    if (fixed) {
        static const u32 fixed_tag = 0x4E464958u;   /* "XIFN" */
        key = eng_fnv1a(&fixed_tag, sizeof fixed_tag, key);
    } else {
        key = eng_vp_hash(vp_uc, vp_instrs * 16u, key);
        if (vp_branch_bits_used) key = eng_fnv1a(&vp_branch_bits, sizeof vp_branch_bits, key);
        if (s_fp_memo_cur >= 0 && s_fp_memo && s_fp_memo[s_fp_memo_cur].size == fp_size) {
            const u64 sh = s_fp_memo[s_fp_memo_cur].shash_basis;
            if (!sh) return 0;
            key = eng_fnv1a(&sh, sizeof sh, key);
        } else {
            key = rsx_fp_structural_hash(fp_uc, fp_size, key);
            if (!key) return 0;
        }
        const u32 fp_ctrl_key = fp_ctrl & 0x4Eu; /* colour width and fragment depth export */
        key = eng_fnv1a(&fp_ctrl_key, sizeof fp_ctrl_key, key);
        if (srgb_output) key = eng_fnv1a(&srgb_output, sizeof srgb_output, key);
        if (gamma_units) key = eng_fnv1a(pt.gamma_masks, sizeof pt.gamma_masks, key);
        if (expand_units) key = eng_fnv1a(pt.expand_masks, sizeof pt.expand_masks, key);
        key = eng_fnv1a(&cube_mask, sizeof cube_mask, key);
        if (vol_mask) key = eng_fnv1a(&vol_mask, sizeof vol_mask, key);
        if (shadow_mask) {
            key = eng_fnv1a(&shadow_mask, sizeof shadow_mask, key);
            key = eng_fnv1a(pt.shadow, sizeof pt.shadow, key);
        }
        key = eng_fnv1a(&vtex_mask, sizeof vtex_mask, key);
        if (ucp) key = eng_fnv1a(&ucp, sizeof ucp, key);
        if (dbz) { const u32 tag = 0x5A424400u | dbz; key = eng_fnv1a(&tag, sizeof tag, key); }
        key = eng_fnv1a(&unnorm_mask, sizeof unnorm_mask, key);
        if (unnorm_mask) key = eng_fnv1a(pt.unnorm_dim, sizeof pt.unnorm_dim, key);
        if (wpos_scaled) key = eng_fnv1a(wpos_grid, sizeof wpos_grid, key);
    }
    key = eng_fnv1a(&layout->mask, sizeof layout->mask, key);
    key = eng_fnv1a(&layout->stride, sizeof layout->stride, key);
    key = eng_fnv1a(&rt_fmt, sizeof rt_fmt, key);
    /* How many colour attachments the pass will have is pipeline identity:
     * a host API matches the two against each other. */
    key = eng_fnv1a(&rt_count, sizeof rt_count, key);
    const u64 tk1 = g_rsx_rtime_on ? ENG_PTICKS() : 0;
    key = eng_rs_hash(rs, key);
    if (g_rsx_rtime_on) { const u64 tk2 = ENG_PTICKS(); s_rtime_key += tk1 - tk0; s_rtime_rsh += tk2 - tk1; }

    { static int census = -1;
      if (census < 0) { const char* e = getenv("RSX_PIPE_CENSUS"); census = e && *e == '1'; }
      if (census) {
          eng_pipe_in in; memset(&in, 0, sizeof in);
          in.tex_gen = s_tex_gen; in.vp_gen = g.rsx.vp_gen; in.vp = vp_uc; in.vp_instrs = vp_instrs; in.fp_size = fp_size; in.fixed = (u32)fixed;
          in.shash = fixed ? 0 : (s_fp_memo_cur >= 0 && s_fp_memo && s_fp_memo[s_fp_memo_cur].size == fp_size) ? s_fp_memo[s_fp_memo_cur].shash_basis : rsx_fp_structural_hash(fp_uc, fp_size, 1469598103934665603ull);
          in.fp_ctrl = fp_ctrl; in.fmt_1fec = rsx_dsp_reg(&g.rsx, 0x1FECu); in.prim_0208 = rsx_dsp_reg(&g.rsx, 0x0208u) & 0x1Fu; in.vtex = vtex_mask; in.branch = vp_branch_bits;
          in.ucp = ucp; in.dbz = dbz; in.aa = wpos_grid[0] << 8 | wpos_grid[1]; in.sprite = sprite_mask; in.lmask = layout->mask; in.lstride = layout->stride;
          in.rt_fmt = (u32)rt_fmt; in.rt_n = rt_count; in.rs = *rs;
          eng_pipe_census(&in, key);
      } }
    u32 slot = eng_pipeline_slot(key);
    for (; g.pipeline_index[slot]; slot = (slot + 1u) & (ENG_PIPELINE_INDEX - 1u)) {
        const eng_pipeline* p = &g.pipelines[g.pipeline_index[slot] - 1u];
        if (p->key == key) {
            *out_fixed = p->fixed;
            *out_tex_used = p->tex_used;
            *out_fp_hash = p->fp_hash;
            s_pipe_vc_groups = p->vc_groups;
            if (si_hit) {                       /* RSX_PIPE_SKIP=2: is this what the draw before had? */
                s_pskip.checked++;
                if (s_pskip.handle != p->handle || s_pskip.fixed != p->fixed || s_pskip.tex_used != p->tex_used || s_pskip.fp_hash != p->fp_hash || s_pskip.groups != p->vc_groups) s_pskip.wrong++;
            }
            if (si_ok) { s_pskip.in = si; s_pskip.handle = p->handle; s_pskip.fixed = p->fixed; s_pskip.tex_used = p->tex_used; s_pskip.fp_hash = p->fp_hash; s_pskip.groups = p->vc_groups; s_pskip.have = 1; }
            else s_pskip.have = 0;
            return p->handle;
        }
    }
    if (si_hit) { s_pskip.checked++; s_pskip.wrong++; }      /* a new one, where the draw before's would have been taken */
    s_pskip.have = 0;
    if (g.n_pipelines >= ENG_MAX_PIPELINES) return 0;

    u32 handle = 0;
    int vi = 1, fi = 1;
    u32 nconst = 0;
    u32 dbz_bit = 0;
    if (fixed) {
        snprintf(s_vs_hlsl, sizeof s_vs_hlsl, "%s", kEngFixedVS);
        snprintf(s_ps_hlsl, sizeof s_ps_hlsl, "%s", kEngFixedPS);
    } else {
        rsx_vp_set_branch_bits(vp_branch_bits);
        vi = rsx_vp_decompile_compact_ex(vp_uc, vp_instrs * 16u, vtex_mask,
                                         layout->mask, s_vs_hlsl,
                                         sizeof s_vs_hlsl);
        if (vi > 0 && ucp && rsx_vp_apply_user_clip(s_vs_hlsl, sizeof s_vs_hlsl, ucp) < 0) {
            vi = -1;
            static u32 said;
            if (PS3_LOG_FIRST(said, 8))
                fprintf(stderr, "[rsx engine] user clip planes 0x%06X: vertex program text not in the"
                                " decompiler's form, draw skipped\n", rsx_dsp_reg(&g.rsx, 0x1478u));
        }
        fi = rsx_fp_decompile_buffered_shadow_color_expand_vol_ex(fp_uc, fp_size, fp_ctrl, cube_mask, vol_mask,
                shadow_mask ? pt.shadow : NULL, pt.gamma_masks, expand_units ? pt.expand_masks : NULL,
                s_ps_hlsl, sizeof s_ps_hlsl, &nconst);
        if (fi > 0 && nconst != g.fp_constants.count) fi = -1;
        if (fi > 0 && wpos_scaled &&
            rsx_fp_apply_wpos_grid(s_ps_hlsl, sizeof s_ps_hlsl, wpos_grid[0], wpos_grid[1]) < 0)
            fi = -1;
        if (fi > 0 && rsx_fp_apply_unnorm_scale(s_ps_hlsl, sizeof s_ps_hlsl, unnorm_mask,
                                                (const u32 (*)[3])pt.unnorm_dim, cube_mask,
                                                vol_mask) < 0)
            fi = -1;
        if (fi > 0 && sprite_mask &&
            rsx_fp_apply_point_sprite(s_ps_hlsl, sizeof s_ps_hlsl, sprite_mask) < 0)
            fi = -1;
        if (fi > 0 && srgb_output &&
            rsx_fp_apply_srgb_output(s_ps_hlsl, sizeof s_ps_hlsl) < 0)
            fi = -1;
        if (fi > 0 && rs->alpha_test_enable &&
            rsx_fp_apply_alpha_test_buffered(s_ps_hlsl, sizeof s_ps_hlsl,
                                             rs->alpha_func) < 0)
            fi = -1;
        if (fi > 0 && dbz) {
            if (rsx_fp_apply_depth_bounds(s_ps_hlsl, sizeof s_ps_hlsl, dbz - 1u) > 0) {
                dbz_bit = 1u << (dbz - 1u);   /* read with Load: no rsx_samp[] names it */
            } else {
                static u32 said;   /* drawn unbounded rather than dropped */
                if (PS3_LOG_FIRST(said, 8))
                    fprintf(stderr, "[rsx engine] depth bounds not applied to a fragment program"
                                    " (unexpected text)\n");
            }
        }
    }
    if (vi > 0 && fi > 0)
        handle = g.be->pipeline_create(g.be->user, s_vs_hlsl, s_ps_hlsl, rs,
                                       layout, layout->stride, rt_fmt, rt_count);
    const u64 fp_hash = fixed ? 0 : eng_fp_debug_hash(fp_uc, fp_size);
    /* RSX_ENGINE_SHADER_DUMP=<existing dir>: each new pipeline's two programs
     * as <dir>/pipe<handle>.vs.hlsl and .ps.hlsl, the handle being the one
     * RSX_ENGINE_PASS_DUMP's index names, and a guest fragment program's own
     * ucode as .fp.bin with its address and debug hash (the value
     * RSX_FP_DEBUG, RSX_ENGINE_SKIP_FP and RSX_ENGINE_REGDUMP_FP take) in
     * .fp.txt. A failed pipeline is pipe0. */
    {
        const char* dir = getenv("RSX_ENGINE_SHADER_DUMP");
        if (dir && *dir) {
            char path[1024];
            FILE* f;
            snprintf(path, sizeof path, "%s/pipe%u.vs.hlsl", dir, handle);
            if ((f = fopen(path, "w"))) { fputs(s_vs_hlsl, f); fclose(f); }
            snprintf(path, sizeof path, "%s/pipe%u.ps.hlsl", dir, handle);
            if ((f = fopen(path, "w"))) { fputs(s_ps_hlsl, f); fclose(f); }
            if (!fixed && fp_uc && fp_size) {
                u32 fp_loc = 0;
                const u32 fp_off = rsx_dsp_fragment_program(&g.rsx, &fp_loc);
                snprintf(path, sizeof path, "%s/pipe%u.fp.bin", dir, handle);
                if ((f = fopen(path, "wb"))) { fwrite(fp_uc, 1, fp_size, f); fclose(f); }
                snprintf(path, sizeof path, "%s/pipe%u.fp.txt", dir, handle);
                if ((f = fopen(path, "w"))) {
                    fprintf(f, "location %u offset 0x%08X size %u ctrl 0x%08X\n"
                               "fp %016llx\n",
                            fp_loc, fp_off, fp_size, fp_ctrl,
                            (unsigned long long)fp_hash);
                    for (u32 u = 0; u < RSX_DSP_NUM_TEXTURES; u++) {
                        if (!(shadow_mask & (1u << u))) continue;
                        rsx_dsp_texture t; eng_get_texture(u, &t);
                        fprintf(f, "shadow unit %u: enabled %u func %u linear %u unnorm %u |"
                                   " format 0x%02X dim %u mips %u filter 0x%08X address 0x%08X"
                                   " control0 0x%08X %ux%u border 0x%08X\n",
                                u, pt.shadow[u].enabled, pt.shadow[u].func, pt.shadow[u].linear,
                                pt.shadow[u].unnormalized, t.format, t.dimension, t.mipmaps,
                                t.filter, t.wrap, t.control0, t.width, t.height, t.border_color);
                    }
                    fclose(f);
                }
            }
        }
    }
    { static u32 logs = 0; if (PS3_LOG_FIRST(logs, 32))
        fprintf(stderr, "[rsx engine] pipeline %016llx: %s vp %d, fp %d,"
                        " %u constants, fp %016llx -> %s\n",
                (unsigned long long)key, fixed ? "built-in" : "guest",
                vi, fi, nconst, (unsigned long long)fp_hash,
                handle ? "ok" : "FAILED (draw dropped)"); }

    g.pipelines[g.n_pipelines].key = key;
    g.pipelines[g.n_pipelines].fp_hash = fp_hash;
    g.pipelines[g.n_pipelines].handle = handle;
    g.pipelines[g.n_pipelines].fixed = (u8)fixed;
    { const u64 vg = handle ? eng_vs_const_rows(s_vs_hlsl) : 0;
      g.pipelines[g.n_pipelines].vc_groups = vg;
      s_pipe_vc_groups = vg;
      static int say = -1;
      if (say < 0) { const char* e = getenv("VK_CONST_STATS"); say = e && *e == '1'; }
      if (say) { u32 n = 0; for (u32 i = 0; i < 64; i++) n += (u32)((vg >> i) & 1u);
                 fprintf(stderr, "[crows] pipeline %u reads vp_c row groups %016llx (%u rows)%s\n", handle,
                         (unsigned long long)vg, n * 8u, vg ? "" : " = the whole table"); } }
    g.pipelines[g.n_pipelines].tex_used =
        (u16)(fixed ? 0xFFFFu : (eng_sampled_units(s_ps_hlsl) | dbz_bit));
    *out_tex_used = g.pipelines[g.n_pipelines].tex_used;
    *out_fp_hash = fp_hash;
    g.pipeline_index[slot] = (u16)(g.n_pipelines + 1u);
    g.n_pipelines++;
    *out_fixed = fixed;
    return handle;
}

/* ---- draw accumulation --------------------------------------------------- */

static void dc_reset(void)
{
    dc.n_arr = dc.n_idx = dc.n_packets = 0;
    dc.n_refs = dc.n_source_refs = dc.n_verts = dc.n_cuts = 0;
    dc.refs_remapped = 0;
    dc.fetch_ok = 1;
    dc.inl = NULL;
    dc.inl_bytes = 0;
    dc.n_immediate = 0;
}

static int dc_push_ref(u32 vertex_id, u32 base_index)
{
    if (dc.n_refs >= dc.cap_refs) {
        const u32 next = dc.cap_refs ? dc.cap_refs * 2u : 4096u;
        rsx_vertex_ref* r = (rsx_vertex_ref*)realloc(dc.refs,
                                                     (size_t)next * sizeof(*r));
        if (!r) return 0;
        dc.refs = r;
        dc.cap_refs = next;
    }
    dc.refs[dc.n_refs].vertex_id = vertex_id;
    dc.refs[dc.n_refs].base_index = base_index;
    dc.n_refs++;
    return 1;
}

/* Room for `more` references past dc.n_refs, grown as dc_push_ref grows. */
static int dc_reserve_refs(u32 more)
{
    const u64 want = (u64)dc.n_refs + more;
    if (want <= dc.cap_refs) return 1;
    if (want > 0xFFFFFFFFull) return 0;
    u64 next = dc.cap_refs ? dc.cap_refs : 4096u;
    while (next < want) next *= 2u;
    if (next > 0xFFFFFFFFull) next = want;
    rsx_vertex_ref* r = (rsx_vertex_ref*)realloc(dc.refs, (size_t)next * sizeof(*r));
    if (!r) return 0;
    dc.refs = r;
    dc.cap_refs = (u32)next;
    return 1;
}

/* A run of big-endian indices appended as references in one pass: the
 * capacity is reserved up front and the loop works on locals, which the
 * per-index dc_push_ref (reloading dc after every store) could not. A
 * restart sentinel still cuts the strip where it stands. */
static int dc_push_index_run(const u8* run, u32 count, int is_u32, u32 base_index,
                             int restart_en, u32 restart_val)
{
    if (!dc_reserve_refs(count)) return 0;
    rsx_vertex_ref* out = dc.refs;
    u32 n = dc.n_refs;
    if (is_u32) {
        for (u32 i = 0; i < count; i++) {
            const u8* p = run + (size_t)i * 4u;
            const u32 index = ((u32)p[0] << 24) | ((u32)p[1] << 16) | ((u32)p[2] << 8) | p[3];
            if (restart_en && index == restart_val) {
                dc.n_refs = n;
                if (!rsx_restart_cut_push(&dc.cuts, &dc.n_cuts, &dc.cap_cuts, n)) return 0;
                continue;
            }
            out[n].vertex_id = index; out[n].base_index = base_index; n++;
        }
    } else if (!restart_en) {
        for (u32 i = 0; i < count; i++) {
            out[n + i].vertex_id = (u32)((run[2u * i] << 8) | run[2u * i + 1u]);
            out[n + i].base_index = base_index;
        }
        n += count;
    } else {
        for (u32 i = 0; i < count; i++) {
            const u32 index = (u32)((run[2u * i] << 8) | run[2u * i + 1u]);
            if (index == restart_val) {
                dc.n_refs = n;
                if (!rsx_restart_cut_push(&dc.cuts, &dc.n_cuts, &dc.cap_cuts, n)) return 0;
                continue;
            }
            out[n].vertex_id = index; out[n].base_index = base_index; n++;
        }
    }
    dc.n_refs = n;
    return 1;
}

static int dc_reserve_verts(u64 bytes)
{
    if (bytes <= dc.verts_cap) return 1;
    u64 next = dc.verts_cap ? dc.verts_cap : (1u << 20);
    while (next < bytes) next *= 2u;
    u8* v = (u8*)realloc(dc.verts, (size_t)next);
    if (!v) return 0;
    dc.verts = v;
    dc.verts_cap = next;
    return 1;
}

static int dc_reserve_indices(u32 count)
{
    if (count <= g.index_cap) return 1;
    u32 next = g.index_cap ? g.index_cap : 4096u;
    while (next < count) next *= 2u;
    u32* p = (u32*)realloc(g.indices, (size_t)next * sizeof(u32));
    if (!p) return 0;
    g.indices = p;
    g.index_cap = next;
    return 1;
}

/* Turn this group's batches into a reference list, recording a CUT rather
 * than fetching a phantom vertex wherever the restart sentinel appears, then
 * collapse repeated references and fetch each unique vertex once.
 * rsx_live_draw.c's fetch_batches_hoisted (4165-4292). */
static void eng_vstats_draw(const rsx_vertex_layout_plan* layout);
static void dc_fetch(const rsx_vertex_layout_plan* layout, int allow_remap)
{
    if (dc.n_immediate) {
        dc.n_source_refs = dc.n_immediate;
        if (!dc_reserve_verts((u64)dc.n_immediate * layout->stride)) {
            dc.fetch_ok = 0;
            return;
        }
        for (u32 v = 0; v < dc.n_immediate; v++)
            for (u32 slot = 0; slot < layout->count; slot++)
                memcpy(dc.verts + (u64)v * layout->stride + slot * 16u,
                       dc.immediate[v][layout->attrs[slot]], 16u);
        dc.n_verts = dc.n_immediate;
        return;
    }
    for (u32 b = 0; b < dc.n_arr && dc.fetch_ok; b++)
        for (u32 i = 0; i < dc.arr[b].count && dc.fetch_ok; i++)
            if (!dc_push_ref(dc.arr[b].first + i, 0)) dc.fetch_ok = 0;

    if (dc.n_idx && dc.fetch_ok) {
        const u32 base_index = rsx_dsp_vertex_data_base_index(&g.rsx);
        rsx_dsp_index_array ia;
        rsx_dsp_get_index_array(&g.rsx, &ia);
        const u32 esz = ia.is_u32 ? 4u : 2u;
        const int restart_en = rsx_dsp_restart_index_enabled(&g.rsx, ia.is_u32);
        const u32 restart_val = rsx_dsp_restart_index(&g.rsx);
        /* The index array's location field is a DMA selector, not the
         * rsx_dsp location enum: 0 selects local memory. */
        const u32 ia_loc = ia.location ? RSX_LOCATION_MAIN : RSX_LOCATION_LOCAL;

        for (u32 b = 0; b < dc.n_idx && dc.fetch_ok; b++) {
            const u32 first = dc.idx[b].first, count = dc.idx[b].count;
            const u64 start = (u64)ia.offset + (u64)first * esz;
            const u64 bytes = (u64)count * esz;
            const u8* run = NULL;
            if (count && start <= 0xFFFFFFFFull && bytes <= 0xFFFFFFFFull &&
                start + bytes <= 0x100000000ull)
                run = eng_fetch_ptr(NULL, ia_loc, (u32)start, (u32)bytes);
            if (run) {
                if (!dc_push_index_run(run, count, ia.is_u32, base_index, restart_en, restart_val))
                    dc.fetch_ok = 0;
                continue;
            }
            for (u32 i = 0; i < count && dc.fetch_ok; i++) {
                const u8* p = run ? run + (size_t)i * esz
                    : eng_fetch_ptr(NULL, ia_loc, ia.offset + (first + i) * esz, esz);
                if (!p) { dc.fetch_ok = 0; break; }
                const u32 index = ia.is_u32
                    ? (((u32)p[0] << 24) | ((u32)p[1] << 16) | ((u32)p[2] << 8) | p[3])
                    : (u32)((p[0] << 8) | p[1]);
                if (restart_en && index == restart_val) {
                    if (!rsx_restart_cut_push(&dc.cuts, &dc.n_cuts, &dc.cap_cuts,
                                              dc.n_refs))
                        dc.fetch_ok = 0;
                    continue;
                }
                if (!dc_push_ref(index, base_index)) dc.fetch_ok = 0;
            }
        }
    }
    if (!dc.fetch_ok) return;

    dc.n_source_refs = dc.n_refs;
    /* Only a topology this engine rebuilds through an index buffer may share
     * repeated references. A line strip or a point list is drawn in the order
     * it arrived, so collapsing duplicates would reorder it. */
    /* Array draws reference first, first+1, ...: nothing to share, so the
     * dedupe (a hash per reference) is skipped for them. It only ever merges
     * duplicates, never changes what is drawn. */
    if (allow_remap && dc.n_refs > 1 && dc.n_idx > 0) {
        u32 unique = dc.n_refs;
        if (rsx_vertex_remap_build(&dc.ref_remap, dc.refs, dc.n_refs, &unique)) {
            dc.refs_remapped = unique < dc.n_refs;
            dc.n_refs = unique;
        }
    }

    dc.layout = *layout;
    rsx_vertex_fetch_plan_init(&dc.fetch_plan, &g.rsx, layout, eng_fetch_ptr, NULL);
    rsx_vertex_fetch_plan_set_inline(&dc.fetch_plan, &g.rsx, dc.inl, dc.inl_bytes);
    rsx_vertex_fetch_plan_prepare(&dc.fetch_plan, dc.refs, dc.n_refs);
    eng_vstats_draw(layout);
    if (!dc_reserve_verts((u64)dc.n_refs * layout->stride)) {
        dc.fetch_ok = 0;
        return;
    }
    if (!rsx_vertex_fetch_many(&dc.fetch_plan, dc.refs, dc.n_refs,
                               layout->stride ? dc.verts : NULL)) {
        dc.fetch_ok = 0;
        return;
    }
    dc.n_verts = dc.n_refs;
}

/* ---- sink ---------------------------------------------------------------- */

/* RSX_ENG_VCACHE_STATS=1 (diagnostic): how many draws feed the same vertex
 * bytes as last frame -- what a converted-vertex cache could skip. Per draw:
 * a key from where it reads (layout, attribute offsets/strides, ref count)
 * and a content hash of the bytes it reads plus its reference list. Each 300
 * frames: draws whose key was seen with the same content (static), with
 * different content (rewritten, e.g. SPU skinning), or not seen (new). */
static struct {
    int on;
    u64 key[1u << 16], val[1u << 16];
    u32 frame[1u << 16];
    u64 n_static, n_dyn, n_new, refs_static, refs_dyn, refs_new;
    u32 last_frame_print;
} *s_vs;
static u64 eng_vs_mix(u64 h, u64 v) { h ^= v + 0x9E3779B97F4A7C15ull + (h << 6) + (h >> 2); return h * 0xff51afd7ed558ccdull; }
static u64 eng_vs_bytes(u64 h, const u8* p, u64 n)
{
    u64 i = 0;
    for (; i + 8 <= n; i += 8) { u64 v; memcpy(&v, p + i, 8); h = (h ^ v) * 0x100000001B3ull; h ^= h >> 29; }
    for (; i < n; i++) h = (h ^ p[i]) * 0x100000001B3ull;
    return h;
}
static void eng_vstats_draw(const rsx_vertex_layout_plan* layout)
{
    static int init;
    if (!init) {
        init = 1;
        const char* e = getenv("RSX_ENG_VCACHE_STATS");
        if (e && *e == '1') { s_vs = calloc(1, sizeof *s_vs); if (s_vs) s_vs->on = 1; }
    }
    if (!s_vs || !s_vs->on) return;
    const rsx_vertex_fetch_plan* fp = &dc.fetch_plan;
    u64 key = eng_vs_mix(0, dc.n_refs);
    u64 val = eng_vs_bytes(0, (const u8*)dc.refs, (u64)dc.n_refs * sizeof(*dc.refs));
    for (u32 slot = 0; slot < layout->count; slot++) {
        const rsx_vertex_fetch_attr* f = &fp->attr[layout->attrs[slot]];
        key = eng_vs_mix(key, ((u64)f->desc.location << 40) ^ ((u64)f->desc.offset << 8) ^ f->desc.type);
        key = eng_vs_mix(key, ((u64)f->stride << 32) | f->desc.size);
        if (f->stable_base && f->stable_last >= f->stable_first) {
            const u64 bytes = (u64)(f->stable_last - f->stable_first) * f->stride + f->elem_size;
            val = eng_vs_bytes(val, f->stable_base, bytes);
        }
    }
    key = eng_vs_mix(key, dc.inl_bytes);
    if (dc.inl_bytes && dc.inl) val = eng_vs_bytes(val, (const u8*)dc.inl, dc.inl_bytes);
    u32 slot = (u32)(key >> 48);
    for (u32 probe = 0; probe < 8; probe++, slot = (slot + 1u) & 0xFFFFu) {
        if (s_vs->key[slot] == key || s_vs->frame[slot] + 2u < g.frames || !s_vs->key[slot]) break;
    }
    if (s_vs->key[slot] == key && s_vs->frame[slot] + 2u >= g.frames) {
        if (s_vs->val[slot] == val) { s_vs->n_static++; s_vs->refs_static += dc.n_refs; }
        else                        { s_vs->n_dyn++;    s_vs->refs_dyn += dc.n_refs; }
    } else { s_vs->n_new++; s_vs->refs_new += dc.n_refs; }
    s_vs->key[slot] = key; s_vs->val[slot] = val; s_vs->frame[slot] = g.frames;
    if (g.frames >= s_vs->last_frame_print + 300u) {
        s_vs->last_frame_print = g.frames;
        const double d = (double)(s_vs->n_static + s_vs->n_dyn + s_vs->n_new);
        const double r = (double)(s_vs->refs_static + s_vs->refs_dyn + s_vs->refs_new);
        if (d > 0)
            fprintf(stderr, "[vcache stats] frame %u: %.0f draws: static %.1f%% (verts %.1f%%), "
                    "rewritten %.1f%% (verts %.1f%%), new %.1f%%; %.0f verts/draw\n",
                    g.frames, d, 100.0 * s_vs->n_static / d, r ? 100.0 * s_vs->refs_static / r : 0,
                    100.0 * s_vs->n_dyn / d, r ? 100.0 * s_vs->refs_dyn / r : 0,
                    100.0 * s_vs->n_new / d, d ? r / d : 0);
        s_vs->n_static = s_vs->n_dyn = s_vs->n_new = 0;
        s_vs->refs_static = s_vs->refs_dyn = s_vs->refs_new = 0;
    }
}

/* ---- converted-vertex cache ----------------------------------------------
 * PS3RECOMP_ENG_VCACHE=1. Converting a draw's vertices (index read, dedupe,
 * per-attribute decode to float4, topology index rewrite) was ~45% of the RSX
 * thread, and ~98% of draws convert exactly the same bytes as the frame
 * before (RSX_ENG_VCACHE_STATS: Heavenly Sword's army battle 97.5%, Chapter
 * 1-1 95% -- skinning happens in the vertex program, the buffers stay put).
 * An entry is keyed by everything that shapes the converted output -- the
 * primitive, the vertex layout, each attribute's format/stride/address/
 * default, the base offset and divider, the draw ranges, the index array
 * state and the raw index bytes -- and records the guest ranges the
 * conversion read with a hash of their contents. A draw reuses the entry only
 * if the key matches AND those ranges still hash the same: any change to the
 * bytes misses and converts afresh. Not cached: immediate-mode and inline
 * draws, and draws with an attribute that could not be mapped as one range.
 * =2 verify: every hit also converts and compares byte for byte, counting
 * mismatches ([vcache] lines) -- the proof the cache changes nothing. */
#define ENG_VC_SLOTS 16384u
typedef struct {
    u64 key, key2, content;
    u32 used_frame;
    u32 n_ranges;
    struct { u32 loc, off, bytes; } r[RSX_DSP_NUM_VERTEX_ATTR];
    u8* verts; u32 vbytes, n_verts;
    u32* indices; u32 n_draw; int indexed;
    /* the same data in the backend's resident geometry (geom_alloc), drawn
     * from there on a hit -- nothing uploaded */
    int geo; u32 vgeo, igeo;
    int valid;   /* in use (a resident entry keeps no host copy: verts is NULL) */
    u32 used_tick;                      /* the lookup that last used it (s_vcw.tick): which of a set is the oldest */
    u32 asked;                          /* outside the pool: geom_freed when it last asked for room (PS3RECOMP_ENG_VC_RETRY) */
    const void *vptr, *iptr;            /* the resident copy as the CPU sees it (PS3RECOMP_ENG_VC_CHECK reads it back) */
} eng_vc_entry;
static struct {
    int mode;                 /* 0 off, 1 on, 2 verify */
    eng_vc_entry* e;
    u64 bytes, budget;
    u64 hits, misses, uncacheable, stale, mism;
    u64 hashed_idx, hashed_vtx;   /* bytes hashed for keys / content checks */
    u32 print_frame;
    u32 sweep_frame;          /* last over-budget sweep (eng_vc_store) */
} s_vc;

/* PS3RECOMP_ENG_VC_WAYS=1 | 2 | 4 (default 1, the table as it always was): how many places a draw's entry may take.
 * With one place, two draws whose keys land on the same slot throw each other out every frame and are converted afresh
 * every frame, although nothing changed. The table keeps its size: place w of a key is its old slot with the top two
 * index bits varied, so the old slot is always one of the places and both ways of looking work on the same table (that
 * is what lets RSX_VCW_AB=<seconds> take turns inside one run: "[vcways-ab] on|off").
 * A full set gives up its least recently used entry. Old entries used to leave the table by being thrown out; with more
 * places they would stay and fill the memory, so a set drops what nobody drew for PS3RECOMP_ENG_VC_AGE frames
 * (default 120, as in the over-budget sweep; 0 = never) whenever something is stored in it.
 * An entry is only ever used when key, index hash and content hash match, exactly as before: the number of places
 * decides what is found, never what is right.
 * s_vcw.tag holds 32 bits of each entry's key, the places of a set side by side (one cache line): the entries, 280
 * bytes each, are touched only when they match.
 * PS3RECOMP_ENG_VC_CHECK=N: every Nth hit (1: every one) is converted too and compared with the bytes the GPU will read (the resident
 * copy), and then drawn from there. RSX_VCW_STATS=1: one "[vcways]" line a second (also with RSX_VCW_AB).
 * PS3RECOMP_ENG_VC_RETRY=<MB> (default 0 = off; needs PS3RECOMP_VK_GEO_PACK=1): an entry that found no room in the pool is
 * copied to the GPU at every draw for as long as it lives. With this it asks again when it is drawn, but only if the pool
 * got something back since it last asked, and at most <MB> move in a frame (one larger entry may move alone). The frame
 * it moves in copies no more than before: into the pool once instead of into the ring. Same bytes, other place; with
 * PS3RECOMP_ENG_VC_CHECK every move is converted afresh and compared. RSX_VCW_RETRY_AB=<s>: in turns, "[vcretry-ab] on|off"
 * (what moved in stays in during "off"). */
#define ENG_VC_WAY_SHIFT 12u                         /* ENG_VC_SLOTS / 4 sets */
#define ENG_VC_SET_MASK  ((1u << ENG_VC_WAY_SHIFT) - 1u)
static struct {
    int max, now;             /* places asked for, places in this turn */
    int check, stats, ab, turn;
    u32 age, tick;
    u32* tag;                 /* [set * 4 + place], 0 = free; NULL with one place and no turns */
    int why;                  /* the last lookup: 0 hit, 1 not held, 2 other index bytes, 3 other vertex bytes */
    long long sec; u32 frame0;
    u32 live;                 /* entries in use */
    int retry, retry_ab, retry_turn; u32 retry_max;           /* asking again: on in this turn; seconds a turn; bytes a frame */
    u32 mv_frame, mv_tick; u64 mv_bytes;                      /* the frame bytes were last moved in and how many; the lookup that moved last */
    u64 moved, moved_bytes, moved_most, asked, noroom, limited;     /* a second: for the line */
    u32 out; u64 out_bytes;   /* of them outside the pool: held in ordinary memory, copied to the GPU at every draw */
    u64 keyed, conv[4], conv_verts, pushed, aged, twins, copied, copied_bytes, nopool, checked;
} s_vcw = { .max = 1, .now = 1, .turn = -1 };
static u32 eng_vcw_tag(u64 k1) { const u32 t = (u32)k1; return t ? t : 1u; }
static u32 eng_vcw_pos(u32 i) { return (i & ENG_VC_SET_MASK) * 4u + (i >> ENG_VC_WAY_SHIFT); }

/* RSX_VCW_BACK=1 (a counter, changes nothing): what the age limit costs. Every entry it drops is remembered (key, content, last use,
 * bytes). When the draw comes back, the frames since its last use go into a histogram, split into "same bytes as then" (a longer limit
 * would have saved the conversion) and "other bytes" (it would not). Once a second also: the bytes a limit of 300, 600, 1800 frames
 * or none would be holding on top (an upper bound: with more entries a set can run full and give up its oldest). */
#define ENG_VCB_N 131072u                            /* remembered at once; a full table stops remembering and says so */
#define ENG_VCB_H 7u
static const u32 s_vcb_lim[ENG_VCB_H] = { 180u, 300u, 600u, 1200u, 1800u, 3600u, 0xFFFFFFFFu };
typedef struct { u64 k1, k2, content; u32 used, bytes, next; } eng_vcb_t;
static struct { int on; u32 *head, freel, live; eng_vcb_t* g; u64 dropped, dropped_bytes, same[ENG_VCB_H], other[ENG_VCB_H], full; } s_vcb;
static void eng_vcb_init(void)
{
    s_vcb.head = (u32*)calloc(ENG_VCB_N, sizeof *s_vcb.head);
    s_vcb.g = (eng_vcb_t*)calloc(ENG_VCB_N, sizeof *s_vcb.g);
    if (!s_vcb.head || !s_vcb.g) return;
    for (u32 i = 1; i < ENG_VCB_N; i++) s_vcb.g[i].next = i + 1u < ENG_VCB_N ? i + 1u : 0u;      /* 0 = end; place 0 is never used */
    s_vcb.freel = 1; s_vcb.on = 1;
}
static void eng_vcb_drop(u64 k1, u64 k2, u64 content, u32 used, u64 bytes)
{
    s_vcb.dropped++; s_vcb.dropped_bytes += bytes;
    const u32 i = s_vcb.freel; u32* h = &s_vcb.head[(u32)(k1 >> 40) & (ENG_VCB_N - 1u)];
    if (!i) { s_vcb.full++; return; }
    s_vcb.freel = s_vcb.g[i].next;
    s_vcb.g[i] = (eng_vcb_t){ .k1 = k1, .k2 = k2, .content = content, .used = used, .bytes = (u32)bytes, .next = *h };
    *h = i; s_vcb.live++;
}
static void eng_vcb_back(u64 k1, u64 k2, u64 content, u32 frame)
{
    for (u32* l = &s_vcb.head[(u32)(k1 >> 40) & (ENG_VCB_N - 1u)]; *l; l = &s_vcb.g[*l].next) {
        const u32 i = *l; eng_vcb_t* b = &s_vcb.g[i];
        if (b->k1 != k1) continue;
        u32 c = 0; while (c + 1u < ENG_VCB_H && frame - b->used > s_vcb_lim[c]) c++;
        if (b->k2 == k2 && b->content == content) s_vcb.same[c]++; else s_vcb.other[c]++;
        *l = b->next; b->next = s_vcb.freel; s_vcb.freel = i; s_vcb.live--;
        return;
    }
}
static void eng_vcb_line(u32 frame, u32 frames)
{
    double mb[4] = { 0, 0, 0, 0 }; u32 n[4] = { 0, 0, 0, 0 }; const u32 lim[4] = { 300u, 600u, 1800u, 0xFFFFFFFFu };
    for (u32 h = 0; h < ENG_VCB_N; h++)
        for (u32 i = s_vcb.head[h]; i; i = s_vcb.g[i].next)
            for (u32 k = 0; k < 4u; k++) if (frame - s_vcb.g[i].used <= lim[k]) { mb[k] += s_vcb.g[i].bytes / 1048576.0; n[k]++; }
    fprintf(stderr, "[vcways-back] %u frames: dropped %llu (%.1f MB); came back after up to 180/300/600/1200/1800/3600/more frames, same bytes "
                    "%llu/%llu/%llu/%llu/%llu/%llu/%llu, other bytes %llu/%llu/%llu/%llu/%llu/%llu/%llu; a limit of 300/600/1800/none would hold on top "
                    "%u/%u/%u/%u entries %.0f/%.0f/%.0f/%.0f MB; not remembered %llu\n", frames, (unsigned long long)s_vcb.dropped, (double)s_vcb.dropped_bytes / 1048576.0,
            (unsigned long long)s_vcb.same[0], (unsigned long long)s_vcb.same[1], (unsigned long long)s_vcb.same[2], (unsigned long long)s_vcb.same[3],
            (unsigned long long)s_vcb.same[4], (unsigned long long)s_vcb.same[5], (unsigned long long)s_vcb.same[6],
            (unsigned long long)s_vcb.other[0], (unsigned long long)s_vcb.other[1], (unsigned long long)s_vcb.other[2], (unsigned long long)s_vcb.other[3],
            (unsigned long long)s_vcb.other[4], (unsigned long long)s_vcb.other[5], (unsigned long long)s_vcb.other[6],
            n[0], n[1], n[2], n[3], mb[0], mb[1], mb[2], mb[3], (unsigned long long)s_vcb.full);
    s_vcb.dropped = s_vcb.dropped_bytes = s_vcb.full = 0;
    memset(s_vcb.same, 0, sizeof s_vcb.same); memset(s_vcb.other, 0, sizeof s_vcb.other);
}

/* 64-bit content hash in four independent multiply lanes: the CPU runs the
 * lanes' multiplies in parallel, ~4x the bytes per cycle of one chain. Every
 * byte still reaches the result through a full 64-bit multiply-xorshift. */
#if defined(__GNUC__) || defined(__clang__)
#define ENG_NOINLINE __attribute__((noinline))
#else
#define ENG_NOINLINE
#endif
static ENG_NOINLINE u64 eng_vc_hash(u64 h, const u8* p, u64 n)
{
    const u64 K = 0x9E3779B97F4A7C15ull;
    u64 a = h, b = h ^ 0x6A09E667F3BCC909ull, c = h ^ 0xBB67AE8584CAA73Bull,
        d = h ^ 0x3C6EF372FE94F82Bull;
    u64 i = 0;
    for (; i + 32 <= n; i += 32) {
        u64 v0, v1, v2, v3;
        memcpy(&v0, p + i, 8); memcpy(&v1, p + i + 8, 8);
        memcpy(&v2, p + i + 16, 8); memcpy(&v3, p + i + 24, 8);
        a = (a ^ v0) * K; b = (b ^ v1) * K; c = (c ^ v2) * K; d = (d ^ v3) * K;
        a ^= a >> 29; b ^= b >> 29; c ^= c >> 29; d ^= d >> 29;
    }
    for (; i + 8 <= n; i += 8) {
        u64 v; memcpy(&v, p + i, 8);
        a = (a ^ v) * K; a ^= a >> 29;
    }
    for (; i < n; i++) { a = (a ^ p[i]) * 0x100000001B3ull; a ^= a >> 29; }
    u64 r = a;
    r = (r ^ (b * 0xC2B2AE3D27D4EB4Full)) * K; r ^= r >> 31;
    r = (r ^ (c * 0x165667B19E3779F9ull)) * K; r ^= r >> 31;
    r = (r ^ (d * 0x27D4EB2F165667C5ull)) * K; r ^= r >> 31;
    return r ^ (n * 0xff51afd7ed558ccdull);
}
/* The content hash of one guest range, reused while g_rsx_sync_epoch has not
 * moved (see cellGcmSys.c): thousands of draws of an army read the same few
 * vertex and index buffers, and hashed them again for every soldier.
 * PS3RECOMP_ENG_RANGE_MEMO=0: hash every time. */
/* 65536 slots (it was 4096): an army frame asks for about 5000 different
 * ranges, and half of them were hashed only because another range had taken
 * their slot. */
#define ENG_RANGE_MEMO 65536u
static struct {
    u64 key; u32 bytes, epoch; u64 hash; u32 frame;
    u32 ea;         /* the guest address the hash was read at */
    u32 stable;     /* frames in a row a new hash equalled the old one */
    u32 wframe;     /* software watch: the frame it was armed in, ENG_RW_TRUSTED once it is believed */
    u64 wepoch;     /* the range's write watch (vm_watch or vm_swatch), 0 = none */
} s_range_memo[ENG_RANGE_MEMO];

/* RSX_RFIX_AB=<secs> (measurement): PS3RECOMP_ENG_RANGE_WATCH and VK_CONST_ROWS
 * on and off together in turns of <secs> seconds, "[rfix] on|off" in the log, so
 * one session's render-thread time splits by state. Both are exact, so a switch
 * changes nothing on screen. The clock is read once a frame. Watches stay armed
 * through an off turn (their hashes are simply computed again).
 * RSX_RFIX_AB_WATCH_ONLY=1: the turns switch the range watch alone; the
 * constant rows and the memo's slot count stay as they are set. */
int g_rsx_rfix_off;
int g_rsx_rfix_watch_only;
/* The range memo's slot count in use (a power of two up to ENG_RANGE_MEMO):
 * PS3RECOMP_ENG_RANGE_MEMO_SLOTS, default all of it. An off turn of RSX_RFIX_AB
 * uses 4096, the table as it was before the watch, so "off" is the old path in
 * full; RSX_RFIX_AB_SLOTS=<n> gives every second on turn n slots instead (the
 * table is 48 bytes a slot: 3 MB at 65536, more than a small cache holds).
 * A slot count may change at any time: an entry is only ever believed after
 * its key, size and address are compared. */
static u32 s_memo_mask = ENG_RANGE_MEMO - 1u;
static u32 eng_memo_slots(const char* name, u32 dflt)
{
    const char* e = getenv(name);
    u32 n = e ? (u32)strtoul(e, NULL, 10) : 0;
    if (n < 256u || n > ENG_RANGE_MEMO || (n & (n - 1u))) n = dflt;
    return n;
}
/* RSX_RFIX_TIME=1 (measurement): the render thread's time in the two pieces of
 * work the fixes touch, by the time-stamp counter, "[rtime]" once a second:
 * range lookups (memo and watch), hashing, and the constant copy. */
int g_rsx_rtime_on;
u64 g_rsx_rtime_const;                  /* ticks, added by the backend */
static u64 s_rtime_range, s_rtime_hash;
#if defined(__x86_64__) || defined(_M_X64)
#  if defined(_MSC_VER)
#    include <intrin.h>
#  else
#    include <x86intrin.h>
#  endif
#  define ENG_TICKS() ((u64)__rdtsc())
#else
#  define ENG_TICKS() ((u64)0)
#endif
static double eng_now_ms(void)
{
    struct timespec ts;
#if defined(_WIN32)
    timespec_get(&ts, TIME_UTC);
#else
    clock_gettime(CLOCK_MONOTONIC, &ts);
#endif
    return (double)ts.tv_sec * 1000.0 + (double)ts.tv_nsec / 1e6;
}
static void eng_rfix_tick(void)
{
    static int secs = -1, last = -1;
    static u32 slots_on, slots_alt;
    static time_t t_sec;
    static u64 t_ticks; static double t_ms; static u32 t_frames;
    if (secs < 0) {
        const char* e = getenv("RSX_RFIX_AB"); secs = e ? atoi(e) : 0; if (secs < 0) secs = 0;
        slots_on = eng_memo_slots("PS3RECOMP_ENG_RANGE_MEMO_SLOTS", ENG_RANGE_MEMO);
        slots_alt = eng_memo_slots("RSX_RFIX_AB_SLOTS", slots_on);
        s_memo_mask = slots_on - 1u;
        e = getenv("RSX_RFIX_TIME"); g_rsx_rtime_on = e && *e == '1';
        e = getenv("RSX_RFIX_AB_WATCH_ONLY"); g_rsx_rfix_watch_only = e && *e == '1';
        t_sec = time(NULL); t_ticks = ENG_TICKS(); t_ms = eng_now_ms();
    }
    if (!secs && !g_rsx_rtime_on) return;
    const time_t now = time(NULL);
    if (g_rsx_rtime_on) {
        t_frames++;
        if (now != t_sec) {
            const u64 tk = ENG_TICKS(); const double ms = eng_now_ms();
            const double per_ms = ms > t_ms ? (double)(tk - t_ticks) / (ms - t_ms) : 0.0;
            if (per_ms > 0.0 && t_frames)
                fprintf(stderr, "[rtime] range lookups %.2f ms + hashing %.2f ms + constants %.2f ms a frame (%u frames)\n",
                        (double)(s_rtime_range - s_rtime_hash) / per_ms / t_frames, (double)s_rtime_hash / per_ms / t_frames,
                        (double)g_rsx_rtime_const / per_ms / t_frames, t_frames);
            if (per_ms > 0.0 && t_frames)
                fprintf(stderr, "[rtime] pipeline lookup %.2f ms a frame (of it: key hashing %.2f, render-state hash %.2f); "
                        "program lookup %.2f ms a frame\n",
                        (double)s_rtime_pipe / per_ms / t_frames, (double)s_rtime_key / per_ms / t_frames,
                        (double)s_rtime_rsh / per_ms / t_frames, (double)s_rtime_progs / per_ms / t_frames);
            s_rtime_pipe = s_rtime_progs = s_rtime_key = s_rtime_rsh = 0;
            s_rtime_range = s_rtime_hash = 0; g_rsx_rtime_const = 0; t_frames = 0;
            t_sec = now; t_ticks = tk; t_ms = ms;
        }
    }
    if (!secs) return;
    const int w = (int)(((long long)now / secs) & 3);       /* on, off, on (other slot count), off */
    if (w != last) {
        last = w; g_rsx_rfix_off = w & 1;
        const u32 slots = g_rsx_rfix_watch_only ? slots_on : (w & 1) ? 4096u : w == 2 ? slots_alt : slots_on;
        s_memo_mask = slots - 1u;
        if (w & 1) fprintf(stderr, "[rfix] off\n");
        else fprintf(stderr, "[rfix] on (%u slots)\n", slots);
    }
}

/* Two cuts that change nothing on screen, each with its own turns (flight 218):
 * PS3RECOMP_ENG_VC_AHEAD=1: while a draw is looked up, the cache entry and the range slots of the draw that followed it last time are
 *   fetched into the cache (s_vc_succ below). Only a hint to the CPU: a wrong guess costs one fetch.
 * PS3RECOMP_ENG_CHECK_EVERY=<16..65536, a power of two>: how many skipped hashes of the write watch (geometry and textures, their mode 3)
 *   go by between two that are checked against the bytes; default 16.
 * .._AHEAD_AB=<secs>, .._CHECK_EVERY_AB=<secs>: that one off and on in turns ("[vc-ahead] on|off", "[check-every] <n>"). With 5 and 10
 *   seconds every combination comes round in 20 s. */
static int s_vc_ahead;
static void eng_rcuts_tick(void)
{
    static int ab_a = -1, ab_c, want_a, last_a = -1, last_c = -1;
    static u32 want_c;
    if (ab_a < 0) {
        const char* e = getenv("PS3RECOMP_ENG_VC_AHEAD_AB"); ab_a = e ? atoi(e) : 0; if (ab_a < 0) ab_a = 0;
        e = getenv("PS3RECOMP_ENG_CHECK_EVERY_AB"); ab_c = e ? atoi(e) : 0; if (ab_c < 0) ab_c = 0;
        e = getenv("PS3RECOMP_ENG_VC_AHEAD"); want_a = (e && *e == '1') || ab_a;
        e = getenv("PS3RECOMP_ENG_CHECK_EVERY"); want_c = e ? (u32)strtoul(e, NULL, 10) : ab_c ? 256u : 16u;
        if (want_c < 16u || want_c > 65536u || (want_c & (want_c - 1u))) want_c = 16u;
        s_vc_ahead = want_a; s_check_mask = want_c - 1u;
        if (want_a || want_c != 16u) fprintf(stderr, "[rcuts] next draw's cache entry ahead: %d (turns of %d s), watch checks 1 in %u (turns of %d s)\n", want_a, ab_a, want_c, ab_c);
    }
    if (!ab_a && !ab_c) return;
    const long long now = (long long)time(NULL);
    if (ab_a) { const int w = (int)((now / ab_a) & 1); if (w != last_a) { last_a = w; s_vc_ahead = w; fprintf(stderr, "[vc-ahead] %s\n", w ? "on" : "off"); } }
    if (ab_c) { const int w = (int)((now / ab_c) & 1); if (w != last_c) { last_c = w; s_check_mask = w ? want_c - 1u : 15u; fprintf(stderr, "[check-every] %u\n", s_check_mask + 1u); } }
}

static void eng_plain_frame(void);      /* RSX_PLAIN_RUN / RSX_UPLOAD_ROWS, below */
static void eng_tex_once_frame(void);   /* PS3RECOMP_ENG_TEX_ONCE: turns and the report, below */
static void eng_shadow_init(void);

/* PS3RECOMP_ENG_RANGE_WATCH=1 (0 = off, the default; 2 = on, and every hash it
 * would skip is computed anyway and compared; 3 = on, and every 16th is):
 * geometry that has not been written is not read again.
 *
 * The memo above forgets every range whenever the guest and the RSX
 * synchronise, several times a frame, because from then on the guest may have
 * rewritten anything. Most of what an army scene draws is never rewritten: the
 * same vertex and index buffers, hashed again after every sync point of every
 * frame only to find the bytes they held before. The SDK's guest write watch
 * (runtime/memory/vm_watch.h) answers that question without reading: a range
 * that kept its hash for ENG_RW_STABLE frames is write-protected before it is
 * hashed once more, and for as long as vm_clean_since() says no page of it has
 * been written, that hash stands. Any write by any thread faults once, marks
 * the page and proceeds; the next draw of the range hashes it again.
 *
 * Exact: a skipped hash is the hash of the bytes the range still holds. The
 * watch is armed before the bytes are read (vm_watch's contract), so a write
 * racing the read is recorded and the hash is not trusted.
 *
 * A page that is written while watched (dynamic data beside static data, or a
 * buffer that only looked static) is not armed again for 8 frames, doubling
 * with every further break up to 16384: a fault per frame on the writer's
 * thread would cost more than the hash saves.
 *
 * PS3RECOMP_ENG_RANGE_WATCH_SOFT=1|2|3 (the modes above): the same, on the SDK's software watch
 * (runtime/memory/vm_swatch.h) instead of page protection. It marks the
 * range's 128-byte lines in the table every guest store asks, so a write is
 * noted by the store's own out-of-line path: no protection change, no fault,
 * no signal handler, no system call. Two differences follow from how it works:
 *  - a store tests its line and then writes, so one that tested just before
 *    the range was marked can land after the range was hashed. A freshly armed
 *    watch is therefore not believed yet: the range is hashed as before until
 *    a hash taken ENG_RW_SOFT_GRACE frames or more after the arming equals the
 *    one taken at it. A hash that differs under a watch that noted nothing is
 *    counted ("changed unseen before it was believed") and the watch dropped.
 *  - it sees the writers its header lists, not "any write". Modes 2 and 3 are
 *    the proof: a hash that changed under a believed watch is a MISMATCH, and
 *    the pages of such a range are never watched again in that session. */
#define ENG_RW_STABLE      3u
#define ENG_RW_ARMS_FRAME  64u     /* each is a protection change (a system call, and on some hosts a TLB shootdown) */
#define ENG_RW_ARMS_SOFT   1024u   /* the software watch: a few bitmap bytes under a lock */
#define ENG_RW_SOFT_GRACE  2u
#define ENG_RW_TRUSTED     0xFFFFFFFFu
#define ENG_RW_PAGE_SHIFT  12u
static struct {
    int mode;               /* -1 undecided */
    int soft;               /* the software watch (vm_swatch.h) instead of page protection */
    u64 grace_changed;      /* software watch: hashes that differed before the watch was believed, nothing noted */
    vm_swatch_stats_t sw0;
    u8*  fail;              /* per 4 KB guest page: breaks seen */
    u32* next;              /* per 4 KB guest page: not armed before this frame */
    u32 arm_frame, arms, sample;
    u64 skipped, skipped_bytes, armed, refused, broken, broken_same, checked, mism;
    u64 faults0;
} s_rw = { .mode = -1 };
/* A host on which the watch cannot work must fall back to hashing, not crash.
 *
 * PS3RECOMP_ENG_RANGE_WATCH_GUARD=<file>: the file says "trying" from before
 * the watch is first tested until the test has passed ("ok"). A launch that
 * finds "trying" knows the launch before died in between and leaves the watch
 * off (delete the file to try again).
 *
 * The test itself (eng_rw_selftest, on the first range armed): one write of an
 * unchanged byte to the freshly protected page. It must fault, be recorded and
 * go through. On POSIX a handler of our own sits behind the watch's for the
 * length of the test: if the watch's handler does not claim the fault, it
 * jumps back out, the page is made writable again and the watch is given up,
 * instead of the fault reaching the title's crash handler. */
static int s_rw_tested;             /* 0 not yet, 1 passed */
static const char* eng_rw_guard_path(void)
{
    const char* g = getenv("PS3RECOMP_ENG_RANGE_WATCH_GUARD");
    return g && *g ? g : NULL;
}
static void eng_rw_guard_write(const char* word)
{
    const char* path = eng_rw_guard_path();
    FILE* f = path ? fopen(path, "w") : NULL;
    if (f) { fputs(word, f); fputc('\n', f); fflush(f); fclose(f); }
}
static int eng_rw_guard_begin(void)
{
    const char* path = eng_rw_guard_path();
    FILE* f = path ? fopen(path, "r") : NULL;
    char word[16] = { 0 };
    if (f) { if (!fgets(word, sizeof word, f)) word[0] = 0; fclose(f); }
    if (!strncmp(word, "trying", 6)) {
        fprintf(stderr, "[rwatch] the launch before this one died while the write watch was being tested: "
                        "left off (delete %s to try again)\n", path);
        return 0;
    }
    return 1;
}
#ifndef _WIN32
static struct sigaction s_rw_prev[2];
static int s_rw_prev_ok[2];
static volatile sig_atomic_t s_rw_in_test;
static sigjmp_buf s_rw_jmp;
static void eng_rw_fault(int sig, siginfo_t* si, void* uctx)
{
    if (s_rw_in_test) siglongjmp(s_rw_jmp, 1);
    const int k = sig == SIGBUS;
    if (s_rw_prev_ok[k]) {
        const struct sigaction* prev = &s_rw_prev[k];
        if ((prev->sa_flags & SA_SIGINFO) && prev->sa_sigaction) { prev->sa_sigaction(sig, si, uctx); return; }
        if (prev->sa_handler && prev->sa_handler != SIG_DFL && prev->sa_handler != SIG_IGN) { prev->sa_handler(sig); return; }
    }
    struct sigaction dfl;
    memset(&dfl, 0, sizeof dfl);
    dfl.sa_handler = SIG_DFL;
    sigemptyset(&dfl.sa_mask);
    sigaction(sig, &dfl, NULL);     /* the fault runs again and takes the default action */
}
#endif
/* Turns the SDK's watch on, with our fallback handler installed first so that
 * the watch's own handler chains to it. */
static int eng_rw_enable(void)
{
#ifndef _WIN32
    struct sigaction sa;
    memset(&sa, 0, sizeof sa);
    sa.sa_sigaction = eng_rw_fault;
    sa.sa_flags = SA_SIGINFO | SA_NODEFER;
    sigemptyset(&sa.sa_mask);
    s_rw_prev_ok[0] = sigaction(SIGSEGV, &sa, &s_rw_prev[0]) == 0;
    s_rw_prev_ok[1] = sigaction(SIGBUS, &sa, &s_rw_prev[1]) == 0;
#endif
    return vm_watch_enable();
}
/* The first armed range proves the mechanism: 1 = it works (the range is armed
 * again, epoch in *we), 0 = given up (mode 0 from here on). */
static int eng_rw_selftest(u32 ea, u32 bytes, u64* we)
{
    volatile u8* const byte = (volatile u8*)(vm_base + ea);
    int ok = 0;
    eng_rw_guard_write("trying");
#ifndef _WIN32
    s_rw_in_test = 1;
    if (sigsetjmp(s_rw_jmp, 1) == 0) {
#endif
        /* a locked compare-and-swap of the byte with itself: a write as far as
         * the page protection goes (an OR of nothing is compiled to no store at
         * all), and it cannot undo a guest write that lands at the same moment */
        { u8 cur = *byte;
          (void)__atomic_compare_exchange_n((u8*)byte, &cur, cur, 0, __ATOMIC_SEQ_CST, __ATOMIC_SEQ_CST); }
        ok = !vm_clean_since(ea, bytes, *we);       /* the write was seen */
#ifndef _WIN32
    }
    s_rw_in_test = 0;
#endif
    if (!ok) {
        vm_watch_force_writable(ea, bytes);         /* writable again, whatever happened */
        fprintf(stderr, "[rwatch] the write watch does not work on this host (a test write was not caught cleanly): "
                        "geometry is hashed as before\n");
        s_rw.mode = 0;
        eng_rw_guard_write("failed");
        return 0;
    }
    eng_rw_guard_write("ok");
    fprintf(stderr, "[rwatch] write watch test passed\n");
    s_rw_tested = 1;
    *we = vm_watch(ea, bytes);                      /* armed again for real */
    return 1;
}
/* The watch in use. */
static u64 eng_rw_watch(u32 ea, u32 bytes)
{
    return s_rw.soft ? (u64)vm_swatch_arm(ea, bytes) : vm_watch(ea, bytes);
}
static int eng_rw_clean(u32 ea, u32 bytes, u64 we)
{
    return s_rw.soft ? vm_swatch_clean_since(ea, bytes, (u32)we) : vm_clean_since(ea, bytes, we);
}
static int eng_rw_mode(void)
{
    if (s_rw.mode < 0) {
        const char* e = getenv("PS3RECOMP_ENG_RANGE_WATCH");
        s_rw.mode = e ? atoi(e) : 0;
        if (s_rw.mode < 0 || s_rw.mode > 3) s_rw.mode = 0;
        /* _SOFT=1|2|3: the software watch in that mode, whatever the line
         * above says. (Its own variable, so that a settings file written for
         * it turns nothing on in a build that does not have it.) */
        e = getenv("PS3RECOMP_ENG_RANGE_WATCH_SOFT");
        s_rw.soft = e && atoi(e) >= 1 && atoi(e) <= 3;
        if (s_rw.soft) s_rw.mode = atoi(e);
        if (s_rw.mode && s_rw.soft) {
            s_rw.fail = (u8*)calloc((size_t)1 << (32u - ENG_RW_PAGE_SHIFT), 1);
            s_rw.next = (u32*)calloc((size_t)1 << (32u - ENG_RW_PAGE_SHIFT), sizeof(u32));
            if (!s_rw.fail || !s_rw.next || !vm_swatch_enable()) {
                fprintf(stderr, "[rwatch] the software write watch is not available: geometry is hashed as before\n");
                s_rw.mode = 0;
            } else {
                s_rw_tested = 1;        /* nothing of the host to test: no protection, no fault */
                fprintf(stderr, "[rwatch] unwritten geometry is not hashed again, software watch%s\n",
                        s_rw.mode == 2 ? " (checked)" : s_rw.mode == 3 ? " (every 16th checked)" : "");
            }
        } else
        if (s_rw.mode) {
            /* the watch itself is opt-in by its own switch: turn it on with ours */
            if (!getenv("PS3RECOMP_VM_WRITE_WATCH")) {
#ifdef _WIN32
                _putenv_s("PS3RECOMP_VM_WRITE_WATCH", "1");
#else
                setenv("PS3RECOMP_VM_WRITE_WATCH", "1", 0);
#endif
            }
            s_rw.fail = (u8*)calloc((size_t)1 << (32u - ENG_RW_PAGE_SHIFT), 1);
            s_rw.next = (u32*)calloc((size_t)1 << (32u - ENG_RW_PAGE_SHIFT), sizeof(u32));
            if (!s_rw.fail || !s_rw.next || !eng_rw_guard_begin() || !eng_rw_enable()) {
                fprintf(stderr, "[rwatch] the guest write watch is not available: geometry is hashed as before\n");
                s_rw.mode = 0;
            } else
                fprintf(stderr, "[rwatch] unwritten geometry is not hashed again%s\n",
                        s_rw.mode == 2 ? " (checked)" : s_rw.mode == 3 ? " (every 16th checked)" : "");
        }
    }
    return s_rw.mode;
}
/* Whether [ea, ea+bytes) may be armed now: no page of it in its backoff, and
 * the frame's budget of new watches (each is a protection change) not spent. */
static int eng_rw_may_arm(u32 ea, u32 bytes)
{
    if (s_rw.arm_frame != g.frames) { s_rw.arm_frame = g.frames; s_rw.arms = 0; }
    if (s_rw.arms >= (s_rw.soft ? ENG_RW_ARMS_SOFT : ENG_RW_ARMS_FRAME)) return 0;
    const u32 first = ea >> ENG_RW_PAGE_SHIFT, last = (u32)(((u64)ea + bytes - 1u) >> ENG_RW_PAGE_SHIFT);
    for (u32 pg = first; pg <= last; pg++)
        if (g.frames < s_rw.next[pg]) return 0;
    s_rw.arms++;
    return 1;
}
/* The pages of a range whose watch (epoch `we`, 0 = it was refused) no longer
 * holds wait longer before the next one. */
static void eng_rw_backoff(u32 ea, u32 bytes, u64 we)
{
    const u32 first = ea >> ENG_RW_PAGE_SHIFT, last = (u32)(((u64)ea + bytes - 1u) >> ENG_RW_PAGE_SHIFT);
    for (u32 pg = first; pg <= last; pg++) {
        if (we && eng_rw_clean(pg << ENG_RW_PAGE_SHIFT, 1u, we)) continue;
        if (s_rw.next[pg] == 0xFFFFFFFFu) continue;          /* given up for good (eng_rw_distrust) */
        if (s_rw.fail[pg] < 12u) s_rw.fail[pg]++;
        s_rw.next[pg] = g.frames + (4u << s_rw.fail[pg]);
    }
}
/* A range whose content changed under a watch that was believed: some writer
 * reaches these pages that the watch does not see. They are never watched
 * again in this session. */
static void eng_rw_distrust(u32 ea, u32 bytes)
{
    const u32 first = ea >> ENG_RW_PAGE_SHIFT, last = (u32)(((u64)ea + bytes - 1u) >> ENG_RW_PAGE_SHIFT);
    for (u32 pg = first; pg <= last; pg++) { s_rw.fail[pg] = 12u; s_rw.next[pg] = 0xFFFFFFFFu; }
}
/* RSX_ENG_RSTATS=1 (diagnostic): what the content hashing really reads. Per
 * report: bytes asked for, bytes hashed (memo misses) split by location, and
 * the misses split by what the slot held: the same range hashed earlier this
 * frame (an epoch moved in between), in an earlier frame, or another range. For
 * the first two, how many bytes hashed to the value they had before. */
static struct {
    int on;
    u64 asked, hashed, hashed_local, hashed_main, hits, misses;
    u64 again_frame, again_frame_same, again_frame_bytes, again_frame_same_bytes;
    u64 again_old, again_old_same, again_old_bytes, again_old_same_bytes;
    u64 other, other_bytes;
    unsigned epoch0;
} s_rst = { .on = -1 };
static int eng_rstats_on(void)
{
    if (s_rst.on < 0) { const char* e = getenv("RSX_ENG_RSTATS"); s_rst.on = e && *e == '1'; }
    return s_rst.on;
}
static u64 eng_vc_hash(u64 h, const u8* p, u64 n);
static u64 eng_vc_range_hash_do(u32 loc, u32 off, u32 bytes, const u8* p);
static u64 eng_vc_range_hash(u32 loc, u32 off, u32 bytes, const u8* p)
{
    if (!g_rsx_rtime_on) return eng_vc_range_hash_do(loc, off, bytes, p);
    const u64 t0 = ENG_TICKS();
    const u64 h = eng_vc_range_hash_do(loc, off, bytes, p);
    s_rtime_range += ENG_TICKS() - t0;
    return h;
}
/* eng_vc_hash, timed for RSX_RFIX_TIME */
static u64 eng_vc_hash_t(u64 seed, const u8* p, u64 n)
{
    if (!g_rsx_rtime_on) return eng_vc_hash(seed, p, n);
    const u64 t0 = ENG_TICKS();
    const u64 h = eng_vc_hash(seed, p, n);
    s_rtime_hash += ENG_TICKS() - t0;
    return h;
}
static u32 s_memo_last;                 /* the slot the last lookup used (PS3RECOMP_ENG_VC_AHEAD) */
static u32 s_memo_index;                /* and the one of this draw's index bytes, + 1 */
static u64 eng_vc_range_hash_do(u32 loc, u32 off, u32 bytes, const u8* p)
{
    static int on = -1;
    if (on < 0) { const char* e = getenv("PS3RECOMP_ENG_RANGE_MEMO"); on = !(e && *e == '0'); }
    if (!on) return eng_vc_hash_t(0x8C3B2F1D5E6A7B9Full, p, bytes);
    const u64 key = ((u64)loc << 32) | off;
    u64 x = key ^ ((u64)bytes * 0x9E3779B97F4A7C15ull);
    x ^= x >> 29; x *= 0xBF58476D1CE4E5B9ull; x ^= x >> 32;
    const u32 slot = (u32)x & s_memo_mask;
    s_memo_last = slot;
    const unsigned ep = g_rsx_sync_epoch;
    const int rst = eng_rstats_on();
    if (rst) s_rst.asked += bytes;
    if (s_range_memo[slot].key == key && s_range_memo[slot].bytes == bytes &&
        s_range_memo[slot].epoch == ep && s_range_memo[slot].hash) {
        if (rst) s_rst.hits++;
        return s_range_memo[slot].hash;
    }
    /* The write watch (PS3RECOMP_ENG_RANGE_WATCH): only for bytes read straight
     * out of guest memory (a detiled copy is not), at the address they were
     * hashed at (a remapped offset names other memory). */
    const int rw = eng_rw_mode();
    const int rw_off = g_rsx_rfix_off;      /* an off turn of RSX_RFIX_AB: hash, but keep the watches */
    const u64 gofs = (u64)(uintptr_t)p - (u64)(uintptr_t)vm_base;
    const int watchable = rw && bytes && gofs < 0x100000000ull && gofs + bytes <= 0x100000000ull;
    const int known = watchable && s_range_memo[slot].key == key && s_range_memo[slot].bytes == bytes &&
                      s_range_memo[slot].hash && s_range_memo[slot].ea == (u32)gofs;
    /* intact: the range's watch has noted no write. clean: and it is believed
     * (the software watch only some frames after it was armed, see above). */
    const int intact = known && s_range_memo[slot].wepoch &&
                       eng_rw_clean((u32)gofs, bytes, s_range_memo[slot].wepoch);
    const int clean = intact && (!s_rw.soft || s_range_memo[slot].wframe == ENG_RW_TRUSTED);
    if (clean && !rw_off) {
        if (rw == 2 || (rw == 3 && !(++s_rw.sample & s_check_mask))) {
            u64 h2 = eng_vc_hash_t(0x8C3B2F1D5E6A7B9Full, p, bytes);
            if (!h2) h2 = 1;
            s_rw.checked++;
            /* a write that landed while it was being read is not a mismatch */
            /* the marks the stores test must all still be on under a clean watch */
            if (s_rw.soft && !vm_swatch_marks_intact((u32)gofs, bytes) &&
                eng_rw_clean((u32)gofs, bytes, s_range_memo[slot].wepoch)) {
                if (s_rw.mism++ < 8)
                    fprintf(stderr, "[rwatch] MISMATCH: range %u:%08X +%u (guest 0x%08X): a clean watch has lost marks\n",
                            loc, off, bytes, (u32)gofs);
            }
            if (h2 != s_range_memo[slot].hash && eng_rw_clean((u32)gofs, bytes, s_range_memo[slot].wepoch)) {
                if (s_rw.mism++ < 8)
                    fprintf(stderr, "[rwatch] MISMATCH: range %u:%08X +%u (guest 0x%08X) changed under a clean watch\n",
                            loc, off, bytes, (u32)gofs);
                s_range_memo[slot].hash = h2;
                if (s_rw.soft) { eng_rw_distrust((u32)gofs, bytes); s_range_memo[slot].wepoch = 0; s_range_memo[slot].wframe = 0; }
            }
        }
        s_rw.skipped++; s_rw.skipped_bytes += bytes;
        if (rst) s_rst.hits++;
        s_range_memo[slot].epoch = ep; s_range_memo[slot].frame = g.frames;
        return s_range_memo[slot].hash;
    }
    /* an off turn, or a software watch not believed yet: the watch still holds */
    u64 we = intact ? s_range_memo[slot].wepoch : 0;
    u32 wf = intact ? s_range_memo[slot].wframe : 0;
    const int held = intact;                             /* this hash is taken under a watch armed earlier */
    if (known && !intact) {
        if (s_range_memo[slot].wepoch) eng_rw_backoff((u32)gofs, bytes, s_range_memo[slot].wepoch);
        if (!rw_off && s_range_memo[slot].stable >= ENG_RW_STABLE && eng_rw_may_arm((u32)gofs, bytes)) {
            /* before the bytes are read: a write from here on is recorded */
            we = eng_rw_watch((u32)gofs, bytes);
            if (we && !s_rw_tested && !eng_rw_selftest((u32)gofs, bytes, &we)) we = 0;
            if (we) { s_rw.armed++; wf = g.frames; }
            else if (s_rw.mode) { s_rw.refused++; eng_rw_backoff((u32)gofs, bytes, 0); }
        }
    }
    u64 h = eng_vc_hash_t(0x8C3B2F1D5E6A7B9Full, p, bytes);
    if (!h) h = 1;
    if (known) {
        const int same = s_range_memo[slot].hash == h;
        if (s_range_memo[slot].wepoch && !intact) { s_rw.broken++; s_rw.broken_same += (u64)same; }
        if (!same) s_range_memo[slot].stable = 0;
        else if (s_range_memo[slot].frame != g.frames && s_range_memo[slot].stable < 0xFFFFu) s_range_memo[slot].stable++;
        if (s_rw.soft && held) {
            if (!same) {
                /* The content changed. If the watch has noted a write by now it
                 * simply broke while the range was read. If not, a write got by
                 * it: before it was believed that is the store the grace is
                 * for; after, it is a writer the watch does not see. */
                if (eng_rw_clean((u32)gofs, bytes, we)) {
                    if (wf == ENG_RW_TRUSTED) {
                        if (s_rw.mism++ < 8)
                            fprintf(stderr, "[rwatch] MISMATCH: range %u:%08X +%u (guest 0x%08X) changed under a clean watch (off turn)\n",
                                    loc, off, bytes, (u32)gofs);
                        eng_rw_distrust((u32)gofs, bytes);
                    } else {
                        s_rw.grace_changed++;
                        eng_rw_backoff((u32)gofs, bytes, 0);
                    }
                } else eng_rw_backoff((u32)gofs, bytes, we);
                we = 0; wf = 0;
            } else if (wf != ENG_RW_TRUSTED && g.frames - wf >= ENG_RW_SOFT_GRACE) {
                wf = ENG_RW_TRUSTED;                     /* the same bytes, frames after the marks went on */
            }
        }
    } else s_range_memo[slot].stable = 0;
    s_range_memo[slot].wepoch = we;
    s_range_memo[slot].wframe = wf;
    s_range_memo[slot].ea = watchable ? (u32)gofs : 0xFFFFFFFFu;
    if (rst) {
        s_rst.misses++; s_rst.hashed += bytes;
        if (loc == RSX_LOCATION_MAIN) s_rst.hashed_main += bytes; else s_rst.hashed_local += bytes;
        if (s_range_memo[slot].key == key && s_range_memo[slot].bytes == bytes && s_range_memo[slot].hash) {
            const int same = s_range_memo[slot].hash == h;
            if (s_range_memo[slot].frame == g.frames) {
                s_rst.again_frame++; s_rst.again_frame_bytes += bytes;
                if (same) { s_rst.again_frame_same++; s_rst.again_frame_same_bytes += bytes; }
            } else {
                s_rst.again_old++; s_rst.again_old_bytes += bytes;
                if (same) { s_rst.again_old_same++; s_rst.again_old_same_bytes += bytes; }
            }
        } else { s_rst.other++; s_rst.other_bytes += bytes; }
    }
    s_range_memo[slot].frame = g.frames;
    s_range_memo[slot].key = key; s_range_memo[slot].bytes = bytes;
    s_range_memo[slot].epoch = ep; s_range_memo[slot].hash = h;
    return h;
}
static u64 eng_vc_mix(u64 h, u64 v)
{
    h ^= v + 0x9E3779B97F4A7C15ull + (h << 6) + (h >> 2);
    return h * 0xC2B2AE3D27D4EB4Full;
}

static int eng_vc_mode(void)
{
    static int init;
    if (!init) {
        init = 1;
        const char* e = getenv("PS3RECOMP_ENG_VCACHE");
        s_vc.mode = e ? atoi(e) : 0;
        const char* b = getenv("PS3RECOMP_ENG_VCACHE_MB");
        s_vc.budget = (u64)(b ? atoi(b) : 768) << 20;
        if (s_vc.mode) {
            s_vc.e = (eng_vc_entry*)calloc(ENG_VC_SLOTS, sizeof *s_vc.e);
            if (!s_vc.e) s_vc.mode = 0;
        }
        if (s_vc.mode) {
            const char* w = getenv("PS3RECOMP_ENG_VC_WAYS"); const int n = w ? atoi(w) : 1;
            const char* ab = getenv("RSX_VCW_AB"); const char* st = getenv("RSX_VCW_STATS");
            const char* ck = getenv("PS3RECOMP_ENG_VC_CHECK"); const char* ag = getenv("PS3RECOMP_ENG_VC_AGE");
            s_vcw.max = n >= 4 ? 4 : n >= 2 ? 2 : 1;
            s_vcw.check = s_vc.mode == 1 && ck ? atoi(ck) : 0;
            if (s_vcw.check < 0) s_vcw.check = 0;
            s_vcw.age = ag ? (u32)atoi(ag) : 120u;
            if (s_vcw.max > 1) {
                s_vcw.tag = (u32*)calloc(ENG_VC_SLOTS, sizeof *s_vcw.tag);
                if (!s_vcw.tag) s_vcw.max = 1;
            }
            {
                const char* rt = getenv("PS3RECOMP_ENG_VC_RETRY"); const char* ra = getenv("RSX_VCW_RETRY_AB"); const char* rs = getenv("PS3RECOMP_ENG_VCACHE_RESIDENT");
                const double mb = rt && s_vc.mode == 1 && !(rs && *rs == '0') ? atof(rt) : 0.0;
                s_vcw.retry_max = mb > 0.0 ? (u32)((mb > 1024.0 ? 1024.0 : mb) * 1048576.0) : 0u;
                s_vcw.retry = s_vcw.retry_max != 0u;
                s_vcw.retry_ab = s_vcw.retry && ra && atoi(ra) > 0 ? atoi(ra) : 0; s_vcw.retry_turn = -1;
                if (s_vcw.retry) fprintf(stderr, "[vcretry] entries outside the pool ask again, at most %.1f MB move in a frame%s\n", s_vcw.retry_max / 1048576.0, s_vcw.retry_ab ? ", in turns" : "");
            }
            s_vcw.now = s_vcw.max;
            s_vcw.ab = s_vcw.max > 1 && ab && atoi(ab) > 0 ? atoi(ab) : 0;
            s_vcw.stats = s_vcw.ab || s_vcw.retry_ab || (st && *st == '1');
            { const char* bk = getenv("RSX_VCW_BACK"); if (bk && *bk == '1' && s_vcw.max > 1 && s_vcw.stats) eng_vcb_init(); }
            if (s_vcw.max > 1 || s_vcw.check || s_vcw.stats)
                fprintf(stderr, "[vcways] %d place%s a slot%s, entries nobody drew for %u frames are dropped%s\n", s_vcw.max,
                        s_vcw.max > 1 ? "s" : "", s_vcw.ab ? ", in turns with one place" : "", s_vcw.max > 1 ? s_vcw.age : 0u,
                        s_vcw.check == 1 ? "; every hit is checked against the bytes the GPU reads" : s_vcw.check ? "; one hit in N is checked against the bytes the GPU reads" : "");
        }
    }
    return s_vc.mode;
}

/* The key of the current draw, or 0 when it is not cacheable. */
static ENG_NOINLINE int eng_vc_key(const rsx_vertex_layout_plan* layout, u32 prim, int rebuild,
                      u64* k1, u64* k2)
{
    if (dc.n_immediate || dc.inl_bytes) return 0;
    rsx_vertex_fetch_plan fp;
    rsx_vertex_fetch_plan_init(&fp, &g.rsx, layout, eng_fetch_ptr, NULL);
    u64 a = 0x243F6A8885A308D3ull, b = 0x13198A2E03707344ull;
    a = eng_vc_mix(a, prim); a = eng_vc_mix(a, (u64)rebuild);
    a = eng_vc_mix(a, ((u64)layout->mask << 32) | layout->stride);
    a = eng_vc_mix(a, layout->count);
    for (u32 slot = 0; slot < layout->count; slot++) {
        const u32 attr = layout->attrs[slot];
        const rsx_vertex_fetch_attr* f = &fp.attr[attr];
        a = eng_vc_mix(a, attr);
        a = eng_vc_mix(a, ((u64)f->desc.type << 32) | f->desc.size);
        a = eng_vc_mix(a, ((u64)f->desc.stride << 32) | f->desc.frequency);
        a = eng_vc_mix(a, ((u64)f->desc.offset << 32) | f->desc.location);
        a = eng_vc_mix(a, ((u64)f->elem_size << 32) | f->stride);
        u64 dv[2]; memcpy(dv, f->default_value, 16);
        a = eng_vc_mix(a, dv[0]); a = eng_vc_mix(a, dv[1]);
    }
    a = eng_vc_mix(a, ((u64)fp.base_offset << 32) | fp.divider_mask);
    a = eng_vc_mix(a, ((u64)dc.n_arr << 32) | dc.n_idx);
    for (u32 i = 0; i < dc.n_arr; i++)
        a = eng_vc_mix(a, ((u64)dc.arr[i].first << 32) | dc.arr[i].count);
    if (dc.n_idx) {
        const u32 base_index = rsx_dsp_vertex_data_base_index(&g.rsx);
        rsx_dsp_index_array ia;
        rsx_dsp_get_index_array(&g.rsx, &ia);
        const u32 esz = ia.is_u32 ? 4u : 2u;
        const int restart_en = rsx_dsp_restart_index_enabled(&g.rsx, ia.is_u32);
        const u32 restart_val = rsx_dsp_restart_index(&g.rsx);
        const u32 ia_loc = ia.location ? RSX_LOCATION_MAIN : RSX_LOCATION_LOCAL;
        a = eng_vc_mix(a, ((u64)base_index << 32) | ia.offset);
        a = eng_vc_mix(a, ((u64)ia_loc << 40) | ((u64)ia.is_u32 << 32) | ((u64)restart_en << 31) | (restart_val & 0x7FFFFFFFu));
        a = eng_vc_mix(a, restart_val);
        for (u32 i = 0; i < dc.n_idx; i++) {
            const u32 first = dc.idx[i].first, count = dc.idx[i].count;
            a = eng_vc_mix(a, ((u64)first << 32) | count);
            if (!count) continue;
            const u64 start = (u64)ia.offset + (u64)first * esz;
            const u64 bytes = (u64)count * esz;
            if (start > 0xFFFFFFFFull || bytes > 0xFFFFFFFFull || start + bytes > 0x100000000ull)
                return 0;
            const u8* run = eng_fetch_ptr(NULL, ia_loc, (u32)start, (u32)bytes);
            if (!run) return 0;
            b = eng_vc_mix(b, eng_vc_range_hash(ia_loc, (u32)start, (u32)bytes, run));
            s_memo_index = s_memo_last + 1u;
            s_vc.hashed_idx += bytes;
        }
    }
    *k1 = a ? a : 1u;
    *k2 = eng_vc_mix(b, a);
    return 1;
}

static eng_vc_entry* eng_vc_slot(u64 k1)
{
    return &s_vc.e[(u32)(k1 >> 40) & (ENG_VC_SLOTS - 1u)];
}

/* The entry that holds this key in any of its places, the old slot first; NULL = none. */
static eng_vc_entry* eng_vc_held(u64 k1)
{
    const u32 home = (u32)(k1 >> 40) & (ENG_VC_SLOTS - 1u), want = eng_vcw_tag(k1);
    for (u32 w = 0; w < (u32)s_vcw.now; w++) {
        const u32 i = home ^ (w << ENG_VC_WAY_SHIFT);
        if (s_vcw.tag[eng_vcw_pos(i)] == want && s_vc.e[i].valid && s_vc.e[i].key == k1) return &s_vc.e[i];
    }
    return NULL;
}

/* The entry for this key whose recorded ranges still hold the same bytes. */
/* PS3RECOMP_ENG_VC_AHEAD: for each entry, the entry looked up after it last time and the range slots that one used. The frames of a scene
 * draw much the same things in much the same order. A mesh is drawn in several passes, with another draw after it in each, so what follows is
 * remembered per pair (the entry before, this entry): by the entry alone only 42% of the guesses were right. Indices only, so a stale one can
 * at worst fetch a line nobody needs. */
#if defined(__GNUC__) || defined(__clang__)
#  define ENG_PREFETCH(p) __builtin_prefetch((p), 0, 3)
#else
#  define ENG_PREFETCH(p) ((void)0)
#endif
#define ENG_VC_SUCC_R 6u
typedef struct { u32 next; u32 n; u32 r[ENG_VC_SUCC_R]; } eng_vc_succ;      /* next: entry index + 1, 0 = none yet */
static eng_vc_succ s_vc_succ[ENG_VC_SLOTS];
static u32 s_vc_prev;                   /* the entry looked up before this one, + 1 */
static u32 s_vc_pair;                   /* where the pair ending in it keeps what follows, + 1 */
static u32 s_vc_guess, s_vc_guessed, s_vc_looked;
static u32 eng_vc_pair(u32 before, u32 me) { return (before * 0x9E3779B1u ^ me * 0x85EBCA6Bu) >> 7 & (ENG_VC_SLOTS - 1u); }
static void eng_vc_ahead(u32 me)
{
    const eng_vc_succ* s = &s_vc_succ[eng_vc_pair(s_vc_prev, me)];
    s_vc_looked++; s_vc_guessed += s_vc_guess == me + 1u;
    s_vc_guess = s->next;
    if (!s->next) return;
    const char* n = (const char*)&s_vc.e[s->next - 1u];
    ENG_PREFETCH(n); ENG_PREFETCH(n + 64); ENG_PREFETCH(n + sizeof(eng_vc_entry) - 48);
    ENG_PREFETCH(&s_vc_succ[eng_vc_pair(me + 1u, s->next - 1u)]);
    for (u32 i = 0; i < s->n; i++) {
        const char* m = (const char*)&s_range_memo[s->r[i] & (ENG_RANGE_MEMO - 1u)];
        ENG_PREFETCH(m); ENG_PREFETCH(m + sizeof s_range_memo[0] - 1);      /* 48 bytes: may lie across two lines */
    }
}
static void eng_vc_learn(u32 me, const u32* r, u32 n)
{
    if (s_vc_pair) {
        eng_vc_succ* s = &s_vc_succ[s_vc_pair - 1u];
        int same = s->next == me + 1u && s->n == n;
        for (u32 i = 0; same && i < n; i++) same = s->r[i] == r[i];
        if (!same) { s->next = me + 1u; s->n = n; for (u32 i = 0; i < n; i++) s->r[i] = r[i]; }
    }
    s_vc_pair = eng_vc_pair(s_vc_prev, me) + 1u;
    s_vc_prev = me + 1u;
}
/* A hit outside the pool: does it fit now? */
static ENG_NOINLINE void eng_vc_retry(eng_vc_entry* e)
{
    const u32 freed = g.be->geom_freed && g.be->geom_again && g.be->draw_resident ? g.be->geom_freed(g.be->user) : 0u;
    if (!freed || freed == e->asked || !e->vbytes || !e->verts) return;
    const u32 ib = e->indexed ? e->n_draw * 4u : 0u; const u64 need = (u64)e->vbytes + ib;
    if (ib && !e->indices) return;
    if (s_vcw.mv_frame != g.frames) { s_vcw.mv_frame = g.frames; s_vcw.mv_bytes = 0; }
    if (s_vcw.mv_bytes && s_vcw.mv_bytes + need > s_vcw.retry_max) { s_vcw.limited++; return; }      /* not asked: a later draw does */
    e->asked = freed; s_vcw.asked++;
    void* vp = NULL; void* ip = NULL; u32 vo = 0, io = 0;
    if (g.be->geom_again(g.be->user, e->vbytes, ib, &vo, &vp, &io, &ip)) { s_vcw.noroom++; return; }
    memcpy(vp, e->verts, e->vbytes);
    if (ib) memcpy(ip, e->indices, ib);
    free(e->verts); free(e->indices);
    e->verts = NULL; e->indices = NULL;
    e->geo = 1; e->vgeo = vo; e->igeo = io; e->vptr = vp; e->iptr = ip;
    s_vcw.out--; s_vcw.out_bytes -= need;
    s_vcw.mv_tick = s_vcw.tick; s_vcw.mv_bytes += need;
    s_vcw.moved++; s_vcw.moved_bytes += need;
    if (s_vcw.mv_bytes > s_vcw.moved_most) s_vcw.moved_most = s_vcw.mv_bytes;
}
static ENG_NOINLINE eng_vc_entry* eng_vc_find(u64 k1, u64 k2)
{
    eng_vc_entry* e = s_vcw.now > 1 ? eng_vc_held(k1) : eng_vc_slot(k1);
    const int ahead = s_vc_ahead;
    const u32 me = e ? (u32)(e - s_vc.e) : (u32)(k1 >> 40) & (ENG_VC_SLOTS - 1u);      /* not held: the key's own slot, as with one place */
    u32 ar[ENG_VC_SUCC_R], an = 0;
    if (ahead) { eng_vc_ahead(me); if (s_memo_index) ar[an++] = s_memo_index - 1u; }
    s_memo_index = 0;
    s_vcw.keyed++; s_vcw.tick++;
    if (!e || !e->valid || e->key != k1) { s_vcw.why = 1; return NULL; }
    if (e->key2 != k2) { s_vcw.why = 2; return NULL; }
    s_vcw.why = 3;
    u64 h = 0x452821E638D01377ull;
    for (u32 i = 0; i < e->n_ranges; i++) {
        const u8* p = eng_fetch_ptr(NULL, e->r[i].loc, e->r[i].off, e->r[i].bytes);
        if (!p) return NULL;
        h = eng_vc_mix(h, eng_vc_range_hash(e->r[i].loc, e->r[i].off, e->r[i].bytes, p));
        s_vc.hashed_vtx += e->r[i].bytes;
        if (an < ENG_VC_SUCC_R) ar[an++] = s_memo_last;
    }
    if (ahead) eng_vc_learn(me, ar, an);
    if (h != e->content) { s_vc.stale++; return NULL; }
    s_vcw.why = 0;
    e->used_frame = g.frames; e->used_tick = s_vcw.tick;
    if (!e->geo && s_vcw.retry) eng_vc_retry(e);
    return e;
}

static void eng_vc_free(eng_vc_entry* e)
{
    if (e->geo && g.be->geom_free) {
        g.be->geom_free(g.be->user, e->vgeo, e->vbytes ? e->vbytes : 1u);
        if (e->indexed && e->n_draw) g.be->geom_free(g.be->user, e->igeo, e->n_draw * 4u);
    }
    /* Exactly what eng_vc_store added: index bytes only for an indexed entry.
     * Subtracting n_draw * 4 for every entry drifted the count down by each
     * non-indexed entry freed, until it wrapped below zero (PS5, ~1.5 h into a
     * session: "17592186044261 MB"); from then on every store was over budget,
     * the cache stopped caching (hits 0.0%) and the render thread re-converted
     * every draw's vertices for the rest of the session. */
    const u64 had = (u64)e->vbytes + (u64)(e->indexed ? e->n_draw : 0u) * 4u;
    s_vc.bytes = s_vc.bytes >= had ? s_vc.bytes - had : 0u;
    free(e->verts); free(e->indices);
    if (e->valid) { s_vcw.live--; if (!e->geo) { s_vcw.out--; s_vcw.out_bytes -= had; } }
    if (s_vcw.tag) s_vcw.tag[eng_vcw_pos((u32)(e - s_vc.e))] = 0;
    memset(e, 0, sizeof *e);
}

/* Where a new entry for this key goes. The entry it replaces (same key, other bytes) comes first: a key is never held
 * twice. Then a free place, then the least recently used one. */
static eng_vc_entry* eng_vc_place(u64 k1)
{
    const u32 home = (u32)(k1 >> 40) & (ENG_VC_SLOTS - 1u), want = eng_vcw_tag(k1);
    eng_vc_entry *same = NULL, *empty = NULL, *oldest = NULL;
    for (u32 w = 0; w < (u32)s_vcw.max; w++) {
        const u32 i = home ^ (w << ENG_VC_WAY_SHIFT);
        eng_vc_entry* e = &s_vc.e[i];
        if (s_vcw.tag[eng_vcw_pos(i)] == want && e->key == k1 && e->valid) {
            /* a turn with one place stores at the old slot: the copy another turn left elsewhere goes */
            if (same || (s_vcw.now <= 1 && w)) { eng_vc_free(e); s_vcw.twins++; }
            else { same = e; continue; }
        } else if (s_vcw.now > 1 && s_vcw.tag[eng_vcw_pos(i)] && s_vcw.age && e->used_frame + s_vcw.age < g.frames) {
            if (s_vcb.on) eng_vcb_drop(e->key, e->key2, e->content, e->used_frame, (u64)e->vbytes + (u64)(e->indexed ? e->n_draw : 0u) * 4u);
            eng_vc_free(e); s_vcw.aged++;
        }
        if (!e->valid) { if (!empty) empty = e; }
        else if (!oldest || (s32)(e->used_tick - oldest->used_tick) < 0) oldest = e;
    }
    if (s_vcw.now <= 1) return &s_vc.e[home];
    return same ? same : empty ? empty : oldest;
}

/* After a conversion: store it, with the ranges it read (dc.fetch_plan). */
static void eng_vc_store(u64 k1, u64 k2, const rsx_vertex_layout_plan* layout,
                         const u8* verts, u32 n_verts, const u32* indices,
                         u32 n_draw, int indexed)
{
    const rsx_vertex_fetch_plan* fp = &dc.fetch_plan;
    eng_vc_entry tmp;
    memset(&tmp, 0, sizeof tmp);
    u64 h = 0x452821E638D01377ull;
    for (u32 slot = 0; slot < layout->count; slot++) {
        const rsx_vertex_fetch_attr* f = &fp->attr[layout->attrs[slot]];
        if (!f->desc.type || !f->desc.size || !f->elem_size) continue;   /* the default */
        if (!f->stable_base) { s_vc.uncacheable++; return; }             /* read piecemeal */
        const u64 start = (u64)rsx_dsp_resolve_vertex_offset(fp->base_offset, f->desc.offset) +
                          (u64)f->stable_first * f->stride;
        const u64 bytes = (u64)(f->stable_last - f->stable_first) * f->stride + f->elem_size;
        if (start > 0xFFFFFFFFull || bytes > 0xFFFFFFFFull) { s_vc.uncacheable++; return; }
        const u8* p = eng_fetch_ptr(NULL, f->desc.location, (u32)start, (u32)bytes);
        if (!p) { s_vc.uncacheable++; return; }
        tmp.r[tmp.n_ranges].loc = f->desc.location;
        tmp.r[tmp.n_ranges].off = (u32)start;
        tmp.r[tmp.n_ranges].bytes = (u32)bytes;
        tmp.n_ranges++;
        h = eng_vc_mix(h, eng_vc_range_hash(f->desc.location, (u32)start, (u32)bytes, p));
    }
    const u32 vbytes = n_verts * layout->stride;
    const u64 need = (u64)vbytes + (u64)(indexed ? n_draw : 0) * 4u;
    eng_vc_entry* e = s_vcw.tag ? eng_vc_place(k1) : eng_vc_slot(k1);
    s_vcw.conv[s_vcw.why & 3]++; s_vcw.conv_verts += n_verts;
    if (s_vcb.on) eng_vcb_back(k1, k2, h, g.frames);
    if (e->valid) {
        if (e->key != k1 && e->used_frame + 2u >= g.frames) s_vcw.pushed++;     /* thrown out although it is being drawn */
        eng_vc_free(e);
    }
    if (s_vc.bytes + need > s_vc.budget) {
        /* Over budget: drop everything not used in the last 120 frames --
         * at most once every 30 frames. A cache full of entries in use would
         * otherwise rescan all ENG_VC_SLOTS on every miss and free nothing;
         * until the next sweep such a draw simply goes uncached. */
        if (g.frames < s_vc.sweep_frame + 30u && s_vc.sweep_frame) return;
        s_vc.sweep_frame = g.frames ? g.frames : 1u;
        for (u32 i = 0; i < ENG_VC_SLOTS; i++)
            if (s_vc.e[i].valid && s_vc.e[i].used_frame + 120u < g.frames) eng_vc_free(&s_vc.e[i]);
        if (s_vc.bytes + need > s_vc.budget) return;
    }
    tmp.key = k1; tmp.key2 = k2; tmp.content = h; tmp.used_frame = g.frames; tmp.used_tick = s_vcw.tick;
    tmp.vbytes = vbytes; tmp.n_verts = n_verts; tmp.n_draw = n_draw; tmp.indexed = indexed;
    /* PS3RECOMP_ENG_VCACHE_RESIDENT=0: keep hits on the copying path */
    static int resident = -1;
    if (resident < 0) { const char* e = getenv("PS3RECOMP_ENG_VCACHE_RESIDENT"); resident = !(e && *e == '0'); }
    if (resident && g.be->geom_alloc && g.be->draw_resident && vbytes) {
        void* vp = NULL; void* ip = NULL;
        if (!g.be->geom_alloc(g.be->user, vbytes, &tmp.vgeo, &vp)) {
            int ok = 1;
            if (indexed && n_draw) {
                if (g.be->geom_alloc(g.be->user, n_draw * 4u, &tmp.igeo, &ip)) {
                    g.be->geom_free(g.be->user, tmp.vgeo, vbytes);
                    ok = 0;
                }
            }
            if (ok) {
                memcpy(vp, verts, vbytes);
                if (ip) memcpy(ip, indices, (size_t)n_draw * 4u);
                tmp.geo = 1; tmp.vptr = vp; tmp.iptr = ip;
            }
        }
        if (!tmp.geo) { s_vcw.nopool++; if (s_vcw.retry_max && g.be->geom_freed) tmp.asked = g.be->geom_freed(g.be->user); }
    }
    /* A resident entry is drawn from the backend's copy: the host copy is
     * only read by verify mode (2) and by entries that are not resident.
     * Skipping it saves the render thread two allocations, two copies and two
     * frees per store (~65 a frame in a battle) -- on the PS5 the heap is
     * dlmalloc arenas behind blocking locks shared with other threads. */
    static int hostcopy = -1;   /* PS3RECOMP_ENG_VCACHE_HOSTCOPY=1: keep it anyway (the old way) */
    if (hostcopy < 0) { const char* e = getenv("PS3RECOMP_ENG_VCACHE_HOSTCOPY"); hostcopy = e && *e == '1'; }
    if (!tmp.geo || s_vc.mode == 2 || hostcopy) {
        tmp.verts = (u8*)malloc(vbytes ? vbytes : 1u);
        tmp.indices = indexed && n_draw ? (u32*)malloc((size_t)n_draw * 4u) : NULL;
        if (!tmp.verts || (indexed && n_draw && !tmp.indices)) {
            free(tmp.verts); free(tmp.indices);
            tmp.verts = NULL; tmp.indices = NULL;
            if (tmp.geo) {
                g.be->geom_free(g.be->user, tmp.vgeo, vbytes);
                if (indexed && n_draw) g.be->geom_free(g.be->user, tmp.igeo, n_draw * 4u);
            }
            return;
        }
        memcpy(tmp.verts, verts, vbytes);
        if (tmp.indices) memcpy(tmp.indices, indices, (size_t)n_draw * 4u);
    }
    tmp.valid = 1;
    *e = tmp;
    s_vcw.live++;
    if (!tmp.geo) { s_vcw.out++; s_vcw.out_bytes += need; }
    if (s_vcw.tag) s_vcw.tag[eng_vcw_pos((u32)(e - s_vc.e))] = eng_vcw_tag(k1);
    s_vc.bytes += need;
}

/* The conversion just made against everything an entry holds: the host copy, and the resident copy the GPU reads. */
static int eng_vc_same(const eng_vc_entry* e, const u8* verts, u32 n_verts, u32 stride, const u32* indices, u32 n_draw, int indexed)
{
    if (e->indexed != indexed || e->n_draw != n_draw || e->n_verts != n_verts || e->vbytes != n_verts * stride) return 0;
    const size_t ib = indexed ? (size_t)n_draw * 4u : 0u;
    if (e->verts && (memcmp(e->verts, verts, e->vbytes) || (ib && memcmp(e->indices, indices, ib)))) return 0;
    if (e->geo && (memcmp(e->vptr, verts, e->vbytes) || (ib && memcmp(e->iptr, indices, ib)))) return 0;
    return 1;
}

/* Turns set by somebody else's clock (HS_PN_PAIR, port/ext/hs_pn.cpp): 1 = all places, 0 = one place, -1 = nobody's: RSX_VCW_AB or steady. */
volatile int rsx_eng_vcw_want = -1;
/* what the render thread draws with now: 1 all places, 0 one place, -1 this program runs with one place only */
volatile int rsx_eng_vcw_is = -1;

/* Once a frame: RSX_VCW_AB's turns and the line a second. */
static void eng_vcw_frame(void)
{
    if (s_vcw.max > 1) {
        const int want = rsx_eng_vcw_want;
        if (want >= 0) s_vcw.now = want ? s_vcw.max : 1;
        rsx_eng_vcw_is = s_vcw.now > 1;
    }
    if (!s_vcw.stats && !s_vcw.ab) return;
    const long long now = (long long)time(NULL);
    if (now == s_vcw.sec) return;
    const u32 frames = g.frames - s_vcw.frame0;
    if (s_vcw.sec && frames) {
        const double f = (double)frames;
        u32 no_min = 0, no_free = 0; const u32 no = g.be->geom_refused ? g.be->geom_refused(g.be->user, &no_min, &no_free) : 0u;
        fprintf(stderr, "[vcways] %d: %u frames; per frame %.0f draws, converted %.1f (%.0f vertices): vertices changed %.1f, indices changed %.1f, "
                        "not held %.1f; pushed out while in use %.1f, aged out %.1f, twins %.1f; hits copied to the GPU again %.1f (%.0f KB), "
                        "no room in the pool %.1f; held %u entries %.0f MB; checked %.0f, MISMATCHES %llu; "
                        "outside the pool %u entries %.1f MB, copied to the GPU %.1f a frame, %.2f MB a frame; pool refused %u this second, the smallest %u KB with %u KB the largest free piece; "
                        "asking again %s: moved into the pool %.1f a frame, %.2f MB a frame, %.1f MB at most in one frame; asked %.1f a frame, no room %.1f, put off by the limit %.1f\n",
                s_vcw.now, frames, (double)s_vcw.keyed / f, (double)(s_vcw.conv[1] + s_vcw.conv[2] + s_vcw.conv[3]) / f,
                (double)s_vcw.conv_verts / f, (double)s_vcw.conv[3] / f, (double)s_vcw.conv[2] / f, (double)s_vcw.conv[1] / f,
                (double)s_vcw.pushed / f, (double)s_vcw.aged / f, (double)s_vcw.twins / f, (double)s_vcw.copied / f,
                (double)s_vcw.copied_bytes / f / 1024.0, (double)s_vcw.nopool / f, s_vcw.live, (double)s_vc.bytes / 1048576.0,
                (double)s_vcw.checked / f, (unsigned long long)s_vc.mism,
                s_vcw.out, (double)s_vcw.out_bytes / 1048576.0, (double)s_vcw.copied / f, (double)s_vcw.copied_bytes / f / 1048576.0, no, no_min >> 10, no_free >> 10,
                s_vcw.retry ? "on" : "off", (double)s_vcw.moved / f, (double)s_vcw.moved_bytes / f / 1048576.0, (double)s_vcw.moved_most / 1048576.0,
                (double)s_vcw.asked / f, (double)s_vcw.noroom / f, (double)s_vcw.limited / f);
        if (s_vcb.on) eng_vcb_line(g.frames, frames);
    }
    s_vcw.sec = now; s_vcw.frame0 = g.frames;
    s_vcw.keyed = s_vcw.conv[0] = s_vcw.conv[1] = s_vcw.conv[2] = s_vcw.conv[3] = s_vcw.conv_verts = s_vcw.pushed = 0;
    s_vcw.aged = s_vcw.twins = s_vcw.copied = s_vcw.copied_bytes = s_vcw.nopool = s_vcw.checked = 0;
    s_vcw.moved = s_vcw.moved_bytes = s_vcw.moved_most = s_vcw.asked = s_vcw.noroom = s_vcw.limited = 0;
    if (s_vcw.retry_ab) {
        const int off = (int)((now / s_vcw.retry_ab) & 1);
        if (off != s_vcw.retry_turn) { s_vcw.retry_turn = off; s_vcw.retry = !off; fprintf(stderr, "[vcretry-ab] %s\n", off ? "off" : "on"); }
    }
    if (s_vcw.ab && rsx_eng_vcw_want < 0) {
        const int off = (int)((now / s_vcw.ab) & 1);
        if (off != s_vcw.turn) {
            s_vcw.turn = off; s_vcw.now = off ? 1 : s_vcw.max;
            fprintf(stderr, "[vcways-ab] %s\n", off ? "off" : "on");
        }
    }
}

static void eng_vc_report(void)
{
    if (g.frames < s_vc.print_frame + 600u) return;
    s_vc.print_frame = g.frames;
    const u64 n = s_vc.hits + s_vc.misses;
    fprintf(stderr, "[vcache] hashed per draw: index %.0f B, vertex %.0f B\n",
            n ? (double)s_vc.hashed_idx / (double)n : 0.0,
            n ? (double)s_vc.hashed_vtx / (double)n : 0.0);
    s_vc.hashed_idx = s_vc.hashed_vtx = 0;
    if (s_vc_looked) fprintf(stderr, "[vc-ahead] %u lookups, %.1f%% of them the draw that was guessed\n", s_vc_looked, 100.0 * s_vc_guessed / s_vc_looked);
    s_vc_looked = s_vc_guessed = 0;
    if (eng_rstats_on()) {
        const double f = 600.0, kb = 1024.0;
        const unsigned ep = g_rsx_sync_epoch;
        fprintf(stderr, "[rstats] per frame: epochs %.1f; asked %.0f KB, hashed %.0f KB (local %.0f, main %.0f) in %.0f ranges, memo hits %.0f\n",
                (double)(ep - s_rst.epoch0) / f, (double)s_rst.asked / f / kb, (double)s_rst.hashed / f / kb,
                (double)s_rst.hashed_local / f / kb, (double)s_rst.hashed_main / f / kb,
                (double)s_rst.misses / f, (double)s_rst.hits / f);
        fprintf(stderr, "[rstats] per frame: again this frame %.0f ranges %.0f KB (unchanged %.0f ranges %.0f KB); "
                        "from an earlier frame %.0f ranges %.0f KB (unchanged %.0f ranges %.0f KB); other %.0f ranges %.0f KB\n",
                (double)s_rst.again_frame / f, (double)s_rst.again_frame_bytes / f / kb,
                (double)s_rst.again_frame_same / f, (double)s_rst.again_frame_same_bytes / f / kb,
                (double)s_rst.again_old / f, (double)s_rst.again_old_bytes / f / kb,
                (double)s_rst.again_old_same / f, (double)s_rst.again_old_same_bytes / f / kb,
                (double)s_rst.other / f, (double)s_rst.other_bytes / f / kb);
        const int on = s_rst.on;
        memset(&s_rst, 0, sizeof s_rst); s_rst.on = on; s_rst.epoch0 = ep;
    }
    if (s_rw.mode > 0 && s_rw.soft) {
        vm_swatch_stats_t sw;
        vm_swatch_stats(&sw);
        fprintf(stderr, "[rwatch] per frame: %.0f ranges %.0f KB not hashed; %.1f watches armed (%.1f refused), %.1f broken (%.1f with the content unchanged), "
                        "%.1f writes noted, %.1f pages released; changed unseen before it was believed %llu; checked %llu, mismatches %llu\n",
                (double)s_rw.skipped / 600.0, (double)s_rw.skipped_bytes / 600.0 / 1024.0,
                (double)s_rw.armed / 600.0, (double)s_rw.refused / 600.0, (double)s_rw.broken / 600.0,
                (double)s_rw.broken_same / 600.0, (double)(sw.noted - s_rw.sw0.noted) / 600.0,
                (double)(sw.released - s_rw.sw0.released) / 600.0, (unsigned long long)s_rw.grace_changed,
                (unsigned long long)s_rw.checked, (unsigned long long)s_rw.mism);
        s_rw.skipped = s_rw.skipped_bytes = s_rw.armed = s_rw.refused = s_rw.broken = s_rw.broken_same = 0;
        s_rw.sw0 = sw;
    } else
    if (s_rw.mode > 0) {
        vm_watch_stats_t ws;
        vm_watch_stats(&ws);
        fprintf(stderr, "[rwatch] per frame: %.0f ranges %.0f KB not hashed; %.1f watches armed (%.1f refused), %.1f broken (%.1f with the content unchanged), "
                        "%.1f write faults; checked %llu, mismatches %llu\n",
                (double)s_rw.skipped / 600.0, (double)s_rw.skipped_bytes / 600.0 / 1024.0,
                (double)s_rw.armed / 600.0, (double)s_rw.refused / 600.0, (double)s_rw.broken / 600.0,
                (double)s_rw.broken_same / 600.0, (double)(ws.faults - s_rw.faults0) / 600.0,
                (unsigned long long)s_rw.checked, (unsigned long long)s_rw.mism);
        s_rw.skipped = s_rw.skipped_bytes = s_rw.armed = s_rw.refused = s_rw.broken = s_rw.broken_same = 0;
        s_rw.faults0 = ws.faults;
    }
    fprintf(stderr, "[vcache] frame %u: hits %.1f%% of %llu, stale %llu, uncacheable %llu,"
                    " %.0f MB, verify mismatches %llu\n",
            g.frames, n ? 100.0 * (double)s_vc.hits / (double)n : 0.0,
            (unsigned long long)n, (unsigned long long)s_vc.stale,
            (unsigned long long)s_vc.uncacheable, (double)s_vc.bytes / 1048576.0,
            (unsigned long long)s_vc.mism);
    s_vc.hits = s_vc.misses = s_vc.stale = s_vc.uncacheable = 0;
}

static void sink_begin(void* user, const rsx_dispatch* r, u32 prim)
{
    (void)user; (void)prim;
    dc_reset();
    dc.inline_dropped_at_begin = r->inline_dropped;
}

/* A malformed/unbounded group must not render a truncated primitive. */
#define ENG_MAX_IMMEDIATE_VERTICES 4096u
static void sink_immediate_vertex(void* user, const rsx_dispatch* r)
{
    (void)user;
    dc.n_packets++;
    if (!dc.fetch_ok) return;
    if (dc.n_immediate == ENG_MAX_IMMEDIATE_VERTICES) {
        dc.fetch_ok = 0;
        return;
    }
    if (dc.n_immediate == dc.cap_immediate) {
        const u32 next = dc.cap_immediate ? dc.cap_immediate * 2u : 64u;
        void* p = realloc(dc.immediate, (size_t)next * sizeof(*dc.immediate));
        if (!p) { dc.fetch_ok = 0; return; }
        dc.immediate = p;
        dc.cap_immediate = next;
    }
    for (u32 attr = 0; attr < RSX_DSP_NUM_VERTEX_ATTR; attr++) {
        float* value = dc.immediate[dc.n_immediate][attr];
        rsx_dsp_vertex_default(r, attr, value);
        /* The legacy default getter treats all-zero words as unwritten.
         * Direct and folded constants may explicitly set W/alpha to zero. */
        const u32 base = (0x1C00u + attr * 16u) >> 2;
        if (r->seen[base] || r->seen[base + 1] ||
            r->seen[base + 2] || r->seen[base + 3])
            memcpy(value, &r->regs[base], 16u);
    }
    dc.n_immediate++;
}

static void sink_draw_arrays(void* user, const rsx_dispatch* r, u32 first, u32 count)
{
    (void)user; (void)r;
    dc.n_packets++;
    if (dc.n_arr >= ENG_MAX_BATCHES) return;
    dc.arr[dc.n_arr].first = first;
    dc.arr[dc.n_arr].count = count;
    dc.n_arr++;
}

/* INLINE_ARRAY delivers one finished stream rather than a (first, count)
 * range; queue it as an ordinary consecutive batch and let the fetch plan
 * read the vertices out of it (rsx_vertex_fetch_plan_set_inline). */
static void sink_inline_array(void* user, const rsx_dispatch* r,
                              const u8* data, u32 bytes)
{
    (void)user;
    /* Record source presence even when its declaration or length is invalid,
     * so mixed immediate/inline groups cannot draw a partial prefix. */
    dc.inl = data;
    dc.inl_bytes = bytes;
    const u32 stride = rsx_vertex_inline_layout(r, NULL);
    if (!stride || bytes < stride) return;
    dc.n_packets++;
    if (dc.n_arr >= ENG_MAX_BATCHES) return;
    dc.arr[dc.n_arr].first = 0;
    dc.arr[dc.n_arr].count = bytes / stride;
    dc.n_arr++;
}

static void sink_draw_index(void* user, const rsx_dispatch* r, u32 first, u32 count)
{
    (void)user; (void)r;
    dc.n_packets++;
    if (dc.n_idx >= ENG_MAX_BATCHES) return;
    dc.idx[dc.n_idx].first = first;
    dc.idx[dc.n_idx].count = count;
    dc.n_idx++;
}

/* Which texture units this draw binds, and from where: a unit naming a
 * registered colour surface samples that live target rather than guest
 * memory (every post-process, shadow and reflection in a PS3 title is a
 * render-to-texture read back through a texture unit), a unit naming a
 * tracked zeta in DEPTH24_D8 samples its snapshot, and everything else is a
 * guest upload (rsx_live_draw.c:5986-6062). */
/* A direct copy is valid only for the entire matching physical sample
 * layout. Reinterpreted, swizzled, mipmapped and subrectangle aliases need a
 * different conversion and must not silently sample stale guest bytes. */
static int eng_color_feedback_compatible(const eng_surface* s,
                                          const rsx_dsp_texture* t,
                                          const rsx_dsp_surface* sf)
{
    const u32 base = t->format & 0x9fu;
    u32 bpp = 0, color = 0;
    switch (s->fmt) {
    case RSX_BE_FMT_R8G8B8A8:        if (base == 0x85u) { bpp = 4; color = 8; } break;
    case RSX_BE_FMT_R16G16B16A16F:   if (base == 0x9au) { bpp = 8; color = 11; } break;
    case RSX_BE_FMT_R32G32B32A32F:   if (base == 0x9bu) { bpp = 16; color = 12; } break;
    case RSX_BE_FMT_R32F:            if (base == 0x9cu) { bpp = 4; color = 13; } break;
    default: break;
    }
    if (!bpp || sf->color_format != color || sf->raster_type != 1 ||
        !(t->format & 0x20u) || t->dimension != 2 ||
        t->cubemap || t->mipmaps > 1 || t->depth > 1 ||
        t->width != s->w || t->height != s->h) return 0;
    const u64 row = (u64)s->w * bpp;
    const u64 sp = s->pitch ? s->pitch : row;
    const u64 tp = t->pitch ? t->pitch : row;
    return row && sp >= row && tp == sp;
}

static u32 eng_color_feedback_failure(u32 unit, const eng_surface* s,
                                       const rsx_dsp_texture* t)
{
    static u32 logs;
    rsx_dsp_surface sf;
    rsx_dsp_get_surface(&g.rsx, &sf);
    if (PS3_LOG_FIRST(logs, 8))
        fprintf(stderr, "[rsx engine] rejected colour feedback unit %u: "
                "target %ux%u fmt%u pitch%u, texture %ux%u fmt%02X pitch%u "
                "dim%u levels%u cube%u color%u raster%u\n", unit, s->w, s->h, (u32)s->fmt,
                s->pitch, t->width, t->height, t->format, t->pitch,
                t->dimension, t->mipmaps, t->cubemap, sf.color_format, sf.raster_type);
    return ENG_INVALID;
}

/* PS3RECOMP_ENG_FEEDBACK_PER_PASS=1 (off by default): own-target samples in
 * one pass share a snapshot (eng_feedback_shared). Without it every such
 * sample takes its own. */
static int eng_feedback_per_pass(void)
{
    static int on = -1;
    if (on < 0) { const char* e = getenv("PS3RECOMP_ENG_FEEDBACK_PER_PASS"); on = e && *e && atoi(e) != 0; }
    return on;
}

/* Note the colour target set and zeta a draw or clear goes to: a change from
 * the last one starts a new pass (g.pass_serial). The zeta is told apart by
 * its location and offset registers, which is all a clear has to hand without
 * creating the target; a change of the zeta's format alone does not start a
 * pass. */
static void eng_pass_note(const u32* targets, u32 n_targets)
{
    rsx_dsp_surface sf;
    rsx_dsp_get_surface(&g.rsx, &sf);
    int same = g.pass_serial && g.pass_n == n_targets &&
               g.pass_zloc == sf.zeta_location && g.pass_zoff == sf.zeta_offset;
    for (u32 k = 0; same && k < n_targets; k++) same = g.pass_targets[k] == targets[k];
    if (same) return;
    g.pass_serial++;
    g.pass_n = n_targets;
    memcpy(g.pass_targets, targets, n_targets * sizeof(u32));
    g.pass_zloc = sf.zeta_location;
    g.pass_zoff = sf.zeta_offset;
}

/* Whether surface `s`'s own-target copy may serve another sample. Only with
 * PS3RECOMP_ENG_FEEDBACK_PER_PASS=1; by default it never does.
 *
 * A host pass cannot sample a colour attachment it is writing (Metal), so a
 * draw that samples the target it draws into reads a copy of it, and the copy
 * used to be taken again for every such draw. A frame that draws a few
 * hundred sprites into a full-size scene target, with two fragment programs
 * sampling that target, then copies the whole target a few hundred times.
 *
 * Opted in, the copy is made once per pass and shared by every own-target
 * sample in it, so it shows the target as it was at the pass's first such
 * draw, not as the draws before it in the same pass left it. A new pass (the
 * colour set or zeta changed, or a frame was presented), a clear of the
 * target and a guest write into it each retire the copy. The copy is
 * released only when replaced or with its surface, never while a queued draw
 * could still name it: a backend retires a released handle only after the
 * draws recorded against it are encoded. */
static int eng_feedback_shared(const eng_surface* s)
{
    return eng_feedback_per_pass() && s->feedback && s->feedback_pass &&
           s->feedback_pass == g.pass_serial;
}

/* A texture naming a render target's address at a SMALLER size with the
 * target's pitch reads only the top-left corner -- on the RSX a texture is
 * just a (width, height, pitch) window on memory. Heavenly Sword renders each
 * comic-panel shot (Chapter 1-4) into the corner of its full-size HDR, bloom
 * and tone-map buffers and reads them back at the panel's size. Bound as the
 * whole target, every panel's luminance average took in stale pixels beyond
 * the panel (its exposure blew out: white panels) and its composite stretched
 * the whole buffer into the panel. The corner is copied to a texture of
 * exactly that size (reused until the target is drawn to again).
 * PS3RECOMP_ENG_SUBRECT=0: sample the whole target as before. */
static u32 eng_subrect_copy(eng_surface* s, const rsx_dsp_texture* t)
{
    static int on = -1;
    if (on < 0) { const char* e = getenv("PS3RECOMP_ENG_SUBRECT"); on = !(e && *e == '0'); }
    if (!on || !g.be->color_snapshot_rect) return 0;
    if (t->dimension != 2 || t->cubemap || t->mipmaps > 1 || !t->width || !t->height) return 0;
    if (t->width > s->w || t->height > s->h) return 0;
    if (t->width == s->w && t->height == s->h) return 0;      /* the whole target */
    if (t->pitch && s->pitch && t->pitch != s->pitch) return 0; /* a different layout */
    if (s->sub && s->sub_w == t->width && s->sub_h == t->height && s->sub_serial == s->color_serial)
        return s->sub;
    const u32 copy = g.be->color_snapshot_rect(g.be->user, s->handle, t->width, t->height);
    if (!copy) return 0;
    if (s->sub) g.be->texture_release(g.be->user, s->sub);
    s->sub = copy; s->sub_w = t->width; s->sub_h = t->height; s->sub_serial = s->color_serial;
    { static u32 said;
      if (PS3_LOG_FIRST(said, 4))
          fprintf(stderr, "[rsx engine] texture %ux%u over the corner of target 0x%08X %ux%u: copied\n",
                  t->width, t->height, s->offset, s->w, s->h); }
    return copy;
}

/* One sampled unit, the long way. Returns 0, or ENG_INVALID when the draw has
 * to be dropped (eng_color_feedback_failure). *plain_ix: the texture cache
 * entry the handle came from when the unit was resolved by the plain lookup at
 * the end with no surface at its address, else ENG_INVALID. */
static u32 sink_bind_unit(u32 u, const rsx_dsp_texture* tp,
                          const u32* target_slots, u32 n_targets, u32 current_zslot,
                          u32 feedback[RSX_BE_MAX_COLOR_TARGETS],
                          u32 textures[RSX_BE_MAX_TEXTURES],
                          rsx_be_sampler_desc samplers[RSX_BE_MAX_TEXTURES], u32* plain_ix)
{
    const rsx_dsp_texture t = *tp;
    *plain_ix = ENG_INVALID;
    {
        eng_decode_sampler(t.filter, t.wrap, t.control0, &samplers[u]);
        samplers[u].border = eng_border_class(t.format, t.border_color);

        int sampled = -1, own = 0, surface_at = -1;
        /* DXT data is never a render target's output: no surface colour
         * format is block-compressed, so whatever a compressed texture names
         * came from memory. Matching it against a target at the same offset
         * found the current colour target and dropped the draw as an
         * incompatible feedback read (a 16x16 DXT1 texture over a 1280x720
         * target in Resistance: Fall of Man). Neither colour nor depth
         * surfaces are looked up for it. */
        const u32 base_fmt = t.format & RSX_TEX_FMT_BASE_MASK & ~(u32)RSX_TEX_FMT_UNNORM;
        const int compressed = base_fmt == RSX_TEX_FMT_DXT1 ||
                               base_fmt == RSX_TEX_FMT_DXT23 ||
                               base_fmt == RSX_TEX_FMT_DXT45;
        for (u32 i = 0; i < g.n_surfaces && !compressed; i++) {
            if (!g.surfaces[i].handle || g.surfaces[i].location != t.location ||
                g.surfaces[i].offset != t.offset)
                continue;
            surface_at = (int)i;
            g.surfaces[i].last_use = g.frames;
            /* A current attachment requires an ordered immutable copy; it
             * cannot be sampled directly while the host pass writes it. */
            for (u32 k = 0; k < n_targets; k++) if (target_slots[k] == i) own = 1;
            if (own) break;
            sampled = (int)i;
            break;
        }
        /* The depth at this address, when it was written after any colour
         * there: a depth-only pass names its zeta as a colour target too. */
        int zsrc = -1;
        for (u32 i = 0; i < g.n_zdepths && !compressed; i++) {
            const eng_zdepth* z = &g.zdepths[i];
            if (z->location != t.location || z->offset != t.offset || !z->depth_serial)
                continue;
            if (surface_at < 0 || z->depth_serial > g.surfaces[surface_at].color_serial) {
                zsrc = (int)i;
                g.zdepths[i].last_use = g.frames;
            }
            break;
        }
        if (zsrc >= 0) {
            /* DEPTH24_D8 keeps the backend's own snapshot when it has one;
             * anything else goes through guest memory. */
            if (base_fmt == RSX_TEX_FMT_DEPTH24_D8 && current_zslot != (u32)zsrc) {
                const u32 snap = eng_zdepth_snapshot((u32)zsrc, t.width, t.height);
                if (snap) { textures[u] = snap; return 0; }
            }
            const u32 conv = eng_zdepth_as_color((u32)zsrc, &t);
            if (conv) { textures[u] = conv; return 0; }
            if (eng_zdepth_to_guest((u32)zsrc)) {
                textures[u] = eng_texture_slot(t.location, t.offset, t.format,
                                               t.width, t.height, t.mipmaps, t.pitch,
                                               (int)t.cubemap, t.remap & 0xFFFFu,
                                       (t.dimension == 3 && !t.cubemap) ? t.depth : 1u);
                return 0;
            }
        }
        if (own && zsrc < 0 && g.be->color_snapshot) {
            eng_surface* s = &g.surfaces[surface_at];
            rsx_dsp_surface sf;
            rsx_dsp_get_surface(&g.rsx, &sf);
            if (!eng_color_feedback_compatible(s, &t, &sf))
                return eng_color_feedback_failure(u, s, &t);
            u32 k = 0;
            while (k < n_targets && target_slots[k] != (u32)surface_at) k++;
            if (k == n_targets) return eng_color_feedback_failure(u, s, &t);
            if (!feedback[k] && eng_feedback_shared(s)) feedback[k] = s->feedback;
            if (!feedback[k]) {
                const u32 copy = g.be->color_snapshot(g.be->user, s->handle);
                if (!copy) return eng_color_feedback_failure(u, s, &t);
                if (s->feedback) g.be->texture_release(g.be->user, s->feedback);
                s->feedback = feedback[k] = copy;
                s->feedback_pass = g.pass_serial;
            }
            if (g.be->surface_view) {
                textures[u] = g.be->surface_view(g.be->user, feedback[k],
                                               t.remap & 0xffffu, t.format);
                if (!textures[u]) return eng_color_feedback_failure(u, s, &t);
            } else if ((t.remap & 0xffffu) == 0xaae4u) {
                textures[u] = feedback[k];
            } else {
                return eng_color_feedback_failure(u, s, &t);
            }
            return 0;
        }
        if (sampled >= 0 && zsrc < 0 &&
            g.surfaces[sampled].fmt == RSX_BE_FMT_R8G8B8A8 &&
            eng_format_reinterprets_rgba8(base_fmt) &&
            eng_surface_to_guest((u32)sampled)) {
            textures[u] = eng_texture_slot(t.location, t.offset, t.format,
                                           t.width, t.height, t.mipmaps, t.pitch,
                                           (int)t.cubemap, t.remap & 0xFFFFu,
                                       (t.dimension == 3 && !t.cubemap) ? t.depth : 1u);
            return 0;
        }
        /* A cube map over render targets: the title renders its six faces
         * as separate surfaces (Heavenly Sword's 64x64 FP16 ambient cube) and
         * samples them as one cube. A surface view is 2D and a cube sampler
         * found nothing in it, so the draw read the transparent-black
         * placeholder -- no ambient light, every shadow pure black. Store
         * every surface inside the cube's span to guest memory and decode the
         * cube from there, as the RSX reads it. PS3RECOMP_ENG_CUBE_RT=0: off. */
        if (sampled >= 0 && zsrc < 0 && t.cubemap) {
            static int cube_rt = -1;
            if (cube_rt < 0) { const char* e = getenv("PS3RECOMP_ENG_CUBE_RT"); cube_rt = !(e && *e == '0'); }
            const u32 face = t.pitch ? t.pitch * t.height : 0;
            if (cube_rt && face) {
                /* The whole cube, mip chains included: with mips a face is
                 * 127 rows of the pitch (64+32+...+1), not 64. Spanning only
                 * 6 x 64 rows stored faces 0-2 and left faces 3-5 stale in
                 * guest memory -- dark ambient light from those directions
                 * (crushed shade in 1-4's snow). PS3RECOMP_ENG_CUBE_SPAN=0:
                 * the old span, for an A/B. */
                static int full_span = -1;
                if (full_span < 0) { const char* e = getenv("PS3RECOMP_ENG_CUBE_SPAN"); full_span = !(e && *e == '0'); }
                const u32 span = full_span
                    ? eng_texture_span(t.format, t.width, t.height, t.mipmaps, t.pitch, 1)
                    : 6u * ((face + 127u) & ~127u);
                int ok = 1;
                for (u32 i = 0; i < g.n_surfaces && ok; i++) {
                    const eng_surface* c = &g.surfaces[i];
                    if (!c->handle || c->location != t.location ||
                        c->offset < t.offset || c->offset >= t.offset + span) continue;
                    ok = eng_surface_to_guest(i);
                }
                if (ok) {
                    /* RSX_ENG_CUBE_DUMP=<file> (debug): write the cube's raw guest
                     * bytes (6 faces) once, plus which surfaces covered it. */
                    {
                      /* looked up once: this line runs for every bind of the ambient cube (about 1,360 a picture in 5-1).
                       * On Windows the lookup (a lock and a search of the whole environment) was 7 % of the render thread of
                       * an i7-9750H; on the PS5 it was 0.2 to 0.3 ms of it (flights 220 to 239, samples) */
                      static int dumped, asked; static const char* dp;
                      if (!asked) { asked = 1; dp = getenv("RSX_ENG_CUBE_DUMP"); }
                      if (dp && *dp && !dumped && g.frames > 600) {
                        dumped = 1;
                        const u8* raw = eng_guest_ptr(NULL, t.location, t.offset, span);
                        FILE* f = raw ? fopen(dp, "wb") : NULL;
                        if (f) { fwrite(raw, 1, span, f); fclose(f); }
                        for (u32 i = 0; i < g.n_surfaces; i++) {
                            const eng_surface* c = &g.surfaces[i];
                            if (c->handle && c->location == t.location && c->offset >= t.offset &&
                                c->offset < t.offset + span)
                                fprintf(stderr, "[cube dump] surface %u at 0x%08X\n", i, c->offset);
                        }
                        fprintf(stderr, "[cube dump] %s: 0x%08X span %u face %u pitch %u\n",
                                dp, t.offset, span, face, t.pitch);
                      } }
                    static u32 said;
                    if (PS3_LOG_FIRST(said, 4))
                        fprintf(stderr, "[rsx engine] cube texture %u:0x%08X %ux%u fmt %02X over"
                                        " render targets: decoded from guest memory\n",
                                t.location, t.offset, t.width, t.height, t.format);
                    textures[u] = eng_texture_slot(t.location, t.offset, t.format,
                                                   t.width, t.height, t.mipmaps, t.pitch,
                                                   1, t.remap & 0xFFFFu, 1u);
                    return 0;
                }
            }
        }
        if (sampled >= 0) {
            const u32 sub = zsrc < 0 ? eng_subrect_copy(&g.surfaces[sampled], &t) : 0;
            const u32 src = sub ? sub : g.surfaces[sampled].handle;
            const u32 view = g.be->surface_view
                ? g.be->surface_view(g.be->user, src, t.remap & 0xFFFFu, t.format)
                : 0;
            textures[u] = view ? view : src;
            return 0;
        }
        if (base_fmt == RSX_TEX_FMT_DEPTH24_D8) {
            for (u32 i = 0; i < g.n_zdepths; i++)
                if (g.zdepths[i].location == t.location &&
                    g.zdepths[i].offset == t.offset && current_zslot != i) {
                    g.zdepths[i].last_use = g.frames;
                    const u32 snap = eng_zdepth_snapshot(i, t.width, t.height);
                    if (snap) textures[u] = snap;
                    break;
                }
            if (textures[u]) return 0;
        }
        u32 ix = ENG_INVALID;
        textures[u] = eng_texture_slot_ix(t.location, t.offset, t.format,
                                          t.width, t.height, t.mipmaps, t.pitch,
                                          (int)t.cubemap, t.remap & 0xFFFFu,
                                          (t.dimension == 3 && !t.cubemap) ? t.depth : 1u, &ix);
        if (surface_at < 0 && textures[u]) *plain_ix = ix;
    }
    return 0;
}

/* PS3RECOMP_ENG_TEX_ONCE: what a unit resolved by the plain lookup needs to be
 * bound again without the long path (see the switch's comment). */
typedef struct {
    u32 valid, table_gen, tex_ix;
    rsx_dsp_texture key;            /* the unit's decoded registers: all the long path reads besides the tables */
    rsx_be_sampler_desc samp;
} eng_bind_memo;
#define ENG_BIND_MEMO_SLOTS 1024u
static eng_bind_memo s_bind_memo[ENG_BIND_MEMO_SLOTS];

static u32 sink_bind_textures(const u32* target_slots, u32 n_targets,
                              u32 current_zslot, u32 tex_used,
                              u32 textures[RSX_BE_MAX_TEXTURES],
                              rsx_be_sampler_desc samplers[RSX_BE_MAX_TEXTURES])
{
    u32 mask = 0;
    u32 feedback[RSX_BE_MAX_COLOR_TARGETS] = {0};
    const int once = eng_tex_once();
    eng_pass_note(target_slots, n_targets);
    for (u32 u = 0; u < RSX_BE_MAX_TEXTURES; u++) {
        /* A unit left enabled by an earlier draw but not sampled by this
         * program is skipped: resolving it would cost a cache check, and an
         * aliased surface a store to guest memory, for nothing. */
        if (once && !((tex_used >> u) & 1u)) continue;     /* before the decode's copy; off: the old order */
        rsx_dsp_texture t;
        eng_get_texture(u, &t);
        if (!t.enabled || !((tex_used >> u) & 1u)) continue;
        mask |= 1u << u;
        if (!once) {
            u32 ix;
            const u32 r = sink_bind_unit(u, &t, target_slots, n_targets, current_zslot,
                                         feedback, textures, samplers, &ix);
            if (r) return r;
            continue;
        }
        /* Keyed by what the unit's registers decode to (the unit's number only
         * says where the answer goes), so a texture bound on any unit by any
         * earlier draw is found. The memo stands while the three tables and
         * this frame's content check of the entry are what they were. A use
         * before the entry's check this frame, or after the engine rewrote its
         * bytes (eng_textures_touch), takes the long path, which does the check. */
        eng_bind_memo* const bm = &s_bind_memo[(t.offset >> 7 ^ t.offset >> 17 ^ t.format * 0x9E37u ^ t.width * 31u ^
                                                t.height ^ t.location << 9 ^ t.filter >> 13 ^ t.wrap * 7u ^ t.control0 >> 7) &
                                               (ENG_BIND_MEMO_SLOTS - 1u)];
        const int memo_ok = bm->valid && bm->table_gen == s_table_gen && !memcmp(&bm->key, &t, sizeof t) &&
                            bm->tex_ix < g.n_textures && g.textures[bm->tex_ix].handle &&
                            g.textures[bm->tex_ix].last_hash_frame == g.frames;
        s_texonce.binds++;
        if (memo_ok && once == 1) {
            eng_texture* const e = &g.textures[bm->tex_ix];
            samplers[u] = bm->samp;
            e->last_use_serial = ++g.texture_use_serial;      /* as eng_texture_slot's hit path */
            textures[u] = e->handle;
            s_texonce.hits++;
            continue;
        }
        u32 ix;
        const u32 r = sink_bind_unit(u, &t, target_slots, n_targets, current_zslot,
                                     feedback, textures, samplers, &ix);
        if (memo_ok) {      /* check mode: the long path must have done exactly what the memo says */
            s_texonce.checks++;
            if (r) eng_tex_once_mismatch("the long path dropped the draw", u, 0, r);
            else if (ix != bm->tex_ix) eng_tex_once_mismatch("cache entry", u, bm->tex_ix, ix);
            else if (memcmp(&samplers[u], &bm->samp, sizeof bm->samp))
                eng_tex_once_mismatch("sampler", u, bm->samp.wrap_s, samplers[u].wrap_s);
        }
        if (r) return r;
        /* Remember it when the plain lookup resolved it and no depth target
         * sits at its address either (with or without a write so far). */
        bm->valid = 0;
        if (ix != ENG_INVALID) {
            int zaddr = 0;
            for (u32 i = 0; i < g.n_zdepths && !zaddr; i++)
                zaddr = g.zdepths[i].location == t.location && g.zdepths[i].offset == t.offset;
            if (!zaddr) {
                bm->valid = 1; bm->table_gen = s_table_gen; bm->key = t;
                bm->tex_ix = ix; bm->samp = samplers[u];
            }
        }
    }
    return mask;
}

static u32 sink_bind_vertex_textures(
    u32 vtex_mask, u32 textures[RSX_BE_MAX_VERTEX_TEXTURES],
    rsx_be_sampler_desc samplers[RSX_BE_MAX_VERTEX_TEXTURES])
{
    u32 bound = 0;
    for (u32 u = 0; u < RSX_BE_MAX_VERTEX_TEXTURES; u++) {
        if (!((vtex_mask >> u) & 1u)) continue;
        rsx_dsp_vertex_texture vt;
        eng_get_vertex_texture(u, &vt);
        eng_decode_sampler(vt.filter, vt.wrap, vt.control0, &samplers[u]);
        samplers[u].border = eng_border_class(vt.format, vt.border_color);
        /* A vertex unit has no crossbar, so its remap is the identity. */
        textures[u] = eng_texture_slot(vt.location, vt.offset, vt.format,
                                       vt.width, vt.height, vt.mipmaps,
                                       vt.pitch, 0, 0xAAE4u, 1u);
        if (textures[u]) bound |= 1u << u;
    }
    return bound;
}

/* ---- per-pass capture (diagnostic) --------------------------------------- */

/* RSX_ENGINE_PASS_DUMP=<existing dir>: capture the draws pass by pass, from
 * the first draw RSX_ENGINE_PASS_DUMP_AFTER seconds after the engine's first
 * one or, without that, from the frame after the first presented frame of at
 * least RSX_ENGINE_PASS_DUMP_MINDRAWS guest draws (default 1).
 *
 * A pass is a run of draws and clears into one target set and zeta. When the
 * set changes, each colour target of the pass that ended is read back to
 * <dir>/passNNN_tK.ppm, its zeta to <dir>/passNNN_z.pgm (stretched from its
 * smallest to its largest value), and <dir>/passes.txt gets one line: the
 * targets, the zeta and its depth range, the draw and clear counts, each
 * clear's scissor, and the first draw's state and textures. Each texture
 * names the colour surface (S) and the depth target (Z) at its address with
 * the serial of their last write -- the newer one is what was sampled -- or G
 * for guest memory. Each presented surface goes to <dir>/presentNNN.ppm,
 * named after the pass count, and the capture runs on across presents until
 * RSX_ENGINE_PASS_DUMP_MAX passes (default 64). RSX_ENGINE_PASS_DUMP_DRAWS=1
 * also writes one line per draw to <dir>/draws.txt: its pipeline, colour
 * mask, blend, depth state and the textures it samples.
 *
 * The question it answers is which pass of a multi-pass frame first comes out
 * wrong. */
static struct {
    int state;              /* 0 unread, 1 waiting, 2 capturing, 3 done/off */
    const char* dir;
    u32 min_draws;
    u32 after_s;
    u32 max_passes;
    const char* trigger;    /* RSX_ENGINE_PASS_DUMP_TRIGGER */
    u32 every, skip;        /* RSX_ENGINE_PASS_DUMP_EVERY: one frame in N (state 4 = between) */
    u32 trigger_frame;
    time_t start;
    FILE* index;
    FILE* draws_log;        /* RSX_ENGINE_PASS_DUMP_DRAWS: one line a draw */
    u32 pass;
    int open;
    u32 n_targets, targets[RSX_BE_MAX_COLOR_TARGETS], zslot;
    u32 draws, clears;
    char first[2048];
} s_pd;

/* RSX_GEO_ASK's exact form: the whole next frame, pass by pass, into <dir>, with the raw values of every big target and
 * depth buffer beside the pictures (<name>.raw), so that two ways of drawing can be compared bit by bit. */
static char s_pd_ask[480]; static volatile int s_pd_asked; static int s_pd_one;
void rsx_draw_engine_dump_frame(const char* dir)
{
    if (__atomic_load_n(&s_pd_asked, __ATOMIC_ACQUIRE)) return;
    snprintf(s_pd_ask, sizeof s_pd_ask, "%s", dir);
    __atomic_store_n(&s_pd_asked, 1, __ATOMIC_RELEASE);
}
static void pd_raw(const char* path, const void* p, size_t n)
{
    char nm[1100];
    if (!s_pd_one || n < 1000000u) return;
    snprintf(nm, sizeof nm, "%s.raw", path);
    FILE* f = fopen(nm, "wb");
    if (f) { fwrite(p, 1, n, f); fclose(f); }
}
static int pd_open_index(void)
{
    char path[1024];
    snprintf(path, sizeof path, "%s/passes.txt", s_pd.dir);
    s_pd.index = fopen(path, "w");
    if (!s_pd.index) { s_pd.state = 3; return 0; }
    if (getenv("RSX_ENGINE_PASS_DUMP_DRAWS")) {
        snprintf(path, sizeof path, "%s/draws.txt", s_pd.dir);
        s_pd.draws_log = fopen(path, "w");
    }
    s_pd.state = 2;
    s_pd.open = 0;
    return 1;
}

static int pd_capturing(void)
{
    if (s_pd.state == 0) {
        s_pd.dir = getenv("RSX_ENGINE_PASS_DUMP");
        const char* m = getenv("RSX_ENGINE_PASS_DUMP_MINDRAWS");
        s_pd.min_draws = m ? (u32)strtoul(m, NULL, 0) : 1u;
        const char* a = getenv("RSX_ENGINE_PASS_DUMP_AFTER");
        s_pd.after_s = a ? (u32)strtoul(a, NULL, 0) : 0u;
        /* RSX_ENGINE_PASS_DUMP_TRIGGER=<path>: start when that file appears
         * (checked once a frame) -- a pilot fires it at the moment. */
        s_pd.trigger = getenv("RSX_ENGINE_PASS_DUMP_TRIGGER");
        /* RSX_ENGINE_PASS_DUMP_EVERY=<n>: capture one whole frame in n, so the
         * pass budget spans n times as long -- a moment that cannot be timed. */
        const char* ev = getenv("RSX_ENGINE_PASS_DUMP_EVERY");
        s_pd.every = ev ? (u32)strtoul(ev, NULL, 0) : 1u;
        if (!s_pd.every) s_pd.every = 1u;
        const char* x = getenv("RSX_ENGINE_PASS_DUMP_MAX");
        s_pd.max_passes = x ? (u32)strtoul(x, NULL, 0) : 64u;
        s_pd.start = time(NULL);
        s_pd.state = (s_pd.dir && *s_pd.dir) ? 1 : 3;
    }
    if (s_pd.state == 1 && s_pd.trigger && *s_pd.trigger && s_pd.trigger_frame != g.frames) {
        s_pd.trigger_frame = g.frames;
        FILE* t = fopen(s_pd.trigger, "rb");
        if (t) {
            fclose(t);
            if (pd_open_index())
                fprintf(s_pd.index, "from a draw of frame %u, on trigger %s\n", g.frames, s_pd.trigger);
        }
    }
    if (s_pd.state == 1 && s_pd.after_s &&
        difftime(time(NULL), s_pd.start) >= (double)s_pd.after_s && pd_open_index())
        fprintf(s_pd.index, "from a draw of frame %u, %u s in\n", g.frames, s_pd.after_s);
    return s_pd.state == 2;
}

static float pd_half(u16 h)
{
    const u32 e = (h >> 10) & 0x1Fu, m = h & 0x3FFu;
    float v;
    if (e == 0)       v = (float)m / 16777216.0f;              /* m * 2^-24 */
    else if (e == 31) v = m ? 0.0f : 65504.0f;
    else {
        v = (1.0f + (float)m / 1024.0f);
        for (u32 i = e; i > 15; i--) v *= 2.0f;
        for (u32 i = e; i < 15; i++) v *= 0.5f;
    }
    return (h & 0x8000u) ? -v : v;
}

static u8 pd_unit(float v)
{
    if (!(v > 0.0f)) return 0;
    if (v >= 1.0f) return 255;
    return (u8)(v * 255.0f + 0.5f);
}

/* One colour surface to a binary PPM, alpha dropped, floats clamped to [0,1]. */
static void pd_write_surface(u32 slot, const char* path)
{
    const eng_surface* s = &g.surfaces[slot];
    u32 bpp;
    switch (s->fmt) {
    case RSX_BE_FMT_R8G8B8A8:      bpp = 4;  break;
    case RSX_BE_FMT_R16G16B16A16F: bpp = 8;  break;
    case RSX_BE_FMT_R32G32B32A32F: bpp = 16; break;
    case RSX_BE_FMT_R32F:          bpp = 4;  break;
    default: return;
    }
    if (!s->handle || !s->w || !s->h || !g.be->readback) return;
    u8* raw = (u8*)malloc((size_t)s->w * s->h * bpp);
    u8* rgb = (u8*)malloc((size_t)s->w * s->h * 3u);
    FILE* f = (raw && rgb) ? fopen(path, "wb") : NULL;
    if (f) {
        memset(raw, 0, (size_t)s->w * s->h * bpp);
        g.be->submit_and_wait(g.be->user, RSX_BE_FLUSH_GUEST_REFERENCE);
        g.be->readback(g.be->user, s->handle, 0, 0, s->w, s->h, raw, s->w * bpp);
        for (size_t i = 0; i < (size_t)s->w * s->h; i++) {
            const u8* p = raw + i * bpp;
            u8* o = rgb + i * 3u;
            if (s->fmt == RSX_BE_FMT_R8G8B8A8) {
                o[0] = p[0]; o[1] = p[1]; o[2] = p[2];
            } else if (s->fmt == RSX_BE_FMT_R16G16B16A16F) {
                for (u32 c = 0; c < 3; c++) {
                    u16 h; memcpy(&h, p + c * 2u, 2);
                    o[c] = pd_unit(pd_half(h));
                }
            } else if (s->fmt == RSX_BE_FMT_R32G32B32A32F) {
                for (u32 c = 0; c < 3; c++) {
                    float v; memcpy(&v, p + c * 4u, 4);
                    o[c] = pd_unit(v);
                }
            } else {
                float v; memcpy(&v, p, 4);
                o[0] = o[1] = o[2] = pd_unit(v);
            }
        }
        if (s->fmt == RSX_BE_FMT_R32F && s_pd.index) {
            /* the real values, which the clamped image cannot show */
            float mn = 3.4e38f, mx = -3.4e38f; double sum = 0; size_t n = 0;
            for (size_t i = 0; i < (size_t)s->w * s->h; i++) {
                float v; memcpy(&v, raw + i * 4u, 4);
                if (v != v) continue;
                if (v < mn) mn = v;
                if (v > mx) mx = v;
                sum += v; n++;
            }
            fprintf(s_pd.index, "  R32F %s: min %g max %g mean %g\n", path, mn, mx,
                    n ? sum / (double)n : 0.0);
        }
        pd_raw(path, raw, (size_t)s->w * s->h * bpp);
        fprintf(f, "P6\n%u %u\n255\n", s->w, s->h);
        fwrite(rgb, 1, (size_t)s->w * s->h * 3u, f);
        fclose(f);
    }
    free(raw);
    free(rgb);
}

/* A depth target to a greyscale PPM, stretched from its smallest to its
 * largest value so a shallow range still shows; the range goes to the index. */
static void pd_write_depth(u32 zslot, const char* path, float* lo_out, float* hi_out)
{
    const eng_zdepth* z = &g.zdepths[zslot];
    *lo_out = *hi_out = -1.0f;
    if (!g.be->depth_readback || !z->handle) return;
    const u32 w = z->used_w && z->used_w < z->w ? z->used_w : z->w;
    const u32 h = z->used_h && z->used_h < z->h ? z->used_h : z->h;
    float* d = (float*)malloc((size_t)w * h * sizeof(float));
    u8* px = (u8*)malloc((size_t)w * h);
    FILE* f = (d && px) ? fopen(path, "wb") : NULL;
    if (f) {
        g.be->submit_and_wait(g.be->user, RSX_BE_FLUSH_GUEST_REFERENCE);
        if (g.be->depth_readback(g.be->user, z->handle, 0, 0, w, h, d, w * 4u) == 0) {
            float lo = 1.0f, hi = 0.0f;
            for (size_t i = 0; i < (size_t)w * h; i++) {
                if (d[i] < lo) lo = d[i];
                if (d[i] > hi) hi = d[i];
            }
            const float span = hi > lo ? hi - lo : 1.0f;
            for (size_t i = 0; i < (size_t)w * h; i++)
                px[i] = (u8)((d[i] - lo) / span * 255.0f);
            pd_raw(path, d, (size_t)w * h * 4u);
            fprintf(f, "P5\n%u %u\n255\n", w, h);
            fwrite(px, 1, (size_t)w * h, f);
            *lo_out = lo; *hi_out = hi;
        }
        fclose(f);
    }
    free(d);
    free(px);
}

static void pd_close_pass(void)
{
    if (!s_pd.open) return;
    char path[1024];
    fprintf(s_pd.index, "pass %03u: draws %u clears %u |", s_pd.pass, s_pd.draws,
            s_pd.clears);
    for (u32 k = 0; k < s_pd.n_targets; k++) {
        const eng_surface* s = &g.surfaces[s_pd.targets[k]];
        fprintf(s_pd.index, " %c 0x%08X fmt %d %ux%u p%u", 'A' + (int)k, s->offset,
                (int)s->fmt, s->w, s->h, s->pitch);
        snprintf(path, sizeof path, "%s/pass%03u_t%u.ppm", s_pd.dir, s_pd.pass, k);
        pd_write_surface(s_pd.targets[k], path);
    }
    if (s_pd.zslot != ENG_INVALID) {
        float lo, hi;
        snprintf(path, sizeof path, "%s/pass%03u_z.pgm", s_pd.dir, s_pd.pass);
        pd_write_depth(s_pd.zslot, path, &lo, &hi);
        const eng_zdepth* z = &g.zdepths[s_pd.zslot];
        fprintf(s_pd.index, " | zeta 0x%08X p%u depth %.9g..%.9g (%ux%u, written %ux%u)",
                z->offset, z->pitch, lo, hi, z->w, z->h, z->used_w, z->used_h);
    }
    fprintf(s_pd.index, " |%s\n", s_pd.first);
    fflush(s_pd.index);
    s_pd.pass++;
    s_pd.open = 0;
    if (s_pd.pass >= s_pd.max_passes) {
        fprintf(s_pd.index, "stopped after %u passes\n", s_pd.pass);
        fclose(s_pd.index);
        s_pd.index = NULL;
        if (s_pd.draws_log) { fclose(s_pd.draws_log); s_pd.draws_log = NULL; }
        s_pd.state = 3;
        fprintf(stderr, "[rsx engine] pass dump: %u passes written to %s\n",
                s_pd.pass, s_pd.dir);
    }
}

/* PS3RECOMP_ENG_POLY_OFFSET=0: draw without the guest's polygon offset (the
 * behaviour before it was honoured). */
static int eng_poly_offset_on(void)
{
    static int on = -1;
    if (on < 0) {
        const char* e = getenv("PS3RECOMP_ENG_POLY_OFFSET");
        on = !(e && *e && atoi(e) == 0);
    }
    return on;
}

/* A draw (or, with rs NULL, a clear) into this target set: close the pass
 * when the set changed, and describe the first draw of a new one. */
static void pd_note(const u32* targets, u32 n_targets, u32 zslot,
                    const rsx_be_render_state* rs, u32 pipeline, u32 tex_mask)
{
    if (!pd_capturing()) return;
    int same = s_pd.open && s_pd.n_targets == n_targets && s_pd.zslot == zslot;
    for (u32 k = 0; same && k < n_targets; k++) same = s_pd.targets[k] == targets[k];
    if (!same) {
        pd_close_pass();
        s_pd.open = 1;
        s_pd.n_targets = n_targets;
        memcpy(s_pd.targets, targets, n_targets * sizeof(u32));
        s_pd.zslot = zslot;
        s_pd.draws = s_pd.clears = 0;
        s_pd.first[0] = 0;
    }
    if (!rs) {
        s_pd.clears++;
        const u32 h = rsx_dsp_reg(&g.rsx, M_SCISSOR_HORIZONTAL);
        const u32 v = rsx_dsp_reg(&g.rsx, M_SCISSOR_VERTICAL);
        const size_t n = strlen(s_pd.first);
        snprintf(s_pd.first + n, sizeof s_pd.first - n,
                 " [clear after %u draws, scissor %u,%u %ux%u]",
                 s_pd.draws, h & 0xFFFFu, v & 0xFFFFu, h >> 16, v >> 16);
        return;
    }
    if (s_pd.draws_log) {
        fprintf(s_pd.draws_log, "pass %03u draw %u: pipe %u cmask %08X blend %u %X/%X"
                " dt %u dw %u at %u |", s_pd.pass, s_pd.draws, pipeline, rs->color_mask,
                rs->blend_enable, rs->sf_rgb, rs->df_rgb, rs->depth_test, rs->depth_write,
                rs->alpha_test_enable);
        if (rsx_dsp_reg(&g.rsx, M_POLY_OFFSET_FILL) & 1u) {
            const u32 f = rsx_dsp_reg(&g.rsx, M_POLY_OFFSET_FACTOR);
            const u32 b = rsx_dsp_reg(&g.rsx, M_POLY_OFFSET_BIAS);
            float ff, fb;
            memcpy(&ff, &f, sizeof ff);
            memcpy(&fb, &b, sizeof fb);
            fprintf(s_pd.draws_log, " po %g/%g", ff, fb);
        }
        if (rs->depth_bounds_test) {
            const u32 a = rsx_dsp_reg(&g.rsx, M_DEPTH_BOUNDS_MIN), b = rsx_dsp_reg(&g.rsx, M_DEPTH_BOUNDS_MAX);
            float mn, mx;
            memcpy(&mn, &a, 4); memcpy(&mx, &b, 4);
            fprintf(s_pd.draws_log, " dbt %g..%g", mn, mx);
        }
        for (u32 u = 0; u < RSX_BE_MAX_TEXTURES; u++) {
            if (!(tex_mask & (1u << u))) continue;
            rsx_dsp_texture t;
            eng_get_texture(u, &t);
            fprintf(s_pd.draws_log, " t%u %u:0x%08X f%02X %ux%u", u, t.location, t.offset,
                    t.format & 0xFFu, t.width, t.height);
        }
        fprintf(s_pd.draws_log, "\n");
    }
    if (s_pd.draws++) return;

    rsx_dsp_surface sf;
    rsx_dsp_viewport vp;
    rsx_dsp_get_surface(&g.rsx, &sf);
    rsx_dsp_get_viewport(&g.rsx, &vp);
    size_t at = strlen(s_pd.first);
    at += (size_t)snprintf(s_pd.first + at, sizeof s_pd.first - at,
        " rt_sel %u cfmt %u zfmt %u clip %ux%u | pipe %u dt %u dw %u df %u cmask %08X"
        " blend %u %X/%X stencil %u vpz %g+%g |",
        sf.color_target, sf.color_format, sf.depth_format, sf.clip_w, sf.clip_h,
        pipeline, rs->depth_test, rs->depth_write, rs->depth_func, rs->color_mask,
        rs->blend_enable, rs->sf_rgb, rs->df_rgb, rs->stencil_enable,
        vp.scale[2], vp.translate[2]);
    for (u32 u = 0; u < RSX_BE_MAX_TEXTURES && at < sizeof s_pd.first; u++) {
        if (!(tex_mask & (1u << u))) continue;
        rsx_dsp_texture t;
        eng_get_texture(u, &t);
        /* S<n> a colour surface, Z<n> a depth target, each with the serial
         * of its last write: the newer one is what the binding sampled. */
        char src[48] = "G";
        size_t sl = 0;
        for (u32 i = 0; i < g.n_surfaces; i++)
            if (g.surfaces[i].handle && g.surfaces[i].location == t.location &&
                g.surfaces[i].offset == t.offset) {
                sl = (size_t)snprintf(src, sizeof src, "S%u@%llu", i,
                                      (unsigned long long)g.surfaces[i].color_serial);
                break;
            }
        for (u32 i = 0; i < g.n_zdepths; i++)
            if (g.zdepths[i].location == t.location && g.zdepths[i].offset == t.offset) {
                snprintf(src + sl, sizeof src - sl, "%sZ%u@%llu", sl ? "," : "", i,
                         (unsigned long long)g.zdepths[i].depth_serial);
                break;
            }
        at += (size_t)snprintf(s_pd.first + at, sizeof s_pd.first - at,
            " t%u %u:0x%08X f%02X %ux%u p%u%s r%04X zf%u %s", u, t.location, t.offset,
            t.format & 0xFFu, t.width, t.height, t.pitch, t.cubemap ? " cube" : "",
            t.remap & 0xFFFFu, t.wrap >> 28, src);
    }
}

/* RSX_ASK_DATA=1: beside the exact frame of RSX_GEO_ASK, <dir>/draws.bin: what every draw into a colour target was given
 * (constants, state, textures, and its vertices as the CPU converts them), one record a draw, to compare two frames
 * draw by draw. Written after the draw is recorded; reads only. */
typedef struct {
    u32 magic, pass, draw, pipeline, prim, refs, verts, stride, occ, cuts, vp_bytes, fp_bytes, geo, hit, tex_mask, vtex_mask;
    u32 n_attr, attrs[16], tex[16][4], handles[16], sampler_hash, rs_hash, poly_en, poly_f, poly_b, stencil_ref, db_lo, db_hi, scissor[4];
    u64 fp_hash, used_hash;                     /* used_hash: the resident copy this draw was drawn from, 0 without one */
} pd_rec;
static FILE* s_pd_bin; static int s_pd_bin_on = -1;
static u64 pd_hash(const void* p, size_t n)
{
    const u8* b = (const u8*)p; u64 h = 14695981039346656037ull;
    for (size_t i = 0; i < n; i++) h = (h ^ b[i]) * 1099511628211ull;
    return h;
}
static void pd_bin_close(void) { if (s_pd_bin) { fclose(s_pd_bin); s_pd_bin = NULL; } }
static int pd_bin_wanted(u32 color_mask)
{
    if (s_pd_bin_on < 0) { const char* v = getenv("RSX_ASK_DATA"); s_pd_bin_on = v && *v == '1'; }
    if (!s_pd_bin_on || !s_pd_one || s_pd.state != 2 || !color_mask) return 0;
    if (!s_pd_bin) {
        char nm[1100]; snprintf(nm, sizeof nm, "%s/draws.bin", s_pd.dir);
        s_pd_bin = fopen(nm, "wb");
        if (s_pd_bin) setvbuf(s_pd_bin, NULL, _IOFBF, 1u << 20);
    }
    return s_pd_bin != NULL;
}

/* Called on every present: arm on the first frame heavy enough when no delay
 * was asked for, and while capturing, close the pass in progress and write
 * the presented surface. */
static void pd_present(u32 presented)
{
    if (s_pd.state == 0) pd_capturing();
    if (s_pd_one && s_pd.state == 2 && (s_pd.open || s_pd.pass)) {     /* the one frame asked for is complete (a present without draws is none) */
        pd_close_pass(); pd_bin_close();
        if (s_pd.index) { fclose(s_pd.index); s_pd.index = NULL; }
        if (s_pd.draws_log) { fclose(s_pd.draws_log); s_pd.draws_log = NULL; }
        s_pd.state = 3;
        fprintf(stderr, "[geo-ask] frame written, %u passes: %s\n", s_pd.pass, s_pd.dir);
        __atomic_store_n(&s_pd_asked, 0, __ATOMIC_RELEASE);
        return;
    }
    if (s_pd.state == 3 && __atomic_load_n(&s_pd_asked, __ATOMIC_ACQUIRE)) {
        s_pd_one = 1; s_pd.dir = s_pd_ask; s_pd.max_passes = 100000u; s_pd.pass = 0; s_pd.every = 1;
        if (!pd_open_index()) __atomic_store_n(&s_pd_asked, 0, __ATOMIC_RELEASE);
        return;
    }
    if (s_pd.state == 1 && !s_pd.after_s && !(s_pd.trigger && *s_pd.trigger) &&
        g.guest_draws >= s_pd.min_draws) {
        if (pd_open_index())
            fprintf(s_pd.index, "frame %u (after a frame of %u guest draws)\n",
                    g.frames + 1, g.guest_draws);
        return;
    }
    if (s_pd.state == 2) {
        char path[1024];
        pd_close_pass();
        if (s_pd.state != 2) return;               /* that pass was the last */
        snprintf(path, sizeof path, "%s/present%03u.ppm", s_pd.dir, s_pd.pass);
        pd_write_surface(presented, path);
        fprintf(s_pd.index, "present%03u: surface %u 0x%08X, %u guest draws\n",
                s_pd.pass, presented, g.surfaces[presented].offset, g.guest_draws);
        fflush(s_pd.index);
        if (s_pd.every > 1) { s_pd.state = 4; s_pd.skip = s_pd.every - 1u; }
        return;
    }
    if (s_pd.state == 4 && --s_pd.skip == 0) {
        s_pd.state = 2;                            /* capture the next frame */
        s_pd.open = 0;
        fprintf(s_pd.index, "(skipped %u frames) at frame %u\n", s_pd.every - 1u, g.frames + 1);
    }
}

/* The guest scissor intersected with a w x h target, as out[x, y, w, h] in
 * the target's sample grid. The nv40 reset is a full 4096x4096 window and a
 * never-written register reads 0 here, which is no scissor: only a real game
 * scissor narrows anything (the scissor intersection in rsx_live_draw.c's
 * sink_end_impl). A register the game WROTE with a zero width or height is a
 * different thing, an empty scissor, and comes back as a zero-sized rectangle:
 * the draw is dropped (sink_end) and a clear does nothing. A game's empty
 * gauge fill (a long quad cut down to the gauge's value) is exactly that, and
 * drawn unclipped it ran to the edge of the screen. The D3D12 path takes the
 * scissor as written when either register was; here only a register written
 * with a zero dimension makes it empty, so a title that writes one register
 * and never the other keeps drawing as before. */
static void eng_scissor_rect(const rsx_dsp_surface* sf, u32 w, u32 h, u32 out[4])
{
    u32 sx = 0, sy = 0, sw = w, sh = h;
    const u32 hr = rsx_dsp_reg(&g.rsx, M_SCISSOR_HORIZONTAL);
    const u32 vr = rsx_dsp_reg(&g.rsx, M_SCISSOR_VERTICAL);
    /* The scissor is in pixels: scale it to the sample grid. */
    const u32 gx = (hr & 0xFFFFu) * sf->aa_sx, gw = (hr >> 16) * sf->aa_sx;
    const u32 gy = (vr & 0xFFFFu) * sf->aa_sy, gh = (vr >> 16) * sf->aa_sy;
    const int written_empty =
        (gw == 0 && g.rsx.seen[M_SCISSOR_HORIZONTAL >> 2]) ||
        (gh == 0 && g.rsx.seen[M_SCISSOR_VERTICAL >> 2]);
    if (written_empty) {
        sw = sh = 0;
    } else if (gw > 0 && gh > 0) {
        u32 right = sx + sw, bottom = sy + sh;
        if (gx > sx) sx = gx;
        if (gy > sy) sy = gy;
        if (gx + gw < right)  right = gx + gw;
        if (gy + gh < bottom) bottom = gy + gh;
        sw = right > sx ? right - sx : 0;
        sh = bottom > sy ? bottom - sy : 0;
    }
    out[0] = sx; out[1] = sy; out[2] = sw; out[3] = sh;
}

/* What a CLEAR_SURFACE may write in a w x h target: the surface clip from
 * the origin, then the scissor, as for a draw. Returns 0 when nothing is
 * left, 1 for the whole target, 2 for part of it (out[] the rectangle).
 *
 * Resistance: Fall of Man's co-op split screen renders both views into one
 * 2x1 antialiased 1280x720 scene target: the scissor on the left half (0,0
 * 640x720), a colour and depth clear and player 1's view, then the scissor
 * on the right half (640,0 640x720), a clear and player 2's view. Cleared
 * whole, the second clear wiped player 1's view, and only the HUD, drawn
 * later into the display buffer, was left on that side. */
static int eng_clear_rect(const rsx_dsp_surface* sf, u32 w, u32 h, u32 out[4])
{
    const u32 cw = sf->clip_w && sf->clip_w < w ? sf->clip_w : w;
    const u32 ch = sf->clip_h && sf->clip_h < h ? sf->clip_h : h;
    eng_scissor_rect(sf, cw, ch, out);
    if (!out[2] || !out[3]) return 0;
    /* Only a scissor narrower than the clip makes a clear partial. A clip
     * smaller than the target alone (a 1280x720 composite pass clearing the
     * 2560x720 zeta of a 2x1 antialiased scene, every frame) stays a whole
     * clear as before: as a partial one it cost every frame a pass of its
     * own, and Resistance's campaign fell from ~30 fps to ~1. */
    const int whole = out[0] == 0 && out[1] == 0 && out[2] >= cw && out[3] >= ch;
    if (whole) { out[0] = out[1] = 0; out[2] = w; out[3] = h; return 1; }
    /* PS3RECOMP_ENG_RECT_CLEAR=0: every clear whole, as before. */
    static int on = -1;
    if (on < 0) { const char* e = getenv("PS3RECOMP_ENG_RECT_CLEAR"); on = !(e && *e && atoi(e) == 0); }
    if (!on) { out[0] = out[1] = 0; out[2] = w; out[3] = h; return 1; }
    return 2;
}

static void eng_log_rect_clear(const char* what, const u32 rc[4], u32 w, u32 h)
{
    static u32 logs = 0;
    if (PS3_LOG_FIRST(logs, 8))
        fprintf(stderr, "[rsx engine] %s clear limited to %u,%u %ux%u of a %ux%u target\n",
                what, rc[0], rc[1], rc[2], rc[3], w, h);
}

/* The vp_pointsize row for the draw being recorded; see rsx_vp_decompiler.h. */
static void eng_point_row(float row[RSX_VP_POINT_SIZE_ROW_FLOATS])
{
    const u32 bits = rsx_dsp_reg(&g.rsx, M_POINT_SIZE);
    float size;
    memcpy(&size, &bits, sizeof size);
    row[0] = size;
    row[1] = (rsx_dsp_reg(&g.rsx, M_VERTEX_OUTPUT_MASK) & RSX_VP_OUTPUT_MASK_POINT_SIZE) ? 1.0f : 0.0f;
    row[2] = RSX_VP_POINT_SIZE_MAX;
    row[3] = 0.0f;
}

/* PS3RECOMP_ENG_GEO_INPLACE (0 / unset: off, as before): geometry the game keeps in the RSX's local memory is
 * read there by the vertex shader, as the RSX does: no cache lookup, no hash, no conversion, no copy.
 *   =1  the game's own strips, its index bytes read in place too
 *   =2  the same vertices, but the triangle list today's path makes (rebuilt every draw, for picture comparisons)
 * A draw takes this path only if every attribute is an array in local memory with plain per-vertex stepping,
 * offset and stride multiples of 4, and it is one triangle strip or list, unindexed or with 16-bit local
 * indices, base index 0 and cut value 0xFFFF or no cuts. Everything else goes the old way, counted by reason.
 * PS3RECOMP_ENG_GEO_RAW=1 (with the above): arrays in main memory too, which the game rewrites every frame: the vertices
 * a draw uses are copied as they are when the draw is walked (no hash, no conversion) and decoded by the same shader.
 * Also quads, points, lists with the restart switch on but no cut, and 16-bit indices in main memory.
 * PS3RECOMP_ENG_GEO_CHECK=1: every draw is converted and drawn the old way, uncached, and the qualifying ones are
 * also decoded in place and compared bit by bit (rsx_vk_inplace.h). RSX_GEO_AB=<s>: turns of s seconds. */
enum { GEO_OK, GEO_NOT_READY, GEO_PRIM, GEO_SOURCE, GEO_DEFAULT_ATTR, GEO_MAIN_ATTR, GEO_DIVIDER, GEO_ALIGN,
       GEO_RANGE, GEO_IDX32, GEO_IDX_MAIN, GEO_BASE, GEO_CUT, GEO_PIECES, GEO_RAW, GEO_REASONS };
static const char* const s_geo_names[GEO_REASONS] = { "in place", "not ready", "primitive", "inline/immediate", "constant attribute",
    "vertices in main memory", "divider", "alignment", "range", "32-bit indices", "indices in main memory", "base index", "cut value", "several pieces", "raw copy" };
/* check: 1 always, 2 only in the turns of RSX_GEO_TURNS with the letter k (chk: now). every: one qualifying draw in so many. */
static struct { int mode, now, check, ab, raw, chk; u32 every, pick; u64 n[GEO_REASONS], cold, verts; double t0; u32 frames0; u32* occ; u32 cap_occ; u32* ids; u32 cap_ids; } s_geo = { -1 };

static double eng_now_ms(void);
static int eng_geo_mode(void)
{
    if (s_geo.mode < 0) {
        const char* e = getenv("PS3RECOMP_ENG_GEO_INPLACE"); const char* c = getenv("PS3RECOMP_ENG_GEO_CHECK");
        const char* a = getenv("RSX_GEO_AB");
        s_geo.mode = e ? atoi(e) : 0;
        if (s_geo.mode < 0 || s_geo.mode > 2) s_geo.mode = 0;
        s_geo.now = s_geo.mode;
        s_geo.check = s_geo.mode && c ? (atoi(c) >= 2 ? 2 : atoi(c) == 1) : 0;
        { const char* v = getenv("PS3RECOMP_ENG_GEO_CHECK_EVERY"); s_geo.every = v && atoi(v) > 1 ? (u32)atoi(v) : 1u; }
        s_geo.ab = a ? atoi(a) : 0;
        { const char* w = getenv("PS3RECOMP_ENG_GEO_RAW"); s_geo.raw = w && *w == '1'; }
        if (s_geo.mode) fprintf(stderr, "[geo] geometry in place: mode %d%s%s\n", s_geo.mode, s_geo.raw ? ", main memory copied raw" : "", s_geo.check == 2 ? ", compared with today's way in the turns k" : s_geo.check ? ", checked, not drawn" : "");
    }
    return s_geo.mode;
}
/* For picture comparisons (RSX_GEO_ASK, the backend, between two frames): which way from the next frame on. */
void rsx_draw_engine_geo_now(int way) { if (eng_geo_mode() && way >= 0 && way <= 2) s_geo.now = way; }
/* This frame's turn: decided at a frame's start, never inside one. */
static int eng_geo_turn(void)
{
    static u32 frame = 0xFFFFFFFFu; static int on = 1; static double t0 = -1.0;
    if (s_geo.ab <= 0 || s_geo.check == 1) return 1;
    if (frame != g.frames) {
        frame = g.frames;
        const double now = eng_now_ms();
        if (t0 < 0.0) t0 = now;
        const int was = on;
        on = ((u64)((now - t0) / (s_geo.ab * 1000.0)) & 1u) != 0;
        if (on != was) fprintf(stderr, "[geo-ab] %s\n", on ? "on" : "off");
    }
    return on;
}
static void eng_geo_report(void)
{
    const double now = eng_now_ms();
    if (!s_geo.t0) { s_geo.t0 = now; s_geo.frames0 = g.frames; return; }
    if (now - s_geo.t0 < 1000.0) return;
    const double f = g.frames > s_geo.frames0 ? (double)(g.frames - s_geo.frames0) : 1.0;
    fprintf(stderr, "[geo] per frame:");
    for (u32 i = 0; i < GEO_REASONS; i++) if (s_geo.n[i]) fprintf(stderr, " %s %.1f;", s_geo_names[i], (double)s_geo.n[i] / f);
    fprintf(stderr, " %.0f frames\n", f);
    if (g.be->inplace_report) g.be->inplace_report(g.be->user);
    memset(s_geo.n, 0, sizeof s_geo.n);
    s_geo.t0 = now; s_geo.frames0 = g.frames;
}

/* How far the GPU is, in the game's own frame references (SET_REFERENCE). seen: walked by the render thread;
 * done: everything recorded before it has completed. Written on the render thread, read by the game's. */
static volatile u32 s_ref_seen, s_ref_done;
static volatile int s_ref_ask;
/* A draw that reads the game's memory in place may still be on the GPU while put differs from done: put counts such draws
 * as the engine decides on them, done is put as of the last time the GPU was idle after everything handed to it.
 * With the backend's calls on another thread (s_staged), put and the reference travel with the calls (eng_ref_pass, in
 * order), and what counts as done is only what had come through when the GPU was idle. */
static volatile u32 s_inp_put, s_inp_done;
static u32 s_ref_passed, s_inp_passed;      /* the drawing thread's */
static volatile int s_staged;
static void eng_geo_late_all(void);
int rsx_draw_engine_inplace_live(void) { return __atomic_load_n(&s_inp_put, __ATOMIC_ACQUIRE) != __atomic_load_n(&s_inp_done, __ATOMIC_ACQUIRE); }
void rsx_draw_engine_set_staged(int on)     /* with every call made and the other thread asleep */
{
    s_ref_passed = s_ref_seen; s_inp_passed = s_inp_put; eng_geo_late_all();
    s_staged = on;
}
static void eng_ref_pass(u64 ref, u64 put) { s_ref_passed = (u32)ref; s_inp_passed = (u32)put; }
volatile unsigned long long g_rsx_guard_waits, g_rsx_guard_us;      /* hs_geo_guard.cpp */
void rsx_draw_engine_note_ref(u32 v)
{
    __atomic_store_n(&s_ref_seen, v, __ATOMIC_RELEASE);
    if (s_staged) g.be->in_order(g.be->user, eng_ref_pass, v, s_inp_put);
}
static void eng_geo_late_idle(void);
void rsx_draw_engine_gpu_idle(void) 
{
    eng_geo_late_idle();
    if (!s_staged) { s_ref_passed = s_ref_seen; s_inp_passed = s_inp_put; }
    __atomic_store_n(&s_inp_done, s_inp_passed, __ATOMIC_RELEASE);
    __atomic_store_n(&s_ref_done, s_ref_passed, __ATOMIC_RELEASE);
}
u32  rsx_draw_engine_gpu_ref(void) { return __atomic_load_n(&s_ref_done, __ATOMIC_ACQUIRE); }
u32  rsx_draw_engine_seen_ref(void) { return __atomic_load_n(&s_ref_seen, __ATOMIC_ACQUIRE); }
void rsx_draw_engine_ask_gpu(void) { __atomic_store_n(&s_ref_ask, 1, __ATOMIC_RELEASE); }
/* Render thread, between commands: a game thread waits for the GPU (hs_geo_guard.cpp). */
void rsx_draw_engine_serve_gpu(void)
{
    if (!__atomic_load_n(&s_ref_ask, __ATOMIC_RELAXED) || !__atomic_exchange_n(&s_ref_ask, 0, __ATOMIC_ACQ_REL)) return;
    if (g.ready && g.be && g.be->submit_and_wait) g.be->submit_and_wait(g.be->user, 0u);
}

/* RSX_GEO_TURNS=<seconds>:<letters> (measurement): ways of handling geometry in turns inside one run, in the order of
 * the letters, again and again: t one place in the cache (as released), c four places (needs PS3RECOMP_ENG_VC_WAYS=4),
 * n read in place (needs PS3RECOMP_ENG_GEO_INPLACE=1), k drawn today's way (four places) while one qualifying draw in
 * PS3RECOMP_ENG_GEO_CHECK_EVERY is also read in place and compared (needs PS3RECOMP_ENG_GEO_CHECK=2); k also makes the
 * programs the turns n will need. If the port counts turns of its own (g_rsx_turn_clock: native main's, HS_PN_AB) one of
 * ours is one of its, and the seconds here do not matter. Every second a "[geo1]" line. The first 1.5 s of a turn are not counted. One "[turn]" line a
 * turn: the render thread's busy time a frame, of it its waits for the GPU and the window, and the geometry block:
 * look = keys, hashing, lookups or the decision; convert = fetch, conversion, index list, storing; draw = the backend's
 * draw with its upload or raw copy, less waits inside. Main's processor time a frame if the port gives it. */
extern volatile unsigned long long g_rsx_walker_busy_qpc;
extern unsigned long long g_rsx_vk_wait_qpc;
extern double rsx_vk_qpc_per_ms(void);
extern void rsx_vk_wait_mine(void);
extern unsigned long long g_rsx_vk_wait_kind[3], g_rsx_gpu_ns, g_rsx_gpu_cbs;
u64 (*g_rsx_turn_main_wait)(void);      /* counter ticks main has stood in its end-of-frame wait for the render thread */
u64 (*g_rsx_turn_main_cycles)(void);
volatile u32 g_rsx_turn_clock;           /* the port's turn number, 0 = it has none */
volatile int g_rsx_turn_native = -1;     /* and what it is: 1 native main, 0 the old code */
volatile int g_rsx_turn_geo;             /* our letter now, for the port's turn line; 0 = no turns, '-' = in place asked for but not available */
static struct { int on; double secs; char ways[24]; u32 n, at, count, clk; u64 look0, conv0, draw0, draws0, refs0, asked0, wait_in0; double t0, m0; int warm; u32 f0; u64 look, conv, draw, draws, asked, refs, wait_in, tk0, busy0, wait0, main0, mw0, asked1, kind0[3], gpu0, cbs0; u32 ref0, empty, fl0; } s_turn = { -1 };
extern u32 cellGcm_flip_request_count(void);
/* May the GPU read the game's memory? HS_GEO_RIGHTS: unset or 1 = the pages' rights are looked at when the memory has been
 * imported and as each turn begins (without turns: every 600 presents); one page without them, or any call that changes a
 * protection in between, and nothing is read in place until the next look: today's way, and the log says so (flights 243
 * and 244 died of one such page). 2 = nothing is refused, but every draw read in place is held against the books, for the
 * PC's emulation. HS_GEO_WALK=1: with that look, the GPU reads the whole range itself, a megabyte at a time, each named
 * in the log before it is read. */
extern unsigned ps3_gpu_range_check(const char* when);              /* runtime/spu/spu_vm_pagemap.c */
extern u32 ps3_gpu_range_lost(u32 ea, u32 bytes);
extern volatile unsigned g_ps3_gpu_range_calls, g_ps3_gpu_range_ok;
static struct { int mode, refused, walk; u64 seen, lost, turns; } s_rights = { -1 };
static int eng_rights_mode(void)
{
    if (s_rights.mode < 0) {
        const char* e = getenv("HS_GEO_RIGHTS"); s_rights.mode = e && *e == '2' ? 2 : 1;
        e = getenv("HS_GEO_WALK"); s_rights.walk = e && *e == '1';
    }
    return s_rights.mode;
}
static int eng_rights_ok(void)
{
    if (eng_rights_mode() == 2) return 1;
    if (!s_rights.refused && g_ps3_gpu_range_calls != g_ps3_gpu_range_ok) {
        s_rights.refused = 1;
        fprintf(stderr, "[geo-rights] a protection changed since the last look (calls %u): nothing is read in place until the next one\n", g_ps3_gpu_range_calls);
    }
    return !s_rights.refused;
}
static void eng_rights_look(const char* when, char way)
{
    if (!s_geo.mode) return;
    eng_rights_mode();
    if (g.be && g.be->inplace_ready) g.be->inplace_ready(g.be->user);      /* the import, once: with the first look, before any draw needs it */
    const unsigned bad = ps3_gpu_range_check(when);
    s_rights.refused = bad && s_rights.mode != 2;
    if (bad && (way == 'n' || way == 'k')) {
        s_rights.turns++;
        fprintf(stderr, "[geo-rights] %s: %s\n", when, s_rights.refused ? "IN PLACE REFUSED for this turn, today's way" : "would be refused (HS_GEO_RIGHTS=2: goes on)");
    }
    if (!bad && s_rights.walk && g.be && g.be->inplace_walk) g.be->inplace_walk(g.be->user, when);
}
static void eng_geo_span(const u8* p, u32 n, int cut, u32* lo, u32* hi);
/* HS_GEO_RIGHTS=2: does this draw read a page that has lost the GPU's rights? */
static void eng_rights_draw(const rsx_be_inplace* d, u32 nslots)
{
    u32 lo = d->first, hi = d->first + d->count - 1u, bad = 0;
    if (!d->count) return;
    s_rights.seen++;
    if (d->indexed) {
        const u8* p = d->index_raw ? d->range[d->index_raw - 1u].p : vm_base + 0xC0000000u + d->index_offset;
        eng_geo_span(p, d->count, d->restart != 0, &lo, &hi); hi &= 0x7FFFFFFFu;
        if (!d->index_raw) bad = ps3_gpu_range_lost(0xC0000000u + d->index_offset, d->count * 2u);
        if (lo > hi) return;
    }
    for (u32 k = 0; k < nslots && !bad; k++) {
        if (d->raw[k]) continue;
        const u32 st = (d->addr[k] >> 26) << 2, at = 0xC0000000u + ((d->addr[k] & 0x3FFFFFFu) << 2);
        bad = ps3_gpu_range_lost(at + lo * st, (hi - lo) * st + 16u);
    }
    if (bad && s_rights.lost++ < 12u)
        fprintf(stderr, "[geo-rights] the draw %llu read in place reads the page %08X, whose GPU rights an SPU transfer has taken away on the PS5\n", (unsigned long long)s_rights.seen, bad);
}
/* 0: no turn n in the letters, its programs are never needed; 1: the turns k build them; 2: HS_GEO_WARM=1, every turn does */
static int eng_geo_warm(void)
{
    static int m = -1;
    if (m < 0) { const char* e = getenv("HS_GEO_WARM"); m = !strchr(s_turn.ways, 'n') ? 0 : e && *e == '1' ? 2 : 1; }
    return m;
}
static void eng_turn_set(char w)
{
    { char when[40]; snprintf(when, sizeof when, "turn %u = %c", s_turn.count + 1u, w); eng_rights_look(when, w); }
    s_geo.now = w == 'n' || (w == 'k' && s_geo.check == 2) ? 1 : 0;
    s_geo.chk = w == 'k';
    s_vcw.now = w == 't' ? 1 : s_vcw.max;
    g_rsx_turn_geo = s_rights.refused && (w == 'n' || w == 'k') ? '-' : w;
}
/* Once a second while RSX_GEO_TURNS is on: the turn, how many draws went which way, the comparison, the guard, the time. */
static void eng_geo_line(double now, int close)
{
    static double t; static u32 fl; static u64 n0[GEO_REASONS], cold0, c0[6], lk, cv, dr, wi, as; static unsigned long long busy, gw, gu;
    u64 c[6] = { 0 };
    if (t > 0.0 && now - t < (close ? 100.0 : 1000.0)) return;
    if (g.be->inplace_counts) g.be->inplace_counts(g.be->user, c);
    const u32 f = cellGcm_flip_request_count() - fl;
    if (t > 0.0 && f && s_turn.asked > as) {
        const double ms = now - t, q = rsx_vk_qpc_per_ms() * f; static u64 tk0; const u64 tk = ENG_TICKS();
        const double k = tk0 && tk > tk0 ? ms / (double)(tk - tk0) / f : 0.0; tk0 = tk;
        const u64 in = s_geo.n[GEO_OK] - n0[GEO_OK], raw = s_geo.n[GEO_RAW] - n0[GEO_RAW], all = s_turn.asked - as;
        const int drawn = s_geo.now && !s_geo.chk;
        if (s_geo.now && !in && !raw && s_geo.n[GEO_NOT_READY] != n0[GEO_NOT_READY]) g_rsx_turn_geo = '-';
        fprintf(stderr, "[geo1] %c main %s: %.2f s, %u flips; a flip: %.0f draws, read in place %.1f, raw copy %.1f (%.3f MB), old path %.1f",
                s_turn.ways[s_turn.at], g_rsx_turn_native < 0 ? "-" : g_rsx_turn_native ? "native" : "old", ms / 1000.0, f, (double)all / f,
                drawn ? (double)in / f : 0.0, drawn ? (double)raw / f : 0.0, (double)(c[0] - c0[0]) / 1048576.0 / f, (double)(drawn ? all - in - raw : all) / f);
        for (u32 i = 0; i < GEO_REASONS; i++) if (i != GEO_OK && i != GEO_RAW && s_geo.n[i] != n0[i]) fprintf(stderr, ", %s %.1f", s_geo_names[i], (double)(s_geo.n[i] - n0[i]) / f);
        fprintf(stderr, "; compared %llu draws, MISMATCHES so far %llu; guard waits %llu, %llu us; render thread %.2f ms a flip, geometry %.2f (look %.2f convert %.2f draw %.2f); new programs %llu in %.1f ms, failed so far %llu; %llu draws today's way while their program is made\n",
                (unsigned long long)(c[1] - c0[1]), (unsigned long long)c[2], g_rsx_guard_waits - gw, g_rsx_guard_us - gu, (double)(g_rsx_walker_busy_qpc - busy) / q,
                (double)(s_turn.look - lk + s_turn.conv - cv + s_turn.draw - dr) * k - (double)(s_turn.wait_in - wi) / q, (double)(s_turn.look - lk) * k, (double)(s_turn.conv - cv) * k,
                (double)(s_turn.draw - dr) * k - (double)(s_turn.wait_in - wi) / q, (unsigned long long)(c[3] - c0[3]), (double)(c[4] - c0[4]) / rsx_vk_qpc_per_ms(), (unsigned long long)c[5], (unsigned long long)(s_geo.cold - cold0));
        if (s_geo.now && s_rights.refused) fprintf(stderr, "[geo-rights] in place REFUSED in this turn: today's way\n");
        if (s_rights.mode == 2) fprintf(stderr, "[geo-rights] draws read in place %llu, of them from pages without the GPU's rights %llu\n", (unsigned long long)s_rights.seen, (unsigned long long)s_rights.lost);
        if (s_geo.chk && g.be->inplace_report) g.be->inplace_report(g.be->user);
    }
    t = now; fl += f; memcpy(n0, s_geo.n, sizeof n0); cold0 = s_geo.cold; memcpy(c0, c, sizeof c0); lk = s_turn.look; cv = s_turn.conv; dr = s_turn.draw; wi = s_turn.wait_in; as = s_turn.asked;
    busy = g_rsx_walker_busy_qpc; gw = g_rsx_guard_waits; gu = g_rsx_guard_us;
}
volatile unsigned long g_rsx_draws_asked, g_rsx_presents_empty;       /* HS_FRAME_COUNTS */
static void eng_turns_frame(void)
{
    { static unsigned long last; if (g_rsx_draws_asked == last) g_rsx_presents_empty = g_rsx_presents_empty + 1; last = g_rsx_draws_asked; }
    if (s_turn.on < 0) {
        const char* e = getenv("RSX_GEO_TURNS"); const char* c = e ? strchr(e, ':') : NULL;
        s_turn.on = 0;
        if (!c || atof(e) < 2.0) return;
        s_turn.secs = atof(e);
        for (c++; *c && s_turn.n < sizeof s_turn.ways - 1u; c++) if (*c == 't' || *c == 'c' || *c == 'n' || *c == 'k') s_turn.ways[s_turn.n++] = *c;
        if (!s_turn.n) return;
        eng_geo_mode(); eng_vc_mode();
        rsx_vk_wait_mine();
        s_turn.on = 1; s_turn.t0 = eng_now_ms(); eng_turn_set(s_turn.ways[0]);
        fprintf(stderr, "[turn] %.0f s each: %s; places %d, in place %s\n", s_turn.secs, s_turn.ways, s_vcw.max, s_geo.mode ? "possible" : "OFF, n means t");
        return;
    }
    if (!s_turn.on) { static u32 n; if (s_geo.mode > 0 && ++n % 600u == 0u) eng_rights_look("600 presents later", 'n'); return; }
    const double now = eng_now_ms();
    const u32 clk = g_rsx_turn_clock;
    const int over = clk || s_turn.clk ? clk != s_turn.clk : now - s_turn.t0 >= s_turn.secs * 1000.0;
    eng_geo_line(now, over);
    if (s_turn.warm) { s_turn.empty += s_turn.asked == s_turn.asked1; s_turn.asked1 = s_turn.asked; }     /* a present with no draw since the one before */
    if (!s_turn.warm && now - s_turn.t0 >= 1500.0) {
        s_turn.warm = 1; s_turn.m0 = now; s_turn.f0 = g.frames;
        s_turn.look0 = s_turn.look; s_turn.conv0 = s_turn.conv; s_turn.draw0 = s_turn.draw; s_turn.asked0 = s_turn.asked;
        s_turn.refs0 = s_turn.refs; s_turn.draws0 = s_turn.draws; s_turn.wait_in0 = s_turn.wait_in;
        s_turn.tk0 = ENG_TICKS(); s_turn.busy0 = g_rsx_walker_busy_qpc; s_turn.wait0 = g_rsx_vk_wait_qpc;
        s_turn.main0 = g_rsx_turn_main_cycles ? g_rsx_turn_main_cycles() : 0;
        for (u32 i = 0; i < 3u; i++) s_turn.kind0[i] = g_rsx_vk_wait_kind[i];
        s_turn.gpu0 = g_rsx_gpu_ns; s_turn.cbs0 = g_rsx_gpu_cbs; s_turn.fl0 = cellGcm_flip_request_count();
        s_turn.ref0 = s_ref_seen; s_turn.empty = 0; s_turn.asked1 = s_turn.asked;
        s_turn.mw0 = g_rsx_turn_main_wait ? g_rsx_turn_main_wait() : 0;
    }
    if (!over) return;
    const u32 fr = g.frames - s_turn.f0;
    if (s_turn.warm && fr && now > s_turn.m0) {
        const double ms = now - s_turn.m0, tk = (double)(ENG_TICKS() - s_turn.tk0) / ms * fr, qp = rsx_vk_qpc_per_ms() * fr;
        const double wait = (double)(g_rsx_vk_wait_qpc - s_turn.wait0) / qp, win = (double)(s_turn.wait_in - s_turn.wait_in0) / qp;
        const u64 asked = s_turn.asked - s_turn.asked0, refs = s_turn.refs - s_turn.refs0, draws = s_turn.draws - s_turn.draws0;
        const u64 mc = g_rsx_turn_main_cycles ? g_rsx_turn_main_cycles() - s_turn.main0 : 0;
        fprintf(stderr, "[turn] %u %c: %u frames, %.3f ms a frame; render thread busy %.3f, of it waiting for GPU and window %.3f; "
                        "geometry: look %.3f convert %.3f draw %.3f; %.0f draws; main's processor time %.3f, its wait for the render thread %.3f; asked for %.1f draws, %.0f vertex numbers, not drawn %.2f; the game's own frames %u, presents without a draw %u\n",
                s_turn.count, s_turn.ways[s_turn.at], fr, ms / fr, (double)(g_rsx_walker_busy_qpc - s_turn.busy0) / qp, wait,
                (double)(s_turn.look - s_turn.look0) / tk, (double)(s_turn.conv - s_turn.conv0) / tk, (double)(s_turn.draw - s_turn.draw0) / tk - win, (double)draws / fr, (double)mc / tk,
                g_rsx_turn_main_wait ? (double)(g_rsx_turn_main_wait() - s_turn.mw0) / qp : 0.0,
                (double)asked / fr, (double)refs / fr, (double)(asked - draws) / fr, s_ref_seen - s_turn.ref0, s_turn.empty);
        const double sec = ms / 1000.0, kq = rsx_vk_qpc_per_ms();
        fprintf(stderr, "[turn2] %u %c: per second: flips %.2f, draws %.0f, vertex numbers %.0f; render thread %.1f ms; its waits: window and presents %.2f, next command buffer still on the GPU %.2f, for all %.2f; "
                        "GPU at the draws %.1f ms in %.0f command buffers\n",
                s_turn.count, s_turn.ways[s_turn.at], (cellGcm_flip_request_count() - s_turn.fl0) / sec, (double)asked / sec, (double)refs / sec,
                (double)(g_rsx_walker_busy_qpc - s_turn.busy0) / kq / sec, (double)(g_rsx_vk_wait_kind[0] - s_turn.kind0[0]) / kq / sec,
                (double)(g_rsx_vk_wait_kind[1] - s_turn.kind0[1]) / kq / sec, (double)(g_rsx_vk_wait_kind[2] - s_turn.kind0[2]) / kq / sec,
                (double)(g_rsx_gpu_ns - s_turn.gpu0) / 1e6 / sec, (double)(g_rsx_gpu_cbs - s_turn.cbs0) / sec);
    }
    s_turn.count++; s_turn.at = clk ? (clk - 1u) % s_turn.n : (s_turn.at + 1u) % s_turn.n; s_turn.clk = clk; s_turn.t0 = now; s_turn.warm = 0;
    eng_turn_set(s_turn.ways[s_turn.at]);
}

/* The lowest and highest of n big-endian 16-bit indices. cut: 0xFFFF is no vertex; hi's top bit says that one is there. */
static void eng_geo_span(const u8* p, u32 n, int cut, u32* lo, u32* hi)
{
    u16 a = 0xFFFFu, b = 0, c = 0;          /* b: highest plus one, so that 0xFFFF counts as nothing */
    for (u32 i = 0; i < n; i++) {
        u16 v; memcpy(&v, p + i * 2u, 2); v = (u16)(v << 8 | v >> 8);
        const u16 w = (u16)(v + 1u);
        a = v < a ? v : a; b = w > b ? w : b; c = v > c ? v : c;
    }
    if (cut) { *lo = a; *hi = (b ? b - 1u : 0u) | (c == 0xFFFFu ? 0x80000000u : 0u); if (!b) *lo = 0xFFFFu; }
    else { *lo = a; *hi = c; }
}
static u32 eng_geo_why(const rsx_vertex_layout_plan* layout, u32 prim, rsx_be_inplace* d)
{
    memset(d, 0, sizeof *d);
    if (!g.be->inplace_ready || !g.be->draw_inplace || !g.be->inplace_ready(g.be->user)) return GEO_NOT_READY;
    if (prim != 5u && prim != 6u && !(s_geo.raw && (prim == 1u || (prim == 8u && dc.n_arr && !dc.n_idx)))) return GEO_PRIM;
    if (dc.n_immediate || dc.inl_bytes || (dc.n_arr && dc.n_idx) || (!dc.n_arr && !dc.n_idx) || !layout->count) return GEO_SOURCE;
    const u32 pieces = dc.n_idx ? dc.n_idx : dc.n_arr;
    if (pieces >= ENG_MAX_BATCHES) return GEO_PIECES;
    const u32 first = dc.n_idx ? dc.idx[0].first : dc.arr[0].first;
    u64 count = 0;
    for (u32 i = 0; i < pieces; i++) {      /* the old path runs the pieces together: the same only if they follow each other */
        const u32 at = dc.n_idx ? dc.idx[i].first : dc.arr[i].first, n = dc.n_idx ? dc.idx[i].count : dc.arr[i].count;
        if (n && at != first + count) return GEO_PIECES;
        count += n;
    }
    if (count > 0xFFFFFu || (u64)first + count > 0xFFFFFFu) return GEO_RANGE;
    u32 top = 0;                            /* the highest vertex number the GPU could fetch */
    u32 lo = first, hi = 0;                 /* the vertices the draw uses, for the raw copy; hi 0: not looked at yet */
    const u8* idx = NULL;
    if (dc.n_idx) {
        rsx_dsp_index_array ia;
        rsx_dsp_get_index_array(&g.rsx, &ia);
        if (ia.is_u32) return GEO_IDX32;
        if (ia.location && !s_geo.raw) return GEO_IDX_MAIN;
        if (rsx_dsp_vertex_data_base_index(&g.rsx)) return GEO_BASE;
        int cuts = rsx_dsp_restart_index_enabled(&g.rsx, 0) != 0;
        if (cuts && (rsx_dsp_restart_index(&g.rsx) != 0xFFFFu || (prim != 6u && !s_geo.raw))) return GEO_CUT;
        const u64 at = (u64)ia.offset + (u64)first * 2u;
        if ((at & 1u) || at + count * 2u > 0x0F900000u) return GEO_RANGE;
        if (s_geo.raw) {
            idx = eng_fetch_ptr(NULL, ia.location ? RSX_LOCATION_MAIN : RSX_LOCATION_LOCAL, (u32)at, (u32)count * 2u);
            if (!idx) return GEO_RANGE;
            if (cuts && prim != 6u) {       /* a list with the switch on: the same as off if no index cuts */
                eng_geo_span(idx, (u32)count, 1, &lo, &hi);
                if (hi & 0x80000000u) return GEO_CUT;
                cuts = 0;
            }
            if (ia.location) {
                d->range[0].p = idx; d->range[0].ea = cellGcmResolveLocated(0, (u32)at); d->range[0].bytes = (u32)count * 2u;
                d->n_raw = d->index_raw = 1;
            }
        }
        d->indexed = 1; d->restart = (u32)cuts; d->index_offset = (u32)at;
        top = 0xFFFFu;
    } else {
        if ((u64)first + count > 0xFFFFFu) return GEO_RANGE;
        d->first = first;
        top = count ? first + (u32)count - 1u : first;
    }
    d->count = prim == 5u ? (u32)(count - count % 3u) : prim == 8u ? (u32)count & ~3u : (u32)count;
    d->quads = prim == 8u;
    if (d->quads && (d->count / 4u > 65536u || !d->count)) return GEO_RANGE;
    u32 group_end[RSX_BE_INPLACE_RANGES], group_at[RSX_BE_INPLACE_RANGES], group_stride[RSX_BE_INPLACE_RANGES];
    rsx_vertex_fetch_plan fp;
    rsx_vertex_fetch_plan_init(&fp, &g.rsx, layout, eng_fetch_ptr, NULL);
    d->nslots = layout->count;
    for (u32 k = 0; k < layout->count; k++) {
        const u32 attr = layout->attrs[k];
        const rsx_vertex_fetch_attr* f = &fp.attr[attr];
        if (!f->desc.type || !f->desc.size || !f->elem_size) return GEO_DEFAULT_ATTR;
        if (f->desc.location != RSX_LOCATION_LOCAL && !s_geo.raw) return GEO_MAIN_ATTR;
        if (!rsx_vertex_freq_plain(f->desc.frequency, (fp.divider_mask >> attr) & 1u)) return GEO_DIVIDER;
        if (f->desc.type > 7u || f->desc.size > 4u) return GEO_ALIGN;
        const u32 at = rsx_dsp_resolve_vertex_offset(fp.base_offset, f->desc.offset);
        if ((at & 3u) || (f->stride & 3u) || f->stride > 252u) return GEO_ALIGN;
        d->type[k] = (u8)f->desc.type; d->size[k] = (u8)f->desc.size;
        if (f->desc.location != RSX_LOCATION_LOCAL) {       /* interleaved arrays share one range, whole vertices */
            u32 r = d->index_raw;
            while (r < d->n_raw && !(group_stride[r] == f->stride && f->stride && at / f->stride == group_at[r] / f->stride)) r++;
            if (r == d->n_raw) {
                if (r == RSX_BE_INPLACE_RANGES) return GEO_RANGE;
                d->n_raw++; group_at[r] = at; group_end[r] = at + f->elem_size; group_stride[r] = f->stride;
            }
            if (at < group_at[r]) group_at[r] = at;
            if (at + f->elem_size > group_end[r]) group_end[r] = at + f->elem_size;
            d->raw[k] = (u8)(r + 1u);
            d->addr[k] = at;                                /* made relative below */
            continue;
        }
        if ((u64)at + (u64)top * f->stride + 16u > 0x0F900000u) return GEO_RANGE;
        if (s_geo.raw && eng_tiled(RSX_LOCATION_LOCAL, at + first * (d->indexed ? 0u : f->stride), (u32)(d->indexed ? 0u : count - 1u) * f->stride + f->elem_size)) return GEO_RANGE;
        d->addr[k] = at >> 2 | (f->stride >> 2) << 26;
    }
    if (d->n_raw == d->index_raw) return GEO_OK;
    u64 total = 0;                          /* the backend's room for one draw is 16 MB */
    if (idx) { if (!hi) eng_geo_span(idx, (u32)count, d->restart != 0, &lo, &hi); hi &= 0x7FFFFFFFu; if (lo > hi) return GEO_RANGE; }
    else { lo = first; hi = first + (u32)count - 1u; }
    for (u32 r = d->index_raw; r < d->n_raw; r++) {
        const u32 st = group_stride[r];
        const u64 from = (u64)group_at[r] + (u64)lo * st, to = (u64)group_end[r] + (u64)hi * st;
        if (to > 0x10000000u || to - from > (8u << 20) || (total += to - from) > (14u << 20)) return GEO_RANGE;
        d->range[r].p = eng_fetch_ptr(NULL, RSX_LOCATION_MAIN, (u32)from, (u32)(to - from));
        if (!d->range[r].p) return GEO_RANGE;
        d->range[r].ea = cellGcmResolveLocated(0, (u32)from); d->range[r].bytes = (u32)(to - from);
        for (u32 k = 0; k < layout->count; k++)
            if (d->raw[k] == r + 1u) d->addr[k] = (((d->addr[k] - (u32)from) >> 2) & 0x3FFFFFFu) | (st >> 2) << 26;
    }
    return GEO_RAW;
}

/* PS3RECOMP_ENG_GEO_LATE=1: does the game write a range of local memory that a draw reads in place before the GPU has
 * finished the draw? Every range (indices; vertices from the first to the last one used, attributes of one array
 * together) is hashed when the render thread records its first draw of a batch and again when the GPU has gone idle,
 * before anybody is told so. The window is a little longer than the GPU's reading, so a change is a POSSIBLE early
 * write; no change is a proof, but for bytes written back to what they were. =2: every 20,000th range is spoiled.
 * The records are a ring: n is written by the thread that walks the commands, passed (up to where the draws have been
 * handed to the driver) and done by the one that hands them over, the same one unless s_staged. A range asked for again
 * while its first record is not done keeps the first one's hash and takes its place. */
#define GEO_LATE_CAP 262144u
typedef struct { u32 at, bytes, ref, index; u64 h; const u8* p; double t; u32 gone; } eng_geo_late_rec;
static struct { int on; eng_geo_late_rec* rec; u64* tab; volatile u64 n, done; u64 passed; u64 idles, ranges, bytes, full, draws, planted, changed_v, changed_i, told, serial; double t_last; } s_late = { -1 };
static int eng_geo_late_on(void)
{
    if (s_late.on < 0) {
        const char* e = getenv("PS3RECOMP_ENG_GEO_LATE");
        s_late.on = e ? atoi(e) : 0;
        if (s_late.on) {
            s_late.rec = (eng_geo_late_rec*)malloc(sizeof(eng_geo_late_rec) * GEO_LATE_CAP);
            s_late.tab = (u64*)calloc(GEO_LATE_CAP, sizeof(u64));
            if (!s_late.rec || !s_late.tab) s_late.on = 0;
            else fprintf(stderr, "[geo-late] on%s\n", s_late.on == 2 ? ", with planted changes" : "");
        }
    }
    return s_late.on;
}
static void eng_geo_late_add(u32 at, u32 bytes, u32 index)
{
    if (!bytes) return;
    const u32 k = ((at * 2654435761u) ^ (bytes * 2246822519u)) >> 14;     /* 18 bits: GEO_LATE_CAP */
    const u64 done = __atomic_load_n(&s_late.done, __ATOMIC_ACQUIRE), was = s_late.tab[k];
    if (s_late.n - done >= GEO_LATE_CAP - 1u) { s_late.full++; return; }
    const u8* p = eng_fetch_ptr(NULL, RSX_LOCATION_LOCAL, at, bytes);
    if (!p) { s_late.full++; return; }
    eng_geo_late_rec* r = &s_late.rec[s_late.n & (GEO_LATE_CAP - 1u)];
    eng_geo_late_rec* o = was > done ? &s_late.rec[(was - 1u) & (GEO_LATE_CAP - 1u)] : NULL;
    if (o && (o->at != at || o->bytes != bytes)) o = NULL;
    r->at = at; r->bytes = bytes; r->index = index; r->p = p; r->gone = 0;
    if (o) { r->ref = o->ref; r->t = o->t; r->h = o->h; __atomic_store_n(&o->gone, 1u, __ATOMIC_RELAXED); }
    else {
        r->ref = s_ref_seen; r->t = eng_now_ms(); r->h = eng_vc_hash(1469598103934665603ull, p, bytes);
        if (s_late.on == 2 && ++s_late.serial % 20000u == 0) { r->h ^= 1u; s_late.planted++; }
    }
    __atomic_store_n(&s_late.n, s_late.n + 1u, __ATOMIC_RELEASE);
    s_late.tab[k] = s_late.n;
}
static void eng_geo_late_pass(u64 n, u64 b) { (void)b; s_late.passed = n; }
static void eng_geo_late_draw(const rsx_be_inplace* d)
{
    if (!eng_geo_late_on() || !d->count) return;
    s_late.draws++;
    u32 lo = d->first, hi = d->first + d->count - 1u;
    if (d->indexed) {
        const u8* idx = d->index_raw ? d->range[d->index_raw - 1u].p : eng_fetch_ptr(NULL, RSX_LOCATION_LOCAL, d->index_offset, d->count * 2u);
        if (!idx) { s_late.full++; return; }
        if (!d->index_raw) eng_geo_late_add(d->index_offset, d->count * 2u, 1u);
        eng_geo_span(idx, d->count, d->restart != 0, &lo, &hi);
        hi &= 0x7FFFFFFFu;
        if (lo > hi) return;
    }
    static const u8 elem[8] = { 0, 2, 4, 2, 1, 2, 4, 1 };         /* bytes a component; type 6 is one 32-bit word */
    u32 done = 0;
    for (u32 k = 0; k < d->nslots; k++) {
        if (d->raw[k] || (done >> k & 1u)) continue;
        const u32 st = (d->addr[k] >> 26) << 2, a = (d->addr[k] & 0x3FFFFFFu) << 2;
        u32 from = a, to = a + (d->type[k] == 6u ? 4u : (u32)elem[d->type[k] & 7u] * d->size[k]);
        for (u32 j = k + 1u; j < d->nslots && st; j++) {
            const u32 aj = (d->addr[j] & 0x3FFFFFFu) << 2;
            if (d->raw[j] || (d->addr[j] >> 26) << 2 != st || aj / st != a / st) continue;
            const u32 ej = aj + (d->type[j] == 6u ? 4u : (u32)elem[d->type[j] & 7u] * d->size[j]);
            if (aj < from) from = aj;
            if (ej > to) to = ej;
            done |= 1u << j;
        }
        eng_geo_late_add(from + lo * st, to - from + (hi - lo) * st, 0u);
    }
}
static void eng_geo_late_idle(void)
{
    if (s_late.on <= 0) return;
    if (!s_staged) s_late.passed = s_late.n;
    if (s_late.passed == s_late.done) return;
    const double now = eng_now_ms();
    for (u64 i = s_late.done; i != s_late.passed; i++) {
        const eng_geo_late_rec* r = &s_late.rec[i & (GEO_LATE_CAP - 1u)];
        const u8* p = r->p;
        if (__atomic_load_n(&r->gone, __ATOMIC_RELAXED)) continue;
        s_late.ranges++; s_late.bytes += r->bytes;
        if (p && eng_vc_hash(1469598103934665603ull, p, r->bytes) == r->h) continue;
        if (r->index) s_late.changed_i++; else s_late.changed_v++;
        if (s_late.told++ < 200u)
            fprintf(stderr, "[geo-late] CHANGED %s at C%07X, %u bytes, recorded after reference %u, now %u, batch open for %.2f ms\n",
                    r->index ? "indices" : "vertices", r->at, r->bytes, r->ref, s_ref_seen, now - r->t);
    }
    s_late.idles++;
    __atomic_store_n(&s_late.done, s_late.passed, __ATOMIC_RELEASE);
    if (now - s_late.t_last > 1000.0) {
        s_late.t_last = now;
        fprintf(stderr, "[geo-late] %llu draws, %llu ranges compared (%llu MB) at %llu times the GPU was idle, not looked at %llu, planted %llu; CHANGED before the GPU was done: vertices %llu, indices %llu\n",
                (unsigned long long)s_late.draws, (unsigned long long)s_late.ranges, (unsigned long long)(s_late.bytes >> 20), (unsigned long long)s_late.idles,
                (unsigned long long)s_late.full, (unsigned long long)s_late.planted, (unsigned long long)s_late.changed_v, (unsigned long long)s_late.changed_i);
    }
}

static void eng_geo_late_all(void) { s_late.passed = s_late.n; }

/* Mode 2: the triangle list of today's path over the same vertices, by vertex number. NULL: nothing to draw. */
static const u32* eng_geo_list(const rsx_be_inplace* d, u32 prim, u32* n_out)
{
    *n_out = 0;
    if (s_geo.cap_occ < d->count) {
        u32* n = (u32*)realloc(s_geo.occ, (size_t)d->count * 4u);
        if (!n) return NULL;
        s_geo.occ = n; s_geo.cap_occ = d->count;
    }
    const u8* run = d->indexed ? d->index_raw ? d->range[d->index_raw - 1u].p : eng_fetch_ptr(NULL, RSX_LOCATION_LOCAL, d->index_offset, d->count * 2u) : NULL;
    if (d->indexed && !run) return NULL;
    u32 refs = 0;
    dc.n_cuts = 0;
    for (u32 i = 0; i < d->count; i++) {
        const u32 v = d->indexed ? (u32)(run[i * 2u] << 8 | run[i * 2u + 1u]) : d->first + i;
        if (d->restart && v == 0xFFFFu) {
            if (!rsx_restart_cut_push(&dc.cuts, &dc.n_cuts, &dc.cap_cuts, refs)) return NULL;
            continue;
        }
        s_geo.occ[refs++] = v;
    }
    const u32 n = rsx_draw_engine_topology_index_count(prim, refs, dc.cuts, dc.n_cuts);
    if (!n || !dc_reserve_indices(n)) return NULL;
    rsx_draw_engine_write_topology_indices(prim, refs, dc.cuts, dc.n_cuts, s_geo.occ, g.indices);
    *n_out = n;
    return g.indices;
}

static void sink_end(void* user, const rsx_dispatch* r)
{
#ifdef RSX_DRAW_ENGINE_TEXTURE_DECODE_TEST
    /* Reproduce the measured fork's existing within-draw-only memo as a
     * second baseline, without changing normal builds. */
    if (s_texture_decode_bypass == 2) { g.decoded_textures_valid = 0; s_tex_gen++; eng_tex_once_forget(); }
#endif
    (void)user; (void)r;
    s_progs.valid = 0;                 /* eng_guest_programs: this draw's state */
    if (!g.ready || !dc.n_packets || !dc.fetch_ok) return;
    { /* RSX_ENG_NODRAW=1 (diagnostic): skip every draw -- the game, SPUs, FIFO and
       * presents still run; the frame rate then shows the game side's own limit. */
      static int nd = -1;
      if (nd < 0) { const char* e = getenv("RSX_ENG_NODRAW"); nd = e && *e == '1'; }
      if (nd) return; }
    eng_arena_reset();
    /* Mixed geometry sources have no defined concatenation here. Reject the
     * whole group instead of drawing partial/misordered geometry. */
    if (dc.n_immediate && (dc.n_arr || dc.n_idx || dc.inl_bytes ||
                          r->inline_dropped != dc.inline_dropped_at_begin)) return;

    const u32 prim = g.rsx.current_primitive;
    /* RSX_ENG_POINT_LOG=1: each distinct point-draw state, once -- SET_POINT_SPRITE_CONTROL
     * (0x1EE8: enable, texcoord replace mask), SET_POINT_SIZE (0x1EE0) and
     * whether the vertex program writes the size (0x1FF4 bit 5). */
    if (prim == 1u) {
        static int on = -1;
        if (on < 0) { const char* e = getenv("RSX_ENG_POINT_LOG"); on = e && *e == '1'; }
        if (on) {
            static u32 seen[32]; static int ns;
            const u32 ctl = rsx_dsp_reg(&g.rsx, 0x1EE8u), psz = rsx_dsp_reg(&g.rsx, M_POINT_SIZE);
            const u32 vpsz = (rsx_dsp_reg(&g.rsx, M_VERTEX_OUTPUT_MASK) & RSX_VP_OUTPUT_MASK_POINT_SIZE) ? 1u : 0u;
            const u32 key = ctl ^ (psz * 2654435761u) ^ (vpsz << 31);
            int k = 0; for (; k < ns; k++) if (seen[k] == key) break;
            if (k == ns && ns < 32) {
                seen[ns++] = key;
                float f; memcpy(&f, &psz, 4);
                fprintf(stderr, "[eng-point] sprite_control=0x%08X point_size=%.2f vp_writes_size=%u\n", ctl, f, vpsz);
            }
        }
    }
    /* Everything that becomes triangles -- lists, strips, fans, quads, quad
     * strips and polygons -- is REBUILT into one triangle list through an
     * index buffer. A host strip topology cannot express a restart cut, which
     * is the whole reason the reference engine rebuilds them, and rebuilding
     * is also what lets repeated references share an uploaded vertex. Points
     * and lines pass through as the guest issued them, and anything left that
     * would need an expansion this engine does not have is dropped rather
     * than drawn as something else. */
    rsx_topology topology = RSX_TOPOLOGY_TRIANGLES;
    int scratch = 0;
    const int rebuild = eng_topology_rebuild(prim, 0, &scratch) != 0;
    if (!rebuild) {
        if (rsx_primitive_needs_expansion(prim)) return;
        topology = rsx_primitive_topology(prim);
        if (topology == RSX_TOPOLOGY_UNSUPPORTED) return;
    }

    u32 targets[RSX_BE_MAX_COLOR_TARGETS];
    const u32 n_targets = eng_current_target_set(targets);
    if (!n_targets) return;
    const u32 target = targets[0];
    rsx_dsp_surface sf;
    rsx_dsp_get_surface(&g.rsx, &sf);

    /* An empty scissor (eng_scissor_rect: a written zero width or height, or
     * one wholly outside the target) draws nothing. The backend reads a zero
     * rectangle as "no scissor", so the draw is dropped here, before the
     * vertices are fetched or any texture is bound (a draw that samples its own
     * target would copy the whole target first). Not counted in guest_draws:
     * it drew nothing. */
    {
        u32 sc[4];
        eng_scissor_rect(&sf, g.surfaces[target].w, g.surfaces[target].h, sc);
        if (!sc[2] || !sc[3]) return;
    }

    const u64 turn_a = s_turn.on > 0 ? ENG_TICKS() : 0;
    g_rsx_draws_asked = g_rsx_draws_asked + 1;
    if (turn_a) { s_turn.asked++; for (u32 i = 0; i < dc.n_idx; i++) s_turn.refs += dc.idx[i].count; for (u32 i = 0; i < dc.n_arr; i++) s_turn.refs += dc.arr[i].count; }
    rsx_vertex_layout_plan layout;
    eng_vertex_layout(&layout);

    /* The converted-vertex cache (eng_vc_*): a hit supplies the vertices,
     * the index list and the draw counts without converting anything. */
    rsx_be_inplace geo_d;
    int geo = 0;                    /* 1: this draw is read in place; 2: converted as ever and checked; 3: could be, not this time */
    u32 geo_why = 0;
    u64 turn_l = turn_a;
    if (eng_geo_mode() && s_geo.now && eng_geo_turn() && eng_rights_ok()) {
        const u32 why = eng_geo_why(&layout, prim, &geo_d);
        s_geo.n[why]++; geo_why = why;
        if (why == GEO_OK || why == GEO_RAW) {
            geo = !(s_geo.check == 1 || s_geo.chk) ? 1 : s_geo.every <= 1u || ++s_geo.pick % s_geo.every == 0u ? 2 : 3;
            if (geo != 3) { __atomic_store_n(&s_inp_put, s_inp_put + 1u, __ATOMIC_RELEASE); eng_geo_late_draw(&geo_d); if (s_rights.mode == 2) eng_rights_draw(&geo_d, layout.count); }
        }
        if (s_turn.on <= 0) eng_geo_report();
    }
    /* The only step back in this function: from "the program is not there yet" below, with geo 0. Every name from here to that
     * place gets its value again; nothing in between has drawn, bound or stored anything. */
geo_todays_way:;
    const int vc_mode = geo == 1 || geo == 2 || (s_geo.check == 1 && s_geo.mode) ? 0 : eng_vc_mode();
    u64 vc_k1 = 0, vc_k2 = 0;
    const int vc_keyed = vc_mode && eng_vc_key(&layout, prim, rebuild, &vc_k1, &vc_k2);
    const eng_vc_entry* vc_hit = vc_keyed ? eng_vc_find(vc_k1, vc_k2) : NULL;
    static u32 vc_turn;                                     /* PS3RECOMP_ENG_VC_CHECK=N: every Nth hit, another one each frame */
    const int vc_again = vc_mode == 2 || (s_vcw.check && vc_hit && (++vc_turn % (u32)s_vcw.check == 0u || s_vcw.mv_tick == s_vcw.tick));       /* a hit is converted all the same, and compared */
    if (vc_mode) {
        if (vc_hit) s_vc.hits++; else s_vc.misses++;
        if (!vc_keyed) s_vc.uncacheable++;
        eng_vc_report();
    }

    int indexed = 0;
    u32 n_draw = 0;
    u32 n_verts_drawn = 0;
    const u8* draw_verts = NULL;
    const u32* draw_indices = NULL;
    const u64 turn_b = turn_a ? ENG_TICKS() : 0;
    s_turn.look += turn_b - turn_l;
    if (geo == 1) {
        n_draw = prim == 1u || geo_d.count >= 3u ? geo_d.count : 0u;      /* one or two points are a picture, one or two corners are not */
    } else if (vc_hit && !vc_again) {
        indexed = vc_hit->indexed;
        n_draw = vc_hit->n_draw;
        n_verts_drawn = vc_hit->n_verts;
        draw_verts = vc_hit->verts;
        draw_indices = vc_hit->indices;
    } else {
        dc_fetch(&layout, rebuild);
        if (!dc.n_verts || !dc.fetch_ok) return;
        n_draw = dc.n_source_refs;
        if (rebuild) {
            if (!eng_topology_rebuild(prim, dc.refs_remapped, &indexed)) return;
            n_draw = indexed
                ? rsx_draw_engine_topology_index_count(prim, dc.n_source_refs,
                                                       dc.cuts, dc.n_cuts)
                : dc.n_source_refs - dc.n_source_refs % 3u;
        }
        n_verts_drawn = dc.n_verts;
        draw_verts = dc.verts;
    }
    if (turn_a) s_turn.conv += ENG_TICKS() - turn_b;
    if (!n_draw) return;

    rsx_be_render_state rs;
    rsx_draw_engine_decode_render_state(&g.rsx, &rs);

    rsx_dsp_viewport vp;
    rsx_dsp_get_viewport(&g.rsx, &vp);
    const u32 zslot = eng_zdepth_get(sf.zeta_location, sf.zeta_offset,
                                     sf.clip_w, sf.clip_h);

    /* A guest program pair that will not translate has no fallback: the draw
     * is dropped, as the reference engine drops it. Substituting the built-in
     * program would draw the geometry in the wrong colours, which is harder to
     * see than a missing object and hides the translation failure. */
    int pipeline_is_fixed = 1;
    u32 tex_used = 0;
    u64 fp_hash = 0;
    eng_depth_bounds_prepare(zslot, &rs, targets, n_targets);
    const u64 tp0 = g_rsx_rtime_on ? ENG_PTICKS() : 0;
    const u32 pipeline = eng_pipeline_get(&layout, &rs,
                                          eng_surface_format(sf.color_format),
                                          n_targets, &pipeline_is_fixed, &tex_used,
                                          &fp_hash);
    if (g_rsx_rtime_on) s_rtime_pipe += ENG_PTICKS() - tp0;
    if (!pipeline) return;
    if (geo == 1 && s_geo.now == 1 && g.be->inplace_have
        && !g.be->inplace_have(g.be->user, pipeline, prim == 1u ? RSX_TOPOLOGY_POINTS : prim == 6u ? RSX_TOPOLOGY_TRIANGLE_STRIP : RSX_TOPOLOGY_TRIANGLES, &geo_d)) {
        geo = 0; s_geo.n[geo_why]--; s_geo.cold++;
        if (turn_a) turn_l = ENG_TICKS();
        goto geo_todays_way;
    }
    if (fp_hash && eng_debug_fp(fp_hash, pipeline)) return;
    { /* RSX_ENGINE_FPCONST_FP=<hex>: the buffered constants of that fragment
       * program at its first 3 draws (diagnostic). */
      static int init; static u64 want; static int n;
      if (!init) { init = 1; const char* e = getenv("RSX_ENGINE_FPCONST_FP");
                   want = e ? strtoull(e, NULL, 16) : 0; }
      if (want && fp_hash == want && n < 3) {
          n++;
          fprintf(stderr, "[fpconst] fp %016llx draw %d frame %u, %u constants:\n",
                  (unsigned long long)fp_hash, n, g.frames, g.fp_constants.count);
          for (u32 i = 0; i < g.fp_constants.count; i++) {
              const float* v = (const float*)&g.fp_constants.values[i];
              fprintf(stderr, "[fpconst]   c[%2u] = %12.6g %12.6g %12.6g %12.6g\n",
                      i, v[0], v[1], v[2], v[3]);
          }
      } }

    /* Textures before any pipeline or target binding: a cache refresh can
     * replace a resource, and the backend is free to submit while doing it. */
    u32 textures[RSX_BE_MAX_TEXTURES];
    rsx_be_sampler_desc samplers[RSX_BE_MAX_TEXTURES];
    u32 vtextures[RSX_BE_MAX_VERTEX_TEXTURES];
    rsx_be_sampler_desc vsamplers[RSX_BE_MAX_VERTEX_TEXTURES];
    memset(textures, 0, sizeof textures);
    memset(samplers, 0, sizeof samplers);
    memset(vtextures, 0, sizeof vtextures);
    memset(vsamplers, 0, sizeof vsamplers);
    /* The depth-bounds copy's unit is not the guest's: its texture state,
     * whatever an earlier draw left there, is not resolved. */
    const u32 dbz_bit = s_dbz.unit ? 1u << (s_dbz.unit - 1u) : 0u;
    u32 tex_mask = sink_bind_textures(targets, n_targets, zslot, tex_used & ~dbz_bit,
                                      textures, samplers);
    if (tex_mask == ENG_INVALID) return;
    if (dbz_bit && (tex_used & dbz_bit)) {
        textures[s_dbz.unit - 1u] = s_dbz.copy;
        memset(&samplers[s_dbz.unit - 1u], 0, sizeof samplers[0]);
        tex_mask |= dbz_bit;
    }
    const u32 vtex_mask = sink_bind_vertex_textures(eng_vtex_mask(), vtextures,
                                                    vsamplers);

    const u64 turn_c = turn_a ? ENG_TICKS() : 0;
    if (indexed && !(vc_hit && !vc_again)) {
        if (!dc_reserve_indices(n_draw)) return;
        rsx_draw_engine_write_topology_indices(
            prim, dc.n_source_refs, dc.cuts, dc.n_cuts,
            dc.refs_remapped ? dc.ref_remap.occurrence_to_unique : NULL,
            g.indices);
        draw_indices = g.indices;
    }
    if (vc_again && vc_hit) {
        /* verify: the conversion just made must equal the cached one */
        const int same = eng_vc_same(vc_hit, draw_verts, n_verts_drawn, layout.stride, draw_indices, n_draw, indexed);
        s_vcw.checked++;
        if (!same) {
            static u32 said;
            s_vc.mism++;
            if (PS3_LOG_FIRST(said, 8))
                fprintf(stderr, "[vcache] VERIFY MISMATCH prim %u: cached %u verts/%u idx, now %u/%u\n",
                        prim, vc_hit->n_verts, vc_hit->n_draw, n_verts_drawn, n_draw);
        }
    } else if (vc_keyed && !vc_hit) {
        eng_vc_store(vc_k1, vc_k2, &layout, draw_verts, n_verts_drawn,
                     draw_indices, n_draw, indexed);
    }
    if (turn_a) s_turn.conv += ENG_TICKS() - turn_c;

    /* The transform constant block, then the viewport epilogue the vertex
     * program's tail multiplies by: RSX window coordinates mapped into the
     * host's clip space (rsx_live_draw.c:6143-6156). */
    const float W = sf.clip_w ? (float)sf.clip_w : (float)g.width;
    const float H = sf.clip_h ? (float)sf.clip_h : (float)g.height;
    /* The guest viewport is in pixels; an antialiased surface's clip is in
     * samples (aa_sx x aa_sy per pixel), so map NDC over the pixel extent. */
    const float Wv = W / (float)sf.aa_sx;
    const float Hv = H / (float)sf.aa_sy;
    float xf[8] = { 1, 1, 1, 0, 0, 0, 0, 0 };
    if (vp.scale[0] != 0.0f || vp.translate[0] != 0.0f) {
        xf[0] = vp.scale[0] / (Wv * 0.5f);
        xf[1] = -(vp.scale[1] / (Hv * 0.5f));
        xf[2] = vp.scale[2];
        xf[4] = (vp.translate[0] - Wv * 0.5f) / (Wv * 0.5f);
        xf[5] = -((vp.translate[1] - Hv * 0.5f) / (Hv * 0.5f));
        xf[6] = vp.translate[2];
    }
    { /* RSX_ENG_CONST_STATS=1: how often a draw's transform constants are
       * the previous draw's (no constant write in between). */
      static int on = -1; static u32 last_gen = 0xFFFFFFFFu; static u64 same, diff; static u32 pf;
      if (on < 0) { const char* e = getenv("RSX_ENG_CONST_STATS"); on = e && *e == '1'; }
      if (on) {
          if (g.rsx.constants_gen == last_gen) same++; else diff++;
          last_gen = g.rsx.constants_gen;
          if (g.frames >= pf + 600u) {
              pf = g.frames;
              fprintf(stderr, "[const stats] frame %u: draws with unchanged constants %.1f%% of %llu\n",
                      g.frames, (same + diff) ? 100.0 * (double)same / (double)(same + diff) : 0.0,
                      (unsigned long long)(same + diff));
              same = diff = 0;
          }
      } }
    /* The block is g.rsx.constants itself; the tail rows go in place. */
    u8* const vp_block = (u8*)&g.rsx.constants[0][0];
    memcpy(vp_block + RSX_DSP_NUM_CONSTANTS * 16u, xf, sizeof xf);
    {
        float ps[RSX_VP_POINT_SIZE_ROW_FLOATS];
        eng_point_row(ps);
        memcpy(vp_block + (RSX_DSP_NUM_CONSTANTS + 2) * 16u, ps, sizeof ps);
    }

    /* The buffered fragment constants, then fp_alpha: the layout
     * rsx_fp_decompile_buffered_ex compiled the shader against. */
    const u32 nslots = g.fp_constants.count ? g.fp_constants.count : 1u;
    /* + fp_dbounds after fp_alpha for a depth-bounded draw. */
    const u32 fp_bytes = (nslots + (s_dbz.unit ? 2u : 1u)) * 16u;
    if (g.fp_cb_cap < fp_bytes) {
        u8* n = (u8*)realloc(g.fp_cb, fp_bytes);
        if (!n) return;
        g.fp_cb = n;
        g.fp_cb_cap = fp_bytes;
    }
    memset(g.fp_cb, 0, fp_bytes);
    if (g.fp_constants.count)
        memcpy(g.fp_cb, g.fp_constants.values, g.fp_constants.count * 16u);
    { float* alpha = (float*)(g.fp_cb + nslots * 16u);
      alpha[0] = rsx_fp_alpha_ref(rs.alpha_ref_raw, rs.alpha_ref_format);
      /* Window convention for WPOS (rsx_fp_decompiler.c, _rsx_wpos): SET_SHADER_WINDOW
       * height in bits 0-11, origin (1 = BOTTOM) in 12-15, pixel centers (1 = INTEGER)
       * in 16-19. */
      const u32 win = rsx_dsp_reg(&g.rsx, 0x1D88);
      alpha[1] = ((win >> 12) & 0xFu) ? (float)(win & 0xFFFu) : 0.0f;
      alpha[2] = ((win >> 16) & 0xFu) ? -0.5f : 0.0f;
      alpha[3] = 0.0f;
      if (s_dbz.unit) { alpha[4] = s_dbz.mn; alpha[5] = s_dbz.mx; alpha[6] = alpha[7] = 0.0f; } }

    pd_note(targets, n_targets, zslot, &rs, pipeline, tex_mask);

    /* RSX_ENG_SKIP_PIPE=<n>[,<n>...] (debug): drop every draw of those pipelines,
     * to see on screen which pipeline paints what. */
    { static int init; static u32 skip[8], n_skip;
      if (!init) { init = 1; const char* e = getenv("RSX_ENG_SKIP_PIPE");
        while (e && *e && n_skip < 8) { skip[n_skip++] = (u32)strtoul(e, (char**)&e, 10); if (*e == ',') e++; else break; } }
      for (u32 k = 0; k < n_skip; k++) if (skip[k] == pipeline) return; }

    /* The depth attachment is cleared the first time it is bound, so a title
     * that never clears its shadow zeta still tests against something. */
    const u32 depth_handle = (zslot != ENG_INVALID) ? g.zdepths[zslot].handle : 0;
    if (zslot != ENG_INVALID && !g.zdepths[zslot].cleared) {
        g.be->clear_depth_stencil(g.be->user, depth_handle,
                                  RSX_BE_CLEAR_DEPTH | RSX_BE_CLEAR_STENCIL,
                                  1.0f, 0);
        g.zdepths[zslot].cleared = 1;
        g.zdepths[zslot].had_write = 0;
    }

    u32 handles[RSX_BE_MAX_COLOR_TARGETS];
    for (u32 i = 0; i < n_targets; i++) handles[i] = g.surfaces[targets[i]].handle;
    g.be->bind_targets(g.be->user, handles, n_targets, depth_handle);
    g.be->bind_pipeline(g.be->user, pipeline);
    g.be->bind_vs_constants(g.be->user, vp_block, ENG_VP_CB_BYTES);
    if (g.be->vs_constant_rows) g.be->vs_constant_rows(g.be->user, s_pipe_vc_groups);
    g.be->bind_ps_constants(g.be->user, g.fp_cb, fp_bytes);
    g.be->bind_textures(g.be->user, textures, samplers, tex_mask);
    g.be->bind_vertex_textures(g.be->user, vtextures, vsamplers, vtex_mask);
    g.be->set_viewport(g.be->user, 0.0f, 0.0f, W, H);

    {
        u32 sc[4];
        eng_scissor_rect(&sf, g.surfaces[target].w, g.surfaces[target].h, sc);
        g.be->set_scissor(g.be->user, sc[0], sc[1], sc[2], sc[3]);
    }
    /* Dynamic, and deliberately outside the pipeline key. */
    g.be->set_stencil_ref(g.be->user,
                          rsx_dsp_reg(&g.rsx, M_STENCIL_FUNC_REF) & 0xFFu);
    /* The bounds too: a deferred renderer moves them between its light and
     * sky passes without changing anything else. Raw floats, as written. */
    if (g.be->set_depth_bounds) {
        const u32 lo = rsx_dsp_reg(&g.rsx, M_DEPTH_BOUNDS_MIN);
        const u32 hi = rsx_dsp_reg(&g.rsx, M_DEPTH_BOUNDS_MAX);
        float fmin, fmax;
        memcpy(&fmin, &lo, sizeof fmin);
        memcpy(&fmax, &hi, sizeof fmax);
        g.be->set_depth_bounds(g.be->user, fmin, fmax);
    }
    /* And the blend constant, which the CONSTANT_COLOR / CONSTANT_ALPHA
     * factors multiply by: A8R8G8B8 in SET_BLEND_COLOR, or on a half-float
     * target 16 bits a channel, R and G there and B and A in _COLOR2. A title
     * fades decals and weights its bloom passes with it. */
    if (g.be->set_blend_color) {
        const u32 c  = rsx_dsp_reg(&g.rsx, M_BLEND_COLOR);
        const u32 c2 = rsx_dsp_reg(&g.rsx, M_BLEND_COLOR2);
        float k[4];
        if (rs.rt_fp16) {
            k[0] = (float)(c & 0xFFFFu) / 65535.0f;  k[1] = (float)(c >> 16) / 65535.0f;
            k[2] = (float)(c2 & 0xFFFFu) / 65535.0f; k[3] = (float)(c2 >> 16) / 65535.0f;
        } else {
            k[0] = (float)((c >> 16) & 0xFFu) / 255.0f; k[1] = (float)((c >> 8) & 0xFFu) / 255.0f;
            k[2] = (float)(c & 0xFFu) / 255.0f;         k[3] = (float)(c >> 24) / 255.0f;
        }
        g.be->set_blend_color(g.be->user, k);
    }

    /* Polygon offset: dynamic state, like the stencil reference. The
     * enable that applies is the one for what the primitive rasterises as. */
    if (g.be->set_depth_bias) {
        float slope = 0.0f, units = 0.0f;
        const u32 en = topology == RSX_TOPOLOGY_POINTS ? M_POLY_OFFSET_POINT
                     : (topology == RSX_TOPOLOGY_LINES || topology == RSX_TOPOLOGY_LINE_STRIP)
                       ? M_POLY_OFFSET_LINE : M_POLY_OFFSET_FILL;
        if (eng_poly_offset_on() && (rsx_dsp_reg(&g.rsx, en) & 1u)) {
            const u32 f = rsx_dsp_reg(&g.rsx, M_POLY_OFFSET_FACTOR);
            const u32 b = rsx_dsp_reg(&g.rsx, M_POLY_OFFSET_BIAS);
            memcpy(&slope, &f, sizeof slope);
            memcpy(&units, &b, sizeof units);
            if (slope != slope) slope = 0.0f;   /* NaN */
            if (units != units) units = 0.0f;
        }
        g.be->set_depth_bias(g.be->user, slope, units,
                             /* SURFACE_FORMAT depth: 1 Z16, 2 Z24S8 */
                             sf.depth_format == 1u ? 16u : 24u);
    }

    const u32 uploaded = indexed ? n_verts_drawn : n_draw;
    const u64 turn_d = turn_a ? ENG_TICKS() : 0, turn_w = g_rsx_vk_wait_qpc;
    if (vc_hit && !vc_hit->geo) { s_vcw.copied++; s_vcw.copied_bytes += (u64)vc_hit->vbytes + (indexed ? (u64)n_draw * 4u : 0u); }
    if (geo == 1) {
        u32 n_list = 0;
        const u32* list = s_geo.now == 2 && prim != 1u ? eng_geo_list(&geo_d, prim, &n_list) : NULL;
        if (list || s_geo.now != 2 || prim == 1u)
            g.be->draw_inplace(g.be->user, prim == 1u ? RSX_TOPOLOGY_POINTS : prim == 6u ? RSX_TOPOLOGY_TRIANGLE_STRIP : RSX_TOPOLOGY_TRIANGLES, &geo_d, list, n_list);
        if (s_staged && s_late.on > 0) g.be->in_order(g.be->user, eng_geo_late_pass, s_late.n, 0);
    } else if (vc_hit && vc_mode != 2 && vc_hit->geo && g.be->draw_resident)
        g.be->draw_resident(g.be->user, topology, vc_hit->vgeo, uploaded, layout.stride,
                            indexed ? vc_hit->igeo : 0u, indexed ? n_draw : 0u);
    else
        g.be->draw(g.be->user, topology, draw_verts, uploaded, layout.stride,
                   indexed ? draw_indices : NULL, indexed ? n_draw : 0);
    if (turn_a) { s_turn.draw += ENG_TICKS() - turn_d; s_turn.wait_in += g_rsx_vk_wait_qpc - turn_w; s_turn.draws++; }
    /* HS_GEO_WARM=1 (a timing run): in a turn that does not look at the draws a pipeline seen for the first time gets its
     * in-place program too, so that the turns n do not stop for it later. Asked once a pipeline. Otherwise such a turn
     * builds nothing of the in-place kind (flight 245 stood still for seconds as 5-1 came in): the first turn k or n that
     * needs a program builds it, and the driver keeps it for the next start. */
    if (s_turn.on > 0 && eng_geo_warm() == 2 && s_geo.mode && !s_geo.now && g.be->inplace_cold && g.be->warm_inplace && g.be->inplace_cold(g.be->user)) {
        const u32 why = eng_geo_why(&layout, prim, &geo_d);
        if (why == GEO_OK || why == GEO_RAW) geo = 4;
    }
    if (((geo >= 2 && s_geo.chk && eng_geo_warm()) || geo == 4) && g.be->warm_inplace)        /* the program a turn n will use for this draw */
        g.be->warm_inplace(g.be->user, prim == 1u ? RSX_TOPOLOGY_POINTS : prim == 6u ? RSX_TOPOLOGY_TRIANGLE_STRIP : RSX_TOPOLOGY_TRIANGLES, &geo_d);
    if (geo == 4) geo = 0;
    if (geo == 2 && g.be->check_inplace) {
        if (s_geo.cap_ids < dc.n_verts) {
            u32* n = (u32*)realloc(s_geo.ids, (size_t)dc.n_verts * 4u);
            if (n) { s_geo.ids = n; s_geo.cap_ids = dc.n_verts; }
        }
        if (s_geo.cap_ids >= dc.n_verts) {
            for (u32 i = 0; i < dc.n_verts; i++) s_geo.ids[i] = dc.refs[i].vertex_id;
            g.be->check_inplace(g.be->user, &geo_d, dc.verts, layout.stride, s_geo.ids, dc.n_verts);
            if (s_staged && s_late.on > 0) g.be->in_order(g.be->user, eng_geo_late_pass, s_late.n, 0);
        }
    }
    if (pd_bin_wanted(rs.color_mask)) {
        pd_rec r; memset(&r, 0, sizeof r);
        const int fresh = !(geo == 1 || (vc_hit && !vc_again));             /* the conversion was made above */
        if (vc_hit && vc_hit->vptr && !fresh) r.used_hash = pd_hash(vc_hit->vptr, vc_hit->vbytes);
        if (!fresh) { dc.n_refs = 0; dc.n_cuts = 0; dc.refs_remapped = 0; dc_fetch(&layout, rebuild); }     /* the list way leaves its own cuts behind */
        const int ok = dc.fetch_ok && dc.n_verts;
        r.magic = 0x44524157u; r.pass = s_pd.pass; r.draw = s_pd.draws - 1u; r.pipeline = pipeline; r.prim = prim;
        r.refs = dc.n_source_refs; r.verts = ok ? dc.n_verts : 0u; r.stride = layout.stride;
        r.occ = ok && dc.refs_remapped ? dc.n_source_refs : 0u; r.cuts = ok ? dc.n_cuts : 0u;
        r.vp_bytes = ENG_VP_CB_BYTES; r.fp_bytes = fp_bytes; r.geo = (u32)geo; r.hit = vc_hit != NULL; r.tex_mask = tex_mask; r.vtex_mask = vtex_mask;
        r.n_attr = layout.count; for (u32 i = 0; i < layout.count && i < 16u; i++) r.attrs[i] = layout.attrs[i];
        for (u32 u = 0; u < 16u && u < RSX_BE_MAX_TEXTURES; u++) {
            if (!(tex_mask & (1u << u))) { samplers[u] = (rsx_be_sampler_desc){ 0 }; continue; }
            rsx_dsp_texture t; eng_get_texture(u, &t);
            r.tex[u][0] = t.offset; r.tex[u][1] = t.format; r.tex[u][2] = t.width << 16 | t.height; r.tex[u][3] = t.location; r.handles[u] = textures[u];
        }
        r.sampler_hash = (u32)pd_hash(samplers, sizeof samplers); r.rs_hash = (u32)pd_hash(&rs, sizeof rs);
        r.poly_en = rsx_dsp_reg(&g.rsx, M_POLY_OFFSET_FILL); r.poly_f = rsx_dsp_reg(&g.rsx, M_POLY_OFFSET_FACTOR); r.poly_b = rsx_dsp_reg(&g.rsx, M_POLY_OFFSET_BIAS);
        r.stencil_ref = rsx_dsp_reg(&g.rsx, M_STENCIL_FUNC_REF); r.db_lo = rsx_dsp_reg(&g.rsx, M_DEPTH_BOUNDS_MIN); r.db_hi = rsx_dsp_reg(&g.rsx, M_DEPTH_BOUNDS_MAX);
        eng_scissor_rect(&sf, g.surfaces[target].w, g.surfaces[target].h, r.scissor);
        r.fp_hash = fp_hash;
        fwrite(&r, sizeof r, 1, s_pd_bin); fwrite(vp_block, 1, r.vp_bytes, s_pd_bin); fwrite(g.fp_cb, 1, fp_bytes, s_pd_bin);
        fwrite(dc.verts, r.stride, r.verts, s_pd_bin);
        if (r.occ) fwrite(dc.ref_remap.occurrence_to_unique, 4, r.occ, s_pd_bin);
        if (r.cuts) fwrite(dc.cuts, 4, r.cuts, s_pd_bin);
    }
    /* Counted only when the draw ran the guest's OWN programs, which is what
     * the test hook means: a draw through the built-in pair is a draw, not
     * evidence that the decompile-translate-compile path worked. */
    if (!pipeline_is_fixed) g.guest_draws++;

    if (rs.color_mask) eng_surfaces_wrote(targets, n_targets);
    if (zslot != ENG_INVALID && rs.depth_test && rs.depth_write) {
        g.zdepths[zslot].had_write = 1;
        eng_zdepth_wrote(zslot, &sf);
    }
}

static void sink_clear(void* user, const rsx_dispatch* r, u32 mask)
{
    (void)user; (void)r;
    if (!g.ready) return;
    u32 targets[RSX_BE_MAX_COLOR_TARGETS];
    const u32 n_targets = eng_current_target_set(targets);
    if (!n_targets) return;
    eng_pass_note(targets, n_targets);
    if (pd_capturing()) {
        rsx_dsp_surface zs;
        rsx_dsp_get_surface(&g.rsx, &zs);
        pd_note(targets, n_targets,
                eng_zdepth_get(zs.zeta_location, zs.zeta_offset, zs.clip_w, zs.clip_h),
                NULL, 0, 0);
    }

    rsx_dsp_surface sf;
    rsx_dsp_get_surface(&g.rsx, &sf);
    if (mask & (RSX_CLEAR_COLOR_R | RSX_CLEAR_COLOR_G |
                RSX_CLEAR_COLOR_B | RSX_CLEAR_COLOR_A)) {
        const u32 c = rsx_dsp_clear_color(&g.rsx);
        const float rgba[4] = {
            (float)((c >> 16) & 0xFF) / 255.0f,
            (float)((c >>  8) & 0xFF) / 255.0f,
            (float)( c        & 0xFF) / 255.0f,
            (float)((c >> 24) & 0xFF) / 255.0f,
        };
        /* Every target the set names, not only A: a deferred pass clears its
         * whole G-buffer in one CLEAR_SURFACE, and B, C and D would otherwise
         * keep whatever the last frame left in them. Each only where the
         * clip and the scissor let the clear through (eng_clear_rect). */
        int wrote = 0;
        for (u32 i = 0; i < n_targets; i++) {
            const eng_surface* s = &g.surfaces[targets[i]];
            u32 rc[4];
            const int part = eng_clear_rect(&sf, s->w, s->h, rc);
            if (!part) continue;
            if (part == 2 && g.be->clear_color_rect) {
                eng_log_rect_clear("colour", rc, s->w, s->h);
                g.be->clear_color_rect(g.be->user, s->handle, rgba,
                                       rc[0], rc[1], rc[2], rc[3]);
            } else
                g.be->clear_color(g.be->user, s->handle, rgba);
            wrote = 1;
            g.surfaces[targets[i]].feedback_pass = 0;   /* its content was replaced */
        }
        if (wrote) eng_surfaces_wrote(targets, n_targets);
    }
    if (mask & (RSX_CLEAR_DEPTH | RSX_CLEAR_STENCIL)) {
        const u32 zslot = eng_zdepth_get(sf.zeta_location, sf.zeta_offset,
                                         sf.clip_w, sf.clip_h);
        if (zslot == ENG_INVALID) return;
        /* A depth target is at least the canvas (eng_zdepth_get), so a
         * shadow map's clip is smaller than it all the same; a clear that
         * covers everything the zeta was ever bound with is a whole clear,
         * which the backend folds into the next pass. */
        const eng_zdepth* z = &g.zdepths[zslot];
        u32 rc[4];
        const int part = eng_clear_rect(&sf, z->w, z->h, rc);
        if (!part) return;
        const int partial = part == 2 && g.be->clear_depth_stencil_rect &&
                            !(rc[0] == 0 && rc[1] == 0 &&
                              rc[2] >= z->ext_w && rc[3] >= z->ext_h);
        u32 flags = 0;
        if (mask & RSX_CLEAR_DEPTH)   flags |= RSX_BE_CLEAR_DEPTH;
        if (mask & RSX_CLEAR_STENCIL) flags |= RSX_BE_CLEAR_STENCIL;
        /* ZSTENCIL_CLEAR_VALUE is laid out as the zeta is: depth24 << 8 |
         * stencil8 for Z24S8, a bare depth16 for Z16 (SURFACE_FORMAT depth
         * field 1). Read as Z24S8, a Z16 surface's 0xFFFF -- its far plane --
         * would clear it to 255/16777215, nearly the near plane, and every
         * LESS or LEQUAL draw into it would then fail. The nv40 reset
         * 0xFFFFFF00 seeded by rsx_dispatch_init clears to 1.0 / 0, and the
         * FIFO walker writes it again at every flip, as the RSX does. A 0 is
         * the near plane: a title that sets 0 and never writes the register
         * again gets the far plane back from the next flip, not from here. */
        const u32 zs = rsx_dsp_reg(&g.rsx, M_ZSTENCIL_CLEAR);
        const int z16 = sf.depth_format == 1u;
        const float depth = z16 ? (float)(zs & 0xFFFFu) / 65535.0f
                                : (float)(zs >> 8) / 16777215.0f;
        const u32 handle = g.zdepths[zslot].handle;
        if (partial) {
            eng_log_rect_clear("depth", rc, z->w, z->h);
            /* The rest of a target nothing initialised yet starts as the
             * first bind would leave it (sink_end). */
            if (!g.zdepths[zslot].cleared)
                g.be->clear_depth_stencil(g.be->user, handle,
                                          RSX_BE_CLEAR_DEPTH | RSX_BE_CLEAR_STENCIL,
                                          1.0f, 0);
            g.be->clear_depth_stencil_rect(g.be->user, handle, flags, depth,
                                           z16 ? 0 : (u8)(zs & 0xFFu),
                                           rc[0], rc[1], rc[2], rc[3]);
        } else {
            g.be->clear_depth_stencil(g.be->user, handle, flags,
                                      depth, z16 ? 0 : (u8)(zs & 0xFFu));
        }
        g.zdepths[zslot].cleared = 1;
        if (mask & RSX_CLEAR_DEPTH) {
            /* A clear invalidates the older published depth image; the next
             * texture consumer resolves the newly written pass exactly once.
             * Past a partial clear the rest still holds what was drawn. */
            if (!partial) g.zdepths[zslot].had_write = 0;
            g.zdepths[zslot].snapshot_valid = 0;
            eng_zdepth_wrote(zslot, &sf);
        }
    }
}

/* Resolve a flip's buffer id to a REGISTERED surface rather than whatever is
 * currently bound: the live target at that instant is often an offscreen
 * shadow or post-process surface, and copying it presents black despite the
 * scene's draws having executed (rsx_live_draw.c:7557-7570). */
static u32 eng_present_surface(u32 buffer_id)
{
    if (buffer_id < 8 && g.display_buffers[buffer_id].valid) {
        const eng_display_buffer* d = &g.display_buffers[buffer_id];
        for (u32 i = 0; i < g.n_surfaces; i++)
            if (g.surfaces[i].handle && g.surfaces[i].location == d->location &&
                g.surfaces[i].offset == d->offset)
                return i;
    }
    return eng_current_surface();
}

/* Per-frame bookkeeping, run from every present once per guest flip: the
 * FIFO flip method (sink_flip), a flip the GCM layer names
 * (rsx_draw_engine_note_flip, the path a title that flips through the host
 * frame clock takes) or a host present of a named buffer each advance
 * s_eng_flip_serial, and a second present of the same flip does not count.
 * With no flip ever noted, every present is a frame. */
static u32 s_eng_flip_serial, s_eng_hooked_serial;
static void eng_frame_hooks(void)
{
    if (s_eng_flip_serial && s_eng_flip_serial == s_eng_hooked_serial) return;
    s_eng_hooked_serial = s_eng_flip_serial;
    eng_dbz_stats_frame();
}

static void eng_present(u32 buffer_id)
{
    if (!g.ready) return;
    const u32 target = eng_present_surface(buffer_id);
    if (target == ENG_INVALID) return;
    g.surfaces[target].last_use = g.frames;
    if (getenv("PS3RECOMP_METAL_FRAME_DUMP") && g.frames % 120 == 0) {
        u32 current = eng_current_surface();
        fprintf(stderr, "[rsx capture] frame=%u buffer=%u selected=%u current=%u draws=%u surfaces=%u\n",
                g.frames, buffer_id, target, current, g.guest_draws, g.n_surfaces);
        for (u32 i = 0; i < g.n_surfaces; ++i)
            fprintf(stderr, "[rsx capture] surface %u loc=%u offset=%08X size=%ux%u handle=%u\n",
                    i, g.surfaces[i].location, g.surfaces[i].offset,
                    g.surfaces[i].w, g.surfaces[i].h, g.surfaces[i].handle);
    }
    pd_present(target);
    g.last_present_surface = target;
    g.be->present(g.be->user, g.surfaces[target].handle);
    g.frames++;
    eng_rfix_tick();
    eng_rcuts_tick();
    if (s_rw.mode > 0 && s_rw.soft) vm_swatch_service();    /* marks off the pages a write was noted on */
    eng_plain_frame();
    eng_tex_once_frame();
    eng_vcw_frame();
    eng_turns_frame();
    eng_texw_frame();
    g.pass_serial++;    /* a frame ends every pass: no copy is shared into the next */
    s_dbz_pass_key = 0;   /* a present ends the pass (eng_dbz_pass_note) */
    eng_frame_hooks();
    g.last_guest_draws = g.guest_draws;
    g.guest_draws = 0;
}

/* PS3RECOMP_RSX_SINGLE_PRESENT=1 (opt-in): one present per flip. The engine
 * presents a flip when the FIFO reaches its flip method (sink_flip, the lowest
 * latency). A host frame clock that then calls rsx_draw_engine_present for the
 * same flip only blits and presents the same image again, and with a blocking
 * present holds its thread (often the FIFO thread) for an extra refresh. With
 * the switch, a host present that follows a flip-time present with no newer
 * flip in between is skipped and counted. Host presents with no flip-time
 * present before them still present. Unset, both presents happen as before. */
static int s_single_present = -1;
static int s_flip_presented;
static unsigned long long s_single_present_skipped;
static int eng_single_present(void)
{
    if (s_single_present < 0) {
        const char* e = getenv("PS3RECOMP_RSX_SINGLE_PRESENT");
        s_single_present = e && !strcmp(e, "1");
    }
    return s_single_present;
}

static void sink_flip(void* user, const rsx_dispatch* r, u32 arg)
{
    (void)user; (void)r;
    g.last_flip_buffer = arg & 7u;
    if (s_churn_on) { s_churn_flips++; eng_churn_report(0); }
    s_eng_flip_serial++;
    eng_present(g.last_flip_buffer);
    if (eng_single_present()) s_flip_presented = 1;
}

/* ---- public API ---------------------------------------------------------- */

void rsx_draw_engine_set_backend(const rsx_draw_backend* backend)
{
    g.be = backend;
}

void rsx_draw_engine_set_default(int on)
{
    g.default_on = on;
}

int rsx_draw_engine_enabled(void)
{
    static int cached = -1;
    static int env_seen = 0;
    static int env_on = 0;
    if (!env_seen) {
        const char* e = getenv("PS3RECOMP_RSX_ENGINE");
        env_seen = 1;
        if (e && *e) env_on = (strcmp(e, "dispatch") == 0) ? 1 : -1;
    }
    /* The environment is authoritative in both directions; without it the
     * backend's own default decides. Cached after the first backend has
     * registered, so the FIFO walker pays one compare. */
    const int on = env_on > 0 ? 1 : (env_on < 0 ? 0 : g.default_on);
    if (!g.be) return 0;
    if (cached < 0) cached = on;
    return cached;
}

int rsx_draw_engine_init(u32 width, u32 height)
{
    if (!g.be) return -1;
    g.width  = width  ? width  : 1280;
    g.height = height ? height : 720;
    { const char* e = getenv("PS3RECOMP_ENG_TEXHASH_FULL");
      s_texhash_full_always = e && *e && strcmp(e, "0") != 0; }
    { const char* e = getenv("PS3RECOMP_ENG_DEPTH_VIA_GUEST");
      s_depth_via_guest = e && *e && strcmp(e, "0") != 0; }
    {   const char* e = getenv("PS3RECOMP_RSX_SURFACES");
        if (e && atoi(e) >= 1 && atoi(e) <= ENG_MAX_SURFACES) s_surf_max = (u32)atoi(e);
        e = getenv("PS3RECOMP_RSX_ZETAS");
        if (e && atoi(e) >= 1 && atoi(e) <= ENG_MAX_ZDEPTHS) s_zeta_max = (u32)atoi(e);
        if (s_surf_max != 128 || s_zeta_max != 128)
            fprintf(stderr, "[rsx engine] target tables: %u colour, %u depth\n", s_surf_max, s_zeta_max); }
    { const char* e = getenv("PS3RECOMP_RSX_TARGET_CHURN");
      s_churn_on = e && !strcmp(e, "1");
      eng_churn_reset(s_churn_on ? eng_churn_now_ns() : 0); }
    g.vp_cb = (u8*)calloc(1, ENG_VP_CB_BYTES);
    if (!g.vp_cb) return -1;
    if (g.be->init && g.be->init(g.be->user, g.width, g.height) != 0) {
        free(g.vp_cb); g.vp_cb = NULL;
        return -1;
    }
    rsx_dispatch_sink sink;
    memset(&sink, 0, sizeof sink);
    sink.clear            = sink_clear;
    sink.begin            = sink_begin;
    sink.end              = sink_end;
    sink.draw_arrays      = sink_draw_arrays;
    sink.draw_index_array = sink_draw_index;
    sink.inline_array     = sink_inline_array;
    sink.immediate_vertex = sink_immediate_vertex;
    sink.flip             = sink_flip;
    rsx_dispatch_init(&g.rsx, &sink);
    eng_shadow_init();
    g.decoded_textures_valid = 0;
    s_tex_gen++;
    eng_tex_once_forget();
    g.ready = 1;
    /* Display buffers the title registered before the backend came up. */
    cellGcm_replay_display_buffers_to_engine();
    fprintf(stderr, "[rsx engine] register-file draw engine up (%ux%u)\n",
            g.width, g.height);
    return 0;
}

void rsx_draw_engine_shutdown(void)
{
    if (!g.be) return;
    eng_churn_report(1);
    s_churn_on = 0;
    if (g.ready && g.be->submit_and_wait)
        g.be->submit_and_wait(g.be->user, RSX_BE_FLUSH_SHUTDOWN);
    for (u32 i = 0; i < g.n_textures; i++)
        if (g.textures[i].handle) g.be->texture_release(g.be->user, g.textures[i].handle);
    for (u32 i = 0; i < g.n_pipelines; i++)
        if (g.pipelines[i].handle) g.be->pipeline_release(g.be->user, g.pipelines[i].handle);
    for (u32 i = 0; i < g.n_surfaces; i++) {
        if (g.surfaces[i].feedback) g.be->texture_release(g.be->user, g.surfaces[i].feedback);
        if (g.surfaces[i].handle) g.be->color_target_release(g.be->user, g.surfaces[i].handle);
        if (g.surfaces[i].alt_handle) g.be->color_target_release(g.be->user, g.surfaces[i].alt_handle);
    }
    for (u32 i = 0; i < g.n_zdepths; i++) {
        if (g.zdepths[i].conv) g.be->texture_release(g.be->user, g.zdepths[i].conv);
        if (g.zdepths[i].dbz_copy) g.be->texture_release(g.be->user, g.zdepths[i].dbz_copy);
        if (g.zdepths[i].handle) g.be->depth_target_release(g.be->user, g.zdepths[i].handle);
    }
    if (g.ready && g.be->shutdown) g.be->shutdown(g.be->user);

    rsx_draw_engine_set_guest_memory(NULL, NULL);
    free(dc.refs); free(dc.cuts); free(dc.verts); free(dc.immediate);
    rsx_vertex_remap_destroy(&dc.ref_remap);
    memset(&dc, 0, sizeof dc);
    free(g.tex_staging); free(g.vp_cb); free(g.fp_cb); free(g.indices);
    const rsx_draw_backend* be = g.be;
    memset(&g, 0, sizeof g);
    eng_tex_once_forget();
    g.be = be;
}

/* ---- RSX_PLAIN_RUN / RSX_UPLOAD_ROWS: the check ------------------------
 *
 * With either switch at 2 a second register file (the shadow) is fed every
 * method the engine gets through rsx_dispatch_method alone, one word at a
 * time, with no sink: the path as it was. After every plain run and every
 * upload run the words the run touched are compared, and once a frame the
 * whole of the two files: registers, write counts, program, constants, both
 * generation counters and the begin/end state. Any difference is a MISMATCH.
 *
 * RSX_CMD_AB=<seconds>: both switches, whichever are set, in on/off turns of
 * that length by the wall clock ("[cmd-ab] on|off" in the log). An off turn is
 * the code as it was. */
extern int g_rsx_cmd_off;
static rsx_dispatch* s_shadow;
static int s_plain_mode = -1;
static int s_plain_inst;    /* count words / feed the shadow: only with a switch set */
static struct { u64 plain_words, plain_runs, other_words, upload_words, checks, mism; } s_plain;

int rsx_draw_engine_plain_mode(void)
{
    if (s_plain_mode < 0) {
        const char* e = getenv("RSX_PLAIN_RUN");
        s_plain_mode = e ? atoi(e) : 0;
        if (s_plain_mode < 0 || s_plain_mode > 2) s_plain_mode = 0;
        if (s_plain_mode)
            fprintf(stderr, "[plain-run] plain register methods are stored without a call per word%s\n",
                    s_plain_mode == 2 ? " (checked)" : "");
    }
    return s_plain_mode;
}

static int eng_shadow_wanted(void)
{
    static int v = -1;
    if (v < 0) {
        const char* e = getenv("RSX_UPLOAD_ROWS");
        v = rsx_draw_engine_plain_mode() == 2 || (e && atoi(e) == 2);
    }
    return v;
}

static void eng_shadow_init(void)
{
    { const char* e = getenv("RSX_UPLOAD_ROWS");
      s_plain_inst = rsx_draw_engine_plain_mode() > 0 || (e && atoi(e) > 0); }
    if (!eng_shadow_wanted()) return;
    if (!s_shadow) s_shadow = (rsx_dispatch*)malloc(sizeof *s_shadow);
    if (!s_shadow) return;
    memcpy(s_shadow, &g.rsx, sizeof *s_shadow);
    memset(&s_shadow->sink, 0, sizeof s_shadow->sink);
    fprintf(stderr, "[plain-run] check on: every method also goes through the one-word path into a second register file\n");
}

static void eng_shadow_mismatch(const char* what, u32 method, u32 a, u32 b)
{
    if (s_plain.mism++ < 12)
        fprintf(stderr, "[plain-run] MISMATCH: %s at 0x%04X: 0x%08X, the one-word path has 0x%08X (frame %u)\n",
                what, method, a, b, g.frames);
}

/* the words of one run */
static void eng_shadow_check_regs(u32 m, u32 step, u32 count)
{
    for (u32 i = 0; i < count; i++, m = (m + step) & 0x1FFCu) {
        const u32 idx = m >> 2;
        if (g.rsx.regs[idx] != s_shadow->regs[idx]) eng_shadow_mismatch("register", m, g.rsx.regs[idx], s_shadow->regs[idx]);
        if (g.rsx.seen[idx] != s_shadow->seen[idx]) eng_shadow_mismatch("write count", m, g.rsx.seen[idx], s_shadow->seen[idx]);
        if (!step) break;
    }
    s_plain.checks++;
}

static void eng_shadow_check_upload(void)
{
    if (memcmp(g.rsx.vp, s_shadow->vp, sizeof g.rsx.vp)) eng_shadow_mismatch("program words", 0x0B80u, 0, 0);
    if (memcmp(g.rsx.constants, s_shadow->constants, RSX_DSP_NUM_CONSTANTS * 16u))
        eng_shadow_mismatch("constants", 0x1F00u, 0, 0);
    if (g.rsx.vp_gen != s_shadow->vp_gen) eng_shadow_mismatch("program generation", 0x0B80u, g.rsx.vp_gen, s_shadow->vp_gen);
    if (g.rsx.constants_gen != s_shadow->constants_gen)
        eng_shadow_mismatch("constants generation", 0x1F00u, g.rsx.constants_gen, s_shadow->constants_gen);
}

/* once a frame: everything, and the counts */
static void eng_plain_frame(void)
{
    if (!s_plain_inst) return;
    { static int ab = -1, last = -1;
      if (ab < 0) { const char* e = getenv("RSX_CMD_AB"); ab = e ? atoi(e) : 0; if (ab < 0) ab = 0; }
      if (ab) {
          const int w = (int)(((long long)time(NULL) / ab) & 1);
          if (w != last) { last = w; g_rsx_cmd_off = w; fprintf(stderr, "[cmd-ab] %s\n", w ? "off" : "on"); }
      } }
    if (s_shadow) {
        if (memcmp(g.rsx.regs, s_shadow->regs, sizeof g.rsx.regs)) eng_shadow_mismatch("register file (frame end)", 0, 0, 0);
        if (memcmp(g.rsx.seen, s_shadow->seen, sizeof g.rsx.seen)) eng_shadow_mismatch("write counts (frame end)", 0, 0, 0);
        eng_shadow_check_upload();
        if (g.rsx.in_begin_end != s_shadow->in_begin_end || g.rsx.current_primitive != s_shadow->current_primitive ||
            g.rsx.inline_len != s_shadow->inline_len)
            eng_shadow_mismatch("begin/end state (frame end)", 0x1808u, (u32)g.rsx.in_begin_end, (u32)s_shadow->in_begin_end);
        s_plain.checks++;
    }
    if (g.frames % 600u == 0) {
        fprintf(stderr, "[plain-run] per frame: %.0f plain words in %.0f runs, %.0f other words, %.0f upload words; checks %llu, MISMATCHES %llu\n",
                (double)s_plain.plain_words / 600.0, (double)s_plain.plain_runs / 600.0,
                (double)s_plain.other_words / 600.0, (double)s_plain.upload_words / 600.0,
                (unsigned long long)s_plain.checks, (unsigned long long)s_plain.mism);
        s_plain.plain_words = s_plain.plain_runs = s_plain.other_words = s_plain.upload_words = 0;
    }
}

/* PS3RECOMP_ENG_TEX_ONCE, once a frame: RSX_TEX_AB's turns and the report. */
static void eng_tex_once_frame(void)
{
    if (s_tex_once_mode <= 0) { if (s_tex_once_mode < 0) (void)eng_tex_once(); if (s_tex_once_mode <= 0) return; }
    { static int ab = -1, last = -1;
      if (ab < 0) { const char* e = getenv("RSX_TEX_AB"); ab = e ? atoi(e) : 0; if (ab < 0) ab = 0; }
      if (ab) {
          const int w = (int)(((long long)time(NULL) / ab) & 1);
          if (w != last) { last = w; s_tex_once_off = w; fprintf(stderr, "[tex-ab] %s\n", w ? "off" : "on"); }
      } }
    if (g.frames % 600u == 0) {
        fprintf(stderr, "[tex-once] per frame: %.0f unit binds, %.0f from the memo; checks %llu, MISMATCHES %llu\n",
                (double)s_texonce.binds / 600.0, (double)s_texonce.hits / 600.0,
                (unsigned long long)s_texonce.checks, (unsigned long long)s_texonce.mism);
        s_texonce.binds = s_texonce.hits = 0;
    }
}

static int eng_texw(void)
{
    if (s_texw_mode < 0) {
        const char* e = getenv("PS3RECOMP_ENG_TEX_WATCH");
        int m = e ? atoi(e) : 0;
        if (m < 1 || m > 3) m = 0;
        if (m && !(eng_rw_mode() && s_rw.soft && vm_swatch_active())) {
            fprintf(stderr, "[texwatch] needs the software write watch (PS3RECOMP_ENG_RANGE_WATCH_SOFT): textures are checked as before\n");
            m = 0;
        }
        if (m) fprintf(stderr, "[texwatch] unwritten textures are not checked again%s\n",
                       m == 2 ? " (checked)" : m == 3 ? " (every 16th checked)" : "");
        s_texw_mode = m;
    }
    return s_texw_mode;
}
static void eng_texw_frame(void)
{
    if (eng_texw() <= 0) return;
    { static int ab = -1, last = -1;
      if (ab < 0) { const char* e = getenv("RSX_TEXW_AB"); ab = e ? atoi(e) : 0; if (ab < 0) ab = 0; }
      if (ab) {
          const int w = (int)(((long long)time(NULL) / ab) & 1);
          if (w != last) { last = w; s_texw_off = w; fprintf(stderr, "[texw-ab] %s\n", w ? "off" : "on"); }
      } }
    if (g.frames % 600u == 0) {
        static u64 l_sk, l_by, l_ar, l_br;
        fprintf(stderr, "[texwatch] per frame: %.0f textures %.0f KB not checked; %.2f watches armed, %.2f broken; "
                        "changed unseen before it was believed %llu; checked %llu, mismatches %llu\n",
                (double)(s_texw.skipped - l_sk) / 600.0, (double)(s_texw.skipped_bytes - l_by) / 600.0 / 1024.0,
                (double)(s_texw.armed - l_ar) / 600.0, (double)(s_texw.broken - l_br) / 600.0,
                (unsigned long long)s_texw.unseen, (unsigned long long)s_texw.checked, (unsigned long long)s_texw.mism);
        l_sk = s_texw.skipped; l_by = s_texw.skipped_bytes; l_ar = s_texw.armed; l_br = s_texw.broken;
    }
}

/* What rsx_draw_engine_method does besides the register store: the texture
 * decode memo (eng_texture_decode_invalidate's two ranges), and whatever
 * rsx_dispatch_method does. */
int rsx_draw_engine_method_is_plain(u32 method)
{
    if (method >= 0xE000u) return 0;
    method &= 0x1FFCu;
    if ((method >= 0x1A00u && method < 0x1C00u) || (method >= 0x1840u && method < 0x1880u)) return 0;
    if (method >= 0x0900u && method < 0x0980u) return 0;       /* vertex texture units: s_vtex_gen */
    return rsx_dispatch_method_is_plain(method);
}

u32 rsx_draw_engine_plain_run(u32 method, u32 step, const u8* be, u32 count, const u8* plain)
{
    if (!g.ready || method >= 0xE000u) return 0;
    u32 m = method & 0x1FFCu, n = 0;
    const u32 m0 = m;
    u32* const regs = g.rsx.regs;
    u32* const seen = g.rsx.seen;
    while (n < count && plain[m >> 2]) {
        u32 v; memcpy(&v, be + n * 4u, 4); v = __builtin_bswap32(v);
        seen[m >> 2]++;
        regs[m >> 2] = v;
        n++;
        m = (m + step) & 0x1FFCu;
    }
    s_plain.plain_words += n; s_plain.plain_runs++;
    if (__builtin_expect(s_shadow != NULL, 0) && n) {
        u32 sm = m0;
        for (u32 i = 0; i < n; i++, sm = (sm + step) & 0x1FFCu) {
            u32 v; memcpy(&v, be + i * 4u, 4);
            /* the whole of the old path: the texture memo's test would have
             * done nothing (the table has no texture method), then this */
            rsx_dispatch_method(s_shadow, sm, __builtin_bswap32(v));
        }
        eng_shadow_check_regs(m0, step, step ? n : 1u);
    }
    return n;
}

void rsx_draw_engine_method(u32 method, u32 arg)
{
    if (!g.ready) return;
    /* The subchannel is a binding slot, not an engine selector, and a title
     * whose SPU-built command lists bind NV4097 elsewhere would otherwise
     * store its state in the wrong register bank.  Standard NV4097 methods
     * (< 0x2000) strip the subchannel with & 0x1FFC.  Driver methods
     * (0xE9xx, 0xEBxx) encode the subchannel bits as part of the address;
     * preserve them with the wider mask. */
    u32 m = (method >= 0xE000u) ? (method & 0xFFFCu) : (method & 0x1FFCu);
    eng_texture_decode_invalidate(m, arg);
    rsx_dispatch_method(&g.rsx, m, arg);
    if (__builtin_expect(s_plain_inst, 0)) {
        s_plain.other_words++;
        if (s_shadow) rsx_dispatch_method(s_shadow, m, arg);
    }
}

int rsx_draw_engine_upload_run(u32 method, const u8* be, u32 count)
{
    if (!g.ready) return 1;   /* as rsx_draw_engine_method: dropped */
    if (method >= 0xE000u) return 0;
    /* no texture-decode invalidation needed: these windows (0x0B80, 0x1EFC-0x1F7C)
     * are outside eng_texture_decode_invalidate's ranges */
    const int done = rsx_dispatch_upload_run(&g.rsx, method & 0x1FFCu, be, count);
    if (__builtin_expect(s_plain_inst, 0) && done) s_plain.upload_words += count;
    if (__builtin_expect(s_shadow != NULL, 0) && done) {
        /* an upload run is always incrementing */
        for (u32 i = 0; i < count; i++) {
            u32 v; memcpy(&v, be + i * 4u, 4);
            rsx_dispatch_method(s_shadow, ((method & 0x1FFCu) + i * 4u) & 0x1FFCu, __builtin_bswap32(v));
        }
        eng_shadow_check_regs(method & 0x1FFCu, 4u, count);
        eng_shadow_check_upload();
    }
    return done;
}

void rsx_draw_engine_set_display_buffer(u32 buffer_id, u32 location, u32 offset,
                                        u32 pitch, u32 width, u32 height)
{
    if (buffer_id >= 8) return;
    eng_display_buffer* d = &g.display_buffers[buffer_id];
    d->location = location;
    d->offset = offset;
    d->pitch = pitch;
    d->width = width;
    d->height = height;
    d->valid = width && height;
}

void rsx_draw_engine_flush(void)
{
    if (g.ready && g.be->submit_and_wait)
        g.be->submit_and_wait(g.be->user, RSX_BE_FLUSH_GUEST_REFERENCE);
}

void rsx_draw_engine_present(void)
{
    /* A host that drives the flip itself gets whichever buffer the guest's
     * own last flip named, and display buffer 0 before there has been one:
     * a runner that both consumes 0xE944 and calls here would otherwise
     * re-present a double-buffered title's OTHER scanout. Presenting twice is
     * harmless either way -- the engine never clears the surface, so a second
     * present just blits the same image again (PS3RECOMP_RSX_SINGLE_PRESENT
     * skips it). */
    if (eng_single_present() && s_flip_presented) {
        s_flip_presented = 0;
        if (++s_single_present_skipped % 600ull == 0)
            fprintf(stderr, "[rsx engine] single present: %llu host re-presents skipped\n",
                    s_single_present_skipped);
        return;
    }
    eng_present(g.last_flip_buffer);
}

void rsx_draw_engine_present_buffer(u32 buffer_id)
{
    g.last_flip_buffer = buffer_id & 7u;
    s_eng_flip_serial++;
    eng_present(g.last_flip_buffer);
}

void rsx_draw_engine_note_flip(u32 buffer_id)
{
    g.last_flip_buffer = buffer_id & 7u;
    s_eng_flip_serial++;
}

u32 rsx_draw_engine_guest_draws(void)
{
    return g.last_guest_draws;
}

u32 rsx_draw_engine_readback_center(void)
{
    if (!g.ready || !g.be->readback) return 0;
    const u32 slot = g.last_present_surface;
    if (slot >= g.n_surfaces) return 0;
    const eng_surface* s = &g.surfaces[slot];
    if (!s->handle || s->fmt != RSX_BE_FMT_R8G8B8A8 || !s->w || !s->h) return 0;
    u8 px[4] = { 0, 0, 0, 0 };
    g.be->readback(g.be->user, s->handle, s->w / 2u, s->h / 2u, 1, 1, px, 4);
    /* Decoded rows are R,G,B,A; the guest's own clear colour is A8R8G8B8, and
     * a host comparing the two wants them in the same order. */
    return ((u32)px[3] << 24) | ((u32)px[0] << 16) |
           ((u32)px[1] << 8)  |  (u32)px[2];
}
