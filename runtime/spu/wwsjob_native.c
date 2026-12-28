/* Native WWS job manager (WWSJOB_NATIVE=1).
 *
 * The WWS job manager is a SPURS policy module that streams jobs from a job list
 * the PPU fills. Run as lifted SPU code it costs more than the jobs it runs:
 * every job passes through its pipeline (descriptor prefetch, buffer staging,
 * reservation polling of the list line) and the runtime's dispatch around it.
 * This replaces the manager for one workload: a SPURS worker admitted to the
 * workload claims jobs from the list itself, loads each job's buffers with MFC
 * GETs into a private context, and runs the job's lifted code with the four
 * job-API services it calls implemented natively. Jobs still issue their own
 * DMA (outputs, extra input) through that context's MFC.
 *
 * Reverse-engineering notes: HS-clean/docs/wws_job_manager.md. Layouts:
 *
 * Job list (big-endian): +0x10 u16 pushed, +0x12 u16 next index to claim,
 * +0x14..+0x1E six u16 lanes (index of the job running on that SPU, 0xFFFF
 * idle), +0x20 ring of 8-byte commands [u16 size][u16 type][u32 EA]. Type 1 runs
 * the job whose descriptor (size bytes) is at EA; type 3 is a barrier; type 0 is
 * an empty slot. The PPU waits for job k with min(+0x12, lanes) > k.
 *
 * Descriptor: 8-byte commands, type = (w0 >> 9) & 7. 1: declare buffer set
 * (w0 >> 5) & 15 at LS page w1[31:24] (1 KB pages), w1[23:16] pages, w1[15:8]
 * buffers. 2: load w0[31:16] words from EA w1 into set (w0 >> 5) & 15 (EA 0: a
 * reserved set). 3: buffer-set mask. 5: run. 0: end.
 *
 * Job ABI: module at LS 0x4000 (header +0x10 = entry offset), called with
 * r3 = context block (0x1340), r4 = {0,1,0,0}; the block's table at +0x30..+0x50
 * holds the API: 0x2D98 get buffer set, 0x1698 allocate tag, 0x16A0 free tag,
 * 0x16C0 buffers done (the manager's prefetch of the next job; a no-op here).
 */
#include "spu_context.h"
#include "spu_self.h"
#include "spu_interp.h"   /* spu_lifted_lookup */
#include "spu_coherency.h" /* lock-line lock + reservation notify */
#include "spu_jtrace.h"     /* WWSJOB_FACE_MEMO: one job's transfers */
#include "spu_dma.h"        /* mfc_ea_range_committed */
#include "ps3emu/thread_name.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <setjmp.h>
#ifdef _WIN32
#include <windows.h>
#else
#include "../platform/win32_compat.h"   /* the toolkit's POSIX Win32 shim */
#endif

extern uint8_t* vm_base;
extern void spu_wrch(spu_context* ctx, uint32_t channel, u128 value);
extern int spu_run_with_halt(void (*entry)(spu_context*), spu_context* ctx);

#define WJ_CTX_BLOCK   0x1340u
#define WJ_RET_LSA     0x0300u        /* the job's return link: native "job done" */
#define WJ_SVC_GETBUF  0x2D98u
#define WJ_SVC_ALLOC   0x1698u
#define WJ_SVC_FREE    0x16A0u
#define WJ_SVC_DONE    0x16C0u
#define WJ_MODULE_LSA  0x4000u
#define WJ_STACK_TOP   0x3F990u

static uint32_t be32(uint32_t ea) { const uint8_t* p = vm_base + ea; return ((uint32_t)p[0] << 24) | ((uint32_t)p[1] << 16) | ((uint32_t)p[2] << 8) | p[3]; }
static uint16_t be16(uint32_t ea) { const uint8_t* p = vm_base + ea; return (uint16_t)((p[0] << 8) | p[1]); }
/* Every store to the job list or a dependency counter goes through the lock-line
 * lock and breaks SPU reservations on the line: jobs append jobs to the list with
 * GETLLAR/PUTLLC, and a plain host store let such a PUTLLC succeed over it and write
 * back a stale line (claim index, lanes). */
static void put_be16(uint32_t ea, uint16_t v)
{
    spu_lockline_lock();
    uint8_t* p = vm_base + ea; p[0] = (uint8_t)(v >> 8); p[1] = (uint8_t)v;
    spu_coh_notify_write(ea);
    spu_lockline_unlock();
}
static uint32_t bswap32(uint32_t v) { return (v >> 24) | ((v >> 8) & 0xFF00u) | ((v << 8) & 0xFF0000u) | (v << 24); }

typedef struct {
    uint8_t declared, loaded, output;
    uint32_t lsa, pages, bufs;
    uint32_t ea, bytes;
} WjSet;

/* Per worker thread: one private context and the running job's buffer sets. */
typedef struct {
    spu_context* ctx;
    WjSet set[16];
    uint32_t tag_mask;
    uint32_t params_off;        /* inline parameters: offset into the descriptor copy at LS 0xC00 */
    uint32_t notify_ea[4];      /* type-4 commands: u16 counters to decrement when the job ends */
    uint32_t n_notify;
    uint32_t desc_ea, desc_bytes;   /* the running job's descriptor in main memory */
    uint8_t returned;           /* the job came back through the manager's return address */
    uint8_t in_job;             /* inside run_job's spu_run_with_halt (wwsjob_native_job_stop) */
    uint32_t job_seq;           /* jobs this worker has started (wwsjob_native_job_seq) */
    struct WjSnap* snap;        /* WWSJOB_LOST_SNAP: this job's local store before it ran, and its DMA */
    /* batch runner (wj_batch_run): this worker's job runs on a coroutine and may park */
    uint8_t may_park;           /* a hook inside the job may park it (wwsjob_native_park) */
    uint8_t parked;             /* parked right now */
    uint8_t co_done;            /* the job on the coroutine has ended */
    uint8_t co_made;
    uint32_t index;             /* the job's index in its list */
    uint32_t co_spu_num, co_spurs_ea, co_list_ea;
    struct WjCo* co;
    jmp_buf co_halt_env; int co_halt_armed;   /* the job's halt landing pad while it is parked */
    /* WWSJOB_MODULE_KEEP: the module image this context's local store holds at WJ_MODULE_LSA */
    uint32_t mod_ea, mod_bytes; uint8_t mod_ok;
    volatile unsigned int prof_mod;           /* PS3_SAMPLE_MODULES: the module this thread runs now (0 none, 1 staging) */
} WjWorker;
/* runtime/platform/thread_place.c: the PS5/Linux sampler tags a job runner's samples with it */
extern int ps3_prof_tags;
void ps3_prof_tag_set(volatile unsigned int* tag);
#define WJ_PROF(w, v) do { if (ps3_prof_tags) (w)->prof_mod = (v); } while (0)
static SPU_THREAD_LOCAL WjWorker* t_w;
static SPU_THREAD_LOCAL long long t_stage0;
static SPU_THREAD_LOCAL int t_trace;   /* shadow: trace this native run */
volatile int g_wj_trace_any;   /* WWSJOB_TRACE_MOD armed once */
static void wj_snap_cmd(spu_context* ctx, uint32_t cmd);
static void wj_replay_cmd(void);
static int g_wj_ov;                                       /* WWSJOB_OVERLAP (wwsjob_overlap.h) */
static void wj_ov_cmd(spu_context* ctx, uint32_t cmd);
static int g_wj_bp = -1;                                  /* WWSJOB_BARRIER_PASS (wwsjob_barrier.h) */
static void wj_bp_zero(uint32_t ea);
/* A port's check mode can watch the transfers of the job on this thread: every MFC command is shown to fn
 * before it runs (wwsjob_mfc_watch(NULL) ends it). Arms the slow command path for good: check builds only. */
static SPU_THREAD_LOCAL void (*t_mfc_watch)(spu_context*, uint32_t);
void wwsjob_mfc_watch(void (*fn)(spu_context*, uint32_t)) { t_mfc_watch = fn; if (fn) g_wj_trace_any = 1; }
/* ... and after it has run (transfers are immediate here): what a get brought in is then in local store */
static SPU_THREAD_LOCAL void (*t_mfc_watch_after)(spu_context*, uint32_t);
void wwsjob_mfc_watch_after(void (*fn)(spu_context*, uint32_t)) { t_mfc_watch_after = fn; if (fn) g_wj_trace_any = 1; }
void wwsjob_trace_cmd_after(spu_context* ctx, uint32_t cmd) { if (t_mfc_watch_after) t_mfc_watch_after(ctx, cmd); }
void wwsjob_trace_cmd(spu_context* ctx, uint32_t cmd)
{
    if (t_mfc_watch) t_mfc_watch(ctx, cmd);
    if (g_wj_ov) wj_ov_cmd(ctx, cmd);
    wj_replay_cmd();
    wj_snap_cmd(ctx, cmd);
    if (!t_trace) return;
    fprintf(stderr, "[jobtrace]   mfc pc 0x%05X cmd 0x%02X lsa 0x%05X ea 0x%08X size 0x%X tag %u\n",
            ctx->pc & SPU_LS_MASK, cmd & 0xFF, ctx->mfc_lsa & SPU_LS_MASK, ctx->mfc_eal, ctx->mfc_size, ctx->mfc_tag);
    if ((cmd & 0xF4) == 0x44 || (cmd & 0xF4) == 0x24)
        for (uint32_t o = 0; o + 8 <= ctx->mfc_size && o < 0x100; o += 8)
            fprintf(stderr, "[jobtrace]     elem %08X @%08X\n", spu_ls_read32(ctx, (ctx->mfc_eal & SPU_LS_MASK) + o), spu_ls_read32(ctx, (ctx->mfc_eal & SPU_LS_MASK) + o + 4));
}
static SPU_THREAD_LOCAL uint32_t t_cap_src;   /* shadow capture: 0 job code, 1 output-set store */
/* Called on the worker thread right after each job's code returns, before its
 * completion is signalled (nothing has consumed its outputs yet), with the
 * module signature. A port's verify mode compares a native job's predicted
 * outputs here (port/ext/hs_updateskin_native.c). Null = off. */
void (*volatile g_wwsjob_after_job)(spu_context*, uint32_t module_sig);

/* Module labels. The runtime knows a job module only by its signature (the
 * first word of the module at LS 0x4000). A port that has worked out what a
 * module is for names it -- wwsjob_set_module_label(0x42709A02, "updateskin")
 * -- and every log line below prints that label beside the signature ("?" for
 * a module nobody named). Call from a constructor, before the workers start;
 * the label string must stay alive (a literal). */
#define WJ_LABEL_MAX 32
static struct { uint32_t sig; const char* label; } s_wj_label[WJ_LABEL_MAX];
static int s_wj_labels;

void wwsjob_set_module_label(uint32_t sig, const char* label)
{
    for (int i = 0; i < s_wj_labels; i++)
        if (s_wj_label[i].sig == sig) { s_wj_label[i].label = label; return; }
    if (s_wj_labels < WJ_LABEL_MAX) {
        s_wj_label[s_wj_labels].sig = sig;
        s_wj_label[s_wj_labels].label = label;
        s_wj_labels++;
    }
}

const char* wwsjob_module_label(uint32_t sig)
{
    for (int i = 0; i < s_wj_labels; i++)
        if (s_wj_label[i].sig == sig && s_wj_label[i].label) return s_wj_label[i].label;
    return "?";
}

static int wj_verbose(void)
{
    static int v = -1;
    if (v < 0) { const char* e = getenv("WWSJOB_NATIVE_LOG"); v = e ? atoi(e) : 0; }
    return v;
}

int wwsjob_native_enabled(void)
{
    static int v = -1;
    if (v < 0) { const char* e = getenv("WWSJOB_NATIVE"); v = e && *e && *e != '0'; }
    return v;
}

/* ---- the job API ---- */
static void svc_getbuf(spu_context* ctx)
{
    const uint32_t s = ctx->gpr[4]._u32[0] & 15;
    const WjSet* b = &(*SPU_TS(ctx, SPU_TS_WJ_W, t_w))->set[s];
    const uint32_t tag = (b->ea && s < 14) ? 0x20 - s : 0;   /* the manager: every set with an EA, loaded or not */
    ctx->gpr[3]._u32[0] = s << 24 | tag;
    ctx->gpr[3]._u32[1] = (b->lsa >> 2) << 16 | (b->pages & 0xFF) << 8;
    ctx->gpr[3]._u32[2] = b->ea;
    ctx->gpr[3]._u32[3] = b->bytes;
    if (*SPU_TS(ctx, SPU_TS_WJ_TRACE, t_trace)) fprintf(stderr, "[wwstrace]   getbuf(%u) lr 0x%05X -> %08X %08X %08X %08X\n", s, ctx->gpr[0]._u32[0],
                         ctx->gpr[3]._u32[0], ctx->gpr[3]._u32[1], ctx->gpr[3]._u32[2], ctx->gpr[3]._u32[3]);
    if (!b->declared) {
        static int n = 0;
        if (n++ < 8) fprintf(stderr, "[wwsjob] get-buffer of undeclared set %u (pc=0x%05X)\n", s, ctx->gpr[0]._u32[0]);
    }
    SPU_RET(ctx);
}
static void svc_alloc(spu_context* ctx)
{
    WjWorker* const w = *SPU_TS(ctx, SPU_TS_WJ_W, t_w);
    const uint32_t free_mask = ~w->tag_mask;
    uint32_t tag = 0;
    if (free_mask) {
        tag = 31u - (uint32_t)__builtin_clz(free_mask);
        w->tag_mask |= 1u << tag;
    } else {
        static int n = 0;
        if (n++ < 4) fprintf(stderr, "[wwsjob] out of DMA tags\n");
    }
    ctx->gpr[3]._u32[0] = ctx->gpr[3]._u32[1] = ctx->gpr[3]._u32[2] = ctx->gpr[3]._u32[3] = tag;
    if (*SPU_TS(ctx, SPU_TS_WJ_TRACE, t_trace)) fprintf(stderr, "[wwstrace]   alloc-tag -> %u\n", tag);
    SPU_RET(ctx);
}
static void svc_free(spu_context* ctx)
{
    (*SPU_TS(ctx, SPU_TS_WJ_W, t_w))->tag_mask &= ~(1u << (ctx->gpr[3]._u32[0] & 31));
    SPU_RET(ctx);
}
static void svc_done(spu_context* ctx)
{
    if (*SPU_TS(ctx, SPU_TS_WJ_TRACE, t_trace)) fprintf(stderr, "[wwstrace]   buffers-done r3=%08X r4=%08X r5=%08X\n", ctx->gpr[3]._u32[0], ctx->gpr[4]._u32[0], ctx->gpr[5]._u32[0]);
    ctx->gpr[3]._u32[0] = ctx->gpr[3]._u32[1] = ctx->gpr[3]._u32[2] = ctx->gpr[3]._u32[3] = 0;
    SPU_RET(ctx);
}
/* A `stop` inside a native job (spu_stop asks). On the PS3 a stop halts the SPU; a lifted
 * stop only returns one host frame, and the job then runs on into whatever its registers
 * point at (the Roach shell-rip cutscene: the culling job's own assert, stop 0x3FFF, then
 * 'synthesised stop' at garbage addresses, or a job that never ends = picture frozen).
 * 1 = end the job here (spu_halt back to run_job, which reports it as lost).
 * WWSJOB_STOP_ENDS_JOB=0: the old behaviour. */
int wwsjob_native_job_stop(spu_context* ctx)
{
    WjWorker* const w = *SPU_TS(ctx, SPU_TS_WJ_W, t_w);
    if (!w || w->ctx != ctx || !w->in_job) return 0;
    static int s_on = -1;
    if (s_on < 0) { const char* e = getenv("WWSJOB_STOP_ENDS_JOB"); s_on = !(e && *e == '0'); }
    if (!s_on) return 0;
    static volatile long s_n;
    if (_InterlockedIncrement(&s_n) <= 8)
        fprintf(stderr, "[wwsjob] job module %08X stopped itself (stop 0x%04X, link 0x%05X, sp 0x%05X): job ended here\n",
                spu_ls_read32(ctx, WJ_MODULE_LSA), (unsigned)ctx->stop_code, ctx->gpr[0]._u32[0] & 0x3FFFCu,
                ctx->gpr[1]._u32[0] & 0x3FFFFu);
    return 1;
}
/* How many jobs this thread's worker has started (0: not a native job worker). Port code
 * that keeps per-thread state across a job uses it to notice a job that ended early. */
uint32_t wwsjob_native_job_seq(spu_context* ctx)
{
    WjWorker* const w = *SPU_TS(ctx, SPU_TS_WJ_W, t_w);
    return w && w->ctx == ctx ? w->job_seq : 0;
}

static void svc_job_return(spu_context* ctx)
{
    /* The job is complete. With no lifted host frame live (the usual case: the
     * job's last `bi $r0` comes back through the top-level drain), clearing the
     * transfer ends spu_run_with_halt's drain normally. spu_halt's longjmp
     * costs a full Windows unwind (RtlUnwindEx) -- once per job, ~5% of every
     * worker -- so it is kept for a return from inside nested host frames. */
    ctx->status = SPU_STATUS_STOPPED;
    (*SPU_TS(ctx, SPU_TS_WJ_W, t_w))->returned = 1;
    if (ctx->host_depth == 0) { g_spu_trampoline_fn = 0; return; }
    extern void spu_halt(spu_context*);
    spu_halt(ctx);
}
static void svc_unknown(spu_context* ctx)
{
    static int n = 0;
    if (n++ < 16)
        fprintf(stderr, "[wwsjob] job called unsupported manager address 0x%05X (lr=0x%05X)\n",
                ctx->pc & SPU_LS_MASK, ctx->gpr[0]._u32[0]);
    ctx->gpr[3]._u32[0] = 0;
    SPU_RET(ctx);
}
static const spu_ls_override k_ovr[] = {
    { WJ_SVC_GETBUF, svc_getbuf }, { WJ_SVC_ALLOC, svc_alloc }, { WJ_SVC_FREE, svc_free },
    { WJ_SVC_DONE, svc_done }, { WJ_RET_LSA, svc_job_return },
    { 0x15D0, svc_unknown }, { 0x1640, svc_unknown }, { 0x19B8, svc_unknown },
    { 0x19D8, svc_unknown }, { 0x1958, svc_unknown },
};

/* ---- DMA through the worker context's MFC ---- */
static void wr(spu_context* ctx, uint32_t ch, uint32_t v) { u128 x; memset(&x, 0, sizeof x); x._u32[0] = v; spu_wrch(ctx, ch, x); }
extern u128 spu_rdch(spu_context* ctx, uint32_t channel);
static void dma_get(spu_context* ctx, uint32_t lsa, uint32_t ea, uint32_t bytes, uint32_t tag)
{
    bytes = (bytes + 15) & ~15u;
    while (bytes) {
        const uint32_t n = bytes > 0x4000 ? 0x4000 : bytes;
        wr(ctx, MFC_LSA, lsa); wr(ctx, MFC_EAH, 0); wr(ctx, MFC_EAL, ea);
        wr(ctx, MFC_Size, n); wr(ctx, MFC_TagID, tag); wr(ctx, MFC_Cmd, 0x40);
        lsa += n; ea += n; bytes -= n;
    }
    wr(ctx, MFC_WrTagMask, 1u << tag); wr(ctx, MFC_WrTagUpdate, 2);
    (void)spu_rdch(ctx, MFC_RdTagStat);
}

static void dma_put(spu_context* ctx, uint32_t lsa, uint32_t ea, uint32_t bytes, uint32_t tag)
{
    bytes = (bytes + 15) & ~15u;
    while (bytes) {
        const uint32_t n = bytes > 0x4000 ? 0x4000 : bytes;
        wr(ctx, MFC_LSA, lsa); wr(ctx, MFC_EAH, 0); wr(ctx, MFC_EAL, ea);
        wr(ctx, MFC_Size, n); wr(ctx, MFC_TagID, tag); wr(ctx, MFC_Cmd, 0x20);
        lsa += n; ea += n; bytes -= n;
    }
    wr(ctx, MFC_WrTagMask, 1u << tag); wr(ctx, MFC_WrTagUpdate, 2);
    (void)spu_rdch(ctx, MFC_RdTagStat);
}

static WjWorker* worker(int pm_image_id)
{
    if (t_w) return t_w;
    WjWorker* w = (WjWorker*)calloc(1, sizeof *w);
    spu_context* ctx = (spu_context*)malloc(sizeof(spu_context));
    if (!w || !ctx) { free(w); free(ctx); return NULL; }
    spu_context_init(ctx, 0);
    ctx->image_id = pm_image_id;
    w->ctx = ctx;
    t_w = w;
    ps3_prof_tag_set(&w->prof_mod);
    return w;
}

/* Parse a descriptor and stage its buffers. 0 on a command this runner does not know. */
/* The check's tally, 12-10 (prologue + the recorded 2-2, 1-1 fight and Roach sessions): identical every time --
 * flags 2.5 M, batchrend 600 K, clipper 550 K, army2 226 K, renderer 170 K, army 151 K, hair 17 K,
 * updateskin 7.7 K, blendshape 3.9 K jobs. The anim module (42D88E02) differed EVERY time (it writes
 * into its own image) and army3 never met itself, so neither is kept. */
#define WJ_MODULE_KEEP_DEFAULT 0x43E2EA02u, 0x43754202u, 0x42DDB402u, 0x423DC202u, 0x427BA002u, 0x42C01A02u, 0x43069402u, 0x42709A02u, 0x423B8402u,
/* WWSJOB_MODULE_KEEP (fresh-eyes report 12-10, trick A; opt-in): a job's program is copied into the
 * worker's local store before every job, about 19 MB a frame at the Dawn Siege barrage. The PS3's manager
 * reuses a resident buffer with the same EA. =1: when this context ran the same module (same EA, same
 * size) last, skip the copy. =2: check only -- compare what the local store holds with main memory, count
 * the differences per module, and copy as always. A module that writes into its own image shows up there
 * and must not be kept. */
static int s_mod_keep = -1;
static volatile LONG64 s_mk_same, s_mk_diff, s_mk_skip, s_mk_bytes;
/* WWSJOB_MODULE_KEEP_MODS=<module first words, hex, comma-separated>: in mode 1 only these are kept.
 * Without it mode 1 keeps the modules the check (mode 2, all replays of 12-10) never saw differ. */
static uint32_t s_mk_allow[24]; static int s_mk_nallow = -1;
static int wj_mod_keep_allowed(uint32_t sig)
{
    if (s_mk_nallow < 0) {
        static const uint32_t def[] = { WJ_MODULE_KEEP_DEFAULT 0 };
        const char* e = getenv("WWSJOB_MODULE_KEEP_MODS");
        int n = 0;
        if (e && *e) { while (*e && n < 24) { char* end; const unsigned long v = strtoul(e, &end, 16); if (end == e) break; s_mk_allow[n++] = (uint32_t)v; e = *end ? end + 1 : end; } }
        else for (; def[n] && n < 24; n++) s_mk_allow[n] = def[n];
        s_mk_nallow = n;
    }
    for (int i = 0; i < s_mk_nallow; i++) if (s_mk_allow[i] == sig) return 1;
    return 0;
}
typedef struct { uint32_t sig; volatile LONG64 same, diff; } WjKeepMod;
static WjKeepMod s_mkm[48];
static void wj_mod_keep_tally(uint32_t sig, int diff)
{
    for (int i = 0; i < 48; i++) {
        uint32_t cur = s_mkm[i].sig;
        if (!cur) { cur = (uint32_t)_InterlockedCompareExchange((volatile LONG*)&s_mkm[i].sig, (LONG)sig, 0); if (!cur) cur = sig; }
        if (cur != sig) continue;
        if (diff) _InterlockedIncrement64(&s_mkm[i].diff); else _InterlockedIncrement64(&s_mkm[i].same);
        return;
    }
}
static void wj_mod_keep_print(void)
{
    fprintf(stderr, "[wwsjob] module-keep check, per module (a job found its module already loaded: identical to main memory / different):\n");
    for (int i = 0; i < 48 && s_mkm[i].sig; i++)
        fprintf(stderr, "[wwsjob]   keep %-10s %08X  identical %9lld  DIFFERENT %9lld\n", wwsjob_module_label(s_mkm[i].sig), (unsigned)s_mkm[i].sig,
                (long long)s_mkm[i].same, (long long)s_mkm[i].diff);
}
static void wj_mod_keep_report(uint32_t sig, uint32_t ea, uint32_t bytes, uint32_t first)
{
    static volatile LONG s_n;
    const LONG n = _InterlockedIncrement(&s_n);
    if (n <= 6 || (n & (n - 1)) == 0)
        fprintf(stderr, "[wwsjob] module-keep check: MODULE %08X (EA 0x%08X, 0x%X bytes) differs from main memory after a job, first at +0x%X (%ld so far)\n",
                (unsigned)sig, (unsigned)ea, (unsigned)bytes, (unsigned)first, (long)n);
}

/* WWSJOB_INPUT_CENSUS=1 (diagnostic; fresh-eyes report 12-10, trick E): how often does a job get exactly
 * the inputs the last job with the same descriptor address got? Hashes the descriptor and every set the
 * manager loads for it (not the module's code), as main memory holds them when the job is staged. What a
 * job fetches by itself is not seen, so this is an upper bound on "nothing changed". Per module, at exit
 * and every 2^17 jobs. */
static int s_census = -1;
typedef struct { volatile LONG lock; uint32_t ea; uint64_t h; } WjCensusSlot;
static WjCensusSlot s_cs[1 << 15];
typedef struct { uint32_t sig; volatile LONG64 jobs, same, bytes; } WjCensusMod;
static WjCensusMod s_cm[48];
static uint64_t wj_hash(uint64_t h, const uint8_t* p, uint32_t n)
{
    while (n >= 8) { uint64_t v; memcpy(&v, p, 8); h = (h ^ v) * 0x9E3779B97F4A7C15ull; h ^= h >> 29; p += 8; n -= 8; }
    while (n--) { h = (h ^ *p++) * 0x100000001B3ull; }
    return h;
}
static void wj_census_print(void)
{
    fprintf(stderr, "[wwsjob] input census (jobs whose descriptor and loaded inputs equal the last job's at the same descriptor address):\n");
    for (int i = 0; i < 48 && s_cm[i].sig; i++)
        fprintf(stderr, "[wwsjob]   %-10s %08X  jobs %8lld  same inputs %8lld (%5.1f%%)  mean input %lld bytes\n", wwsjob_module_label(s_cm[i].sig),
                (unsigned)s_cm[i].sig, (long long)s_cm[i].jobs, (long long)s_cm[i].same, s_cm[i].jobs ? 100.0 * s_cm[i].same / s_cm[i].jobs : 0.0,
                s_cm[i].jobs ? (long long)(s_cm[i].bytes / s_cm[i].jobs) : 0ll);
}
static void wj_census(const WjWorker* w, uint32_t desc_ea, uint32_t desc_bytes)
{
    static volatile LONG64 s_total; static volatile LONG s_once;
    uint64_t h = wj_hash(0x1234567ull, vm_base + desc_ea, desc_bytes);
    uint32_t sig = 0; uint64_t bytes = desc_bytes;
    for (int s = 0; s < 16; s++) {
        const WjSet* b = &w->set[s];
        if (!b->loaded) continue;
        if (b->lsa == WJ_MODULE_LSA) { sig = be32(b->ea & ~15u); continue; }
        h = wj_hash(h, vm_base + (b->ea & ~15u), b->bytes + (b->ea & 15u));
        bytes += b->bytes;
    }
    WjCensusSlot* c = &s_cs[(desc_ea * 0x9E3779B1u) >> 17];
    while (_InterlockedExchange(&c->lock, 1)) { }
    const int same = c->ea == desc_ea && c->h == h;
    c->ea = desc_ea; c->h = h;
    _InterlockedExchange(&c->lock, 0);
    for (int i = 0; i < 48; i++) {
        uint32_t cur = s_cm[i].sig;
        if (!cur) { cur = (uint32_t)_InterlockedCompareExchange((volatile LONG*)&s_cm[i].sig, (LONG)sig, 0); if (!cur) cur = sig; }
        if (cur != sig) continue;
        _InterlockedIncrement64(&s_cm[i].jobs); if (same) _InterlockedIncrement64(&s_cm[i].same);
        _InterlockedExchangeAdd64(&s_cm[i].bytes, (LONG64)bytes);
        break;
    }
    if (!_InterlockedExchange(&s_once, 1)) atexit(wj_census_print);
    if ((_InterlockedIncrement64(&s_total) & 0x1FFFF) == 0) wj_census_print();
}

/* WWSJOB_PUT_CENSUS=<n> (diagnostic, read only; 5-1 fresh-eyes review 12-15): one job in n per worker
 * thread (1 = every job) has its PUTs compared with what main memory already holds and its payload
 * hashed (spu_put_census_*, spu_channels.c). Per module: jobs measured, jobs whose every PUT wrote the
 * bytes already there ("changed nothing"), jobs whose payload equals the last measured run at the same
 * descriptor address ("same answer"), PUT commands and bytes identical, and the same for RSX memory.
 * The upper bound of any exact "skip a job / a character whose result did not change". Every 2^14
 * measured jobs and at exit. */
extern volatile int g_spu_put_census;
extern void spu_put_census_begin(spu_context* ctx);
extern int  spu_put_census_end(spu_context* ctx, uint64_t out[8]);
static int s_pcen = -1;
typedef struct { uint32_t sig; volatile LONG64 jobs, lost, nochange, sameans, noput, cmds, cmds_same, bytes, bytes_same, rsx, rsx_same, skipped; } WjPutMod;
static WjPutMod s_pm[48];
static WjCensusSlot s_pcs[1 << 15];
static void wj_put_census_print(void)
{
    fprintf(stderr, "[put-census] per module: jobs measured | changed nothing | same answer as last run | no PUT | PUTs same | bytes same | RSX bytes same\n");
    for (int i = 0; i < 48 && s_pm[i].sig; i++) {
        const WjPutMod* m = &s_pm[i];
        const double j = m->jobs ? (double)m->jobs : 1.0;
        fprintf(stderr, "[put-census]   %-10s %08X  jobs %8lld (lost %lld)  nochange %5.1f%%  sameans %5.1f%%  noput %5.1f%%  puts %lld same %5.1f%%  bytes/job %lld same %5.1f%%  rsx %lld same %5.1f%%\n",
                wwsjob_module_label(m->sig), (unsigned)m->sig, (long long)m->jobs, (long long)m->lost,
                100.0 * m->nochange / j, 100.0 * m->sameans / j, 100.0 * m->noput / j,
                (long long)m->cmds, m->cmds ? 100.0 * m->cmds_same / m->cmds : 0.0,
                m->jobs ? (long long)(m->bytes / m->jobs) : 0ll, m->bytes ? 100.0 * m->bytes_same / m->bytes : 0.0,
                (long long)m->rsx, m->rsx ? 100.0 * m->rsx_same / m->rsx : 0.0);
    }
}
static void wj_put_census_job(uint32_t sig, uint32_t desc_ea, int ok, const uint64_t c[8])
{
    static volatile LONG64 s_total; static volatile LONG s_once;
    int same_ans = 0;
    if (ok && c[0]) {
        WjCensusSlot* cs = &s_pcs[(desc_ea * 0x9E3779B1u) >> 17];
        while (_InterlockedExchange(&cs->lock, 1)) { }
        same_ans = cs->ea == desc_ea && cs->h == c[7];
        cs->ea = desc_ea; cs->h = c[7];
        _InterlockedExchange(&cs->lock, 0);
    }
    for (int i = 0; i < 48; i++) {
        uint32_t cur = s_pm[i].sig;
        if (!cur) { cur = (uint32_t)_InterlockedCompareExchange((volatile LONG*)&s_pm[i].sig, (LONG)sig, 0); if (!cur) cur = sig; }
        if (cur != sig) continue;
        WjPutMod* m = &s_pm[i];
        if (!ok) { _InterlockedIncrement64(&m->lost); break; }
        _InterlockedIncrement64(&m->jobs);
        if (!c[0]) _InterlockedIncrement64(&m->noput);
        else {
            if (c[1] == c[0]) _InterlockedIncrement64(&m->nochange);
            if (same_ans) _InterlockedIncrement64(&m->sameans);
        }
        _InterlockedExchangeAdd64(&m->cmds, (LONG64)c[0]); _InterlockedExchangeAdd64(&m->cmds_same, (LONG64)c[1]);
        _InterlockedExchangeAdd64(&m->bytes, (LONG64)c[2]); _InterlockedExchangeAdd64(&m->bytes_same, (LONG64)c[3]);
        _InterlockedExchangeAdd64(&m->rsx, (LONG64)c[4]); _InterlockedExchangeAdd64(&m->rsx_same, (LONG64)c[5]);
        _InterlockedExchangeAdd64(&m->skipped, (LONG64)c[6]);
        break;
    }
    if (!_InterlockedExchange(&s_once, 1)) atexit(wj_put_census_print);
    if ((_InterlockedIncrement64(&s_total) & 0x3FFF) == 0) wj_put_census_print();
}

#include "wwsjob_overlap.h"

static int stage(WjWorker* w, uint32_t desc_ea, uint32_t desc_bytes, uint32_t* run_seen)
{
    spu_context* ctx = w->ctx;
    memset(w->set, 0, sizeof w->set);
    w->desc_ea = desc_ea; w->desc_bytes = desc_bytes;
    w->n_notify = 0;
    w->params_off = 0;
    *run_seen = 0;
    int ok = 1;
    if (desc_bytes > 0x400) desc_bytes = 0x400;
    memcpy(ctx->ls + 0xC00, vm_base + desc_ea, desc_bytes);   /* the manager keeps it at 0xC00 */
    for (uint32_t off = 0; off + 8 <= desc_bytes; off += 8) {
        const uint32_t w0 = be32(desc_ea + off), w1 = be32(desc_ea + off + 4);
        const uint32_t type = (w0 >> 9) & 7, s = (w0 >> 5) & 15;
        if (type == 0 && w0 == 0 && w1 == 0) break;
        switch (type) {
        case 1:
            w->set[s].declared = 1;
            w->set[s].lsa = (w1 >> 24) << 10;
            w->set[s].pages = (w1 >> 16) & 0xFF;
            w->set[s].bufs = (w1 >> 8) & 0xFF;
            break;
        case 2:
            /* Flag 0x8000: loaded before the job (and shared: the manager
             * reuses a resident buffer with the same EA). Without it the set
             * is only space plus an EA the job uses through get-buffer: the
             * lifted manager neither loads nor stores it (its DMA log, run200);
             * the job DMAs it itself. */
            w->set[s].ea = w1;
            w->set[s].bytes = (w0 >> 16) * 4;
            if (w1 && w->set[s].bytes) {
                if (w0 & 0x8000u) {
                    /* MFC transfers keep the EA's low four bits: the manager loads
                     * from EA & ~15 into the set base, and the job adds EA & 15
                     * (get-buffer returns the base and the real EA). */
                    int skip = 0;
                    if (s_mod_keep < 0) { const char* e = getenv("WWSJOB_MODULE_KEEP"); s_mod_keep = e ? atoi(e) : 0; }
                    if (s_mod_keep > 0 && w->set[s].lsa == WJ_MODULE_LSA) {
                        const uint32_t nb = (w->set[s].bytes + (w1 & 15u) + 15) & ~15u;
                        if (w->mod_ok && w->mod_ea == w1 && w->mod_bytes == nb && WJ_MODULE_LSA + nb <= 0x40000u) {
                            if (s_mod_keep == 1) {
                                if (!wj_mod_keep_allowed(be32(w1 & ~15u))) goto no_keep;
                                /* WWSJOB_MODULE_KEEP_AB=<secs>: skip and copy in turns ("[module-keep] on|off"),
                                 * so one flight's FPS and staging time split by state. Both are exact. */
                                { static int s_ab = -1; static volatile LONG s_state = -1, s_tick;
                                  if (s_ab < 0) { const char* e = getenv("WWSJOB_MODULE_KEEP_AB"); s_ab = e ? atoi(e) : 0; if (s_ab < 0) s_ab = 0; }
                                  if (s_ab) {
                                      if ((_InterlockedIncrement(&s_tick) & 63) == 1) {   /* the clock is a system call on the PS5 */
                                          LARGE_INTEGER f, t; QueryPerformanceFrequency(&f); QueryPerformanceCounter(&t);
                                          const LONG off = (LONG)((t.QuadPart / f.QuadPart / s_ab) & 1);
                                          if (_InterlockedExchange(&s_state, off) != off) fprintf(stderr, "[module-keep] %s\n", off ? "off" : "on");
                                      }
                                      if (s_state == 1) goto no_keep;
                                  } }
                                skip = 1;
                                _InterlockedIncrement64(&s_mk_skip); _InterlockedExchangeAdd64(&s_mk_bytes, nb);
                            } else {
                                const uint8_t* a = ctx->ls + WJ_MODULE_LSA; const uint8_t* b = vm_base + (w1 & ~15u);
                                { static volatile LONG s_once; if (!_InterlockedExchange(&s_once, 1)) atexit(wj_mod_keep_print); }
                                wj_mod_keep_tally(be32(w1 & ~15u), memcmp(a, b, nb) != 0);
                                if (memcmp(a, b, nb) == 0) _InterlockedIncrement64(&s_mk_same);
                                else {
                                    uint32_t i = 0; while (i < nb && a[i] == b[i]) i++;
                                    _InterlockedIncrement64(&s_mk_diff);
                                    wj_mod_keep_report(be32(w1 & ~15u), w1, nb, i);
                                }
                                const LONG64 t = s_mk_same + s_mk_diff;
                                if ((t & 0x3FFFF) == 0) wj_mod_keep_print();
                                if ((t & 0xFFFFF) == 0)
                                    fprintf(stderr, "[wwsjob] module-keep check: %lld jobs found their module already loaded; identical %lld, DIFFERENT %lld\n",
                                            (long long)t, (long long)s_mk_same, (long long)s_mk_diff);
                            }
                        }
                    no_keep:
                        w->mod_ea = w1; w->mod_bytes = nb; w->mod_ok = 1;
                    }
                    if (!skip) dma_get(ctx, w->set[s].lsa, w1 & ~15u, w->set[s].bytes + (w1 & 15u), 0);
                    else if ((s_mk_skip & 0x3FFFF) == 0)
                        fprintf(stderr, "[wwsjob] module-keep: %lld program copies skipped (%.1f MB)\n", (long long)s_mk_skip, s_mk_bytes / 1048576.0);
                    w->set[s].loaded = 1;
                } else {
                    w->set[s].output = 1;
                }
            }
            break;
        case 3: break;                 /* buffer-set mask */
        case 4:                        /* on completion, decrement the u16 counter at EA */
            if (w->n_notify < 4) w->notify_ea[w->n_notify++] = w1;
            break;
        case 5:                        /* run: the parameters follow, 16-byte aligned */
            *run_seen = 1;
            w->params_off = (off + 8 + 15) & ~15u;
            break;
        default: {
            static int n = 0;
            if (n++ < 16) fprintf(stderr, "[wwsjob] descriptor 0x%08X: unknown command %08X %08X (type %u)\n",
                                  desc_ea, w0, w1, type);
            ok = 0;
            break; }
        }
        if (*run_seen) break;
    }
    if (s_census < 0) { const char* e = getenv("WWSJOB_INPUT_CENSUS"); s_census = e && *e == '1'; }
    if (s_census && ok) wj_census(w, desc_ea, desc_bytes);
    return ok;
}

/* A job that did not come back through the manager's return address ran off somewhere:
 * a branch into data that happened to decode as `stop`, or the unlifted-branch guard
 * (PS5 flights 125/126, the cutscene after the Roach's first shell rip: the culling job,
 * black background, then a freeze). Local store is no evidence by then, so show what the
 * job was GIVEN, from main memory: its descriptor and the start of every set that was
 * loaded for it. WWSJOB_LOST_LOG=<n> reports the first n (default 6; 0 = off). */
static void wj_report_lost_job(const WjWorker* w)
{
    static int s_max = -1; static volatile LONG s_n, s_lock;
    if (s_max < 0) { const char* e = getenv("WWSJOB_LOST_LOG"); s_max = e && *e ? atoi(e) : 6; }
    const LONG total = _InterlockedIncrement(&s_n);
    if (total > s_max) {
        if ((total & (total - 1)) == 0) fprintf(stderr, "[wwsjob] %ld jobs so far did not return to the manager\n", (long)total);
        return;
    }
    while (_InterlockedExchange(&s_lock, 1)) SwitchToThread();   /* the holder prints */
    const spu_context* ctx = w->ctx;
    fprintf(stderr, "[wwsjob] LOST JOB #%ld: module %08X did not return to the manager (pc 0x%05X, lr 0x%05X, sp 0x%05X, stop 0x%04X); "
                    "descriptor EA 0x%08X, 0x%X bytes, parameters at +0x%X\n", (long)total, spu_ls_read32(ctx, WJ_MODULE_LSA),
            ctx->pc & SPU_LS_MASK, ctx->gpr[0]._u32[0] & SPU_LS_MASK, ctx->gpr[1]._u32[0] & SPU_LS_MASK, (unsigned)ctx->stop_code,
            w->desc_ea, w->desc_bytes, w->params_off);
    for (uint32_t o = 0; o < w->desc_bytes && o < 0x140; o += 16)
        fprintf(stderr, "[wwsjob]   desc +%03X: %08X %08X %08X %08X\n", o, be32(w->desc_ea + o), be32(w->desc_ea + o + 4),
                be32(w->desc_ea + o + 8), be32(w->desc_ea + o + 12));
    for (int s = 0; s < 16; s++) {
        const WjSet* b = &w->set[s];
        if (!b->declared && !b->ea) continue;
        fprintf(stderr, "[wwsjob]   set %2d: LS 0x%05X, %u pages, EA 0x%08X, 0x%X bytes%s%s\n", s, b->lsa, b->pages, b->ea, b->bytes,
                b->loaded ? ", loaded" : "", b->output ? ", not loaded (the job's own)" : "");
        if (!b->loaded || s == 0) continue;                      /* set 0 is the module's code */
        const uint32_t base = b->ea & ~15u, len = b->bytes < 0x200 ? b->bytes : 0x200;
        for (uint32_t o = 0; o < len; o += 16)
            fprintf(stderr, "[wwsjob]     +%03X: %08X %08X %08X %08X\n", o, be32(base + o), be32(base + o + 4),
                    be32(base + o + 8), be32(base + o + 12));
    }
    fflush(stderr);
    _InterlockedExchange(&s_lock, 0);
}

/* WWSJOB_LOST_SNAP=<existing directory> (diagnostic, off by default): keep each job's
 * local store as it was handed over (sets loaded, registers set) and a log of the DMA it
 * issues; when a job is lost, write both, the local store it left behind and the main
 * memory behind every transfer to <dir>/lost-NN-*. The next few jobs of the same module
 * that DO return are written the same way as good-NN-* for comparison. With this a lost
 * job can be read, and re-run, offline. WWSJOB_LOST_SNAP_MOD=<module word hex> limits
 * the copying to one module (0x40000 bytes per job otherwise). */
typedef struct { uint8_t cmd; uint32_t pc, lsa, ea, size, tag, list_off; } WjDma;
#define WJ_SNAP_DMA  128
#define WJ_SNAP_LIST 0x4000
typedef struct WjSnap {
    uint8_t* ls;
    WjDma dma[WJ_SNAP_DMA];
    uint32_t n_dma, n_dropped, list_used;
    uint8_t list[WJ_SNAP_LIST];      /* the list elements of every list command, as issued */
    uint8_t armed;
} WjSnap;
static const char* s_snap_dir; static uint32_t s_snap_mod; static int s_snap_init;
static volatile LONG s_snap_good_left, s_snap_lost_n, s_snap_good_n, s_snap_lock;
static volatile uint32_t s_snap_good_sig;

static void wj_snap_setup(void)
{
    const char* e = getenv("WWSJOB_LOST_SNAP");
    if (e && *e) {
        const char* m = getenv("WWSJOB_LOST_SNAP_MOD");
        s_snap_mod = m ? (uint32_t)strtoul(m, 0, 16) : 0;
        s_snap_dir = e;
        g_wj_trace_any = 1;          /* MFC commands come past wwsjob_trace_cmd */
        fprintf(stderr, "[wwsjob] lost-job snapshots to %s (module %08X; 0 = all)\n", e, s_snap_mod);
    }
    s_snap_init = 1;
}

static void wj_snap_cmd(spu_context* ctx, uint32_t cmd)
{
    if (!s_snap_dir) return;
    WjWorker* const w = *SPU_TS(ctx, SPU_TS_WJ_W, t_w);
    if (!w || w->ctx != ctx || !w->snap || !w->snap->armed) return;
    WjSnap* const sn = w->snap;
    if (sn->n_dma >= WJ_SNAP_DMA) { sn->n_dropped++; return; }
    WjDma* d = &sn->dma[sn->n_dma++];
    d->cmd = (uint8_t)cmd; d->pc = ctx->pc & SPU_LS_MASK; d->lsa = ctx->mfc_lsa; d->ea = ctx->mfc_eal;
    d->size = ctx->mfc_size; d->tag = ctx->mfc_tag; d->list_off = 0xFFFFFFFFu;
    if ((cmd & 0xF4) == 0x44 || (cmd & 0xF4) == 0x24) {          /* GETL / PUTL: EAL is the list in local store */
        uint32_t n = ctx->mfc_size; if (n > 0x800) n = 0x800;
        if (sn->list_used + n <= WJ_SNAP_LIST) {
            const uint32_t la = ctx->mfc_eal & SPU_LS_MASK;
            for (uint32_t o = 0; o < n; o++) sn->list[sn->list_used + o] = ctx->ls[(la + o) & SPU_LS_MASK];
            d->list_off = sn->list_used; sn->list_used += n;
        }
    }
}

static void wj_snap_before(WjWorker* w)
{
    if (!s_snap_init) wj_snap_setup();
    if (!s_snap_dir) return;
    if (w->snap) w->snap->armed = 0;
    if (s_snap_mod && spu_ls_read32(w->ctx, WJ_MODULE_LSA) != s_snap_mod) return;
    if (!w->snap) {
        w->snap = (WjSnap*)calloc(1, sizeof(WjSnap));
        if (w->snap) w->snap->ls = (uint8_t*)malloc(SPU_LS_SIZE);
        if (!w->snap || !w->snap->ls) { free(w->snap); w->snap = NULL; return; }
    }
    memcpy(w->snap->ls, w->ctx->ls, SPU_LS_SIZE);
    w->snap->n_dma = w->snap->n_dropped = w->snap->list_used = 0;
    w->snap->armed = 1;
}

static int wj_mem_ok(uint32_t ea, uint32_t len)
{
#ifdef _WIN32
    const uint8_t* p = vm_base + ea; const uint8_t* const e = p + len;
    while (p < e) {
        MEMORY_BASIC_INFORMATION mi;
        if (!VirtualQuery(p, &mi, sizeof mi) || mi.State != MEM_COMMIT || (mi.Protect & (PAGE_NOACCESS | PAGE_GUARD))) return 0;
        p = (const uint8_t*)mi.BaseAddress + mi.RegionSize;
    }
#else
    (void)ea; (void)len;
#endif
    return 1;
}

static void wj_hex(FILE* f, const char* pre, const uint8_t* p, uint32_t len, uint32_t label0)
{
    for (uint32_t o = 0; o < len; o += 16) {
        fprintf(f, "%s%08X:", pre, label0 + o);
        for (uint32_t k = 0; k < 16 && o + k < len; k++) fprintf(f, "%s%02X", (k & 3) ? "" : " ", p[o + k]);
        fputc(10, f);
    }
}
static void wj_hex_mem(FILE* f, const char* pre, uint32_t ea, uint32_t len)
{
    if (len > 0x10000) len = 0x10000;
    if (!len) return;
    if (ea + len < ea || !wj_mem_ok(ea, len)) { fprintf(f, "%s(main memory 0x%08X + 0x%X is not mapped)%c", pre, ea, len, 10); return; }
    wj_hex(f, pre, vm_base + ea, len, ea);
}

static void wj_snap_write(const WjWorker* w, const char* kind, long n)
{
    const WjSnap* sn = w->snap; const spu_context* ctx = w->ctx;
    char path[600];
    snprintf(path, sizeof path, "%s/%s-%02ld-pre.ls", s_snap_dir, kind, n);
    FILE* f = fopen(path, "wb"); if (f) { fwrite(sn->ls, 1, SPU_LS_SIZE, f); fclose(f); }
    snprintf(path, sizeof path, "%s/%s-%02ld-post.ls", s_snap_dir, kind, n);
    f = fopen(path, "wb"); if (f) { fwrite(ctx->ls, 1, SPU_LS_SIZE, f); fclose(f); }
    snprintf(path, sizeof path, "%s/%s-%02ld-info.txt", s_snap_dir, kind, n);
    f = fopen(path, "w"); if (!f) return;
    fprintf(f, "%s job %ld: module %08X (before the job: %08X)%c", kind, n, spu_ls_read32(ctx, WJ_MODULE_LSA),
            (uint32_t)sn->ls[WJ_MODULE_LSA] << 24 | (uint32_t)sn->ls[WJ_MODULE_LSA + 1] << 16 | (uint32_t)sn->ls[WJ_MODULE_LSA + 2] << 8 | sn->ls[WJ_MODULE_LSA + 3], 10);
    fprintf(f, "after: pc %05X stop %04X status %u returned %u%c", ctx->pc & SPU_LS_MASK, (unsigned)ctx->stop_code, (unsigned)ctx->status, (unsigned)w->returned, 10);
    for (int r = 0; r < 128; r++)
        fprintf(f, "r%-3d %08X %08X %08X %08X%c", r, ctx->gpr[r]._u32[0], ctx->gpr[r]._u32[1], ctx->gpr[r]._u32[2], ctx->gpr[r]._u32[3], 10);
    fprintf(f, "descriptor EA %08X bytes %X params_off %X%c", w->desc_ea, w->desc_bytes, w->params_off, 10);
    wj_hex_mem(f, "  desc ", w->desc_ea, w->desc_bytes);
    for (int s = 0; s < 16; s++) {
        const WjSet* b = &w->set[s];
        if (!b->declared && !b->ea) continue;
        fprintf(f, "set %d: LS %05X pages %u bufs %u EA %08X bytes %X loaded %u output %u%c", s, b->lsa, b->pages, b->bufs, b->ea, b->bytes,
                (unsigned)b->loaded, (unsigned)b->output, 10);
        if (s != 0 && b->ea) wj_hex_mem(f, "  mem ", b->ea & ~15u, b->bytes + (b->ea & 15u));
    }
    fprintf(f, "dma: %u commands (%u more not recorded)%c", sn->n_dma, sn->n_dropped, 10);
    for (uint32_t i = 0; i < sn->n_dma; i++) {
        const WjDma* d = &sn->dma[i];
        fprintf(f, "dma %u: cmd %02X pc %05X lsa %05X ea %08X size %X tag %u%c", i, d->cmd, d->pc, d->lsa & SPU_LS_MASK, d->ea, d->size, d->tag, 10);
        const int is_list = (d->cmd & 0xF4) == 0x44 || (d->cmd & 0xF4) == 0x24;
        const int is_get = (d->cmd & 0x40) != 0;
        if (!is_list) { if (is_get) wj_hex_mem(f, "  mem ", d->ea, d->size); continue; }
        if (d->list_off == 0xFFFFFFFFu) { fprintf(f, "  (list not kept)%c", 10); continue; }
        uint32_t n = d->size; if (n > 0x800) n = 0x800;
        for (uint32_t o = 0; o + 8 <= n; o += 8) {
            const uint8_t* e = sn->list + d->list_off + o;
            const uint32_t ts = (uint32_t)e[0] << 24 | (uint32_t)e[1] << 16 | (uint32_t)e[2] << 8 | e[3];
            const uint32_t ea = (uint32_t)e[4] << 24 | (uint32_t)e[5] << 16 | (uint32_t)e[6] << 8 | e[7];
            fprintf(f, "  elem %u: %08X ea %08X%c", o / 8, ts, ea, 10);
            if (is_get) wj_hex_mem(f, "    mem ", ea, ts & 0x7FFFu);
        }
    }
    fclose(f);
}

/* After a job: write a lost one, or one of the good ones asked for after a loss. */
static void wj_snap_after(WjWorker* w)
{
    if (!s_snap_dir || !w->snap || !w->snap->armed) return;
    w->snap->armed = 0;
    const uint32_t sig = (uint32_t)w->snap->ls[WJ_MODULE_LSA] << 24 | (uint32_t)w->snap->ls[WJ_MODULE_LSA + 1] << 16 |
                         (uint32_t)w->snap->ls[WJ_MODULE_LSA + 2] << 8 | w->snap->ls[WJ_MODULE_LSA + 3];
    /* WWSJOB_LOST_SNAP_TEST=<n>: write the n-th snapshotted job as "test-01" and the good ones
     * after it, to prove the writer without a lost job. */
    static long s_test = -1; static volatile LONG s_test_n;
    if (s_test < 0) { const char* e = getenv("WWSJOB_LOST_SNAP_TEST"); s_test = e ? atol(e) : 0; }
    if (s_test > 0 && w->returned && _InterlockedIncrement(&s_test_n) == s_test) {
        while (_InterlockedExchange(&s_snap_lock, 1)) SwitchToThread();   /* the holder writes files */
        wj_snap_write(w, "test", 1);
        s_snap_good_sig = sig; s_snap_good_left = 2;
        _InterlockedExchange(&s_snap_lock, 0);
        return;
    }
    if (!w->returned) {
        const LONG n = _InterlockedIncrement(&s_snap_lost_n);
        if (n > 12) return;
        while (_InterlockedExchange(&s_snap_lock, 1)) SwitchToThread();   /* the holder writes files */
        wj_snap_write(w, "lost", n);
        if (n == 1) { s_snap_good_sig = sig; s_snap_good_left = 6; }
        _InterlockedExchange(&s_snap_lock, 0);
        fprintf(stderr, "[wwsjob] lost job %ld written to %s%c", (long)n, s_snap_dir, 10);
    } else if (s_snap_good_left > 0 && sig == s_snap_good_sig) {
        if (_InterlockedDecrement(&s_snap_good_left) < 0) return;
        const LONG n = _InterlockedIncrement(&s_snap_good_n);
        while (_InterlockedExchange(&s_snap_lock, 1)) SwitchToThread();   /* the holder writes files */
        wj_snap_write(w, "good", n);
        _InterlockedExchange(&s_snap_lock, 0);
    }
}

/* WWSJOB_RZ_MODS=<module word hex>[,<module word hex>...]: the jobs of these modules run with
 * MXCSR at round toward zero + FTZ + DAZ, so that sources built with -DSPU_FLOAT_RZ_IMAGE
 * (spu_float_rz_x86.h) compute bit-exact SPU floats with native operations. Only modules built
 * that way: the native-float (SPU_FAST_FLOAT_ONLY) job modules assume round to nearest. */
#if defined(__x86_64__) || defined(_M_X64)
#  include <xmmintrin.h>
static unsigned wj_csr_get(void) { return _mm_getcsr(); }
static void wj_csr_set(unsigned v) { _mm_setcsr(v); }
#else
static unsigned wj_csr_get(void) { return 0; }
static void wj_csr_set(unsigned v) { (void)v; }
#endif
static int wj_rz_module(uint32_t module)
{
    static int s_n = -1;
    static uint32_t s_mods[8];
    int n = __atomic_load_n(&s_n, __ATOMIC_ACQUIRE);
    if (__builtin_expect(n < 0, 0)) {
        int k = 0;
        const char* e = getenv("WWSJOB_RZ_MODS");
        while (e && *e && k < 8) {
            char* end;
            const unsigned long v = strtoul(e, &end, 16);
            if (end == e) break;
            s_mods[k++] = (uint32_t)v;
            e = (*end == ',') ? end + 1 : end;
        }
        if (k) fprintf(stderr, "[spu-rz] WWSJOB_RZ_MODS: %d job module(s) run with native round-toward-zero floats\n", k);
        __atomic_store_n(&s_n, k, __ATOMIC_RELEASE);
        n = k;
    }
    for (int i = 0; i < n; i++) if (s_mods[i] == module) return 1;
    return 0;
}

/* WWSJOB_FACE_MEMO (exact; off by default; from 12-15, the facial animation repeat): skip a
 * job that would change nothing. The face animation job (blendshape, 423B8402) wrote only what memory
 * already held in 52% of its runs at Dawn Siege and 98% in the Fox fight (WWSJOB_PUT_CENSUS).
 *
 * Each run of a memo'd module is traced (spu_jtrace.h): every GET with a hash of the bytes it read and
 * every PUT with a hash of the bytes it wrote. The next job at the same descriptor is skipped only when
 *   - its staged inputs are the same (descriptor, buffer-set table, list, every loaded set's bytes; the
 *     program at the module EA is taken as fixed, as WWSJOB_MODULE_KEEP=1 does),
 *   - every range the last run read holds the same bytes now (so the job would make the same requests
 *     and read the same answers, request by request), and
 *   - every range it wrote still holds what it wrote (so running it again would change nothing).
 * A run that used lock-line operations, signals, mailboxes, a stalling list, memory outside plain guest
 * memory, more than SPU_JT_MAX transfers, or did not return normally is never memo'd.
 * 1 = skip; 2 = check: run every job, and for each one the memo would have skipped confirm (PUT census)
 * that every PUT wrote exactly the bytes already there ("[face-memo] check ... MISMATCH" if not).
 * WWSJOB_FACE_MEMO_AB=<s>: on and off in turns ("[face-memo] on|off"); WWSJOB_FACE_MEMO_MODS=<hex,...>
 * the modules (default 423B8402). Report "[face-memo] per 5 s" (jobs, skipped, us a job by state). */
typedef struct {
    volatile LONG lock;
    uint32_t valid, sig, desc_ea, ng, np, cap;
    uint32_t dec_ea;                /* the run's one atomic decrement (its "done" count), replayed on a skip; 0 none */
    uint8_t* raw; uint32_t raw_n;   /* WWSJOB_FACE_MEMO_DIAG: the staged bytes, to name what changed */
    uint64_t key;
    spu_jt_range* r;                /* ng GETs then np PUTs */
} WjMemo;
#define WJ_MEMO_SLOTS 4096u
static WjMemo s_memo_tab[WJ_MEMO_SLOTS];
static int s_memo = -1, s_memo_ab = 0, s_memo_nmods = 0;
static uint32_t s_memo_mods[8];
static volatile LONG s_memo_state = 0, s_memo_tick;
/* [0] jobs considered [1] skipped (or would skip, check mode) [2] key changed/new [3] a read range changed
 * [4] a written range changed [5] untraceable run [6] slot busy [7] check agreed [8] CHECK MISMATCH
 * [9] recorded [10] us of all considered jobs, on turns x1000 [11] jobs on turns [12] us off x1000 [13] jobs off */
static volatile LONG64 s_mm[16];
static volatile LONG64 s_mm_why[7];   /* untraceable by cause: atomic/signal, list stall, outside memory, too many, mailbox, trace lost, no return */
static SPU_THREAD_LOCAL spu_jtrace* t_memo_tr;
static uint64_t wj_memo_mix(uint64_t h, uint64_t v) { h = (h ^ v) * 0x9E3779B97F4A7C15ull; return h ^ (h >> 29); }
static int wj_memo_mode(uint32_t sig)
{
    if (s_memo < 0) {
        const char* e = getenv("WWSJOB_FACE_MEMO"); const int m = e ? atoi(e) : 0;
        const char* a = getenv("WWSJOB_FACE_MEMO_AB"); s_memo_ab = a ? atoi(a) : 0; if (s_memo_ab < 0) s_memo_ab = 0;
        const char* l = getenv("WWSJOB_FACE_MEMO_MODS");
        if (!l || !*l) l = "423B8402";
        for (const char* q = l; *q && s_memo_nmods < 8; ) {
            char* d; const unsigned long v = strtoul(q, &d, 16);
            if (d == q) break;
            s_memo_mods[s_memo_nmods++] = (uint32_t)v;
            q = (*d == ',') ? d + 1 : d;
        }
        if (m > 0) fprintf(stderr, "[face-memo] WWSJOB_FACE_MEMO=%d (%s), turns %d s, modules %s\n", m, m == 2 ? "check: runs every job" : "skip", s_memo_ab, l);
        s_memo = m > 0 ? m : 0;
    }
    if (!s_memo) return 0;
    int hit = 0;
    for (int i = 0; i < s_memo_nmods; i++) if (s_memo_mods[i] == sig) { hit = 1; break; }
    if (!hit) return 0;
    if (s_memo_ab) {
        if ((_InterlockedIncrement(&s_memo_tick) & 15) == 1) {   /* the clock is a system call on the PS5 */
            LARGE_INTEGER f, t; QueryPerformanceFrequency(&f); QueryPerformanceCounter(&t);
            const LONG off = (LONG)((t.QuadPart / f.QuadPart / s_memo_ab) & 1);
            if (_InterlockedExchange(&s_memo_state, off) != off) fprintf(stderr, "[face-memo] %s\n", off ? "off" : "on");
        }
        if (s_memo_state == 1) return -1;                         /* an off turn: timed, not memo'd */
    }
    return s_memo;
}
/* The staged inputs: everything stage() put in local store, and the job's place in its list. */
static uint64_t wj_memo_key(WjWorker* w, uint32_t sig, uint32_t spurs_ea, uint32_t list_ea)
{
    spu_context* ctx = w->ctx;
    uint64_t h = wj_memo_mix(0xFACE0123456789ull, sig);
    h = wj_memo_mix(h, (uint64_t)w->desc_ea << 32 | w->desc_bytes);
    h = wj_memo_mix(h, (uint64_t)spurs_ea << 32 | list_ea);
    h = wj_memo_mix(h, w->params_off);
    const uint32_t db = w->desc_bytes > 0x400 ? 0x400 : w->desc_bytes;
    h = spu_jt_hash(h, ctx->ls + 0xC00, db);
    for (int s2 = 0; s2 < 16; s2++) {
        const WjSet* b = &w->set[s2];
        if (!b->declared && !b->ea) continue;
        h = wj_memo_mix(h, (uint64_t)s2 << 56 | (uint64_t)b->loaded << 48 | (uint64_t)b->output << 40 | (uint64_t)b->pages << 32 | b->lsa);
        h = wj_memo_mix(h, (uint64_t)b->bufs << 56 | (uint64_t)b->ea << 24 | b->bytes);
        if (b->loaded && b->lsa != WJ_MODULE_LSA) {
            const uint32_t nb = (b->bytes + (b->ea & 15u) + 15) & ~15u;
            if (b->lsa + nb <= SPU_LS_SIZE) h = spu_jt_hash(h, ctx->ls + b->lsa, nb);
        }
    }
    return h;
}
/* WWSJOB_FACE_MEMO_DIAG=1: the staged bytes laid end to end (descriptor, then each loaded set but the
 * program, then spurs/list/params words) so a changed key can be traced to its first changed word. */
static int s_memo_diag = -1;
static uint32_t wj_memo_raw(WjWorker* w, uint32_t spurs_ea, uint32_t list_ea, uint8_t* out, uint32_t cap, uint32_t* marks, int* nmarks)
{
    spu_context* ctx = w->ctx; uint32_t n = 0; *nmarks = 0;
    #define WJ_RAW(src, len) do { uint32_t l_ = (len); if (n + l_ > cap) l_ = cap - n; memcpy(out + n, (src), l_); n += l_; } while (0)
    const uint32_t db = w->desc_bytes > 0x400 ? 0x400 : w->desc_bytes;
    marks[(*nmarks)++] = n; WJ_RAW(ctx->ls + 0xC00, db);
    for (int s2 = 0; s2 < 16 && *nmarks < 15; s2++) {
        const WjSet* b = &w->set[s2];
        if (!b->loaded || b->lsa == WJ_MODULE_LSA) continue;
        const uint32_t nb = (b->bytes + (b->ea & 15u) + 15) & ~15u;
        marks[(*nmarks)++] = n | (uint32_t)s2 << 24; if (b->lsa + nb <= SPU_LS_SIZE) WJ_RAW(ctx->ls + b->lsa, nb);
    }
    uint32_t x[3] = { spurs_ea, list_ea, w->params_off };
    marks[(*nmarks)++] = n | 0xFFu << 24; WJ_RAW(x, sizeof x);
    #undef WJ_RAW
    return n;
}
static void wj_memo_diag(WjMemo* m, WjWorker* w, uint32_t spurs_ea, uint32_t list_ea, int report)
{
    static SPU_THREAD_LOCAL uint8_t* buf; static volatile LONG s_rep;
    if (!buf) buf = (uint8_t*)malloc(16384);
    if (!buf) return;
    uint32_t marks[16]; int nm;
    const uint32_t n = wj_memo_raw(w, spurs_ea, list_ea, buf, 16384, marks, &nm);
    if (report && m->raw && _InterlockedIncrement(&s_rep) <= 40) {
        if (m->raw_n != n) fprintf(stderr, "[face-memo] diag desc 0x%08X: staged size %u -> %u\n", w->desc_ea, m->raw_n, n);
        else for (uint32_t o = 0; o + 4 <= n; o += 4) if (memcmp(m->raw + o, buf + o, 4)) {
            int r = 0; for (int i = 0; i < nm; i++) if ((marks[i] & 0xFFFFFFu) <= o) r = i;
            uint32_t a, b2; memcpy(&a, m->raw + o, 4); memcpy(&b2, buf + o, 4);
            int nd = 0; for (uint32_t q = 0; q + 4 <= n; q += 4) if (memcmp(m->raw + q, buf + q, 4)) nd++;
            fprintf(stderr, "[face-memo] diag desc 0x%08X: first change in %s%u at +0x%X: %08X -> %08X (%d words differ of %u)\n", w->desc_ea,
                    r == 0 ? "descriptor" : (marks[r] >> 24) == 0xFF ? "spurs/list/params" : "set ", r == 0 || (marks[r] >> 24) == 0xFF ? 0u : marks[r] >> 24,
                    o - (marks[r] & 0xFFFFFFu), bswap32(a), bswap32(b2), nd, n / 4);
            if (s_rep <= 3 || (nd > 8 && s_rep <= 12)) {   /* the first few: every changed word, and the sets' places */
                for (int i = 0; i < 16; i++) if (w->set[i].declared || w->set[i].ea)
                    fprintf(stderr, "[face-memo] diag   set %d: LS 0x%05X EA 0x%08X bytes 0x%X loaded %d\n", i, w->set[i].lsa, w->set[i].ea, w->set[i].bytes, w->set[i].loaded);
                for (uint32_t q = 0; q < 0x80; q += 16)
                    fprintf(stderr, "[face-memo] diag   params +0x%02X (LS 0x%05X): %08X %08X %08X %08X\n", q, 0xC00 + w->params_off + q,
                            spu_ls_read32(w->ctx, 0xC00 + w->params_off + q), spu_ls_read32(w->ctx, 0xC00 + w->params_off + q + 4),
                            spu_ls_read32(w->ctx, 0xC00 + w->params_off + q + 8), spu_ls_read32(w->ctx, 0xC00 + w->params_off + q + 12));
                for (uint32_t q = 0; q + 4 <= n; q += 4) if (memcmp(m->raw + q, buf + q, 4)) {
                    int r2 = 0; for (int i = 0; i < nm; i++) if ((marks[i] & 0xFFFFFFu) <= q) r2 = i;
                    uint32_t a2, c2; memcpy(&a2, m->raw + q, 4); memcpy(&c2, buf + q, 4);
                    fprintf(stderr, "[face-memo] diag   region %d +0x%03X: %08X -> %08X\n", r2, q - (marks[r2] & 0xFFFFFFu), bswap32(a2), bswap32(c2));
                }
                for (uint32_t q = 0; q + 16 <= n; q += 16) {
                    int r2 = 0; for (int i = 0; i < nm; i++) if ((marks[i] & 0xFFFFFFu) <= q) r2 = i;
                    if (r2 != 2) continue;
                    uint32_t v[4]; memcpy(v, buf + q, 16);
                    fprintf(stderr, "[face-memo] diag   now region %d +0x%03X: %08X %08X %08X %08X\n", r2, q - (marks[r2] & 0xFFFFFFu), bswap32(v[0]), bswap32(v[1]), bswap32(v[2]), bswap32(v[3]));
                }
            }
            break;
        }
    }
    uint8_t* nr = (uint8_t*)realloc(m->raw, n ? n : 1);
    if (nr) { memcpy(nr, buf, n); m->raw = nr; m->raw_n = n; }
}
static int wj_memo_ranges_hold(const spu_jt_range* r, uint32_t n)
{
    for (uint32_t i = 0; i < n; i++) {
        if (!mfc_ea_range_committed(r[i].ea, r[i].n)) return 0;
        if (spu_jt_hash(0x51ED270B2A6C9F31ull, vm_base + r[i].ea, r[i].n) != r[i].h) return 0;
    }
    return 1;
}
static void wj_memo_print(void)
{
    const double on = s_mm[11] ? s_mm[10] / 1000.0 / (double)s_mm[11] : 0.0, off = s_mm[13] ? s_mm[12] / 1000.0 / (double)s_mm[13] : 0.0;
    fprintf(stderr, "[face-memo] per 5 s: jobs %lld, %s %lld, new/changed inputs %lld, read range changed %lld, written range changed %lld, "
                    "untraceable %lld, busy %lld, recorded %lld; check agreed %lld MISMATCH %lld; us a job: on %.1f (%lld jobs) off %.1f (%lld jobs)\n",
            (long long)s_mm[0], s_memo == 2 ? "would skip" : "skipped", (long long)s_mm[1], (long long)s_mm[2], (long long)s_mm[3],
            (long long)s_mm[4], (long long)s_mm[5], (long long)s_mm[6], (long long)s_mm[9], (long long)s_mm[7], (long long)s_mm[8],
            on, (long long)s_mm[11], off, (long long)s_mm[13]);
    if (s_mm[5]) fprintf(stderr, "[face-memo]   untraceable by cause: atomic or signal %lld, list stall %lld, outside plain memory %lld, too many transfers %lld, mailbox %lld, trace lost %lld, no return %lld\n",
                         (long long)s_mm_why[0], (long long)s_mm_why[1], (long long)s_mm_why[2], (long long)s_mm_why[3], (long long)s_mm_why[4], (long long)s_mm_why[5], (long long)s_mm_why[6]);
    for (int i = 0; i < 7; i++) s_mm_why[i] = 0;
    for (int i = 0; i < 16; i++) if (i != 8) s_mm[i] = 0;          /* mismatches stay counted for the whole run */
}
static void wj_memo_print_exit(void) { fprintf(stderr, "[face-memo] at exit: check MISMATCH total %lld\n", (long long)s_mm[8]); wj_memo_print(); }
static void wj_memo_note_time(int on, long long ticks)
{
    static LARGE_INTEGER f; static long long s_last; static volatile LONG s_plock;
    if (!f.QuadPart) QueryPerformanceFrequency(&f);
    const LONG64 us1000 = (LONG64)(ticks * 1e9 / (double)f.QuadPart);
    if (on) { _InterlockedExchangeAdd64(&s_mm[10], us1000); _InterlockedIncrement64(&s_mm[11]); }
    else    { _InterlockedExchangeAdd64(&s_mm[12], us1000); _InterlockedIncrement64(&s_mm[13]); }
    LARGE_INTEGER t; QueryPerformanceCounter(&t);
    if (!s_last) { s_last = t.QuadPart; atexit(wj_memo_print_exit); }
    if (t.QuadPart - s_last > 5 * f.QuadPart && !_InterlockedExchange(&s_plock, 1)) {
        if (t.QuadPart - s_last > 5 * f.QuadPart) { s_last = t.QuadPart; wj_memo_print(); }
        _InterlockedExchange(&s_plock, 0);
    }
}
static void wj_memo_record(WjMemo* m, uint64_t key, uint32_t sig, uint32_t desc_ea, const spu_jtrace* t)
{
    const uint32_t need = t->ng + t->np;
    if (need > m->cap) {
        spu_jt_range* nr = (spu_jt_range*)realloc(m->r, (size_t)need * sizeof *nr);
        if (!nr) { m->valid = 0; return; }
        m->r = nr; m->cap = need;
    }
    memcpy(m->r, t->g, t->ng * sizeof *m->r);
    memcpy(m->r + t->ng, t->p, t->np * sizeof *m->r);
    m->ng = t->ng; m->np = t->np; m->key = key; m->sig = sig; m->desc_ea = desc_ea; m->dec_ea = t->dec_ea; m->valid = 1;
    _InterlockedIncrement64(&s_mm[9]);
}

/* A skipped job's one atomic step: decrement the big-endian u32 at ea under the lock-line lock, as its
 * GETLLAR / PUTLLC loop would (dec_be16 below does the same for a u16). */
static void wj_memo_dec32(uint32_t ea)
{
    uint32_t* wp = (uint32_t*)(vm_base + ea);
    spu_lockline_lock();
    uint32_t old_be = __atomic_load_n(wp, __ATOMIC_SEQ_CST);
    while (!__atomic_compare_exchange_n(wp, &old_be, bswap32(bswap32(old_be) - 1u), 0, __ATOMIC_SEQ_CST, __ATOMIC_SEQ_CST)) { }
    spu_coh_notify_write(ea);
    spu_lockline_unlock();
}
/* HS_ARMY_ORDER=1 (lab): in how many frames does a soldiers' job (army2) START before the last battalion job (army) of that
 * frame has ENDED? The game does not make them wait: main pushes one army job, then one a battalion, then two waits; the FIRST job
 * appends the soldiers' jobs to the same list and checks nothing, so the right order holds only while main pushes fast enough
 * (func_0070E53C; docs/halves_order_2026-12-24.md of branch halves-order-1). Too early = soldiers are placed by where their
 * battalion was the frame before.
 * Cost: one interlocked add and one clock reading a job of these two modules, no lock, nothing printed here (port main.cpp prints
 * once a second). A battalion job counts itself done, THEN looks whether a soldiers' job has started; a soldiers' job counts itself
 * started before it runs; both adds are full barriers, so an early start is never missed. The first army job opens a frame: no
 * soldiers' job of that frame can run before it (it appends them), and the frame before is over (main has waited for the list), so
 * its reset races with nothing that counts. A frame is too early when ANY battalion was still open, so not every one is visible.
 * HS_ARMY_ORDER_TEST="every,us" (PC test): main is held so long at its next push after the first army job of every so manieth
 * frame has begun, which provokes the wrong order: the counter must see it. */
#define WJ_SIG_ARMY  0x42C01A02u
#define WJ_SIG_ARMY2 0x423DC202u
static struct { char pad0[64]; volatile LONG a2, bt, late, early; volatile LONG64 a2_t, bt_t; char pad1[64]; } s_ao;   /* the open frame */
static struct { volatile LONG64 frames, bad, early, late, gap_min, bt_max, held; char pad[64]; } s_aot = { 0, 0, 0, 0, 0x7FFFFFFFFFFFFFFFll, 0, 0, {0} };
static int s_ao_on = -1, s_ao_every, s_ao_us; static volatile LONG s_ao_hold;
static LONG64 wj_ao_now(void) { LARGE_INTEGER q; QueryPerformanceCounter(&q); return q.QuadPart; }
static int wj_ao_init(void)
{
    const char* e = getenv("HS_ARMY_ORDER_TEST"); if (e) sscanf(e, "%d,%d", &s_ao_every, &s_ao_us);
    e = getenv("HS_ARMY_ORDER"); return s_ao_on = e && *e == '1';
}
/* 0 not the army, 1 the frame's first army job (sets 1 to 6; only it brings the 0x1010 B block), 2 a battalion's (sets 1 to 5: the
 * module handles too), 3 a soldiers' job. Read from traced jobs. */
static int wj_ao_kind(const WjWorker* w, uint32_t sig)
{
    if (sig == WJ_SIG_ARMY2) return 3;
    if (sig != WJ_SIG_ARMY) return 0;
    return w->set[6].ea ? 1 : 2;
}
static void wj_ao_start(int kind)
{
    if (kind == 3) { const LONG64 t = wj_ao_now(); if (_InterlockedIncrement(&s_ao.a2) == 1) s_ao.a2_t = t; return; }
    if (kind != 1) return;
    if (s_ao.a2) {                                   /* the frame before, if it had soldiers */
        if (s_ao.late) { s_aot.bad++; s_aot.early += s_ao.early; s_aot.late += s_ao.late; }
        else if (s_ao.bt) { const LONG64 g = s_ao.a2_t - s_ao.bt_t; if (g < s_aot.gap_min) s_aot.gap_min = g; }
        if (s_ao.bt > s_aot.bt_max) s_aot.bt_max = s_ao.bt;
        s_aot.frames++;
    }
    s_ao.a2 = 0; s_ao.bt = 0; s_ao.late = 0; s_ao.early = 0;
    __atomic_thread_fence(__ATOMIC_SEQ_CST);
    static LONG s_n; if (s_ao_every > 0 && ++s_n % s_ao_every == 0) s_ao_hold = 1;
}
static void wj_ao_end(int kind)
{
    if (kind != 2) return;
    const LONG64 t = wj_ao_now();
    _InterlockedIncrement(&s_ao.bt); s_ao.bt_t = t;
    const LONG a = s_ao.a2;
    if (!a) return;
    _InterlockedIncrement(&s_ao.late);
    for (LONG o = s_ao.early; a > o; ) { const LONG k = _InterlockedCompareExchange(&s_ao.early, a, o); if (k == o) break; o = k; }
}
static void wj_ao_hold(void)
{
    if (!s_ao_hold || !_InterlockedExchange(&s_ao_hold, 0)) return;
    LARGE_INTEGER f; QueryPerformanceFrequency(&f);
    const LONG64 end = wj_ao_now() + f.QuadPart * s_ao_us / 1000000;
    s_aot.held++;
    while (wj_ao_now() < end) _mm_pause();
}
/* for the once-a-second line: totals since the start (frames with soldiers, too early, soldiers' jobs that were, battalion jobs that
 * ended late, most battalions in a frame, frames held by the test) and the smallest gap in microseconds since the last call, -1 = none.
 * (A gap written while it is read can be lost: it is only a hint how near the right frames came.) */
int wwsjob_army_order(long long out[7])
{
    if (s_ao_on <= 0) return 0;
    LARGE_INTEGER f; QueryPerformanceFrequency(&f);
    const LONG64 g = _InterlockedExchange64(&s_aot.gap_min, 0x7FFFFFFFFFFFFFFFll);
    out[0] = s_aot.frames; out[1] = s_aot.bad; out[2] = s_aot.early; out[3] = s_aot.late; out[4] = s_aot.bt_max; out[5] = s_aot.held;
    out[6] = g == 0x7FFFFFFFFFFFFFFFll ? -1 : g * 1000000 / f.QuadPart;
    return 1;
}
static void run_job(WjWorker* w, uint32_t spu_num, uint32_t spurs_ea, uint32_t list_ea)
{
    spu_context* ctx = w->ctx;
    uint8_t* ls = ctx->ls;
    /* context block: the values the lifted manager hands its jobs */
    memset(ls + WJ_CTX_BLOCK, 0, 0x60);
    spu_ls_write32(ctx, WJ_CTX_BLOCK + 0x00, spu_num);
    spu_ls_write32(ctx, WJ_CTX_BLOCK + 0x04, 8);
    spu_ls_write32(ctx, WJ_CTX_BLOCK + 0x0C, spurs_ea);
    spu_ls_write32(ctx, WJ_CTX_BLOCK + 0x18, list_ea);
    spu_ls_write32(ctx, WJ_CTX_BLOCK + 0x1C, 0xFFFF);
    for (int i = 0; i < 4; i++) spu_ls_write32(ctx, WJ_CTX_BLOCK + 0x20 + 4 * i, 0xC00 + w->params_off);
    static const uint32_t table[9] = { 0x15D0, WJ_SVC_GETBUF, 0x1640, WJ_SVC_ALLOC, WJ_SVC_FREE,
                                       WJ_SVC_DONE, 0x19B8, 0x19D8, 0x1958 };
    for (int i = 0; i < 9; i++) spu_ls_write32(ctx, WJ_CTX_BLOCK + 0x30 + 4 * i, table[i]);

    /* tags 0..7 belong to the manager; each loaded set holds 0x20 - set */
    w->tag_mask = 0xFFu;
    for (int s = 1; s < 14; s++) if (w->set[s].ea) w->tag_mask |= 1u << (0x20 - s);

    const uint32_t entry = WJ_MODULE_LSA + spu_ls_read32(ctx, WJ_MODULE_LSA + 0x10);
    memset(ctx->gpr, 0, sizeof ctx->gpr);
    ctx->gpr[0]._u32[0] = WJ_RET_LSA;
    ctx->gpr[1]._u32[0] = WJ_STACK_TOP;
    ctx->gpr[1]._u32[1] = WJ_STACK_TOP - 0x14000;
    for (int i = 0; i < 4; i++) ctx->gpr[3]._u32[i] = WJ_CTX_BLOCK;
    ctx->gpr[4]._u32[1] = 1;
    ctx->pc = entry;
    ctx->int_enable = 0;
    ctx->event_mask = 0;
    ctx->status = SPU_STATUS_RUNNING;
    spu_lifted_fn fn = spu_lifted_lookup(ctx, entry);
    if (!fn) {
        static int n = 0;
        if (n++ < 8) fprintf(stderr, "[wwsjob] no lifted code at job entry 0x%05X (module %08X)\n",
                             entry, spu_ls_read32(ctx, WJ_MODULE_LSA));
        return;
    }
    /* WWSJOB_TRACE_MOD=<module word hex>,<jobs to skip>,<jobs to trace>
     * (temporary): every MFC command and manager call of a few runs of one
     * module, with its buffer sets and parameters, to read its dataflow. */
    static uint32_t tr_mod = 1, tr_skip, tr_cnt; static volatile long tr_seen;
    if (tr_mod == 1) { const char* e = getenv("WWSJOB_TRACE_MOD"); tr_mod = 0;
        if (e) { char* d; tr_mod = (uint32_t)strtoul(e, &d, 16);
                 if (*d == ',') { tr_skip = (uint32_t)strtoul(d + 1, &d, 0); if (*d == ',') tr_cnt = (uint32_t)strtoul(d + 1, 0, 0); } }
        if (!tr_cnt) tr_cnt = 2; }
    int tracing = 0;
    if (tr_mod && spu_ls_read32(ctx, WJ_MODULE_LSA) == tr_mod) {
        const long k = _InterlockedIncrement(&tr_seen);
        if (k > (long)tr_skip && k <= (long)(tr_skip + tr_cnt)) {
            tracing = 1; t_trace = 1; g_wj_trace_any = 1;
            fprintf(stderr, "[jobtrace] BEGIN module %08X job #%ld spu %u params at LS 0x%X\n", tr_mod, k, spu_num, 0xC00 + w->params_off);
            for (int s2 = 0; s2 < 16; s2++) if (w->set[s2].declared || w->set[s2].ea)
                fprintf(stderr, "[jobtrace]   set %d lsa 0x%05X pages %u bufs %u ea 0x%08X bytes 0x%X loaded %d output %d\n", s2,
                        w->set[s2].lsa, w->set[s2].pages, w->set[s2].bufs, w->set[s2].ea, w->set[s2].bytes, w->set[s2].loaded, w->set[s2].output);
            for (uint32_t o = 0; o < 0x80; o += 16)
                fprintf(stderr, "[jobtrace]   param +%02X: %08X %08X %08X %08X\n", o,
                        spu_ls_read32(ctx, 0xC00 + w->params_off + o), spu_ls_read32(ctx, 0xC00 + w->params_off + o + 4),
                        spu_ls_read32(ctx, 0xC00 + w->params_off + o + 8), spu_ls_read32(ctx, 0xC00 + w->params_off + o + 12));
        }
    }
    spu_set_ls_overrides(k_ovr, (int)(sizeof k_ovr / sizeof k_ovr[0]));
    w->returned = 0;
    w->job_seq++;
    wj_snap_before(w);
    w->in_job = 1;
    {   /* WWSJOB_RZ_MODS: this module's floats on the native round-toward-zero path */
        const int rz = wj_rz_module(spu_ls_read32(ctx, WJ_MODULE_LSA));
        const unsigned csr0 = rz ? wj_csr_get() : 0;
        if (rz) wj_csr_set(0xFFC0u);            /* SPU_MXCSR_RZ: exceptions masked, round toward zero, FTZ, DAZ */
        if (s_pcen < 0) { const char* e = getenv("WWSJOB_PUT_CENSUS"); s_pcen = e ? atoi(e) : 0; if (s_pcen < 0) s_pcen = 0; if (s_pcen) g_spu_put_census = 1; }
        static SPU_THREAD_LOCAL uint32_t t_pcn;
        const int pc = s_pcen && (++t_pcn % (uint32_t)s_pcen) == 0;
        /* WWSJOB_FACE_MEMO: skip (or check) a job whose last run's inputs and outputs are all still in place */
        const uint32_t msig = spu_ls_read32(ctx, WJ_MODULE_LSA);
        const int memo = wj_memo_mode(msig);
        const int ao = (s_ao_on < 0 ? wj_ao_init() : s_ao_on) ? wj_ao_kind(w, msig) : 0;   /* HS_ARMY_ORDER */
        if (ao) wj_ao_start(ao);
        WjMemo* m = NULL; uint64_t mkey = 0; int would_skip = 0;
        LARGE_INTEGER mt0 = {0};
        if (memo) QueryPerformanceCounter(&mt0);
        if (memo > 0) {
            _InterlockedIncrement64(&s_mm[0]);
            mkey = wj_memo_key(w, msig, spurs_ea, list_ea);
            uint32_t hi = w->desc_ea * 0x9E3779B1u; hi ^= hi >> 15;
            m = &s_memo_tab[hi & (WJ_MEMO_SLOTS - 1)];
            if (_InterlockedExchange(&m->lock, 1)) { m = NULL; _InterlockedIncrement64(&s_mm[6]); }
            else if (!m->valid || m->key != mkey || m->desc_ea != w->desc_ea || m->sig != msig) {
                _InterlockedIncrement64(&s_mm[2]);
                if (s_memo_diag < 0) { const char* e = getenv("WWSJOB_FACE_MEMO_DIAG"); s_memo_diag = e && *e == '1'; }
                if (s_memo_diag) wj_memo_diag(m, w, spurs_ea, list_ea, m->valid && m->desc_ea == w->desc_ea);
            }
            else if (!wj_memo_ranges_hold(m->r, m->ng)) _InterlockedIncrement64(&s_mm[3]);
            else if (!wj_memo_ranges_hold(m->r + m->ng, m->np)) _InterlockedIncrement64(&s_mm[4]);
            else { would_skip = 1; _InterlockedIncrement64(&s_mm[1]); }
        }
        if (would_skip && memo == 1) {
            w->returned = 1;                    /* as if it ran: it would have written what is already there */
            if (m->dec_ea) wj_memo_dec32(m->dec_ea);   /* ... and counted itself done */
            _InterlockedExchange(&m->lock, 0);
        } else {
            const int chk = would_skip && memo == 2;
            const int pcj = pc || chk;
            if (chk && !g_spu_put_census) g_spu_put_census = 1;
            if (m) {
                if (!t_memo_tr) t_memo_tr = (spu_jtrace*)malloc(sizeof(spu_jtrace));
                if (t_memo_tr) spu_jtrace_begin(ctx, t_memo_tr);
            }
            if (pcj) spu_put_census_begin(ctx);
            spu_run_with_halt(fn, ctx);
            if (pcj) { uint64_t c[8] = {0}; const int ok = spu_put_census_end(ctx, c);
                       if (pc) wj_put_census_job(msig, w->desc_ea, ok, c);
                       if (chk) {
                           if (ok && w->returned && c[6] == 0 && c[1] == c[0]) _InterlockedIncrement64(&s_mm[7]);
                           else {
                               const LONG64 k = _InterlockedIncrement64(&s_mm[8]);
                               if (k <= 12) fprintf(stderr, "[face-memo] check MISMATCH #%lld: module %08X descriptor 0x%08X: %llu PUTs, %llu identical, "
                                                    "%llu not compared, returned %d, census ok %d\n", (long long)k, (unsigned)msig, w->desc_ea,
                                                    (unsigned long long)c[0], (unsigned long long)c[1], (unsigned long long)c[6], w->returned, ok);
                           }
                       } }
            if (m) {
                const int tok = t_memo_tr && spu_jtrace_end(ctx);
                if (chk && tok && m->dec_ea != t_memo_tr->dec_ea) {
                    const LONG64 k = _InterlockedIncrement64(&s_mm[8]);
                    if (k <= 12) fprintf(stderr, "[face-memo] check MISMATCH #%lld: module %08X descriptor 0x%08X: the run's decrement at 0x%08X, the memo's at 0x%08X\n",
                                         (long long)k, (unsigned)msig, w->desc_ea, t_memo_tr->dec_ea, m->dec_ea);
                }
                if (tok && !t_memo_tr->bad && w->returned) wj_memo_record(m, mkey, msig, w->desc_ea, t_memo_tr);
                else {
                    m->valid = 0; _InterlockedIncrement64(&s_mm[5]);
                    const uint32_t why = !tok ? 32u : (t_memo_tr->bad ? t_memo_tr->bad : 64u);
                    for (int b = 0; b < 7; b++) if (why & (1u << b)) _InterlockedIncrement64(&s_mm_why[b]);
                    static volatile LONG s_wn;
                    if (tok && t_memo_tr->bad && _InterlockedIncrement(&s_wn) <= 6)
                        fprintf(stderr, "[face-memo] untraceable run: module %08X descriptor 0x%08X bad %X (first at transfer %u gets %u puts; last EA 0x%08X)\n",
                                (unsigned)msig, w->desc_ea, t_memo_tr->bad, t_memo_tr->bad_at, t_memo_tr->ng, t_memo_tr->np, t_memo_tr->bad_ea);
                }
                _InterlockedExchange(&m->lock, 0);
            }
        }
        if (ao) wj_ao_end(ao);
        if (memo) { LARGE_INTEGER mt1; QueryPerformanceCounter(&mt1); wj_memo_note_time(memo > 0, mt1.QuadPart - mt0.QuadPart); }
        if (rz) wj_csr_set(csr0);
    }
    w->in_job = 0;
    spu_set_ls_overrides(NULL, 0);
    if (!w->returned) { wj_report_lost_job(w); w->mod_ok = 0; }
    wj_snap_after(w);
    if (tracing) { t_trace = 0; fprintf(stderr, "[jobtrace] END\n"); }
    if (g_wwsjob_after_job) g_wwsjob_after_job(ctx, spu_ls_read32(ctx, WJ_MODULE_LSA));
    static int s_out = -1;
    if (s_out < 0) { const char* e = getenv("WWSJOB_NATIVE_OUTPUTS"); s_out = e && *e == '1'; }   /* off: the manager never stores sets (run200 DMA log) */
    if (s_out)
        for (int s2 = 0; s2 < 16; s2++)
            if (w->set[s2].output) { t_cap_src = 1; dma_put(ctx, w->set[s2].lsa, w->set[s2].ea, w->set[s2].bytes, 1); t_cap_src = 0; }
}

/* Atomically decrement the big-endian u16 at ea (the word holding it is CASed,
 * so a PPU lwarx/stwcx on the same word sees the change). */
static void dec_be16(uint32_t ea)
{
    uint32_t* wp = (uint32_t*)(vm_base + (ea & ~3u));
    const int shift = (ea & 2) ? 0 : 16;           /* BE: the u16 at +0 is the high half */
    int zero = 0;
    spu_lockline_lock();
    uint32_t old_be = __atomic_load_n(wp, __ATOMIC_SEQ_CST);
    for (;;) {
        const uint32_t v = bswap32(old_be);
        const uint32_t h = (v >> shift) & 0xFFFF;
        const uint32_t nv = (v & ~(0xFFFFu << shift)) | (((h - 1) & 0xFFFF) << shift);
        if (__atomic_compare_exchange_n(wp, &old_be, bswap32(nv), 0, __ATOMIC_SEQ_CST, __ATOMIC_SEQ_CST)) {
            zero = h == 1;
            if (wj_verbose() >= 2) {
                static int n = 0, u = 0;
                const int every = (h <= 2 || h == 0xFFFF);
                if ((every && u++ < 60) || n++ < 10)
                    fprintf(stderr, "[wwsjob] dec 0x%08X: %u -> %u (word %08X)\n", ea, h, (h - 1) & 0xFFFF, v);
            }
            break;
        }
    }
    spu_coh_notify_write(ea);
    spu_lockline_unlock();
    if (zero && g_wj_bp > 0) wj_bp_zero(ea);       /* WWSJOB_BARRIER_PASS: the hold on the jobs behind it ends here */
}

/* Lane / claim protocol on the list header word at +0x10 (pushed << 16 | next). */
/* Idle workers SLEEP instead of spinning (WWSJOB_NATIVE_SLEEP=1).
 *
 * The game publishes jobs with lwarx/stwcx. on the list header (+0x10, the
 * job-list functions around func_00CAE2D0). ppu_stwcx32 calls
 * wwsjob_native_kick() when a store-conditional lands on a registered header
 * (+0x10..+0x1F), and a job's completion kicks too; a kick bumps g_wj_gen and
 * wakes the sleepers. An idle worker spins WWSJOB_NATIVE_SPIN_US (default 20)
 * -- back-to-back jobs stay instant -- then waits on g_wj_gen for the rest of
 * its linger. The generation is read BEFORE the list, so a publish between the
 * read and the wait changes it and the wait returns at once (no lost wake). A
 * missed kick (a counter the PPU decrements elsewhere) costs at most the 1 ms
 * wait granularity, the same as the kernel's re-admission pass. The linger
 * itself is unchanged: the worker still returns to the kernel on time for the
 * other workloads (Havok's tasks run on these threads). */
#ifdef _WIN32
#pragma comment(lib, "synchronization.lib")
#endif
static volatile LONG g_wj_gen, g_wj_sleepers;
volatile uint32_t g_wj_hdr[2];          /* list_ea + 0x10 of the lists seen; 0 = none */
/* wwsjob_native_help: what the first worker to arrive records for a helping thread */
static volatile int g_wj_help_image = -1;
static uint32_t g_wj_help_spurs;
static unsigned g_wj_help_csr;
#if defined(__x86_64__) || defined(_M_X64)
#  include <xmmintrin.h>
#  define WJ_GETCSR() _mm_getcsr()
#  define WJ_SETCSR(v) _mm_setcsr(v)
#else
#  define WJ_GETCSR() 0u
#  define WJ_SETCSR(v) ((void)(v))
#endif
/* WWSJOB_NATIVE_LOG=3, "[jobcpu]": where the long animation jobs ran. Main's list wait ends with the last of
 * five such jobs a frame; they do the same work and take 4 to 16 ms on the PS5. Each job notes the CPU it
 * starts and ends on and whether a worker was running a job on that CPU's SMT sibling (cpu ^ 1) at either
 * end. g_wj_cpu_jobs counts the workers inside a job by the CPU they started it on (a worker that moved
 * during the job still counts on its first CPU: an approximation, the report says how many moved). */
#if defined(__PROSPERO__)
int32_t sceKernelGetCurrentCpu(void);
#  define WJ_CPU() ((int)sceKernelGetCurrentCpu())
#elif defined(_WIN32)
#  define WJ_CPU() ((int)GetCurrentProcessorNumber())
#else
#  define WJ_CPU() (-1)
#endif
static volatile LONG g_wj_cpu_jobs[64];

/* WWSJOB_NATIVE_LOG=3, for the port's "[animwait]" line: the last long animation jobs, each with the
 * counter readings (QueryPerformanceCounter) of its claim, its run's start (staging done) and its end.
 * wwsjob_long_anim_last gives the one that ended last inside [t0, t1]: the job a list wait of the main
 * thread that covers that span was held open by. Statistics only: a record being rewritten is skipped
 * by its zero end, and a torn one costs a wrong sample, nothing else. */
static struct { volatile long long claim, start, end; } g_wj_long[16];
static volatile LONG g_wj_long_ix;
int wwsjob_long_anim_last(long long t0, long long t1, long long out[3])
{
    long long best = 0; int got = 0;
    for (int i = 0; i < 16; i++) {
        const long long e = g_wj_long[i].end, c = g_wj_long[i].claim, st = g_wj_long[i].start;
        if (!e || e < t0 || e > t1 || e <= best || c > st || st > e) continue;
        best = e; out[0] = c; out[1] = st; out[2] = e; got = 1;
    }
    return got;
}

/* WWSJOB_WAKE_ONE=1 (opt-in): a job the PPU pushes wakes ONE sleeping worker of its list, not every sleeper.
 *
 * Why (PS5, 5-1, flight 221): 0.5 ms of main's frame is the kernel's wake-up call at job pushes. A wake-up of all makes
 * every idle worker runnable for one job; the pusher pays for each, and all but one find the list empty and sleep again.
 * One is enough: a list is claimed strictly in order, so whatever one worker can take or cannot take holds for all of
 * them. Every push signals again, a worker that ends a job looks at the list before it sleeps, and the end of a job
 * still wakes all (barrier and counter waits). A signal cannot be lost: the sleeper counts itself, then compares
 * g_wj_gen under the lock; the pusher bumps g_wj_gen, then reads the count. No sleep is longer than before (the rest
 * of the linger). Sleepers are kept per list, so a push never wakes a worker of the other list instead of its own.
 * A worker that already holds a job and waits for its turn (wj_bp_wait) would use up the one signal without taking the
 * new job: it sleeps apart, and every push and every job end wakes all of those, as before.
 * WWSJOB_WAKE_ONE_AB=<secs>: in turns, "[wake-one] on|off"; off wakes all, on the same condition variables. */
static struct { SRWLOCK lk; CONDITION_VARIABLE cv; volatile LONG n; char pad[64]; } s_w1[3];   /* one per list; [2]: workers that hold a job and wait for its turn. All zero is their ready state */
static int s_w1_on = -1, s_w1_ab; static volatile LONG s_w1_turn = 1; static volatile LONG64 s_w1_kick[2], s_w1_asleep[2], s_w1_t[2];
static int wj_w1(void)
{
    if (s_w1_on < 0) {
        const char* e = getenv("WWSJOB_WAKE_ONE_AB"); s_w1_ab = e && atoi(e) > 0 ? atoi(e) : 0;
        e = getenv("WWSJOB_WAKE_ONE"); s_w1_on = (e && *e == '1') || s_w1_ab;
    }
    return s_w1_on;
}
static void wj_w1_wake(int i, int all)
{
    if (!__atomic_load_n(&s_w1[i].n, __ATOMIC_SEQ_CST)) return;
    AcquireSRWLockExclusive(&s_w1[i].lk); ReleaseSRWLockExclusive(&s_w1[i].lk);   /* a sleeper between its look and its sleep is in by now */
    if (all) WakeAllConditionVariable(&s_w1[i].cv); else WakeConditionVariable(&s_w1[i].cv);
}
void wwsjob_native_kick(void);
/* a store-conditional of the PPU landed on a list's header or lane words */
static void wj_push_kick(uint32_t ea);
void wwsjob_native_push_kick(uint32_t ea) { wj_push_kick(ea); if (s_ao_hold) wj_ao_hold(); }   /* the hold: HS_ARMY_ORDER_TEST only */
static void wj_push_kick(uint32_t ea)
{
    if (!wj_w1()) { wwsjob_native_kick(); return; }
    const int i = g_wj_hdr[1] && ea - g_wj_hdr[1] < 16u;
    InterlockedIncrement(&g_wj_gen);
    if (g_wj_sleepers) WakeByAddressAll((PVOID)&g_wj_gen);              /* a helper in a published wait */
    LARGE_INTEGER t0, t1, f; QueryPerformanceFrequency(&f); QueryPerformanceCounter(&t0);
    if (s_w1_ab) {
        const LONG on = !((t0.QuadPart / f.QuadPart / s_w1_ab) & 1);
        if (_InterlockedExchange(&s_w1_turn, on) != on) {
            fprintf(stderr, "[wake-one] so far, pushes that found sleepers (sleepers each, us each): on %lld (%.2f, %.2f), off %lld (%.2f, %.2f)\n",
                    (long long)s_w1_kick[1], (double)s_w1_asleep[1] / (double)(s_w1_kick[1] ? s_w1_kick[1] : 1), (double)s_w1_t[1] * 1e6 / (double)f.QuadPart / (double)(s_w1_kick[1] ? s_w1_kick[1] : 1),
                    (long long)s_w1_kick[0], (double)s_w1_asleep[0] / (double)(s_w1_kick[0] ? s_w1_kick[0] : 1), (double)s_w1_t[0] * 1e6 / (double)f.QuadPart / (double)(s_w1_kick[0] ? s_w1_kick[0] : 1));
            fprintf(stderr, "[wake-one] %s\n", on ? "on" : "off");
        }
    }
    wj_w1_wake(2, 1);
    const LONG n = s_w1[i].n;
    if (!n) return;
    const int one = s_w1_turn != 0;
    wj_w1_wake(i, !one);
    QueryPerformanceCounter(&t1);
    _InterlockedIncrement64(&s_w1_kick[one]); _InterlockedExchangeAdd64(&s_w1_asleep[one], n); _InterlockedExchangeAdd64(&s_w1_t[one], t1.QuadPart - t0.QuadPart);
}
void spurs_kernel_poke(void);   /* cellSpurs.c */
void wwsjob_native_kick(void)
{
    InterlockedIncrement(&g_wj_gen);
    if (s_w1_on > 0) { wj_w1_wake(0, 1); wj_w1_wake(1, 1); wj_w1_wake(2, 1); }
    if (g_wj_sleepers) WakeByAddressAll((PVOID)&g_wj_gen);
    /* WWSJOB_KERNEL_POKE=1: the SPURS kernel too, so workers that left the
     * job list come back now rather than at its next 1 ms pass */
    static int s_poke = -1;
    if (s_poke < 0) { const char* e = getenv("WWSJOB_KERNEL_POKE"); s_poke = e && *e == '1'; }
    if (s_poke) spurs_kernel_poke();
}
static int wj_sleep_on(void)
{
    static int v = -1;
    if (v < 0) { const char* e = getenv("WWSJOB_NATIVE_SLEEP"); v = e ? atoi(e) : 0; }
    return v;
}
/* Idle step: 1 once the linger is over, else spin or sleep and return 0. */
static int wj_idle(uint32_t list_ea, long long t0, LONG gen_seen, long long linger, long long freq)
{
    static long long s_spin = -1;
    if (s_spin < 0) { const char* e = getenv("WWSJOB_NATIVE_SPIN_US"); s_spin = (long long)(e ? atoi(e) : 20) * freq / 1000000; }
    LARGE_INTEGER t; QueryPerformanceCounter(&t);
    const long long el = t.QuadPart - t0;
    if (el >= linger) return 1;
    if (!wj_sleep_on() || el < s_spin) { YieldProcessor(); return 0; }
    DWORD ms = (DWORD)(((linger - el) * 1000 + freq - 1) / freq);
    if (!ms) ms = 1;
    if (wj_w1()) {
        const int i = !list_ea ? 2 : g_wj_hdr[1] == list_ea + 0x10;      /* 0: from wj_bp_wait */
        if (!i && g_wj_hdr[0] != list_ea + 0x10) { YieldProcessor(); return 0; }   /* a third list: no kick, so it spins as before */
        InterlockedIncrement(&s_w1[i].n);
        AcquireSRWLockExclusive(&s_w1[i].lk);
        if (__atomic_load_n(&g_wj_gen, __ATOMIC_SEQ_CST) == gen_seen) SleepConditionVariableSRW(&s_w1[i].cv, &s_w1[i].lk, ms, 0);
        ReleaseSRWLockExclusive(&s_w1[i].lk);
        InterlockedDecrement(&s_w1[i].n);
        return 0;
    }
    InterlockedIncrement(&g_wj_sleepers);
    LONG cur = gen_seen;
    WaitOnAddress((volatile VOID*)&g_wj_gen, &cur, sizeof cur, ms);
    InterlockedDecrement(&g_wj_sleepers);
    return 0;
}

/* The eight bytes of the list's command `next`, as they lie in memory: size, type (1 job, 2 counter wait, 3 barrier), address. */
static inline uint64_t slot_word(uint32_t slot) { return *(volatile uint64_t*)(vm_base + slot); }
static inline uint32_t slot_type(uint64_t v) { return (uint32_t)(__builtin_bswap64(v) >> 32) & 0xFFFFu; }
static volatile LONG64 s_stale_claims;
/* Claim command `next` for a runner that decided by it as it read it (`sv`). The header alone does not prove that the
 * command is still that one: a thread held up between its read and its claim for a whole round of the list can meet the
 * same two numbers again over another command, and would then run a barrier as a job, or step over a job as if it were a
 * barrier. So the command is read again under the lock every claim takes: nobody else can move the index meanwhile.
 * `due`: a barrier or counter wait must still be over as well. */
static int cas_next_slot(uint32_t list_ea, uint32_t expect_be, uint32_t new_be, uint32_t next, uint64_t sv, int due)
{
    int ok = 0;
    spu_lockline_lock();
    if (*(volatile uint32_t*)(vm_base + list_ea + 0x10) == expect_be) {
        const uint32_t type = slot_type(sv);
        int same = slot_word(list_ea + 0x20 + 8 * next) == sv;
        if (same && due && type == 2) same = be16((uint32_t)__builtin_bswap64(sv)) == 0;
        if (same && due && type == 3)
            for (int l = 0; l < 6; l++) { const uint16_t v = be16(list_ea + 0x14 + 2 * l); if (v != 0xFFFF && v < next) same = 0; }
        if (same) {
            ok = __atomic_compare_exchange_n((uint32_t*)(vm_base + list_ea + 0x10), &expect_be, new_be, 0, __ATOMIC_SEQ_CST, __ATOMIC_SEQ_CST);
            if (ok) spu_coh_notify_write(list_ea + 0x10);
        } else _InterlockedIncrement64(&s_stale_claims);
    }
    spu_lockline_unlock();
    return ok;
}

/* ---- WWSJOB_HELPERS=<n> (0 = off, the default; 1..3): helper threads for a waiting thread ----
 *
 * While the PPU main thread waits for jobs of a list it runs some of them itself
 * (wwsjob_native_help). With this on, up to three more host threads do the same at the same time,
 * under the same rule -- a plain job, claimed only while its index is below the one the waiting
 * thread is waiting for -- and only while a wait is published (wwsjob_helpers_begin / _end).
 * They are not SPURS workers: the game's instance keeps the five it asked for.
 *
 * The list has six lane words and no room for a seventh (the job slots start right behind them).
 * The five workers own the first five; the waiting thread and the helpers form one group on the
 * sixth. Every reader of the lanes (both PPU waits, the culling poll, a barrier command) only asks
 * for the lowest index still running, so the group's word holds the lowest index any of its members
 * is running, 0xFFFF when none is. Each member's index and the word change together under the
 * lock-line lock, and a member enters its index BEFORE it tries the claim, as a worker does.
 *
 * WWSJOB_HELPERS_AB=<secs>: on and off in turns ("[helpers] on|off"); the per-module table is then
 * printed once a turn. WWSJOB_HELPERS_SPIN_US (50): how long an idle helper looks before it sleeps.
 * WWSJOB_HELPERS_CPUS=<mask>: the CPUs they may use (PS5: read by the title's placement).
 * WWSJOB_HELPERS_CHECK=1: the floating-point control word is compared around every helped job, and the
 * protocol is checked: when a wait ends no member may still hold a claimed job the wait was for, the
 * group's lane word must not read idle while a member runs one, and no helper may have claimed a job
 * with no wait published ("[helpers] protocol", all three must stay 0). */
#define WJ_HELP_MAX 4                             /* 0 the waiting thread, 1..3 the helper threads */
static uint32_t s_h_ix[2][WJ_HELP_MAX] = { { ~0u, ~0u, ~0u, ~0u }, { ~0u, ~0u, ~0u, ~0u } };
static volatile LONG s_h_run[WJ_HELP_MAX];        /* in a job now (statistics) */
static volatile LONG s_h_claimed[WJ_HELP_MAX];    /* the claim of its index went through (check mode) */
static volatile LONG64 s_h_want;                  /* the published wait: list << 32 | limit (1..0x10000); 0 = nobody waits */
/* WWSJOB_WAITSPLIT=1 (measures only; needs WWSJOB_NATIVE_LOG=3, whose clock readings it keeps): what a PPU job wait is made of.
 * Every claim leaves a record by list and index: who claimed it (0..4 worker lane, 5 the waiting thread, 6.. helper threads),
 * when it was claimed, when its body began (staged) and ended. A barrier or counter command leaves the time it was passed
 * (module 1). As a wait ends, the waiting thread replays the records that touch it (wwsjob_waitsplit_wait). No lock and no
 * extra wait on the runners' path; a record is written before its lane word goes idle, so the waiter finds it complete. */
typedef struct { volatile uint32_t ix1, sig; volatile int who; volatile LONG64 claim, start, end; } WjWsRec;   /* ix1 = index + 1 */
#define WJ_WS_N 1024
static WjWsRec s_ws[2][WJ_WS_N];
static volatile LONG64 s_ws_pub, s_ws_pub_t, s_ws_none;       /* waits published to the helpers; the last one's time; waits with every job claimed already */
static struct { volatile LONG64 seen, lat, worst, nojob, none0; } s_ws_h[WJ_HELP_MAX];
static int wj_ws(void)
{
    static int v = -1;
    if (v < 0) { const char* e = getenv("WWSJOB_WAITSPLIT"); v = e && *e == '1' && wj_verbose() >= 3; }
    return v;
}
static LONG64 wj_ws_now(void) { LARGE_INTEGER q; QueryPerformanceCounter(&q); return q.QuadPart; }
static WjWsRec* wj_ws_rec(uint32_t list_ea, uint32_t ix)
{
    const int l = g_wj_hdr[0] == list_ea + 0x10 ? 0 : g_wj_hdr[1] == list_ea + 0x10 ? 1 : -1;
    return l < 0 ? NULL : &s_ws[l][ix & (WJ_WS_N - 1)];
}
static void wj_ws_claim(uint32_t list_ea, uint32_t ix, int who, uint32_t sig, LONG64 t)
{
    WjWsRec* r = wj_ws_rec(list_ea, ix);
    if (!r) return;
    __atomic_store_n(&r->ix1, 0, __ATOMIC_SEQ_CST);
    r->sig = sig; r->who = who; r->start = 0; r->end = 0; r->claim = t;
    __atomic_store_n(&r->ix1, ix + 1, __ATOMIC_SEQ_CST);
}
static void wj_ws_body(uint32_t list_ea, uint32_t ix, uint32_t sig, LONG64 t0, LONG64 t1)
{
    WjWsRec* r = wj_ws_rec(list_ea, ix);
    if (!r || r->ix1 != ix + 1) return;
    if (t0) r->start = t0;
    if (t1) { r->sig = sig; __atomic_store_n(&r->end, t1, __ATOMIC_SEQ_CST); }
}
static volatile LONG64 s_hp_waits, s_hp_claims, s_hp_early, s_hp_lane, s_hp_unasked;
static volatile LONG g_wj_epoch;                  /* turn changes of WWSJOB_HELPERS_AB */
static volatile LONG s_h_turn_on = 1;
static int s_h_n = -1, s_h_ab, s_h_check;
static int wj_helpers(void)
{
    if (__builtin_expect(s_h_n < 0, 0)) {
        const char* e = getenv("WWSJOB_HELPERS_AB"); s_h_ab = e && atoi(e) > 0 ? atoi(e) : 0;
        e = getenv("WWSJOB_HELPERS_CHECK"); s_h_check = e && *e == '1';
        e = getenv("WWSJOB_HELPERS");
        int n = e ? atoi(e) : 0;
        s_h_n = n < 0 ? 0 : n > WJ_HELP_MAX - 1 ? WJ_HELP_MAX - 1 : n;
    }
    return s_h_n;
}
/* WWSJOB_HELPERS_LATER=1 (off by default): while the PPU's LIST wait (func_00CAE0E8) is published, a helper THREAD may also claim
 * the next job when its index is at or above the waiter's target, as the five workers do during the same wait. The waiting
 * thread itself keeps its below-target rule, which exists only so that it returns on time. Nothing a worker could not claim at
 * that moment is taken: a plain job at the head of the list, never a barrier or a counter. The group's lane word covers the job
 * for as long as it runs, also when the waiter is back in game code: every later wait, the drain and the barriers read it.
 * Such a claim is one step under the lock-line lock: header, command type and published wait are tested, the lane word written
 * and the index claimed together, so a helper held up in between can never claim from a list that was reset meanwhile.
 * WWSJOB_HELPERS_LATER_AB=<secs>: later jobs taken and not taken in turns ("[helpers-later] on|off"); the helpers stay on.
 * A published wait carries WJ_LATER when it allows this. */
#define WJ_LATER 0x80000000u
#define WJ_EARLY 0x40000000u
#define WJ_LIMIT(want) ((uint32_t)(want) & ~(WJ_LATER | WJ_EARLY))
/* WWSJOB_HELPERS_EARLY=1 (off by default): a standing permission. Once the PPU has pushed a cloth job the helper THREADS may claim from that
 * list although nobody waits yet, by the claim WWSJOB_HELPERS_LATER uses (one locked step: header, command type and permission tested, the group's
 * lane word written, the index claimed), so a helper is one more worker for that time: every later wait, the drain and the barriers read its lane word.
 * A real wait takes the permission's place at once (wwsjob_helpers_begin), and the drain ends it before the game can reset the list
 * (wwsjob_helpers_early_end). WWSJOB_HELPERS_EARLY_AB=<secs>: in turns ("[helpers-early] on|off"). */
static int s_he_n = -1, s_he_ab; static volatile LONG s_he_on = 1; static volatile LONG64 s_he_pub, s_he_claims;
static int wj_early(void)
{
    if (__builtin_expect(s_he_n < 0, 0)) {
        const char* e = getenv("WWSJOB_HELPERS_EARLY_AB"); s_he_ab = e && atoi(e) > 0 ? atoi(e) : 0;
        e = getenv("WWSJOB_HELPERS_EARLY"); s_he_n = (e && *e == '1') || s_he_ab;
    }
    if (!s_he_n || !s_he_ab) return s_he_n;
    LARGE_INTEGER f, t; QueryPerformanceFrequency(&f); QueryPerformanceCounter(&t);
    const LONG on = !((t.QuadPart / f.QuadPart / s_he_ab) & 1);
    if (_InterlockedExchange(&s_he_on, on) != on) fprintf(stderr, "[helpers-early] %s; so far %lld permissions, %lld jobs claimed under one\n", on ? "on" : "off", (long long)s_he_pub, (long long)s_he_claims);
    return on;
}
static int s_hl_n = -1, s_hl_ab; static volatile LONG s_hl_on = 1;
static volatile LONG64 s_hl_claims, s_hl_over, s_hl_type, s_hl_lane, s_hl_slot, s_hl_reset;
static int wj_later(void)                         /* asked as a wait begins, so a wait belongs to one turn */
{
    if (__builtin_expect(s_hl_n < 0, 0)) {
        const char* e = getenv("WWSJOB_HELPERS_LATER_AB"); s_hl_ab = e && atoi(e) > 0 ? atoi(e) : 0;
        e = getenv("WWSJOB_HELPERS_LATER"); s_hl_n = (e && *e == '1') || s_hl_ab;
        if (s_hl_n) fprintf(stderr, "[helpers-later] helper threads may take jobs behind the wait's target: %s\n", s_hl_ab ? "on and off in turns" : "ON");
    }
    if (!s_hl_n || !s_hl_ab) return s_hl_n;
    LARGE_INTEGER f, t; QueryPerformanceFrequency(&f); QueryPerformanceCounter(&t);
    const LONG on = !((t.QuadPart / f.QuadPart / s_hl_ab) & 1);
    if (_InterlockedExchange(&s_hl_on, on) != on) { InterlockedIncrement(&g_wj_epoch); fprintf(stderr, "[helpers-later] %s\n", on ? "on" : "off"); }
    return on;
}
/* WWSJOB_HELPERS_EARLY_ANIM=1 (off by default; port/ext/hs_anim_late.cpp, HS_ANIM_LATE): the same standing permission for the soldiers' animation
 * lists while main has put off its wait for them. It carries the lists' end: a helper takes plain jobs below it and nothing behind it, by the same
 * locked claim. Main gives it when the wait is put off and again after each real wait in between (which takes its place and ends it), and ends it
 * once the lists are waited for. WWSJOB_HELPERS_EARLY_ANIM_AB=<secs>: in turns (said by the [anim-late] line). */
static int s_hm_n = -1, s_hm_ab;
int wwsjob_helpers_anim_on(void)
{
    if (__builtin_expect(s_hm_n < 0, 0)) {
        const char* e = getenv("WWSJOB_HELPERS_EARLY_ANIM_AB"); s_hm_ab = e && atoi(e) > 0 ? atoi(e) : 0;
        e = getenv("WWSJOB_HELPERS_EARLY_ANIM"); s_hm_n = (e && *e == '1') || s_hm_ab;
    }
    if (!s_hm_n || !s_hm_ab) return s_hm_n;
    LARGE_INTEGER f, t; QueryPerformanceFrequency(&f); QueryPerformanceCounter(&t);
    return !((t.QuadPart / f.QuadPart / s_hm_ab) & 1);
}
/* the soldiers' jobs of the frame: who runs them (HS_ANIM_LATE's line). No list, no count. */
static volatile uint32_t s_rg_list, s_rg_lo, s_rg_hi; static volatile LONG64 s_rg_n[3];
void wwsjob_range_off(void) { s_rg_list = 0; }
void wwsjob_range_open(uint32_t list_ea, uint32_t first) { s_rg_list = 0; s_rg_lo = first; s_rg_hi = ~0u; __atomic_store_n(&s_rg_list, list_ea, __ATOMIC_SEQ_CST); }
void wwsjob_range_close(uint32_t end) { s_rg_hi = end; }
void wwsjob_range_counts(long long out[3]) { for (int i = 0; i < 3; i++) out[i] = (long long)s_rg_n[i]; }
static inline void wj_rg(uint32_t list_ea, uint32_t ix, int who) { if (__builtin_expect(s_rg_list == list_ea, 0) && ix >= s_rg_lo && ix < s_rg_hi) _InterlockedIncrement64(&s_rg_n[who]); }
/* member `slot` of the group runs job `ix` of the list (~0u: none) */
static void wj_help_lane(uint32_t list_ea, int slot, uint32_t ix)
{
    const uint32_t ea = list_ea + 0x14 + 2 * 5;
    if (!wj_helpers()) { put_be16(ea, (uint16_t)ix); return; }
    const int l = g_wj_hdr[0] == list_ea + 0x10 ? 0 : 1;
    spu_lockline_lock();
    s_h_ix[l][slot] = ix;
    uint32_t lo = 0xFFFFu;
    for (int i = 0; i < WJ_HELP_MAX; i++) if (s_h_ix[l][i] < lo) lo = s_h_ix[l][i];
    /* one 16-bit store: from one running index to another a torn word could read as "done" */
    __atomic_store_n((uint16_t*)(vm_base + ea), __builtin_bswap16((uint16_t)lo), __ATOMIC_SEQ_CST);
    spu_coh_notify_write(ea);
    spu_lockline_unlock();
}
static int wj_help_claim_later(uint32_t list_ea, int slot, uint32_t hdr_be, uint32_t new_be, uint32_t next, LONG64 want)
{
    const uint32_t ea = list_ea + 0x14 + 2 * 5;
    const int l = g_wj_hdr[0] == list_ea + 0x10 ? 0 : 1;
    int ok = 0;
    spu_lockline_lock();
    if (*(volatile uint32_t*)(vm_base + list_ea + 0x10) == hdr_be && be16(list_ea + 0x20 + 8 * next + 2) == 1
        && __atomic_load_n(&s_h_want, __ATOMIC_SEQ_CST) == want) {
        uint32_t lo = 0xFFFFu;
        s_h_ix[l][slot] = next;
        for (int i = 0; i < WJ_HELP_MAX; i++) if (s_h_ix[l][i] < lo) lo = s_h_ix[l][i];
        __atomic_store_n((uint16_t*)(vm_base + ea), __builtin_bswap16((uint16_t)lo), __ATOMIC_SEQ_CST);   /* lane first, as everywhere */
        ok = __atomic_compare_exchange_n((uint32_t*)(vm_base + list_ea + 0x10), &hdr_be, new_be, 0, __ATOMIC_SEQ_CST, __ATOMIC_SEQ_CST);
        if (!ok) {                               /* the PPU pushed a job in between */
            s_h_ix[l][slot] = ~0u; lo = 0xFFFFu;
            for (int i = 0; i < WJ_HELP_MAX; i++) if (s_h_ix[l][i] < lo) lo = s_h_ix[l][i];
            __atomic_store_n((uint16_t*)(vm_base + ea), __builtin_bswap16((uint16_t)lo), __ATOMIC_SEQ_CST);
        }
        spu_coh_notify_write(ea);
        if (ok) spu_coh_notify_write(list_ea + 0x10);
    }
    spu_lockline_unlock();
    return ok;
}
static void wj_later_bad(volatile LONG64* n, const char* what, int slot, uint32_t ix, uint32_t list_ea)
{
    if (_InterlockedIncrement64(n) <= 8)
        fprintf(stderr, "[helpers] PROTOCOL MISMATCH #: helper %d, job %u of list 0x%08X: %s (header %08X, lane word %04X)\n",
                slot, ix, list_ea, what, be32(list_ea + 0x10), be16(list_ea + 0x14 + 2 * 5));
}
/* WWSJOB_NATIVE_LOG=3: do animation and army jobs run slower when a job runs on the SMT sibling?
 * [job kind][a job on the sibling at neither end / one end / both ends of the job] */
static volatile LONG64 s_smt_n[2][3], s_smt_t[2][3];
static void wj_smt_note(uint32_t sig, int cpu, int sib0, int sib1, long long dt);
/* HS_JOB_STEP=1 (with WWSJOB_NATIVE_LOG=3): how long jobs take while the game's main thread is in a physics step, and outside one, by turn of the
 * sleeping lock-line wait (SPU_LR_BLOCK_AB). A job counts only when it lies whole inside or whole outside. g_ps3_hk_step: set by the port around the world step. */
volatile int g_ps3_hk_step = 0;
extern int spu_lr_block_state(void);
static void wj_step_note(uint32_t sig, int st0, long long dt, long long now, long long hz)
{
    static const uint32_t sg[5] = { 0x423DC202u, 0x427BA002u, 0x43754202u, 0x42D88E02u, 0x43E2EA02u };
    static const char* const nm[5] = { "army2", "renderer", "batchrend", "anim", "cloth alone" };
    static volatile LONG64 s_n[2][2][5], s_t[2][2][5]; static volatile LONG64 s_next; static int s_on = -1;
    if (s_on < 0) { const char* e = getenv("HS_JOB_STEP"); s_on = e && e[0] == '1'; }
    if (!s_on) return;
    const int st1 = g_ps3_hk_step, sl = spu_lr_block_state();
    int k = 0; while (k < 5 && sg[k] != sig) k++;
    if (k < 5 && st0 == st1) { _InterlockedIncrement64(&s_n[sl][st1][k]); _InterlockedExchangeAdd64(&s_t[sl][st1][k], dt); }
    const LONG64 nx = s_next;
    if (now < nx || _InterlockedCompareExchange64(&s_next, now + 20 * hz, nx) != nx || !nx) return;
    for (int s = 0; s < 2; s++) for (int p = 0; p < 2; p++) {
        char l[400]; int n = 0; l[0] = 0;
        for (int i = 0; i < 5; i++) { const LONG64 c = _InterlockedExchange64(&s_n[s][p][i], 0), t = _InterlockedExchange64(&s_t[s][p][i], 0);
            if (c) n += snprintf(l + n, sizeof l - (size_t)n, " %s %lld %.1f", nm[i], (long long)c, (double)t * 1e6 / (double)hz / (double)c); }
        if (n) fprintf(stderr, "[job-step] sleep %s, %s a physics step (jobs, mean us):%s\n", s ? "on" : "off", p ? "inside" : "outside", l);
    }
}
static void wj_smt_note(uint32_t sig, int cpu, int sib0, int sib1, long long dt)
{
    const int k = sig == 0x42D88E02u ? 0 : sig == 0x423DC202u ? 1 : -1;
    if (k < 0 || cpu < 0) return;
    _InterlockedIncrement64(&s_smt_n[k][sib0 + sib1]);
    _InterlockedExchangeAdd64(&s_smt_t[k][sib0 + sib1], dt);
}
/* how many cores (CPU pairs 0-1, 2-3, ... 14-15) have 0, 1 or 2 siblings in a job, and how many of the
 * helping group are in one. Needs WWSJOB_NATIVE_LOG=3 (the count per CPU is kept there only). */
void wwsjob_core_census(int cores[3], int* helping)
{
    cores[0] = cores[1] = cores[2] = 0; *helping = 0;
    for (int c = 0; c < 16; c += 2) cores[(g_wj_cpu_jobs[c] > 0) + (g_wj_cpu_jobs[c + 1] > 0)]++;
    for (int i = 0; i < WJ_HELP_MAX; i++) *helping += s_h_run[i] != 0;
}

/* Drain the list: claim and run jobs until none is claimable. Returns jobs run. */
/* WWSJOB_REPLAY=<dir>;<name>[,<name>...] (test tool, PC): run captured jobs again.
 * <dir>/<name>-info.txt is a WWSJOB_LOST_SNAP capture: its descriptor and every piece of
 * main memory the job read ("desc"/"mem" lines) are put back at their addresses, the job is
 * staged and run on the first worker that comes by, and its local store afterwards goes to
 * <dir>/<name>-replay-<WWSJOB_REPLAY_TAG>.ls. Then the process exits (the game's own memory
 * was overwritten): WWSJOB_REPLAY_EXIT=0 keeps it running. */
typedef struct WjReplay {
    uint8_t* data; uint32_t n_data, cap_data;
    struct { uint32_t ea, len, off; } blk[1024]; uint32_t n_blk;
} WjReplay;
static SPU_THREAD_LOCAL const WjReplay* t_replay;     /* the replayed job's memory, while it runs */

/* Put the captured main memory back. The game the replay runs inside is alive and may use
 * these addresses for something else by now (at the title screen one of the culling job's
 * camera blocks is where a job list lives), so this is done again right before the job is
 * staged and before each of its MFC commands (wwsjob_trace_cmd). */
static void wj_replay_apply(const WjReplay* r)
{
    for (uint32_t i = 0; i < r->n_blk; i++) memcpy(vm_base + r->blk[i].ea, r->data + r->blk[i].off, r->blk[i].len);
}

static void wj_replay_cmd(void) { if (t_replay) wj_replay_apply(t_replay); }

static void wj_replay_one(WjWorker* w, uint32_t spu_num, uint32_t spurs_ea, uint32_t list_ea,
                          const char* dir, const char* name, const char* tag)
{
    char path[600], line[512];
    snprintf(path, sizeof path, "%s/%s-info.txt", dir, name);
    FILE* f = fopen(path, "r");
    if (!f) { fprintf(stderr, "[replay] %s: cannot open %s\n", name, path); return; }
    WjReplay* r = (WjReplay*)calloc(1, sizeof *r);
    uint8_t* pre = (uint8_t*)malloc(SPU_LS_SIZE);
    if (!r || !pre) { fclose(f); free(r); free(pre); return; }
    uint32_t desc_ea = 0, desc_bytes = 0, unmapped = 0, dropped = 0;
    while (fgets(line, sizeof line, f)) {
        const char* p = line;
        while (*p == ' ') p++;
        unsigned a = 0, b = 0;
        if (sscanf(p, "descriptor EA %x bytes %x", &a, &b) == 2) { desc_ea = a; desc_bytes = b; continue; }
        if (strncmp(p, "desc ", 5) == 0) p += 5;
        else if (strncmp(p, "mem ", 4) == 0) p += 4;
        else continue;
        char* e;
        uint32_t ea = (uint32_t)strtoul(p, &e, 16);
        if (*e != ':') continue;
        p = e + 1;
        for (;;) {
            while (*p == ' ') p++;
            const uint32_t v = (uint32_t)strtoul(p, &e, 16);
            if (e == p) break;
            const uint32_t n = (uint32_t)(e - p) / 2;   /* a group is 1 to 4 bytes, big-endian */
            if (n < 1 || n > 4) break;
            if (r->n_data + n > r->cap_data) {
                r->cap_data = r->cap_data ? 2 * r->cap_data : 0x4000;
                r->data = (uint8_t*)realloc(r->data, r->cap_data);
                if (!r->data) { fclose(f); free(r); free(pre); return; }
            }
            if (r->n_blk && r->blk[r->n_blk - 1].ea + r->blk[r->n_blk - 1].len == ea) r->blk[r->n_blk - 1].len += n;
            else if (r->n_blk < 1024) { r->blk[r->n_blk].ea = ea; r->blk[r->n_blk].len = n; r->blk[r->n_blk].off = r->n_data; r->n_blk++; }
            else { dropped += n; ea += n; p = e; continue; }
            for (uint32_t k = 0; k < n; k++) r->data[r->n_data++] = (uint8_t)(v >> (8 * (n - 1 - k)));
            ea += n; p = e;
        }
    }
    fclose(f);
    for (uint32_t i = 0; i < r->n_blk; i++) if (!wj_mem_ok(r->blk[i].ea, r->blk[i].len)) unmapped += r->blk[i].len;
    snprintf(path, sizeof path, "%s/%s-pre.ls", dir, name);
    f = fopen(path, "rb");
    const size_t got = f ? fread(pre, 1, SPU_LS_SIZE, f) : 0;
    if (f) fclose(f);
    if (!desc_ea || unmapped || dropped || got != SPU_LS_SIZE) {
        fprintf(stderr, "[replay] %s: descriptor EA 0x%08X, %u bytes in %u blocks, %u bytes NOT mapped, %u dropped, local store file %u bytes: not run\n",
                name, desc_ea, r->n_data, r->n_blk, unmapped, dropped, (unsigned)got);
        free(r->data); free(r); free(pre);
        return;
    }
    uint32_t run_seen = 0;
    wj_replay_apply(r);
    const int staged = stage(w, desc_ea, desc_bytes, &run_seen);
    spu_context* ctx = w->ctx;
    memcpy(ctx->ls, pre, SPU_LS_SIZE);              /* the local store exactly as the captured job started with */
    free(pre);
    if (!staged) { fprintf(stderr, "[replay] %s: the descriptor did not stage\n", name); free(r->data); free(r); return; }
    g_wj_trace_any = 1;
    t_replay = r;
    run_job(w, spu_num, spurs_ea, list_ea);
    t_replay = NULL;
    uint32_t out = 0;
    for (int s = 0; s < 16; s++) if (w->set[s].output) { out = w->set[s].lsa; break; }
    fprintf(stderr, "[replay] %s: module %08X, %u bytes of memory in %u blocks, returned %u (pc 0x%05X stop 0x%04X); output LS 0x%05X: counts %u %u\n",
            name, spu_ls_read32(ctx, WJ_MODULE_LSA), r->n_data, r->n_blk, (unsigned)w->returned, ctx->pc & SPU_LS_MASK, (unsigned)ctx->stop_code,
            out, out ? spu_ls_read32(ctx, out + 0xC0) : 0, out ? spu_ls_read32(ctx, out + 0xC4) : 0);
    snprintf(path, sizeof path, "%s/%s-replay-%s.ls", dir, name, tag);
    f = fopen(path, "wb");
    if (f) { fwrite(ctx->ls, 1, SPU_LS_SIZE, f); fclose(f); }
    free(r->data); free(r);
}

static void wj_replay(WjWorker* w, uint32_t spu_num, uint32_t spurs_ea, uint32_t list_ea)
{
    static volatile long s_state;      /* 0 unknown, 1 off or done */
    if (s_state) return;
    const char* e = getenv("WWSJOB_REPLAY");
    if (!e || !*e) { s_state = 1; return; }
    if (_InterlockedCompareExchange(&s_state, 1, 0) != 0) return;
    char spec[1024];
    snprintf(spec, sizeof spec, "%s", e);
    char* names = strchr(spec, ';');
    if (!names) { fprintf(stderr, "[replay] WWSJOB_REPLAY=<dir>;<name>[,<name>...]\n"); return; }
    *names++ = 0;
    const char* tag = getenv("WWSJOB_REPLAY_TAG");
    if (!tag || !*tag) tag = "run";
    fprintf(stderr, "[replay] captured jobs from %s (tag %s)\n", spec, tag);
    for (char* n = names; n && *n; ) {
        char* c = strchr(n, ',');
        if (c) *c = 0;
        wj_replay_one(w, spu_num, spurs_ea, list_ea, spec, n, tag);
        n = c ? c + 1 : 0;
    }
    fprintf(stderr, "[replay] done\n");
    fflush(stderr);
    const char* x = getenv("WWSJOB_REPLAY_EXIT");
    if (!(x && *x == '0')) exit(0);
}

/* ---- Batch runner: one worker holds up to four jobs of one module and runs them in step ----
 *
 * Why (2026-12-10, the cloth flags: 158 jobs a frame at Dawn Siege, one flag each): a
 * job module whose hot function wastes three of the four vector lanes can do four jobs' worth
 * of that function at once (port: hs_flags_x4.c) -- but only if four jobs stand at that
 * function at the same time on ONE thread. So a worker that claims a job of the registered
 * module runs it on a coroutine (its own host stack: unwinding instead would lose the lifted
 * caller frames, whose return addresses have no lifted entry). A hook in the job parks it at
 * the function (wwsjob_native_park); the worker then claims the next job if it is of the same
 * module, up to four, calls the registered batch function on the parked contexts, and lets
 * each job go on until it parks again or ends.
 *
 * The list protocol is the workers': a job is claimed with the lane word first, then the
 * claim index; while several claimed jobs are alive the lane word holds the lowest index
 * among them (both PPU waits and the barrier test read "nothing below this is running"),
 * and each job's notify counters are decremented when that job ends.
 * Per host thread, swapped at every switch: the halt landing pad, the current worker (t_w),
 * the local-store overrides. Each job has its own context and local store. */
typedef void (*wwsjob_batch_fn)(spu_context** ctx, int n);
static wwsjob_batch_fn volatile g_wj_batch_fn;
static volatile uint32_t g_wj_batch_sig;          /* the module's first word */
static volatile uint32_t g_wj_batch_ea;           /* where that module is in main memory (learned from a staged job) */
static volatile uint32_t g_wj_batch_set;          /* ... and which buffer set carries it */
extern size_t spu_halt_state_size(void);
extern void spu_halt_state_get(void* env_out, int* armed);
extern void spu_halt_state_set(const void* env, int armed);
static void run_job(WjWorker* w, uint32_t spu_num, uint32_t spurs_ea, uint32_t list_ea);
static void wj_splitchk(WjWorker* w, uint32_t desc_ea, uint32_t desc_bytes, uint32_t spu_num, uint32_t spurs_ea, uint32_t list_ea);
static void wj_numchk(WjWorker* w, uint32_t desc_ea, uint32_t desc_bytes, uint32_t spurs_ea, uint32_t list_ea);

#if defined(_WIN32)
typedef struct WjCo { LPVOID fiber; } WjCo;
static SPU_THREAD_LOCAL LPVOID t_co_main;
static int wj_co_thread_init(void)
{
    if (!t_co_main) t_co_main = IsThreadAFiber() ? GetCurrentFiber() : ConvertThreadToFiberEx(NULL, FIBER_FLAG_FLOAT_SWITCH);
    return t_co_main != NULL;
}
static int wj_co_create(WjCo* c, void (*fn)(void*), void* arg)
{
    c->fiber = CreateFiberEx(0x10000, 0x100000, FIBER_FLAG_FLOAT_SWITCH, (LPFIBER_START_ROUTINE)fn, arg);
    return c->fiber != NULL;
}
static void wj_co_enter(WjCo* c) { SwitchToFiber(c->fiber); }
static void wj_co_leave(WjCo* c) { (void)c; SwitchToFiber(t_co_main); }
#define WJ_CO 1
#elif defined(__x86_64__)
/* System V x86-64: the callee-saved registers, MXCSR and the x87 control word on the old
 * stack, the stack pointers exchanged. */
typedef struct WjCo { void* sp; void* stack; void (*fn)(void*); void* arg; } WjCo;
static SPU_THREAD_LOCAL void* t_co_main_sp;
__attribute__((naked, noinline)) static void wj_co_swap(void** save_sp, void* load_sp)
{
    __asm__("pushq %rbp\n pushq %rbx\n pushq %r12\n pushq %r13\n pushq %r14\n pushq %r15\n"
            "subq $8, %rsp\n stmxcsr (%rsp)\n fnstcw 4(%rsp)\n"
            "movq %rsp, (%rdi)\n movq %rsi, %rsp\n"
            "ldmxcsr (%rsp)\n fldcw 4(%rsp)\n addq $8, %rsp\n"
            "popq %r15\n popq %r14\n popq %r13\n popq %r12\n popq %rbx\n popq %rbp\n ret\n");
}
__attribute__((naked, noinline)) static void wj_co_boot(void)
{
    __asm__("movq %r13, %rdi\n callq *%r12\n ud2\n");
}
static int wj_co_thread_init(void) { return 1; }
static int wj_co_create(WjCo* c, void (*fn)(void*), void* arg)
{
    const size_t size = 0x100000;
    c->stack = malloc(size);
    if (!c->stack) return 0;
    uint64_t* top = (uint64_t*)(((uintptr_t)c->stack + size) & ~(uintptr_t)15);
    /* what wj_co_swap pops: [mxcsr, x87 cw] r15 r14 r13 r12 rbx rbp, then the return into wj_co_boot */
    uint64_t* sp = top - 8;
    uint32_t csr; uint16_t cw;
    __asm__ volatile("stmxcsr %0" : "=m"(csr));
    __asm__ volatile("fnstcw %0" : "=m"(cw));
    sp[0] = (uint64_t)csr | ((uint64_t)cw << 32);
    sp[1] = 0; sp[2] = 0;
    sp[3] = (uint64_t)(uintptr_t)arg;        /* r13 */
    sp[4] = (uint64_t)(uintptr_t)fn;         /* r12 */
    sp[5] = 0; sp[6] = 0;
    sp[7] = (uint64_t)(uintptr_t)wj_co_boot;
    c->sp = sp;
    return 1;
}
static void wj_co_enter(WjCo* c) { wj_co_swap(&t_co_main_sp, c->sp); }
static void wj_co_leave(WjCo* c) { wj_co_swap(&c->sp, t_co_main_sp); }
#define WJ_CO 1
#else
typedef struct WjCo { int unused; } WjCo;
#define WJ_CO 0
#endif

void wwsjob_set_batch(uint32_t module_sig, wwsjob_batch_fn fn)
{
    g_wj_batch_ea = 0;
    g_wj_batch_sig = module_sig;
    g_wj_batch_fn = WJ_CO ? fn : (wwsjob_batch_fn)0;
}

/* a set of the job that runs on ctx: 1 = loaded, 2 = written, 0 = neither (or no job) */
int wwsjob_job_set(spu_context* ctx, int s, uint32_t* lsa, uint32_t* ea, uint32_t* bytes)
{
    WjWorker* const w = *SPU_TS(ctx, SPU_TS_WJ_W, t_w);
    if (!w || w->ctx != ctx || !w->in_job) return 0;
    *lsa = w->set[s].lsa; *ea = w->set[s].ea; *bytes = w->set[s].bytes;
    return w->set[s].output ? 2 : w->set[s].loaded ? 1 : 0;
}

/* For a hook inside a job: may this job park here? */
int wwsjob_native_can_park(spu_context* ctx)
{
    WjWorker* const w = *SPU_TS(ctx, SPU_TS_WJ_W, t_w);
    return w && w->ctx == ctx && w->in_job && w->may_park;
}

#if WJ_CO
/* Park the job at this point. Returns after the batch function has run on its context
 * (0 at once if the job cannot park). Nothing of the job's SPU state changes in between
 * but what the batch function does. */
int wwsjob_native_park(spu_context* ctx)
{
    WjWorker* const w = *SPU_TS(ctx, SPU_TS_WJ_W, t_w);
    if (!w || w->ctx != ctx || !w->in_job || !w->may_park) return 0;
    spu_halt_state_get(w->co_halt_env, &w->co_halt_armed);
    w->parked = 1;
    wj_co_leave(w->co);
    /* resumed: wj_co_run has put the landing pad and t_w back */
    w->parked = 0;
    spu_set_ls_overrides(k_ovr, (int)(sizeof k_ovr / sizeof k_ovr[0]));
    return 1;
}

static void wj_co_main(void* arg)
{
    WjWorker* const w = (WjWorker*)arg;
    for (;;) {
        run_job(w, w->co_spu_num, w->co_spurs_ea, w->co_list_ea);
        w->co_done = 1;
        wj_co_leave(w->co);
    }
}

/* Run (or go on running) w's job on its coroutine until it parks or ends. */
static void wj_co_run(WjWorker* w)
{
    WjWorker* const w_main = t_w;
    jmp_buf m_env; int m_armed;
    spu_halt_state_get(m_env, &m_armed);
    if (w->parked) spu_halt_state_set(w->co_halt_env, w->co_halt_armed);
    t_w = w;
    wj_co_enter(w->co);
    spu_halt_state_set(m_env, m_armed);
    t_w = w_main;
    spu_set_ls_overrides(NULL, 0);
}

static SPU_THREAD_LOCAL WjWorker* t_co_w[4];
static WjWorker* wj_co_worker(int k, int pm_image_id)
{
    WjWorker* w = t_co_w[k];
    if (w) return w;
    w = (WjWorker*)calloc(1, sizeof *w);
    spu_context* ctx = (spu_context*)malloc(sizeof(spu_context));
    WjCo* co = (WjCo*)calloc(1, sizeof *co);
    if (!w || !ctx || !co) { free(w); free(ctx); free(co); return NULL; }
    spu_context_init(ctx, 0);
    ctx->image_id = pm_image_id;
    w->ctx = ctx;
    w->co = co;
    if (!wj_co_create(co, wj_co_main, w)) { free(w); free(ctx); free(co); return NULL; }
    w->co_made = 1;
    t_co_w[k] = w;
    return w;
}

/* The buffer-set command that names the batch module's EA, read from a descriptor in main memory. */
static uint32_t wj_desc_module_ea(uint32_t desc_ea, uint32_t desc_bytes)
{
    const uint32_t set = g_wj_batch_set;
    if (desc_bytes > 0x400) desc_bytes = 0x400;
    for (uint32_t off = 0; off + 8 <= desc_bytes; off += 8) {
        const uint32_t w0 = be32(desc_ea + off), w1 = be32(desc_ea + off + 4);
        const uint32_t type = (w0 >> 9) & 7, s = (w0 >> 5) & 15;
        if (type == 0 && w0 == 0 && w1 == 0) break;
        if (type == 5) break;
        if (type == 2 && s == set) return w1;
    }
    return 0;
}

#include "wwsjob_barrier.h"

static volatile LONG64 s_bat_jobs, s_bat_calls, s_bat_ctxs, s_bat_size[5];
static volatile LONG64 s_hb_size[5];              /* WWSJOB_HELP_BATCH: batch calls of 1..4 made by a helping thread */

static void wj_batch_job_done(WjWorker* w, uint32_t lane, uint32_t list_ea, int helper, WjWorker** a, int na, WjWorker** b, int nb)
{
    if (wj_ws()) wj_ws_body(list_ea, w->index, g_wj_batch_sig, 0, wj_ws_now());
    wj_ov_end(w);
    wj_bc_set(list_ea, w->index, 2);
    __atomic_thread_fence(__ATOMIC_SEQ_CST);
    for (uint32_t i = 0; i < w->n_notify; i++) dec_be16(w->notify_ea[i]);
    uint32_t lo = 0xFFFFFFFFu;
    for (int i = 0; i < na; i++) if (a[i] != w && a[i]->index < lo) lo = a[i]->index;
    for (int i = 0; i < nb; i++) if (b[i] != w && b[i]->index < lo) lo = b[i]->index;
    if (lo != 0xFFFFFFFFu) {                                   /* the lowest index still alive on this lane */
        if (helper) wj_help_lane(list_ea, helper - 1, lo);
        else put_be16(lane, (uint16_t)lo);
    }
    w->may_park = 0;
    wwsjob_native_kick();
    _InterlockedIncrement64(&s_bat_jobs);
}

/* WWSJOB_ANIM_STAGGER=1 -- NOT EXACT, an experiment that stays off (12-10, one of the ideas tried; the
 * fresh-eyes report's frame-staggering). Each soldier-animation job poses one list of characters (its
 * parameter is the address of the list's first record; the game spreads its animators over five lists
 * and builds two sets of lists a frame). With this on a list is posed every other time it comes round,
 * lists in turn, so about half the animation work is done a frame and every character keeps the pose
 * of the frame before on its off frames (animation at half the frame rate; a character's very first
 * frame can be skipped too). It cannot tell near characters from far ones: a list holds both.
 * WWSJOB_ANIM_STAGGER_AB=<secs>: on and off in turns ("[anim-stagger] on|off"). */
static int wj_anim_stagger_skip(const WjWorker* w, uint32_t desc_ea)
{
    static int s_on = -1, s_ab; static volatile LONG s_cnt[256], s_state = -1, s_shown; static volatile LONG64 s_run, s_skip;
    if (s_on < 0) {
        const char* e = getenv("WWSJOB_ANIM_STAGGER_AB"); s_ab = e ? atoi(e) : 0; if (s_ab < 0) s_ab = 0;
        e = getenv("WWSJOB_ANIM_STAGGER"); s_on = (e && *e == '1') || s_ab;
    }
    if (!s_on || spu_ls_read32(w->ctx, WJ_MODULE_LSA) != 0x42D88E02u) return 0;
    const uint32_t first = be32(desc_ea + w->params_off);
    if (_InterlockedIncrement(&s_shown) <= 12)
        fprintf(stderr, "[anim-stagger] job parameters at +0x%X: %08X %08X %08X %08X\n", (unsigned)w->params_off, (unsigned)first,
                (unsigned)be32(desc_ea + w->params_off + 4), (unsigned)be32(desc_ea + w->params_off + 8), (unsigned)be32(desc_ea + w->params_off + 12));
    if (s_ab) {
        LARGE_INTEGER f, t; QueryPerformanceFrequency(&f); QueryPerformanceCounter(&t);
        const LONG off = (LONG)((t.QuadPart / f.QuadPart / s_ab) & 1);
        if (_InterlockedExchange(&s_state, off) != off) fprintf(stderr, "[anim-stagger] %s\n", off ? "off" : "on");
        if (off) return 0;
    }
    const uint32_t batch = ((first >> 4) * 2654435761u) >> 24;   /* one counter per first record */
    const LONG n = _InterlockedIncrement(&s_cnt[batch]);
    const int skip = (n + (LONG)batch) & 1;
    const LONG64 tot = skip ? _InterlockedIncrement64(&s_skip) + s_run : _InterlockedIncrement64(&s_run) + s_skip;
    if ((tot & 0x3FFF) == 0) fprintf(stderr, "[anim-stagger] NOT EXACT: %lld animation jobs run, %lld skipped\n", (long long)s_run, (long long)s_skip);
    return skip;
}

/* The claimed job `index` is of the batch module: run it and the jobs of that module that
 * follow it in the list, up to four alive at a time. The lane word holds `index` on entry.
 * `limit`: only jobs with an index below it are claimed on top of the first (a worker passes
 * 0xFFFFFFFF; a helping thread passes its caller's limit, wwsjob_native_help). `helper`: 0 a
 * worker, else 1 + the helping thread's place in its group (its own counters, the group's lane word). */
static int wj_batch_run(uint32_t list_ea, uint32_t lane, uint32_t spu_num, uint32_t spurs_ea, int pm_image_id,
                        uint32_t index, uint32_t desc_ea, uint32_t desc_bytes, uint32_t limit, int helper)
{
    WjWorker* live[4]; int n = 0;
    WjWorker* all[4];
    for (int k = 0; k < 4; k++) { all[k] = wj_co_worker(k, pm_image_id); if (!all[k]) return 0; }
    const wwsjob_batch_fn fn = g_wj_batch_fn;
    int have_new = 1, ran = 0;
    for (;;) {
        if (have_new) {
            have_new = 0;
            WjWorker* w = NULL;
            for (int k = 0; k < 4 && !w; k++) {
                int used = 0;
                for (int i = 0; i < n; i++) if (live[i] == all[k]) used = 1;
                if (!used) w = all[k];
            }
            w->index = index;
            uint32_t run_seen = 0;
            ran++;
            if (wj_ws()) { const LONG64 t = wj_ws_now(); wj_ws_claim(list_ea, index, helper ? 4 + helper : (int)spu_num, 0, t); wj_ws_body(list_ea, index, 0, t, 0); }
            if (stage(w, desc_ea, desc_bytes, &run_seen)) {
                w->co_spu_num = spu_num; w->co_spurs_ea = spurs_ea; w->co_list_ea = list_ea;
                w->co_done = 0; w->parked = 0; w->may_park = 1;
                wj_ov_begin(w, list_ea, index);
                wj_bc_start(w, list_ea, index);
                wj_co_run(w);
                if (!w->co_done) live[n++] = w;
                else wj_batch_job_done(w, lane, list_ea, helper, live, n, NULL, 0);
            } else wj_batch_job_done(w, lane, list_ea, helper, live, n, NULL, 0);
        }
        if (n > 0 && n < 4) {                    /* one more of the same module, if it is next */
            __atomic_thread_fence(__ATOMIC_SEQ_CST);
            const uint32_t hdr_be = *(volatile uint32_t*)(vm_base + list_ea + 0x10);
            const uint32_t hdr = bswap32(hdr_be);
            const uint32_t pushed = hdr >> 16, next = hdr & 0xFFFF;
            const uint32_t slot = list_ea + 0x20 + 8 * next;
            const uint64_t sv = slot_word(slot);
            if (next < limit && slot_type(sv) == 1) {
                const uint32_t d = (uint32_t)__builtin_bswap64(sv), b = (uint32_t)(__builtin_bswap64(sv) >> 48);
                if (g_wj_batch_ea && wj_desc_module_ea(d, b) == g_wj_batch_ea && (!wj_bp_any() || !wj_bp_blocked(list_ea, next) || wj_bp_free(d, b))) {
                    /* the lane word is at or below `next` already (the lowest live index) */
                    if (cas_next_slot(list_ea, hdr_be, bswap32((pushed << 16) | (next + 1)), next, sv, 0)) {
                        index = next; desc_ea = d; desc_bytes = b;
                        wj_bc_set(list_ea, index, 1);
                        have_new = 1;
                    }
                    continue;                    /* claimed: start it; lost the claim: look again */
                }
            }
        }
        if (n == 0) break;
        spu_context* cx[4];
        for (int i = 0; i < n; i++) cx[i] = live[i]->ctx;
        fn(cx, n);
        _InterlockedIncrement64(&s_bat_calls);
        _InterlockedExchangeAdd64(&s_bat_ctxs, n);
        _InterlockedIncrement64(&s_bat_size[n]);
        if (helper) _InterlockedIncrement64(&s_hb_size[n]);
        WjWorker* still[4]; int m = 0;
        for (int i = 0; i < n; i++) {
            WjWorker* w = live[i];
            wj_co_run(w);
            if (!w->co_done) still[m++] = w;
            else wj_batch_job_done(w, lane, list_ea, helper, still, m, live + i + 1, n - i - 1);
        }
        for (int i = 0; i < m; i++) live[i] = still[i];
        n = m;
    }
    {   const LONG64 c = s_bat_calls;
        static volatile LONG64 s_next = 256;
        if (c >= s_next) {
            s_next = c * 2 < c + 65536 ? c * 2 : c + 65536;
            fprintf(stderr, "[wwsjob] batch: %lld jobs, %lld batch calls, %.2f jobs a call (calls of 1/2/3/4: %lld %lld %lld %lld)\n",
                    (long long)s_bat_jobs, (long long)c, c ? (double)s_bat_ctxs / (double)c : 0.0,
                    (long long)s_bat_size[1], (long long)s_bat_size[2], (long long)s_bat_size[3], (long long)s_bat_size[4]);
        }
    }
    return ran;
}
#else
int wwsjob_native_park(spu_context* ctx) { (void)ctx; return 0; }
#endif

/* The host thread last seen serving each SPU's lane word of a job list (HS_MAIN_LEND=2 in the port:
 * the main thread lends its idle core to the worker its wait is for). A hint only: the reader
 * checks the thread against the ones it placed before doing anything with it. */
#ifndef _WIN32
#include <pthread.h>
#endif
static uintptr_t g_wj_lane_thr[6];
#if defined(_MSC_VER)
#  include <intrin.h>
#else
#  include <x86intrin.h>
#endif
/* Measures only (port/ext/hs_anim_late.cpp, "[late-parts]"): how long each runner has been in a job so far, in TSC ticks. 0 to 5 the workers by
 * SPU number, 6 and 7 the helper threads; each is written by its own thread only, two clock readings (RDTSC, no system call) a job. */
static struct { volatile long long t0, sum; char pad[48]; } g_wj_in[8];
#define WJ_IN_BEGIN(i) (g_wj_in[i].t0 = (long long)__rdtsc())
#define WJ_IN_END(i)   do { const long long wj_t0 = g_wj_in[i].t0; if (wj_t0) { g_wj_in[i].t0 = 0; g_wj_in[i].sum += (long long)__rdtsc() - wj_t0; } } while (0)
void wwsjob_in_job(long long out[2])             /* workers, helpers: the jobs that ended and the part so far of those that run */
{
    out[0] = out[1] = 0;
    const long long t = (long long)__rdtsc();
    for (int i = 0; i < 8; i++) { const long long a = g_wj_in[i].t0, s = g_wj_in[i].sum; out[i >= 6] += s + (a && t > a ? t - a : 0); }
}
/* WWSJOB_TASK_FIRST=1 (default off; _AB=<s>: turns, "[task-first] on|off"): a worker takes no new job while a SPURS task that is
 * ready has not got a processor yet.
 *
 * The PS3: this game gives its task sets (Havok's among them) priority 1 on every SPU and its job list 8, and its job manager asks
 * the SPURS kernel between jobs (LS 0x2BC8) whether something more important waits; then it takes no new job and hands the SPU over.
 * Here a task runs on a host thread of its own, and on the PS5 all threads are SCHED_FIFO of one rank, so a started task waits
 * until a processor is given up. The worker gives its own up between two jobs: no job is interrupted, the list's order is untouched.
 *
 * It cannot hang: a worker that pauses holds no job; it goes on when the task has begun or after WWSJOB_TASK_FIRST_US (default
 * 1000), whichever is first; no more workers pause than tasks wait; and a worker pauses only while another one is inside a job, so
 * the last runner of a list never does (of two that end at one moment at least one sees the other gone: the fence in wj_tf_pause).
 *
 * WWSJOB_TASK_FIRST_HELPERS=1 (default off): the helper threads (WWSJOB_HELPERS) give way too, in the same turns. They run the list's jobs as
 * the workers do, and with the workers alone paused they simply took the jobs left over, so no processor came free. All bounds count
 * workers and helpers together. WWSJOB_TASK_FIRST_WORKERS=0 leaves the workers out (to tell the two halves apart). WWSJOB_TASK_FIRST_PLANT=1 (test): a task that never begins, so every pause ends by the limit. */
extern volatile int g_spu_task_waiting;
extern void (*volatile g_spu_task_started_hook)(unsigned long long waited_us);
static int s_tf_on = -1, s_tf_ab, s_tf_workers = 1, s_tf_helpers; static volatile LONG s_tf_said = -1, s_tf_in, s_tf_sec;
static long long s_tf_limit, s_tf_freq;
static volatile LONG s_tf_n, s_tf_lim, s_tf_last, s_tf_st, s_tf_late, s_tf_lw, s_tf_lh; static volatile LONG64 s_tf_t, s_tf_wait, s_tf_ht; static volatile LONG s_tf_hn;
static int wj_tf_turn(long long now)
{
    return !s_tf_ab ? s_tf_on : !((now / s_tf_freq / s_tf_ab) & 1);
}
static void wj_tf_started(unsigned long long waited_us)          /* on the task's own thread, as it begins */
{
    if (s_tf_in) WakeByAddressAll((PVOID)&g_spu_task_waiting);
    InterlockedIncrement(&s_tf_st); _InterlockedExchangeAdd64(&s_tf_wait, (LONG64)waited_us);
    if (waited_us >= 100) {                                      /* who was inside a job while it waited (as it begins) */
        int w = 0, h = 0;
        for (int i = 0; i < 8; i++) if (g_wj_in[i].t0) { if (i < 6) w++; else h++; }
        InterlockedIncrement(&s_tf_late); InterlockedExchangeAdd(&s_tf_lw, w); InterlockedExchangeAdd(&s_tf_lh, h);
    }
}
/* The turn's mark and the line of the second. By helper 1 (worker 0 without helpers), never by a task: a slow log would hold up the physics. */
static void wj_tf_report(long long now)
{
    if (__atomic_load_n(&s_tf_on, __ATOMIC_ACQUIRE) <= 0) return;
    const int on = wj_tf_turn(now);
    if (s_tf_ab && _InterlockedExchange(&s_tf_said, on) != on) fprintf(stderr, "[task-first] %s\n", on ? "on" : "off");
    const LONG sec = (LONG)(now / s_tf_freq), was = s_tf_sec;
    if (sec == was || InterlockedCompareExchange(&s_tf_sec, sec, was) != was || !was) return;
    const LONG st = InterlockedExchange(&s_tf_st, 0), late = InterlockedExchange(&s_tf_late, 0), n = InterlockedExchange(&s_tf_n, 0);
    const LONG lw = InterlockedExchange(&s_tf_lw, 0), lh = InterlockedExchange(&s_tf_lh, 0);
    const double wt = (double)_InterlockedExchange64(&s_tf_wait, 0), t = (double)_InterlockedExchange64(&s_tf_t, 0) * 1e3 / (double)s_tf_freq;
    fprintf(stderr, "[task-first] %d s, %s: %d tasks began after %.0f us; %d waited 100 us or more, then %.2f workers and %.2f helpers in a job; "
            "pauses %d, %.2f ms in all, ended by the limit %d; not paused as the last runner %d; of the pauses by helpers %d, %.2f ms\n", (int)(sec - was), on ? "on" : "off", (int)st, st ? wt / st : 0.0,
            (int)late, late ? (double)lw / late : 0.0, late ? (double)lh / late : 0.0, (int)n, t, (int)InterlockedExchange(&s_tf_lim, 0), (int)InterlockedExchange(&s_tf_last, 0),
            (int)InterlockedExchange(&s_tf_hn, 0), (double)_InterlockedExchange64(&s_tf_ht, 0) * 1e3 / (double)s_tf_freq);
}
static void wj_tf_init(void)
{
    const char* e = getenv("WWSJOB_TASK_FIRST_AB"); s_tf_ab = e && atoi(e) > 0 ? atoi(e) : 0;
    LARGE_INTEGER f; QueryPerformanceFrequency(&f); s_tf_freq = f.QuadPart;
    e = getenv("WWSJOB_TASK_FIRST_US"); s_tf_limit = (long long)(e && atoi(e) > 0 ? atoi(e) : 1000) * f.QuadPart / 1000000;
    e = getenv("WWSJOB_TASK_FIRST"); const int on = (e && *e == '1') || s_tf_ab;
    e = getenv("WWSJOB_TASK_FIRST_HELPERS"); s_tf_helpers = on && e && *e == '1';
    e = getenv("WWSJOB_TASK_FIRST_WORKERS"); s_tf_workers = !(e && *e == '0');
    if (on) {
        g_spu_task_started_hook = wj_tf_started;
        const char* p = getenv("WWSJOB_TASK_FIRST_PLANT"); const int plant = p && *p == '1';
        if (plant) __atomic_add_fetch(&g_spu_task_waiting, 1, __ATOMIC_SEQ_CST);
        fprintf(stderr, "[task-first] %s between jobs while a ready SPURS task has no processor%s, at most %d us%s\n", !s_tf_helpers ? "a worker pauses" : s_tf_workers ? "a worker or helper pauses" : "a helper pauses", s_tf_ab ? " (in turns)" : "",
                (int)(s_tf_limit * 1000000 / f.QuadPart), plant ? "; TEST: one task that never begins" : "");
    }
    __atomic_store_n(&s_tf_on, on, __ATOMIC_RELEASE);
}
/* Between two jobs. The ticks spent paused. me: a worker's SPU number, or 6, 7 = helper 1, 2 (as in g_wj_in). */
static long long wj_tf_pause(unsigned me)
{
    if (g_spu_task_waiting <= 0) return 0;
    LARGE_INTEGER a, b; QueryPerformanceCounter(&a);
    if (!wj_tf_turn(a.QuadPart)) return 0;
    __atomic_thread_fence(__ATOMIC_SEQ_CST);                     /* its own job's end (WJ_IN_END) before the look at the others */
    int other = 0;
    for (unsigned i = 0; i < (s_tf_helpers ? 8u : 6u); i++) if (i != me && g_wj_in[i].t0) other = 1;
    if (!other) { InterlockedIncrement(&s_tf_last); return 0; }
    const LONG k = InterlockedIncrement(&s_tf_in);               /* the k-th to pause: for the k-th waiting task */
    b = a;
    int cur = g_spu_task_waiting, n = 0;
    while (cur >= k) {
        if (b.QuadPart - a.QuadPart >= s_tf_limit) { InterlockedIncrement(&s_tf_lim); break; }
        n = 1;
        WaitOnAddress((volatile VOID*)&g_spu_task_waiting, &cur, sizeof cur, 1);
        QueryPerformanceCounter(&b);
        cur = g_spu_task_waiting;
    }
    InterlockedDecrement(&s_tf_in);
    if (n) { InterlockedIncrement(&s_tf_n); _InterlockedExchangeAdd64(&s_tf_t, b.QuadPart - a.QuadPart);
             if (me >= 6) { InterlockedIncrement(&s_tf_hn); _InterlockedExchangeAdd64(&s_tf_ht, b.QuadPart - a.QuadPart); } }
    return b.QuadPart - a.QuadPart;
}
static volatile LONG64 s_help_ticks;
long long wwsjob_main_job_ticks(void) { return (long long)s_help_ticks; }      /* jobs run by a waiting thread so far: QueryPerformanceCounter ticks */
uintptr_t wwsjob_native_lane_thread(unsigned spu_num)
{
    return spu_num < 6 ? __atomic_load_n(&g_wj_lane_thr[spu_num], __ATOMIC_RELAXED) : 0;
}
int wwsjob_native_run(uint32_t list_ea, uint32_t spu_num, uint32_t spurs_ea, int pm_image_id)
{
    if (!vm_base || !list_ea || spu_num >= 6) return 0;
#ifdef _WIN32
    __atomic_store_n(&g_wj_lane_thr[spu_num], (uintptr_t)GetCurrentThreadId(), __ATOMIC_RELAXED);
#else
    __atomic_store_n(&g_wj_lane_thr[spu_num], (uintptr_t)pthread_self(), __ATOMIC_RELAXED);
#endif
    WjWorker* w = worker(pm_image_id);
    if (!w) return 0;
    wj_replay(w, spu_num, spurs_ea, list_ea);
    if (g_wj_help_image < 0) { g_wj_help_spurs = spurs_ea; g_wj_help_csr = WJ_GETCSR(); g_wj_help_image = pm_image_id; }   /* wwsjob_native_help */
    const uint32_t lane = list_ea + 0x14 + 2 * spu_num;
    int ran = 0;
    /* WWSJOB_NATIVE_LINGER_US (default 2000): how long an idle worker keeps
     * watching the list before it returns to the SPURS kernel, whose re-admission
     * runs on a 1 ms pass. */
    static long long s_linger_ticks = -1;
    LARGE_INTEGER f, t0, t;
    QueryPerformanceFrequency(&f);
    if (s_linger_ticks < 0) {
        const char* e = getenv("WWSJOB_NATIVE_LINGER_US");
        s_linger_ticks = (long long)(e ? atoi(e) : 2000) * f.QuadPart / 1000000;
    }
    if (__atomic_load_n(&s_tf_on, __ATOMIC_ACQUIRE) < 0) wj_tf_init();
    QueryPerformanceCounter(&t0);
    if (g_wj_hdr[0] != list_ea + 0x10 && g_wj_hdr[1] != list_ea + 0x10) {
        if (!g_wj_hdr[0]) g_wj_hdr[0] = list_ea + 0x10;
        else g_wj_hdr[1] = list_ea + 0x10;   /* a third list: it spins (no kick) */
    }
    g_wj_in[spu_num].t0 = 0;
    for (int spins = 0; spins < 2000; ) {
        WJ_PROF(w, 0);
        WJ_IN_END(spu_num);
        if (s_tf_on > 0) {
            if (s_tf_workers) t0.QuadPart += wj_tf_pause(spu_num);
            if (!spu_num && !wj_helpers()) { LARGE_INTEGER q; QueryPerformanceCounter(&q); wj_tf_report(q.QuadPart); }
        }      /* WWSJOB_TASK_FIRST; the linger does not run meanwhile */
        const LONG gen_seen = g_wj_gen;      /* before the list: see wj_idle */
        __atomic_thread_fence(__ATOMIC_SEQ_CST);
        const uint32_t hdr_be = *(volatile uint32_t*)(vm_base + list_ea + 0x10);
        const uint32_t hdr = bswap32(hdr_be);
        const uint32_t pushed = hdr >> 16, next = hdr & 0xFFFF;
        /* A slot is claimable once it holds a command, whatever "pushed" says:
         * a publisher fills the slot first and raises pushed after, and the
         * PPU's drain wait (func_00CAE13C) scans past pushed to the first empty
         * slot -- a runner that stops at pushed leaves it waiting forever. */
        const uint32_t slot = list_ea + 0x20 + 8 * next;
        const uint64_t sv = slot_word(slot);
        const uint32_t type = slot_type(sv);
        (void)spins;
        if (type == 0) {
            if (wj_idle(list_ea, t0.QuadPart, gen_seen, s_linger_ticks, f.QuadPart)) break;
            continue;
        }
        const uint32_t new_be = bswap32((pushed << 16) | (next + 1));
        if (type == 3) {                             /* barrier: every earlier job finished */
            int busy = 0;
            for (int l = 0; l < 6; l++) { const uint16_t v = be16(list_ea + 0x14 + 2 * l); if (v != 0xFFFF && v < next) busy = 1; }
            if (busy) {
                if (wj_idle(list_ea, t0.QuadPart, gen_seen, s_linger_ticks, f.QuadPart)) break;
                continue;
            }
            if (cas_next_slot(list_ea, hdr_be, new_be, next, sv, 1) && wj_ws()) wj_ws_claim(list_ea, next, (int)spu_num, 1, wj_ws_now());
            continue;
        }
        if (type == 2) {                             /* wait until the u16 counter at EA is 0 */
            if (be16(be32(slot + 4)) != 0) {
                if (wj_bp_any() && be32(slot + 4) == s_bp_ctr && wj_bp_on() && wj_bp_pass(list_ea, next, be32(slot + 4), hdr_be, new_be, sv)) { wj_bp_report(); continue; }   /* WWSJOB_BARRIER_PASS */
                if (wj_verbose() >= 2) { static int n = 0; if (n++ < 6) {
                    const uint32_t wea = be32(slot + 4);
                    fprintf(stderr, "[wwsjob] slot %u waits on 0x%08X = %u; bytes %08X %08X; pushed %u; ring:",
                            next, wea, be16(wea), be32(wea & ~3u), be32((wea & ~3u) + 4), pushed);
                    for (uint32_t k = next; k < next + 10 && k < pushed + 2; k++)
                        fprintf(stderr, " [%u]%08X:%08X", k, be32(list_ea + 0x20 + 8 * k), be32(list_ea + 0x24 + 8 * k));
                    fprintf(stderr, "\n"); } }
                if (wj_idle(list_ea, t0.QuadPart, gen_seen, s_linger_ticks, f.QuadPart)) break;
                continue;
            }
            if (cas_next_slot(list_ea, hdr_be, new_be, next, sv, 1) && wj_ws()) wj_ws_claim(list_ea, next, (int)spu_num, 1, wj_ws_now());
            continue;
        }
        if (type != 1) {
            static int n = 0;
            if (n++ < 16) fprintf(stderr, "[wwsjob] list 0x%08X slot %u: unknown command type %u (%08X %08X)\n",
                                  list_ea, next, type, be32(slot), be32(slot + 4));
            cas_next_slot(list_ea, hdr_be, new_be, next, sv, 0);
            continue;
        }
        put_be16(lane, (uint16_t)next);              /* lane first: the PPU never sees it done early */
        __atomic_thread_fence(__ATOMIC_SEQ_CST);
        if (!cas_next_slot(list_ea, hdr_be, new_be, next, sv, 0)) { put_be16(lane, 0xFFFF); continue; }
        const uint32_t desc_ea = be32(slot + 4), desc_bytes = be16(slot);
        uint32_t run_seen = 0;
        wj_bc_set(list_ea, next, 1);
        wj_rg(list_ea, next, 0);
        WJ_IN_BEGIN(spu_num);
        if (wj_bp_any()) wj_bp_wait(list_ea, next, desc_ea, desc_bytes);
#if WJ_CO
        if (g_wj_batch_fn && g_wj_batch_ea && wj_desc_module_ea(desc_ea, desc_bytes) == g_wj_batch_ea && wj_co_thread_init()) {
            LARGE_INTEGER b0 = {0}, b1; const int bprof = wj_verbose() >= 3;
            if (bprof) QueryPerformanceCounter(&b0);
            const int bc = bprof ? WJ_CPU() : -1;                       /* [jobcpu]: busy on this CPU */
            if (bc >= 0) InterlockedIncrement(&g_wj_cpu_jobs[bc & 63]);
            WJ_PROF(w, g_wj_batch_sig);
            const int k = wj_batch_run(list_ea, lane, spu_num, spurs_ea, pm_image_id, next, desc_ea, desc_bytes, 0xFFFFFFFFu, 0);
            WJ_PROF(w, 0);
            if (bc >= 0) InterlockedDecrement(&g_wj_cpu_jobs[bc & 63]);
            if (k && bprof) {   /* per 5 s: what a batched job costs, staging included (the per-module table does not see these jobs) */
                static volatile LONG64 s_bt, s_bn; static long long s_blast;
                QueryPerformanceCounter(&b1);
                _InterlockedExchangeAdd64(&s_bt, b1.QuadPart - b0.QuadPart); _InterlockedExchangeAdd64(&s_bn, k);
                if (!s_blast) s_blast = b1.QuadPart;
                if (b1.QuadPart - s_blast > 5 * f.QuadPart) {
                    s_blast = b1.QuadPart;
                    fprintf(stderr, "[wwsjob] per 5 s: batched %s jobs %lld, mean %.1f us a job, %.1f ms total\n", wwsjob_module_label(g_wj_batch_sig),
                            (long long)s_bn, s_bn ? s_bt * 1e6 / (double)f.QuadPart / (double)s_bn : 0.0, s_bt * 1e3 / (double)f.QuadPart);
                    s_bt = 0; s_bn = 0;
                }
            }
            if (k) {
                put_be16(lane, 0xFFFF);
                wwsjob_native_kick();
                ran += k;
                spins = 0;
                QueryPerformanceCounter(&t0);
                continue;
            }
        }
#endif
        { LARGE_INTEGER q; QueryPerformanceCounter(&q); t_stage0 = q.QuadPart; }
        if (wj_ws()) wj_ws_claim(list_ea, next, (int)spu_num, 0, t_stage0);
        WJ_PROF(w, 1);
        if (stage(w, desc_ea, desc_bytes, &run_seen) && !wj_anim_stagger_skip(w, desc_ea)) {
            wj_splitchk(w, desc_ea, desc_bytes, spu_num, spurs_ea, list_ea);   /* WWSJOB_SPLITCHK (test tool) */
            wj_numchk(w, desc_ea, desc_bytes, spurs_ea, list_ea);              /* WWSJOB_NUMCHK (test tool) */
            if (g_wj_batch_sig && spu_ls_read32(w->ctx, WJ_MODULE_LSA) == g_wj_batch_sig) {   /* where the batch module lives */
                static volatile long s_seen;
                const long k = _InterlockedIncrement(&s_seen);
                for (uint32_t s2 = 0; s2 < 16; s2++)
                    if (w->set[s2].ea && w->set[s2].lsa == WJ_MODULE_LSA) { g_wj_batch_set = s2; g_wj_batch_ea = w->set[s2].ea; break; }
                if (k <= 3) {
                    fprintf(stderr, "[wwsjob] batch module %08X: EA 0x%08X in set %u; this job's sets:", (unsigned)g_wj_batch_sig, (unsigned)g_wj_batch_ea, (unsigned)g_wj_batch_set);
                    for (int s2 = 0; s2 < 16; s2++) if (w->set[s2].declared || w->set[s2].ea)
                        fprintf(stderr, " [%d lsa %05X ea %08X bytes %X loaded %d]", s2, w->set[s2].lsa, w->set[s2].ea, w->set[s2].bytes, w->set[s2].loaded);
                    fprintf(stderr, "; peek of its descriptor gives %08X\n", (unsigned)wj_desc_module_ea(desc_ea, desc_bytes));
                }
            }
            {   /* a module header must be at 0x4000 (C0DEC0DE at +0x20) */
                if (spu_ls_read32(w->ctx, WJ_MODULE_LSA) == 0x41200000u) {
                    static int n = 0;
                    if (n++ < 3) {
                        const uint32_t ent = WJ_MODULE_LSA + spu_ls_read32(w->ctx, WJ_MODULE_LSA + 0x10);
                        fprintf(stderr, "[wwsjob] module 41200000: EA 0x%08X bytes 0x%X entry 0x%05X lookup %p; header",
                                w->set[0].ea, w->set[0].bytes, ent, (void*)spu_lifted_lookup(w->ctx, ent));
                        for (int k = 0; k < 12; k++) fprintf(stderr, " %08X", spu_ls_read32(w->ctx, WJ_MODULE_LSA + 4 * k));
                        fprintf(stderr, "\n");
                    }
                }
                if (spu_ls_read32(w->ctx, WJ_MODULE_LSA + 0x20) != 0xC0DEC0DEu) {
                    static int n = 0;
                    if (n++ < 6) {
                        fprintf(stderr, "[wwsjob] job %u: no module at 0x4000 (%08X); descriptor 0x%08X (%u bytes):",
                                next, spu_ls_read32(w->ctx, WJ_MODULE_LSA), desc_ea, desc_bytes);
                        for (uint32_t o = 0; o < desc_bytes && o < 0xC0; o += 4) fprintf(stderr, "%s%08X", (o % 16) ? " " : "\n[wwsjob]    ", be32(desc_ea + o));
                        fprintf(stderr, "\n");
                    }
                }
            }
            /* levels 1-2 only: at 3 (the per-module timing) it was ~1200 lines/s */
            if (wj_verbose() && wj_verbose() < 3 && ran < 4)
                fprintf(stderr, "[wwsjob] spu %u job %u desc 0x%08X (%u bytes) module %s %08X\n",
                        spu_num, next, desc_ea, desc_bytes, wwsjob_module_label(spu_ls_read32(w->ctx, WJ_MODULE_LSA)),
                        spu_ls_read32(w->ctx, WJ_MODULE_LSA));
            extern SPU_THREAD_LOCAL unsigned long long g_spu_cnt_ib, g_spu_cnt_lk, g_spu_cnt_dma, g_spu_cnt_dc, g_spu_cnt_lj;
            /* The per-module timing (level 3) only: the clocks and counters were
             * read around every job whatever the level -- 2 GetThreadTimes (on
             * POSIX a global-mutex shim + a thread-CPU-clock syscall), 2 cycle
             * and 2 QPC reads and 5 thread-locals per job, on the job chain the
             * PPU waits on (swarm q_spu_jobs.md / q_diag_sweep.md). */
            const int prof3 = wj_verbose() >= 3;
            unsigned long long c_ib = 0, c_lk = 0, c_dma = 0, c_dc = 0, c_lj = 0;
            LARGE_INTEGER js0 = {0}, js1 = {0}; int hkst0 = 0;
            ULONG64 cyc0 = 0, cyc1 = 0;
            FILETIME kt0 = {0}, ut0 = {0}, kt1 = {0}, ut1 = {0}, dummy;
            int jc0 = -1, jc1 = -1, jsib0 = 0, jsib1 = 0;
            if (prof3) {
                jc0 = WJ_CPU();
                if (jc0 >= 0) { jsib0 = g_wj_cpu_jobs[(jc0 ^ 1) & 63] > 0; InterlockedIncrement(&g_wj_cpu_jobs[jc0 & 63]); }
                c_ib = g_spu_cnt_ib; c_lk = g_spu_cnt_lk; c_dma = g_spu_cnt_dma; c_dc = g_spu_cnt_dc; c_lj = g_spu_cnt_lj;
                GetThreadTimes(GetCurrentThread(), &dummy, &dummy, &kt0, &ut0);
                QueryThreadCycleTime(GetCurrentThread(), &cyc0);
                QueryPerformanceCounter(&js0); hkst0 = g_ps3_hk_step;
                if (wj_ws()) wj_ws_body(list_ea, next, 0, js0.QuadPart, 0);
            }
            WJ_PROF(w, spu_ls_read32(w->ctx, WJ_MODULE_LSA));
            wj_ov_begin(w, list_ea, next);
            wj_bc_start(w, list_ea, next);
            run_job(w, spu_num, spurs_ea, list_ea);
            wj_ov_end(w);
            WJ_PROF(w, 0);
            if (prof3) {
                QueryPerformanceCounter(&js1);
                if (wj_ws()) wj_ws_body(list_ea, next, spu_ls_read32(w->ctx, WJ_MODULE_LSA), 0, js1.QuadPart);
                QueryThreadCycleTime(GetCurrentThread(), &cyc1);
                GetThreadTimes(GetCurrentThread(), &dummy, &dummy, &kt1, &ut1);
                if (jc0 >= 0) {
                    InterlockedDecrement(&g_wj_cpu_jobs[jc0 & 63]);
                    jc1 = WJ_CPU();
                    jsib1 = jc1 >= 0 && g_wj_cpu_jobs[(jc1 ^ 1) & 63] > 0;
                }
            }
            if (prof3) {   /* per-module job time: staging + run */
                static uint32_t s_sig3[16]; static volatile LONG64 s_t3[16], s_n3[16], s_max3[16]; static long long s_last3;
                static LONG64 s_stage3;
                const uint32_t sig = spu_ls_read32(w->ctx, WJ_MODULE_LSA);
                int m = 15;
                for (int i = 0; i < 15; i++) {
                    if (s_sig3[i] == sig) { m = i; break; }
                    if (!s_sig3[i]) { s_sig3[i] = sig; m = i; break; }
                }
                static volatile LONG64 s_ib3[16], s_lk3[16], s_dma3[16], s_dc3[16], s_lj3[16];
                _InterlockedExchangeAdd64(&s_lj3[m], (LONG64)(g_spu_cnt_lj - c_lj));
                _InterlockedExchangeAdd64(&s_ib3[m], (LONG64)(g_spu_cnt_ib - c_ib));
                _InterlockedExchangeAdd64(&s_lk3[m], (LONG64)(g_spu_cnt_lk - c_lk));
                _InterlockedExchangeAdd64(&s_dma3[m], (LONG64)(g_spu_cnt_dma - c_dma));
                _InterlockedExchangeAdd64(&s_dc3[m], (LONG64)(g_spu_cnt_dc - c_dc));
                static volatile LONG64 s_cyc3[16], s_kt3[16], s_ut3[16];
                _InterlockedExchangeAdd64(&s_cyc3[m], (LONG64)(cyc1 - cyc0));
                {   ULARGE_INTEGER a, b;
                    a.LowPart = kt0.dwLowDateTime; a.HighPart = kt0.dwHighDateTime; b.LowPart = kt1.dwLowDateTime; b.HighPart = kt1.dwHighDateTime;
                    _InterlockedExchangeAdd64(&s_kt3[m], (LONG64)(b.QuadPart - a.QuadPart));
                    a.LowPart = ut0.dwLowDateTime; a.HighPart = ut0.dwHighDateTime; b.LowPart = ut1.dwLowDateTime; b.HighPart = ut1.dwHighDateTime;
                    _InterlockedExchangeAdd64(&s_ut3[m], (LONG64)(b.QuadPart - a.QuadPart)); }
                const LONG64 dt = js1.QuadPart - js0.QuadPart;
                _InterlockedExchangeAdd64(&s_t3[m], dt); _InterlockedIncrement64(&s_n3[m]);
                if (dt > s_max3[m]) s_max3[m] = dt;
                /* how long the jobs of a module are, not only their mean: main's list wait ends with the LAST
                 * running job, so one long job a frame holds it open (12-10: anim mean 4.2 ms, max 12-17 ms).
                 * The first long jobs of each 5 s are shown with their parameters (which batch they are). */
                static volatile LONG64 s_h3[16][7]; static volatile LONG s_long3;
                {   const double jms = (double)dt * 1000.0 / (double)f.QuadPart;
                    const int hb = jms < 0.5 ? 0 : jms < 1 ? 1 : jms < 2 ? 2 : jms < 4 ? 3 : jms < 8 ? 4 : jms < 16 ? 5 : 6;
                    _InterlockedIncrement64(&s_h3[m][hb]);
                    if (hb >= 4 && sig != 0x4242AE02u && _InterlockedIncrement(&s_long3) <= 10)
                        fprintf(stderr, "[wwsjob] long job: %s %.1f ms, %lld dma, parameters %08X %08X %08X %08X\n", wwsjob_module_label(sig), jms,
                                (long long)(g_spu_cnt_dma - c_dma), (unsigned)be32(desc_ea + w->params_off), (unsigned)be32(desc_ea + w->params_off + 4),
                                (unsigned)be32(desc_ea + w->params_off + 8), (unsigned)be32(desc_ea + w->params_off + 12));
                }
                /* [jobcpu]: the animation jobs of 2 ms or more, by the sibling's state and by CPU */
                static volatile LONG64 s_jcn[3], s_jct[3], s_jcpn[16], s_jcpt[16], s_jmoved;
                if (sig == 0x42D88E02u && dt * 1000 >= 2 * f.QuadPart) {
                    const LONG ix = InterlockedIncrement(&g_wj_long_ix) & 15;
                    g_wj_long[ix].end = 0;
                    g_wj_long[ix].claim = t_stage0; g_wj_long[ix].start = js0.QuadPart;
                    g_wj_long[ix].end = js1.QuadPart;
                }
                if (sig == 0x42D88E02u && jc0 >= 0 && dt * 1000 >= 2 * f.QuadPart) {
                    const int k = jsib0 + jsib1;
                    _InterlockedIncrement64(&s_jcn[k]); _InterlockedExchangeAdd64(&s_jct[k], dt);
                    _InterlockedIncrement64(&s_jcpn[jc0 & 15]); _InterlockedExchangeAdd64(&s_jcpt[jc0 & 15], dt);
                    if (jc1 != jc0) _InterlockedIncrement64(&s_jmoved);
                }
                wj_smt_note(sig, jc0, jsib0, jsib1, dt);
                wj_step_note(sig, hkst0, dt, js1.QuadPart, f.QuadPart);
                _InterlockedExchangeAdd64(&s_stage3, js0.QuadPart - t_stage0);
                if (!s_last3) s_last3 = js1.QuadPart;
                static volatile LONG s_ep3;
                const LONG ep_was = s_ep3, ep_now = g_wj_epoch;
                const int ab = wj_helpers() && s_h_ab;
                if (ab ? ep_was != ep_now && _InterlockedCompareExchange(&s_ep3, ep_now, ep_was) == ep_was
                       : js1.QuadPart - s_last3 > 5 * f.QuadPart) {
                    const double us = 1e6 / (double)f.QuadPart;
                    if (ab) fprintf(stderr, "[helpers] job table of the turn that ended (helpers %s), %.2f s:\n",
                                    s_h_turn_on ? "off" : "on", (double)(js1.QuadPart - s_last3) / (double)f.QuadPart);
                    s_last3 = js1.QuadPart;
                    static const char* const smt_name[2] = { "anim", "army2" };
                    for (int k = 0; k < 2; k++) {
                        LONG64 n3[3], t3[3];
                        for (int i = 0; i < 3; i++) { n3[i] = _InterlockedExchange64(&s_smt_n[k][i], 0); t3[i] = _InterlockedExchange64(&s_smt_t[k][i], 0); }
                        if (n3[0] + n3[1] + n3[2])
                            fprintf(stderr, "[smt] %s jobs by a job on the SMT sibling: at neither end %lld (mean %.1f us), at one end %lld (%.1f), at both %lld (%.1f)\n",
                                    smt_name[k], (long long)n3[0], n3[0] ? t3[0] * us / n3[0] : 0.0, (long long)n3[1], n3[1] ? t3[1] * us / n3[1] : 0.0,
                                    (long long)n3[2], n3[2] ? t3[2] * us / n3[2] : 0.0);
                    }
                    fprintf(stderr, "[wwsjob] per 5 s: staging %.1f ms total; by module (jobs, mean us, max us, ms total):\n", s_stage3 * us / 1000);
                    s_stage3 = 0; s_long3 = 0;
                    for (int i = 0; i < 16 && s_sig3[i]; i++) {
                        if (s_n3[i]) fprintf(stderr, "[wwsjob]   %-10s %08X %6lld %8.1f %8.1f %8.1f | per job: %lld indirect, %lld lookups, %lld drains, %lld dma, %.2f longjmp, %.0f kcycles, kernel %.0f ms user %.0f ms\n",
                                             wwsjob_module_label(s_sig3[i]), s_sig3[i], s_n3[i], s_t3[i] * us / s_n3[i], s_max3[i] * us, s_t3[i] * us / 1000,
                                             s_ib3[i] / s_n3[i], s_lk3[i] / s_n3[i], s_dc3[i] / s_n3[i], s_dma3[i] / s_n3[i], (double)s_lj3[i] / s_n3[i], (double)s_cyc3[i] / s_n3[i] / 1000.0, s_kt3[i] / 10000.0, s_ut3[i] / 10000.0);
                        if (s_n3[i]) fprintf(stderr, "[wwsjob]     jobs by length, ms <0.5 <1 <2 <4 <8 <16 16+: %lld %lld %lld %lld %lld %lld %lld\n",
                                             s_h3[i][0], s_h3[i][1], s_h3[i][2], s_h3[i][3], s_h3[i][4], s_h3[i][5], s_h3[i][6]);
                        for (int hb = 0; hb < 7; hb++) s_h3[i][hb] = 0;
                        s_t3[i] = s_n3[i] = s_max3[i] = 0;
                        s_ib3[i] = s_lk3[i] = s_dma3[i] = s_dc3[i] = s_lj3[i] = s_cyc3[i] = s_kt3[i] = s_ut3[i] = 0;
                    }
                    if (s_jcn[0] + s_jcn[1] + s_jcn[2]) {
                        char line[512]; int ln = 0;
                        ln += snprintf(line + ln, sizeof line - (size_t)ln, "[jobcpu] anim jobs of 2 ms or more, by a job running on the SMT sibling: at neither end %lld (mean %.2f ms), at one end %lld (%.2f), at both %lld (%.2f); moved CPU %lld; by start CPU:",
                                       s_jcn[0], s_jcn[0] ? s_jct[0] * us / 1000 / s_jcn[0] : 0.0, s_jcn[1], s_jcn[1] ? s_jct[1] * us / 1000 / s_jcn[1] : 0.0,
                                       s_jcn[2], s_jcn[2] ? s_jct[2] * us / 1000 / s_jcn[2] : 0.0, s_jmoved);
                        for (int c = 0; c < 16 && ln < (int)sizeof line - 40; c++)
                            if (s_jcpn[c]) ln += snprintf(line + ln, sizeof line - (size_t)ln, " c%d %lld %.2f", c, s_jcpn[c], s_jcpt[c] * us / 1000 / s_jcpn[c]);
                        fprintf(stderr, "%s\n", line);
                        for (int k = 0; k < 3; k++) s_jcn[k] = s_jct[k] = 0;
                        for (int c = 0; c < 16; c++) s_jcpn[c] = s_jcpt[c] = 0;
                        s_jmoved = 0;
                    }
                }
            }
            if (wj_verbose() == 1) {   /* per-second job mix: descriptor size x module */
                static volatile long s_mix[16][8];
                static uint32_t s_sig[16];
                static long long s_last;
                const uint32_t sig = spu_ls_read32(w->ctx, WJ_MODULE_LSA);
                int m = 15;
                for (int i = 0; i < 15; i++) {
                    if (s_sig[i] == sig) { m = i; break; }
                    if (!s_sig[i]) { s_sig[i] = sig; m = i; break; }
                }
                _InterlockedIncrement(&s_mix[m][(desc_bytes >> 4) & 7]);
                LARGE_INTEGER nw; QueryPerformanceCounter(&nw);
                if (!s_last) s_last = nw.QuadPart;
                if (nw.QuadPart - s_last > 5 * f.QuadPart) {
                    s_last = nw.QuadPart;
                    fprintf(stderr, "[wwsjob] jobs per 5 s by module (desc bytes/16 & 7):\n");
                    for (int i = 0; i < 16 && s_sig[i]; i++) {
                        fprintf(stderr, "[wwsjob]   %-10s %08X:", wwsjob_module_label(s_sig[i]), s_sig[i]);
                        for (int k = 0; k < 8; k++) if (s_mix[i][k]) fprintf(stderr, " %X0=%ld", k, s_mix[i][k]);
                        fprintf(stderr, "\n");
                        for (int k = 0; k < 8; k++) s_mix[i][k] = 0;
                    }
                }
            }
        }
        __atomic_thread_fence(__ATOMIC_SEQ_CST);
        wj_bc_set(list_ea, next, 2);
        for (uint32_t i = 0; i < w->n_notify; i++) dec_be16(w->notify_ea[i]);
        put_be16(lane, 0xFFFF);
        wwsjob_native_kick();                /* barrier / counter waiters */
        ran++;
        spins = 0;
        QueryPerformanceCounter(&t0);
    }
    return ran;
}

/* wwsjob_native_help: a thread that is WAITING for jobs of a list runs one of them itself.
 *
 * Why (PS5 log 157, Dawn Siege): the PPU main thread spends ~17 ms of a 43 ms frame in its
 * two job waits, most of it with all five workers busy and jobs still unclaimed, on a core
 * of its own. More workers do not help (the title has 6.5 cores, all used: flight 130); the
 * waiting thread is the one runner that costs no core.
 *
 * It claims the next job exactly as a worker does (lane word first, then the claim index),
 * on the list's sixth lane word, which the game's five workers never use and both PPU waits
 * read. It takes a job only when
 *   - the next command is a job (type 1); barriers and counter waits are the workers',
 *   - its index is below `limit`: a job the caller is waiting for anyway (func_00CAE0E8's
 *     target; 0xFFFF for the drain wait), so the caller never starts work it could have
 *     returned without,
 *   - the list is one the workers serve, and no helper is in a job already (one lane word).
 * The job is the game's lifted code on a private context, as on a worker. The caller's
 * MXCSR is put back afterwards (jobs need flush-to-zero / denormals-are-zero, PPU code must
 * not see them). Returns 1 if a job was run. Opt-in by its callers (port: HS_MAIN_JOBS).
 *
 * WWSJOB_HELP_BATCH=1 (opt-in; PS5 log 211, level 5-1): a fifth of the jobs the helper takes are
 * cloth ("flags") jobs, and it ran each alone through the job's own solver (6.1% of the main
 * thread's samples in lifted 0x4138) while a worker holds four of them and solves them side by
 * side (wj_batch_run, port hs_flags_x4.c). With the switch on, a job of the batch module that the
 * helper has claimed goes through the same wj_batch_run a worker uses: its own four job contexts
 * and coroutines for the helping thread (thread-local, made on first use), the helper's lane word
 * (the list's sixth), and further cloth jobs taken only while their index is below the caller's
 * `limit`, so the helper still never starts a job its caller is not waiting for. Same job code,
 * same inputs, same batch function and self-tests as on a worker; only which thread runs it.
 * WWSJOB_HELP_BATCH_AB=<secs>: on and off in turns ("[help-batch] on|off"; off = the helper as
 * before). "[help-batch] 10 s: ..." counts what went through it. */
static volatile LONG s_help_busy;
static volatile LONG64 s_help_jobs, s_help_lost;
#if WJ_CO
static int s_hb_mode = -1;                        /* 0 off, 1 on, 2 on/off turns */
static long long s_hb_ab_ticks;                   /* a turn's length in counter ticks */
static int wj_help_batch_on(long long now)
{
    if (__builtin_expect(s_hb_mode < 0, 0)) {
        const char* e = getenv("WWSJOB_HELP_BATCH_AB");
        const int ab = e ? atoi(e) : 0;
        e = getenv("WWSJOB_HELP_BATCH");
        const int on = e && *e == '1';
        if (ab > 0) { LARGE_INTEGER f; QueryPerformanceFrequency(&f); s_hb_ab_ticks = (long long)ab * f.QuadPart; }
        if (on || ab > 0)
            fprintf(stderr, "[help-batch] a waiting thread that helps with jobs runs cloth jobs four at a time, as a worker does: %s\n",
                    ab > 0 ? "on and off in turns" : "ON");
        s_hb_mode = ab > 0 ? 2 : on ? 1 : 0;
    }
    if (s_hb_mode != 2) return s_hb_mode;
    static volatile LONG s_state = -1;
    const LONG off = (LONG)((now / s_hb_ab_ticks) & 1);          /* turn 0 on, turn 1 off */
    if (_InterlockedExchange(&s_state, off) != off) fprintf(stderr, "[help-batch] %s\n", off ? "off" : "on");
    return !off;
}
#endif
/* per helper thread, for the 2 s line */
typedef struct { volatile LONG64 jobs, ticks, lost, wakes, over, mod_n[16], mod_t[16]; } WjHelpStat;
static WjHelpStat s_hs[WJ_HELP_MAX];
static uint32_t s_hs_sig[16];
static volatile LONG64 s_h_fp_checked, s_h_fp_bad;
static void wj_help_fp_check(int slot, const char* when)
{
    /* the sticky exception flags (the low six bits) are results, not control */
    const unsigned now = WJ_GETCSR() & ~0x3Fu, want = g_wj_help_csr & ~0x3Fu;
    _InterlockedIncrement64(&s_h_fp_checked);
    if (now == want) return;
    if (_InterlockedIncrement64(&s_h_fp_bad) <= 8)
        fprintf(stderr, "[helpers] FP CONTROL MISMATCH #%lld: helper %d %s a job: %04X, a worker has %04X\n", (long long)s_h_fp_bad, slot, when, now, want);
}
/* Claim and run the list's next job as member `slot` of the helping group.
 * 1 = ran one, 0 = none to claim now, -1 = none below `limit` is left.
 * A helper thread passes the wait it read (`want`) and the claim is good only for that wait: it must still
 * be published after the header was read. From then on it cannot end before job `next` is claimed, and a
 * claim by anyone else makes the compare-and-swap below fail. */
static int wj_help(uint32_t list_ea, uint32_t limit, int slot_no, LONG64 want)
{
    if (!vm_base || !list_ea || g_wj_help_image < 0) return 0;
    if (g_wj_hdr[0] != list_ea + 0x10 && g_wj_hdr[1] != list_ea + 0x10) return 0;
    __atomic_thread_fence(__ATOMIC_SEQ_CST);
    const uint32_t hdr_be = *(volatile uint32_t*)(vm_base + list_ea + 0x10);
    const uint32_t hdr = bswap32(hdr_be);
    const uint32_t pushed = hdr >> 16, next = hdr & 0xFFFF;
    const int later = slot_no && ((uint32_t)want & WJ_LATER);
    const int upto = later && ((uint32_t)want & WJ_EARLY) && WJ_LIMIT(want);      /* a standing permission with an end (WWSJOB_HELPERS_EARLY_ANIM) */
    if (next >= limit && (!later || upto)) return -1;
    const uint32_t slot = list_ea + 0x20 + 8 * next;
    const uint64_t sv = slot_word(slot);
    if (slot_type(sv) != 1) return 0;
    if (wj_bp_any() && wj_bp_blocked(list_ea, next) && !wj_bp_free(be32(slot + 4), be16(slot))) return 0;   /* it would have to wait: a worker's */
    __atomic_thread_fence(__ATOMIC_SEQ_CST);
    if (slot_no && __atomic_load_n(&s_h_want, __ATOMIC_SEQ_CST) != want) return -1;
    if (later && ((uint32_t)want & WJ_EARLY) && !upto) limit = 0xFFFFFFFFu;       /* a batch goes on as a worker's does */
    if (!slot_no && _InterlockedCompareExchange(&s_help_busy, 1, 0) != 0) return 0;
    WjWorker* w = worker(g_wj_help_image);
    if (!w) { if (!slot_no) s_help_busy = 0; return 0; }
    const uint32_t lane = list_ea + 0x14 + 2 * 5;
    if (later) {
        if (!wj_help_claim_later(list_ea, slot_no, hdr_be, bswap32((pushed << 16) | (next + 1)), next, want)) { _InterlockedIncrement64(&s_hs[slot_no].lost); return 0; }
        _InterlockedIncrement64(&s_hl_claims);
        if (((uint32_t)want & WJ_EARLY) && !upto) _InterlockedIncrement64(&s_he_claims);
        if (next >= limit) { _InterlockedIncrement64(&s_hl_over); _InterlockedIncrement64(&s_hs[slot_no].over); }
        if (s_h_check && be16(slot + 2) != 1) wj_later_bad(&s_hl_type, "claimed a command that is not a job", slot_no, next, list_ea);
    } else
        wj_help_lane(list_ea, slot_no, next);    /* lane first: a waiter never sees the job done early */
    __atomic_thread_fence(__ATOMIC_SEQ_CST);
    if (!later && !cas_next_slot(list_ea, hdr_be, bswap32((pushed << 16) | (next + 1)), next, sv, 0)) {
        wj_help_lane(list_ea, slot_no, ~0u);
        if (slot_no) { _InterlockedIncrement64(&s_hs[slot_no].lost); return 0; }
        _InterlockedIncrement64(&s_help_lost);
        s_help_busy = 0;
        return 0;
    }
    wj_bc_set(list_ea, next, 1);
    wj_rg(list_ea, next, slot_no ? 2 : 1);
    if (slot_no == 1 || slot_no == 2) WJ_IN_BEGIN(5 + slot_no);
    if (s_h_check) {
        s_h_claimed[slot_no] = 1;
        if (slot_no) {
            const LONG64 now = __atomic_load_n(&s_h_want, __ATOMIC_SEQ_CST);
            _InterlockedIncrement64(&s_hp_claims);
            if (!later && ((uint32_t)((uint64_t)now >> 32) != list_ea || next >= WJ_LIMIT(now))) {
                if (_InterlockedIncrement64(&s_hp_unasked) <= 8)
                    fprintf(stderr, "[helpers] PROTOCOL MISMATCH #: helper %d claimed job %u of list 0x%08X for a wait below %u, published now: list 0x%08X below %u\n",
                            slot_no, next, list_ea, limit, (uint32_t)((uint64_t)now >> 32), WJ_LIMIT(now));
            }
        }
    }
    const int prof3 = wj_verbose() >= 3;
    const int jc0 = prof3 ? WJ_CPU() : -1;
    const int jsib0 = jc0 >= 0 && g_wj_cpu_jobs[(jc0 ^ 1) & 63] > 0;
    if (jc0 >= 0) InterlockedIncrement(&g_wj_cpu_jobs[jc0 & 63]);
    s_h_run[slot_no] = 1;
    LARGE_INTEGER q0, q1, f;
    QueryPerformanceCounter(&q0);
    const unsigned csr = WJ_GETCSR();
    WJ_SETCSR(g_wj_help_csr);
    if (s_h_check) wj_help_fp_check(slot_no, "before");
    const uint32_t desc_ea = be32(slot + 4), desc_bytes = be16(slot);
    uint32_t run_seen = 0;
    int batched = 0;                             /* jobs run through wj_batch_run (WWSJOB_HELP_BATCH) */
    t_stage0 = q0.QuadPart;
#if WJ_CO
    if (wj_help_batch_on(q0.QuadPart) && g_wj_batch_fn && g_wj_batch_ea
        && wj_desc_module_ea(desc_ea, desc_bytes) == g_wj_batch_ea && wj_co_thread_init())
    {
        WJ_PROF(w, g_wj_batch_sig);
        batched = wj_batch_run(list_ea, lane, 5, g_wj_help_spurs, g_wj_help_image, next, desc_ea, desc_bytes, limit, slot_no + 1);
    }
#endif
    if (batched) {
        /* each job's notify counters were decremented as it ended (wj_batch_job_done) */
        WJ_SETCSR(csr);
    } else {
        if (wj_ws()) wj_ws_claim(list_ea, next, 5 + slot_no, 0, q0.QuadPart);
        WJ_PROF(w, 1);
        if (stage(w, desc_ea, desc_bytes, &run_seen)) {
            if (wj_ws()) wj_ws_body(list_ea, next, 0, wj_ws_now(), 0);
            wj_splitchk(w, desc_ea, desc_bytes, 5, g_wj_help_spurs, list_ea);   /* WWSJOB_SPLITCHK (test tool) */
            WJ_PROF(w, spu_ls_read32(w->ctx, WJ_MODULE_LSA));
            wj_ov_begin(w, list_ea, next);
            wj_bc_start(w, list_ea, next);
            run_job(w, 5, g_wj_help_spurs, list_ea);
            wj_ov_end(w);
        }
        if (wj_ws()) wj_ws_body(list_ea, next, spu_ls_read32(w->ctx, WJ_MODULE_LSA), 0, wj_ws_now());
        if (s_h_check) wj_help_fp_check(slot_no, "after");
        WJ_SETCSR(csr);
        __atomic_thread_fence(__ATOMIC_SEQ_CST);
        wj_bc_set(list_ea, next, 2);
        for (uint32_t i = 0; i < w->n_notify; i++) dec_be16(w->notify_ea[i]);
    }
    WJ_PROF(w, 0);
    s_h_run[slot_no] = 0;
    if (jc0 >= 0) InterlockedDecrement(&g_wj_cpu_jobs[jc0 & 63]);
    if (later && s_h_check && !batched) {        /* the whole run: still covered by the lane word, still the same list */
        spu_lockline_lock();
        const uint32_t lw = be16(lane), nx = be16(list_ea + 0x12), ty = be16(slot + 2), de = be32(slot + 4);
        spu_lockline_unlock();
        if (lw > next) wj_later_bad(&s_hl_lane, "the lane word did not cover it to its end", slot_no, next, list_ea);
        if (ty != 1 || de != desc_ea) wj_later_bad(&s_hl_slot, "its slot changed while it ran", slot_no, next, list_ea);
        if (nx <= next) wj_later_bad(&s_hl_reset, "the list was reset while it ran", slot_no, next, list_ea);
    }
    if (slot_no == 1 || slot_no == 2) WJ_IN_END(5 + slot_no);
    s_h_claimed[slot_no] = 0;                    /* all its work is done and counted; the lane word says so next */
    wj_help_lane(list_ea, slot_no, ~0u);
    wwsjob_native_kick();                        /* barrier / counter waiters */
    QueryPerformanceCounter(&q1);
    QueryPerformanceFrequency(&f);
    if (jc0 >= 0 && !batched) {
        const int jc1 = WJ_CPU();
        wj_smt_note(spu_ls_read32(w->ctx, WJ_MODULE_LSA), jc0, jsib0, jc1 >= 0 && g_wj_cpu_jobs[(jc1 ^ 1) & 63] > 0, q1.QuadPart - q0.QuadPart);
    }
    if (slot_no) {                               /* a helper thread: its own figures, printed every 2 s */
        const uint32_t sig = batched ? g_wj_batch_sig : spu_ls_read32(w->ctx, WJ_MODULE_LSA);
        int m = 15;
        for (int i = 0; i < 15; i++) {
            uint32_t cur = __atomic_load_n(&s_hs_sig[i], __ATOMIC_ACQUIRE);
            if (!cur) { uint32_t z = 0; cur = __atomic_compare_exchange_n(&s_hs_sig[i], &z, sig, 0, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE) ? sig : z; }
            if (cur == sig) { m = i; break; }
        }
        const LONG64 k = batched ? batched : 1, dt = q1.QuadPart - q0.QuadPart;
        _InterlockedExchangeAdd64(&s_hs[slot_no].jobs, k); _InterlockedExchangeAdd64(&s_hs[slot_no].ticks, dt);
        _InterlockedExchangeAdd64(&s_hs[slot_no].mod_n[m], k); _InterlockedExchangeAdd64(&s_hs[slot_no].mod_t[m], dt);
        return 1;
    }
    _InterlockedExchangeAdd64(&s_help_ticks, q1.QuadPart - q0.QuadPart);
    const LONG64 n = _InterlockedExchangeAdd64(&s_help_jobs, batched ? batched : 1) + (batched ? batched : 1);
    const LONG64 n_was = n - (batched ? batched : 1);
    /* which modules it ran (only one helper is in here at a time: s_help_busy) */
    static uint32_t s_sig[16]; static long long s_cnt[16];
    {   const uint32_t sig = batched ? g_wj_batch_sig : spu_ls_read32(w->ctx, WJ_MODULE_LSA);
        int m = 15;
        for (int i = 0; i < 15; i++) {
            if (s_sig[i] == sig) { m = i; break; }
            if (!s_sig[i]) { s_sig[i] = sig; m = i; break; }
        }
        s_cnt[m] += batched ? batched : 1; }
#if WJ_CO
    if (batched) {                               /* [help-batch] every 10 s (one helper at a time) */
        static long long s_hb_batches, s_hb_jobs, s_hb_ticks, s_hb_last, s_hb_tot_batches, s_hb_tot_jobs;
        s_hb_batches++; s_hb_jobs += batched; s_hb_ticks += q1.QuadPart - q0.QuadPart;
        if (!s_hb_last) s_hb_last = q1.QuadPart;
        if (q1.QuadPart - s_hb_last >= 10 * f.QuadPart) {
            s_hb_last = q1.QuadPart;
            s_hb_tot_batches += s_hb_batches; s_hb_tot_jobs += s_hb_jobs;
            fprintf(stderr, "[help-batch] 10 s: %lld batches, %lld flag jobs in them, mean %.1f us a job (since the start %lld batches, %lld jobs; "
                            "solver calls on 1/2/3/4 flags: %lld %lld %lld %lld)\n",
                    s_hb_batches, s_hb_jobs, s_hb_jobs ? (double)s_hb_ticks * 1e6 / (double)f.QuadPart / (double)s_hb_jobs : 0.0,
                    s_hb_tot_batches, s_hb_tot_jobs,
                    (long long)s_hb_size[1], (long long)s_hb_size[2], (long long)s_hb_size[3], (long long)s_hb_size[4]);
            s_hb_batches = s_hb_jobs = s_hb_ticks = 0;
        }
    }
#endif
    /* as before for one job at a time: the 1st, every power of two, every 4096th */
    if (n_was == 0 || (n ^ n_was) > n_was || (n >> 12) != (n_was >> 12)) {
        char mix[400]; int o = 0; mix[0] = 0;
        for (int i = 0; i < 16 && s_sig[i] && o < 360; i++) o += snprintf(mix + o, sizeof mix - o, " %s %lld", wwsjob_module_label(s_sig[i]), s_cnt[i]);
        fprintf(stderr, "[wwsjob] helper: %lld jobs run by a waiting thread (mean %.0f us), %lld claims lost to a worker; by module:%s\n",
                (long long)n, (double)s_help_ticks * 1e6 / (double)f.QuadPart / (double)n, (long long)s_help_lost, mix);
    }
    s_help_busy = 0;
    return 1;
}
int wwsjob_native_help(uint32_t list_ea, uint32_t limit) { return wj_help(list_ea, limit, 0, 0) == 1; }

static volatile LONG s_h_seq, s_h_asleep;         /* a wait was published; helpers sleeping on it */
static void wj_help_protocol_print(void);
static void wj_help_report(long long now, long long freq)
{
    static long long s_last; static LONG s_ep; static LONG s_on_was = 1, s_hl_was = 1;
    if (!s_last) { s_last = now; s_ep = g_wj_epoch; return; }
    const LONG ep = g_wj_epoch;
    if (ep == s_ep && now - s_last < 2 * freq) return;
    const double sec = (double)(now - s_last) / (double)freq;
    char line[1400]; int o = snprintf(line, sizeof line, "[helpers] %.2f s (%s%s):", sec, s_on_was ? "on" : "off", s_hl_n > 0 ? (s_hl_was ? ", later on" : ", later off") : "");
    for (int h = 1; h <= s_h_n && o < 1200; h++) {
        const LONG64 j = _InterlockedExchange64(&s_hs[h].jobs, 0), t = _InterlockedExchange64(&s_hs[h].ticks, 0);
        o += snprintf(line + o, sizeof line - o, " | helper %d: %lld jobs, %.1f ms, claims lost %lld, wake-ups %lld;", h, (long long)j, (double)t * 1e3 / (double)freq,
                      (long long)_InterlockedExchange64(&s_hs[h].lost, 0), (long long)_InterlockedExchange64(&s_hs[h].wakes, 0));
        if (s_hl_n > 0) o += snprintf(line + o, sizeof line - o, " behind the target %lld;", (long long)_InterlockedExchange64(&s_hs[h].over, 0));
        for (int i = 0; i < 16; i++) {
            const LONG64 n = _InterlockedExchange64(&s_hs[h].mod_n[i], 0), mt = _InterlockedExchange64(&s_hs[h].mod_t[i], 0);
            if (n && o < 1300) o += snprintf(line + o, sizeof line - o, " %s %lld (%.1f ms)", wwsjob_module_label(s_hs_sig[i]), (long long)n, (double)mt * 1e3 / (double)freq);
        }
    }
    fprintf(stderr, "%s\n", line);
    if (s_h_check) {
        wj_help_protocol_print();
        static int n; if (n++ % 15 == 0)
            fprintf(stderr, "[helpers] floating-point control compared %lld times, MISMATCHES %lld\n", (long long)s_h_fp_checked, (long long)s_h_fp_bad);
    }
    s_last = now; s_ep = ep; s_on_was = s_h_turn_on; s_hl_was = s_hl_on;
}
static DWORD WINAPI wj_helper_thread(LPVOID p)
{
    const int me = (int)(intptr_t)p;
    ps3_thread_name("wws helper");
#ifdef _WIN32
    { ULONG g = 256 * 1024; SetThreadStackGuarantee(&g); }
    { const char* e = getenv("WWSJOB_HELPERS_CPUS"); const unsigned long long m = e ? strtoull(e, NULL, 0) : 0; if (m) SetThreadAffinityMask(GetCurrentThread(), (DWORD_PTR)m); }
#endif
    WJ_SETCSR(g_wj_help_csr & ~0x3Fu);           /* the workers' floating-point state for this thread's whole life */
    LARGE_INTEGER f, t; QueryPerformanceFrequency(&f);
    const char* e = getenv("WWSJOB_HELPERS_SPIN_US");
    const long long spin = (long long)(e ? atoi(e) : 50) * f.QuadPart / 1000000;
    long long idle0 = 0;                         /* when this helper last had something to do */
    LONG64 ws_pub = 0; int ws_got = 1;           /* WWSJOB_WAITSPLIT: the published wait it looked at last, and whether it got a job in it */
    for (;;) {
        /* WWSJOB_TASK_FIRST_HELPERS: only while there is a wait it could take a job for; it holds none here, and the wait is read afterwards */
        if (__atomic_load_n(&s_tf_on, __ATOMIC_ACQUIRE) > 0 && s_tf_helpers && me <= 2 && g_spu_task_waiting > 0 && __atomic_load_n(&s_h_want, __ATOMIC_RELAXED)) wj_tf_pause(5u + (unsigned)me);
        /* read in this order: a wait published after `seq` was read changes it, so the sleep below returns */
        const LONG seq = __atomic_load_n(&s_h_seq, __ATOMIC_SEQ_CST);
        const LONG gen = __atomic_load_n(&g_wj_gen, __ATOMIC_SEQ_CST);
        const LONG64 want = __atomic_load_n(&s_h_want, __ATOMIC_SEQ_CST);
        if (want && wj_ws() && s_ws_pub != ws_pub) {     /* its first look at this wait */
            if (!ws_got) _InterlockedIncrement64(&s_ws_h[me].nojob);
            const LONG64 pt = s_ws_pub_t; ws_pub = s_ws_pub; ws_got = 0;
            const LONG64 lat = wj_ws_now() - pt;
            _InterlockedIncrement64(&s_ws_h[me].seen);
            if (lat > 0) { _InterlockedExchangeAdd64(&s_ws_h[me].lat, lat); if (lat > s_ws_h[me].worst) s_ws_h[me].worst = lat; }
            if (be16((uint32_t)((uint64_t)want >> 32) + 0x12) >= WJ_LIMIT(want)) _InterlockedIncrement64(&s_ws_h[me].none0);
        }
        const int r = want ? wj_help((uint32_t)((uint64_t)want >> 32), WJ_LIMIT(want), me, want) : -1;
        if (r == 1) { ws_got = 1; idle0 = 0; if (me == 1) { QueryPerformanceCounter(&t); wj_help_report(t.QuadPart, f.QuadPart); wj_tf_report(t.QuadPart); } continue; }
        QueryPerformanceCounter(&t);
        if (me == 1) { wj_help_report(t.QuadPart, f.QuadPart); wj_tf_report(t.QuadPart); }
        if (!idle0) idle0 = t.QuadPart;
        if (t.QuadPart - idle0 < spin) {         /* look again soon: about 1 us, less when a wait is published */
            for (int k = 0; k < 32 && __atomic_load_n(&s_h_seq, __ATOMIC_RELAXED) == seq; k++) YieldProcessor();
            if (r < 0 && s_h_seq != seq) idle0 = 0;
            continue;
        }
        if (r < 0 || ((uint32_t)want & WJ_EARLY)) { /* (a standing permission with no job at the head: until the next one, not a wake-up call at every push) */
                                                 /* no wait, or nothing left that it is for: until the next one */
            InterlockedIncrement(&s_h_asleep);
            LONG cur = seq;
            WaitOnAddress((volatile VOID*)&s_h_seq, &cur, sizeof cur, 1000);
            InterlockedDecrement(&s_h_asleep);
            if (s_h_seq != seq) { idle0 = 0; _InterlockedIncrement64(&s_hs[me].wakes); }
        } else {                                 /* a wait is on, its next command is not a job yet: until a job ends or is published */
            InterlockedIncrement(&g_wj_sleepers);
            LONG cur = gen;
            WaitOnAddress((volatile VOID*)&g_wj_gen, &cur, sizeof cur, 1);
            InterlockedDecrement(&g_wj_sleepers);
        }
    }
    return 0;
}
/* WWSJOB_HELPERS_AB: the turn it is now (asked as a wait begins, so a wait belongs to one turn) */
void wwsjob_helpers_turn(void)
{
    if (!wj_helpers()) return;
    wj_later();                                  /* its turn change, too, comes before the wait is timed */
    if (!s_h_ab) return;
    LARGE_INTEGER f, t; QueryPerformanceFrequency(&f); QueryPerformanceCounter(&t);
    const LONG on = !((t.QuadPart / f.QuadPart / s_h_ab) & 1);
    if (_InterlockedExchange(&s_h_turn_on, on) != on) { InterlockedIncrement(&g_wj_epoch); fprintf(stderr, "[helpers] %s\n", on ? "on" : "off"); }
}
/* The caller starts to wait until every job below `limit` of the list is done. 1 = published: it must call
 * wwsjob_helpers_end when its wait is over. No helper runs a job the caller could return without. */
int wwsjob_helpers_begin(uint32_t list_ea, uint32_t limit)
{
    const int n = wj_helpers();
    if (!n || !vm_base || !list_ea || g_wj_help_image < 0) return 0;
    if (g_wj_hdr[0] != list_ea + 0x10 && g_wj_hdr[1] != list_ea + 0x10) return 0;
    wwsjob_helpers_turn();
    if (!s_h_turn_on) return 0;
    if ((limit & WJ_LATER) && !wj_later()) limit &= ~WJ_LATER;       /* (the caller says which waits may allow it) */
    if (!(limit & WJ_LATER) && be16(list_ea + 0x12) >= limit) { if (wj_ws()) _InterlockedIncrement64(&s_ws_none); return 0; }  /* every job it waits for is claimed already */
    static volatile LONG s_started;
    if (!s_started && !_InterlockedExchange(&s_started, 1)) {
        int ok = 0;
        for (int i = 1; i <= n; i++) {
            HANDLE h = CreateThread(NULL, 1u << 20, wj_helper_thread, (LPVOID)(intptr_t)i, 0, NULL);
            if (h) { ok++; CloseHandle(h); }
        }
        fprintf(stderr, "[helpers] %d helper thread(s) started (WWSJOB_HELPERS=%d%s); they run jobs only while a thread waits for them\n",
                ok, n, s_h_ab ? ", in turns" : "");
    }
    LONG64 cur = __atomic_load_n(&s_h_want, __ATOMIC_SEQ_CST);
    if (cur && !((uint32_t)cur & WJ_EARLY)) return 0;                /* another thread's wait */
    if (_InterlockedCompareExchange64(&s_h_want, (LONG64)(((uint64_t)list_ea << 32) | limit), cur) != cur) return 0;
    if (wj_ws()) { s_ws_pub_t = wj_ws_now(); _InterlockedIncrement64(&s_ws_pub); }
    __atomic_add_fetch(&s_h_seq, 1, __ATOMIC_SEQ_CST);
    if (__atomic_load_n(&s_h_asleep, __ATOMIC_SEQ_CST)) WakeByAddressAll((PVOID)&s_h_seq);
    return 1;
}
/* the PPU has just pushed a job helpers may start on (WWSJOB_HELPERS_EARLY, above); called on the pushing thread */
void wwsjob_helpers_early(uint32_t list_ea)
{
    if (!wj_early() || !wj_helpers() || !s_h_turn_on || !vm_base || !list_ea || g_wj_help_image < 0) return;
    if (g_wj_hdr[0] != list_ea + 0x10 && g_wj_hdr[1] != list_ea + 0x10) return;
    const LONG64 mine = (LONG64)(((uint64_t)list_ea << 32) | WJ_LATER | WJ_EARLY);
    const LONG64 cur = __atomic_load_n(&s_h_want, __ATOMIC_SEQ_CST);
    if (cur != mine) {
        if (cur || _InterlockedCompareExchange64(&s_h_want, mine, 0) != 0) return;       /* somebody waits: the helpers have work */
        _InterlockedIncrement64(&s_he_pub);
    } else if (!__atomic_load_n(&s_h_asleep, __ATOMIC_SEQ_CST)) return;   /* standing, and all of them look already */
    __atomic_add_fetch(&s_h_seq, 1, __ATOMIC_SEQ_CST);
    if (__atomic_load_n(&s_h_asleep, __ATOMIC_SEQ_CST)) WakeByAddressAll((PVOID)&s_h_seq);
}
/* main has put off its wait for the soldiers' jobs, which end below `limit` (WWSJOB_HELPERS_EARLY_ANIM). 1 = the permission stands. */
int wwsjob_helpers_early_anim(uint32_t list_ea, uint32_t limit)
{
    if (!wwsjob_helpers_anim_on() || !wj_helpers() || !s_h_turn_on || !vm_base || !list_ea || g_wj_help_image < 0) return 0;
    if (g_wj_hdr[0] != list_ea + 0x10 && g_wj_hdr[1] != list_ea + 0x10) return 0;
    if (!limit || limit > 0xFFFFu || be16(list_ea + 0x12) >= limit) return 0;           /* every one is taken already */
    const LONG64 mine = (LONG64)(((uint64_t)list_ea << 32) | WJ_LATER | WJ_EARLY | limit);
    LONG64 cur = __atomic_load_n(&s_h_want, __ATOMIC_SEQ_CST);
    if (cur && !((uint32_t)cur & WJ_EARLY)) return 0;                /* another thread's wait */
    if (cur != mine && _InterlockedCompareExchange64(&s_h_want, mine, cur) != cur) return 0;
    __atomic_add_fetch(&s_h_seq, 1, __ATOMIC_SEQ_CST);
    if (__atomic_load_n(&s_h_asleep, __ATOMIC_SEQ_CST)) WakeByAddressAll((PVOID)&s_h_seq);
    return 1;
}
int wwsjob_helpers_early_state(void) { return s_he_n > 0 && s_he_on; }      /* for reports */
void wwsjob_helpers_early_end(void)
{
    const LONG64 cur = __atomic_load_n(&s_h_want, __ATOMIC_SEQ_CST);
    if (cur && ((uint32_t)cur & WJ_EARLY)) _InterlockedCompareExchange64(&s_h_want, 0, cur);
}
void wwsjob_helpers_end(void) { __atomic_store_n(&s_h_want, 0, __ATOMIC_SEQ_CST); }
/* the publisher's wait now reaches further (more jobs were pushed): changed in place, never unpublished */
void wwsjob_helpers_limit(uint32_t list_ea, uint32_t limit)
{
    if ((limit & WJ_LATER) && !wj_later()) limit &= ~WJ_LATER;
    __atomic_store_n(&s_h_want, (LONG64)(((uint64_t)list_ea << 32) | limit), __ATOMIC_SEQ_CST);
    __atomic_add_fetch(&s_h_seq, 1, __ATOMIC_SEQ_CST);
    if (__atomic_load_n(&s_h_asleep, __ATOMIC_SEQ_CST)) WakeByAddressAll((PVOID)&s_h_seq);
}
static void wj_help_protocol_print(void)
{
    fprintf(stderr, "[helpers] claims given up because the command was no longer the one read: %lld\n", (long long)s_stale_claims);
    fprintf(stderr, "[helpers] protocol so far: %lld waits ended, %lld with a job of theirs still claimed; lane word idle over a running job %lld; %lld helper claims, %lld with no wait published; MISMATCHES %lld\n",
            (long long)s_hp_waits, (long long)s_hp_early, (long long)s_hp_lane, (long long)s_hp_claims, (long long)s_hp_unasked, (long long)(s_hp_early + s_hp_lane + s_hp_unasked));
    if (s_hl_n > 0)
        fprintf(stderr, "[helpers-later] so far: %lld claims under a list wait that allows later jobs, %lld behind its target; not a job %lld, lane word lost %lld, slot changed %lld, list reset %lld; MISMATCHES %lld\n",
                (long long)s_hl_claims, (long long)s_hl_over, (long long)s_hl_type, (long long)s_hl_lane, (long long)s_hl_slot, (long long)s_hl_reset,
                (long long)(s_hl_type + s_hl_lane + s_hl_slot + s_hl_reset));
}
/* The PPU has just found every job below `limit` of the list done (WWSJOB_HELPERS_CHECK=1): is that so for the group? */
void wwsjob_helpers_wait_ended(uint32_t list_ea, uint32_t limit)
{
    if (vm_base && list_ea) wj_bc_wait_ended(list_ea, limit);
    if (!wj_helpers() || !s_h_check || !vm_base || !list_ea) return;
    const int l = g_wj_hdr[0] == list_ea + 0x10 ? 0 : g_wj_hdr[1] == list_ea + 0x10 ? 1 : -1;
    if (l < 0) return;
    uint32_t ix[WJ_HELP_MAX]; LONG cl[WJ_HELP_MAX];
    spu_lockline_lock();                         /* indexes and lane word change together under it */
    for (int i = 0; i < WJ_HELP_MAX; i++) { ix[i] = s_h_ix[l][i]; cl[i] = s_h_claimed[i]; }
    const uint32_t lane = be16(list_ea + 0x14 + 2 * 5);
    spu_lockline_unlock();
    _InterlockedIncrement64(&s_hp_waits);
    int any = 0;
    for (int i = 0; i < WJ_HELP_MAX; i++) {
        if (ix[i] == ~0u) continue;
        any = 1;
        if (cl[i] && ix[i] < limit && _InterlockedIncrement64(&s_hp_early) <= 8)
            fprintf(stderr, "[helpers] PROTOCOL MISMATCH #: a wait below %u of list 0x%08X ended while member %d runs job %u (lane word %04X)\n", limit, list_ea, i, ix[i], lane);
    }
    if (any && lane == 0xFFFFu && _InterlockedIncrement64(&s_hp_lane) <= 8)
        fprintf(stderr, "[helpers] PROTOCOL MISMATCH #: lane word idle while members run %d %d %d %d\n", (int)ix[0], (int)ix[1], (int)ix[2], (int)ix[3]);
    static volatile LONG s_ex; if (!s_ex && !_InterlockedExchange(&s_ex, 1)) atexit(wj_help_protocol_print);
}
int wwsjob_helpers_on(void) { return wj_helpers(); }
int wwsjob_helpers_epoch(void) { return (int)g_wj_epoch; }
/* a turn change of the port's own (HS_ANIM_SPLIT_AB): the job tables and wait counters start over, as at a helper turn */
void wwsjob_epoch_next(void) { InterlockedIncrement(&g_wj_epoch); }

/* ---- WWSJOB_WAITSPLIT, the waiting thread's side. One wait at a time is added (s_ws_busy); a second waiter's is counted, not added. */
int wwsjob_waitsplit_on(void) { return wj_ws(); }
/* the record of command `ix` for the port's frame trace: out = claimed, body started, ended (ticks; 0 = not yet), runner, module (1 = a barrier or counter passed) */
int wwsjob_waitsplit_rec(uint32_t list_ea, uint32_t ix, long long out[5])
{
    const WjWsRec* r = wj_ws() ? wj_ws_rec(list_ea, ix) : NULL;
    if (!r || __atomic_load_n(&r->ix1, __ATOMIC_SEQ_CST) != ix + 1) return 0;
    out[0] = r->claim; out[1] = r->start; out[2] = r->end; out[3] = r->who; out[4] = r->sig;
    return __atomic_load_n(&r->ix1, __ATOMIC_SEQ_CST) == ix + 1;
}
typedef struct { LONG64 t; short job, body, elig, own, help; } WjWsEv;    /* what changes at t */
static int wj_ws_cmp(const void* a, const void* b)
{
    const LONG64 x = ((const WjWsEv*)a)->t, y = ((const WjWsEv*)b)->t;
    return x < y ? -1 : x > y;
}
#define WJ_WS_WHO 9
static struct {
    LONG64 n, skip, full, total, tail, tails, late;             /* waits; not added; too many records; time; time after the last eligible claim; waits with such a tail; last end -> wait's end */
    LONG64 job[3][6], body[3][6], own[3], help[3], elig[3];     /* [phase]: time by worker lanes holding a job / inside a job body; the waiter in a job; helper threads x time; eligible running x time */
    LONG64 lastn[WJ_WS_WHO], lastt[WJ_WS_WHO];                  /* who ran the job that ended last, and the tail it held */
    uint32_t msig[16]; LONG64 mn[16], mt[16];                   /* its module */
    uint32_t lsig[16]; LONG64 ln[16], lb[16];                   /* jobs behind the wait's own still unclaimed at its end: free to take / behind a barrier */
} s_wt[2];
static volatile LONG s_ws_busy; static LONG64 s_ws_long;           /* 50 ms */
static int wj_ws_slot(uint32_t* t, uint32_t sig)
{
    for (int i = 0; i < 15; i++) { if (t[i] == sig) return i; if (!t[i]) { t[i] = sig; return i; } }
    return 15;
}
/* A wait of the PPU for every job below `target` of the list lasted from t0 to t1. Its time falls into three phases:
 * 0 a job (or more) of its own is unclaimed and free to take; 1 one is unclaimed but behind a barrier or counter that waits for
 * running jobs; 2 none left: only running jobs are waited for. */
void wwsjob_waitsplit_wait(int which, uint32_t list_ea, uint32_t target, LONG64 t0, LONG64 t1)
{
    if (which < 0 || which > 1 || !wj_ws() || !vm_base || !list_ea || t1 <= t0 || !target) return;
    if (!wj_ws_rec(list_ea, 0)) return;
    if (_InterlockedCompareExchange(&s_ws_busy, 1, 0) != 0) { _InterlockedIncrement64(&s_wt[which].skip); return; }
    if (!s_ws_long) { LARGE_INTEGER f; QueryPerformanceFrequency(&f); s_ws_long = f.QuadPart / 20; }
    static WjWsEv ev[1600]; int ne = 0;
    LONG64 last_claim = 0, last_end = 0, prev = 0; int last_who = -1; uint32_t last_sig = 0;
    static LONG64 blk[256][2]; int nb = 0;                      /* spans with the next command a barrier */
    const uint32_t head = be16(list_ea + 0x12), top = head > target ? head : target, lo = top > 500 ? top - 500 : 0;
    for (uint32_t i = lo; i < top; i++) {
        const WjWsRec* r = wj_ws_rec(list_ea, i);
        if (__atomic_load_n(&r->ix1, __ATOMIC_SEQ_CST) != i + 1) { prev = 0; continue; }
        const uint32_t sig = r->sig; const int who = r->who;
        LONG64 c = r->claim, b = r->start, e = r->end;
        if (i < target && c > last_claim) last_claim = c;
        if (sig == 1) {
            if (prev && c > prev && c > t0 && prev < t1 && nb < 256) { blk[nb][0] = prev; blk[nb][1] = c; nb++; }
            prev = c; continue;
        }
        prev = c;
        if (c >= t1 || (e && e <= t0)) continue;
        if (!e) { if (i < target || c < t0 - s_ws_long) continue; e = t1; }    /* a later job still running (or a record left half done long ago) */
        if (i < target && e > last_end) { last_end = e; last_who = who; last_sig = sig; }
        if (!b || b < c) b = e;                                 /* never staged: no body */
        if (c < t0) c = t0;
        if (b < t0) b = t0;
        if (e > t1) e = t1;
        if (b > e) b = e;
        if (ne > 1590) { s_wt[which].full++; break; }
        const short w = who < 5, o = who == 5, h = who > 5, el = i < target;
        WjWsEv x = { c, w, 0, el, o, h }, y = { b, 0, w, 0, 0, 0 }, z = { e, (short)-w, (short)-w, (short)-el, (short)-o, (short)-h };
        ev[ne++] = x; ev[ne++] = y; ev[ne++] = z;
    }
    const LONG64 split = last_claim < t0 ? t0 : last_claim > t1 ? t1 : last_claim;
    WjWsEv m = { split, 0, 0, 0, 0, 0 }; ev[ne++] = m; m.t = t1; ev[ne++] = m;
    for (int i = 0; i < nb && ne < 1598; i++) {
        m.t = blk[i][0] < t0 ? t0 : blk[i][0]; ev[ne++] = m;
        m.t = blk[i][1] > t1 ? t1 : blk[i][1]; ev[ne++] = m;
    }
    qsort(ev, (size_t)ne, sizeof ev[0], wj_ws_cmp);
    int job = 0, body = 0, elig = 0, own = 0, help = 0; LONG64 at = t0;
    for (int i = 0; i < ne; i++) {
        const LONG64 dt = ev[i].t - at;
        if (dt > 0) {
            int ph = at >= split ? 2 : 0;
            if (!ph) for (int k = 0; k < nb; k++) if (at >= blk[k][0] && at < blk[k][1]) { ph = 1; break; }
            s_wt[which].job[ph][job < 0 ? 0 : job > 5 ? 5 : job] += dt; s_wt[which].body[ph][body < 0 ? 0 : body > 5 ? 5 : body] += dt;
            if (own > 0) s_wt[which].own[ph] += dt;
            s_wt[which].help[ph] += dt * help; s_wt[which].elig[ph] += dt * elig;
            at = ev[i].t;
        }
        job += ev[i].job; body += ev[i].body; elig += ev[i].elig; own += ev[i].own; help += ev[i].help;
    }
    s_wt[which].n++; s_wt[which].total += t1 - t0; s_wt[which].tail += t1 - split; s_wt[which].tails += t1 > split;
    if (last_who >= 0 && last_who < WJ_WS_WHO && last_end > t0) {
        s_wt[which].lastn[last_who]++; s_wt[which].lastt[last_who] += t1 - split;
        if (t1 > last_end) s_wt[which].late += t1 - last_end;
        const int k = wj_ws_slot(s_wt[which].msig, last_sig ? last_sig : 2); s_wt[which].mn[k]++; s_wt[which].mt[k] += t1 - split;
    }
    int behind = 0;
    for (uint32_t i = be16(list_ea + 0x12), k = 0; k < 512 && i < 0x10000u; i++, k++) {
        const uint32_t slot = list_ea + 0x20 + 8 * i, type = be16(slot + 2);
        if (!type) break;
        if (type != 1) { behind = 1; continue; }
        if (i < target) continue;
        const uint32_t mea = wj_desc_module_ea(be32(slot + 4), be16(slot));
        const int q = wj_ws_slot(s_wt[which].lsig, mea && mea < 0xF0000000u ? be32(mea) : 2);
        if (behind) s_wt[which].lb[q]++; else s_wt[which].ln[q]++;
    }
    __atomic_store_n(&s_ws_busy, 0, __ATOMIC_SEQ_CST);
}
void wwsjob_waitsplit_report(double sec)
{
    if (!wj_ws() || sec <= 0) return;
    if (_InterlockedCompareExchange(&s_ws_busy, 1, 0) != 0) return;
    LARGE_INTEGER f; QueryPerformanceFrequency(&f);
    const double ms = 1000.0 / (double)f.QuadPart / sec;        /* -> ms a second */
    static const char* const ph[3] = { "own job free to take", "own job behind a barrier", "none left" };
    for (int w = 0; w < 2; w++) {
        if (!s_wt[w].n) { s_wt[w].skip = 0; continue; }
        const char* nm = w ? "13C" : "0E8"; char line[1500]; int o;
        fprintf(stderr, "[waitsplit] %s: %.0f waits/s, %.1f ms/s; after the last own claim %.1f ms/s in %.0f waits/s; last own end to the wait's end %.2f ms/s; not added %lld, cut %lld\n",
                nm, s_wt[w].n / sec, s_wt[w].total * ms, s_wt[w].tail * ms, s_wt[w].tails / sec, s_wt[w].late * ms, (long long)s_wt[w].skip, (long long)s_wt[w].full);
        for (int p = 0; p < 3; p++) {
            o = snprintf(line, sizeof line, "[waitsplit] %s %s, ms/s by workers holding a job 0..5:", nm, ph[p]);
            for (int i = 0; i < 6; i++) o += snprintf(line + o, sizeof line - o, " %.2f", s_wt[w].job[p][i] * ms);
            o += snprintf(line + o, sizeof line - o, " | inside its body 0..5:");
            for (int i = 0; i < 6; i++) o += snprintf(line + o, sizeof line - o, " %.2f", s_wt[w].body[p][i] * ms);
            snprintf(line + o, sizeof line - o, " | the waiter in a job %.2f, helpers x time %.2f, own jobs running x time %.2f", s_wt[w].own[p] * ms, s_wt[w].help[p] * ms, s_wt[w].elig[p] * ms);
            fprintf(stderr, "%s\n", line);
        }
        o = snprintf(line, sizeof line, "[waitsplit] %s last job by runner (waits/s, tail ms/s): workers", nm);
        LONG64 a = 0, b = 0; for (int i = 0; i < 5; i++) { a += s_wt[w].lastn[i]; b += s_wt[w].lastt[i]; }
        LONG64 c = 0, d = 0; for (int i = 6; i < WJ_WS_WHO; i++) { c += s_wt[w].lastn[i]; d += s_wt[w].lastt[i]; }
        o += snprintf(line + o, sizeof line - o, " %.0f %.2f, waiter %.0f %.2f, helpers %.0f %.2f | by module:", a / sec, b * ms, s_wt[w].lastn[5] / sec, s_wt[w].lastt[5] * ms, c / sec, d * ms);
        for (int i = 0; i < 16; i++) if (s_wt[w].mn[i] && o < 1300) o += snprintf(line + o, sizeof line - o, " %s %.0f %.2f", s_wt[w].msig[i] == 2 ? "?" : wwsjob_module_label(s_wt[w].msig[i]), s_wt[w].mn[i] / sec, s_wt[w].mt[i] * ms);
        fprintf(stderr, "%s\n", line);
        o = snprintf(line, sizeof line, "[waitsplit] %s later jobs unclaimed as a wait ends, mean a wait (free to take + behind a barrier):", nm);
        for (int i = 0; i < 16; i++) if (s_wt[w].ln[i] + s_wt[w].lb[i] && o < 1300)
            o += snprintf(line + o, sizeof line - o, " %s %.2f+%.2f", s_wt[w].lsig[i] == 2 ? "?" : wwsjob_module_label(s_wt[w].lsig[i]), (double)s_wt[w].ln[i] / s_wt[w].n, (double)s_wt[w].lb[i] / s_wt[w].n);
        fprintf(stderr, "%s\n", line);
        memset(&s_wt[w], 0, sizeof s_wt[w]);
    }
    __atomic_store_n(&s_ws_busy, 0, __ATOMIC_SEQ_CST);
    if (wj_helpers()) {
        static LONG64 was; const LONG64 p = s_ws_pub;
        char line[600]; int o = snprintf(line, sizeof line, "[waitsplit] published to the helpers %.0f waits/s, %.0f had every job claimed already;", (p - was) / sec, _InterlockedExchange64(&s_ws_none, 0) / sec);
        was = p;
        for (int h = 1; h < WJ_HELP_MAX; h++) {
            const LONG64 n = _InterlockedExchange64(&s_ws_h[h].seen, 0), l = _InterlockedExchange64(&s_ws_h[h].lat, 0), x = _InterlockedExchange64(&s_ws_h[h].worst, 0),
                         z = _InterlockedExchange64(&s_ws_h[h].none0, 0), j = _InterlockedExchange64(&s_ws_h[h].nojob, 0);
            if (n) o += snprintf(line + o, sizeof line - o, " | helper %d looked at %.0f/s, first look after %.1f us (worst %.0f), nothing left by then %.0f/s, got no job %.0f/s",
                                 h, n / sec, l * 1e6 / (double)f.QuadPart / n, x * 1e6 / (double)f.QuadPart, z / sec, j / sec);
        }
        fprintf(stderr, "%s\n", line);
    }
}

/* WWSJOB_SHADOW=1 (the lifted manager running, WWSJOB_NATIVE off): at each job
 * entry, parse the job's descriptor from the manager's own copy at LS 0xC00 the
 * way the native runner does, and compare what the runner would stage with what
 * the manager staged: each loaded set's bytes against guest memory at its EA,
 * the parameter pointer, and the context block. Mismatches are reported per
 * module (LS 0x4000 signature). Called from spu_drain_call(…, 0x30C0). */
/* The job a lifted manager context is running: runJobNum (LS 0x12E0) is its
 * pipeline slot, and slot records at 0x1430 + 32 * slot hold [list EA, 0xFFFF,
 * job index]. (The lane in the job list names the most recently CLAIMED job,
 * which the manager is already prefetching: not the running one.) */
static int pm_running_job(const spu_context* pm, uint32_t* list_ea, uint32_t* k)
{
    const uint32_t slot = spu_ls_read32(pm, 0x12E0);
    if (slot > 2) return 0;
    const uint32_t rec = 0x1430 + 32 * slot;
    *list_ea = spu_ls_read32(pm, rec);
    *k = spu_ls_read32(pm, rec + 8);
    return *list_ea && *k < 0x10000;
}

void wwsjob_shadow_check(spu_context* pm)
{
    static int on = -1;
    if (on < 0) { const char* e = getenv("WWSJOB_SHADOW"); on = e && *e && *e != '0'; }
    if (!on || !vm_base) return;
    const uint8_t* ls = pm->ls;
    const uint32_t sig = spu_ls_read32(pm, WJ_MODULE_LSA);
    if ((pm->pc & SPU_LS_MASK) != WJ_MODULE_LSA + spu_ls_read32(pm, WJ_MODULE_LSA + 0x10)) return;   /* first entry only */
    WjSet set[16]; memset(set, 0, sizeof set);
    uint32_t params_off = 0, nnotify = 0, run = 0;
    uint32_t list_ea, k;
    if (!pm_running_job(pm, &list_ea, &k)) return;
    const uint32_t slot = list_ea + 0x20 + 8 * k;
    if (be16(slot + 2) != 1) return;
    const uint32_t desc_ea = be32(slot + 4), desc_bytes = be16(slot);
    for (uint32_t off = 0; off + 8 <= desc_bytes; off += 8) {
        const uint32_t w0 = be32(desc_ea + off), w1 = be32(desc_ea + off + 4);
        const uint32_t type = (w0 >> 9) & 7, s = (w0 >> 5) & 15;
        if (type == 1) { set[s].declared = 1; set[s].lsa = (w1 >> 24) << 10; set[s].pages = (w1 >> 16) & 0xFF; set[s].bufs = (w1 >> 8) & 0xFF; }
        else if (type == 2) { set[s].ea = w1; set[s].bytes = (w0 >> 16) * 4; set[s].loaded = w1 && set[s].bytes; }
        else if (type == 4) nnotify++;
        else if (type == 5) { run = 1; params_off = (off + 8 + 15) & ~15u; break; }
        else if (type == 0 && !w0 && !w1) break;
    }
    static volatile long s_jobs, s_bad;
    long jobs = _InterlockedIncrement(&s_jobs);
    char msg[512]; int n = 0;
    if (!run) n += snprintf(msg + n, sizeof msg - n, " no-run-command");
    const uint32_t pptr = spu_ls_read32(pm, WJ_CTX_BLOCK + 0x20);
    if (run) {   /* the parameters the job will read, wherever the manager put its copy */
        const uint32_t pw = desc_bytes > params_off ? (desc_bytes - params_off) / 4 : 0;
        for (uint32_t i = 0; i < pw && i < 8; i++)
            if (spu_ls_read32(pm, pptr + 4 * i) != be32(desc_ea + params_off + 4 * i)) {
                n += snprintf(msg + n, sizeof msg - n, " param%u LS=%08X desc=%08X (ptr 0x%X off 0x%X)", i,
                              spu_ls_read32(pm, pptr + 4 * i), be32(desc_ea + params_off + 4 * i), pptr, params_off);
                break;
            }
    }
    for (int s = 0; s < 16; s++) {
        if (!set[s].loaded) continue;
        const uint32_t len = set[s].bytes;
        if (set[s].lsa + len > SPU_LS_SIZE) { n += snprintf(msg + n, sizeof msg - n, " set%d-out-of-LS", s); continue; }
        if (memcmp(ls + set[s].lsa, vm_base + set[s].ea, len)) {
            uint32_t first = 0; while (first < len && ls[set[s].lsa + first] == vm_base[set[s].ea + first]) first++;
            /* where is the EA's data in the manager's LS? search for its first 32 bytes */
            long where = -1;
            const uint32_t probe = len < 32 ? len : 32;
            for (uint32_t a = 0; a + probe <= SPU_LS_SIZE; a += 4)
                if (!memcmp(ls + a, vm_base + set[s].ea, probe)) { where = (long)a; break; }
            int full = where >= 0 && where + len <= SPU_LS_SIZE && !memcmp(ls + where, vm_base + set[s].ea, len);
            n += snprintf(msg + n, sizeof msg - n, " set%d(LS 0x%X EA 0x%08X 0x%X B) differs at +0x%X, data found at LS 0x%lX (%+ld from base, %s)",
                          s, set[s].lsa, set[s].ea, len, first, where, where >= 0 ? where - (long)set[s].lsa : 0L,
                          where < 0 ? "absent" : full ? "complete" : "partial");
        }
        if (n > 400) break;
    }
    if (n) {
        long bad = _InterlockedIncrement(&s_bad);
        if (bad <= 40) fprintf(stderr, "[wwsshadow] module %s %08X job entry: %s (notify %u)\n", wwsjob_module_label(sig), sig, msg, nnotify);
    }
    if ((jobs % 20000) == 0) fprintf(stderr, "[wwsshadow] %ld jobs checked, %ld with differences\n", jobs, s_bad);
}

/* ===== WWSJOB_SHADOW=2: end-of-job comparison =====
 * At each job's entry under the lifted manager, the same job runs first, natively,
 * on a per-thread sandbox context whose PUTs (plain, list, atomic, and the runner's
 * output-set stores) are captured instead of written. When that manager context
 * reaches its next job, the lifted job is done, and every captured write is
 * compared with guest memory. Mismatches are reported per module and source. */
volatile int g_wwsjob_capture_on;
SPU_THREAD_LOCAL spu_context* g_wwsjob_capture_ctx;

typedef struct { uint32_t ea, size, src; uint8_t* data; } WjCap;
typedef struct { WjCap* v; uint32_t n, cap; uint32_t sig, desc_ea; int pending; } WjCapList;
static SPU_THREAD_LOCAL WjCapList t_cap;
/* the lifted manager job's own writes (EA, size), for the reverse check */
typedef struct { uint32_t ea, size; } WjPmW;
static SPU_THREAD_LOCAL WjPmW t_pmw[4096];
static SPU_THREAD_LOCAL uint32_t t_pmw_n;
static void pmw_add(uint32_t ea, uint32_t size) { if (t_pmw_n < 4096) { t_pmw[t_pmw_n].ea = ea; t_pmw[t_pmw_n].size = size; t_pmw_n++; } }
/* From spu_wrch for every MFC command of a lifted manager context (shadow mode 2). */
void wwsjob_pm_cmd(spu_context* ctx, uint32_t cmd)
{
    if (!ctx->policy_mode || !t_cap.pending || (ctx->pc & SPU_LS_MASK) < 0x4000) return;   /* job code only */
    const uint32_t c = cmd & 0xFF;
    if (c == 0x20 || c == 0x21 || c == 0x22) pmw_add(ctx->mfc_eal, ctx->mfc_size);
    else if (c == 0x24 || c == 0x25 || c == 0x26) {
        const uint32_t la = ctx->mfc_eal & SPU_LS_MASK & ~7u;
        for (uint32_t off = 0; off + 8 <= ctx->mfc_size; off += 8)
            pmw_add(spu_ls_read32(ctx, la + off + 4), spu_ls_read32(ctx, la + off) & 0x7FFF);
    } else if (c == 0xB4 || c == 0xB0 || c == 0xB8) pmw_add(ctx->mfc_eal & ~127u, 128);
}
static SPU_THREAD_LOCAL WjWorker* t_shadow_w;

static void cap_add(uint32_t ea, const uint8_t* src, uint32_t size)
{
    if (!size || size > 0x40000) return;
    if (t_cap.n == t_cap.cap) {
        uint32_t nc = t_cap.cap ? t_cap.cap * 2 : 64;
        WjCap* nv = (WjCap*)realloc(t_cap.v, nc * sizeof *nv);
        if (!nv) return;
        t_cap.v = nv; t_cap.cap = nc;
    }
    WjCap* c = &t_cap.v[t_cap.n];
    c->data = (uint8_t*)malloc(size);
    if (!c->data) return;
    memcpy(c->data, src, size);
    c->ea = ea; c->size = size; c->src = t_cap_src;
    t_cap.n++;
}

/* WWSJOB_SPLITCHK: what a sandbox run reads from main memory (GET, GET list, GETLLAR), as (EA, size). */
typedef struct { uint32_t ea, size; } WjRd;
static SPU_THREAD_LOCAL WjRd* t_rd;
static SPU_THREAD_LOCAL uint32_t t_rd_n, t_rd_cap;
static SPU_THREAD_LOCAL int t_rd_on;
static void rd_add(uint32_t ea, uint32_t size)
{
    if (!size) return;
    if (t_rd_n == t_rd_cap) {
        const uint32_t nc = t_rd_cap ? t_rd_cap * 2 : 256;
        WjRd* nv = (WjRd*)realloc(t_rd, nc * sizeof *nv);
        if (!nv) return;
        t_rd = nv; t_rd_cap = nc;
    }
    t_rd[t_rd_n].ea = ea; t_rd[t_rd_n].size = size; t_rd_n++;
}
static void rd_cmd(spu_context* ctx, uint32_t c)
{
    if (c == 0x40 || c == 0x41 || c == 0x42) rd_add(ctx->mfc_eal, ctx->mfc_size);
    else if (c == 0x44 || c == 0x45 || c == 0x46) {
        const uint32_t la = ctx->mfc_eal & SPU_LS_MASK & ~7u;
        for (uint32_t off = 0; off + 8 <= ctx->mfc_size; off += 8)
            rd_add(spu_ls_read32(ctx, la + off + 4), spu_ls_read32(ctx, la + off) & 0x7FFF);
    } else if (c == 0xD0) rd_add(ctx->mfc_eal & ~127u, 128);
}

/* From spu_wrch: 1 = the command was captured (not performed). */
int wwsjob_capture_cmd(spu_context* ctx, uint32_t cmd)
{
    if (t_rd_on) rd_cmd(ctx, cmd & 0xFF);
    if (t_trace) fprintf(stderr, "[wwstrace]   mfc pc 0x%05X cmd 0x%02X lsa 0x%05X ea 0x%08X size 0x%X tag %u\n",
                         ctx->pc & SPU_LS_MASK, cmd & 0xFF, ctx->mfc_lsa & SPU_LS_MASK, ctx->mfc_eal, ctx->mfc_size, ctx->mfc_tag);
    const uint8_t* ls = ctx->ls;
    const uint32_t c = cmd & 0xFF;
    if (c == 0x20 || c == 0x21 || c == 0x22) {
        cap_add(ctx->mfc_eal, ls + (ctx->mfc_lsa & SPU_LS_MASK), ctx->mfc_size);
        return 1;
    }
    if (c == 0x24 || c == 0x25 || c == 0x26) {
        uint32_t lsa = ctx->mfc_lsa & SPU_LS_MASK;
        const uint32_t la = ctx->mfc_eal & SPU_LS_MASK & ~7u;
        for (uint32_t off = 0; off + 8 <= ctx->mfc_size; off += 8) {
            const uint32_t e0 = spu_ls_read32(ctx, la + off), e1 = spu_ls_read32(ctx, la + off + 4);
            const uint32_t sz = e0 & 0x7FFF;
            if (sz) cap_add(e1, ls + lsa, sz);
            lsa += sz;
            if (sz >= 16) lsa = (lsa + 15) & ~15u;
            lsa &= SPU_LS_MASK;
        }
        return 1;
    }
    if (c == 0xB4 || c == 0xB0 || c == 0xB8) {
        cap_add(ctx->mfc_eal & ~127u, ls + (ctx->mfc_lsa & SPU_LS_MASK & ~127u), 128);
        ctx->atomic_stat = (c == 0xB4) ? 0 : 2;
        return 1;
    }
    return 0;
}

static void shadow_compare(void)
{
    static volatile long s_jobs, s_bad_jobs, s_rep;
    static uint32_t s_sig[16];
    static volatile long s_bad_by[16][2], s_jobs_by[16];
    if (!t_cap.pending) return;
    t_cap.pending = 0;
    int m = 15;
    for (int i = 0; i < 15; i++) {
        if (s_sig[i] == t_cap.sig) { m = i; break; }
        if (!s_sig[i]) { s_sig[i] = t_cap.sig; m = i; break; }
    }
    _InterlockedIncrement(&s_jobs_by[m]);
    {   /* reverse: writes the lifted job made that the native run did not */
        static volatile long s_miss_by[16], s_rep2_by[16];
        for (uint32_t i = 0; i < t_pmw_n; i++) {
            const uint32_t ea = t_pmw[i].ea, sz = t_pmw[i].size;
            int covered = 0;
            for (uint32_t j = 0; j < t_cap.n && !covered; j++)
                if (t_cap.v[j].ea <= ea && ea + sz <= t_cap.v[j].ea + t_cap.v[j].size) covered = 1;
            if (covered) continue;
            _InterlockedIncrement(&s_miss_by[m]);
            if (_InterlockedIncrement(&s_rep2_by[m]) <= 8)
                fprintf(stderr, "[wwsshadow2] module %s %08X desc 0x%08X: lifted job wrote EA 0x%08X size 0x%X, native run did not (native wrote %u blocks)\n",
                        wwsjob_module_label(t_cap.sig), t_cap.sig, t_cap.desc_ea, ea, sz, t_cap.n);
        }
        if ((s_jobs % 5000) == 4999) {
            fprintf(stderr, "[wwsshadow2] writes only the lifted job made, by module:");
            for (int i = 0; i < 16 && s_sig[i]; i++) fprintf(stderr, " %s %08X=%ld", wwsjob_module_label(s_sig[i]), s_sig[i], s_miss_by[i]);
            fprintf(stderr, "\n");
        }
        t_pmw_n = 0;
    }
    int bad = 0;
    for (uint32_t i = 0; i < t_cap.n; i++) {
        WjCap* c = &t_cap.v[i];
        if (memcmp(vm_base + c->ea, c->data, c->size)) {
            uint32_t at = 0;
            while (at < c->size && vm_base[c->ea + at] == c->data[at]) at++;
            uint32_t ndiff = 0;
            for (uint32_t k = 0; k < c->size; k++) ndiff += vm_base[c->ea + k] != c->data[k];
            _InterlockedIncrement(&s_bad_by[m][c->src & 1]);
            static volatile long s_rep_by[16];
            (void)s_rep;
            if (_InterlockedIncrement(&s_rep_by[m]) <= 10) {
                const uint32_t a = at & ~3u;
                fprintf(stderr, "[wwsshadow2] module %s %08X desc 0x%08X %s write EA 0x%08X size 0x%X: %u bytes differ, first at +0x%X (native %08X guest %08X)\n",
                        wwsjob_module_label(t_cap.sig), t_cap.sig, t_cap.desc_ea, c->src ? "output-set" : "job", c->ea, c->size, ndiff, at,
                        a + 4 <= c->size ? ((uint32_t)c->data[a] << 24 | (uint32_t)c->data[a + 1] << 16 | (uint32_t)c->data[a + 2] << 8 | c->data[a + 3]) : 0u,
                        be32(c->ea + a));
            }
            bad = 1;
        }
        free(c->data);
    }
    t_cap.n = 0;
    if (bad) _InterlockedIncrement(&s_bad_jobs);
    if ((_InterlockedIncrement(&s_jobs) % 5000) == 0) {
        fprintf(stderr, "[wwsshadow2] %ld jobs compared, %ld with differing writes; by module (jobs / bad job writes / bad output-set writes):\n",
                s_jobs, s_bad_jobs);
        for (int i = 0; i < 16 && s_sig[i]; i++)
            fprintf(stderr, "[wwsshadow2]   %-10s %08X: %ld / %ld / %ld\n", wwsjob_module_label(s_sig[i]), s_sig[i], s_jobs_by[i], s_bad_by[i][0], s_bad_by[i][1]);
    }
}

/* Called from spu_indirect_branch at a job's real entry (link 0x30C0) under the
 * lifted manager. WWSJOB_SHADOW=1: staging check; =2: end-of-job comparison. */
void wwsjob_dmalog_entry(spu_context* pm);
void wwsjob_shadow_entry(spu_context* pm)
{
    wwsjob_dmalog_entry(pm);
    static int mode = -1;
    if (mode < 0) { const char* e = getenv("WWSJOB_SHADOW"); mode = e ? atoi(e) : 0; }
    if (mode == 1) { wwsjob_shadow_check(pm); return; }
    if (mode != 2 || !vm_base) return;
    if ((pm->pc & SPU_LS_MASK) != WJ_MODULE_LSA + spu_ls_read32(pm, WJ_MODULE_LSA + 0x10)) return;
    shadow_compare();                                   /* the previous job on this context is done */
    const uint32_t spu = spu_ls_read32(pm, WJ_CTX_BLOCK);
    uint32_t list_ea, k;
    if (spu >= 6 || !pm_running_job(pm, &list_ea, &k)) return;
    const uint32_t slot = list_ea + 0x20 + 8 * k;
    if (be16(slot + 2) != 1) return;
    const uint32_t desc_ea = be32(slot + 4), desc_bytes = be16(slot);
    if (!t_shadow_w) {
        WjWorker* nw = (WjWorker*)calloc(1, sizeof *nw);
        spu_context* ctx = (spu_context*)malloc(sizeof(spu_context));
        if (!nw || !ctx) { free(nw); free(ctx); return; }
        spu_context_init(ctx, 0);
        ctx->image_id = pm->image_id;
        nw->ctx = ctx;
        t_shadow_w = nw;
    }
    /* the sandbox run must not disturb the manager context's host state */
    WjWorker* saved_w = t_w;
#if PS3RECOMP_SPU_CTX_TRAMP
    void (*saved_tramp)(spu_context*) = pm->ctx_tramp_fn;   /* per-context: untouched anyway */
#else
    void (*saved_tramp)(spu_context*) = g_spu_trampoline_fn;
#endif
    t_w = t_shadow_w;
    g_wwsjob_capture_ctx = t_shadow_w->ctx;
    g_wwsjob_capture_on = 1;
    t_cap_src = 0;
    uint32_t run_seen = 0;
    if (stage(t_shadow_w, desc_ea, desc_bytes, &run_seen) && run_seen) {
        t_cap.sig = spu_ls_read32(t_shadow_w->ctx, WJ_MODULE_LSA);
        t_cap.desc_ea = desc_ea;
        {   static volatile long s_dumped;
            if (t_cap.sig == 0x4242AE02u && _InterlockedIncrement(&s_dumped) <= 2) {
                fprintf(stderr, "[wwsshadow2] 4242AE02 descriptor 0x%08X (%u bytes) list 0x%08X:", desc_ea, desc_bytes, list_ea);
                for (uint32_t o = 0; o < desc_bytes; o += 4) fprintf(stderr, "%s%08X", (o % 16) ? " " : "\n[wwsshadow2]    ", be32(desc_ea + o));
                fprintf(stderr, "\n");
            }
        }
        {   static volatile long s_tr;
            if ((t_cap.sig == 0x4242AE02u || t_cap.sig == 0x423DC202u) && _InterlockedIncrement(&s_tr) <= 4) {
                t_trace = 1;
                fprintf(stderr, "[wwstrace] module %s %08X desc 0x%08X: native run begins\n", wwsjob_module_label(t_cap.sig), t_cap.sig, desc_ea);
            }
        }
        run_job(t_shadow_w, spu, spu_ls_read32(pm, WJ_CTX_BLOCK + 0x0C), list_ea);
        if (t_trace) {
            fprintf(stderr, "[wwstrace] module %s %08X: native run ended pc 0x%05X status %d r3 %08X, %u writes captured\n",
                    wwsjob_module_label(t_cap.sig), t_cap.sig, t_shadow_w->ctx->pc & SPU_LS_MASK, (int)t_shadow_w->ctx->status, t_shadow_w->ctx->gpr[3]._u32[0], t_cap.n);
            t_trace = 0;
        }
        t_pmw_n = 0;
        t_cap.pending = 1;
    }
    g_wwsjob_capture_ctx = NULL;
    t_w = saved_w;
#if PS3RECOMP_SPU_CTX_TRAMP
    pm->ctx_tramp_fn = saved_tramp;
#else
    g_spu_trampoline_fn = saved_tramp;
#endif
}

/* ===== WWSJOB_SPLITCHK=1 (test tool, PC only): may a chained job be cut into pieces? =====
 * The soldiers' animation job (module 42D88E02) is given one record and steps to the next through the
 * record's link word (+0xE4) by itself; the game makes one such job per list. Before a job of that
 * module runs for real, the same job runs on a sandbox context of this thread (PUTs captured, not
 * performed; reads logged): once whole, then as 2..4 pieces -- the chain cut by a zero link at cut
 * points drawn at random, every piece started at its own first record, with the record words a real
 * split would leave there (handle at +0x160, parameter at +0x170). Reported every 10 s:
 *   - the pieces' writes, in order, against the whole job's: address, size and every byte,
 *   - whether a piece reads or writes a byte another piece writes (pieces would run side by side),
 *   - whether main memory moved under the check (the whole job's write ranges, before / after the pieces).
 * The links, the parameter word and the record words are put back before the real run.
 * WWSJOB_SPLITCHK_SIZE=<n>: not at random but as HS_ANIM_SPLIT=<n> cuts (up to 64 even pieces); use it with HS_ANIM_SPLIT=0,
 * so that the lists still arrive whole. */
#define WJ_SPLIT_MAXPC 64
#define WJ_SPLIT_SIG  0x42D88E02u
#define WJ_SPLIT_LINK 0xE4u
#define WJ_SPLIT_MAXREC 2048
typedef struct { WjCap* v; uint32_t n; WjRd* r; uint32_t rn; int ok; long long ticks; } WjRun;
static SPU_THREAD_LOCAL WjWorker* t_split_w;
static volatile LONG64 s_sc_jobs, s_sc_single, s_sc_pieces, s_sc_recs, s_sc_seq_same, s_sc_seq_diff, s_sc_img_diff,
                       s_sc_ww, s_sc_rw, s_sc_moved, s_sc_fail, s_sc_writes, s_sc_bytes, s_sc_ticks, s_sc_hist[7], s_sc_ms[5], s_sc_next;
static volatile LONG s_sc_shown;

static void sc_put32(uint32_t ea, uint32_t v) { vm_base[ea] = (uint8_t)(v >> 24); vm_base[ea + 1] = (uint8_t)(v >> 16); vm_base[ea + 2] = (uint8_t)(v >> 8); vm_base[ea + 3] = (uint8_t)v; }
static void wj_run_free(WjRun* x)
{
    for (uint32_t i = 0; i < x->n; i++) free(x->v[i].data);
    free(x->v); free(x->r);
    memset(x, 0, sizeof *x);
}
static int wj_sandbox(uint32_t desc_ea, uint32_t desc_bytes, uint32_t spu_num, uint32_t spurs_ea, uint32_t list_ea, WjRun* out)
{
    memset(out, 0, sizeof *out);
    WjWorker* saved_w = t_w;
#if !PS3RECOMP_SPU_CTX_TRAMP
    void (*saved_tramp)(spu_context*) = g_spu_trampoline_fn;
#endif
    t_w = t_split_w;
    g_wwsjob_capture_ctx = t_split_w->ctx;
    g_wwsjob_capture_on = 1;
    t_cap_src = 0;
    t_rd_n = 0; t_rd_on = 1;
    uint32_t run_seen = 0;
    LARGE_INTEGER q0, q1;
    QueryPerformanceCounter(&q0);
    if (stage(t_split_w, desc_ea, desc_bytes, &run_seen) && run_seen) { run_job(t_split_w, spu_num, spurs_ea, list_ea); out->ok = 1; }
    QueryPerformanceCounter(&q1);
    out->ticks = q1.QuadPart - q0.QuadPart;
    t_rd_on = 0;
    g_wwsjob_capture_ctx = NULL;
    t_w = saved_w;
#if !PS3RECOMP_SPU_CTX_TRAMP
    g_spu_trampoline_fn = saved_tramp;
#endif
    out->v = t_cap.v; out->n = t_cap.n;
    t_cap.v = NULL; t_cap.n = 0; t_cap.cap = 0;
    if (t_rd_n) { out->r = (WjRd*)malloc(t_rd_n * sizeof(WjRd)); if (out->r) { memcpy(out->r, t_rd, t_rd_n * sizeof(WjRd)); out->rn = t_rd_n; } }
    return out->ok;
}
static int iv_cmp(const void* a, const void* b)
{
    const uint32_t x = ((const WjRd*)a)->ea, y = ((const WjRd*)b)->ea;
    return x < y ? -1 : x > y;
}
/* sort by address and merge what touches: returns the new count */
static uint32_t iv_merge(WjRd* v, uint32_t n)
{
    if (!n) return 0;
    qsort(v, n, sizeof *v, iv_cmp);
    uint32_t o = 0;
    for (uint32_t i = 1; i < n; i++) {
        const uint64_t end = (uint64_t)v[o].ea + v[o].size;
        if (v[i].ea <= end) { const uint64_t e2 = (uint64_t)v[i].ea + v[i].size; if (e2 > end) v[o].size = (uint32_t)(e2 - v[o].ea); }
        else v[++o] = v[i];
    }
    return o + 1;
}
/* bytes two merged interval lists share; *at = the first shared address */
static uint64_t iv_isect(const WjRd* a, uint32_t na, const WjRd* b, uint32_t nb, uint32_t* at)
{
    uint64_t sum = 0; uint32_t i = 0, j = 0;
    while (i < na && j < nb) {
        const uint64_t a0 = a[i].ea, a1 = a0 + a[i].size, b0 = b[j].ea, b1 = b0 + b[j].size;
        const uint64_t lo = a0 > b0 ? a0 : b0, hi = a1 < b1 ? a1 : b1;
        if (lo < hi) { if (!sum) *at = (uint32_t)lo; sum += hi - lo; }
        if (a1 < b1) i++; else j++;
    }
    return sum;
}
static WjRd* iv_of_writes(const WjRun* x, uint32_t* n)
{
    WjRd* v = (WjRd*)malloc((x->n ? x->n : 1) * sizeof *v);
    if (!v) { *n = 0; return NULL; }
    for (uint32_t i = 0; i < x->n; i++) { v[i].ea = x->v[i].ea; v[i].size = x->v[i].size; }
    *n = iv_merge(v, x->n);
    return v;
}
/* the memory a list of writes leaves behind: 4 K pages with a byte mask */
typedef struct { uint32_t page; uint8_t d[4096]; uint8_t m[4096]; } WjPg;
typedef struct { WjPg** t; uint32_t cap, n; } WjImg;
static WjPg* img_page(WjImg* im, uint32_t page, int make)
{
    uint32_t h = (page * 2654435761u) & (im->cap - 1);
    for (;;) {
        WjPg* p = im->t[h];
        if (!p) { if (!make) return NULL; p = (WjPg*)calloc(1, sizeof *p); if (!p) return NULL; p->page = page; im->t[h] = p; im->n++; return p; }
        if (p->page == page) return p;
        h = (h + 1) & (im->cap - 1);
    }
}
static int img_build(WjImg* im, const WjCap* v, uint32_t n)
{
    uint64_t pages = 16;
    for (uint32_t i = 0; i < n; i++) pages += v[i].size / 4096 + 2;
    uint32_t cap = 64; while (cap < pages * 2) cap <<= 1;
    im->t = (WjPg**)calloc(cap, sizeof *im->t); im->cap = cap; im->n = 0;
    if (!im->t) return 0;
    for (uint32_t i = 0; i < n; i++) {
        uint32_t ea = v[i].ea, left = v[i].size; const uint8_t* src = v[i].data;
        while (left) {
            const uint32_t off = ea & 4095u, len = left < 4096u - off ? left : 4096u - off;
            WjPg* p = img_page(im, ea >> 12, 1);
            if (!p) return 0;
            memcpy(p->d + off, src, len); memset(p->m + off, 1, len);
            ea += len; src += len; left -= len;
        }
    }
    return 1;
}
static void img_free(WjImg* im)
{
    if (im->t) for (uint32_t i = 0; i < im->cap; i++) free(im->t[i]);
    free(im->t); im->t = NULL;
}
/* 1 = the same bytes at the same addresses; else *at = an address that differs */
static int img_equal(const WjImg* a, const WjImg* b, uint32_t* at)
{
    for (int pass = 0; pass < 2; pass++) {
        const WjImg* x = pass ? b : a; const WjImg* y = pass ? a : b;
        for (uint32_t i = 0; i < x->cap; i++) {
            const WjPg* p = x->t[i];
            if (!p) continue;
            const WjPg* q = img_page((WjImg*)y, p->page, 0);
            for (uint32_t o = 0; o < 4096; o++) {
                const int mq = q ? q->m[o] : 0;
                if (p->m[o] != mq || (p->m[o] && p->d[o] != q->d[o])) { *at = p->page << 12 | o; return 0; }
            }
        }
    }
    return 1;
}
static void wj_splitchk_report(void)
{
    LARGE_INTEGER f, q; QueryPerformanceFrequency(&f); QueryPerformanceCounter(&q);
    const LONG64 next = s_sc_next;
    if (next && q.QuadPart < next) return;
    if (_InterlockedCompareExchange64(&s_sc_next, q.QuadPart + 10 * f.QuadPart, next) != next || !next) return;
    fprintf(stderr, "[splitchk] %lld chained jobs cut and compared (%lld records, %lld pieces; %lld jobs of one record left out; %lld could not run): "
            "writes in the same order with the same bytes %lld, not %lld (memory left behind differs: %lld); pieces sharing bytes: write/write %lld, write/read %lld; "
            "memory moved under the check %lld; whole job %.1f us a record, %lld writes, %lld bytes; records a job 2-3|4-7|8-15|16-31|32-63|64-127|128+: %lld %lld %lld %lld %lld %lld %lld; "
            "whole job ms <1|<2|<4|<8|8+: %lld %lld %lld %lld %lld\n",
            (long long)s_sc_jobs, (long long)s_sc_recs, (long long)s_sc_pieces, (long long)s_sc_single, (long long)s_sc_fail,
            (long long)s_sc_seq_same, (long long)s_sc_seq_diff, (long long)s_sc_img_diff, (long long)s_sc_ww, (long long)s_sc_rw, (long long)s_sc_moved,
            s_sc_recs ? s_sc_ticks * 1e6 / (double)f.QuadPart / (double)s_sc_recs : 0.0, (long long)s_sc_writes, (long long)s_sc_bytes,
            (long long)s_sc_hist[0], (long long)s_sc_hist[1], (long long)s_sc_hist[2], (long long)s_sc_hist[3], (long long)s_sc_hist[4], (long long)s_sc_hist[5], (long long)s_sc_hist[6],
            (long long)s_sc_ms[0], (long long)s_sc_ms[1], (long long)s_sc_ms[2], (long long)s_sc_ms[3], (long long)s_sc_ms[4]);
}
/* ===== WWSJOB_NUMCHK=<n> (test tool, PC only): does a job do anything with the SPU number it is told? =====
 * The thread that waits and the helpers (WWSJOB_HELPERS) all tell their jobs "SPU 5" and may run side by
 * side; on the PS3 two jobs with one number never do. One job in <n> of each worker first runs four times
 * on a sandbox context (writes captured, not performed): as SPU 5 (to leave the local store as every later
 * run finds it: buffers carry over from the job before), as SPU 5, as SPU 2, as SPU 5. A job that keeps
 * something of its own per SPU in main memory reads or writes other ADDRESSES as SPU 2: counted by
 * themselves, apart from other bytes at the same addresses. The two compared runs as SPU 5 show what
 * differs anyway (memory moving under the check). */
static int wj_run_same_eas(const WjRun* a, const WjRun* b)
{
    if (a->n != b->n || a->rn != b->rn) return 0;
    for (uint32_t i = 0; i < a->n; i++) if (a->v[i].ea != b->v[i].ea || a->v[i].size != b->v[i].size) return 0;
    return !a->rn || !memcmp(a->r, b->r, a->rn * sizeof *a->r);
}
static int wj_run_same(const WjRun* a, const WjRun* b)
{
    if (a->n != b->n || a->rn != b->rn) return 0;
    for (uint32_t i = 0; i < a->n; i++)
        if (a->v[i].ea != b->v[i].ea || a->v[i].size != b->v[i].size || memcmp(a->v[i].data, b->v[i].data, a->v[i].size)) return 0;
    return !a->rn || !memcmp(a->r, b->r, a->rn * sizeof *a->r);
}
static void wj_numchk(WjWorker* w, uint32_t desc_ea, uint32_t desc_bytes, uint32_t spurs_ea, uint32_t list_ea)
{
    static int s_on = -1;
    if (s_on < 0) { const char* e = getenv("WWSJOB_NUMCHK"); s_on = e && atoi(e) > 0 ? atoi(e) : 0; if (s_on) fprintf(stderr, "[numchk] on, one job in %d\n", s_on); }
    static SPU_THREAD_LOCAL uint32_t t_k;
    if (!s_on || !vm_base || ++t_k % (uint32_t)s_on) return;
    static uint32_t s_sig[16]; static volatile LONG64 s_n[16][6];     /* by module: checked, other addresses, addresses differ anyway, other bytes, bytes differ anyway, could not run */
    const uint32_t sig = spu_ls_read32(w->ctx, WJ_MODULE_LSA);
    int m = 15;
    for (int i = 0; i < 15; i++) {
        uint32_t cur = __atomic_load_n(&s_sig[i], __ATOMIC_ACQUIRE);
        if (!cur) { uint32_t z = 0; cur = __atomic_compare_exchange_n(&s_sig[i], &z, sig, 0, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE) ? sig : z; }
        if (cur == sig) { m = i; break; }
    }
    if (!t_split_w) {
        WjWorker* nw = (WjWorker*)calloc(1, sizeof *nw);
        spu_context* ctx = (spu_context*)malloc(sizeof(spu_context));
        if (!nw || !ctx) { free(nw); free(ctx); return; }
        spu_context_init(ctx, 0);
        ctx->image_id = w->ctx->image_id;
        nw->ctx = ctx;
        t_split_w = nw;
    }
    WjRun r[4]; memset(r, 0, sizeof r);
    static const uint32_t num[4] = { 5, 5, 2, 5 };
    int ok = 1;
    for (int i = 0; i < 4 && ok; i++) ok = wj_sandbox(desc_ea, desc_bytes, num[i], spurs_ea, list_ea, &r[i]);
    if (!ok) _InterlockedIncrement64(&s_n[m][5]);
    else {
        _InterlockedIncrement64(&s_n[m][0]);
        if (!wj_run_same_eas(&r[1], &r[3])) _InterlockedIncrement64(&s_n[m][2]);
        else if (!wj_run_same_eas(&r[1], &r[2])) {
            const LONG64 k = _InterlockedIncrement64(&s_n[m][1]);
            if (k <= 4) fprintf(stderr, "[numchk] SPU NUMBER MATTERS: module %s %08X descriptor 0x%08X: other addresses as SPU 2 (writes %u / %u, reads %u / %u)\n",
                                wwsjob_module_label(sig), sig, desc_ea, r[1].n, r[2].n, r[1].rn, r[2].rn);
        }
        if (!wj_run_same(&r[1], &r[3])) _InterlockedIncrement64(&s_n[m][4]);
        else if (!wj_run_same(&r[1], &r[2])) _InterlockedIncrement64(&s_n[m][3]);
    }
    for (int i = 0; i < 4; i++) wj_run_free(&r[i]);
    static volatile LONG64 s_next;
    LARGE_INTEGER f, q; QueryPerformanceFrequency(&f); QueryPerformanceCounter(&q);
    const LONG64 next = s_next;
    if (next && q.QuadPart < next) return;
    if (_InterlockedCompareExchange64(&s_next, q.QuadPart + 10 * f.QuadPart, next) != next || !next) return;
    char line[1400]; int o = snprintf(line, sizeof line, "[numchk] so far, by module: checked / other addresses, addresses differ anyway / other bytes, bytes differ anyway / could not run:");
    for (int i = 0; i < 16 && o < 1300; i++) if (s_sig[i])
        o += snprintf(line + o, sizeof line - o, " %s %lld / %lld, %lld / %lld, %lld / %lld;", wwsjob_module_label(s_sig[i]), (long long)s_n[i][0], (long long)s_n[i][1], (long long)s_n[i][2], (long long)s_n[i][3], (long long)s_n[i][4], (long long)s_n[i][5]);
    fprintf(stderr, "%s\n", line);
}
static void wj_splitchk(WjWorker* w, uint32_t desc_ea, uint32_t desc_bytes, uint32_t spu_num, uint32_t spurs_ea, uint32_t list_ea)
{
    static int s_on = -1;
    if (s_on < 0) { const char* e = getenv("WWSJOB_SPLITCHK"); s_on = e ? atoi(e) : 0; if (s_on) fprintf(stderr, "[splitchk] on (mode %d)\n", s_on); }
    if (!s_on || !vm_base || spu_ls_read32(w->ctx, WJ_MODULE_LSA) != WJ_SPLIT_SIG) return;
    static SPU_THREAD_LOCAL uint32_t t_rng;
    static SPU_THREAD_LOCAL uint32_t t_recs[WJ_SPLIT_MAXREC];
    const uint32_t pea = desc_ea + w->params_off, head = be32(pea);
    uint32_t n = 0;
    for (uint32_t r = head; r && n < WJ_SPLIT_MAXREC; r = be32(r + WJ_SPLIT_LINK)) {
        if (r < 0x10000u || r >= 0xF0000000u || (r & 3)) { _InterlockedIncrement64(&s_sc_fail); return; }
        t_recs[n++] = r;
    }
    if (_InterlockedIncrement(&s_sc_shown) <= 6)
        fprintf(stderr, "[splitchk] job descriptor 0x%08X (%u bytes, parameters at +0x%X), first record 0x%08X, %u records in the chain\n",
                desc_ea, desc_bytes, (unsigned)w->params_off, head, n);
    if (n < 2) { _InterlockedIncrement64(&s_sc_single); wj_splitchk_report(); return; }
    if (n == WJ_SPLIT_MAXREC) { _InterlockedIncrement64(&s_sc_fail); return; }
    if (!t_split_w) {
        WjWorker* nw = (WjWorker*)calloc(1, sizeof *nw);
        spu_context* ctx = (spu_context*)malloc(sizeof(spu_context));
        if (!nw || !ctx) { free(nw); free(ctx); return; }
        spu_context_init(ctx, 0);
        ctx->image_id = w->ctx->image_id;
        nw->ctx = ctx;
        t_split_w = nw;
        t_rng = 0x9E3779B9u ^ (uint32_t)(uintptr_t)nw;
    }
    /* cut points: pieces 2..4, the first record of piece j is t_recs[cut[j]] */
    uint32_t cut[WJ_SPLIT_MAXPC + 1], np = 1; cut[0] = 0;
    static int s_size = -1;
    if (s_size < 0) { const char* e = getenv("WWSJOB_SPLITCHK_SIZE"); s_size = e && atoi(e) > 0 ? atoi(e) : 0; if (s_size) fprintf(stderr, "[splitchk] cutting as HS_ANIM_SPLIT=%d does\n", s_size); }
    if (s_size) {
        np = (n + (uint32_t)s_size - 1) / (uint32_t)s_size; if (np > WJ_SPLIT_MAXPC) np = WJ_SPLIT_MAXPC;
        if (np < 2) { _InterlockedIncrement64(&s_sc_single); wj_splitchk_report(); return; }
        const uint32_t base = n / np, extra = n % np;
        for (uint32_t j = 1; j <= np; j++) cut[j] = cut[j - 1] + base + (j - 1 < extra ? 1 : 0);
    } else {
        t_rng ^= t_rng << 13; t_rng ^= t_rng >> 17; t_rng ^= t_rng << 5;
        uint32_t want = 2 + t_rng % 3; if (want > n) want = n;
        while (np < want) {
            t_rng ^= t_rng << 13; t_rng ^= t_rng >> 17; t_rng ^= t_rng << 5;
            const uint32_t c = 1 + t_rng % (n - 1);
            uint32_t k = 0; while (k < np && cut[k] != c) k++;
            if (k < np) { want--; continue; }
            uint32_t pos = np; while (pos > 1 && cut[pos - 1] > c) { cut[pos] = cut[pos - 1]; pos--; }
            cut[pos] = c; np++;
        }
    }
    WjRun whole, part[WJ_SPLIT_MAXPC]; memset(part, 0, sizeof part);
    if (!wj_sandbox(desc_ea, desc_bytes, spu_num, spurs_ea, list_ea, &whole)) { wj_run_free(&whole); _InterlockedIncrement64(&s_sc_fail); return; }
    /* main memory at the whole job's write ranges, to see whether anything moves it during the pieces */
    uint64_t wbytes = 0; for (uint32_t i = 0; i < whole.n; i++) wbytes += whole.v[i].size;
    uint8_t* before = (uint8_t*)malloc(wbytes ? wbytes : 1);
    if (before) { uint64_t o = 0; for (uint32_t i = 0; i < whole.n; i++) { memcpy(before + o, vm_base + whole.v[i].ea, whole.v[i].size); o += whole.v[i].size; } }
    int ok = 1;
    for (uint32_t j = 0; j < np && ok; j++) {
        const uint32_t first = t_recs[cut[j]], last = t_recs[(j + 1 < np ? cut[j + 1] : n) - 1];
        uint8_t save_h[8], save_p[16];
        const uint32_t old_link = be32(last + WJ_SPLIT_LINK);
        sc_put32(last + WJ_SPLIT_LINK, 0);
        sc_put32(pea, first);
        if (j) {
            memcpy(save_h, vm_base + first + 0x160, 8); memcpy(save_p, vm_base + first + 0x170, 16);
            put_be16(first + 0x160, 1); sc_put32(first + 0x164, 0x00010001u);
            sc_put32(first + 0x170, first); memset(vm_base + first + 0x174, 0, 12);
        }
        ok = wj_sandbox(desc_ea, desc_bytes, spu_num, spurs_ea, list_ea, &part[j]);
        if (j) { memcpy(vm_base + first + 0x160, save_h, 8); memcpy(vm_base + first + 0x170, save_p, 16); }
        sc_put32(pea, head);
        sc_put32(last + WJ_SPLIT_LINK, old_link);
    }
    if (!ok) _InterlockedIncrement64(&s_sc_fail);
    else {
        /* 1. the same writes in the same order? */
        uint32_t total = 0; for (uint32_t j = 0; j < np; j++) total += part[j].n;
        int same = total == whole.n; uint32_t at_i = 0;
        if (same) {
            uint32_t i = 0;
            for (uint32_t j = 0; j < np && same; j++)
                for (uint32_t k = 0; k < part[j].n; k++, i++) {
                    const WjCap* a = &whole.v[i]; const WjCap* b = &part[j].v[k];
                    if (a->ea != b->ea || a->size != b->size || a->src != b->src || memcmp(a->data, b->data, a->size)) { same = 0; at_i = i; break; }
                }
        }
        if (same) _InterlockedIncrement64(&s_sc_seq_same);
        else {
            _InterlockedIncrement64(&s_sc_seq_diff);
            /* 2. then: the same memory left behind? */
            WjCap* all = (WjCap*)malloc((total ? total : 1) * sizeof *all); uint32_t o = 0;
            for (uint32_t j = 0; all && j < np; j++) { memcpy(all + o, part[j].v, part[j].n * sizeof *all); o += part[j].n; }
            WjImg ia = {0}, ib = {0}; uint32_t at = 0;
            const int built = all && img_build(&ia, whole.v, whole.n) && img_build(&ib, all, total);
            const int eq = built && img_equal(&ia, &ib, &at);
            if (!eq) _InterlockedIncrement64(&s_sc_img_diff);
            static volatile LONG s_rep;
            if (_InterlockedIncrement(&s_rep) <= 16) {
                char cuts[64]; int cn = 0; cuts[0] = 0; for (uint32_t j = 1; j < np && cn < 56; j++) cn += snprintf(cuts + cn, sizeof cuts - cn, " %u", cut[j]);
                fprintf(stderr, "[splitchk] DIFFERENT ORDER OR BYTES: first record 0x%08X, %u records, cut before%s: whole %u writes, pieces %u; first difference at write %u "
                        "(whole EA 0x%08X size 0x%X); memory left behind %s", head, n, cuts, whole.n, total, at_i,
                        at_i < whole.n ? whole.v[at_i].ea : 0u, at_i < whole.n ? whole.v[at_i].size : 0u, eq ? "the same\n" : "DIFFERS");
                if (!eq) {
                    const WjPg* p = ia.t ? img_page(&ia, at >> 12, 0) : NULL; const WjPg* q2 = ib.t ? img_page(&ib, at >> 12, 0) : NULL;
                    fprintf(stderr, " at EA 0x%08X (whole %s %02X, pieces %s %02X)\n", at, p && p->m[at & 4095] ? "wrote" : "did not write", p ? p->d[at & 4095] : 0,
                            q2 && q2->m[at & 4095] ? "wrote" : "did not write", q2 ? q2->d[at & 4095] : 0);
                }
            }
            img_free(&ia); img_free(&ib); free(all);
        }
        /* 3. pieces that would run side by side must not meet: writes against the other pieces' writes and reads */
        WjRd* wv[WJ_SPLIT_MAXPC]; uint32_t wn[WJ_SPLIT_MAXPC]; uint32_t rn[WJ_SPLIT_MAXPC];
        for (uint32_t j = 0; j < np; j++) { wv[j] = iv_of_writes(&part[j], &wn[j]); rn[j] = iv_merge(part[j].r, part[j].rn); }
        uint64_t ww = 0, rw = 0; uint32_t ww_at = 0, rw_at = 0; uint32_t ww_pair = 0, rw_pair = 0;
        for (uint32_t a = 0; a < np; a++)
            for (uint32_t b = 0; b < np; b++) {
                if (a == b || !wv[a]) continue;
                uint32_t at = 0;
                if (a < b && wv[b]) { const uint64_t x = iv_isect(wv[a], wn[a], wv[b], wn[b], &at); if (x && !ww) { ww_at = at; ww_pair = a << 8 | b; } ww += x; }
                { const uint64_t x = iv_isect(wv[a], wn[a], part[b].r, rn[b], &at); if (x && !rw) { rw_at = at; rw_pair = a << 8 | b; } rw += x; }
            }
        if (ww) _InterlockedIncrement64(&s_sc_ww);
        if (rw) _InterlockedIncrement64(&s_sc_rw);
        if (ww || rw) {
            static volatile LONG s_rep2;
            if (_InterlockedIncrement(&s_rep2) <= 16)
                fprintf(stderr, "[splitchk] PIECES MEET: first record 0x%08X, %u records, %u pieces: write/write %llu bytes (first EA 0x%08X, pieces %u and %u), "
                        "write/read %llu bytes (first EA 0x%08X, piece %u writes, piece %u reads)\n", head, n, np,
                        (unsigned long long)ww, ww_at, ww_pair >> 8, ww_pair & 255, (unsigned long long)rw, rw_at, rw_pair >> 8, rw_pair & 255);
        }
        for (uint32_t j = 0; j < np; j++) free(wv[j]);
        /* 4. did main memory move under the check? */
        if (before) {
            uint64_t o = 0; int moved = 0;
            for (uint32_t i = 0; i < whole.n && !moved; i++) { if (memcmp(before + o, vm_base + whole.v[i].ea, whole.v[i].size)) moved = 1; o += whole.v[i].size; }
            if (moved) _InterlockedIncrement64(&s_sc_moved);
        }
        _InterlockedIncrement64(&s_sc_jobs);
        _InterlockedExchangeAdd64(&s_sc_recs, n); _InterlockedExchangeAdd64(&s_sc_pieces, np);
        _InterlockedExchangeAdd64(&s_sc_writes, whole.n); _InterlockedExchangeAdd64(&s_sc_bytes, (LONG64)wbytes);
        _InterlockedExchangeAdd64(&s_sc_ticks, whole.ticks);
        _InterlockedIncrement64(&s_sc_hist[n < 4 ? 0 : n < 8 ? 1 : n < 16 ? 2 : n < 32 ? 3 : n < 64 ? 4 : n < 128 ? 5 : 6]);
        { LARGE_INTEGER f; QueryPerformanceFrequency(&f); const double ms = whole.ticks * 1e3 / (double)f.QuadPart;
          _InterlockedIncrement64(&s_sc_ms[ms < 1 ? 0 : ms < 2 ? 1 : ms < 4 ? 2 : ms < 8 ? 3 : 4]); }
    }
    free(before);
    wj_run_free(&whole);
    for (uint32_t j = 0; j < np; j++) wj_run_free(&part[j]);
    wj_splitchk_report();
}

/* WWSJOB_DMALOG=<n>: the first n MFC commands issued by lifted manager contexts
 * (policy_mode) while a job list is active, with the pipeline slot, plus each
 * job entry with its descriptor. Shows where the manager really puts each load. */
static volatile long s_dmalog_n;
static long dmalog_limit(void)
{
    static long v = -1;
    if (v < 0) { const char* e = getenv("WWSJOB_DMALOG"); v = e ? atol(e) : 0; }
    return v;
}
void wwsjob_dmalog_cmd(spu_context* ctx, uint32_t cmd)
{
    if (!ctx->policy_mode || !dmalog_limit()) return;
    if ((ctx->pc & SPU_LS_MASK) >= 0x4000) return;        /* the manager's own DMA only */
    if (_InterlockedIncrement(&s_dmalog_n) > dmalog_limit()) return;
    char b[1024]; int n = 0;
    n += snprintf(b + n, sizeof b - n, "[dmalog] ctx %p pc 0x%05X cmd 0x%02X lsa 0x%05X ea 0x%08X size 0x%X tag %u runslot %u loadslot %u",
            (void*)ctx, ctx->pc & SPU_LS_MASK, cmd & 0xFF, ctx->mfc_lsa & SPU_LS_MASK, ctx->mfc_eal, ctx->mfc_size,
            ctx->mfc_tag, spu_ls_read32(ctx, 0x12E0), spu_ls_read32(ctx, 0x12D0));
    if ((cmd & 0xF4) == 0x44)   /* list: elements at LS eal */
        for (uint32_t o = 0; o + 8 <= ctx->mfc_size && o < 0x80; o += 8)
            n += snprintf(b + n, sizeof b - n, " [%X @%08X]", spu_ls_read32(ctx, (ctx->mfc_eal & SPU_LS_MASK) + o),
                          spu_ls_read32(ctx, (ctx->mfc_eal & SPU_LS_MASK) + o + 4));
    snprintf(b + n, sizeof b - n, "\n");
    fputs(b, stderr);
}
void wwsjob_dmalog_entry(spu_context* pm)
{
    if (!dmalog_limit() || s_dmalog_n > dmalog_limit()) return;
    uint32_t list_ea, k;
    if (!pm_running_job(pm, &list_ea, &k)) return;
    const uint32_t slot = list_ea + 0x20 + 8 * k;
    const uint32_t desc_ea = be32(slot + 4), desc_bytes = be16(slot);
    char b[1024]; int n = 0;
    n += snprintf(b + n, sizeof b - n, "[dmalog] ctx %p ENTER job %u module %s %08X desc 0x%08X:", (void*)pm, k, wwsjob_module_label(spu_ls_read32(pm, WJ_MODULE_LSA)), spu_ls_read32(pm, WJ_MODULE_LSA), desc_ea);
    for (uint32_t o = 0; o < desc_bytes && o < 0xA0; o += 8)
        n += snprintf(b + n, sizeof b - n, " %08X:%08X", be32(desc_ea + o), be32(desc_ea + o + 4));
    snprintf(b + n, sizeof b - n, "\n");
    fputs(b, stderr);
}
