/*
 * ps3recomp - PPU <-> SPU lock-line coherence
 *
 * See spu_coherency.h for what this is for. The state here is deliberately
 * plain: a bit per 128-byte line, a small table of the SPU contexts that have
 * ever reserved one, and the lock-line spinlock. Everything that WRITES it runs
 * with the lock-line lock held (the SPU's GETLLAR, the PPU's coherent store),
 * so the read-modify-write on a shared bitmap byte is serialized. Only
 * spu_coh_is_reserved reads without the lock, which is the entire point: it is
 * on every PPU store. The one other unlocked path is a GETLLAR that re-reserves
 * a marked line (spu_coh_reserve_fast); its ordering argument is there.
 */

#include <stdlib.h>
#include "../platform/freeze_watch.h"   /* ps3_rep */
#include <string.h>
#include "spu_coherency.h"
#include "spu_coh_bitmap.h"
#include "spu_coh_pages.h"
#include "../memory/vm_swatch.h"
#include "../memory/vm_watch_hooks.h"

#include <stdint.h>
#include <stdio.h>
#include "ps3emu/log_first.h"

#ifdef __cplusplus
extern "C" {
#endif

/* ===========================================================================
 * The lock-line lock
 *
 * Moved here from spu_channels.c, where it was a file-static and so could
 * serialize SPU against SPU but not SPU against PPU -- which left the PPU free
 * to write a line in the middle of a PUTLLC's compare-and-commit. Same
 * exclusion semantics, now shared. MSVC uses a bounded polite spin loop;
 * POSIX spins briefly and then parks on a mutex (see below).
 * ===========================================================================*/
#if defined(_MSC_VER) || defined(__MINGW32__)   /* llvm-mingw: the same polite spin as the gold (clang-cl) build */
#include <intrin.h>
#include <windows.h>   /* SwitchToThread */
static volatile long g_lockline = 0;
/* Test-and-test-and-set: spin on a plain read (no cache-line ping-pong) with a
 * pause, and yield after a long wait. The bare exchange loop let GH3's four
 * idle job-policy pollers saturate the line and delay every other SPU atomic
 * -- FMOD's mixer task among them, 25-40 ms at a time. */
/* After ~1 ms of spinning (six rounds of 4096 pauses) the waiter sleeps instead.
 * SwitchToThread only hands the core to a thread queued on this same processor,
 * and Sleep(0) only to one of equal or higher priority -- neither reaches a
 * lower-priority holder that is waiting for a core. With every core busy, waiters
 * above the holder's priority could keep it off the CPU for tens of milliseconds.
 * A normal wait is far under a microsecond and never gets here.
 * SPU_LOCKLINE_SLEEP=0 keeps the plain spin. */
void spu_lockline_lock(void)
{
    static int s_sleep = -1;
    unsigned spins = 0, rounds = 0;
    while (_InterlockedExchange(&g_lockline, 1)) {
        if (s_sleep < 0) { const char* e = getenv("SPU_LOCKLINE_SLEEP"); s_sleep = !(e && e[0] == '0'); }
        do {
            _mm_pause();
            if (++spins >= 4096) {
                spins = 0;
                if (rounds++ < 6 || !s_sleep) SwitchToThread(); else Sleep(1);
            }
        } while (g_lockline);
    }
}
void spu_lockline_unlock(void) { _InterlockedExchange(&g_lockline, 0); }
#elif defined(_WIN32)
/* Non-MSVC Windows keeps the plain spin, without a pthread dependency. */
#include <stdatomic.h>
static atomic_flag g_lockline = ATOMIC_FLAG_INIT;
void spu_lockline_lock(void)   { while (atomic_flag_test_and_set_explicit(&g_lockline, memory_order_acquire)) { } }
void spu_lockline_unlock(void) { atomic_flag_clear_explicit(&g_lockline, memory_order_release); }
#else
#include <pthread.h>
#include <time.h>
/* Every SPU reservation and every PPU coherent store takes this one lock, so
 * it is acquired very often and held very briefly (a line copy and a short
 * list walk). But its owner is an ordinary host thread: with more guest
 * threads than cores it can be preempted while holding the lock, and a bare
 * test-and-set loop then keeps every waiter spinning on a full core -- the
 * cores the owner needs to run again -- for the rest of its time slice.
 *
 * So: retry for up to 20 us, with exponentially spaced attempts so the
 * waiters do not keep pulling the lock's cache line away from its owner, and
 * then park on the mutex. A running owner releases well inside the spin; a
 * preempted one no longer costs the waiters their cores. The mutex keeps the
 * same non-recursive exclusion and acquire/release publication. */
static pthread_mutex_t g_lockline = PTHREAD_MUTEX_INITIALIZER;
static inline uint64_t spu_lockline_now_ns(void)
{
#if defined(__APPLE__)
    return clock_gettime_nsec_np(CLOCK_UPTIME_RAW);
#else
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint64_t)ts.tv_sec * 1000000000u + (uint64_t)ts.tv_nsec;
#endif
}
static inline void spu_lockline_relax(void)
{
#if defined(__aarch64__)
    __asm__ __volatile__("yield");
#elif defined(__x86_64__) || defined(__i386__)
    __builtin_ia32_pause();
#endif
}
void spu_lockline_lock(void)
{
    if (!pthread_mutex_trylock(&g_lockline)) return;
    const uint64_t give_up = spu_lockline_now_ns() + 20000u;
    for (unsigned backoff = 16;; backoff = backoff < 1024u ? backoff * 2u : backoff) {
        for (unsigned i = 0; i < backoff; ++i) spu_lockline_relax();
        if (!pthread_mutex_trylock(&g_lockline)) return;
        if (spu_lockline_now_ns() >= give_up) break;
    }
    if (pthread_mutex_lock(&g_lockline)) abort();
}
void spu_lockline_unlock(void) { if (pthread_mutex_unlock(&g_lockline)) abort(); }
#endif

/* ===========================================================================
 * The reserved-line bitmap
 *
 * One bit per 128-byte line over the whole 32-bit guest address space: 4 MiB of
 * zero-initialized BSS, of which only the pages around addresses an SPU has
 * actually reserved are ever touched. The reference implementation scopes its
 * bitmap to the one window a single title's SPURS structures live in; this
 * runtime hands out guest memory from several disjoint regions (the ELF image,
 * the sys_memory window at 0x40000000, the raw-SPU local-store windows), and a
 * line outside a hardcoded window would be silently non-coherent, which is the
 * failure this whole file exists to remove.
 * ===========================================================================*/
#define SPU_COH_LINES       (1u << (32 - SPU_COH_LINE_SHIFT))   /* 2^25 lines */
#define SPU_COH_BITMAP_SZ   (SPU_COH_LINES / 8)                 /* 4 MiB */

static unsigned char s_coh_bitmap[SPU_COH_BITMAP_SZ];
/* The lines an SPU has reserved, a subset of s_coh_bitmap and like it never
 * cleared. The software write watch (vm_swatch.h, below) also marks lines in
 * s_coh_bitmap and takes its marks off again; it may only clear a bit that is
 * not set here. Written under the lock-line lock, as s_coh_bitmap is. */
static unsigned char s_spu_bitmap[SPU_COH_BITMAP_SZ];
static inline int spu_coh_spu_marked(uint32_t ea)
{
    const uint32_t line = ea >> SPU_COH_LINE_SHIFT;
    return (__atomic_load_n(&s_spu_bitmap[line >> 3], __ATOMIC_RELAXED) >> (line & 7)) & 1;
}
static void spu_coh_swatch_store(uint32_t ea);

/* g_spu_coh_bits (spu_coh_bitmap.h) stays NULL until the first GETLLAR
 * anywhere. That keeps the PPU fast path off the bitmap entirely for a title
 * that runs no SPU code, and keeps every existing test that stores through
 * vm_write* paying one compare against a hot global. Written under the lock;
 * read unlocked, where a stale NULL costs at most one missed event on the very
 * first reservation of the run. */

/* Every live virtual context may retain a reservation between scheduling
 * quanta; physical SPU count is not a bound on this set. All access is under
 * the lock-line lock. Entries are removed before their context's lifetime ends.
 *
 * A contiguous array, not a linked list: every notifier walks all of it with
 * the line held, and a list's scattered nodes were a cache miss per holder on
 * top of the one on each holder's resv_valid, which the walk now prefetches a
 * few entries ahead. */
static spu_context** s_coh_ctxs;
static unsigned s_coh_n, s_coh_cap;
#define SPU_COH_PREFETCH 4
static inline void spu_coh_prefetch_holder(unsigned i)
{
    if (i < s_coh_n) __builtin_prefetch(&s_coh_ctxs[i]->resv_valid);
}
static spu_coh_watch* s_coh_watches;

unsigned long g_spu_lr_raise = 0;
unsigned long g_spu_coh_notes;   /* write notices so far (lock-line lock held) */

/* ===========================================================================
 * Live holder counts (PS3RECOMP_SPU_LIVE_HOLDERS=1, default off)
 *
 * Marks are sticky, so once any SPU has reserved a line every later write to
 * it -- PPU stores and store-conditionals, MFC puts, PUTLLC commits -- walks
 * every registered context under the lock-line lock to raise lost-reservation
 * events, although usually no SPU holds that line any more.
 *
 * On, each context counts itself in s_coh_live for the line of its GETLLAR,
 * before it reads the line, and stays counted until its reservation ends on
 * its own thread (PUTLLC either way, PUTLLUC, a GETLLAR of another line,
 * unregister). A reservation that another agent takes away stays counted until
 * then, so a line's count is never below the number of contexts holding it. A
 * notify that finds the count at zero does everything else as before -- the
 * PPU reservation break, the watch wakes -- and skips only the holder walk.
 * The lock-line lock is still taken by every such write: host code relies on
 * it to make read-modify-writes of these lines atomic against guest stores.
 *
 * Why skipping is safe. A GETLLAR on the lock-free path (spu_coh_reserve_fast)
 * raises the count, then issues the seq_cst fence that already separates
 * publishing its reservation from copying the line. A notify runs after the
 * write and spu_coh_writer_fence(), and only then reads the count. That is the
 * same store-buffering shape as the reservation itself: of the two seq_cst
 * fences one comes first, so either the notify's read sees the increment (and
 * walks), or the GETLLAR's copy already holds the write. A count only drops on
 * the owner's thread after its reservation was consumed, and each decrement
 * follows that context's own increment in the counter's modification order,
 * so a notify that reads the counter after an increment never sees it at zero
 * while that reservation is live. The locked GETLLAR (spu_coh_reserve) counts
 * under the lock-line lock that every notifier holds, so it needs nothing
 * more. Lines share counters (a hashed table), which only keeps the walk.
 * ===========================================================================*/
#define SPU_COH_LIVE_SLOTS 65536u
static uint32_t s_coh_live[SPU_COH_LIVE_SLOTS];
static int s_coh_live_on = -1;
unsigned long g_spu_coh_live_skips;

int spu_coh_live_enabled(void)
{
    int on = __atomic_load_n(&s_coh_live_on, __ATOMIC_RELAXED);
    if (__builtin_expect(on < 0, 0)) {
        const char* e = getenv("PS3RECOMP_SPU_LIVE_HOLDERS");
        on = e && (e[0] == '1' || e[0] == '2') && !e[1] ? e[0] - '0' : 0;
        __atomic_store_n(&s_coh_live_on, on, __ATOMIC_RELAXED);
        if (on) { fprintf(stderr, "[spu-coh] live reservation holder counts on\n"); fflush(stderr); }
    }
    return on;
}

static inline uint32_t* spu_coh_live_slot(uint32_t ea)
{
    return &s_coh_live[(ea >> SPU_COH_LINE_SHIFT) & (SPU_COH_LIVE_SLOTS - 1u)];
}

void spu_coh_live_end(spu_context* c)
{
    if (!c || !c->coh_live_counted) return;
    c->coh_live_counted = 0;
    __atomic_fetch_sub(spu_coh_live_slot(c->coh_live_line), 1u, __ATOMIC_RELEASE);
}

/* Owner thread, at a GETLLAR, before the line is read. */
static void spu_coh_live_begin(spu_context* c, uint32_t ea)
{
    if (!c || spu_coh_live_enabled() <= 0) return;
    const uint32_t line = ea & ~127u;
    if (c->coh_live_counted && c->coh_live_line == line) return;
    spu_coh_live_end(c);
    __atomic_fetch_add(spu_coh_live_slot(line), 1u, __ATOMIC_SEQ_CST);
    c->coh_live_line = line;
    c->coh_live_counted = 1;
}
/* The same without the lock-line lock (spu_coh_reserve_fast): the old line's count is handed back and taken off only once the
 * reservation has moved. Taken off first, a notifier could find the old line's count at zero while this context still showed as
 * holding it (seen by the =2 check: 2 in 16 million). */
static uint32_t* spu_coh_live_move(spu_context* c, uint32_t ea)
{
    if (!c || spu_coh_live_enabled() <= 0) return NULL;
    const uint32_t line = ea & ~127u;
    if (c->coh_live_counted && c->coh_live_line == line) return NULL;
    uint32_t* const old = c->coh_live_counted ? spu_coh_live_slot(c->coh_live_line) : NULL;
    __atomic_fetch_add(spu_coh_live_slot(line), 1u, __ATOMIC_SEQ_CST);
    c->coh_live_line = line;
    c->coh_live_counted = 1;
    return old;
}

/* PS3RECOMP_SPU_LIVE_HOLDERS_AB=<secs> (with =1): the counts run all the time, the skip in turns ("[live-holders] on|off"). =2: walks
 * anyway and counts skips that would have missed a holder (must stay 0). */
static int s_live_ab = -1, s_live_turn = 1; static unsigned long long s_live_next; unsigned long g_spu_coh_live_would, g_spu_coh_live_wrong;
static __attribute__((noinline)) int spu_coh_live_turn(void)      /* lock-line lock held */
{
    extern unsigned long long ps3_qpc_us(void);
    if (s_live_ab < 0) { const char* e = getenv("PS3RECOMP_SPU_LIVE_HOLDERS_AB"); s_live_ab = e && atoi(e) > 0 ? atoi(e) : 0; }
    if (!s_live_ab) return 1;
    static unsigned tick; if (tick++ & 63u) return s_live_turn;
    const unsigned long long t = ps3_qpc_us();
    if (!s_live_next) s_live_next = t;
    if (t >= s_live_next) { s_live_next = t + (unsigned long long)s_live_ab * 1000000ull; s_live_turn = !s_live_turn; fprintf(stderr, "[live-holders] %s\n", s_live_turn ? "on" : "off"); }
    return s_live_turn;
}

/* After the writer's fence: may this notify skip the holder walk? */
static inline int spu_coh_live_idle(uint32_t line)
{
    if (spu_coh_live_enabled() <= 0) return 0;
    if (s_live_ab && !spu_coh_live_turn()) return 0;
    if (__atomic_load_n(spu_coh_live_slot(line), __ATOMIC_RELAXED) != 0) return 0;
    if (s_coh_live_on == 2) {
        g_spu_coh_live_would++;
        for (unsigned i = 0; i < s_coh_n; i++) if (s_coh_ctxs[i] && __atomic_load_n(&s_coh_ctxs[i]->resv_valid, __ATOMIC_RELAXED) && (__atomic_load_n(&s_coh_ctxs[i]->resv_ea, __ATOMIC_RELAXED) & ~127u) == line
            && __atomic_load_n(spu_coh_live_slot(line), __ATOMIC_SEQ_CST) == 0
            && __atomic_load_n(&s_coh_ctxs[i]->resv_valid, __ATOMIC_ACQUIRE) && (__atomic_load_n(&s_coh_ctxs[i]->resv_ea, __ATOMIC_ACQUIRE) & ~127u) == line) g_spu_coh_live_wrong++;   /* and still held: not one that ended between the two reads */
        if (!(g_spu_coh_live_would & 0x3FFFFu)) fprintf(stderr, "[live-holders] check: %lu walks could be skipped of %lu notices, WRONG %lu\n", g_spu_coh_live_would, g_spu_coh_notes, g_spu_coh_live_wrong);
        return 0;
    }
    __atomic_fetch_add(&g_spu_coh_live_skips, 1ul, __ATOMIC_RELAXED);
    return 1;
}

void spu_coh_reserve(spu_context* ctx, uint32_t ea)
{
    /* Read before writing. The kernel reserves the same few lines over and
     * over, and a store of the same value still takes the cache line away
     * from every other core: each PPU store then missed on the pointer and on
     * the bitmap byte. */
    uint32_t line = ea >> SPU_COH_LINE_SHIFT;
    const unsigned char bit = (unsigned char)(1u << (line & 7));
    spu_coh_pages_mark(ea);   /* the page byte first: a store that sees the bit sees the byte */
    if (!(s_spu_bitmap[line >> 3] & bit))       /* the SPU's own mark first: see spu_coh_reserve_fast */
        __atomic_fetch_or(&s_spu_bitmap[line >> 3], bit, __ATOMIC_SEQ_CST);
    if (!(s_coh_bitmap[line >> 3] & bit))       /* a full fence: the mark is out before the caller copies the line (see stwcx_value_late_mark) */
        __atomic_fetch_or(&s_coh_bitmap[line >> 3], bit, __ATOMIC_SEQ_CST);
    if (!g_spu_coh_bits)
        g_spu_coh_bits = s_coh_bitmap;

    if (!ctx) return;
    spu_coh_live_begin(ctx, ea);   /* counted before the caller reads the line */
    for (unsigned i = 0; i < s_coh_n; i++)
        if (s_coh_ctxs[i] == ctx) { __atomic_store_n(&ctx->coh_listed, 1, __ATOMIC_RELAXED); return; }
    if (s_coh_n == s_coh_cap) {
        unsigned cap = s_coh_cap ? s_coh_cap * 2u : 64u;
        spu_context** grown = (spu_context**)realloc(s_coh_ctxs, cap * sizeof(*grown));
        if (!grown) {
            fprintf(stderr, "[spu-coh] cannot register reservation holder %p\n", (void*)ctx);
            fflush(stderr);
            abort(); /* A missed holder loses invalidation events, including ABA. */
        }
        s_coh_ctxs = grown;
        s_coh_cap = cap;
    }
    s_coh_ctxs[s_coh_n++] = ctx;
    __atomic_store_n(&ctx->coh_listed, 1, __ATOMIC_RELAXED);
}

void spu_coh_watch_add(spu_coh_watch* watch, uint32_t ea,
                       void (*wake)(void*), void* opaque)
{
    /* Arming the existing bitmap makes PPU stores/CAS and MFC writes use
     * the same serialized commit/notify path as SPU reservations. */
    spu_coh_reserve(NULL, ea);
    watch->line = ea & ~127u;
    watch->wake = wake;
    watch->opaque = opaque;
    watch->next = s_coh_watches;
    s_coh_watches = watch;
}

void spu_coh_watch_remove(spu_coh_watch* watch)
{
    for (spu_coh_watch** link = &s_coh_watches; *link; link = &(*link)->next) {
        if (*link != watch) continue;
        *link = watch->next;
        watch->next = NULL;
        return;
    }
}

static void spu_coh_wake_watches(uint32_t line)
{
    for (spu_coh_watch* w = s_coh_watches; w; w = w->next)
        if (w->line == line) w->wake(w->opaque);
}

/* Drop a context from the reserving set.
 *
 * There was no way to do this, and the contexts that most need it are
 * TRANSIENT: spu_run_lifted_job_abi runs each job on a STACK-LOCAL
 * spu_context, which registered itself here on its first reservation and then
 * returned. The entry outlived the object, so spu_coh_notify_write walked a
 * dangling pointer -- reading resv_valid, writing event_status and calling
 * spu_ch_wake on reclaimed stack. Undefined behaviour, and observable: Guitar
 * Hero III showed THREE live-looking contexts for one dispatch, stealing each
 * other`s reservations, with every PUTLLC failing "no reservation". */
void spu_coh_unregister(spu_context* ctx)
{
    if (!ctx) return;
    /* Under the lock-line lock, which every walker of s_coh_ctxs holds: a
     * notifier that loaded this pointer just before removal would
     * otherwise go on dereferencing it after the job returned and its stack
     * (or its whole async thread) was gone. GH3 at -O2 crashed that way in
     * spu_coh_notify_write, reading a freed thread stack. */
    spu_lockline_lock();
    for (unsigned i = 0; i < s_coh_n; i++) {
        if (s_coh_ctxs[i] != ctx) continue;
        s_coh_ctxs[i] = s_coh_ctxs[--s_coh_n];   /* order does not matter */
        break;
    }
    __atomic_store_n(&ctx->coh_listed, 0, __ATOMIC_RELAXED);
    spu_coh_live_end(ctx);
    spu_lockline_unlock();
#if !defined(_WIN32)
    /* The context's channel-wait lock and condition variable (ch_wait_lock /
     * ch_wait_cv, the Win32 SRWLOCK / CONDITION_VARIABLE slots) are materialised
     * lazily by the POSIX shim on the first spu_ch_wake: a heap pthread rwlock, and
     * a heap mutex + cond. Nothing freed them, and a job context is transient (a
     * stack local per SPURS task / job), so every Havok task leaked three thread-
     * library objects -- ~50,000 tasks into a 1-1 fight the PS5's fixed
     * ScePthread pool ran dry ("Internal Memory is running out") and the game froze
     * or crashed (flights 59-62; flight 62's census: cond/rwlock/mutex 51,727 each
     * from spu_ch_wake, never destroyed). The context is done here; a later use
     * (a reused slot) materialises fresh ones. */
    {
        pthread_rwlock_t* l = (pthread_rwlock_t*)__atomic_exchange_n(&ctx->ch_wait_lock, NULL, __ATOMIC_ACQ_REL);
        if (l) { pthread_rwlock_destroy(l); free(l); }
        struct { pthread_mutex_t m; pthread_cond_t c; unsigned gen; }* cv =   /* win32_compat.h ps3_condvar */
            (void*)__atomic_exchange_n(&ctx->ch_wait_cv, NULL, __ATOMIC_ACQ_REL);
        if (cv) { pthread_cond_destroy(&cv->c); pthread_mutex_destroy(&cv->m); free(cv); }
    }
#endif
}

/* Drop every registered context that lies in [lo, hi) -- a host thread's
 * stack, called as that thread exits. A stack-local context still registered
 * then has leaked past its unregister; the next walker would read an unmapped
 * stack (GH3 at the end of a Havok task: spu_coh_notify_write faulting).
 * ponytail: safety net that also names the leak; find the path that skips
 * spu_coh_unregister if it keeps firing. */
void spu_coh_forget_range(uintptr_t lo, uintptr_t hi)
{
    spu_lockline_lock();
    for (unsigned i = 0; i < s_coh_n;) {
        uintptr_t c = (uintptr_t)s_coh_ctxs[i];
        if (c >= lo && c < hi) {
            static int _n = 0;
            if (PS3_LOG_FIRST(_n, 16))
                fprintf(stderr, "[spu-coh] leaked ctx %p (img=%d) dropped at thread exit\n",
                        (void*)c, s_coh_ctxs[i]->image_id);
            s_coh_ctxs[i] = s_coh_ctxs[--s_coh_n];   /* re-check slot i */
        } else {
            i++;
        }
    }
    spu_lockline_unlock();
}

int spu_coh_is_reserved(uint32_t addr)
{
    return spu_coh_line_reserved(addr);
}

/* A DMA PUT is issued BY an SPU, and hardware does not take that SPU's own
 * reservation away for its own MFC write -- the MFC is part of the same SPE.
 * Our notify had no way to say "everyone but me", so an SPU that reserved a
 * line and then DMA'd a buffer overlapping it killed its own reservation and
 * its next PUTLLC could never succeed. Guitar Hero III's job policy module
 * livelocks exactly there: 16 million atomic ops on one line, every PUTLLC
 * failing for "no reservation", 600k of them self-inflicted.
 *
 * The PUTLLC path already guards this case by dropping its own reservation
 * before notifying; this gives the DMA path the same ability. */
/* ppu_loader.cpp, when linked. The loader is compiled per game, so the host,
 * the fixtures and any build without it have no PPU reservations to break.
 * POSIX: a weak no-op definition the loader's overrides (a weak undefined
 * reference is not enough: ld64 only lets those stay unresolved for dylib
 * symbols). link.exe/lld-link: the linker's own default (see ppu_gcm_pump in
 * ppu_loader.cpp). */
#if defined(_MSC_VER)
void ppu_resv_break_line(uint32_t ea);
void ppu_resv_break_line_absent(uint32_t ea) { (void)ea; }
#pragma comment(linker, "/alternatename:ppu_resv_break_line=ppu_resv_break_line_absent")
#else
__attribute__((weak)) void ppu_resv_break_line(uint32_t ea) { (void)ea; }
#endif

/* ===========================================================================
 * GETLLAR without the lock-line lock
 *
 * Every SPURS policy module polls its workload lines with GETLLAR, so taking
 * the one global lock for each poll serialized every SPU on a 128-byte copy.
 * A poll is almost always a context that is already in s_coh_ctxs
 * re-reading a line that is already marked, and for that case the lock buys
 * nothing the reservation itself does not:
 *
 *   reader (spu_coh_reserve_fast + caller)    writer (any notifier caller)
 *     resv_valid = 0, resv_ea = ea,             store the new line data
 *     resv_valid = 1                            spu_coh_writer_fence()
 *     seq_cst fence                             load resv_valid / resv_ea
 *     copy the line                             if they cover the line:
 *                                                 LR, resv_valid = 0
 *
 * This is the store-buffering (Dekker) shape: with a seq_cst fence between the
 * store and the load on both sides, the two fences are ordered, so at least
 * one side sees the other. Either the reader's copy already holds the write
 * (an ordinary GETLLAR after the store), or the writer sees the reservation
 * and ends it -- the reader may then hold a stale or torn copy, but its
 * PUTLLC fails and it has SPU_EVENT_LR, exactly as for a write landing just
 * after a locked GETLLAR. A writer that loads stale resv_valid/resv_ea is one
 * whose fence came first, so the copy already holds its data; at worst it
 * ends the new reservation spuriously. What the reader gives up is a copy
 * atomic against a writer's multi-store critical section, but such a copy is
 * always followed by that writer's notify, so the reservation is ended.
 *
 * Two preconditions keep every writer of the line on that right-hand side:
 *  - the line is already marked by an SPU (s_spu_bitmap). Those marks are never
 *    cleared, so every store path that checks spu_coh_is_reserved takes the
 *    notifier for this line. A mark of the software write watch alone does not
 *    count: it can be taken off again.
 *  - ctx is already in s_coh_ctxs (coh_listed). The entry was added under the
 *    lock by an earlier GETLLAR of this same thread, so any writer whose
 *    critical section could overlap this read walks past it.
 * Anything else takes the lock and spu_coh_reserve as before.
 *
 * Writers still hold the lock-line lock, so they stay serialized with each
 * other and with PUTLLC's compare-and-commit; only the reader stopped
 * waiting. resv_valid and resv_ea are accessed atomically on both sides of
 * the race; everything else about a reservation is still only touched by the
 * owning thread or under the lock.
 * ===========================================================================*/
static inline void spu_coh_writer_fence(void) { __atomic_thread_fence(__ATOMIC_SEQ_CST); }

static inline int spu_coh_holds(const spu_context* c, uint32_t line)
{
    return __atomic_load_n(&c->resv_valid, __ATOMIC_RELAXED) &&
           (__atomic_load_n(&c->resv_ea, __ATOMIC_RELAXED) & ~127u) == line;
}

/* tests/test_spu_lr_sleep_race.c: widens the gap between the two steps that end a peer's reservation */
#ifdef SPU_COH_RACE_TEST
#define SPU_COH_RACE_WINDOW() do { static unsigned n_; if (!(n_++ & 63u)) for (int i_ = 0; i_ < SPU_COH_RACE_TEST; i_++) __builtin_ia32_pause(); } while (0)
#else
#define SPU_COH_RACE_WINDOW() ((void)0)
#endif

/* A write ends c's reservation: gone FIRST, then the event, never the other way round.
 *
 * GETLLAR and the event acknowledge no longer take the lock-line lock, so c runs on between the two steps. With the event first
 * (until flight 219, 2026-12-23) c could read it, acknowledge it and reserve again; the late "gone" then wiped the NEW
 * reservation with no event to show for it. A wait that looks again by itself never noticed; a wait that sleeps until the event
 * (SPU_LR_BLOCK) slept for good and froze the game. This way round the worst case is a reservation ended with its event still to
 * come, or an event for a reservation already renewed, which makes c read the line once more. The event's locked OR makes the
 * store before it visible first. tests/test_spu_lr_sleep_race.c reproduces the hang with the old order. */
static inline void spu_coh_end_reservation(spu_context* c)
{
    __atomic_store_n(&c->resv_valid, 0, __ATOMIC_RELAXED);
    SPU_COH_RACE_WINDOW();
    SPU_EVENT_SET(c, SPU_EVENT_LR);
}

void (*g_ps3_slotrec)(int kind, uint32_t ea, uint32_t oldw, uint32_t neww); uint32_t g_ps3_slotrec_lo, g_ps3_slotrec_span;
void (*g_ps3_slot_send)(uint32_t port, uint32_t value, uint32_t queue, uint32_t resv_ea);   /* spu_coherency.h */
int spu_coh_reserve_fast(spu_context* ctx, uint32_t ea)
{
    if (!ctx || !__atomic_load_n(&ctx->coh_listed, __ATOMIC_RELAXED) ||
        !spu_coh_spu_marked(ea))
        return 0;
    /* Retire any older reservation before retargeting it. The fence is what
     * the argument above rests on, and what orders the live count (raised
     * here, before it) against the caller's copy of the line. */
    uint32_t* const old_count = spu_coh_live_move(ctx, ea);
    __atomic_store_n(&ctx->resv_valid, 0, __ATOMIC_RELAXED);
    __atomic_store_n(&ctx->resv_ea, ea, __ATOMIC_RELAXED);
    __atomic_store_n(&ctx->resv_valid, 1, __ATOMIC_RELAXED);
    if (old_count) __atomic_fetch_sub(old_count, 1u, __ATOMIC_RELEASE);
    __atomic_thread_fence(__ATOMIC_SEQ_CST);
    return 1;
}

/* SPU_LLAR_CENSUS=1 (diagnostic): who writes reserved lines -- per (line, host
 * caller, host thread), the notifies that found the line live. Top 12 / 2 s. */
static void spu_coh_census(uint32_t line, void* caller)
{
    static int on = -1;
    if (on < 0) { const char* e = getenv("SPU_LLAR_CENSUS"); on = e && e[0] == '1'; }
    if (!on) return;
    enum { N = 512 };
    static struct { uint32_t line; uintptr_t rva; unsigned long tid; unsigned long long n; } tab[N];
    static volatile long lk; static unsigned long long win;
    extern unsigned long long ps3_qpc_us(void);
    static uintptr_t base;
#ifdef _WIN32
    if (!base) base = (uintptr_t)GetModuleHandleA(NULL);
    const unsigned long tid = GetCurrentThreadId();
#else
    const unsigned long tid = 0;
#endif
    const uintptr_t rva = (uintptr_t)caller - base;
    while (__atomic_exchange_n(&lk, 1, __ATOMIC_ACQUIRE)) SPU_GIVE_CPU();   /* the holder prints */
    uint32_t h = ((line >> 7) ^ (uint32_t)rva * 40503u ^ (uint32_t)tid * 977u) * 2654435761u;
    for (int k = 0; k < 32; k++) {
        int i = (int)((h + k) & (N - 1));
        if (!tab[i].n || (tab[i].line == line && tab[i].rva == rva && tab[i].tid == tid)) {
            tab[i].line = line; tab[i].rva = rva; tab[i].tid = tid; tab[i].n++; break;
        }
    }
    const unsigned long long t = ps3_qpc_us();
    if (!win) win = t;
    if (t - win >= 2000000) {
        win = t;
        for (int p = 0; p < 12; p++) {
            int b = -1;
            for (int i = 0; i < N; i++) if (tab[i].n && (b < 0 || tab[i].n > tab[b].n)) b = i;
            if (b < 0) break;
            fprintf(stderr, "[llar-w] line 0x%08X: %llu live-line writes from exe rva 0x%llX tid %lu\n",
                    tab[b].line, tab[b].n, (unsigned long long)tab[b].rva, tab[b].tid);
            tab[b].n = 0;
        }
        memset(tab, 0, sizeof tab);
    }
    __atomic_store_n(&lk, 0, __ATOMIC_RELEASE);
}

void spu_coh_notify_write_except(uint32_t ea, const void* self)
{
    uint32_t line = ea & ~127u;
    ppu_resv_break_line(ea);
    spu_coh_writer_fence();
    spu_coh_swatch_store(ea);   /* after the fence: the store is visible before the watch's epoch is read */
    spu_coh_wake_watches(line);
    g_spu_coh_notes++;
    if (spu_coh_live_idle(line)) return;   /* no SPU can hold this line now */
    spu_coh_census(line, __builtin_return_address(0));
    for (unsigned i = 0; i < SPU_COH_PREFETCH; i++) spu_coh_prefetch_holder(i);
    for (unsigned i = 0; i < s_coh_n; i++) {
        spu_coh_prefetch_holder(i + SPU_COH_PREFETCH);
        spu_context* c = s_coh_ctxs[i];
        if (!c || (const void*)c == self) continue;
        if (spu_coh_holds(c, line)) {
            spu_coh_end_reservation(c);
            g_spu_lr_raise++;
            spu_ch_wake(c);
        }
    }
}

void spu_coh_notify_write(uint32_t ea)
{
    uint32_t line = ea & ~127u;
    ppu_resv_break_line(ea);
    spu_coh_writer_fence();
    spu_coh_swatch_store(ea);   /* after the fence: the store is visible before the watch's epoch is read */
    spu_coh_wake_watches(line);
    g_spu_coh_notes++;
    if (spu_coh_live_idle(line)) return;   /* no SPU can hold this line now */
    spu_coh_census(line, __builtin_return_address(0));
    for (unsigned i = 0; i < SPU_COH_PREFETCH; i++) spu_coh_prefetch_holder(i);
    for (unsigned i = 0; i < s_coh_n; i++) {
        spu_coh_prefetch_holder(i + SPU_COH_PREFETCH);
        spu_context* c = s_coh_ctxs[i];
        if (!c) continue;
        if (spu_coh_holds(c, line)) {
            spu_coh_end_reservation(c);                      /* PUTLLC must fail */
            /* SPU_PUTLLC_WHY=1: name the agent that killed it. A PUTLLC that
             * always fails for "no reservation" is useless without knowing who
             * took it away -- a peer SPU, or the PPU committing to the line. */
            { static int s_w = -1;
              if (s_w < 0) s_w = getenv("SPU_PUTLLC_WHY") ? 1 : 0;
              if (s_w) { static unsigned long long n;
                  if ((++n % 200000) == 1)
                      fprintf(stderr, "[resv-lost] %llu: line 0x%08X taken from img=%d ctx=%p\n",
                              n, line, c->image_id, (void*)c); } }
            g_spu_lr_raise++;
            /* The event_status store has to be visible before the wake. The
             * waiter re-polls its predicate on a timeout as well, so a
             * straggling store costs latency and not the wakeup itself. */
            spu_ch_wake(c);
        }
    }
}

/* ===========================================================================
 * The software write watch (runtime/memory/vm_swatch.h)
 *
 * A consumer that keeps something derived from guest memory (the RSX engine:
 * the content hash of a vertex or index range) marks the range's lines in
 * s_coh_bitmap, the table every guest store asks. A store to such a line takes
 * the out-of-line path and ends in spu_coh_notify_write, like a store to a
 * line an SPU reserved; there the line's page gets the current epoch. Whoever
 * armed a range before that epoch reads it as written.
 *
 * State:
 *   s_sw_bits     one bit per line: under the watch. Set by vm_swatch_arm and
 *                 cleared by vm_swatch_service, both on the consumer's thread
 *                 and under the lock-line lock; read by any store's report.
 *   s_coh_bitmap  gets the same bit (so the store leaves the inline path), and
 *                 g_spu_coh_pages the page's byte. vm_swatch_service clears the
 *                 bitmap bit again unless s_spu_bitmap has it: a line an SPU
 *                 reserved stays marked for good. Page bytes are never cleared
 *                 (a flagged page only sends its stores to the exact line test).
 *   s_sw_epoch    per 4 KiB page: s_sw_now when a write to a watched line of
 *                 the page was last noted, or when its marks were taken off.
 *   s_sw_now      bumped by every arm, under the lock.
 *   s_sw_pending / s_sw_summary   pages (and 16 MiB regions) with a noted
 *                 write whose marks are still to be taken off.
 *
 * Order. The writer: store the data, fence (the report's), read s_sw_now, store
 * it as the page's epoch. vm_swatch_arm: set the bits, bump s_sw_now (a locked
 * add), return; the consumer then reads the range. A write whose report read
 * s_sw_now after the bump has an epoch >= the watch's and is seen. One whose
 * report read it before the bump stored its data before that (the fence), so
 * the consumer's read holds it. A store that tested the line before the bits
 * were set and wrote after the consumer's read is the case the header names:
 * the consumer reads again later before it believes the watch.
 *
 * A report runs with or without the lock-line lock held (not every HLE caller
 * takes it), so it only uses atomics; the bitmaps are changed under the lock.
 * ===========================================================================*/
#define SW_PAGE_SHIFT   12
#define SW_PAGES        (1u << (32 - SW_PAGE_SHIFT))
#define SW_REGION_SHIFT 12                                  /* pages per summary byte: 4096 (16 MiB) */
#define SW_REGIONS      (SW_PAGES >> SW_REGION_SHIFT)

static const unsigned char* g_vm_swatch_bits;   /* s_sw_bits once the watch is on, else NULL */
static unsigned char* s_sw_bits;
static uint32_t*      s_sw_epoch;
static unsigned char* s_sw_pending;
static unsigned char  s_sw_summary[SW_REGIONS];
static uint32_t s_sw_now = 1;
static uint64_t s_sw_arms, s_sw_lines, s_sw_noted, s_sw_released, s_sw_sweeps;
static ps3_vm_watch_hooks s_sw_prev;
/* PS3RECOMP_VM_SWATCH_DEAF (the control of a proof run, never for play): 1 = the
 * store reports are not noted, 2 = vm_swatch_note is not. A consumer in its
 * check mode must then report the writes the watch missed. */
static int s_sw_deaf;

/* Set (to 1) by the port's lifted PPU sources when they note their vector,
 * dcbz and raw element stores with vm_swatch_note (Heavenly Sword:
 * port/ext/hs_mm_exp.h). Those stores ask no table, so without the note the
 * watch would miss them. */
#if defined(_MSC_VER)
extern int ps3_ppu_vst_noted;
int ps3_ppu_vst_noted_absent = 0;
#pragma comment(linker, "/alternatename:ps3_ppu_vst_noted=ps3_ppu_vst_noted_absent")
static int sw_lifted_noted(void) { return ps3_ppu_vst_noted != 0; }
#else
extern int ps3_ppu_vst_noted __attribute__((weak));
static int sw_lifted_noted(void) { return &ps3_ppu_vst_noted && ps3_ppu_vst_noted != 0; }
#endif

/* A write to a watched line of this page has been made. */
static inline void sw_page_written(uint32_t pg)
{
    __atomic_store_n(&s_sw_epoch[pg], __atomic_load_n(&s_sw_now, __ATOMIC_RELAXED), __ATOMIC_RELAXED);
    /* Queue the page once. The exchange (a locked operation) makes the flag
     * visible before the summary byte is written, and the service clears the
     * summary byte before it scans the flags: one of the two sees the other. */
    if (!__atomic_load_n(&s_sw_pending[pg], __ATOMIC_RELAXED)) {
        (void)__atomic_exchange_n(&s_sw_pending[pg], 1, __ATOMIC_SEQ_CST);
        __atomic_store_n(&s_sw_summary[pg >> SW_REGION_SHIFT], 1, __ATOMIC_RELAXED);
    }
    __atomic_fetch_add(&s_sw_noted, 1ull, __ATOMIC_RELAXED);
}

/* From spu_coh_notify_write / _except, after the writer's fence: a store that
 * began at ea has been made. */
static void spu_coh_swatch_store(uint32_t ea)
{
    const unsigned char* b = g_vm_swatch_bits;
    if (__builtin_expect(!b, 1)) return;
    const uint32_t line = ea >> SPU_COH_LINE_SHIFT;
    if (!((__atomic_load_n(&b[line >> 3], __ATOMIC_RELAXED) >> (line & 7)) & 1)) return;
    if (__builtin_expect(s_sw_deaf & 1, 0)) return;
    const uint32_t pg = ea >> SW_PAGE_SHIFT;
    sw_page_written(pg);
    /* a store of up to 16 bytes that begins in the line's last bytes also
     * writes the next line, which can be the next page */
    if ((ea & 127u) > 112u && ea <= 0xFFFFFFF0u && ((ea + 15u) >> SW_PAGE_SHIFT) != pg)
        sw_page_written((ea + 15u) >> SW_PAGE_SHIFT);
}

void vm_swatch_note(uint32_t ea, uint32_t len)
{
    const unsigned char* b = g_vm_swatch_bits;
    if (!b || !len) return;
    if (__builtin_expect(s_sw_deaf & 2, 0)) return;
    const uint32_t l0 = ea >> SPU_COH_LINE_SHIFT;
    const uint64_t end = (uint64_t)ea + len - 1u;
    const uint32_t l1 = (uint32_t)((end > 0xFFFFFFFFull ? 0xFFFFFFFFull : end) >> SPU_COH_LINE_SHIFT);
    const uint32_t b0 = l0 >> 3, b1 = l1 >> 3;
    uint32_t last_pg = 0xFFFFFFFFu;
    for (uint32_t i = b0; i <= b1; i++) {
        unsigned m = 0xFFu;
        if (i == b0) m &= (0xFFu << (l0 & 7)) & 0xFFu;
        if (i == b1) m &= 0xFFu >> (7u - (l1 & 7));
        if (!(__atomic_load_n(&b[i], __ATOMIC_RELAXED) & m)) continue;
        const uint32_t pg = i >> 2;             /* 8 lines a byte, 32 lines a page */
        if (pg != last_pg) { sw_page_written(pg); last_pg = pg; }
    }
}

static void sw_note_host(const void* host, size_t len)
{
    extern uint8_t* vm_base;
    if (!vm_base || !len) return;
    const uintptr_t off = (uintptr_t)((const uint8_t*)host - vm_base);
    if ((uint64_t)off >= 0x100000000ull) return;
    const uint64_t room = 0x100000000ull - (uint64_t)off;
    vm_swatch_note((uint32_t)off, (uint32_t)((uint64_t)len < room ? (uint64_t)len : room - 1u));
}
static void sw_hook_forget(uint32_t addr, uint32_t size, int writable)
{
    vm_swatch_note(addr, size);
    if (s_sw_prev.forget) s_sw_prev.forget(addr, size, writable);
}
static void sw_hook_forget_host(const void* host, size_t size, int writable)
{
    sw_note_host(host, size);
    if (s_sw_prev.forget_host) s_sw_prev.forget_host(host, size, writable);
}
static void sw_hook_note_write(uint32_t ea, size_t len)
{
    const uint64_t room = 0x100000000ull - (uint64_t)ea;
    vm_swatch_note(ea, (uint32_t)((uint64_t)len < room ? (uint64_t)len : room - 1u));
    if (s_sw_prev.note_write) s_sw_prev.note_write(ea, len);
}
static void sw_hook_note_host_write(const void* host, size_t len)
{
    sw_note_host(host, len);
    if (s_sw_prev.note_host_write) s_sw_prev.note_host_write(host, len);
}

int vm_swatch_active(void) { return g_vm_swatch_bits != NULL; }

int vm_swatch_watched(uint32_t ea)
{
    const unsigned char* b = g_vm_swatch_bits; const uint32_t l = ea >> SPU_COH_LINE_SHIFT;
    return b && (__atomic_load_n(&b[l >> 3], __ATOMIC_RELAXED) >> (l & 7) & 1);
}

int vm_swatch_enable(void)
{
    static int s_state;                 /* 0 not tried, 1 on, -1 refused */
    if (s_state) return s_state > 0;
    s_state = -1;
    if (!sw_lifted_noted()) {
        fprintf(stderr, "[swatch] off: this build's lifted code does not note its vector stores (ps3_ppu_vst_noted)\n");
        return 0;
    }
    unsigned char* bits = (unsigned char*)calloc(SPU_COH_BITMAP_SZ, 1);
    uint32_t* epoch = (uint32_t*)calloc(SW_PAGES, sizeof(uint32_t));
    unsigned char* pending = (unsigned char*)calloc(SW_PAGES, 1);
    if (!bits || !epoch || !pending) {
        free(bits); free(epoch); free(pending);
        fprintf(stderr, "[swatch] off: no memory for its tables\n");
        return 0;
    }
    s_sw_bits = bits; s_sw_epoch = epoch; s_sw_pending = pending;
    /* OS writes and protection changes are announced through these; whoever
     * had them (the page-protection watch) is still told. */
    s_sw_prev = ps3_vm_watch_hook;
    ps3_vm_watch_hook.forget = sw_hook_forget;
    ps3_vm_watch_hook.forget_host = sw_hook_forget_host;
    ps3_vm_watch_hook.note_write = sw_hook_note_write;
    ps3_vm_watch_hook.note_host_write = sw_hook_note_host_write;
    __atomic_store_n(&g_vm_swatch_bits, (const unsigned char*)bits, __ATOMIC_SEQ_CST);
    s_state = 1;
    { const char* e = getenv("PS3RECOMP_VM_SWATCH_DEAF"); s_sw_deaf = e ? atoi(e) : 0; }
    fprintf(stderr, "[swatch] software write watch on (128-byte lines, 4 KiB pages)%s\n",
            s_sw_deaf == 1 ? "; CONTROL: store reports are not noted" :
            s_sw_deaf == 2 ? "; CONTROL: vm_swatch_note is not noted" :
            s_sw_deaf == 3 ? "; CONTROL: no write is noted" : "");
    return 1;
}

uint32_t vm_swatch_arm(uint32_t ea, uint32_t len)
{
    if (!s_sw_bits || !len) return 0;
    if (__atomic_load_n(&s_sw_now, __ATOMIC_RELAXED) >= 0xFFFFFF00u) return 0;     /* epochs used up: no new watches */
    const uint32_t first = ea >= 15u ? ea - 15u : 0u;       /* a store of up to 16 bytes that runs into the range */
    const uint64_t end = (uint64_t)ea + len - 1u;
    const uint32_t l0 = first >> SPU_COH_LINE_SHIFT;
    const uint32_t l1 = (uint32_t)((end > 0xFFFFFFFFull ? 0xFFFFFFFFull : end) >> SPU_COH_LINE_SHIFT);
    const uint32_t b0 = l0 >> 3, b1 = l1 >> 3;
    uint32_t fresh = 0;
    spu_lockline_lock();
    for (uint32_t pg = l0 >> 5; pg <= (l1 >> 5); pg++)      /* the page byte first, as spu_coh_reserve does */
        if (!g_spu_coh_pages[pg]) g_spu_coh_pages[pg] = 1;
    for (uint32_t i = b0; i <= b1; i++) {
        unsigned m = 0xFFu;
        if (i == b0) m &= (0xFFu << (l0 & 7)) & 0xFFu;
        if (i == b1) m &= 0xFFu >> (7u - (l1 & 7));
        const unsigned have = s_sw_bits[i];
        if ((have & m) != m) {
            fresh += (uint32_t)__builtin_popcount(m & ~have);
            __atomic_store_n(&s_sw_bits[i], (unsigned char)(have | m), __ATOMIC_RELAXED);
        }
        if ((s_coh_bitmap[i] & m) != m)
            __atomic_fetch_or(&s_coh_bitmap[i], (unsigned char)m, __ATOMIC_SEQ_CST);
    }
    if (!g_spu_coh_bits) g_spu_coh_bits = s_coh_bitmap;
    const uint32_t e = __atomic_add_fetch(&s_sw_now, 1u, __ATOMIC_SEQ_CST);
    spu_lockline_unlock();
    __atomic_fetch_add(&s_sw_arms, 1ull, __ATOMIC_RELAXED); __atomic_fetch_add(&s_sw_lines, (uint64_t)fresh, __ATOMIC_RELAXED);
    return e;
}

int vm_swatch_clean_since(uint32_t ea, uint32_t len, uint32_t epoch)
{
    if (!s_sw_epoch || !epoch || !len) return 0;
    const uint64_t end = (uint64_t)ea + len - 1u;
    const uint32_t p0 = ea >> SW_PAGE_SHIFT;
    const uint32_t p1 = (uint32_t)((end > 0xFFFFFFFFull ? 0xFFFFFFFFull : end) >> SW_PAGE_SHIFT);
    for (uint32_t pg = p0; pg <= p1; pg++)
        if (__atomic_load_n(&s_sw_epoch[pg], __ATOMIC_RELAXED) >= epoch) return 0;
    return 1;
}

int vm_swatch_marks_intact(uint32_t ea, uint32_t len)
{
    if (!s_sw_bits || !len) return 0;
    const uint32_t first = ea >= 15u ? ea - 15u : 0u;
    const uint64_t end = (uint64_t)ea + len - 1u;
    const uint32_t l0 = first >> SPU_COH_LINE_SHIFT;
    const uint32_t l1 = (uint32_t)((end > 0xFFFFFFFFull ? 0xFFFFFFFFull : end) >> SPU_COH_LINE_SHIFT);
    for (uint32_t l = l0; ; l++) {
        const unsigned bit = 1u << (l & 7u);
        if (!(__atomic_load_n(&s_sw_bits[l >> 3], __ATOMIC_RELAXED) & bit)) return 0;
        if (!(__atomic_load_n(&s_coh_bitmap[l >> 3], __ATOMIC_RELAXED) & bit)) return 0;
        if (!g_spu_coh_pages[l >> (SW_PAGE_SHIFT - SPU_COH_LINE_SHIFT)]) return 0;
        if (l == l1) break;
    }
    return g_spu_coh_bits == s_coh_bitmap;
}

/* Lock-line lock held: the marks of one page off, and everything on it (and
 * whatever begins right after it) reads as written. */
static void sw_release_page(uint32_t pg)
{
    __atomic_store_n(&s_sw_pending[pg], 0, __ATOMIC_SEQ_CST);   /* before the bits: a later write queues it again */
    const uint32_t b0 = pg << 2;                                /* 32 lines = 4 bitmap bytes a page */
    const int last_line = (s_sw_bits[b0 + 3] & 0x80u) != 0;     /* it may be the line before a range on the next page */
    for (uint32_t k = 0; k < 4; k++) {
        const unsigned w = s_sw_bits[b0 + k];
        if (!w) continue;
        __atomic_store_n(&s_sw_bits[b0 + k], 0, __ATOMIC_RELAXED);
        const unsigned clr = w & ~(unsigned)s_spu_bitmap[b0 + k];   /* an SPU's mark stays */
        if (clr) __atomic_fetch_and(&s_coh_bitmap[b0 + k], (unsigned char)~clr, __ATOMIC_SEQ_CST);
    }
    const uint32_t now = __atomic_load_n(&s_sw_now, __ATOMIC_RELAXED);
    __atomic_store_n(&s_sw_epoch[pg], now, __ATOMIC_RELAXED);
    if (last_line && pg + 1u < SW_PAGES) __atomic_store_n(&s_sw_epoch[pg + 1u], now, __ATOMIC_RELAXED);
    s_sw_released++;
}

void vm_swatch_service(void)
{
    if (!s_sw_bits) return;
    for (uint32_t r = 0; r < SW_REGIONS; r++) {
        if (!__atomic_load_n(&s_sw_summary[r], __ATOMIC_RELAXED)) continue;
        (void)__atomic_exchange_n(&s_sw_summary[r], 0, __ATOMIC_SEQ_CST);   /* before the scan */
        s_sw_sweeps++;
        const uint32_t p0 = r << SW_REGION_SHIFT;
        for (uint32_t k = 0; k < (1u << SW_REGION_SHIFT); k += 8) {
            uint64_t w;
            memcpy(&w, s_sw_pending + p0 + k, 8);
            if (!w) continue;
            spu_lockline_lock();
            for (uint32_t j = 0; j < 8; j++)
                if (__atomic_load_n(&s_sw_pending[p0 + k + j], __ATOMIC_RELAXED)) sw_release_page(p0 + k + j);
            spu_lockline_unlock();
        }
    }
}

void vm_swatch_stats(vm_swatch_stats_t* out)
{
    if (!out) return;
    out->arms = s_sw_arms; out->lines_marked = s_sw_lines;
    out->noted = __atomic_load_n(&s_sw_noted, __ATOMIC_RELAXED);
    out->released = s_sw_released; out->sweeps = s_sw_sweeps;
}

#ifdef __cplusplus
}
#endif

/* For the slot recorder: the SPURS tasks alive now (not the kernels). A task that holds a live reservation outside the recorded lines
 * counts as waiting, any other as working; self is left out of both. Read unlocked: a moment's picture. */
#if defined(_WIN32) && !defined(__MINGW32__)
static __declspec(thread) const spu_context* t_slot_ctx;
#else
static __thread const spu_context* t_slot_ctx;
#endif
   /* the task this thread runs, set at its last look at a recorded line */
void spu_coh_slot_ctx(const spu_context* c) { t_slot_ctx = c; }
static uint32_t spu_be32(const spu_context* c, uint32_t a) { const uint8_t* q = c->ls + (a & SPU_LS_MASK & ~3u); return ((uint32_t)q[0] << 24) | ((uint32_t)q[1] << 16) | ((uint32_t)q[2] << 8) | q[3]; }
/* the return address saved in the caller's frame of the routine that stands at the slot: who gives the block back */
uint32_t spu_coh_slot_caller(void)
{
    const spu_context* c = t_slot_ctx; if (!c) return 0;
    const uint32_t up = spu_be32(c, c->gpr[1]._u32[0]) & 0x3FFFFu;
    return up ? spu_be32(c, up + 16) & 0x3FFFFu : 0;
}
int spu_coh_tasks(const spu_context* self, char* b, int cap, int* waiting)
{
    int work = 0, wait = 0, p = 0; const unsigned n = s_coh_n;
    if (!self) self = t_slot_ctx;
    for (unsigned i = 0; i < n && s_coh_ctxs; i++) {
        const spu_context* c = s_coh_ctxs[i];
        if (!c || c->image_id == 1342177281) continue;
        const int v = __atomic_load_n(&c->resv_valid, __ATOMIC_RELAXED); const uint32_t ea = __atomic_load_n(&c->resv_ea, __ATOMIC_RELAXED);
        const int w = v && ea - g_ps3_slotrec_lo >= g_ps3_slotrec_span;
        if (c != self) { if (w) wait++; else work++; }
        if (b && p < cap - 90) p += snprintf(b + p, (size_t)(cap - p), " [%s%d pc %05X line %08X %s]", c == self ? "ITSELF " : "", c->image_id, c->pc & 0x3FFFFu, ea, w ? "waits" : v ? "at a slot" : "works");
        if (b && !w && p < cap - 160) {      /* its call chain in the local store: return addresses, innermost first */
            uint32_t sp = c->gpr[1]._u32[0]; p += snprintf(b + p, (size_t)(cap - p), " <%05X", c->gpr[0]._u32[0] & 0x3FFFFu);
            for (int k = 0; k < 10; k++) { const uint32_t up = spu_be32(c, sp) & 0x3FFFFu; if (up <= (sp & 0x3FFFFu) || !up) break; p += snprintf(b + p, (size_t)(cap - p), " %05X", spu_be32(c, up + 16) & 0x3FFFFu); sp = up; }
            p += snprintf(b + p, (size_t)(cap - p), ">"); }
    }
    if (waiting) *waiting = wait;
    return work;
}

/* Freeze report: every live SPU context that holds or has held a reservation
 * (every SPURS kernel, task and job worker that ever did an atomic), with where
 * it is (pc, status) and which line it watches. Read unlocked: a report taken
 * while the game is hung, where the lock may be the thing that is stuck. Two
 * reports a few seconds apart tell a spinning SPU (pc moving) from a parked one. */
void spu_ctx_census(void)
{
    extern uint8_t* vm_base;
    const unsigned n = s_coh_n;
    ps3_rep("[spu-census] %u contexts\n", n);
    for (unsigned i = 0; i < n && s_coh_ctxs; i++) {
        const spu_context* c = s_coh_ctxs[i];
        if (!c) continue;
        ps3_rep("[spu-census]   ctx %p spu=%X img=%d pc=0x%05X status=%u resv[%d 0x%08X] ev stat=0x%X mask=0x%X wkl=%08X",
                (const void*)c, c->spu_id, c->image_id, c->pc & 0x3FFFFu, c->status,
                c->resv_valid, c->resv_ea, c->event_status, c->event_mask,
                ((uint32_t)c->ls[0x1DC] << 24) | ((uint32_t)c->ls[0x1DD] << 16) | ((uint32_t)c->ls[0x1DE] << 8) | c->ls[0x1DF]);
        if (c->resv_ea && vm_base) {
            const uint8_t* p = vm_base + c->resv_ea;
            ps3_rep(" line:");
            for (int k = 0; k < 32; k += 4)
                ps3_rep(" %02X%02X%02X%02X", p[k], p[k + 1], p[k + 2], p[k + 3]);
        }
        ps3_rep("\n");
    }
}
