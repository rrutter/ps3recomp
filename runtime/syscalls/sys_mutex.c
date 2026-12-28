/*
 * ps3recomp - Kernel mutex syscalls (implementation)
 */

#include "../spu/spu_coherency.h"   /* SPU_GIVE_CPU */
#include "sys_mutex.h"
#include "../platform/darwin_compat.h"
#include "sys_timer.h"   /* lv2_usec_deadline: sub-ms timed waits */
#include "../memory/vm.h"
#include <string.h>
#include <stdio.h>
#include <stdlib.h>   /* getenv */
#ifndef _WIN32
#include <unistd.h>   /* sleep: MUTEX_WATCH=2 reporter */
#endif

/* ---------------------------------------------------------------------------
 * Globals
 * -----------------------------------------------------------------------*/
sys_mutex_info g_sys_mutexes[SYS_MUTEX_MAX];

#ifdef _WIN32
static CRITICAL_SECTION s_mtx_table_lock;
static int              s_mtx_table_lock_init = 0;
#else
static pthread_mutex_t  s_mtx_table_lock = PTHREAD_MUTEX_INITIALIZER;
#endif

static void mtx_table_lock(void)
{
#ifdef _WIN32
    if (!s_mtx_table_lock_init) {
        InitializeCriticalSection(&s_mtx_table_lock);
        s_mtx_table_lock_init = 1;
    }
    EnterCriticalSection(&s_mtx_table_lock);
#else
    pthread_mutex_lock(&s_mtx_table_lock);
#endif
}

static void mtx_table_unlock(void)
{
#ifdef _WIN32
    LeaveCriticalSection(&s_mtx_table_lock);
#else
    pthread_mutex_unlock(&s_mtx_table_lock);
#endif
}

static int mtx_find_free(void)
{
    for (int i = 0; i < SYS_MUTEX_MAX; i++) {
        if (!g_sys_mutexes[i].active)
            return i;
    }
    return -1;
}

/* Byteswap helper for writing u32 to guest memory */
static void write_be32(uint32_t addr, uint32_t val)
{
    uint32_t* p = (uint32_t*)vm_to_host(addr);
#if __BYTE_ORDER__ == __ORDER_LITTLE_ENDIAN__ || defined(_WIN32)
    val = ((val >> 24) & 0xFF) | ((val >> 8) & 0xFF00) |
          ((val <<  8) & 0xFF0000) | ((val << 24) & 0xFF000000u);
#endif
    *p = val;
}

/* ---------------------------------------------------------------------------
 * sys_mutex_create
 *
 * r3 = pointer to receive mutex ID (u32*)
 * r4 = pointer to attribute struct
 * -----------------------------------------------------------------------*/
int64_t sys_mutex_create(ppu_context* ctx)
{
    uint32_t id_out_addr = LV2_ARG_PTR(ctx, 0);
    uint32_t attr_addr   = LV2_ARG_PTR(ctx, 1);

    mtx_table_lock();

    int slot = mtx_find_free();
    if (slot < 0) {
        mtx_table_unlock();
        return (int64_t)(int32_t)CELL_EAGAIN;
    }

    sys_mutex_info* m = &g_sys_mutexes[slot];
    memset(m, 0, sizeof(*m));
    m->active = 1;

    /* Read attributes from guest memory */
    if (attr_addr != 0) {
        uint8_t* attr_raw = (uint8_t*)vm_to_host(attr_addr);
        /* protocol is at offset 0 (u32 BE) */
        uint32_t proto_be;
        memcpy(&proto_be, attr_raw + 0, 4);
#if __BYTE_ORDER__ == __ORDER_LITTLE_ENDIAN__ || defined(_WIN32)
        proto_be = ((proto_be >> 24) & 0xFF) | ((proto_be >> 8) & 0xFF00) |
                   ((proto_be << 8) & 0xFF0000) | ((proto_be << 24) & 0xFF000000u);
#endif
        m->protocol = proto_be;

        /* recursive flag at offset 4 (u32 BE) */
        uint32_t rec_be;
        memcpy(&rec_be, attr_raw + 4, 4);
#if __BYTE_ORDER__ == __ORDER_LITTLE_ENDIAN__ || defined(_WIN32)
        rec_be = ((rec_be >> 24) & 0xFF) | ((rec_be >> 8) & 0xFF00) |
                 ((rec_be << 8) & 0xFF0000) | ((rec_be << 24) & 0xFF000000u);
#endif
        m->recursive = (rec_be == SYS_SYNC_RECURSIVE) ? 1 : 0;

        /* name at offset 0x20: sys_mutex_attribute_t is protocol, recursive,
         * pshared, adaptive (4 x u32), ipc_key u64 @0x10, flags @0x18, pad
         * @0x1C, name[8] @0x20. Offset 24 read flags + pad. */
        memcpy(m->name, attr_raw + 0x20, 8);
    }

    /* Initialize host mutex */
#ifdef _WIN32
    InitializeCriticalSection(&m->cs);
    m->wait_handle = CreateEventA(NULL, FALSE, TRUE, NULL);
#else
    {
        pthread_mutexattr_t mattr;
        pthread_mutexattr_init(&mattr);
        if (m->recursive) {
            pthread_mutexattr_settype(&mattr, PTHREAD_MUTEX_RECURSIVE);
        } else {
            pthread_mutexattr_settype(&mattr, PTHREAD_MUTEX_ERRORCHECK);
        }
        pthread_mutex_init(&m->mtx, &mattr);
        pthread_mutexattr_destroy(&mattr);
    }
#endif

    /* Write mutex ID (slot + 1) to guest */
    uint32_t mutex_id = (uint32_t)(slot + 1);
    if (id_out_addr != 0) {
        write_be32(id_out_addr, mutex_id);
    }

    mtx_table_unlock();
    return CELL_OK;
}

static void pol_forget(sys_mutex_info* m);   /* MUTEX_POLITE, below */

/* ---------------------------------------------------------------------------
 * sys_mutex_destroy
 *
 * r3 = mutex_id
 * -----------------------------------------------------------------------*/
int64_t sys_mutex_destroy(ppu_context* ctx)
{
    uint32_t mutex_id = LV2_ARG_U32(ctx, 0);

    if (mutex_id == 0 || mutex_id > SYS_MUTEX_MAX)
        return (int64_t)(int32_t)CELL_ESRCH;

    mtx_table_lock();

    sys_mutex_info* m = &g_sys_mutexes[mutex_id - 1];
    if (!m->active) {
        mtx_table_unlock();
        return (int64_t)(int32_t)CELL_ESRCH;
    }

    /* lv2 refuses to destroy a mutex that is held or has waiters (EBUSY).
     * Destroying it anyway freed the host mutex under a thread blocked on it,
     * and the next sys_mutex_create in the same slot initialised a new one
     * over it: everyone else then used the new mutex and the blocked thread
     * waited on the dead one for good. */
    if (m->lock_count > 0 || __atomic_load_n(&m->waiters, __ATOMIC_SEQ_CST) > 0) {
        static int n = 0;
        if (n++ < 16)
            fprintf(stderr, "[mutex] destroy of mutex %u '%.8s' refused: owner tid=%llu "
                    "count=%d waiters=%d (EBUSY)\n", mutex_id, m->name,
                    (unsigned long long)m->owner_tid, m->lock_count,
                    __atomic_load_n(&m->waiters, __ATOMIC_SEQ_CST));
        mtx_table_unlock();
        return (int64_t)(int32_t)CELL_EBUSY;
    }

#ifdef _WIN32
    DeleteCriticalSection(&m->cs);
    if (m->wait_handle) CloseHandle(m->wait_handle);
#else
    pthread_mutex_destroy(&m->mtx);
#endif

    if (m->polite) pol_forget(m);
    m->active = 0;
    mtx_table_unlock();
    return CELL_OK;
}

/* ---------------------------------------------------------------------------
 * sys_mutex_lock
 *
 * r3 = mutex_id
 * r4 = timeout_usec (0 = infinite)
 * -----------------------------------------------------------------------*/
#ifndef _WIN32
/* MUTEX_WATCH=2 bookkeeping: who is blocked on which mutex since when. */
#define MUTEX_WATCH_SLOTS 64
static struct { volatile int used; uint64_t tid; uint32_t id, lr; struct timespec t0; }
    s_mw[MUTEX_WATCH_SLOTS];

static void* mutex_watch_reporter(void* arg)
{
    (void)arg;
    for (;;) {
        sleep(5);
        struct timespec now;
        clock_gettime(CLOCK_MONOTONIC, &now);
        for (int i = 0; i < MUTEX_WATCH_SLOTS; i++) {
            if (!s_mw[i].used) continue;
            long waited = (long)(now.tv_sec - s_mw[i].t0.tv_sec);
            if (waited < 5) continue;
            const sys_mutex_info* m = &g_sys_mutexes[s_mw[i].id - 1];
            fprintf(stderr, "[mutex] tid=%llu blocked %lds on mutex %u '%.8s' lr=0x%08X; "
                    "owner tid=%llu count=%d\n",
                    (unsigned long long)s_mw[i].tid, waited, s_mw[i].id, m->name,
                    s_mw[i].lr, (unsigned long long)m->owner_tid, m->lock_count);
        }
    }
    return NULL;
}

static int mutex_watch_enter(uint64_t tid, uint32_t id, uint32_t lr)
{
    static int started = 0;
    if (!__atomic_exchange_n(&started, 1, __ATOMIC_SEQ_CST)) {
        pthread_t t;
        if (pthread_create(&t, NULL, mutex_watch_reporter, NULL) == 0) pthread_detach(t);
    }
    for (int i = 0; i < MUTEX_WATCH_SLOTS; i++) {
        int expected = 0;
        if (__atomic_compare_exchange_n(&s_mw[i].used, &expected, 2, 0,
                                        __ATOMIC_SEQ_CST, __ATOMIC_SEQ_CST)) {
            s_mw[i].tid = tid; s_mw[i].id = id; s_mw[i].lr = lr;
            clock_gettime(CLOCK_MONOTONIC, &s_mw[i].t0);
            __atomic_store_n(&s_mw[i].used, 1, __ATOMIC_SEQ_CST);
            return i;
        }
    }
    return -1;
}

static void mutex_watch_leave(int slot)
{
    if (slot >= 0) __atomic_store_n(&s_mw[slot].used, 0, __ATOMIC_SEQ_CST);
}
#endif

/* MUTEX_SLOW=1: every 2 s, the 8 costliest (mutex, waiter, holder) pairs by time
 * spent waiting for a lock (waits >= 0.5 ms), with the holder's lock call site:
 * names which thread and which code keeps a hot mutex. */
static void mutex_slow_note(uint32_t id, const char* name, uint64_t tid, uint32_t lr,
                            uint64_t own, uint32_t own_lr, unsigned long long us)
{
    if (us < 500) return;
    enum { N = 128 };
    static struct { uint32_t id, lr, own_lr; uint64_t tid, own; unsigned long long n, us, max; char name[9]; } tab[N];
    static volatile long lk; static unsigned long long win;
    extern unsigned long long ps3_qpc_us(void);
    while (__atomic_exchange_n(&lk, 1, __ATOMIC_ACQUIRE)) SPU_GIVE_CPU();   /* the holder prints */
    uint32_t h = (id * 2654435761u) ^ (uint32_t)own * 40503u ^ own_lr ^ (uint32_t)tid * 977u;
    for (int k = 0; k < 16; k++) {
        int i = (int)((h + k) & (N - 1));
        if (!tab[i].n || (tab[i].id == id && tab[i].own == own && tab[i].own_lr == own_lr && tab[i].tid == tid)) {
            if (!tab[i].n) { tab[i].id = id; tab[i].own = own; tab[i].own_lr = own_lr; tab[i].tid = tid; tab[i].lr = lr;
                             memcpy(tab[i].name, name, 8); tab[i].name[8] = 0; }
            tab[i].n++; tab[i].us += us; if (us > tab[i].max) tab[i].max = us;
            break;
        }
    }
    const unsigned long long t = ps3_qpc_us();
    if (!win) win = t;
    if (t - win >= 2000000) {
        win = t;
        for (int p = 0; p < 8; p++) {
            int b = -1;
            for (int i = 0; i < N; i++) if (tab[i].n && (b < 0 || tab[i].us > tab[b].us)) b = i;
            if (b < 0) break;
            fprintf(stderr, "[mutex-slow] mutex %u '%s': tid %llu (lr 0x%08X) waited %llu x, %.1f ms (max %.2f) on owner tid %llu locked at lr 0x%08X\n",
                    tab[b].id, tab[b].name, (unsigned long long)tab[b].tid, tab[b].lr, tab[b].n, tab[b].us / 1000.0,
                    tab[b].max / 1000.0, (unsigned long long)tab[b].own, tab[b].own_lr);
            tab[b].n = 0;
        }
        memset(tab, 0, sizeof tab);
    }
    __atomic_store_n(&lk, 0, __ATOMIC_RELEASE);
}

/* MUTEX_POLITE=<lr>[,<lr>...] (guest lock call sites, hex): the thread that
 * locks at these sites holds its mutexes for long stretches and takes them
 * again right after releasing them (Heavenly Sword: the FMOD mixer thread,
 * which keeps FMOD's two DSP locks for the whole SPU mix, most of every
 * 5.33 ms block on a slow host). Another thread that needs the lock for a few
 * short sections in a row (a sound start or stop is several) then waits out
 * one whole mix per section, and with host mutexes the polite thread can even
 * take the lock back before a waiter has woken (lv2 hands a released mutex to
 * the first waiter).
 *
 * At the FIRST listed site, before the polite thread takes anything, it waits
 * while another thread is still busy with these mutexes:
 *   - one of them has a waiter or another owner;
 *   - another thread released one less than MUTEX_POLITE_GRACE_US ago
 *     (default 30);
 *   - MUTEX_POLITE_CODE=<lo>-<hi> (hex guest addresses): that thread is still
 *     inside this code range (the library the locks belong to: its last call
 *     site or a return address on its stack is in it) and its release is
 *     less than MUTEX_POLITE_IN_US old (default 400).
 * At every listed site it then takes the mutex only if it is free; if not, it
 * releases the listed mutexes it already holds, waits the same way and starts
 * over (the guest does nothing between its lock calls, so it cannot tell).
 * All of it for at most MUTEX_POLITE_CAP_US (default 500) per round of locks.
 * Only the order in which threads get the locks changes -- every order is one
 * the guest allows -- so nothing the guest computes under them differs.
 *
 * MUTEX_POLITE_LOG=1: every 2 s, the other threads' waits and re-lock gaps and
 * the polite waits; =2 adds the guest call stack of each long wait; =3 a line
 * per lock. MUTEX_POLITE_STRETCH_US=<n> (measurement only): the polite thread
 * keeps its locks at least n us, to model a slower host. */
#define POL_SITES 4
#define POL_MTX   4
static int       s_pol_n = -1;
static uint32_t  s_pol_lr[POL_SITES];
static unsigned  s_pol_grace_us = 30, s_pol_in_us = 400, s_pol_cap_us = 500, s_pol_stretch_us, s_pol_log;
static uint32_t  s_pol_code_lo, s_pol_code_hi;
static sys_mutex_info* s_pol_mtx[POL_MTX];                 /* the group: mutexes locked at the sites */
static int       s_pol_nm;
static sys_mutex_info* s_pol_held[POL_MTX];                /* polite thread only: held from a site */
static int       s_pol_nheld;
static volatile uint64_t s_pol_tid;
static volatile unsigned long long s_pol_foreign_rel_us;   /* last release by another thread */
static volatile uint64_t s_pol_foreign_rel_tid;
static const ppu_context* volatile s_pol_foreign_ctx;      /* ... and that thread (static table / main) */
static unsigned long long s_pol_t_lock0;                   /* polite thread: start of its round */
static unsigned long long s_pol_deadline;                  /* ... and the end of its courtesy */
static int       s_pol_stretched = 1;
/* statistics (MUTEX_POLITE_LOG), guarded by s_pol_slk */
static volatile long s_pol_slk;
static struct {
    unsigned long long f_locks, f_waits, f_wait_us, f_wait_max, gap[10];
    unsigned long long p_locks, p_waits, p_wait_us, p_wait_max, p_caps, p_backoffs, p_hold_us, win;
} s_ps;
static const unsigned s_pol_gap_edge[9] = { 5, 10, 20, 50, 100, 200, 500, 1000, 5000 };

static void pol_parse(void)
{
    int n = 0;
    const char* e = getenv("MUTEX_POLITE");
    while (e && *e && n < POL_SITES) {
        char* end; unsigned long v = strtoul(e, &end, 16);
        if (end == e) break;
        if (v) s_pol_lr[n++] = (uint32_t)v;
        if (*end != ',') break;
        e = end + 1;
    }
    if ((e = getenv("MUTEX_POLITE_CODE")) != NULL) {
        char* end; unsigned long lo = strtoul(e, &end, 16);
        if (*end == '-') { unsigned long hi = strtoul(end + 1, NULL, 16); if (hi > lo) { s_pol_code_lo = (uint32_t)lo; s_pol_code_hi = (uint32_t)hi; } }
    }
    if ((e = getenv("MUTEX_POLITE_GRACE_US")) != NULL)   s_pol_grace_us = (unsigned)atoi(e);
    if ((e = getenv("MUTEX_POLITE_IN_US")) != NULL)      s_pol_in_us = (unsigned)atoi(e);
    if ((e = getenv("MUTEX_POLITE_CAP_US")) != NULL)     s_pol_cap_us = (unsigned)atoi(e);
    if ((e = getenv("MUTEX_POLITE_STRETCH_US")) != NULL) s_pol_stretch_us = (unsigned)atoi(e);
    if ((e = getenv("MUTEX_POLITE_LOG")) != NULL)        s_pol_log = (unsigned)atoi(e);
    s_pol_n = n;
    if (n) fprintf(stderr, "[mutex-polite] %d site(s), first 0x%08X, grace %u us, in code 0x%X-0x%X %u us, cap %u us%s\n",
                   n, s_pol_lr[0], s_pol_grace_us, s_pol_code_lo, s_pol_code_hi, s_pol_in_us, s_pol_cap_us,
                   s_pol_stretch_us ? " (STRETCH: measurement)" : "");
}

/* A destroyed mutex leaves the group (the game makes its FMOD system more than
 * once). Called with the table lock held. */
static void pol_forget(sys_mutex_info* m)
{
    for (int i = 0; i < s_pol_nm; i++)
        if (s_pol_mtx[i] == m) { s_pol_mtx[i] = s_pol_mtx[s_pol_nm - 1]; s_pol_nm--; break; }
    for (int i = 0; i < s_pol_nheld; i++)
        if (s_pol_held[i] == m) { s_pol_held[i] = s_pol_held[s_pol_nheld - 1]; s_pol_nheld--; break; }
    m->polite = 0;
}

static void pol_cpu_relax(void)
{
#if defined(__x86_64__) || defined(_M_X64) || defined(__i386__)
    __builtin_ia32_pause();
#endif
}

/* Held for a few memory writes only: nothing prints under it (pol_report hands its line back). */
static void pol_stats_lock(void)   { while (__atomic_exchange_n(&s_pol_slk, 1, __ATOMIC_ACQUIRE)) pol_cpu_relax(); }
static void pol_stats_unlock(void) { __atomic_store_n(&s_pol_slk, 0, __ATOMIC_RELEASE); }

/* called with the statistics lock held; fills `line` (written by the caller after the lock is given back) */
static int pol_report(unsigned long long now, char* line, size_t cap)
{
    if (!s_ps.win) s_ps.win = now;
    if (now - s_ps.win < 2000000) return 0;
    s_ps.win = now;
    snprintf(line, cap, "[mutex-polite] others: %llu locks, %llu waited %.1f ms (max %.2f); "
            "re-lock gaps us <5:%llu <10:%llu <20:%llu <50:%llu <100:%llu <200:%llu <500:%llu <1000:%llu <5000:%llu more:%llu | "
            "polite: %llu locks, held %.0f ms, %llu waited %.2f ms (max %.0f us, %llu at the cap, %llu step-backs)\n",
            s_ps.f_locks, s_ps.f_waits, s_ps.f_wait_us / 1000.0, s_ps.f_wait_max / 1000.0,
            s_ps.gap[0], s_ps.gap[1], s_ps.gap[2], s_ps.gap[3], s_ps.gap[4], s_ps.gap[5], s_ps.gap[6],
            s_ps.gap[7], s_ps.gap[8], s_ps.gap[9],
            s_ps.p_locks, s_ps.p_hold_us / 1000.0, s_ps.p_waits, s_ps.p_wait_us / 1000.0,
            (double)s_ps.p_wait_max, s_ps.p_caps, s_ps.p_backoffs);
    const unsigned long long w = s_ps.win;
    memset(&s_ps, 0, sizeof s_ps);
    s_ps.win = w;
    return 1;
}

static int pol_host_try(sys_mutex_info* m)
{
#ifdef _WIN32
    return TryEnterCriticalSection(&m->cs) != 0;
#else
    return pthread_mutex_trylock(&m->mtx) == 0;
#endif
}

static void pol_host_lock(sys_mutex_info* m)
{
#ifdef _WIN32
    EnterCriticalSection(&m->cs);
#else
    pthread_mutex_lock(&m->mtx);
#endif
}

static void pol_host_unlock(sys_mutex_info* m)
{
#ifdef _WIN32
    LeaveCriticalSection(&m->cs);
#else
    pthread_mutex_unlock(&m->mtx);
#endif
}

static uint32_t pol_rd32(uint32_t ea)
{
    const uint8_t* p = (const uint8_t*)vm_to_host(ea);
    return ((uint32_t)p[0] << 24) | ((uint32_t)p[1] << 16) | ((uint32_t)p[2] << 8) | p[3];
}

/* Is that thread inside the MUTEX_POLITE_CODE range: its last call site, or
 * one of the return addresses up its guest stack (it may be in a callback the
 * library made, e.g. the game's allocator). Read from another thread while it
 * runs: a stale frame only makes the answer a little late. */
static int pol_in_code(const ppu_context* fc)
{
    if (!fc || !s_pol_code_hi) return 0;
    const uint32_t lo = s_pol_code_lo, span = s_pol_code_hi - s_pol_code_lo;
    if ((uint32_t)fc->lr - lo < span) return 1;
    uint32_t sp = (uint32_t)fc->gpr[1];
    if (!vm_is_valid_addr(sp) || !vm_is_valid_addr(sp + 0x17)) return 0;
    if (pol_rd32(sp + 0x14) - lo < span) return 1;
    for (int d = 0; d < 24; d++) {
        const uint32_t prev = pol_rd32(sp + 4);
        if (prev <= sp || prev - sp > 0x10000 || !vm_is_valid_addr(prev + 0x17)) break;
        if (pol_rd32(prev + 0x14) - lo < span) return 1;
        sp = prev;
    }
    return 0;
}

/* The polite thread, holding none of its mutexes: let the others finish, until
 * s_pol_deadline at the latest. Returns the time it waited. */
static unsigned long long pol_wait(uint64_t me)
{
    extern unsigned long long ps3_qpc_us(void);
    const unsigned long long t0 = ps3_qpc_us();
    unsigned long long now = t0;
    int capped = 0;
    for (;;) {
        int busy = 0;
        for (int i = 0; i < s_pol_nm; i++) {
            const sys_mutex_info* g = s_pol_mtx[i];
            if (__atomic_load_n(&g->waiters, __ATOMIC_RELAXED) > 0 ||
                (g->lock_count > 0 && g->owner_tid != me)) { busy = 1; break; }
        }
        if (!busy) {
            const unsigned long long since = now - __atomic_load_n(&s_pol_foreign_rel_us, __ATOMIC_RELAXED);
            if (since >= s_pol_grace_us &&
                !(since < s_pol_in_us && pol_in_code(__atomic_load_n(&s_pol_foreign_ctx, __ATOMIC_RELAXED))))
                break;
        }
        if (now >= s_pol_deadline) { capped = 1; break; }
        for (int k = 0; k < 16; k++) pol_cpu_relax();
        now = ps3_qpc_us();
    }
    if (s_pol_log) {
        pol_stats_lock();
        if (now != t0) { s_ps.p_waits++; s_ps.p_wait_us += now - t0; if (now - t0 > s_ps.p_wait_max) s_ps.p_wait_max = now - t0; }
        s_ps.p_caps += (unsigned)capped;
        pol_stats_unlock();
    }
    return now - t0;
}

/* Called at the top of sys_mutex_lock. Returns 1 when the caller is another
 * thread asking for a polite mutex (its wait is timed for the log); *site is
 * the index of the polite site the call comes from, or stays -1. */
static int pol_before_lock(sys_mutex_info* m, uint64_t tid, uint32_t lr, unsigned long long* t_req, int* site)
{
    extern unsigned long long ps3_qpc_us(void);
    for (int i = 0; i < s_pol_n; i++) {
        if (lr != s_pol_lr[i]) continue;
        if (!m->polite) {
            mtx_table_lock();
            if (!m->polite && s_pol_nm < POL_MTX) { s_pol_mtx[s_pol_nm] = m; m->polite = 1; s_pol_nm++; }
            mtx_table_unlock();
        }
        __atomic_store_n(&s_pol_tid, tid, __ATOMIC_RELAXED);
        *site = i;
        if (i == 0 && m->lock_count == 0) {
            /* a new round of locks */
            const unsigned long long t0 = ps3_qpc_us();
            s_pol_deadline = t0 + s_pol_cap_us;
            const unsigned long long w = pol_wait(tid);
            s_pol_t_lock0 = t0 + w;
            s_pol_stretched = 0;
            if (s_pol_log >= 3) {
                const ppu_context* fc = __atomic_load_n(&s_pol_foreign_ctx, __ATOMIC_RELAXED);
                fprintf(stderr, "[mutex-polite-tl] %llu polite lock (waited %llu us) since %llu in %d lr %08X sp %08X\n", t0 + w, w,
                        t0 + w - s_pol_foreign_rel_us, pol_in_code(fc), fc ? (uint32_t)fc->lr : 0, fc ? (uint32_t)fc->gpr[1] : 0);
            }
            if (s_pol_log) { char line[700]; pol_stats_lock(); s_ps.p_locks++; const int say = pol_report(t0 + w, line, sizeof line); pol_stats_unlock(); if (say) fputs(line, stderr); }
        }
        return 0;
    }
    if (!m->polite || !s_pol_log || tid == s_pol_tid) return 0;
    *t_req = ps3_qpc_us();
    return 1;
}

/* A polite site: take the mutex only when it is free, never queue behind
 * another thread's section (the thread would get it the moment that section
 * ends, in the middle of the other thread's burst). Returns 1 with the host
 * mutex taken, or 0 for the ordinary blocking lock (the courtesy is used up,
 * or the state is unusual). */
static int pol_lock_site(sys_mutex_info* m, uint64_t me)
{
    extern unsigned long long ps3_qpc_us(void);
    if (m->lock_count > 0 && m->owner_tid == me) return 0;       /* recursive re-entry */
    for (int round = 0; round < 16; round++) {
        if (pol_host_try(m)) return 1;
        if (ps3_qpc_us() >= s_pol_deadline) return 0;
        for (int i = 0; i < s_pol_nheld; i++)
            if (s_pol_held[i] == m || s_pol_held[i]->owner_tid != me || s_pol_held[i]->lock_count != 1) return 0;
        /* Step back: nothing listed stays held while the other thread works. */
        for (int i = s_pol_nheld - 1; i >= 0; i--) {
            sys_mutex_info* h = s_pol_held[i];
            h->lock_count = 0; h->owner_tid = 0;
            pol_host_unlock(h);
        }
        const unsigned long long w = pol_wait(me);
        for (int i = 0; i < s_pol_nheld; i++) {
            sys_mutex_info* h = s_pol_held[i];
            pol_host_lock(h);
            h->owner_tid = me; h->lock_count = 1;
        }
        if (s_pol_log >= 3) fprintf(stderr, "[mutex-polite-tl] %llu polite step-back (waited %llu us)\n", ps3_qpc_us(), w);
        if (s_pol_log) { pol_stats_lock(); s_ps.p_backoffs++; pol_stats_unlock(); }
    }
    return 0;
}

/* MUTEX_POLITE_LOG=4: the polite thread's own call chain at its first site,
 * the first few rounds (who drives the long hold), and with
 * MUTEX_POLITE_PEEK=<hex addr> sixteen guest words from there. */
static void pol_bt_self(const ppu_context* ctx)
{
    static int n;
    if (n >= 4) return;
    n++;
    char line[200]; int o = 0;
    uint32_t sp = (uint32_t)ctx->gpr[1];
    for (int d = 0; d < 14 && vm_is_valid_addr(sp) && vm_is_valid_addr(sp + 0x17); d++) {
        const uint32_t prev = pol_rd32(sp + 4);
        if (prev <= sp || prev - sp > 0x100000 || !vm_is_valid_addr(prev + 0x17)) break;
        o += snprintf(line + o, sizeof line - (size_t)o, " %08X", pol_rd32(prev + 0x14));
        sp = prev;
    }
    line[o] = 0;
    fprintf(stderr, "[mutex-polite-self] tid %llu lr %08X r3 %08X r4 %08X <-%s%c", (unsigned long long)ctx->thread_id,
            (uint32_t)ctx->lr, (uint32_t)ctx->gpr[3], (uint32_t)ctx->gpr[4], line, 10);
    const char* e = getenv("MUTEX_POLITE_PEEK");
    const uint32_t a = e ? (uint32_t)strtoul(e, NULL, 16) : 0;
    if (a && vm_is_valid_addr(a) && vm_is_valid_addr(a + 63)) {
        o = 0;
        for (int i = 0; i < 16; i++) o += snprintf(line + o, sizeof line - (size_t)o, " %08X", pol_rd32(a + 4u * (uint32_t)i));
        fprintf(stderr, "[mutex-polite-self] peek %08X:%s%c", a, line, 10);
    }
}

static void pol_after_foreign_lock(const ppu_context* ctx, unsigned long long t_req)
{
    extern unsigned long long ps3_qpc_us(void);
    const uint64_t tid = ctx->thread_id;
    const unsigned long long now = ps3_qpc_us(), w = now - t_req;
    if (s_pol_log >= 3) {
        /* MUTEX_POLITE_LOG=3: every lock by another thread, as a timeline. */
        uint32_t sp = (uint32_t)ctx->gpr[1], c[3] = { 0, 0, 0 };
        for (int d = 0; d < 3 && sp >= 0x10000; d++) {
            uint32_t prev = pol_rd32(sp + 4);
            if (prev <= sp || prev - sp > 0x100000) break;
            c[d] = pol_rd32(prev + 0x14); sp = prev;
        }
        fprintf(stderr, "[mutex-polite-tl] %llu tid %llu lr %08X <- %08X %08X %08X wait %llu us\n",
                t_req, (unsigned long long)tid, (uint32_t)ctx->lr, c[0], c[1], c[2], w);
    }
    if (s_pol_log >= 2 && w >= 500) {
        /* MUTEX_POLITE_LOG=2: who waited -- the guest return addresses up the
         * stack (back chain at sp+0, a frame's saved lr at +0x10). */
        static volatile long n;
        if (__atomic_add_fetch(&n, 1, __ATOMIC_RELAXED) <= 3000) {
            char line[256]; int o = 0;
            uint32_t sp = (uint32_t)ctx->gpr[1];
            for (int d = 0; d < 12 && sp >= 0x10000 && o < 230; d++) {
                uint32_t prev = pol_rd32(sp + 4);
                if (prev <= sp || prev - sp > 0x100000) break;
                o += snprintf(line + o, sizeof line - (size_t)o, " %08X", pol_rd32(prev + 0x14));
                sp = prev;
            }
            fprintf(stderr, "[mutex-polite-bt] tid %llu %.2f ms lr %08X <-%s\n",
                    (unsigned long long)tid, w / 1000.0, (uint32_t)ctx->lr, line);
        }
    }
    pol_stats_lock();
    s_ps.f_locks++;
    if (w >= 100) { s_ps.f_waits++; s_ps.f_wait_us += w; if (w > s_ps.f_wait_max) s_ps.f_wait_max = w; }
    if (s_pol_foreign_rel_tid == tid && s_pol_foreign_rel_us) {
        const unsigned long long gap = t_req - s_pol_foreign_rel_us;
        int b = 0;
        while (b < 9 && gap >= s_pol_gap_edge[b]) b++;
        s_ps.gap[b]++;
    }
    pol_stats_unlock();
}

/* Called in sys_mutex_unlock for a polite mutex, before the host release. */
static void pol_before_unlock(sys_mutex_info* m, const ppu_context* ctx)
{
    const uint64_t tid = ctx->thread_id;
    if (tid != s_pol_tid) __atomic_store_n(&s_pol_foreign_ctx, ctx, __ATOMIC_RELAXED);
    extern unsigned long long ps3_qpc_us(void);
    if (tid != s_pol_tid) {
        if (m->lock_count == 0) {
            __atomic_store_n(&s_pol_foreign_rel_tid, tid, __ATOMIC_RELAXED);
            __atomic_store_n(&s_pol_foreign_rel_us, ps3_qpc_us(), __ATOMIC_RELAXED);
        }
        return;
    }
    if (m->lock_count != 0) return;
    for (int i = 0; i < s_pol_nheld; i++)
        if (s_pol_held[i] == m) { s_pol_held[i] = s_pol_held[s_pol_nheld - 1]; s_pol_nheld--; break; }
    if (s_pol_stretched) return;
    s_pol_stretched = 1;                    /* once per lock round: at the first release */
    if (s_pol_log >= 3) fprintf(stderr, "[mutex-polite-tl] %llu polite unlock\n", ps3_qpc_us());
    unsigned long long now = ps3_qpc_us();
    while (s_pol_stretch_us && now - s_pol_t_lock0 < s_pol_stretch_us) {
        for (int k = 0; k < 32; k++) pol_cpu_relax();
        now = ps3_qpc_us();
    }
    if (s_pol_log) { pol_stats_lock(); s_ps.p_hold_us += now - s_pol_t_lock0; pol_stats_unlock(); }
}

int64_t sys_mutex_lock(ppu_context* ctx)
{
    uint32_t mutex_id    = LV2_ARG_U32(ctx, 0);
    uint64_t timeout_us  = LV2_ARG_U64(ctx, 1);
    /* lv2_usec_deadline multiplies by the QPC frequency in 64 bits, which wraps
     * for a timeout past about 1.8e12 us (21 days at 10 MHz) and lands on an
     * arbitrary deadline: 2^63, say, comes out as "already passed" and times
     * out at once. Anything beyond 2^40 us (12.7 days) is indistinguishable
     * from waiting forever, so treat it as that. */
    if (timeout_us > (1ull << 40)) timeout_us = 0;
    if (mutex_id == 0 || mutex_id > SYS_MUTEX_MAX)
        return (int64_t)(int32_t)CELL_ESRCH;

    sys_mutex_info* m = &g_sys_mutexes[mutex_id - 1];
    if (!m->active)
        return (int64_t)(int32_t)CELL_ESRCH;

    uint64_t caller_tid = ctx->thread_id;

    /* Check for deadlock on non-recursive mutex */
    if (!m->recursive && m->owner_tid == caller_tid && m->lock_count > 0) {
        return (int64_t)(int32_t)CELL_EDEADLK;
    }

    if (s_pol_n < 0) pol_parse();
    unsigned long long pol_t_req = 0;
    int pol_site = -1;
    const int pol_foreign = s_pol_n > 0 ? pol_before_lock(m, caller_tid, (uint32_t)ctx->lr, &pol_t_req, &pol_site) : 0;
    /* A polite site: take the mutex only if it is free, else step back. */
    if (pol_site == 0 && s_pol_log >= 4) pol_bt_self(ctx);
    const int pol_have = (pol_site >= 0 && timeout_us == 0) ? pol_lock_site(m, caller_tid) : 0;

    __atomic_add_fetch(&m->waiters, 1, __ATOMIC_SEQ_CST);   /* see sys_mutex_destroy */
    static int s_slow = -1;
    if (s_slow < 0) { const char* e = getenv("MUTEX_SLOW"); s_slow = e && *e && *e != '0'; }
    extern unsigned long long ps3_qpc_us(void);
    const uint64_t own0 = m->owner_tid; const uint32_t own_lr0 = m->lock_lr;
    const unsigned long long t_w0 = s_slow ? ps3_qpc_us() : 0;
    if (pol_have) goto pol_locked;
#ifdef _WIN32
    if (timeout_us == 0) {
        /* Infinite wait */
        EnterCriticalSection(&m->cs);
    } else {
        /* Timed lock via TryEnterCriticalSection to a QPC deadline. The old
         * GetTickCount/Sleep(1) loop measured elapsed time in ~15.6 ms ticks
         * and slept a full tick per retry, overshooting sub-ms timeouts by
         * orders of magnitude. Yield (not Sleep) for sub-ms timeouts so the
         * holder can run; Sleep(1) only for waits long enough to absorb it.
         * Safe to poll: TryEnterCriticalSection's success IS the atomic
         * acquire, so there's no separate signal to miss between polls. */
        int64_t deadline = lv2_usec_deadline(timeout_us);
        while (!TryEnterCriticalSection(&m->cs)) {
            if (lv2_deadline_passed(deadline)) {
                __atomic_sub_fetch(&m->waiters, 1, __ATOMIC_SEQ_CST);
                return (int64_t)(int32_t)CELL_ETIMEDOUT;
            }
            if (timeout_us < 1000) SwitchToThread();
            else                   Sleep(1);
        }
    }
#else
    static int s_watch = -1;
    if (s_watch < 0) { const char* e = getenv("MUTEX_WATCH"); s_watch = e ? atoi(e) : 0; }
    if (timeout_us == 0 && s_watch == 2) {
        /* MUTEX_WATCH=2: the wait stays a real blocking lock (the polling of
         * =1 changes the timing enough to hide some hangs), and a reporter
         * thread names every waiter older than 5 s and the mutex's owner. */
        int slot = mutex_watch_enter(caller_tid, mutex_id, (uint32_t)ctx->lr);
        pthread_mutex_lock(&m->mtx);
        mutex_watch_leave(slot);
    } else if (timeout_us == 0 && s_watch) {
        /* MUTEX_WATCH=1: an infinite lock waits in 5 s slices and says who it
         * is waiting on, so a guest deadlock names its two threads. */
        unsigned waited = 0;
        for (;;) {
            struct timespec ts;
            clock_gettime(CLOCK_REALTIME, &ts);
            ts.tv_sec += 5;
            if (pthread_mutex_timedlock(&m->mtx, &ts) == 0) break;
            waited += 5;
            fprintf(stderr, "[mutex] tid=%llu waiting %us on mutex %u '%.8s' "
                    "owner tid=%llu count=%u lr=0x%08X\n",
                    (unsigned long long)caller_tid, waited, mutex_id, m->name,
                    (unsigned long long)m->owner_tid, (unsigned)m->lock_count,
                    (uint32_t)ctx->lr);
        }
    } else if (timeout_us == 0) {
        pthread_mutex_lock(&m->mtx);
    } else if (pthread_mutex_trylock(&m->mtx) == 0) {
        /* a timed lock tries first: a free mutex costs no clock read (the game's heap lock
         * is timed, ~50 locks a frame on the PS5 main thread, where a clock read is a system
         * call). Same outcome as the timed lock taking it at once. */
    } else {
        struct timespec ts;
        clock_gettime(CLOCK_REALTIME, &ts);
        ts.tv_sec  += (time_t)(timeout_us / 1000000);
        ts.tv_nsec += (long)((timeout_us % 1000000) * 1000);
        if (ts.tv_nsec >= 1000000000L) {
            ts.tv_sec++;
            ts.tv_nsec -= 1000000000L;
        }
        int rc = pthread_mutex_timedlock(&m->mtx, &ts);
        if (rc == ETIMEDOUT) {
            __atomic_sub_fetch(&m->waiters, 1, __ATOMIC_SEQ_CST);
            return (int64_t)(int32_t)CELL_ETIMEDOUT;
        }
    }
#endif
pol_locked:
    /* Owner first: a MUTEX_POLITE watcher must not see "no owner, no waiter"
     * between the two. */
    m->owner_tid = caller_tid;
    m->lock_count++;
    m->lock_lr = (uint32_t)ctx->lr;
    __atomic_sub_fetch(&m->waiters, 1, __ATOMIC_SEQ_CST);

    if (pol_site >= 0 && m->lock_count == 1 && s_pol_nheld < POL_MTX) s_pol_held[s_pol_nheld++] = m;
    if (s_slow) mutex_slow_note(mutex_id, m->name, caller_tid, (uint32_t)ctx->lr, own0, own_lr0, ps3_qpc_us() - t_w0);
    if (pol_foreign) pol_after_foreign_lock(ctx, pol_t_req);
    return CELL_OK;
}

/* ---------------------------------------------------------------------------
 * sys_mutex_trylock
 *
 * r3 = mutex_id
 * -----------------------------------------------------------------------*/
int64_t sys_mutex_trylock(ppu_context* ctx)
{
    uint32_t mutex_id = LV2_ARG_U32(ctx, 0);

    if (mutex_id == 0 || mutex_id > SYS_MUTEX_MAX)
        return (int64_t)(int32_t)CELL_ESRCH;

    sys_mutex_info* m = &g_sys_mutexes[mutex_id - 1];
    if (!m->active)
        return (int64_t)(int32_t)CELL_ESRCH;

    uint64_t caller_tid = ctx->thread_id;

    /* Recursive re-entry. MUST still acquire the host primitive: unlock
     * calls LeaveCriticalSection unconditionally per guest unlock, so every
     * guest lock (including a recursive re-entry) must Enter exactly once
     * or the Enter/Leave pairing breaks: the paired unlock releases the CS
     * while the guest logically still holds the mutex, and the final
     * unlock calls Leave on a non-held CS (undefined behavior, corrupts
     * the CS and causes random forever-blocks on later Enters).
     * EnterCriticalSection by the current owner is itself recursive and
     * never blocks, so this is safe and cheap. */
    if (m->recursive && m->owner_tid == caller_tid && m->lock_count > 0) {
#ifdef _WIN32
        EnterCriticalSection(&m->cs);
#else
        /* Same reasoning, and it applies here: create() gives a recursive
         * guest mutex a PTHREAD_MUTEX_RECURSIVE host mutex, so the owner
         * re-locking it bumps the host recursion count and never blocks.
         * The comment this replaces claimed the host mutex was the default
         * non-recursive kind and skipped the lock, which left one host
         * acquisition behind two guest ones: the first guest unlock then
         * dropped the host mutex entirely and another thread could enter
         * while the guest still believed it held the mutex. */
        pthread_mutex_lock(&m->mtx);
#endif
        m->lock_count++;
        return CELL_OK;
    }

    /* A non-recursive mutex the caller already holds is EDEADLK, as in
     * sys_mutex_lock above. Without this the host try-acquire below SUCCEEDS --
     * a CRITICAL_SECTION (and a recursive pthread mutex) is always re-enterable
     * by its owner -- so the guest was told it had taken a second level of a
     * mutex that has none. */
    if (!m->recursive && m->owner_tid == caller_tid && m->lock_count > 0)
        return (int64_t)(int32_t)CELL_EDEADLK;

#ifdef _WIN32
    if (!TryEnterCriticalSection(&m->cs)) {
        return (int64_t)(int32_t)CELL_EBUSY;
    }
#else
    int rc = pthread_mutex_trylock(&m->mtx);
    if (rc != 0) {
        return (int64_t)(int32_t)CELL_EBUSY;
    }
#endif

    m->owner_tid = caller_tid;
    m->lock_count++;
    return CELL_OK;
}

/* ---------------------------------------------------------------------------
 * sys_mutex_unlock
 *
 * r3 = mutex_id
 * -----------------------------------------------------------------------*/
int64_t sys_mutex_unlock(ppu_context* ctx)
{
    uint32_t mutex_id = LV2_ARG_U32(ctx, 0);

    if (mutex_id == 0 || mutex_id > SYS_MUTEX_MAX)
        return (int64_t)(int32_t)CELL_ESRCH;

    sys_mutex_info* m = &g_sys_mutexes[mutex_id - 1];
    if (!m->active)
        return (int64_t)(int32_t)CELL_ESRCH;

    uint64_t caller_tid = ctx->thread_id;

    if (m->owner_tid != caller_tid) {
        /* Real lv2 returns EPERM for a non-owner unlock (RPCS3
         * sys_mutex.h's lv2_mutex::try_unlock, oracle, no code copied:
         * "if (it.owner != cpu.id) return CELL_EPERM;"), not a made up
         * CELL_EMUTEX_NOT_OWNED code that guest branches on this
         * contract would never match. */
        return (int64_t)(int32_t)CELL_EPERM;
    }

    m->lock_count--;
    if (m->polite) pol_before_unlock(m, ctx);
    if (m->lock_count == 0) {
        m->owner_tid = 0;
    }

#ifdef _WIN32
    LeaveCriticalSection(&m->cs);
#else
    pthread_mutex_unlock(&m->mtx);
#endif

    return CELL_OK;
}

/* ---------------------------------------------------------------------------
 * Registration
 * -----------------------------------------------------------------------*/
void sys_mutex_init(lv2_syscall_table* tbl)
{
    memset(g_sys_mutexes, 0, sizeof(g_sys_mutexes));

#ifdef _WIN32
    if (!s_mtx_table_lock_init) {
        InitializeCriticalSection(&s_mtx_table_lock);
        s_mtx_table_lock_init = 1;
    }
#endif

    lv2_syscall_register(tbl, SYS_MUTEX_CREATE,  sys_mutex_create);
    lv2_syscall_register(tbl, SYS_MUTEX_DESTROY, sys_mutex_destroy);
    lv2_syscall_register(tbl, SYS_MUTEX_LOCK,    sys_mutex_lock);
    lv2_syscall_register(tbl, SYS_MUTEX_TRYLOCK, sys_mutex_trylock);
    lv2_syscall_register(tbl, SYS_MUTEX_UNLOCK,  sys_mutex_unlock);
}
