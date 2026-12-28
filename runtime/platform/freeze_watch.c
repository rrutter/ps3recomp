/*
 * freeze_watch.c -- says where every thread is when the game stops flipping.
 *
 * Flight 216's freeze silenced the watchdog the title had: it printed through stderr, whose lock a stuck thread held. This one shares
 * nothing with the game: its file is opened at start and written with write(2) from a static buffer, its priority may be above the
 * game's, it allocates nothing, and it only tries locks, it never waits for one.
 *
 * The report, most useful part first:
 *   1. every named thread: name and place in the program. Each gets one signal; its handler notes the instruction pointer and the first
 *      words on its stack that point into the program. A thread that does not answer within half a second got no CPU: on a machine
 *      where equal priorities take no turns (the PS5) that is itself the finding. "anchor" is the address of ps3_thread_place, to take
 *      the load address out (scripts/ps5/prof_resolve.py does the same for profiles).
 *   2. the guest side: PPU threads, event queues, SPU tasks, SPU contexts.
 * PS3_FREEZE_WATCH_TEST=<n>: takes the stderr lock for good at the n-th second, to prove that a report still comes out.
 */
#ifndef _GNU_SOURCE
#define _GNU_SOURCE
#endif
#include "freeze_watch.h"
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#ifdef _WIN32
void ps3_rep(const char* fmt, ...) { va_list a; va_start(a, fmt); vfprintf(stderr, fmt, a); va_end(a); }
void ps3_rep_flush(void) { fflush(stderr); }
void ps3_freeze_register(const char* name) { (void)name; }
int ps3_freeze_watch_start(const char* path, int secs, int prio, unsigned (*flips)(void), void (*extra)(void))
{ (void)path; (void)secs; (void)prio; (void)flips; (void)extra; return -1; }
#else
#include <fcntl.h>
#include <pthread.h>
#include <sched.h>
#include <signal.h>
#include <stdint.h>
#include <ucontext.h>
#include <unistd.h>

extern void ps3_thread_place(const char* name);
extern void ppu_report_guest_lrs(void);
extern void sys_event_queue_dump(void);
extern void spu_taskset_dump(void);
extern void spu_ctx_census(void);

/* ---- output ---- */
static int s_fd = -1;
static pthread_t s_thr;
static volatile int s_on;                      /* the watch runs: s_thr and s_fd are set */
static char s_buf[32 << 10]; static size_t s_len;
static void out_flush(void)
{
    for (size_t o = 0; o < s_len; ) { const ssize_t n = write(s_fd, s_buf + o, s_len - o); if (n <= 0) break; o += (size_t)n; }
    s_len = 0;
}
static int mine(void) { return s_on && pthread_equal(pthread_self(), s_thr); }
void ps3_rep(const char* fmt, ...)
{
    va_list a; va_start(a, fmt);
    if (!mine()) { vfprintf(stderr, fmt, a); va_end(a); return; }
    if (sizeof s_buf - s_len < 4096) out_flush();
    const int n = vsnprintf(s_buf + s_len, sizeof s_buf - s_len, fmt, a);
    va_end(a);
    if (n > 0) { s_len += (size_t)n; if (s_len >= sizeof s_buf) s_len = sizeof s_buf - 1; }
}
void ps3_rep_flush(void) { if (mine()) out_flush(); else fflush(stderr); }

/* ---- the threads ---- */
#define FZ_MAX 1024
#define FZ_W   6
static struct { pthread_t t; char name[28]; volatile int used; volatile int ans; uint64_t top, pc, w[FZ_W]; } s_t[FZ_MAX];   /* used: 0 free, 1 being filled, 2 in use */
static volatile int s_hi;                      /* slots ever used */
static volatile uint32_t s_full;               /* threads that found no slot */
static pthread_mutex_t s_end = PTHREAD_MUTEX_INITIALIZER;   /* held for one store, or one round of signals: an id is never signalled after its end */
static pthread_key_t s_key; static pthread_once_t s_once = PTHREAD_ONCE_INIT; static int s_key_ok;
static uint64_t s_lo, s_hi_pc;
static void t_end(void* v)
{
    pthread_mutex_lock(&s_end);
    __atomic_store_n(&s_t[(int)(intptr_t)v - 1].used, 0, __ATOMIC_RELEASE);
    pthread_mutex_unlock(&s_end);
}
static void key_init(void) { s_key_ok = pthread_key_create(&s_key, t_end) == 0; }
void ps3_freeze_register(const char* name)
{
    if (!s_on || !name) return;
    pthread_once(&s_once, key_init);
    if (!s_key_ok) return;
    volatile uint64_t here = 0;
    int k = (int)(intptr_t)pthread_getspecific(s_key) - 1;       /* a thread that takes a new name keeps its slot */
    if (k < 0) {
        for (k = 0; k < FZ_MAX; k++) { int z = 0; if (!s_t[k].used && __atomic_compare_exchange_n(&s_t[k].used, &z, 1, 0, __ATOMIC_ACQ_REL, __ATOMIC_RELAXED)) break; }
        if (k == FZ_MAX) { __atomic_add_fetch(&s_full, 1, __ATOMIC_RELAXED); return; }
        s_t[k].t = pthread_self(); s_t[k].top = (uint64_t)(uintptr_t)&here;
        if (pthread_setspecific(s_key, (void*)(intptr_t)(k + 1))) { __atomic_store_n(&s_t[k].used, 0, __ATOMIC_RELEASE); return; }
        int h = __atomic_load_n(&s_hi, __ATOMIC_RELAXED);
        while (h < k + 1 && !__atomic_compare_exchange_n(&s_hi, &h, k + 1, 0, __ATOMIC_RELEASE, __ATOMIC_RELAXED)) { }
    }
    size_t n = 0; for (; name[n] && n < sizeof s_t[k].name - 1; n++) s_t[k].name[n] = name[n];
    s_t[k].name[n] = 0;
    __atomic_store_n(&s_t[k].used, 2, __ATOMIC_RELEASE);
}
static void on_sig(int sig, siginfo_t* si, void* ucv)
{
    (void)sig; (void)si;
    const pthread_t me = pthread_self();
    const int n = __atomic_load_n(&s_hi, __ATOMIC_ACQUIRE);
    int k = 0; while (k < n && !(s_t[k].used == 2 && pthread_equal(s_t[k].t, me))) k++;
    if (k == n) return;
#if defined(__linux__) && defined(__x86_64__)
    const uint64_t pc = (uint64_t)((ucontext_t*)ucv)->uc_mcontext.gregs[REG_RIP], sp = (uint64_t)((ucontext_t*)ucv)->uc_mcontext.gregs[REG_RSP];
#elif defined(__FreeBSD__) || defined(__PROSPERO__)
    const uint64_t pc = (uint64_t)((ucontext_t*)ucv)->uc_mcontext.mc_rip, sp = (uint64_t)((ucontext_t*)ucv)->uc_mcontext.mc_rsp;
#else
    (void)ucv; const uint64_t pc = 0, sp = 0;
#endif
    s_t[k].pc = pc;
    int g = 0; const uint64_t top = s_t[k].top;
    if (sp && top > sp && top - sp < (16u << 20))                /* only stack that is certainly mapped: up to where the thread signed in */
        for (uint64_t a = (sp + 7) & ~7ull, e = a + 256 * 8; a + 8 <= top && a < e && g < FZ_W; a += 8) {
            const uint64_t v = *(const uint64_t*)(uintptr_t)a;
            if (v >= s_lo && v < s_hi_pc) s_t[k].w[g++] = v;
        }
    while (g < FZ_W) s_t[k].w[g++] = 0;
    __atomic_store_n(&s_t[k].ans, 1, __ATOMIC_RELEASE);
}
static void report_threads(void)
{
    struct sigaction sa, old; memset(&sa, 0, sizeof sa);
    sa.sa_sigaction = on_sig; sa.sa_flags = SA_SIGINFO | SA_RESTART; sigemptyset(&sa.sa_mask);
    const int n = __atomic_load_n(&s_hi, __ATOMIC_ACQUIRE);
    int got = 0, all = 0;
    ps3_rep("[freeze] anchor %llx (ps3_thread_place)\n", (unsigned long long)(uintptr_t)&ps3_thread_place);
    if (sigaction(SIGUSR1, &sa, &old) != 0) { ps3_rep("[freeze] no signal handler: no positions\n"); return; }
    int lk = -1; for (int i = 0; i < 100 && (lk = pthread_mutex_trylock(&s_end)) != 0; i++) usleep(1000);
    if (lk == 0) {
        for (int k = 0; k < n; k++) { s_t[k].ans = 0; if (__atomic_load_n(&s_t[k].used, __ATOMIC_ACQUIRE) == 2) { all++; pthread_kill(s_t[k].t, SIGUSR1); } }
        pthread_mutex_unlock(&s_end);
    } else ps3_rep("[freeze] a thread is stuck while ending: no positions\n");
    usleep(500000);
    for (int k = 0; k < n; k++) {
        if (s_t[k].used != 2) continue;
        if (!__atomic_load_n(&s_t[k].ans, __ATOMIC_ACQUIRE)) { ps3_rep("[freeze] thread %d '%s': NO ANSWER (gets no CPU, or is inside the system)\n", k, s_t[k].name); continue; }
        got++;
        ps3_rep("[freeze] thread %d '%s': pc %llx |", k, s_t[k].name, (unsigned long long)s_t[k].pc);
        for (int i = 0; i < FZ_W && s_t[k].w[i]; i++) ps3_rep(" %llx", (unsigned long long)s_t[k].w[i]);
        ps3_rep("\n");
    }
    ps3_rep("[freeze] %d named threads, %d answered; %u found no place in the table\n", all, got, s_full);
    /* the handler stays: a thread that gets a CPU only now would end the program on the default action */
    out_flush();
}

/* ---- the watch ---- */
static struct { char path[160]; int secs, prio, test; unsigned (*flips)(void); void (*extra)(void); } s_a;
static void* hold_stderr(void* a) { (void)a; flockfile(stderr); for (;;) sleep(1000); return 0; }
static void* watch(void* arg)
{
    (void)arg;
    if (s_a.prio > 0) {
        struct sched_param sp; memset(&sp, 0, sizeof sp); sp.sched_priority = s_a.prio;
        const int rc = pthread_setschedparam(pthread_self(), SCHED_FIFO, &sp);
        printf("[freeze] watch at FIFO priority %d: %s (%d)\n", s_a.prio, rc ? "FAILED, stays as it was" : "ok", rc);
    }
    unsigned last = s_a.flips(); int still = 0, reported = 0;
    for (int sec = 1; ; sec++) {
        sleep(1);
        if (s_a.test && sec == s_a.test) { pthread_t h; if (!pthread_create(&h, 0, hold_stderr, 0)) pthread_detach(h); }
        const unsigned now = s_a.flips();
        if (now != last) {
            if (reported) { ps3_rep("[freeze] flips resumed after %d s (flip %u)\n", still, now); out_flush(); }
            last = now; still = 0; reported = 0;
            continue;
        }
        if (!now) continue;                    /* not started yet */
        still++;
        if (still == s_a.secs || still == s_a.secs + 5 || still == s_a.secs + 60) {
            { const char* e = getenv("HS_FLIGHT"); if (e && *e) ps3_rep("[freeze] FLIGHT %s froze at second %d of this run\n", e, sec - still); }
            ps3_rep("[freeze] ==== no guest flip for %d s (flip %u), second %d of this run\n", still, now, sec); out_flush();
            report_threads();
            if (still == s_a.secs + 60) continue;
            if (!reported) { ppu_report_guest_lrs(); out_flush(); sys_event_queue_dump(); out_flush(); }
            spu_taskset_dump(); out_flush();
            spu_ctx_census(); out_flush();
            if (!reported && s_a.extra) { s_a.extra(); out_flush(); }
            ps3_rep("[freeze] ==== end of this report\n"); out_flush();
            reported = 1;
        }
    }
    return 0;
}
int ps3_freeze_watch_start(const char* path, int secs, int prio, unsigned (*flips)(void), void (*extra)(void))
{
    if (s_fd >= 0 || !path || !flips) return -1;
    const int fd = open(path, O_WRONLY | O_CREAT | O_TRUNC, 0666);
    if (fd < 0) return -1;
    snprintf(s_a.path, sizeof s_a.path, "%s", path);
    s_a.secs = secs > 2 ? secs : 2; s_a.prio = prio; s_a.flips = flips; s_a.extra = extra;
    { const char* e = getenv("PS3_FREEZE_WATCH_TEST"); s_a.test = e ? atoi(e) : 0; }
    { const uint64_t a = (uint64_t)(uintptr_t)&ps3_thread_place; s_lo = a > 0x20100000ull ? a - 0x20000000ull : 0x100000ull; s_hi_pc = a + 0x20000000ull; }
    s_fd = fd;
    if (pthread_create(&s_thr, 0, watch, 0) != 0) { s_fd = -1; close(fd); return -1; }
    pthread_detach(s_thr);
    __atomic_store_n(&s_on, 1, __ATOMIC_RELEASE);
    return 0;
}
#endif
