/*
 * ps3_thread_place: keep the critical host threads together on one CPU die
 * (PS3_THREAD_PIN=1; called by ps3_thread_name with the thread's name).
 *
 * Every SPU job hand-off moves the job list's cache lines between the PPU main
 * thread and the SPURS workers; on a CPU with two dies (Ryzen 9950X: two
 * 8-core CCDs, each its own L3) a line crossing dies costs several times a
 * same-die transfer, and the scheduler is free to scatter the threads. With
 * the switch on, the threads the frame waits on get one physical core each
 * (both SMT siblings) on the first L3 domain (PS3_THREAD_PIN=2: the same
 * threads share that whole die, any core of it -- the scheduler still picks):
 *     core 0  "spurs kernel"   (light; core 0 also takes the system interrupts)
 *     core 1  "ppu main"
 *     core 2  "rsx frame"      (the present / FIFO drain thread, port main.cpp)
 *     core 3+ "spurs pm"       (the SPURS workers, in start order)
 * and every other named thread (audio, FMOD, the game's other PPU threads,
 * timers, ...) is kept OFF that die when there is another. Unnamed threads
 * (driver, OS) are left alone. The layout is read from Windows, nothing is
 * hard-coded; with one L3 domain the critical threads still get their own
 * cores and the rest run anywhere. PS3_THREAD_PIN_LOG=1 prints the placement.
 * PS3_THREAD_PIN=auto: as 1, but only when that domain has eight cores, one for each of those threads
 * (three and the five workers). With fewer, the workers share what is left while other cores idle, and
 * the scheduler does better by itself. =1 asks for the placement on four cores and up.
 *
 * CPUs with fast and slow cores (Intel's P and E cores, Windows' EfficiencyClass): only the cores of the highest
 * class count and only they are given out. Without this a 6P+8E CPU had two workers tied to slow cores, a laptop
 * with 2P+8E the render thread and all five workers. Where all cores are of one class nothing changes.
 * PS3_THREAD_PIN_LAYOUT=<test>: a made-up CPU instead of this one, groups of cores with a shared L3 divided by '|',
 * in each "<cores>x<logical CPUs>P" or "...E" with commas, numbered in that order ("6x2P,8x1E" = i5-13600K). The
 * decision is printed and nothing is tied to anything.
 */
#ifdef _WIN32
#include <windows.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static KAFFINITY s_core[64];      /* group-0 physical cores, ascending */
static BYTE s_class[64];          /* their EfficiencyClass: higher = faster, all 0 on most CPUs */
static KAFFINITY s_fast;          /* the cores given out: the die's fastest class */
static int s_test;                /* PS3_THREAD_PIN_LAYOUT: print only */
static int s_ncore;
static KAFFINITY s_die;           /* the first L3 domain */
static KAFFINITY s_rest;          /* all group-0 logical CPUs off that die */
static int s_die_core[64], s_ndie;   /* indexes into s_core on the die */
static volatile LONG s_pm_next;
static int s_on = -1, s_log;

/* a made-up CPU for a test: fills s_core, s_class and s_die; returns all its logical CPUs */
static KAFFINITY place_layout(const char* e)
{
    KAFFINITY all = 0, group = 0; int cpu = 0;
    for (;;) {
        char* end; const long n = strtol(e, &end, 10); long smt = 1;
        if (n <= 0) break;
        if (*end == 'x') smt = strtol(end + 1, &end, 10);
        const BYTE cls = *end == 'P' ? 1 : 0;
        if (*end == 'P' || *end == 'E') end++;
        for (long i = 0; i < n && s_ncore < 64 && smt > 0 && cpu + smt <= 64; i++) {
            KAFFINITY m = 0;
            for (long k = 0; k < smt; k++) m |= (KAFFINITY)1 << cpu++;
            s_class[s_ncore] = cls; s_core[s_ncore++] = m; group |= m; all |= m;
        }
        if (*end != ',') { if (!s_die) s_die = group; group = 0; }
        if (*end != ',' && *end != '|') break;
        e = end + 1;
    }
    return all;
}

static void place_init(void)
{
    const char* e = getenv("PS3_THREAD_PIN");
    const int autom = e && !strcmp(e, "auto");
    s_on = autom ? 1 : e ? atoi(e) : 0;   /* 1: a core each; 2: the critical threads share the die */
    const char* l = getenv("PS3_THREAD_PIN_LOG");
    s_log = l && *l == '1';
    if (!s_on) return;
    KAFFINITY all = 0;
    const char* layout = getenv("PS3_THREAD_PIN_LAYOUT");
    if (layout && *layout) { s_test = s_log = 1; all = place_layout(layout); goto decide; }
    DWORD len = 0;
    GetLogicalProcessorInformationEx(RelationAll, NULL, &len);
    char* buf = (char*)malloc(len);
    if (!buf || !GetLogicalProcessorInformationEx(RelationAll, (PSYSTEM_LOGICAL_PROCESSOR_INFORMATION_EX)buf, &len)) {
        free(buf); s_on = 0; return;
    }
    for (DWORD off = 0; off < len; ) {
        PSYSTEM_LOGICAL_PROCESSOR_INFORMATION_EX p = (PSYSTEM_LOGICAL_PROCESSOR_INFORMATION_EX)(buf + off);
        if (p->Relationship == RelationProcessorCore && p->Processor.GroupMask[0].Group == 0 && s_ncore < 64) {
            s_class[s_ncore] = p->Processor.EfficiencyClass;
            s_core[s_ncore++] = p->Processor.GroupMask[0].Mask;
            all |= p->Processor.GroupMask[0].Mask;
        } else if (p->Relationship == RelationCache && p->Cache.Level == 3 && p->Cache.GroupMask.Group == 0 && !s_die) {
            s_die = p->Cache.GroupMask.Mask;
        }
        off += p->Size;
    }
    free(buf);
decide:
    /* cores in ascending order of their lowest logical CPU */
    for (int i = 0; i < s_ncore; i++)
        for (int j = i + 1; j < s_ncore; j++)
            if ((s_core[j] & (0 - s_core[j])) < (s_core[i] & (0 - s_core[i]))) { KAFFINITY t = s_core[i]; s_core[i] = s_core[j]; s_core[j] = t;
                                                                                         BYTE c = s_class[i]; s_class[i] = s_class[j]; s_class[j] = c; }
    if (!s_die) s_die = all;
    BYTE top = 0; int slow = 0;
    for (int i = 0; i < s_ncore; i++) if (s_class[i] > top) top = s_class[i];
    s_fast = s_die;
    for (int i = 0; i < s_ncore; i++) {
        if ((s_core[i] & s_die) != s_core[i]) continue;
        if (s_class[i] == top) s_die_core[s_ndie++] = i;
        else { slow++; s_fast &= ~s_core[i]; }
    }
    s_rest = all & ~s_die;
    if (s_log && slow) fprintf(stderr, "[pin] the first L3 die also has %d slow cores (efficiency class below %d): not used\n", slow, top);
    if (s_ndie < (autom ? 8 : 4)) {         /* too small to dedicate cores */
        if (s_log) fprintf(stderr, "[pin] first L3 die has %d %score%s: no placement\n", s_ndie, slow ? "fast " : "", s_ndie == 1 ? "" : "s");
        s_on = 0; return;
    }
    if (s_log) fprintf(stderr, "[pin] %d cores, first L3 die %d cores (mask %llX), rest %llX\n",
                       s_ncore, s_ndie, (unsigned long long)s_die, (unsigned long long)s_rest);
}

void ps3_thread_place(const char* name)
{
    static INIT_ONCE once = INIT_ONCE_STATIC_INIT;
    BOOL pending = FALSE;
    if (InitOnceBeginInitialize(&once, 0, &pending, NULL) && pending) {
        place_init();
        InitOnceComplete(&once, 0, NULL);
    }
    if (!s_on || !name) return;
    KAFFINITY m = 0;
    if (!strcmp(name, "spurs kernel")) m = s_core[s_die_core[0]];
    else if (!strcmp(name, "ppu main")) m = s_core[s_die_core[1]];
    else if (!strcmp(name, "rsx frame")) m = s_core[s_die_core[2]];
    else if (!strcmp(name, "spurs pm")) {
        const LONG k = InterlockedIncrement(&s_pm_next) - 1;
        m = (3 + k < s_ndie) ? s_core[s_die_core[3 + k]] : s_fast;   /* more workers than cores: share the die */
    } else m = s_rest;                       /* everything else off the die (if there is another) */
    if (s_on == 2 && m != s_rest) m = s_fast;   /* mode 2: the die, any (fast) core of it */
    if (s_test) { fprintf(stderr, "[pin] %-24s -> %llX%s\n", name, (unsigned long long)m, m ? "" : " (left to Windows)"); return; }
    if (!m) return;
    const KAFFINITY prev = SetThreadAffinityMask(GetCurrentThread(), m);
    if (s_log) fprintf(stderr, "[pin] %-24s -> %llX%s\n", name, (unsigned long long)m, prev ? "" : " (FAILED)");
}
/* PS3_SAMPLE_MODULES is the POSIX sampler's; on Windows the port's own profiler samples */
int ps3_prof_tags;
void ps3_prof_tag_set(volatile unsigned int* tag) { (void)tag; }
void ps3_sample_trigger(void) { }
#else
/* POSIX: no placement, but a portable sampling profiler (the Windows one,
 * port/ext/hs_prof.cpp, suspends threads; the PS5 build needed its own).
 *
 * PS3_SAMPLE=<start s>,<window s>: from <start> seconds after the first named
 * thread, for <window> seconds, a sampler thread signals every registered
 * thread (ppu *, rsx frame, spurs *, spu *) with SIGUSR1 about 1000 times a
 * second; the handler records the interrupted instruction pointer. Then each
 * thread's top addresses go to stderr as
 *     [prof] thread <slot> '<name>' samples <n>
 *     [prof] pc <slot> <hex address> <count>
 * with "[prof] anchor <hex address of ps3_thread_place>" to undo the load
 * slide. Three settings add to that, all off by default (new line tags; the lines above stay as they are):
 *   PS3_SAMPLE_MAXPC=<n>    [prof] pc lines per thread (default 6000, the busiest first)
 *   PS3_SAMPLE_STACKPC=1    the thread with guest stacks: which stacks each host pc was seen under,
 *                             [gspc] <hex address> <stack>:<count> ...
 *                           <stack> = the number of the [gstk] stack line it means, the first one is 0
 *   PS3_SAMPLE_MODULES=1    job runners (workers, helper threads, a waiting thread that helps): the job module running,
 *                             [prmod] <slot> <module's first word, hex> <samples>
 *                             [prmpc] <slot> <hex address> <module>:<count> ...
 *                           module 0 = not in a job, 1 = copying a job's data in
 *   PS3_SAMPLE_WINDOWS=<n>  with PS3_SAMPLE=trigger: up to n windows, one per ps3_sample_trigger() (default 1). Each has a
 *                           report of its own; "[prof] sampling" and "[prof] report took" stand around it
 *   PS3_SAMPLE_HOSTSTACK=<a>,<s>   main's HOST stack, for game code that runs natively and does not keep the guest stack pointer
 *                           up to date: a = the link address of ps3_thread_place, s = the size of the program's code (hex, both
 *                           from the linked program: code from link address 0). Every second sample of that thread:
 *                             [hstk] <count> <pc> <w1> <w2> ...   link addresses (hex, 0 = outside our code): every word of
 *                           the stack from its top that points into our code, at most 47. Some are leftovers; the reader keeps a
 *                           word only if the instruction before it in the program is a call that fits (run/scratch/hoststk.py)
 * HS-clean scripts/ps5/prof_resolve.py maps them to function names
 * with the linked binary's symbol table. SA_RESTART; a sampled thread's
 * nanosleep can return early, so sleeps shorten a little while it runs. */
#ifndef _GNU_SOURCE
#define _GNU_SOURCE   /* REG_RIP */
#endif
#include <pthread.h>
#include <signal.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <unistd.h>
#include <ucontext.h>
#include <sys/mman.h>   /* mincore: the guest-stack walk checks each page first */
#include "../ppu/ppu_context.h"
#include "../memory/vm.h"

#define PS_MAXT 48
/* samples kept per thread: PS3_SAMPLE_BUF, default 40000 = a 30 s window at ~1 kHz, with room (the jar trap fight in 2-2) */
static uint32_t s_ps_maxs = 40000;
#define PS_MAXS s_ps_maxs
#define PS_W 4          /* pc + the first three in-binary stack words */
static struct { pthread_t t; char name[32]; uint64_t* s; volatile uint32_t n; volatile int ready; uint64_t top; } s_pt[PS_MAXT];
static volatile int s_npt;
/* A sampled thread that ends is taken out (ready 2: its samples are still reported, it gets no more signals). The PS5
 * gives an ended thread's id to a new thread, which then got two signals a round: the five "spu job" threads in PS5
 * logs 10 to 15 filled their buffers 6 s early at twice the weight. Under the lock an id is never used after its end. */
static pthread_mutex_t s_ps_end_lock = PTHREAD_MUTEX_INITIALIZER;
static pthread_key_t s_ps_end_key; static int s_ps_end_ok;
static void ps_thread_end(void* v)
{
    const int k = (int)(intptr_t)v - 1;
    pthread_mutex_lock(&s_ps_end_lock);
    if (k >= 0 && k < PS_MAXT) __atomic_store_n(&s_pt[k].ready, 2, __ATOMIC_RELEASE);
    pthread_mutex_unlock(&s_ps_end_lock);
}
static __thread int t_ps_slot = -1;
static uint32_t s_ps_maxpc = 6000;
/* PS3_SAMPLE_MODULES: a runner gives the address of its own "module now" word once; its handler reads it */
int ps3_prof_tags;
static volatile unsigned int* volatile s_tag[PS_MAXT];
static uint32_t* s_tagv[PS_MAXT];        /* per sample, same index as s_pt[slot].s */
void ps3_prof_tag_set(volatile unsigned int* tag)
{
    const int k = t_ps_slot;
    if (!ps3_prof_tags || k < 0 || s_tag[k]) return;
    if (!(s_tagv[k] = (uint32_t*)calloc(PS_MAXS, sizeof(uint32_t)))) return;
    __atomic_store_n(&s_tag[k], tag, __ATOMIC_RELEASE);
}
static int s_ps_on, s_ps_start = 70, s_ps_secs = 20;
static pthread_once_t s_ps_once = PTHREAD_ONCE_INIT;
void ps3_thread_place(const char* name);   /* below; its address is the anchor */

/* Guest call stacks of one PPU thread (the game's main thread: the port calls
 * ps3_prof_gstack_set on it). Each sample of that thread also records its guest
 * LR and the saved LR of each frame up the PPC back chain (frame = be32 at sp,
 * saved LR at frame + 0x10), so the resolver gets inclusive time per guest
 * function, as HS_PROF_GSTACK gives on Windows. Reported as
 *     [gstk] <count> <lr> <ra1> <ra2> ...    (hex guest addresses, one line per distinct stack;
 *                                            lr | 0x80000000 = the host pc was in a system library: a wait)
 * Every guest page is checked with mincore before it is read: a fault here would
 * end the title. */
#define PS_GW 24
static void* volatile s_gs_ctx;
static volatile int s_gs_slot = -1;
static uint64_t* s_gsp;  /* PS3_SAMPLE_STACKPC: the host pc of each of those samples */
static int s_ps_stackpc;
static uint32_t* s_gs;   /* PS_GW words per sample of that thread, same index as s_pt[slot].s */
#define PS_HW 48
static uint64_t s_hs_lo, s_hs_size;      /* PS3_SAMPLE_HOSTSTACK: where our code starts, and its size (0 = off) */
static uint32_t* s_hs;                   /* PS_HW words for every second sample of that thread */
void ps3_prof_gstack_set(void* ctx)
{
    if (s_gs_slot >= 0 || t_ps_slot < 0 || !ctx) return;
    uint32_t* b = (uint32_t*)calloc((size_t)PS_MAXS * PS_GW, sizeof(uint32_t));
    if (!b) return;
    if (s_ps_stackpc) s_gsp = (uint64_t*)calloc((size_t)PS_MAXS, sizeof(uint64_t));
    if (s_hs_size) s_hs = (uint32_t*)calloc(((size_t)PS_MAXS / 2 + 1) * PS_HW, sizeof(uint32_t));
    s_gs = b; s_gs_ctx = ctx;
    __atomic_store_n(&s_gs_slot, t_ps_slot, __ATOMIC_RELEASE);
}
/* pages already found mapped (the main thread's stack is a few pages: after the
 * first samples no walk needs a syscall). Guest stacks are never unmapped. */
static uint64_t s_gs_ok[16];
static int ps_gpage_ok(uint64_t host, uint64_t* okpage)
{
    const uint64_t pg = host & ~(uint64_t)0x3FFF;
    if (pg == *okpage) return 1;
    for (int i = 0; i < 16; i++) if (s_gs_ok[i] == pg) { *okpage = pg; return 1; }
    char v[4];
    if (mincore((void*)(uintptr_t)pg, 0x4000, (void*)v) != 0) return 0;   /* char* on the PS5, unsigned char* on Linux */
    static unsigned s_next;
    s_gs_ok[s_next++ & 15] = pg;
    *okpage = pg;
    return 1;
}
static void ps_gstack(uint32_t* out)
{
    const ppu_context* c = (const ppu_context*)s_gs_ctx;
    int n = 0;
    out[n++] = (uint32_t)c->lr;
    uint32_t sp = (uint32_t)c->gpr[1];
    uint64_t okpage = 0;
    for (int d = 0; d < PS_GW - 1 && sp && sp < 0xF0000000u; d++) {
        const uint64_t f = (uint64_t)(uintptr_t)vm_base + sp;
        if (!ps_gpage_ok(f, &okpage) || !ps_gpage_ok(f + 7, &okpage)) break;
        const uint32_t up = __builtin_bswap32(*(const uint32_t*)(uintptr_t)(f + 4));   /* low word of the be64 back chain */
        if (up <= sp || up - sp > 0x100000u) break;
        const uint64_t l = (uint64_t)(uintptr_t)vm_base + up + 0x10;
        if (!ps_gpage_ok(l, &okpage) || !ps_gpage_ok(l + 7, &okpage)) break;
        out[n++] = __builtin_bswap32(*(const uint32_t*)(uintptr_t)(l + 4));
        sp = up;
    }
}

/* Our binary's neighbourhood (the anchor +-512 MB): a stack word in it is
 * taken for a return address into our code. */
static uint64_t s_ps_lo, s_ps_hi;
static uint64_t ps_sp_of(void* uc)
{
#if defined(__FreeBSD__) || defined(__PROSPERO__)
    return (uint64_t)((ucontext_t*)uc)->uc_mcontext.mc_rsp;
#elif defined(__linux__) && defined(__x86_64__)
    return (uint64_t)((ucontext_t*)uc)->uc_mcontext.gregs[REG_RSP];
#else
    (void)uc; return 0;
#endif
}
static uint64_t ps_pc_of(void* uc)
{
#if defined(__FreeBSD__) || defined(__PROSPERO__)
    return (uint64_t)((ucontext_t*)uc)->uc_mcontext.mc_rip;
#elif defined(__linux__) && defined(__x86_64__)
    return (uint64_t)((ucontext_t*)uc)->uc_mcontext.gregs[REG_RIP];
#else
    (void)uc; return 0;
#endif
}
static void ps_on_signal(int sig, siginfo_t* si, void* uc)
{
    (void)sig; (void)si;
    const int k = t_ps_slot;
    if (k < 0) return;
    const uint32_t n = s_pt[k].n;
    if (n >= PS_MAXS) return;
    const uint64_t pc = ps_pc_of(uc);
    /* the caller: when the pc is outside our binary (a system library: a wait,
     * a lock, memcpy...), the first of the top 48 stack words that points
     * into our binary -- the stack top is always mapped */
    uint64_t* rec = s_pt[k].s + (size_t)PS_W * n;
    rec[0] = pc; rec[1] = rec[2] = rec[3] = 0;
    if (s_tag[k]) s_tagv[k][n] = *s_tag[k];
    if (k == s_gs_slot && s_gs) {
        if (s_gsp) s_gsp[n] = pc;
        uint32_t* g = s_gs + (size_t)PS_GW * n;
        memset(g, 0, PS_GW * sizeof(uint32_t));
        ps_gstack(g);
        if (pc < s_ps_lo || pc >= s_ps_hi) g[0] |= 0x80000000u;   /* in a system library: waiting */
        if (s_hs && !(n & 1)) {      /* mapped for certain: from the stack pointer up to where this thread signed in, as below */
            uint32_t* w = s_hs + (size_t)PS_HW * (n >> 1);
            memset(w, 0, PS_HW * sizeof(uint32_t));
            w[0] = pc - s_hs_lo < s_hs_size ? (uint32_t)(pc - s_hs_lo) : 0;
            const uint64_t spv = ps_sp_of(uc) & ~(uint64_t)7, top = s_pt[k].top;
            if (spv && top > spv && top - spv < (16u << 20)) {
                const uint64_t* sp = (const uint64_t*)(uintptr_t)spv;
                const uint64_t words = (top - spv) / 8u;
                int got = 1;
                for (uint64_t i = 0; i < words && i < 6000 && got < PS_HW; i++)
                    if (sp[i] - s_hs_lo < s_hs_size) w[got++] = (uint32_t)(sp[i] - s_hs_lo);
            }
        }
    }
    if (pc < s_ps_lo || pc >= s_ps_hi) {
        /* code or data of ours: the resolver tells them apart (the first code
         * word is the caller, the first data word the object waited on) */
        /* Only stack that is certainly mapped: from the stack pointer up to the
         * point this thread registered from (a local of ps3_thread_place, high
         * on its own stack). A thread on another stack (a fiber) is skipped.
         * Reading past a stack's end killed the title on the PS5 (flight 13). */
        const uint64_t spv = ps_sp_of(uc) & ~(uint64_t)7, top = s_pt[k].top;
        int got = 0;
        if (spv && top > spv && top - spv < (16u << 20)) {
            const uint64_t* sp = (const uint64_t*)(uintptr_t)spv;
            const uint64_t words = (top - spv) / 8u;
            for (uint64_t i = 0; i < words && i < 64 && got < PS_W - 1; i++)
                if (sp[i] >= s_ps_lo && sp[i] < s_ps_hi) rec[1 + got++] = sp[i];
        }
    }
    s_pt[k].n = n + 1;
}
static int ps_cmp_pair(const void* a, const void* b)
{
    const uint64_t* x = (const uint64_t*)a; const uint64_t* y = (const uint64_t*)b;
    for (int i = 0; i < PS_W; i++) if (x[i] != y[i]) return x[i] < y[i] ? -1 : 1;
    return 0;
}
static int ps_cmp_gs(const void* a, const void* b)
{
    const uint32_t* x = (const uint32_t*)a; const uint32_t* y = (const uint32_t*)b;
    for (int i = 0; i < PS_GW; i++) if (x[i] != y[i]) return x[i] < y[i] ? -1 : 1;
    return 0;
}
typedef struct { uint64_t w[PS_W]; uint32_t n; } ps_hit;
static int ps_cmp_hit(const void* a, const void* b)
{
    const uint32_t x = ((const ps_hit*)a)->n, y = ((const ps_hit*)b)->n;
    return x < y ? 1 : x > y ? -1 : 0;
}
/* (address, value) pairs of one thread's samples: "<tag> [slot] <address> <value>:<count> ..." a line per address */
typedef struct { uint64_t pc; uint32_t v; } ps_pv;
static int ps_cmp_pv(const void* a, const void* b)
{
    const ps_pv* x = (const ps_pv*)a; const ps_pv* y = (const ps_pv*)b;
    return x->pc != y->pc ? (x->pc < y->pc ? -1 : 1) : x->v != y->v ? (x->v < y->v ? -1 : 1) : 0;
}
static void ps_print_pv(ps_pv* p, uint32_t n, const char* tag, int slot, int hex)
{
    qsort(p, n, sizeof *p, ps_cmp_pv);
    const size_t cap = (size_t)n * 56 + 64;      /* at worst a line of its own per sample */
    char* out = (char*)malloc(cap);
    if (!out) return;
    size_t len = 0;
    for (uint32_t i = 0; i < n; ) {
        len += (size_t)(slot >= 0 ? snprintf(out + len, cap - len, "%s %d %llx", tag, slot, (unsigned long long)p[i].pc)
                                  : snprintf(out + len, cap - len, "%s %llx", tag, (unsigned long long)p[i].pc));
        const uint64_t pc = p[i].pc;
        while (i < n && p[i].pc == pc) {
            uint32_t j = i;
            while (j < n && p[j].pc == pc && p[j].v == p[i].v) j++;
            len += (size_t)snprintf(out + len, cap - len, hex ? " %x:%u" : " %u:%u", p[i].v, j - i);
            i = j;
        }
        len += (size_t)snprintf(out + len, cap - len, "\n");
    }
    fwrite(out, 1, len, stderr);
    free(out);
}
static void ps_report_tags(int k, uint32_t n)      /* before the thread's samples are sorted */
{
    ps_pv* p = (ps_pv*)malloc(sizeof(ps_pv) * (n ? n : 1));
    if (!p) return;
    uint32_t mod[33], cnt[33], m = 0;
    for (uint32_t i = 0; i < n; i++) {
        p[i].pc = s_pt[k].s[(size_t)PS_W * i]; p[i].v = s_tagv[k][i];
        uint32_t q = 0;
        while (q < m && mod[q] != p[i].v) q++;
        if (q == m) { if (m < 33) { mod[m] = p[i].v; cnt[m++] = 0; } else q = 32; }
        cnt[q]++;
    }
    for (uint32_t q = 0; q < m; q++) fprintf(stderr, "[prmod] %d %x %u\n", k, mod[q], cnt[q]);
    ps_print_pv(p, n, "[prmpc]", k, 1);
    free(p);
}
static int ps_cmp_gsix(const void* a, const void* b)
{
    const uint32_t x = *(const uint32_t*)a, y = *(const uint32_t*)b;
    const int c = ps_cmp_gs(s_gs + (size_t)PS_GW * x, s_gs + (size_t)PS_GW * y);
    return c ? c : x < y ? -1 : x > y;
}
static void ps_report_stackpc(uint32_t n)          /* before the stacks are sorted; numbers them as that sort will */
{
    uint32_t* ix = (uint32_t*)malloc(sizeof(uint32_t) * (n ? n : 1));
    ps_pv* p = (ps_pv*)malloc(sizeof(ps_pv) * (n ? n : 1));
    if (ix && p) {
        for (uint32_t i = 0; i < n; i++) ix[i] = i;
        qsort(ix, n, sizeof *ix, ps_cmp_gsix);
        uint32_t id = 0;
        for (uint32_t i = 0; i < n; i++) {
            if (i && ps_cmp_gs(s_gs + (size_t)PS_GW * ix[i - 1], s_gs + (size_t)PS_GW * ix[i])) id++;
            p[i].pc = s_gsp[ix[i]]; p[i].v = id;
        }
        ps_print_pv(p, n, "[gspc]", -1, 0);
    }
    free(ix); free(p);
}
static int ps_cmp_hs(const void* a, const void* b)
{
    const uint32_t* x = (const uint32_t*)a; const uint32_t* y = (const uint32_t*)b;
    for (int i = 0; i < PS_HW; i++) if (x[i] != y[i]) return x[i] < y[i] ? -1 : 1;
    return 0;
}
static void ps_report_hoststack(uint32_t samples)
{
    const uint32_t n = (samples + 1) / 2;
    qsort(s_hs, n, PS_HW * sizeof(uint32_t), ps_cmp_hs);
    const size_t cap = (size_t)n * (20 + 9 * PS_HW) + 64;
    char* out = (char*)malloc(cap);
    if (!out) return;
    size_t len = 0;
    for (uint32_t i = 0; i < n; ) {
        uint32_t j = i;
        const uint32_t* g = s_hs + (size_t)PS_HW * i;
        while (j < n && !ps_cmp_hs(s_hs + (size_t)PS_HW * j, g)) j++;
        len += (size_t)snprintf(out + len, cap - len, "[hstk] %u %x", j - i, g[0]);
        for (int w = 1; w < PS_HW && g[w]; w++) len += (size_t)snprintf(out + len, cap - len, " %x", g[w]);
        len += (size_t)snprintf(out + len, cap - len, "\n");
        i = j;
    }
    fwrite(out, 1, len, stderr);
    free(out);
}
static void ps_report(void)
{
    struct timespec r0, r1; clock_gettime(CLOCK_MONOTONIC, &r0);
    fprintf(stderr, "[prof] anchor %llx\n", (unsigned long long)(uintptr_t)&ps3_thread_place);
    for (int k = 0; k < s_npt && k < PS_MAXT; k++) {
        if (!s_pt[k].ready) continue;
        const uint32_t n = s_pt[k].n;
        fprintf(stderr, "[prof] thread %d '%s' samples %u\n", k, s_pt[k].name, n);
        if (n >= PS_MAXS) fprintf(stderr, "[prof] note: thread %d filled its buffer of %u samples before the window ended (PS3_SAMPLE_BUF)\n", k, n);
        if (s_pt[k].ready == 2) fprintf(stderr, "[prof] note: thread %d has ended\n", k);
        if (!n) continue;
        if (s_tag[k]) ps_report_tags(k, n);
        uint64_t* v = s_pt[k].s;
        qsort(v, n, PS_W * sizeof(uint64_t), ps_cmp_pair);
        ps_hit* h = (ps_hit*)malloc(sizeof(ps_hit) * n);
        if (!h) continue;
        uint32_t m = 0;
        for (uint32_t i = 0; i < n; ) {
            uint32_t j = i;
            while (j < n && !ps_cmp_pair(v + (size_t)PS_W * j, v + (size_t)PS_W * i)) j++;
            for (int w = 0; w < PS_W; w++) h[m].w[w] = v[(size_t)PS_W * i + w];
            h[m].n = j - i; m++;
            i = j;
        }
        qsort(h, m, sizeof(ps_hit), ps_cmp_hit);
        /* up to PS3_SAMPLE_MAXPC (6000) lines per thread (the whole hot set, for a link order),
         * written in one go: one write per line was one USB write per line */
        const uint32_t lim = m < s_ps_maxpc ? m : s_ps_maxpc;
        const size_t cap = (size_t)lim * 96 + 64;
        char* out = (char*)malloc(cap);
        if (out) {
            size_t len = 0;
            for (uint32_t i = 0; i < lim && len + 96 < cap; i++)
                len += (size_t)snprintf(out + len, cap - len, "[prof] pc %d %llx %u %llx %llx %llx\n", k,
                    (unsigned long long)h[i].w[0], h[i].n, (unsigned long long)h[i].w[1],
                    (unsigned long long)h[i].w[2], (unsigned long long)h[i].w[3]);
            fwrite(out, 1, len, stderr);
            free(out);
        }
        free(h);
    }
    if (s_gs_slot >= 0 && s_gs) {
        const uint32_t n = s_pt[s_gs_slot].n;
        if (s_gsp) ps_report_stackpc(n);
        if (s_hs && n) ps_report_hoststack(n);
        qsort(s_gs, n, PS_GW * sizeof(uint32_t), ps_cmp_gs);
        const size_t cap = (size_t)n * (12 + 9 * PS_GW) + 128;
        char* out = (char*)malloc(cap);
        if (out) {
            size_t len = (size_t)snprintf(out, cap, "[gstk] thread %d '%s' samples %u\n", s_gs_slot, s_pt[s_gs_slot].name, n);
            for (uint32_t i = 0; i < n; ) {
                uint32_t j = i;
                while (j < n && !ps_cmp_gs(s_gs + (size_t)PS_GW * j, s_gs + (size_t)PS_GW * i)) j++;
                const uint32_t* g = s_gs + (size_t)PS_GW * i;
                len += (size_t)snprintf(out + len, cap - len, "[gstk] %u", j - i);
                for (int w = 0; w < PS_GW && g[w]; w++) len += (size_t)snprintf(out + len, cap - len, " %x", g[w]);
                len += (size_t)snprintf(out + len, cap - len, "\n");
                i = j;
            }
            fwrite(out, 1, len, stderr);
            free(out);
        }
    }
    clock_gettime(CLOCK_MONOTONIC, &r1);
    fprintf(stderr, "[prof] report took %.1f ms\n", (double)(r1.tv_sec - r0.tv_sec) * 1e3 + (double)(r1.tv_nsec - r0.tv_nsec) / 1e6);
    fflush(stderr);
}
/* PS3_SAMPLE=trigger,<secs>: the window starts at ps3_sample_trigger() (the
 * PS5 title calls it on L3+R3; HS_SAMPLE_ARMY in the game port), once, or PS3_SAMPLE_WINDOWS times. */
static volatile int s_ps_trigger; static int s_ps_windows = 1;
void ps3_sample_trigger(void) { __atomic_store_n(&s_ps_trigger, 1, __ATOMIC_RELEASE); }
static void* ps_sampler(void* arg)
{
    (void)arg;
    for (int win = 1; ; win++) {
    if (s_ps_start < 0) {
        while (!__atomic_load_n(&s_ps_trigger, __ATOMIC_ACQUIRE)) usleep(100000);
    } else {
        sleep((unsigned)s_ps_start);
    }
    fprintf(stderr, "[prof] sampling %d thread(s) for %d s%s", s_npt, s_ps_secs, s_ps_windows > 1 ? "" : "\n");
    if (s_ps_windows > 1) fprintf(stderr, ", window %d of %d\n", win, s_ps_windows);
    struct timespec t0, t;
    clock_gettime(CLOCK_MONOTONIC, &t0);
    for (;;) {
        clock_gettime(CLOCK_MONOTONIC, &t);
        if ((t.tv_sec - t0.tv_sec) >= s_ps_secs) break;
        const int nt = s_npt;
        pthread_mutex_lock(&s_ps_end_lock);
        for (int k = 0; k < nt && k < PS_MAXT; k++)
            if (__atomic_load_n(&s_pt[k].ready, __ATOMIC_ACQUIRE) == 1) pthread_kill(s_pt[k].t, SIGUSR1);
        pthread_mutex_unlock(&s_ps_end_lock);
        usleep(1000);
    }
    const int last = s_ps_start >= 0 || win >= s_ps_windows;
    if (last) s_ps_on = 0;
    usleep(20000);   /* let in-flight handlers finish */
    ps_report();
    if (last) return NULL;
    /* no signals now: empty for the next window. A trigger that came during this one is dropped */
    for (int k = 0; k < s_npt && k < PS_MAXT; k++) s_pt[k].n = 0;
    __atomic_store_n(&s_ps_trigger, 0, __ATOMIC_RELEASE);
    }
}
static char s_only[256]; static int s_only_set;
static pthread_once_t s_only_once = PTHREAD_ONCE_INIT;
static void ps_only_init(void)
{
    const char* e = getenv("PS3_SAMPLE_THREADS");
    if (e && *e) { snprintf(s_only, sizeof s_only, "%s", e); s_only_set = 1; }
}
static void ps_init(void)
{
    const char* e = getenv("PS3_SAMPLE");
    if (!e || !*e) return;
    if (!strncmp(e, "trigger", 7)) {
        s_ps_start = -1;
        const char* c = strchr(e, ',');
        if (c) s_ps_secs = atoi(c + 1);
    } else if (sscanf(e, "%d,%d", &s_ps_start, &s_ps_secs) < 1) return;
    { const char* o = getenv("PS3_SAMPLE_BUF"); const int v = o ? atoi(o) : 0; if (v >= 1000) s_ps_maxs = v > 200000 ? 200000u : (uint32_t)v; }
    s_ps_end_ok = pthread_key_create(&s_ps_end_key, ps_thread_end) == 0;
    { const char* o = getenv("PS3_SAMPLE_MAXPC"); const int v = o ? atoi(o) : 0; if (v > 0) s_ps_maxpc = v > PS_MAXS ? PS_MAXS : (uint32_t)v; }
    { const char* o = getenv("PS3_SAMPLE_STACKPC"); s_ps_stackpc = o && atoi(o) > 0; }
    { const char* o = getenv("PS3_SAMPLE_WINDOWS"); const int v = o ? atoi(o) : 0; if (v > 1) s_ps_windows = v > 16 ? 16 : v; }
    { const char* o = getenv("PS3_SAMPLE_HOSTSTACK"); char* q = 0; const uint64_t a = o ? strtoull(o, &q, 16) : 0;
      if (a && q && *q == ',') { s_hs_size = strtoull(q + 1, 0, 16); s_hs_lo = (uint64_t)(uintptr_t)&ps3_thread_place - a; } }
    { const char* o = getenv("PS3_SAMPLE_MODULES"); ps3_prof_tags = o && atoi(o) > 0; }
    struct sigaction sa;
    memset(&sa, 0, sizeof sa);
    sa.sa_sigaction = ps_on_signal;
    sa.sa_flags = SA_SIGINFO | SA_RESTART;
    sigemptyset(&sa.sa_mask);
    if (sigaction(SIGUSR1, &sa, NULL) != 0) return;
    /* The PS5 loads the binary low (0xdc5.... for this anchor): the window's
     * low end must not wrap below zero (flight 14 matched no stack word). */
    {
        const uint64_t a = (uint64_t)(uintptr_t)&ps3_thread_place;
        s_ps_lo = a > 0x20000000ull + 0x100000ull ? a - 0x20000000ull : 0x100000ull;
        s_ps_hi = a + 0x20000000ull;
    }
    s_ps_on = 1;
    pthread_t th;
    if (pthread_create(&th, NULL, ps_sampler, NULL) != 0) { s_ps_on = 0; return; }
    pthread_detach(th);
}
/* A host placement policy (the PS5 title sets it: which CPUs each named
 * thread may run on). Called for every named thread, on that thread, before
 * anything else here. */
void (*ps3_thread_place_hook)(const char* name) = 0;
/* PS3_SCHED_LIKE_PS5=<n> (Linux test tool, needs the right to real-time priorities): the PS5's scheduling, to find what only locks up
 * there. Every named thread runs SCHED_FIFO at one priority, so a waiting loop is never pushed aside; main has CPUs 0-1, the FMOD SPU
 * mixer CPU 2, all the others share the n CPUs after them (the PS5 leaves 9); the audio threads stand above the rest, as in the title.
 * With it go PS3_TEST_SLOW_LOG_MS (ps3_stdio.c) and PS3_FREEZE_WATCH (port/main.cpp). */
#if defined(__linux__)
#include <sched.h>
static void place_like_ps5(const char* name)
{
    static int s_n = -1;
    if (s_n < 0) { const char* e = getenv("PS3_SCHED_LIKE_PS5"); s_n = e ? atoi(e) : 0; }
    if (s_n <= 0 || !name) return;
    cpu_set_t cs; CPU_ZERO(&cs);
    if (!strcmp(name, "ppu main")) { CPU_SET(0, &cs); CPU_SET(1, &cs); }
    else if (!strncmp(name, "spu FMOD mixer", 14)) CPU_SET(2, &cs);
    else for (int i = 0; i < s_n; i++) CPU_SET(3 + i, &cs);
    const int audio = !strcmp(name, "audio mix") || !strncmp(name, "ppu FMOD mixer", 14) || !strncmp(name, "ppu FMOD stream", 15) || !strncmp(name, "spu FMOD mixer", 14);
    struct sched_param sp; memset(&sp, 0, sizeof sp); sp.sched_priority = audio ? 20 : 10;
    const int a = sched_setaffinity(0, sizeof cs, &cs), b = pthread_setschedparam(pthread_self(), SCHED_FIFO, &sp);
    static volatile int s_said; if (__atomic_add_fetch(&s_said, 1, __ATOMIC_RELAXED) <= 40 || a || b) fprintf(stderr, "[like-ps5] '%s': CPUs %s, FIFO %d %s\n", name, a ? "FAILED" : "set", sp.sched_priority, b ? "FAILED" : "ok");
}
#else
static void place_like_ps5(const char* name) { (void)name; }
#endif
void ps3_thread_place(const char* name)
{
    if (ps3_thread_place_hook && name) ps3_thread_place_hook(name);
    else place_like_ps5(name);
    { extern void ps3_freeze_register(const char*); ps3_freeze_register(name); }   /* freeze_watch.c */
    pthread_once(&s_ps_once, ps_init);
    if (!s_ps_on || !name) return;
    /* PS3_SAMPLE_THREADS=<prefix>,<prefix>,...: only threads whose names start
     * with one of them (flight 18 froze ~2 s into a window that signalled all
     * 44 registered threads 1000 times a second). Default: every ppu / spu /
     * spurs thread and the RSX frame thread. */
    {
        /* The list is read once, under its own pthread_once. It used to be read by the first thread
         * to get here with the "read" mark set BEFORE the text was copied: a thread signing in at the
         * same moment saw an empty or half-written list, matched nothing and was left out of every
         * profile of that launch (the render thread in PS5 logs 196 and 228, 2 of 22 profiles). */
        pthread_once(&s_only_once, ps_only_init);
        if (s_only_set) {
            int hit = 0;
            for (const char* p = s_only; *p && !hit; ) {
                const char* c = strchr(p, ',');
                const size_t n = c ? (size_t)(c - p) : strlen(p);
                if (n && !strncmp(name, p, n)) hit = 1;
                p = c ? c + 1 : p + n;
            }
            if (!hit) return;
        } else if (strncmp(name, "ppu ", 4) && strncmp(name, "spu", 3) && strncmp(name, "spurs", 5) &&
                   strcmp(name, "rsx frame") != 0)
            return;
    }
    const int k = __atomic_fetch_add(&s_npt, 1, __ATOMIC_SEQ_CST);
    if (k >= PS_MAXT) return;
    s_pt[k].s = (uint64_t*)malloc(PS_W * sizeof(uint64_t) * PS_MAXS);
    if (!s_pt[k].s) return;
    snprintf(s_pt[k].name, sizeof s_pt[k].name, "%s", name);
    s_pt[k].t = pthread_self();
    { volatile uint64_t here = 0; s_pt[k].top = (uint64_t)(uintptr_t)&here; }
    t_ps_slot = k;
    if (s_ps_end_ok) pthread_setspecific(s_ps_end_key, (void*)(intptr_t)(k + 1));
    __atomic_store_n(&s_pt[k].ready, 1, __ATOMIC_RELEASE);
}
#endif
