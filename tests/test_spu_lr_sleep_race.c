/* A sleeping lock-line wait (SPU_LR_BLOCK=1) must always be woken.
 *
 * Two consumer SPUs take counts from a semaphore line the way Havok's tasks do (GETLLAR; a count: PUTLLC count-1; none: rdch
 * SPU_RdEventStat, ack, again) and producer SPUs add counts (GETLLAR, PUTLLC count+1) on the same line. A writer ends a
 * peer's reservation in two steps, "event set" and "reservation gone". In that order (flight 219, 2026-12-23) the consumer can see
 * the event, acknowledge it and reserve again between the two, and the late second step wipes the NEW reservation without an event:
 * the next wait sleeps for good. It takes a write that leaves the woken SPU nothing to do (the other consumer took the count):
 * with one consumer the woken SPU finds a count, its PUTLLC fails and it reads again. The test ends after <seconds> or when a consumer has not moved for 3 s
 * although the line keeps changing.
 *
 * Linux: gcc -O2 -march=x86-64-v3 -Iinclude -Iruntime/spu -Iruntime -Iruntime/platform -Iruntime/memory tests/test_spu_lr_sleep_race.c
 *   runtime/spu/spu_channels.c runtime/spu/spu_coherency.c ... (run/scratch/lrrace.sh). -DSPU_COH_RACE_TEST=<pauses> widens the window. */
#include <pthread.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <sys/mman.h>
#include "spu_context.h"
u128 spu_rdch(spu_context*, uint32_t);
void spu_wrch(spu_context*, uint32_t, u128);
extern uint8_t* vm_base;
enum { LINE = 0x100000, BUF = 0x1000, NC = 2, NP = 2 };      /* consumers, producers */
static spu_context* g_c[NC + NP];
static volatile uint64_t g_made, g_taken, g_sleeps; static volatile int g_stop; static volatile uint64_t g_laps[NC];
static u128 pre(uint32_t v) { u128 r; memset(&r, 0, sizeof r); r._u32[0] = v; return r; }
static uint32_t atomic_cmd(spu_context* c, uint32_t cmd)
{
    spu_wrch(c, 16, pre(BUF)); spu_wrch(c, 17, pre(0)); spu_wrch(c, 18, pre(LINE)); spu_wrch(c, 19, pre(128)); spu_wrch(c, 20, pre(0)); spu_wrch(c, 21, pre(cmd));
    return spu_rdch(c, 27)._u32[0];
}
static uint32_t cnt(spu_context* c) { uint32_t v; memcpy(&v, c->ls + BUF, 4); return __builtin_bswap32(v); }
static void setcnt(spu_context* c, uint32_t v) { v = __builtin_bswap32(v); memcpy(c->ls + BUF, &v, 4); }
static void* consumer(void* a)
{
    spu_context* c = a; spu_wrch(c, 1, pre(0x400)); const int me = c == g_c[1];
    while (!g_stop) {
        g_laps[me]++;
        atomic_cmd(c, 0xD0);
        const uint32_t n = cnt(c);
        if (n) { setcnt(c, n - 1); if (atomic_cmd(c, 0xB4) == 0) __atomic_add_fetch(&g_taken, 1, __ATOMIC_SEQ_CST); continue; }
        const uint32_t e = spu_rdch(c, 0)._u32[0]; __atomic_add_fetch(&g_sleeps, 1, __ATOMIC_RELAXED);
        spu_wrch(c, 2, pre(e));
    }
    return NULL;
}
static void* producer(void* a)
{
    spu_context* c = a; unsigned r = (unsigned)(uintptr_t)a | 1;
    while (!g_stop) {
        while (g_made != g_taken && !g_stop) __builtin_ia32_pause();
        for (unsigned k = (r = r * 1103515245u + 12345u) >> 22; k; k--) __builtin_ia32_pause();
        do { atomic_cmd(c, 0xD0); setcnt(c, cnt(c) + 1); } while (atomic_cmd(c, 0xB4) != 0);
        __atomic_add_fetch(&g_made, 1, __ATOMIC_SEQ_CST);
    }
    return NULL;
}
int main(int argc, char** argv)
{
    const int secs = argc > 1 ? atoi(argv[1]) : 20;
    vm_base = mmap(NULL, 1ull << 32, PROT_READ | PROT_WRITE, MAP_PRIVATE | MAP_ANONYMOUS | MAP_NORESERVE, -1, 0);
    pthread_t t[NC + NP];
    for (int i = 0; i < NC + NP; i++) { g_c[i] = aligned_alloc(4096, (sizeof(spu_context) + 4095) & ~4095ull); memset(g_c[i], 0, sizeof(spu_context)); spu_context_init(g_c[i], i); }
    for (int i = 0; i < NC + NP; i++) pthread_create(&t[i], NULL, i >= NC ? producer : consumer, g_c[i]);
    uint64_t last[NC] = { 0 }; int still[NC] = { 0 }, bad = 0, s = 0;
    for (; s < secs && !bad; s++) {
        struct timespec z = { 1, 0 }; nanosleep(&z, NULL);
        for (int i = 0; i < NC; i++) { still[i] = g_laps[i] == last[i] ? still[i] + 1 : 0; last[i] = g_laps[i]; if (still[i] >= 3) bad = 1; }
    }
    printf("%s after %d s: %llu counts made, %llu taken, %llu waits; count in memory %u;", bad ? "STUCK" : "ok", s, (unsigned long long)g_made, (unsigned long long)g_taken,
           (unsigned long long)g_sleeps, __builtin_bswap32(*(uint32_t*)(vm_base + LINE)));
    for (int i = 0; i < NC; i++) { const spu_context* c = g_c[i]; printf(" consumer %d: status %u resv_valid %d event 0x%X;", i, c->status, (int)c->resv_valid, c->event_status); }
    printf("\n");
    fflush(NULL); _exit(bad);
}
