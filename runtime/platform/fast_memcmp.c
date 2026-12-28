/* fast_memcmp.c: HS_MEMCMP, which memory compare the program uses. The link hands every memcmp of the program to
 * __wrap_memcmp (--wrap=memcmp: ps5title/hs.cmake, the PS5-like Linux build); without that wrap this file does nothing.
 *
 *   HS_MEMCMP=0        the library's (default)
 *   HS_MEMCMP=1        ours (fast_memcmp.h)
 *   HS_MEMCMP=2        a test: both on every call, the answers compared (sign and value), the library's returned;
 *                      "[memcmp] N calls checked, MISMATCHES M". Two answers may differ because another thread wrote the memory
 *                      between them (a polled lock line): both are then asked again, the memory read anew each time, and the last
 *                      word has a copy of both ranges that nobody writes. Settled that way: counted apart ("moved under us").
 *   HS_MEMCMP=3        a count: calls and bytes by caller and thread, every 10 s, the library's answer returned
 *   HS_MEMCMP_AB=<s>   with HS_MEMCMP=1: on and off in turns of s seconds by the monotonic clock
 *   HS_MEMCMP_SELFTEST=1   with HS_MEMCMP=2: one answer in 1,000,000 is spoiled, which the test must report
 * HS_MEMCMP_TEST_SITE (a PC build with /Dmemcmp=ps3_memcmp_site): the same for the runtime's C files, without a wrap. */
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#ifdef _WIN32
#include <windows.h>
#else
#include <pthread.h>
#include <time.h>
#include <unistd.h>
#include "win32_compat.h"
#endif
#include "fast_memcmp.h"
#if defined(__x86_64__) || defined(_M_X64)
#include <cpuid.h>
#endif
#undef memcmp
#if (defined(__x86_64__) || defined(_M_X64)) && (defined(__PROSPERO__) || defined(PS3_MEMCMP_WRAP) || defined(HS_MEMCMP_TEST_SITE))
static volatile int s_mode;
static int s_ab, s_self;
static unsigned long long s_n, s_bad, s_race, s_bytes;
#ifdef HS_MEMCMP_TEST_SITE
#include <string.h>
#define REAL memcmp
#define ENTRY ps3_memcmp_site
#else
extern int __real_memcmp(const void*, const void*, size_t);
#define REAL __real_memcmp
#define ENTRY __wrap_memcmp
#endif
extern char g_ps3_memcmp_anchor; char g_ps3_memcmp_anchor;
static struct { uint64_t key; unsigned long long n, b; } s_site[4096];
static __attribute__((noinline)) int slow(const void* a, const void* b, size_t n, int mode, uintptr_t ra)
{
    if (mode == 3) {
        const uint64_t key = (uint64_t)ra << 16 | (GetCurrentThreadId() & 0xFFFFu); unsigned h = (unsigned)((key * 0x9E3779B97F4A7C15ull) >> 52);
        for (int k = 0; k < 64; k++, h = (h + 1) & 4095u) {
            uint64_t c = __atomic_load_n(&s_site[h].key, __ATOMIC_RELAXED);
            if (!c && __atomic_compare_exchange_n(&s_site[h].key, &c, key, 0, __ATOMIC_RELAXED, __ATOMIC_RELAXED)) c = key;
            if (c == key) { __atomic_add_fetch(&s_site[h].n, 1, __ATOMIC_RELAXED); __atomic_add_fetch(&s_site[h].b, n, __ATOMIC_RELAXED); break; }
        }
        return REAL(a, b, n);
    }
    const unsigned long long k = __atomic_add_fetch(&s_n, 1, __ATOMIC_RELAXED); __atomic_add_fetch(&s_bytes, n, __ATOMIC_RELAXED);
    for (int t = 0;; t++) {
        __asm__ volatile("" ::: "memory");      /* the compiler knows memcmp as a function of its memory only: without this it asks once for all rounds */
        unsigned char ca[1024], cb[1024];
        if (t == 3 && n <= sizeof ca) { __builtin_memcpy(ca, a, n); __builtin_memcpy(cb, b, n); __asm__ volatile("" : : "r"(ca), "r"(cb) : "memory"); a = ca; b = cb; }
        const int r = REAL(a, b, n); __asm__ volatile("" ::: "memory"); int f = ps3_memcmp_fast(a, b, n); if (s_self && k % 1000000u == 0) f ^= 1;
        const int sr = (r > 0) - (r < 0), sf = (f > 0) - (f < 0);
#ifdef HS_MEMCMP_TEST_SITE
        const int same = sr == sf;                             /* Microsoft's library gives only the sign */
#else
        const int same = r == f || (sr == sf && r);            /* the value may be the library's own choice: the sign counts */
#endif
        if (same) { if (t) __atomic_add_fetch(&s_race, 1, __ATOMIC_RELAXED); return r; }
        if (t == 3) {
            if (__atomic_add_fetch(&s_bad, 1, __ATOMIC_RELAXED) <= 8) fprintf(stderr, "[memcmp] MISMATCH: %p %p %zu bytes, library %d, ours %d, caller %+lld\n", a, b, n, r, f, (long long)(ra - (uintptr_t)&g_ps3_memcmp_anchor));
            return r;
        }
    }
}
__attribute__((target("avx2"))) int ENTRY(const void* a, const void* b, size_t n)
{
    const int m = s_mode;
    if (__builtin_expect(m == 1, 1)) return ps3_memcmp_fast(a, b, n);
    if (__builtin_expect(m > 1, 0)) return slow(a, b, n, m, (uintptr_t)__builtin_return_address(0));
    return REAL(a, b, n);
}
#if defined(PS3_MEMCMP_WRAP) && !defined(HS_MEMCMP_TEST_SITE)      /* Linux: clang writes a compare for equality as bcmp (the console's compiler does not) */
int __wrap_bcmp(const void* a, const void* b, size_t n) { return ENTRY(a, b, n); }
#endif
static unsigned long long now_s(void)
{
#ifdef _WIN32
    return GetTickCount64() / 1000u;
#else
    struct timespec ts; clock_gettime(CLOCK_MONOTONIC, &ts); return (unsigned long long)ts.tv_sec;
#endif
}
#ifdef _WIN32
static DWORD WINAPI turns(LPVOID arg)
#else
static void* turns(void* arg)
#endif
{
    (void)arg; const int mode = s_mode; int was = -1;
    for (unsigned s = 0;; s++) {
        if (s_ab) { const int on = !((now_s() / (unsigned)s_ab) & 1u); if (on != was) { s_mode = on; was = on; fprintf(stderr, "[memcmp] %s\n", on ? "on" : "off"); } }
        if (mode == 2 && s % 10 == 9) fprintf(stderr, "[memcmp] %llu calls checked (%.1f MB), %llu moved under us, MISMATCHES %llu\n", s_n, s_bytes / 1e6, s_race, s_bad);
        if (mode == 3 && s % 10 == 9) for (int k = 0; k < 24; k++) {      /* the 24 callers with the most bytes, then a fresh start */
            int at = -1; for (int i = 0; i < 4096; i++) if (s_site[i].n && (at < 0 || s_site[i].b > s_site[at].b)) at = i;
            if (at < 0) break;
            fprintf(stderr, "[memcmp-site] thread %u caller %+lld: %llu calls, %llu bytes in 10 s\n", (unsigned)(s_site[at].key & 0xFFFFu),
                    (long long)((uintptr_t)(s_site[at].key >> 16) - ((uintptr_t)&g_ps3_memcmp_anchor & 0xFFFFFFFFFFFFull)), s_site[at].n, s_site[at].b);
            s_site[at].n = s_site[at].b = 0;
        }
        if (mode == 3 && s % 10 == 9) for (int i = 0; i < 4096; i++) s_site[i].n = s_site[i].b = 0;
#ifdef _WIN32
        Sleep(1000);
#else
        sleep(1);
#endif
    }
    return 0;
}
void ps3_memcmp_init(void)
{
    const char* e = getenv("HS_MEMCMP"); const char* t = getenv("HS_MEMCMP_AB"); const char* q = getenv("HS_MEMCMP_SELFTEST");
    const int m = e ? atoi(e) : 0; if (m < 1 || m > 3 || s_mode) return;
    unsigned ra = 0, rb = 0, rc = 0, rd = 0;                  /* asked here: the builtin wants a runtime piece not every link has */
    if (!__get_cpuid_count(7, 0, &ra, &rb, &rc, &rd) || !(rb >> 5 & 1u)) { fprintf(stderr, "[memcmp] no AVX2: the library's stays\n"); return; }
    s_ab = m == 1 && t && atoi(t) > 0 ? atoi(t) : 0; s_self = q && *q == '1'; s_mode = m;
    fprintf(stderr, "[memcmp] HS_MEMCMP=%d: %s\n", m, m == 1 ? (s_ab ? "our own compare, on and off in turns" : "our own compare") : m == 2 ? "both, every answer compared" : "calls counted by caller");
    if (m == 1 && !s_ab) return;
#ifdef _WIN32
    CreateThread(0, 0, turns, 0, 0, 0);
#else
    pthread_t th; if (pthread_create(&th, 0, turns, 0) == 0) pthread_detach(th); else s_mode = s_ab ? 0 : m;
#endif
}
#else
void ps3_memcmp_init(void) { const char* e = getenv("HS_MEMCMP"); if (e && atoi(e) > 0) fprintf(stderr, "[memcmp] HS_MEMCMP: this build has no wrap, the library's compare stays\n"); }
#endif
