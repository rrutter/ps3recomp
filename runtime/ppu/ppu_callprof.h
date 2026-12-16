/*
 * ps3recomp - where the guest main thread's time goes, without a sampler.
 *
 * HS_CALLPROF=1: every lv2 syscall and HLE import the guest MAIN thread
 * (thread id 1) makes is timed with the cycle counter -- outermost calls
 * only, so a callback's own calls inside an HLE call are not counted twice.
 * Once a second it prints the share of that second spent inside calls and the
 * costliest calls:
 *
 *   [callprof] main: 812 calls, 143.2 ms/s in calls; sys 141 61.0 ms (402), nid 0x... 30.1 ms (88) ...
 *
 * The rest of the second is the thread's own lifted code (including the
 * game's spin-wait loops, which HS_JOBPROF reports apart). Made for the PS5,
 * where the signal-driven sampler froze the game: one rdtsc pair per call
 * (~11 ns each there), nothing else unless a second has passed.
 */
#ifndef PS3RECOMP_PPU_CALLPROF_H
#define PS3RECOMP_PPU_CALLPROF_H

#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>


#ifdef __cplusplus
extern "C" {
#endif
extern int      g_callprof_on;      /* -1 unread, 0 off, 1 on */
extern int      g_callprof_depth;   /* main thread only */
void            ppu_callprof_add(uint32_t key, uint64_t cycles);
#ifdef __cplusplus
}

struct PpuCallProf {
    uint32_t key; uint64_t t0; bool on, mine;
    PpuCallProf(uint64_t thread_id, uint32_t k) : key(k), t0(0), on(false), mine(false)
    {
        if (__builtin_expect(g_callprof_on < 0, 0)) {
            const char* e = getenv("HS_CALLPROF");
            g_callprof_on = e && *e == '1';
        }
        if (!g_callprof_on || thread_id != 1) return;
        mine = true;   /* only the main thread's scopes touch the depth */
        if (g_callprof_depth++ == 0) { on = true; t0 = __builtin_ia32_rdtsc(); }
    }
    ~PpuCallProf()
    {
        if (!mine) return;
        if (on) ppu_callprof_add(key, __builtin_ia32_rdtsc() - t0);
        if (g_callprof_depth > 0) g_callprof_depth--;
    }
};
#endif

#endif /* PS3RECOMP_PPU_CALLPROF_H */
