/*
 * ps3recomp - software guest write watch (no page protection, no signals)
 *
 * The same question vm_watch.h answers ("has this guest range been written
 * since I last looked?"), answered from the table every guest store already
 * asks: the SPU reserved-line bitmap (runtime/spu/spu_coh_bitmap.h, one bit per
 * 128-byte line; with it the per-page byte of spu_coh_pages.h). A store to a
 * marked line leaves the inline path and reports itself through
 * spu_coh_notify_write, and that report is where a watched line is noted.
 * Nothing here changes a page's protection, takes a fault or makes a system
 * call, so it works wherever the stores do.
 *
 *   uint32_t e = vm_swatch_arm(ea, len);     // then read the range
 *   ...
 *   if (vm_swatch_clean_since(ea, len, e))   // no noted write since
 *
 * What a consumer must know:
 *
 *  - A store tests its line (or page) and then writes. A store that tested
 *    just before vm_swatch_arm marked the line can still land after the range
 *    was read. So a fresh watch is not proof for the read that followed it:
 *    read the range again a while later (the RSX engine: two frames) and only
 *    believe the watch from then on if that read found the same bytes.
 *
 *  - The watch is exactly as complete as the set of writers that ask the table
 *    or call vm_swatch_note. They are (keep this list current):
 *      lifted PPU scalar stores          the table, inline (ppu_recomp.h, port mm headers)
 *      lifted PPU vector stores, dcbz,   vm_swatch_note after the store; the port's lifted
 *        byte-reversed and element stores  sources must be built for it (ps3_ppu_vst_noted)
 *      runtime and HLE vm_write* / block  VM_WRITE_COH, vm_memcpy_to, vm_memset (ppu_memory.h)
 *      store-conditionals                ppu_loader.cpp, ppu_memory.h (they notify)
 *      SPU MFC PUT, PUTLLC, PUTLLUC      spu_dma.h, spu_channels.c (they notify)
 *      raw-SPU proxy PUT                 spu_raw.c (vm_swatch_note)
 *      OS writes (fread, recv, ...)      the vm_watch_hooks.h announcements, which this
 *                                        watch also answers; vm_watch_fread notes again
 *                                        after each piece it copies
 *      commit / protection changes       the same hooks (forget)
 *      host code that writes guest memory through a pointer   must call vm_swatch_note
 *    vm_swatch_enable refuses when the lifted code was not built to note its
 *    vector stores.
 *
 *  - A line stays marked until a write to it is noted; vm_swatch_service (call
 *    it regularly from the consumer's thread) then takes the marks of that
 *    line's 4 KiB page off again, so a buffer that turned out to be rewritten
 *    costs its writer one out-of-line store per line and frame at most, and
 *    every range touching the page reads as written. Marks an SPU made by
 *    reserving a line are never taken off (spu_coherency.c relies on that).
 */
#ifndef PS3_VM_SWATCH_H
#define PS3_VM_SWATCH_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* 1 when the watch is on (first call: allocates its tables, 9 MiB, and takes
 * over the vm_watch_hooks.h announcements, chaining to whoever had them).
 * 0 when it cannot be: no memory, or lifted code that does not note its vector
 * stores. */
int vm_swatch_enable(void);
int vm_swatch_active(void);

/* Marks the lines of [ea, ea+len) (and the line before it, for a store that
 * starts there and runs into the range) and returns the epoch of this watch;
 * 0 when the watch is off. Read the range after this returns. */
uint32_t vm_swatch_arm(uint32_t ea, uint32_t len);

/* 1 when no write to a watched line of the range's pages has been noted since
 * `epoch` and none of its marks was taken off. */
int vm_swatch_clean_since(uint32_t ea, uint32_t len, uint32_t epoch);

/* For a consumer's check mode: 1 when every line of the range (and the one
 * before it) still carries its watch mark, its mark in the table the stores
 * test, and its page's flag. A range that vm_swatch_clean_since calls clean
 * must pass; one that does not is a fault in the watch. */
int vm_swatch_marks_intact(uint32_t ea, uint32_t len);

/* A write to [ea, ea+len) HAS BEEN made by code that does not ask the table.
 * Cheap when no line of the span is watched (and one load when the watch is
 * off). Safe from any thread, with or without the lock-line lock held. */
void vm_swatch_note(uint32_t ea, uint32_t len);
/* 1 = the line of ea is watched just now (for counting in proof runs) */
int vm_swatch_watched(uint32_t ea);

/* Takes the marks off every page a write was noted on since the last call.
 * The consumer's thread, once a frame or so. */
void vm_swatch_service(void);

typedef struct {
    uint64_t arms;          /* vm_swatch_arm calls */
    uint64_t lines_marked;  /* lines newly marked by them */
    uint64_t noted;         /* writes noted on a watched line (store reports + vm_swatch_note) */
    uint64_t released;      /* pages whose marks vm_swatch_service took off */
    uint64_t sweeps;        /* 16 MiB regions vm_swatch_service had to scan for such pages */
} vm_swatch_stats_t;
void vm_swatch_stats(vm_swatch_stats_t* out);

#ifdef __cplusplus
}
#endif

#endif /* PS3_VM_SWATCH_H */
