/*
 * ps3recomp - one byte per 4 KiB guest page: "a store here must go out of line"
 *
 * The lifted PPU code's inline store asks three things before it may write
 * guest memory directly: is a store diagnostic armed (g_st_diag), has any SPU
 * ever reserved a line (g_spu_coh_bits non-NULL), and is this store's
 * 128-byte line one of them (a bitmap byte and a bit test). That is three
 * memory reads and three branches on every guest store.
 *
 * This table folds the three into one read. A page's byte is nonzero when
 *   - any 128-byte line in the page has been reserved by an SPU
 *     (spu_coh_reserve sets it, with the bitmap bit, and like the bitmap it is
 *     never cleared), or
 *   - a store diagnostic is armed (the arming sites fill the whole table), or
 *   - the page is outside the inline range (the null page's 64 KiB and the raw
 *     SPU windows from 0xE0000000; ppu_loader.cpp fills those at startup).
 * A store to a page whose byte is 0 is therefore a store the old three checks
 * would also have let through; a store to a flagged page takes the same
 * out-of-line vm_write* as before, which tests the exact line. Same results,
 * one predictable branch.
 *
 * It lives in its own header on purpose: spu_coh_bitmap.h is included by the
 * lifted SPU code through spu_dma.h / spu_helpers.h, and touching it rebuilds
 * every lifted SPU image (hours on the PS5 toolchain).
 *
 * Nothing reads the table unless the lifted PPU sources are built to
 * (port/ext/hs_mm_exp.h, HS_MM_EXP >= 3); maintaining it costs one byte test
 * per GETLLAR that needs the lock anyway.
 */

#ifndef SPU_COH_PAGES_H
#define SPU_COH_PAGES_H

#include <stdint.h>
#include <string.h>

#if defined(_MSC_VER) || defined(__MINGW32__)
#  define SPU_COH_PAGES_SHARED __declspec(selectany)
#else
#  define SPU_COH_PAGES_SHARED __attribute__((weak))
#endif

#ifdef __cplusplus
extern "C" {
#endif

#define SPU_COH_PAGE_SHIFT 12
#define SPU_COH_PAGES_N    (1u << (32 - SPU_COH_PAGE_SHIFT))

SPU_COH_PAGES_SHARED unsigned char g_spu_coh_pages[SPU_COH_PAGES_N];

/* A line of this page is reserved. Read before writing, as spu_coh_reserve
 * does for the bitmap: the same few pages are reserved over and over, and a
 * store of the same value would still take the cache line from every reader. */
static inline void spu_coh_pages_mark(uint32_t ea)
{
    unsigned char* p = &g_spu_coh_pages[ea >> SPU_COH_PAGE_SHIFT];
    if (!*p) *p = 1;
}

/* A store diagnostic was armed: every store goes out of line from here on.
 * Not undone when the diagnostic ends; those are debugging sessions. */
static inline void spu_coh_pages_fill_all(void)
{
    memset(g_spu_coh_pages, 1, SPU_COH_PAGES_N);
}

/* [lo, hi) is outside the inline range (hi == 0 means up to 4 GiB). */
static inline void spu_coh_pages_fill_range(uint32_t lo, uint32_t hi)
{
    const uint32_t p0 = lo >> SPU_COH_PAGE_SHIFT;
    const uint32_t p1 = hi ? ((hi + ((1u << SPU_COH_PAGE_SHIFT) - 1u)) >> SPU_COH_PAGE_SHIFT) : SPU_COH_PAGES_N;
    if (p1 > p0) memset(g_spu_coh_pages + p0, 1, p1 - p0);
}

#ifdef __cplusplus
}
#endif

#endif /* SPU_COH_PAGES_H */
