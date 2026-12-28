/* Committed-page bitmap: one bit per 64 KB page across the 4 GB guest space
 * (8 KB total). The MFC DMA guard (mfc_ea_range_committed in spu_dma.h) tests
 * these bits instead of calling VirtualQuery per transfer -- the syscall version
 * measured 94 CPU-s in a 50 s run.
 *
 * Storage lives here, in the runtime, because spu_dma.h is a header inlined into
 * whichever TU handles MFC (the runtime's spu_channels.c, or a per-game override
 * of it). It used to be defined in lbp/main.cpp, which made every other port fail
 * to link. Titles whose demand-commit fault handler seeds the bitmap just declare
 * `extern uint8_t g_vm_page_bitmap[65536/8]` and set bits; the guard treats it as
 * a self-healing cache (miss -> one VirtualQuery -> remember), so a port that
 * never seeds it is correct, just slower on first touch per page. */

unsigned char g_vm_page_bitmap[65536 / 8];

/* ---------------------------------------------------------------------------
 * Guest memory the GPU reads (HS_GEO: the RSX's local memory, imported once).
 *
 * On the PS5 a page's protection names the CPU's and the GPU's rights together (0x1 0x2 CPU read, write; 0x10 0x20 GPU).
 * mprotect(read | write) names the CPU's only. mfc_ea_range_committed's miss does that to every 64 KB piece at its first
 * SPU transfer, because VirtualQuery cannot ask that kernel and answers "nothing there": harmless while the CPU alone
 * reads guest memory, the end of the program at the GPU's next read of the piece otherwise (flights 243, 244).
 *
 * ps3_gpu_range_set   the range, before anything touches it. fix: its pieces are marked as committed in the table
 *                     above, so the miss never happens for them
 * ps3_gpu_range_note  the shims call it before they change a protection or a mapping: counted, the first ones printed
 * ps3_gpu_range_check the pages the GPU may not read: asked from the kernel on the PS5; elsewhere from the books
 *                     (pieces the SPUs touched first since the grant, and the noted calls), which is the emulation
 * -------------------------------------------------------------------------*/
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#if defined(__PROSPERO__)
int32_t sceKernelMprotect(const void* address, size_t length, int protection);
int32_t sceKernelQueryMemoryProtection(void* address, void** start, void** end, uint32_t* protection);
#include <sys/mman.h>
#endif
extern uint8_t* vm_base;
#define GR_PAGE 0x4000u
static uint32_t s_gr_lo, s_gr_hi;
static unsigned char s_gr_was[65536 / 8];               /* the table when the GPU got its rights */
static unsigned char s_gr_hit[0x10000000u / GR_PAGE];   /* pages a noted call hit since */
volatile unsigned g_ps3_gpu_range_calls;                /* noted calls, ever */
volatile unsigned g_ps3_gpu_range_ok = 0xFFFFFFFFu;     /* ... at the last check that found nothing wrong */

void ps3_gpu_range_set(uint32_t lo, uint32_t hi, int fix)
{
    if (hi - lo > 0x10000000u) return;
    s_gr_lo = lo; s_gr_hi = hi;
    if (fix) for (uint32_t p = lo >> 16; p < hi >> 16; p++) g_vm_page_bitmap[p >> 3] |= (unsigned char)(1u << (p & 7u));
    memcpy(s_gr_was, g_vm_page_bitmap, sizeof s_gr_was);
    fprintf(stderr, "[geo-rights] %08X-%08X: %s\n", lo, hi, fix ? "marked as committed, no SPU transfer changes its pages (the fix)" : "THE FIX IS OFF, SPU transfers take the GPU's rights away");
}
void ps3_gpu_range_granted(void)
{
    memcpy(s_gr_was, g_vm_page_bitmap, sizeof s_gr_was);
    memset(s_gr_hit, 0, sizeof s_gr_hit);
}
void ps3_gpu_range_note(const void* host, size_t bytes, int prot, const char* who)
{
    if (!s_gr_hi || !bytes) return;
    const uint64_t a = (uint64_t)((uintptr_t)host - (uintptr_t)vm_base), b = a + bytes;
    if (a >= 0x100000000ull || b <= s_gr_lo || a >= s_gr_hi) return;
    const uint32_t lo = a > s_gr_lo ? (uint32_t)a : s_gr_lo, hi = b < s_gr_hi ? (uint32_t)b : s_gr_hi;
    memset(s_gr_hit + (lo - s_gr_lo) / GR_PAGE, 1, (hi - 1u - s_gr_lo) / GR_PAGE - (lo - s_gr_lo) / GR_PAGE + 1u);
    const unsigned n = __atomic_add_fetch(&g_ps3_gpu_range_calls, 1u, __ATOMIC_SEQ_CST);
    if (n <= 24u || !(n & 255u))
        { fprintf(stderr, "[geo-rights] %sCALL %u on the GPU's range: %s, %08X, %u KB, protection %d, from %p\n", n == 1u ? "THE FIRST " : "", n, who, lo, (hi - lo + 1023u) >> 10, prot, __builtin_return_address(0)); fflush(stderr); }
}
/* After a noted call: what it returned, and what the kernel says of the page now. The first four, flushed. */
void ps3_gpu_range_did(const void* host, int rc, int err)
{
    static volatile unsigned s_n;
    if (!s_gr_hi || (uintptr_t)host < (uintptr_t)vm_base + s_gr_lo || (uintptr_t)host >= (uintptr_t)vm_base + s_gr_hi) return;
    if (__atomic_add_fetch(&s_n, 1u, __ATOMIC_RELAXED) > 4u) return;
    uint32_t now = 0; int q = -1;
#if defined(__PROSPERO__)
    void *s, *e; q = sceKernelQueryMemoryProtection((void*)(uintptr_t)host, &s, &e, &now);
#endif
    fprintf(stderr, "[geo-rights] that call returned %d, errno %d; the page's rights now: %s%02X\n", rc, rc ? err : 0, q ? "not asked, " : "", now); fflush(stderr);
}
/* HS_GEO_AS_PS5=1 (Windows, Linux): mfc_ea_range_committed is told what the PS5's VirtualQuery says of a page of the range,
 * "nothing there", and so makes the call it makes there. The page is committed already: the call changes nothing here. */
int ps3_gpu_range_as_ps5(const void* host)
{
    static int on = -1;
    if (on < 0) { const char* e = getenv("HS_GEO_AS_PS5"); on = e && *e == '1'; }
    return on && s_gr_hi && (uintptr_t)host >= (uintptr_t)vm_base + s_gr_lo && (uintptr_t)host < (uintptr_t)vm_base + s_gr_hi;
}
/* The SPUs' transfers into and out of the range (tests; spu_dma.h, mfc_do_transfer): 64 KB pieces and bytes each way. */
static unsigned char s_gr_put[4096], s_gr_get[4096];
static unsigned long long s_gr_putn, s_gr_putb, s_gr_getn, s_gr_getb;
void ps3_gpu_range_dma(uint32_t ea, uint32_t size, int put)
{
    if (ea < s_gr_lo || ea >= s_gr_hi) return;
    for (uint32_t p = (ea - s_gr_lo) >> 16, e = (ea - s_gr_lo + (size ? size - 1u : 0u)) >> 16; p <= e && p < 4096u; p++) (put ? s_gr_put : s_gr_get)[p] = 1;
    __atomic_add_fetch(put ? &s_gr_putn : &s_gr_getn, 1ull, __ATOMIC_RELAXED);
    __atomic_add_fetch(put ? &s_gr_putb : &s_gr_getb, (unsigned long long)size, __ATOMIC_RELAXED);
}
static int gr_lost(uint32_t ea)
{
    const uint32_t p = ea >> 16;
    return s_gr_hit[(ea - s_gr_lo) / GR_PAGE] || ((g_vm_page_bitmap[p >> 3] & ~s_gr_was[p >> 3]) >> (p & 7u) & 1);
}
/* By the books: the first address in [ea, ea + bytes) whose page has lost its rights since the grant, 0 = none. */
uint32_t ps3_gpu_range_lost(uint32_t ea, uint32_t bytes)
{
    if (!bytes || ea < s_gr_lo || ea >= s_gr_hi) return 0;
    const uint64_t end = (uint64_t)ea + bytes < s_gr_hi ? (uint64_t)ea + bytes : s_gr_hi;
    for (uint64_t a = ea & ~(GR_PAGE - 1u); a < end; a += GR_PAGE) if (gr_lost((uint32_t)a)) return (uint32_t)a;
    return 0;
}
unsigned ps3_gpu_range_check(const char* when)
{
    if (!s_gr_hi) return 0;
    const unsigned calls = __atomic_load_n(&g_ps3_gpu_range_calls, __ATOMIC_SEQ_CST);
    unsigned bad = 0, odd = 0, said = 0, books = 0; char at[160]; size_t o = 0; at[0] = 0;
    for (uint32_t a = s_gr_lo; a < s_gr_hi; a += GR_PAGE) books += (unsigned)gr_lost(a);
#if defined(__PROSPERO__)
    unsigned asked = 0; int rc = 0;
    for (uint64_t a = s_gr_lo; a < s_gr_hi;) {
        void *s = NULL, *e = NULL; uint32_t p = 0;
        rc = sceKernelQueryMemoryProtection(vm_base + a, &s, &e, &p); asked++;
        if (rc != 0) break;
        uint64_t n = ((uint64_t)((uintptr_t)e - (uintptr_t)vm_base) + GR_PAGE - 1u) & ~(uint64_t)(GR_PAGE - 1u);   /* whether e is the last byte or the one after it */
        if (n <= a) n = a + GR_PAGE;
        if (n > s_gr_hi) n = s_gr_hi;
        const unsigned pages = (unsigned)((n - a) / GR_PAGE);
        if (!(p & 0x10u)) { bad += pages; if (said++ < 8u) o += (size_t)snprintf(at + o, sizeof at - o, " %08X(%02X)", (unsigned)a, p); }
        else if ((p & 0x33u) != 0x33u) odd += pages;
        a = n;
    }
    if (rc != 0) { bad = books; fprintf(stderr, "[geo-rights] the kernel does not answer (code 0x%X after %u questions): by the books instead\n", (unsigned)rc, asked); }
#else
    const unsigned asked = 0;
    for (uint32_t a = s_gr_lo; a < s_gr_hi; a += GR_PAGE)
        if (gr_lost(a)) { bad++; if (!(a & 0xFFFFu) && said++ < 8u) o += (size_t)snprintf(at + o, sizeof at - o, " %08X", a); }
#endif
    __atomic_store_n(&g_ps3_gpu_range_ok, bad ? 0xFFFFFFFFu : calls, __ATOMIC_SEQ_CST);
    fprintf(stderr, "[geo-rights] %s: %u pages of 16 KB, %u the GPU may NOT read%s%s, %u with other rights; by the books %u; calls on the range so far %u; %u questions\n",
            when, (s_gr_hi - s_gr_lo) / GR_PAGE, bad, bad ? ", first at" : "", at, odd, books, calls, asked);
#if !defined(__PROSPERO__)
    { unsigned w = 0, r = 0; char wa[200]; size_t k = 0; wa[0] = 0;
      for (unsigned i = 0; i < 4096u; i++) { r += s_gr_get[i]; if (s_gr_put[i] && w++ < 12u) k += (size_t)snprintf(wa + k, sizeof wa - k, " %08X", s_gr_lo + (i << 16)); }
      if (w || r) fprintf(stderr, "[geo-rights] SPU transfers in the range so far: writes %llu, %.1f MB, into %u pieces of 64 KB, first%s; reads %llu, %.1f MB, from %u\n",
                          s_gr_putn, s_gr_putb / 1048576.0, w, wa, s_gr_getn, s_gr_getb / 1048576.0, r); }
#endif
    fflush(stderr);
    return bad;
}
/* PS5, at the start, on the range's last 64 KB, which lie behind the game's 249 MB: what does mprotect(read | write), the
 * call in question, leave of the GPU's rights? The answer to the cause of flights 243 and 244, and no risk. */
void ps3_gpu_range_test(void)
{
#if defined(__PROSPERO__)
    uint8_t* p = vm_base + s_gr_hi - 0x10000u; void *s, *e; uint32_t a = 0, b = 0, c = 0;
    const int ra = sceKernelQueryMemoryProtection(p, &s, &e, &a);
    const int m = mprotect(p, 0x10000u, PROT_READ | PROT_WRITE);
    const int rb = sceKernelQueryMemoryProtection(p, &s, &e, &b);
    const int g = sceKernelMprotect(p, 0x10000u, 0x33);
    const int rc = sceKernelQueryMemoryProtection(p, &s, &e, &c);
    fprintf(stderr, "[geo-rights] test: rights %02X, after mprotect(read, write) %02X (it returned %d), given back %02X; codes 0x%X 0x%X 0x%X 0x%X: %s\n", a, b, m, c,
            (unsigned)ra, (unsigned)rb, (unsigned)g, (unsigned)rc, ra || rb ? "the kernel does not answer" : (a & 0x10u) && !(b & 0x10u) ? "mprotect TAKES THE GPU'S RIGHTS AWAY" : "mprotect leaves them");
#endif
}
