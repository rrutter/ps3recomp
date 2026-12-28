/* Free-space bookkeeping of the resident geometry pool (rsx_vulkan_backend.c), PS3RECOMP_VK_GEO_PACK=1.
 *
 * The older way keeps power-of-two sizes and a free stack per size, and nothing ever changes size: each range
 * wastes the rest of its power of two, and once the pool has been full, what a level's large meshes gave back can
 * never serve small ones. Seen in 5-1: no room for up to 36 entries a frame with 176 MB of 512 held.
 *
 * Here free space is a set of blocks of any length in units of 256 bytes. A returned range joins the free blocks
 * on both sides of it. Blocks hang in lists by length (each power of two in 16 steps, TLSF); a request takes the
 * front of a block from the first list whose blocks all hold it. (A buddy system was tried first: its aligned
 * power-of-two blocks still refused 150 to 600 KB batches with 283 MB of 512 taken.)
 * No GPU calls and no locks: tools/geopool_test.c runs it alone. */
#ifndef RSX_VK_GEOPOOL_H
#define RSX_VK_GEOPOOL_H
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#define GEOPOOL_UNIT 256u
#define GEOPOOL_NONE 0xFFFFFFFFu
#define GEOPOOL_LISTS 384u              /* 16 for lengths under 16, then 16 for each power of two */
typedef struct {
    uint32_t units, used;               /* in units of 256 bytes */
    uint32_t head[GEOPOOL_LISTS];
    uint32_t any[GEOPOOL_LISTS / 32u];  /* a bit for every list that has blocks */
    uint32_t *next, *prev;              /* by a free block's first unit */
    uint32_t* len;                      /* a free block's length at its first and its last unit, 0 everywhere else */
} geopool;

static uint32_t geopool_list(uint32_t n)        /* the list a free block of n units belongs to */
{
    if (n < 16u) return n;
    const uint32_t p = 31u - (uint32_t)__builtin_clz(n);
    return ((p - 3u) << 4) + ((n >> (p - 4u)) & 15u);
}
static void geopool_link(geopool* p, uint32_t at, uint32_t n)
{
    const uint32_t l = geopool_list(n);
    p->len[at] = p->len[at + n - 1u] = n;
    p->prev[at] = GEOPOOL_NONE;
    p->next[at] = p->head[l];
    if (p->head[l] != GEOPOOL_NONE) p->prev[p->head[l]] = at;
    p->head[l] = at;
    p->any[l >> 5] |= 1u << (l & 31u);
}
static void geopool_unlink(geopool* p, uint32_t at)
{
    const uint32_t n = p->len[at], l = geopool_list(n);
    if (p->prev[at] != GEOPOOL_NONE) p->next[p->prev[at]] = p->next[at]; else p->head[l] = p->next[at];
    if (p->next[at] != GEOPOOL_NONE) p->prev[p->next[at]] = p->prev[at];
    if (p->head[l] == GEOPOOL_NONE) p->any[l >> 5] &= ~(1u << (l & 31u));
    p->len[at] = p->len[at + n - 1u] = 0;
}
/* Units [at, at + n) are free: join them with the free blocks before and after. */
static void geopool_put(geopool* p, uint32_t at, uint32_t n)
{
    if (at + n < p->units && p->len[at + n]) { const uint32_t m = p->len[at + n]; geopool_unlink(p, at + n); n += m; }
    if (at && p->len[at - 1u]) { const uint32_t m = p->len[at - 1u]; geopool_unlink(p, at - m); at -= m; n += m; }
    geopool_link(p, at, n);
}
static uint32_t geopool_units(uint32_t bytes) { return (bytes >> 8) + ((bytes & 255u) != 0u); }
static int geopool_init(geopool* p, uint64_t bytes)
{
    memset(p, 0, sizeof *p);
    p->units = (uint32_t)(bytes >> 8);
    for (uint32_t i = 0; i < GEOPOOL_LISTS; i++) p->head[i] = GEOPOOL_NONE;
    p->next = (uint32_t*)malloc((size_t)p->units * 4u);
    p->prev = (uint32_t*)malloc((size_t)p->units * 4u);
    p->len = (uint32_t*)calloc(p->units ? p->units : 1u, 4u);
    if (!p->units || !p->next || !p->prev || !p->len) { free(p->next); free(p->prev); free(p->len); memset(p, 0, sizeof *p); return -1; }
    geopool_link(p, 0, p->units);
    return 0;
}
static void geopool_free_all(geopool* p) { free(p->next); free(p->prev); free(p->len); memset(p, 0, sizeof *p); }
/* 0 and the first unit, or -1 when no free block holds it. */
static int geopool_take(geopool* p, uint32_t n, uint32_t* at)
{
    if (!n || n > p->units) return -1;
    const uint32_t own = geopool_list(n);
    uint32_t b = GEOPOOL_NONE;
    /* every block of a list above the request's own holds it; the own list may hold a fitting one too */
    if (n < 16u) b = p->head[own];
    for (uint32_t w = (own + 1u) >> 5, first = 1; b == GEOPOOL_NONE && w < GEOPOOL_LISTS / 32u; w++, first = 0) {
        const uint32_t bits = first ? p->any[w] & (0xFFFFFFFFu << ((own + 1u) & 31u)) : p->any[w];
        if (bits) b = p->head[(w << 5) + (uint32_t)__builtin_ctz(bits)];
    }
    if (b == GEOPOOL_NONE)
        for (b = p->head[own]; b != GEOPOOL_NONE && p->len[b] < n; b = p->next[b]) {}
    if (b == GEOPOOL_NONE) return -1;
    const uint32_t have = p->len[b];
    geopool_unlink(p, b);
    if (have > n) geopool_link(p, b + n, have - n);
    p->used += n;
    *at = b;
    return 0;
}
/* The longest free block, in units: it hangs in the highest list that has any. For the log only. */
static uint32_t geopool_largest(const geopool* p)
{
    for (uint32_t w = GEOPOOL_LISTS / 32u; w-- > 0u;) {
        if (!p->any[w]) continue;
        uint32_t m = 0;
        for (uint32_t b = p->head[(w << 5) + 31u - (uint32_t)__builtin_clz(p->any[w])]; b != GEOPOOL_NONE; b = p->next[b]) if (p->len[b] > m) m = p->len[b];
        return m;
    }
    return 0;
}
static void geopool_give(geopool* p, uint32_t at, uint32_t n) { p->used -= n; geopool_put(p, at, n); }
#endif
