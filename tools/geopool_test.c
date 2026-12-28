/* clang -O2 tools/geopool_test.c -o geopool_test && ./geopool_test
 * Random ranges taken and given back against a map of who owns each unit; at the end everything must join up again. */
#include <stdio.h>
#include "../libs/video/rsx_vk_geopool.h"
static uint32_t r = 2463534242u;
static uint32_t rnd(void) { r ^= r << 13; r ^= r >> 17; r ^= r << 5; return r; }
static int check(const geopool* p, const uint32_t* own, uint32_t* largest)
{
    uint32_t in_lists = 0, blocks = 0, seen = 0;
    *largest = 0;
    for (uint32_t l = 0; l < GEOPOOL_LISTS; l++) {
        if ((p->head[l] != GEOPOOL_NONE) != ((p->any[l >> 5] >> (l & 31u)) & 1u)) return printf("list %u and its bit differ\n", l), 1;
        for (uint32_t b = p->head[l], back = GEOPOOL_NONE; b != GEOPOOL_NONE; back = b, b = p->next[b]) {
            if (p->prev[b] != back || geopool_list(p->len[b]) != l) return printf("block %u in the wrong place\n", b), 1;
            in_lists += p->len[b]; blocks++;
            if (p->len[b] > *largest) *largest = p->len[b];
        }
    }
    for (uint32_t u = 0; u < p->units; ) {
        if (own[u]) { if (p->len[u]) return printf("owned unit %u marked free\n", u), 1; u++; continue; }
        uint32_t e = u; while (e < p->units && !own[e]) e++;
        if (p->len[u] != e - u || p->len[e - 1u] != e - u) return printf("free run %u..%u has lengths %u and %u\n", u, e, p->len[u], p->len[e - 1u]), 1;
        seen++; u = e;
    }
    if (geopool_largest(p) != *largest) return printf("largest %u, not %u\n", geopool_largest(p), *largest), 1;
    return seen != blocks || in_lists + p->used != p->units ? printf("%u runs, %u blocks; %u free + %u used of %u\n", seen, blocks, in_lists, p->used, p->units), 1 : 0;
}
int main(void)
{
    static const uint32_t sizes[] = { 1u, 7u, 4096u, 100000u, 2097152u };        /* the last: 512 MB */
    for (uint32_t s = 0; s < 5; s++) {
        geopool p; const uint32_t U = sizes[s];
        if (geopool_init(&p, (uint64_t)U << 8)) return puts("init failed"), 1;
        uint32_t* own = calloc(U, 4); enum { M = 30000 }; static uint32_t at[M], n[M]; memset(n, 0, sizeof n);
        uint64_t took = 0, full = 0, wrong = 0; const uint32_t steps = U < 100000u ? 400000u : 1000000u; uint32_t big = 0, peak = 0;
        for (uint32_t i = 1; i <= steps; i++) {
            const uint32_t k = rnd() % M;
            if (n[k]) { for (uint32_t u = 0; u < n[k]; u++) { if (own[at[k] + u] != k + 1u) return printf("range %u lost unit %u\n", k, u), 1; own[at[k] + u] = 0; } geopool_give(&p, at[k], n[k]); n[k] = 0; }
            else {
                const uint32_t bytes = 1u + rnd() % (256u << (rnd() % 12u)); const uint32_t w = geopool_units(bytes);
                if ((uint64_t)w * 256u < bytes || (uint64_t)(w - 1u) * 256u >= bytes) return puts("units wrong"), 1;
                if (geopool_take(&p, w, &at[k])) {
                    full++;
                    if (full % 5000u == 1u) { if (check(&p, own, &big)) return 1; if (big >= w) wrong++; }      /* refused although a block held it */
                    continue;
                }
                if (at[k] + w > U) return puts("past the end"), 1;
                for (uint32_t u = 0; u < w; u++) { if (own[at[k] + u]) return printf("unit %u given twice\n", at[k] + u), 1; own[at[k] + u] = k + 1u; }
                n[k] = w; took++;
            }
            if (p.used > peak) peak = p.used;
            if (i % (steps / 20u) == 0 && check(&p, own, &big)) return 1;
        }
        const uint32_t held = p.used;
        for (uint32_t k = 0; k < M; k++) if (n[k]) { for (uint32_t u = 0; u < n[k]; u++) own[at[k] + u] = 0; geopool_give(&p, at[k], n[k]); }
        if (check(&p, own, &big) || p.used || big != U) return puts("not whole at the end"), 1;
        printf("%u units: %llu taken, %llu refused (%llu wrongly), at most %u held, %u before the end: OK\n", U, (unsigned long long)took, (unsigned long long)full, (unsigned long long)wrong, peak, held);
        if (wrong) return 1;
        geopool_free_all(&p); free(own);
    }
    return 0;
}
