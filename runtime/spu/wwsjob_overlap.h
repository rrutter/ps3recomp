/* WWSJOB_OVERLAP=1 (diagnostic, read only, off by default; 5-1 drain lead of 12-22): which jobs of a list share memory.
 * Every job that runs on this runner (worker, helping main thread, helper thread, four-at-a-time batch) has its main-memory
 * ranges recorded: buffer sets loaded before it (read), each MFC get / put / atomic it issues, the counters it decrements at
 * its end, its descriptor. When a slot index comes round again (the list was reset: every job of the last round has ended)
 * the round is compared: every job X in front of a hold (command type 2 or 3) against every job Y behind it, by module
 * pair. "Y may run before X has ended" is safe only if every count of the pair is 0.
 * Ranges are exact bytes; an atomic counts as a read and a write of its 128-byte line. Included by wwsjob_native.c only. */
typedef struct { uint32_t a, n; uint8_t k; } WjOvR;                 /* k: 1 read, 2 write, 3 atomic line, 4 end counter */
typedef struct WjOvJob { uint32_t index, sig, bar, btype, bctr;   /* bar: 1 + the last hold in front of it (type 3 = every earlier job; type 2 = until the u16 at bctr is 0), 0 = none */ int nr, cap, live; uint8_t runner; WjOvR* r; } WjOvJob;
#define WJ_OV_MAX 1400
typedef struct { uint32_t ea; WjOvJob* slot[WJ_OV_MAX]; } WjOvList;
static WjOvList s_ov[2];
static volatile LONG s_ov_lock;
static struct { spu_context* ctx; WjOvJob* job; } s_ov_ctx[96]; static volatile LONG s_ov_nctx;
static int wj_ov_on(void)
{
    static int v = -1;
    if (v < 0) { const char* e = getenv("WWSJOB_OVERLAP"); const int on = e && *e == '1'; if (on) { g_wj_ov = 1; g_wj_trace_any = 1; fprintf(stderr, "[overlap] on: every job's reads and writes are compared, list by list\n"); } v = on; }
    return v;
}
static void wj_ov_take(void) { while (_InterlockedCompareExchange(&s_ov_lock, 1, 0)) SwitchToThread(); }
static void wj_ov_give(void) { _InterlockedExchange(&s_ov_lock, 0); }
static void wj_ov_add(WjOvJob* j, uint32_t a, uint32_t n, int k)
{
    if (!n) return;
    if (j->nr) { WjOvR* l = &j->r[j->nr - 1]; if (l->k == k && l->a + l->n == a) { l->n += n; return; } }
    if (j->nr == j->cap) { j->cap = j->cap ? j->cap * 2 : 64; j->r = (WjOvR*)realloc(j->r, (size_t)j->cap * sizeof(WjOvR)); }
    j->r[j->nr].a = a; j->r[j->nr].n = n; j->r[j->nr].k = (uint8_t)k; j->nr++;
}
/* by pair of modules. hit: [0] Y reads what X writes, [1] Y writes what X reads or writes, [2] an atomic of either is involved, [3] both count the same counter down */
typedef struct { uint32_t x, y; long long pairs, hit[4]; } WjOvPair;   /* X in front of a barrier, Y behind it */
/* the holds themselves: type, who counts the counter down (0 = no job in front of it does), the first module behind */
typedef struct { uint32_t type, by, first; long long n; } WjOvHold;
static WjOvHold s_ovh[64]; static int s_novh;
static WjOvPair s_ovp[256]; static int s_novp;
static long long s_ov_rounds, s_ov_jobs, s_ov_ranges, s_ov_busy, s_ov_brounds;
static WjOvPair* wj_ov_pair(uint32_t x, uint32_t y)
{
    for (int i = 0; i < s_novp; i++) if (s_ovp[i].x == x && s_ovp[i].y == y) return &s_ovp[i];
    if (s_novp == 256) return &s_ovp[255];
    s_ovp[s_novp].x = x; s_ovp[s_novp].y = y; return &s_ovp[s_novp++];
}
static int wj_ov_cmp(const void* a, const void* b) { const uint32_t x = *(const uint32_t*)a, y = *(const uint32_t*)b; return x < y ? -1 : x > y; }
typedef struct { uint32_t a, e; int k; WjOvJob* j; } WjOvW;
static void wj_ov_round(WjOvList* l)
{
    static WjOvW* w; static int cap; static uint32_t* mx; int n = 0;
    int njobs = 0; uint32_t bmax = 0;
    for (int i = 0; i < WJ_OV_MAX; i++) if (l->slot[i]) { njobs++; s_ov_ranges += l->slot[i]->nr; if (l->slot[i]->live) s_ov_busy++; if (l->slot[i]->bar > bmax) bmax = l->slot[i]->bar; }
    s_ov_rounds++; s_ov_jobs += njobs;
    if (bmax) {                                                     /* rounds with a barrier: x = every job in front of one, y = the jobs behind that one */
        s_ov_brounds++;
        for (int i = 0; i < WJ_OV_MAX && (uint32_t)i < bmax; i++) {
            WjOvJob* j = l->slot[i]; if (!j) continue;
            for (int r = 0; r < j->nr; r++) {
                if (n == cap) { cap = cap ? cap * 2 : 4096; w = (WjOvW*)realloc(w, (size_t)cap * sizeof *w); mx = (uint32_t*)realloc(mx, (size_t)cap * sizeof *mx); }
                w[n].a = j->r[r].a; w[n].e = j->r[r].a + j->r[r].n; w[n].k = j->r[r].k; w[n].j = j; n++;
            }
        }
        qsort(w, (size_t)n, sizeof *w, wj_ov_cmp);                  /* by start; mx = highest end so far */
        uint32_t m = 0; for (int i = 0; i < n; i++) { if (w[i].e > m) m = w[i].e; mx[i] = m; }
        for (int i = 0, seen = 0; i < WJ_OV_MAX; i++) {
            WjOvJob* y = l->slot[i]; if (!y || !y->bar) continue;
            if ((int)y->bar != seen) {                              /* the first job behind this hold */
                seen = (int)y->bar; uint32_t by = 0;
                if (y->btype == 2) for (int c = 0; c < n && !by; c++) if (w[c].k == 4 && w[c].a == y->bctr && w[c].j->index + 1 < y->bar) by = w[c].j->sig;
                int h = 0; while (h < s_novh && (s_ovh[h].type != y->btype || s_ovh[h].by != by || s_ovh[h].first != y->sig)) h++;
                if (h < 64) { if (h == s_novh) { s_ovh[h].type = y->btype; s_ovh[h].by = by; s_ovh[h].first = y->sig; s_novh++; } s_ovh[h].n++; }
            }
            const char* nm = wwsjob_module_label(y->sig);          /* army3 is the control: it must share (it reads what army2 writes) */
            for (uint32_t q = 0; q + 1 < y->bar; q++) { WjOvJob* x = l->slot[q]; if (x) wj_ov_pair(x->sig, y->sig)->pairs++; }
            for (int r = 0; r < y->nr; r++) {
                const uint32_t a = y->r[r].a, e = a + y->r[r].n; const int ky = y->r[r].k;
                int lo = 0, hi = n; while (lo < hi) { const int c = (lo + hi) / 2; if (w[c].a < e) lo = c + 1; else hi = c; }
                for (int c = lo - 1; c >= 0 && mx[c] > a; c--) {
                    if (w[c].e <= a || w[c].j->index + 1 >= y->bar) continue;
                    const int kx = w[c].k; int h;
                    if (kx == 1 && ky == 1) continue;               /* both only read it */
                    if (kx == 4 && ky == 4) h = 3; else if (kx >= 3 || ky >= 3) h = 2; else if (ky == 1) h = 0; else h = 1;
                    WjOvPair* p = wj_ov_pair(w[c].j->sig, y->sig);
                    if (p->hit[h]++ < 3)
                        fprintf(stderr, "[overlap] %s #%u %s 0x%08X+0x%X; barrier #%u; %s #%u %s 0x%08X+0x%X\n", wwsjob_module_label(w[c].j->sig), w[c].j->index,
                                kx == 1 ? "reads" : kx == 2 ? "writes" : kx == 3 ? "atomic on" : "counts down", w[c].a, w[c].e - w[c].a, y->bar - 1, nm, y->index,
                                ky == 1 ? "reads" : ky == 2 ? "writes" : ky == 3 ? "atomic on" : "counts down", a, e - a);
                }
            }
        }
    }
    for (int i = 0; i < WJ_OV_MAX; i++) if (l->slot[i]) { free(l->slot[i]->r); free(l->slot[i]); l->slot[i] = NULL; }
    static long long s_next = 0; LARGE_INTEGER f, t; QueryPerformanceFrequency(&f); QueryPerformanceCounter(&t);
    if (t.QuadPart > s_next) {
        s_next = t.QuadPart + 10 * f.QuadPart;
        fprintf(stderr, "[overlap] so far: %lld rounds, %lld with a barrier, %lld jobs, %lld ranges, rounds compared with a job still running %lld\n", s_ov_rounds, s_ov_brounds, s_ov_jobs, s_ov_ranges, s_ov_busy);
        for (int i = 0; i < s_novh; i++)
            fprintf(stderr, "[overlap]   hold type %u, counted down by %s, first job behind it %s: %lld\n", s_ovh[i].type, s_ovh[i].type == 3 ? "(every earlier job)" : s_ovh[i].by ? wwsjob_module_label(s_ovh[i].by) : "NO JOB IN FRONT", wwsjob_module_label(s_ovh[i].first), s_ovh[i].n);
        for (int i = 0; i < s_novp; i++)
            fprintf(stderr, "[overlap]   %-10s, barrier, %-10s: %lld job pairs | the later one reads what the first writes %lld, writes what it touches %lld, atomic %lld, same end counter %lld\n",
                    wwsjob_module_label(s_ovp[i].x), wwsjob_module_label(s_ovp[i].y), s_ovp[i].pairs, s_ovp[i].hit[0], s_ovp[i].hit[1], s_ovp[i].hit[2], s_ovp[i].hit[3]);
    }
}
/* after stage(): the sets are known, nothing has been issued yet */
static void wj_ov_begin(WjWorker* w, uint32_t list_ea, uint32_t index)
{
    if (!wj_ov_on() || index >= WJ_OV_MAX) return;
    WjOvJob* j = (WjOvJob*)calloc(1, sizeof *j);
    j->index = index; j->sig = spu_ls_read32(w->ctx, WJ_MODULE_LSA); j->live = 1;
    for (uint32_t k = index; k-- > 0; ) { const uint32_t t = be16(list_ea + 0x20 + 8 * k + 2); if (t == 2 || t == 3) { j->bar = k + 1; j->btype = t; j->bctr = t == 2 ? be32(list_ea + 0x24 + 8 * k) : 0; break; } }
    wj_ov_add(j, w->desc_ea, w->desc_bytes, 1);
    for (int s = 0; s < 16; s++) if (w->set[s].ea && w->set[s].loaded && w->set[s].lsa != WJ_MODULE_LSA) wj_ov_add(j, w->set[s].ea, w->set[s].bytes, 1);
    for (uint32_t i = 0; i < w->n_notify; i++) wj_ov_add(j, w->notify_ea[i], 2, 4);
    wj_ov_take();
    WjOvList* l = !s_ov[0].ea || s_ov[0].ea == list_ea ? &s_ov[0] : &s_ov[1];
    l->ea = list_ea;
    if (l->slot[index]) wj_ov_round(l);
    l->slot[index] = j;
    int k = 0; while (k < s_ov_nctx && s_ov_ctx[k].ctx != w->ctx) k++;
    if (k == s_ov_nctx && k < 96) { s_ov_ctx[k].ctx = w->ctx; s_ov_ctx[k].job = j; __atomic_store_n(&s_ov_nctx, k + 1, __ATOMIC_SEQ_CST); }
    else if (k < 96) s_ov_ctx[k].job = j;
    wj_ov_give();
}
static void wj_ov_end(WjWorker* w)
{
    if (!wj_ov_on()) return;
    const int n = s_ov_nctx;
    for (int k = 0; k < n; k++) if (s_ov_ctx[k].ctx == w->ctx && s_ov_ctx[k].job) { s_ov_ctx[k].job->live = 0; s_ov_ctx[k].job = NULL; }
}
static void wj_ov_cmd(spu_context* ctx, uint32_t v)
{
    const int n = s_ov_nctx; WjOvJob* j = NULL;
    for (int k = 0; k < n; k++) if (s_ov_ctx[k].ctx == ctx) { j = s_ov_ctx[k].job; break; }
    if (!j) return;
    const uint32_t c = v & 0xFFu;
    if (c == 0xD0u || c == 0xB4u || c == 0xB0u || c == 0xB8u) { wj_ov_add(j, ctx->mfc_eal & ~127u, 128, c == 0xD0u ? 1 : 3); return; }   /* getllar reads the line; putllc / putlluc / putqlluc */
    if (c == 0x89u) { wj_ov_add(j, ctx->mfc_eal & ~127u, (ctx->mfc_size + 127u) & ~127u, 2); return; }      /* sdcrz: lines set to zero */
    if (c & 0x80u) return;                                          /* barriers, signals, cache hints */
    const int put = (c & 0x20u) && !(c & 0x40u), get = (c & 0x40u) != 0;
    if (!put && !get) return;
    if (!(c & 0x04u)) { wj_ov_add(j, ctx->mfc_eal, ctx->mfc_size, put ? 2 : 1); return; }
    const uint32_t list = ctx->mfc_eal & 0x3FFFFu, m = ctx->mfc_size / 8;
    for (uint32_t i = 0; i < m; i++) {
        const uint32_t el = (list + i * 8) & 0x3FFFFu, sf = spu_ls_read32(ctx, el);
        wj_ov_add(j, spu_ls_read32(ctx, el + 4), sf & 0x7FFF, put ? 2 : 1);
    }
}
