/* WWSJOB_BARRIER_PASS=1 (off by default; 5-1 drain lead of 12-22): cloth, hair and face need not wait for army2.
 *
 * The army's first job appends the army2 jobs (one a battalion), then a command "wait until this counter is 0" (type 2;
 * every army2 job counts it down as it ends), then army3. That command holds the whole list: in 5-1 one long army2 job
 * keeps it up for 0.7 to 0.9 ms a frame while most runners stand idle and some 65 cloth jobs lie behind it. The cloth
 * shares no memory with any job in front of it (WWSJOB_OVERLAP=1 compares every job's reads and writes; the game itself
 * at times queues cloth, hair and face jobs in front of that command, among the army2 jobs).
 *
 * With this on, the wait for ARMY2'S counter, and no other command, may be passed before the counter is 0. It is then a
 * condition of each job behind it instead ("the hold"):
 *   - a job whose module is listed (WWSJOB_BARRIER_MODS, default cloth, hair and face) runs at once. Hair and face must be
 *     on it: in 5-1 the list reads army3, three hair jobs, a face job, then the cloth, so with cloth alone all five workers
 *     claimed a job that had to wait and none reached the cloth;
 *   - every other job is claimed, then waits, BEFORE its inputs are loaded, until the counter has been 0. army3 so never
 *     starts before the last army2 job has ended.
 * One hold a list at a time; a second such command waits as it always did. The hold is set before the claim index moves
 * past the command, and taken off by the very decrement that makes the counter 0 (dec_be16), both under one lock: it
 * can neither be missed nor outlive its round. The game's two waits need no change: they wait for min(next, lane words),
 * and an army2 job or one that is waiting keeps its index in its lane word. A main thread or helper never claims a job
 * that would have to wait.
 *
 * WWSJOB_BARRIER_PASS_AB=<secs>: on and off in turns ("[barrier-pass] on|off"); a hold set in an on turn stays until it is
 *   due. WWSJOB_BARRIER_CHECK=1: a second record of claims and ends, apart from hold and lane words: no job that has to
 *   wait starts while an army2 job in front of the command has not ended, and no wait of the game ends with a job of its
 *   own not ended. Included by wwsjob_native.c only. */
#define WJ_ARMY2 0x423DC202u
static int s_bp_check; static long long s_bp_ab_ticks;
static uint32_t s_bp_mod[8]; static int s_bp_nmod;
static volatile LONG64 s_bp_barriers, s_bp_early, s_bp_waits, s_bp_ticks, s_bp_late, s_bp_ppu, s_bp_checked;
#define WJ_BC_MAX 2048
static volatile unsigned char s_bc[2][WJ_BC_MAX];              /* WWSJOB_BARRIER_CHECK: 1 claimed, 2 ended, +4 an army2 job */
static volatile uint32_t s_bp_ctr;                             /* the counter the last army2 job counts down */
static struct { volatile LONG on; volatile uint32_t ix, ctr; } s_hold[2];
static volatile LONG s_hold_lock;
static void wj_hold_take(void) { while (_InterlockedCompareExchange(&s_hold_lock, 1, 0)) YieldProcessor(); }
static void wj_hold_give(void) { _InterlockedExchange(&s_hold_lock, 0); }
static int wj_bc_list(uint32_t list_ea) { return g_wj_hdr[0] == list_ea + 0x10 ? 0 : g_wj_hdr[1] == list_ea + 0x10 ? 1 : -1; }
static void wj_bp_init(void)
{
    static volatile LONG s_lock;
    while (_InterlockedCompareExchange(&s_lock, 1, 0)) SwitchToThread();
    if (g_wj_bp < 0) {
        const char* e = getenv("WWSJOB_BARRIER_PASS_AB"); const int ab = e ? atoi(e) : 0;
        e = getenv("WWSJOB_BARRIER_PASS"); const int on = e && *e == '1';
        e = getenv("WWSJOB_BARRIER_CHECK"); s_bp_check = e && *e == '1';
        e = getenv("WWSJOB_BARRIER_MODS"); if (!e || !*e) e = "43E2EA02,43069402,423B8402";
        for (char* q; *e && s_bp_nmod < 8; e = *q ? q + 1 : q) { const uint32_t v = (uint32_t)strtoul(e, &q, 16); if (q == e) break; if (v) s_bp_mod[s_bp_nmod++] = v; }
        LARGE_INTEGER f; QueryPerformanceFrequency(&f); s_bp_ab_ticks = (long long)ab * f.QuadPart;
        if (on || ab > 0) {
            fprintf(stderr, "[barrier-pass] jobs of these modules do not wait at a barrier:");
            for (int i = 0; i < s_bp_nmod; i++) fprintf(stderr, " %s %08X", wwsjob_module_label(s_bp_mod[i]), s_bp_mod[i]);
            fprintf(stderr, "; %s%s\n", ab > 0 ? "on and off in turns" : "ON", s_bp_check ? "; every start checked" : "");
        }
        __atomic_store_n(&g_wj_bp, ab > 0 ? 2 : on ? 1 : 0, __ATOMIC_RELEASE);
    }
    _InterlockedExchange(&s_lock, 0);
}
static inline int wj_bp_any(void) { if (__builtin_expect(g_wj_bp < 0, 0)) wj_bp_init(); return g_wj_bp; }
/* may a barrier be passed now? */
static int wj_bp_on(void)
{
    if (wj_bp_any() != 2) return g_wj_bp;
    static volatile LONG s_state = -1;
    LARGE_INTEGER t; QueryPerformanceCounter(&t);
    const LONG on = !((t.QuadPart / s_bp_ab_ticks) & 1);
    if (s_state != on && _InterlockedExchange(&s_state, on) != on) { InterlockedIncrement(&g_wj_epoch); fprintf(stderr, "[barrier-pass] %s\n", on ? "on" : "off"); }
    return on;
}
static int wj_bp_listed(uint32_t sig) { for (int i = 0; i < s_bp_nmod; i++) if (s_bp_mod[i] == sig) return 1; return 0; }
/* the job's module, read where its descriptor says it lies in main memory; anything that does not look like one: not listed */
static int wj_bp_free(uint32_t desc_ea, uint32_t desc_bytes)
{
    const uint32_t ea = wj_desc_module_ea(desc_ea, desc_bytes);
    return ea && be32(ea + 0x20) == 0xC0DEC0DEu && wj_bp_listed(be32(ea));
}
/* does job `ix` stand behind a command passed early whose counter has not been 0 yet? */
static int wj_bp_blocked(uint32_t list_ea, uint32_t ix)
{
    const int l = wj_bc_list(list_ea);
    __atomic_thread_fence(__ATOMIC_SEQ_CST);
    return l >= 0 && s_hold[l].on && s_hold[l].ix < ix;
}
/* the next command `ix` waits for the counter at `ctr`, not 0 as just read. 1 = look at the list again, 0 = wait as always */
static int wj_bp_pass(uint32_t list_ea, uint32_t ix, uint32_t ctr, uint32_t hdr_be, uint32_t new_be, uint64_t sv)
{
    const int l = wj_bc_list(list_ea);
    if (l < 0 || !ctr || ctr != s_bp_ctr || s_hold[l].on) return 0;
    int r = 0;
    wj_hold_take();
    if (!s_hold[l].on) {
        r = 1;
        if (be16(ctr) != 0) {                                  /* a decrement to 0 from here on finds the hold */
            s_hold[l].ix = ix; s_hold[l].ctr = ctr; _InterlockedExchange(&s_hold[l].on, 1);
            if (cas_next_slot(list_ea, hdr_be, new_be, ix, sv, 0)) _InterlockedIncrement64(&s_bp_barriers);
            else _InterlockedExchange(&s_hold[l].on, 0);       /* another runner was first, or a job was pushed */
        }
    }
    wj_hold_give();
    return r;
}
/* dec_be16 has just made the counter at `ea` 0 */
static void wj_bp_zero(uint32_t ea)
{
    if (!s_hold[0].on && !s_hold[1].on && !s_hold_lock) return;
    wj_hold_take();
    for (int l = 0; l < 2; l++) if (s_hold[l].on && s_hold[l].ctr == ea) _InterlockedExchange(&s_hold[l].on, 0);
    wj_hold_give();
}
/* a worker has claimed job `ix` (its lane word says so) and has read nothing of it yet */
static void wj_bp_wait(uint32_t list_ea, uint32_t ix, uint32_t desc_ea, uint32_t desc_bytes)
{
    if (!wj_bp_blocked(list_ea, ix)) return;
    if (wj_bp_free(desc_ea, desc_bytes)) { _InterlockedIncrement64(&s_bp_early); return; }
    LARGE_INTEGER t0, t, f; QueryPerformanceFrequency(&f); QueryPerformanceCounter(&t0);
    for (;;) {
        const LONG gen = g_wj_gen;                             /* before the look: see wj_idle */
        if (!wj_bp_blocked(list_ea, ix)) break;
        if (wj_idle(0, t0.QuadPart, gen, f.QuadPart, f.QuadPart)) YieldProcessor();
    }
    QueryPerformanceCounter(&t);
    _InterlockedIncrement64(&s_bp_waits); _InterlockedExchangeAdd64(&s_bp_ticks, t.QuadPart - t0.QuadPart);
}
static void wj_bc_set(uint32_t list_ea, uint32_t ix, int v)
{
    if (!s_bp_check) return;
    const int l = wj_bc_list(list_ea);
    if (l < 0 || ix >= WJ_BC_MAX) return;
    if (v == 1) {                                              /* claimed: which module is it? */
        const uint32_t slot = list_ea + 0x20 + 8 * ix, ea = wj_desc_module_ea(be32(slot + 4), be16(slot));
        if (ea && be32(ea) == WJ_ARMY2) v |= 4;
    } else v |= s_bc[l][ix] & 4;
    __atomic_store_n(&s_bc[l][ix], (unsigned char)v, __ATOMIC_SEQ_CST);
}
static void wj_bp_report(void)
{
    static volatile LONG64 s_next; LARGE_INTEGER t, f; QueryPerformanceCounter(&t); QueryPerformanceFrequency(&f);
    const LONG64 n = s_next; if (t.QuadPart < n || _InterlockedCompareExchange64(&s_next, t.QuadPart + 10 * f.QuadPart, n) != n) return;
    fprintf(stderr, "[barrier-pass] so far: %lld waits for army2 passed early; %lld listed jobs run early; %lld others waited, mean %.0f us",
            (long long)s_bp_barriers, (long long)s_bp_early, (long long)s_bp_waits, s_bp_waits ? s_bp_ticks * 1e6 / (double)f.QuadPart / (double)s_bp_waits : 0.0);
    if (s_bp_check) fprintf(stderr, "; %lld starts behind it and ends of game waits checked: started too soon %lld, a wait of the game ended too soon %lld; MISMATCHES %lld",
                            (long long)s_bp_checked, (long long)s_bp_late, (long long)s_bp_ppu, (long long)(s_bp_late + s_bp_ppu));
    fprintf(stderr, "\n");
}
/* job `ix` starts now with its module loaded: learns army2's counter; WWSJOB_BARRIER_CHECK: is every army2 job in front of
 * the last counter wait before it over? */
static void wj_bc_start(const WjWorker* w, uint32_t list_ea, uint32_t ix)
{
    if (g_wj_bp <= 0) return;
    const uint32_t sig = spu_ls_read32(w->ctx, WJ_MODULE_LSA);
    if (sig == WJ_ARMY2 && w->n_notify == 1 && s_bp_ctr != w->notify_ea[0]) s_bp_ctr = w->notify_ea[0];
    if (!s_bp_check) return;
    const int l = wj_bc_list(list_ea); if (l < 0 || ix >= WJ_BC_MAX) return;
    uint32_t b = ix; while (b > 0 && be16(list_ea + 0x20 + 8 * (b - 1) + 2) != 2) b--;
    if (!b || be32(list_ea + 0x24 + 8 * (b - 1)) != s_bp_ctr) return;   /* no wait for army2 right in front */
    if (wj_bp_listed(sig)) return;
    _InterlockedIncrement64(&s_bp_checked);
    for (uint32_t k = 0; k + 1 < b; k++)
        if (be16(list_ea + 0x20 + 8 * k + 2) == 1 && __atomic_load_n(&s_bc[l][k], __ATOMIC_SEQ_CST) == 5 && _InterlockedIncrement64(&s_bp_late) <= 8)
            fprintf(stderr, "[barrier-pass] PROTOCOL MISMATCH #: job %u (%s) starts behind the wait at %u while army2 job %u has not ended\n", ix, wwsjob_module_label(sig), b - 1, k);
}
/* the game's wait for every job below `limit` has just ended */
static void wj_bc_wait_ended(uint32_t list_ea, uint32_t limit)
{
    if (!s_bp_check) return;
    const int l = wj_bc_list(list_ea); if (l < 0) return;
    _InterlockedIncrement64(&s_bp_checked);
    for (uint32_t k = 0; k < limit && k < WJ_BC_MAX; k++)
        if (be16(list_ea + 0x20 + 8 * k + 2) == 1 && !(__atomic_load_n(&s_bc[l][k], __ATOMIC_SEQ_CST) & 2) && _InterlockedIncrement64(&s_bp_ppu) <= 8)
            fprintf(stderr, "[barrier-pass] PROTOCOL MISMATCH #: a wait below %u of list 0x%08X ended while job %u has not\n", limit, list_ea, k);
}
