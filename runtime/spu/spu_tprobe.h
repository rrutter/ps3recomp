/* SPU_TASK_PROBE=1 (measures only, default off): what a SPURS task's time is made of. Included by spu_channels.c alone.
 *
 * Per task (one host thread runs one task at a time), summed per image and printed every 10 s:
 *   [task-cost]  the stages: load (clear, image, context) | program = work + wait | copy out | exit (the taskset, the next tasks' start) | end
 *   [task-tail]  a program's time after it last took a semaphore: the end of its last job and its good-bye
 *   [task-start] a task started from an SPU thread: the whole call and, in it, the check of the image's bytes and the wait for the taskset lock
 *   [task-cmd]   MFC commands by kind and size: count and time a task (time = our code from the command write to its return)
 *   [task-call]  indirect branches, drains, lookups, channel reads a task
 *   [task-wait]  per caller of a semaphore take (link register): takes, takes that waited, time, laps (event reads), laps with the line
 *                changed, how many ended by an SPU's commit, the caller that last committed the line when the wait began, failed commits
 * A wait = from the first read of the lost-reservation event (Havok's semaphore: GETLLAR, count 0, rdch, ack, again) to the commit
 * that takes the semaphore. The old mark (trace kind 23 up to flight 215) ended only at an event read that found the event, so a
 * thread whose next GETLLAR already saw the count kept the mark while it worked. `old` prints what that mark would have said.
 * `bad` counts a command other than GETLLAR / PUTLLC inside a wait: must stay 0, or a wait holds work.
 *
 * With the event trace on (ps3_ftrace.h), all us from its clock:
 *   23 who line pc          a wait                      28 who line lr | laps with a change << 18    the same wait, who asked
 *   29 who stage image      1 load, 2 copy out, 3 exit, 4 end
 *   30 who ea  pc >> 2 << 16 | cmd << 8 | size / 16     the last 48 commands of a task before its program ended
 *   31 who image bytes-check us                         a task started from this thread
 *   32 to 35: one PIECE of a task, from a wait's end (or the program's start) to its next wait (or the program's end); times are cycles / 64
 *   32 who  commits n << 16 | time,  failed commits n << 16 | time       33 who  getllar n << 16 | time,  transfers n << 16 | time
 *   34 who  indirect calls, drains                                       35 who  bytes moved, cycles / 64 of the whole piece
 * [task-turn]: one line per turn of somebody's switch (spu_tp_turn, called by that switch's own thread): the tasks that began and ended
 *   inside the turn, work and wait apart.
 * Never waits and never prints while it holds its lock (flight 216 froze: the task that printed the table held a spin lock, about 200
 * tasks a second lined up behind it without giving up their CPUs, and on the PS5, where equal priorities take no turns, it never ran
 * again). A task that finds the lock taken leaves its numbers out ("left out"); the table is copied under the lock and written after it.
 * The sampler (PS3_SAMPLE_MODULES) gets the state as the module: 0xF0C0 << 16 | image index << 4 | 0 other, 1 work, 2 wait, 3 load, 4 exit. */
enum { TP_LLAR, TP_LLAR_W, TP_LLC, TP_LLC_FAIL, TP_LLUC, TP_G16, TP_G128, TP_G1K, TP_G4K, TP_GBIG, TP_P16, TP_P128, TP_P1K, TP_P4K, TP_PBIG,
       TP_LIST, TP_TAG, TP_NC };
static const char* const s_tp_name[TP_NC] = { "getllar", "getllar-in-wait", "putllc", "putllc-fail", "putlluc", "get16", "get128", "get1k", "get4k",
       "get-big", "put16", "put128", "put1k", "put4k", "put-big", "list", "tag" };
#define TP_WK 24
#define TP_RING 48
typedef struct { uint32_t lr, line, holder; int hv; uint64_t take, wait, cyc, max, laps, wakes, by_spu, fail; } tp_wkey;
typedef struct {
    uint64_t n[TP_NC], cyc[TP_NC], bytes[TP_NC];
    uint64_t tasks, load, prog, wait, copy, exit, end, tail, tail_max, old, bad;
    uint64_t st_n, st_cyc, st_hash, st_lock, rdch, rchcnt, ib, dc, lk;
    tp_wkey w[TP_WK];
} tp_sum;
typedef struct spu_tprobe {
    volatile unsigned int* tag;         /* the sampler's word (s_tp_tag: it outlives the thread) */
    int on, in_prog; uint32_t img; int ix; uint32_t who;
    uint64_t t0, t_prog, t_prog1, t_exit1, t_take;
    uint64_t w0, old0, f_w0; uint32_t w_line, w_lr, w_pc, w_changed, w_holder; uint64_t w_laps, w_wakes;
    uint64_t f_mark, c_ib, c_dc, c_lk;
    unsigned turn;
    uint32_t rn; struct { uint64_t t0, t1; uint32_t ea, b; } ring[TP_RING];
    uint64_t pc_f0, pc_t0, pc_n[TP_NC], pc_cyc[TP_NC], pc_bytes, pc_ib, pc_dc;      /* the piece that runs now (kinds 32 to 35) */
    tp_sum s;
} spu_tprobe;
#define SPU_TS_PROBE 17                 /* SPU_TS slot (spu_context.h: 0 to 16 are taken, 20 exist) */
volatile int g_spu_tp = -1;             /* -1 unread, 0 off, 1 on */
static SPU_THREAD_LOCAL spu_tprobe t_tp;
static volatile unsigned int s_tp_tag[256];
/* who committed a line last (any SPU thread), to name a semaphore's holder: a small direct-mapped table, races only blur a statistic */
static struct { volatile uint32_t line, lr; volatile uint64_t t; } s_tp_last[1024];
#define TP_LAST(ea) (&s_tp_last[((ea) >> 7) * 2654435761u >> 22])
#define TP_NOW() __builtin_ia32_rdtsc()
extern int ps3_prof_tags; void ps3_prof_tag_set(volatile unsigned int* tag);

static int spu_tp_ab(void) { static int v = -1; if (v < 0) { const char* e = getenv("SPU_TASK_PROBE_AB"); v = e ? atoi(e) : 0; } return v; }
static int spu_tp_init(void)
{
    const char* e = getenv("SPU_TASK_PROBE");
    const int v = e && atoi(e) > 0;
    if (v) fprintf(stderr, "[task-cost] SPU_TASK_PROBE on: stages, waits, commands of every SPURS task, a table every 10 s\n");
    return g_spu_tp = v;
}
/* the running task's record, or 0: off, or this context is not a task */
static inline spu_tprobe* spu_tp_of(spu_context* ctx)
{
    if (__builtin_expect(g_spu_tp <= 0, 1)) return 0;
    spu_tprobe* const p = SPU_TS(ctx, SPU_TS_PROBE, t_tp);
    return p->in_prog ? p : 0;
}
static inline void spu_tp_state(spu_tprobe* p, unsigned st) { *p->tag = 0xF0C00000u | (unsigned)p->ix << 4 | st; }
/* pieces: only while a trace window is open. The counters are this thread's own */
static void spu_tp_piece_begin(spu_tprobe* p)
{
    extern SPU_THREAD_LOCAL unsigned long long g_spu_cnt_ib, g_spu_cnt_dc;
    if (!PS3_FT_ON()) { p->pc_f0 = 0; return; }
    memcpy(p->pc_n, p->s.n, sizeof p->pc_n); memcpy(p->pc_cyc, p->s.cyc, sizeof p->pc_cyc);
    p->pc_bytes = 0; for (int c = 0; c < TP_NC; c++) p->pc_bytes += p->s.bytes[c];
    p->pc_ib = g_spu_cnt_ib; p->pc_dc = g_spu_cnt_dc; p->pc_f0 = ps3_ft_now(); p->pc_t0 = TP_NOW();
}
static inline uint32_t spu_tp_pack(uint64_t n, uint64_t cyc) { cyc >>= 6; return (uint32_t)(n > 0xFFFF ? 0xFFFF : n) << 16 | (uint32_t)(cyc > 0xFFFF ? 0xFFFF : cyc); }
static void spu_tp_piece_end(spu_tprobe* p)
{
    extern SPU_THREAD_LOCAL unsigned long long g_spu_cnt_ib, g_spu_cnt_dc;
    if (!p->pc_f0) return;
    const uint64_t f0 = p->pc_f0, c1 = TP_NOW(), f1 = ps3_ft_now(); p->pc_f0 = 0;
    if (!PS3_FT_ON()) return;
#define TP_D(c) spu_tp_pack(p->s.n[c] - p->pc_n[c], p->s.cyc[c] - p->pc_cyc[c])
    uint64_t n = 0, y = 0, b = 0;
    for (int c = TP_G16; c <= TP_LIST; c++) { n += p->s.n[c] - p->pc_n[c]; y += p->s.cyc[c] - p->pc_cyc[c]; }
    for (int c = 0; c < TP_NC; c++) b += p->s.bytes[c];
    ps3_ft_span(32, p->who, TP_D(TP_LLC), TP_D(TP_LLC_FAIL), f0, f1);
    ps3_ft_span(33, p->who, TP_D(TP_LLAR), spu_tp_pack(n, y), f0, f1);
    ps3_ft_span(34, p->who, (uint32_t)(g_spu_cnt_ib - p->pc_ib), (uint32_t)(g_spu_cnt_dc - p->pc_dc), f0, f1);
    ps3_ft_span(35, p->who, (uint32_t)(b - p->pc_bytes), (uint32_t)((c1 - p->pc_t0) >> 6), f0, f1);
#undef TP_D
}
static tp_wkey* spu_tp_key(tp_wkey* w, uint32_t lr)
{
    for (int i = 0; i < TP_WK; i++) if (w[i].lr == lr || !w[i].lr) { w[i].lr = lr; return &w[i]; }
    return &w[TP_WK - 1];
}
static void spu_tp_wait_end(spu_tprobe* p, spu_context* ctx, uint64_t t)
{
    const uint64_t d = t - p->w0;
    tp_wkey* k = spu_tp_key(p->s.w, p->w_lr);
    k->wait++; k->cyc += d; if (d > k->max) k->max = d;
    k->line = p->w_line; k->laps += p->w_laps; k->wakes += p->w_wakes;
    if (TP_LAST(p->w_line)->line == p->w_line && (int64_t)(TP_LAST(p->w_line)->t - p->w0) > 0) k->by_spu++;
    /* the most common holder (majority vote) */
    if (k->hv && k->holder == p->w_holder) k->hv++; else if (k->hv) k->hv--; else { k->holder = p->w_holder; k->hv = 1; }
    p->s.wait += d; p->w0 = 0;
    if (p->f_w0 && PS3_FT_ON()) {
        const uint64_t f1 = ps3_ft_now();
        if (f1 - p->f_w0 >= ps3_ft_min_ns()) {
            ps3_ft_span(23, p->who, p->w_line, p->w_pc, p->f_w0, f1);
            ps3_ft_span(28, p->who, p->w_line, p->w_lr | (uint32_t)(p->w_wakes > 16383 ? 16383 : p->w_wakes) << 18, p->f_w0, f1);
        }
    }
    p->f_w0 = 0;
    spu_tp_state(p, 1); (void)ctx;
    spu_tp_piece_begin(p);
}
/* rdch RdEventStat with the lost-reservation event enabled: a lap of a wait */
static void spu_tp_lap(spu_tprobe* p, spu_context* ctx, int pending)
{
    if (!(ctx->event_mask & 0x400u)) return;
    const uint64_t t = TP_NOW();
    if (!p->w0) {
        spu_tp_piece_end(p);
        p->w0 = t; p->w_line = ctx->resv_ea & ~127u; p->w_lr = ctx->gpr[0]._u32[0] & SPU_LS_MASK; p->w_pc = ctx->pc & SPU_LS_MASK;
        p->w_laps = p->w_wakes = 0;
        p->w_holder = TP_LAST(p->w_line)->line == p->w_line ? TP_LAST(p->w_line)->lr : 0;
        spu_tp_state(p, 2);
    }
    if (!p->f_w0 && PS3_FT_ON()) p->f_w0 = ps3_ft_now();
    p->w_laps++; if (pending) p->w_wakes++;
    if (!pending) { if (!p->old0) p->old0 = t; }
    else if (p->old0) { p->s.old += t - p->old0; p->old0 = 0; }
}
static void spu_tp_cmd(spu_tprobe* p, spu_context* ctx, uint32_t cmd, uint64_t t0, uint64_t f0)
{
    const uint64_t t = TP_NOW();
    const uint32_t size = ctx->mfc_size, op = cmd & 0xFFu; int c;
    if (op == MFC_GETLLAR_CMD) c = p->w0 ? TP_LLAR_W : TP_LLAR;
    else if (op == MFC_PUTLLC_CMD) {
        c = ctx->atomic_stat ? TP_LLC_FAIL : TP_LLC;
        const uint32_t lr = ctx->gpr[0]._u32[0] & SPU_LS_MASK, line = ctx->mfc_eal & ~127u;
        tp_wkey* k = spu_tp_key(p->s.w, lr);
        if (c == TP_LLC_FAIL) k->fail++;
        else {
            k->take++;
            if (p->w0) { p->t_take = t; spu_tp_wait_end(p, ctx, t); }
            else if (p->w_lr && lr == p->w_lr) p->t_take = t;
            TP_LAST(line)->line = line; TP_LAST(line)->lr = lr; TP_LAST(line)->t = t;
        }
    }
    else {
        if (p->w0) { p->s.bad++; spu_tp_wait_end(p, ctx, t); }
        if (op == MFC_PUTLLUC_CMD || op == MFC_PUTQLLUC_CMD) {
            const uint32_t line = ctx->mfc_eal & ~127u;
            c = TP_LLUC; TP_LAST(line)->line = line; TP_LAST(line)->lr = ctx->gpr[0]._u32[0] & SPU_LS_MASK; TP_LAST(line)->t = t;
        }
        else if (op & 4u) c = TP_LIST;
        else { c = (op & 0x40u) ? TP_G16 : TP_P16; c += size <= 16 ? 0 : size <= 128 ? 1 : size <= 1024 ? 2 : size <= 4096 ? 3 : 4; }
        p->s.bytes[c] += size;
    }
    p->s.n[c]++; p->s.cyc[c] += t - t0;
    if (f0 && c != TP_LLAR_W) {
        const uint32_t i = p->rn++ % TP_RING, sz = size >> 4;
        p->ring[i].t0 = f0; p->ring[i].t1 = ps3_ft_now(); p->ring[i].ea = ctx->mfc_eal;
        p->ring[i].b = (ctx->pc & SPU_LS_MASK) >> 2 << 16 | op << 8 | (sz > 255 ? 255 : sz);
    }
}
#define SPU_TP_IMGS 6
static struct { uint32_t img; tp_sum s; } s_tp_img[SPU_TP_IMGS];
static volatile int s_tp_lk;
typedef struct { uint64_t prog[2], n[2]; } tp_abv;
#define TP_DIRS 8
typedef struct { uint64_t n[TP_DIRS], load[TP_DIRS], prog[TP_DIRS], wait[TP_DIRS], rest[TP_DIRS]; } tp_dirs;      /* by turn: 1 SPU_TASK_READY, 2 SPU_LR_BLOCK, 4 = collide image */
static tp_abv s_tp_abv; static tp_dirs s_tp_dir;
/* the copy the table is written from: whoever sets s_tp_printing owns it */
static struct { uint32_t img; tp_sum s; } s_tpo_img[SPU_TP_IMGS]; static tp_abv s_tpo_abv; static tp_dirs s_tpo_dir; static uint64_t s_tpo_left;
/* by turn: tasks that began and ended in it, [0] any image but collide's, [1] collide */
static struct { uint64_t n, work, wait, ib, start, chk; } s_tp_turn[2]; static volatile unsigned s_tp_turn_no;
static volatile int s_tp_printing; static volatile uint64_t s_tp_left;
static char s_tpo_text[48 << 10];
static SPU_THREAD_LOCAL int t_tp_dir;
void spu_tp_direct(int turn) { t_tp_dir = turn & 3; }
/* a task's thread, before anything of ours for this task */
void spu_tp_begin(uint32_t image)
{
    if (__builtin_expect(g_spu_tp < 0, 0)) spu_tp_init();
    if (g_spu_tp <= 0) return;
    spu_tprobe* const p = &t_tp;
    { extern uint32_t spu_ft_task_slot(void); p->who = spu_ft_task_slot(); }
    p->tag = &s_tp_tag[p->who & 255u];
    if (ps3_prof_tags) ps3_prof_tag_set(p->tag);
    memset(&p->s, 0, sizeof p->s);
    p->img = image; p->ix = SPU_TP_IMGS - 1; p->in_prog = 0; p->w0 = p->old0 = p->f_w0 = 0; p->w_lr = 0; p->rn = 0; p->t_take = 0; p->pc_f0 = 0;
    for (int i = 0; i < SPU_TP_IMGS; i++) { if (!s_tp_img[i].img) __sync_val_compare_and_swap(&s_tp_img[i].img, 0u, image); if (s_tp_img[i].img == image) { p->ix = i; break; } }
    p->turn = __atomic_load_n(&s_tp_turn_no, __ATOMIC_ACQUIRE);
    p->on = !spu_tp_ab() || ((ps3_qpc_us() / 1000000ull / (unsigned)spu_tp_ab()) & 1ull);
    p->f_mark = PS3_FT_ON() ? ps3_ft_now() : 0;
    spu_tp_state(p, 3);
    p->t0 = TP_NOW();
}
static void spu_tp_stage(spu_tprobe* p, uint32_t stage)
{
    if (!PS3_FT_ON()) { p->f_mark = 0; return; }
    const uint64_t f = ps3_ft_now();
    if (p->f_mark) ps3_ft_span(29, p->who, stage, p->img, p->f_mark, f);
    p->f_mark = f;
}
/* around the program itself (spu_run_with_halt); nested runs on this thread are the same task's */
static void spu_tp_prog(spu_context* ctx, int begin)
{
    extern SPU_THREAD_LOCAL unsigned long long g_spu_cnt_ib, g_spu_cnt_dc, g_spu_cnt_lk;
    spu_tprobe* const p = &t_tp;
    if (!p->t0) return;                                  /* not a task's thread */
    if (begin) {
        if (p->t_prog) return;
        spu_tp_stage(p, 1);
        p->c_ib = g_spu_cnt_ib; p->c_dc = g_spu_cnt_dc; p->c_lk = g_spu_cnt_lk;
        p->in_prog = p->on; spu_tp_state(p, 1);
        p->t_prog = p->t_take = TP_NOW(); p->s.load = p->t_prog - p->t0;
        spu_tp_piece_begin(p);
        return;
    }
    p->t_prog1 = TP_NOW();
    spu_tp_piece_end(p);
    if (p->w0) spu_tp_wait_end(p, ctx, p->t_prog1);
    if (p->old0) p->s.old += p->t_prog1 - p->old0;
    p->in_prog = 0; spu_tp_state(p, 4);
    p->s.prog = p->t_prog1 - p->t_prog; p->s.tail = p->t_prog1 - p->t_take;
    p->s.ib = g_spu_cnt_ib - p->c_ib; p->s.dc = g_spu_cnt_dc - p->c_dc; p->s.lk = g_spu_cnt_lk - p->c_lk;
    if (PS3_FT_ON()) {
        const uint32_t k = p->rn < TP_RING ? p->rn : TP_RING;
        for (uint32_t i = p->rn - k; i != p->rn; i++) ps3_ft_span(30, p->who, p->ring[i % TP_RING].ea, p->ring[i % TP_RING].b, p->ring[i % TP_RING].t0, p->ring[i % TP_RING].t1);
        p->f_mark = ps3_ft_now();
    }
}
/* k: 0 = our runner has the program's return (copy out done), 1 = the taskset exit is done */
void spu_tp_mark(int k)
{
    spu_tprobe* const p = &t_tp;
    if (g_spu_tp <= 0 || !p->t0 || !p->t_prog1) return;
    const uint64_t t = TP_NOW();
    if (!k) { p->s.copy = t - p->t_prog1; p->t_prog1 = t; spu_tp_stage(p, 2); }
    else { p->s.exit = t - p->t_prog1; p->t_exit1 = t; spu_tp_stage(p, 3); }
}
/* a task started from this thread: all of it, the image check, the taskset lock */
uint64_t spu_tp_clock(void) { return g_spu_tp > 0 && t_tp.t0 ? TP_NOW() : 0; }
void spu_tp_started(int what, uint64_t t0, uint32_t image)
{
    if (!t0) return;
    spu_tprobe* const p = &t_tp; const uint64_t d = TP_NOW() - t0;
    if (what == 0) { p->s.st_n++; p->s.st_cyc += d; if (PS3_FT_ON()) { const uint64_t f = ps3_ft_now(); ps3_ft_span(31, p->who, image, 0, f, f); } }
    else if (what == 1) p->s.st_hash += d;
    else p->s.st_lock += d;
}
/* the thread that switches turns: `ended` = the turn that just ended (nullptr-like 0: the first begins). Its thread may wait for the
 * table (a task never does), and it prints after it has let go of it */
void spu_tp_turn(const char* ended)
{
    static uint64_t c0; static unsigned long long u0;
    if (g_spu_tp <= 0) return;
    int tries = 0; while (__atomic_exchange_n(&s_tp_lk, 1, __ATOMIC_ACQUIRE)) { if (++tries > 2000) return; SPU_GIVE_CPU(); }
    struct { uint64_t n, work, wait, ib, start, chk; } t[2]; memcpy(t, s_tp_turn, sizeof t); memset(s_tp_turn, 0, sizeof s_tp_turn);
    __atomic_add_fetch(&s_tp_turn_no, 1, __ATOMIC_RELEASE);
    __atomic_store_n(&s_tp_lk, 0, __ATOMIC_RELEASE);
    const uint64_t c = TP_NOW(); const unsigned long long u = ps3_qpc_us();
    if (c0 && ended && u > u0) {
        const double k = (double)(u - u0) / (double)(c - c0); char b[2][200] = { "", "" };
        for (int i = 0; i < 2; i++) if (t[i].n) { const double n = (double)t[i].n;
            snprintf(b[i], sizeof b[i], "%.0f tasks, us each: work %.1f wait %.1f, starts %.1f of it image check %.1f; indirect %.1f", n, (double)t[i].work * k / n, (double)t[i].wait * k / n, (double)t[i].start * k / n, (double)t[i].chk * k / n, (double)t[i].ib / n); }
        fprintf(stderr, "[task-turn] %s: %.2f s | solver %s | collide %s\n", ended, (double)(u - u0) / 1e6, b[0], b[1]);
    }
    c0 = c; u0 = u;
}
static void spu_tp_print(double hz, double secs)
{
    static const char* nm[2] = { "off", "on" };
    int len = 0;
#define TP_P(...) do { if (len < (int)sizeof s_tpo_text) len += snprintf(s_tpo_text + len, sizeof s_tpo_text - (size_t)len, __VA_ARGS__); } while (0)
    if (spu_tp_ab()) {
        for (int i = 0; i < 2; i++) if (s_tpo_abv.n[i]) TP_P("[task-cost] turn %s: %llu tasks, program %.1f us each\n", nm[i],
            (unsigned long long)s_tpo_abv.n[i], (double)s_tpo_abv.prog[i] / (double)s_tpo_abv.n[i] / hz * 1e6);
    }
    static const char* const dn[TP_DIRS] = { "base_other", "ready_other", "block_other", "both_other", "base_collide", "ready_collide", "block_collide", "both_collide" };
    for (int i = 0; i < TP_DIRS; i++) if (s_tpo_dir.n[i]) { const double u = 1e6 / hz / (double)s_tpo_dir.n[i];
        TP_P("[task-direct] %s: %llu tasks, us each: load %.1f, program %.1f, after it %.1f, wait %.1f\n", dn[i], (unsigned long long)s_tpo_dir.n[i], s_tpo_dir.load[i] * u, s_tpo_dir.prog[i] * u, s_tpo_dir.rest[i] * u, s_tpo_dir.wait[i] * u); }
    for (int i = 0; i < SPU_TP_IMGS; i++) {
        tp_sum* s = &s_tpo_img[i].s; if (!s->tasks) continue;
        const double n = (double)s->tasks, u = 1e6 / hz / n; const uint32_t im = s_tpo_img[i].img;
        char b[900]; int o;
        TP_P("[task-cost] %08x: %.1f tasks/s, us a task: load %.1f | program %.1f = work %.1f + wait %.1f | copy out %.1f | exit %.1f | end %.1f || old mark %.1f, bad %llu\n",
                im, n / secs, s->load * u, s->prog * u, (double)(s->prog - s->wait) * u, s->wait * u, s->copy * u, s->exit * u, s->end * u, s->old * u, (unsigned long long)s->bad);
        TP_P("[task-tail] %08x: program after its last take %.1f us, max %.1f\n", im, s->tail * u, (double)s->tail_max * 1e6 / hz);
        if (s->st_n) TP_P("[task-start] %08x: %.2f started a task, us each %.1f, of it image check %.1f; taskset lock wait %.1f a task\n", im, s->st_n / n,
                (double)s->st_cyc / (double)s->st_n * 1e6 / hz, (double)s->st_hash / (double)s->st_n * 1e6 / hz, s->st_lock * u);
        o = snprintf(b, sizeof b, "[task-cmd] %08x:", im);
        for (int c = 0; c < TP_NC && o < 800; c++) if (s->n[c]) o += snprintf(b + o, sizeof b - (size_t)o, " %s %.1f %.2fus", s_tp_name[c], s->n[c] / n, s->cyc[c] * u);
        TP_P("%s\n", b);
        TP_P("[task-call] %08x: indirect %.1f, drains %.1f, lookups %.1f, rdch %.1f, rchcnt %.1f a task\n", im, s->ib / n, s->dc / n, s->lk / n, s->rdch / n, s->rchcnt / n);
        for (int k = 0; k < TP_WK; k++) { const tp_wkey* w = &s->w[k]; if (!w->lr || (!w->wait && !w->fail && w->take < s->tasks)) continue;
            TP_P("[task-wait] %08x lr %05x line %08x: %.2f takes a task, %.2f waited, %.1f us a task, %.1f a wait, max %.0f | laps %.0f a wait, line changed %.1f | ended by an SPU %.0f%%, last taker %05x | failed commits %.2f a task\n",
                    im, w->lr, w->line, w->take / n, w->wait / n, w->cyc * u, w->wait ? (double)w->cyc * 1e6 / hz / (double)w->wait : 0.0, (double)w->max * 1e6 / hz,
                    w->wait ? (double)w->laps / (double)w->wait : 0.0, w->wait ? (double)w->wakes / (double)w->wait : 0.0, w->wait ? 100.0 * (double)w->by_spu / (double)w->wait : 0.0, w->holder, w->fail / n);
        }
    }
    if (s_tpo_left) TP_P("[task-cost] left out: %llu tasks that found the table busy\n", (unsigned long long)s_tpo_left);
#undef TP_P
    if (len >= (int)sizeof s_tpo_text) len = (int)sizeof s_tpo_text - 1;
    fwrite(s_tpo_text, 1, (size_t)len, stderr);
}
void spu_tp_end(void)
{
    spu_tprobe* const p = &t_tp;
    if (g_spu_tp <= 0 || !p->t0) return;
    const uint64_t t = TP_NOW();
    if (p->t_exit1) p->s.end = t - p->t_exit1;
    spu_tp_stage(p, 4);
    *p->tag = 0;
    static uint64_t last_c; static unsigned long long last_us;
    int print = 0; double hz = 0, secs = 0;
    if (__atomic_exchange_n(&s_tp_lk, 1, __ATOMIC_ACQUIRE)) { __atomic_add_fetch(&s_tp_left, 1, __ATOMIC_RELAXED); goto out; }
    if (p->t_prog) { s_tp_abv.prog[p->on != 0] += p->s.prog; s_tp_abv.n[p->on != 0]++; }
    if (p->on && p->t_prog && p->turn == __atomic_load_n(&s_tp_turn_no, __ATOMIC_ACQUIRE)) {
        const int i = p->img == 0x171a901cu;
        s_tp_turn[i].n++; s_tp_turn[i].work += p->s.prog - p->s.wait; s_tp_turn[i].wait += p->s.wait; s_tp_turn[i].ib += p->s.ib; s_tp_turn[i].start += p->s.st_cyc; s_tp_turn[i].chk += p->s.st_hash;
    }
    if (p->on && p->t_prog) {
        { const int i = t_tp_dir | (p->img == 0x171a901cu ? 4 : 0); s_tp_dir.wait[i] += p->s.wait; s_tp_dir.n[i]++; s_tp_dir.load[i] += p->s.load; s_tp_dir.prog[i] += p->s.prog; s_tp_dir.rest[i] += p->s.copy + p->s.exit + p->s.end; }
        tp_sum* const d = &s_tp_img[p->ix].s; const tp_sum* const s = &p->s;
        for (int c = 0; c < TP_NC; c++) { d->n[c] += s->n[c]; d->cyc[c] += s->cyc[c]; d->bytes[c] += s->bytes[c]; }
        d->tasks++; d->load += s->load; d->prog += s->prog; d->wait += s->wait; d->copy += s->copy; d->exit += s->exit; d->end += s->end;
        d->tail += s->tail; if (s->tail > d->tail_max) d->tail_max = s->tail;
        d->old += s->old; d->bad += s->bad; d->st_n += s->st_n; d->st_cyc += s->st_cyc; d->st_hash += s->st_hash; d->st_lock += s->st_lock;
        d->rdch += s->rdch; d->rchcnt += s->rchcnt; d->ib += s->ib; d->dc += s->dc; d->lk += s->lk;
        for (int k = 0; k < TP_WK && s->w[k].lr; k++) {
            const tp_wkey* a = &s->w[k]; tp_wkey* w = spu_tp_key(d->w, a->lr);
            w->line = a->line ? a->line : w->line; w->take += a->take; w->wait += a->wait; w->cyc += a->cyc; if (a->max > w->max) w->max = a->max;
            w->laps += a->laps; w->wakes += a->wakes; w->by_spu += a->by_spu; w->fail += a->fail;
            if (a->wait) { if (w->hv && w->holder == a->holder) w->hv++; else if (w->hv) w->hv--; else { w->holder = a->holder; w->hv = 1; } }
        }
    }
    const unsigned long long us = ps3_qpc_us();
    if (!last_us) { last_us = us; last_c = t; }
    else if (us - last_us >= 10000000ull && !__atomic_exchange_n(&s_tp_printing, 1, __ATOMIC_ACQUIRE)) {
        secs = (double)(us - last_us) / 1e6; hz = (double)(t - last_c) / secs; print = 1;
        last_us = us; last_c = t;
        s_tpo_abv = s_tp_abv; s_tpo_dir = s_tp_dir; memset(&s_tp_abv, 0, sizeof s_tp_abv); memset(&s_tp_dir, 0, sizeof s_tp_dir);
        for (int i = 0; i < SPU_TP_IMGS; i++) { s_tpo_img[i].img = s_tp_img[i].img; s_tpo_img[i].s = s_tp_img[i].s; memset(&s_tp_img[i].s, 0, sizeof s_tp_img[i].s); }
        s_tpo_left = __atomic_exchange_n(&s_tp_left, 0, __ATOMIC_RELAXED);
    }
    __atomic_store_n(&s_tp_lk, 0, __ATOMIC_RELEASE);
    if (print) { spu_tp_print(hz, secs); __atomic_store_n(&s_tp_printing, 0, __ATOMIC_RELEASE); }
out:
    p->t0 = p->t_prog = p->t_prog1 = p->t_exit1 = 0; p->on = 0;
}
