/* spu_self.h: SPU_SELF_FS=1, "which thread am I" for SPU_TS (spu_context.h) without a library call.
 *
 * SPU_TS compares the context's owner with pthread_self(), a call into the console's library, at every access to one of its
 * cached thread-locals (flight 224: 2.2 ms of thread time a flip over all SPU threads). On the PS5 and on Linux a thread's
 * own pthread_self() stands at %fs:16; the title's thread-local tables have read it there since flight 184, checked for every
 * thread that signs in ("had no usable thread pointer" 0). Same value, so both ways may run beside each other.
 *   SPU_SELF_FS=0  the call (default)    1  %fs:16    2  a test: both, "[self] N asked, DIFFERENT M", the call's answer used
 * With SPU_JMP_LEAN_AB the two change together. Its own file: spu_context.h is in every lifted SPU file. Include after it. */
#ifndef SPU_SELF_H
#define SPU_SELF_H
#if PS3RECOMP_SPU_CTX_TRAMP && (defined(__x86_64__) || defined(_M_X64)) && !defined(_WIN32)
extern volatile int g_spu_self_fs;
void* spu_self_slow(void);
static inline __attribute__((always_inline)) void* spu_self(void)
{
    if (__builtin_expect(g_spu_self_fs == 1, 1)) { void* v; __asm__("movq %%fs:16, %0" : "=r"(v)); return v; }
    return spu_self_slow();
}
#undef SPU_TS
#define SPU_TS(c, slot, var) \
    ((c) && (c)->ts_owner == spu_self() && (c)->ts_slot[slot] \
        ? (__typeof__(&(var)))(c)->ts_slot[slot] \
        : (__typeof__(&(var)))spu_ts_bind((c), (slot), (void*)&(var)))
#endif
#endif
