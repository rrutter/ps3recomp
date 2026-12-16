/* spu_jtrace.h -- the transfers of one SPU job, recorded as they are issued (spu_channels.c).
 *
 * Used by the job memo in wwsjob_native.c (WWSJOB_FACE_MEMO): every plain GET and PUT of the job on
 * this host thread, each as (main-memory address, size, content hash): for a GET the bytes main memory
 * holds when it is read, for a PUT the bytes the job writes. A job whose trace cannot be trusted as a
 * complete account of what it read and wrote is marked bad (atomic line operations, a list that stalls,
 * a transfer outside plain guest memory, more transfers than the trace holds).
 *
 * Only spu_channels.c and wwsjob_native.c include this header (no generated code does). */
#ifndef SPU_JTRACE_H
#define SPU_JTRACE_H
#include <stdint.h>
#include "spu_context.h"

#define SPU_JT_MAX 2048
typedef struct { uint32_t ea, n; uint64_t h; } spu_jt_range;
typedef struct spu_jtrace {
    uint32_t ng, np;
    uint32_t bad;          /* 1 atomic other than one decrement, or signal, 2 list stall-and-notify, 4 not plain guest memory, 8 too many, 16 mailbox/signal channel */
    uint32_t bad_at, bad_ea;   /* transfers traced when it first went bad, and the address then */
    /* lock-line read-modify-write (GETLLAR ... PUTLLC): allowed only as ONE successful decrement of one 32-bit
     * word (the face job's "done" count); dec_ea is that word's address, 0 if the job made none */
    uint32_t at_ok, at_pend, at_get_ea, at_put_ea, dec_ea;
    uint8_t at_get[128], at_put[128];
    spu_jt_range g[SPU_JT_MAX];
    spu_jt_range p[SPU_JT_MAX];
} spu_jtrace;

#ifdef __cplusplus
extern "C" {
#endif
void spu_jtrace_begin(spu_context* ctx, spu_jtrace* t);
int  spu_jtrace_end(spu_context* ctx);        /* 0 if the trace was lost (a fiber switch on this thread) */
uint64_t spu_jt_hash(uint64_t h, const uint8_t* p, uint32_t n);
#ifdef __cplusplus
}
#endif
#endif
