/* SPU_TRAP_IMG=<image id>[,<dir>]: catch the first malformed DMA of one SPU
 * program in the act. Every transfer that program's contexts issue is kept in a
 * per-thread ring (the last 128); the first transfer the MFC rejects writes, into
 * <dir> (default the working directory):
 *   spu-trap-ls.bin     the context's whole local store at that moment
 *   spu-trap-regs.txt   pc, lr and the 128 registers
 *   spu-trap-dma.txt    the ring, oldest first: pc, cmd, lsa, ea, size, and for
 *                       each GET the first 64 bytes main memory holds at its ea NOW
 * (Heavenly Sword on the PS5: the Havok solver task, image 269284738, read a
 * 0x0C0C0C0C address and froze -- which transfer brought that word in, from where.)
 * Inert unless the variable is set. */
#include "spu_context.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

extern uint8_t* vm_base;
void (*ps3_mfc_put_hook)(const void*, int, uint32_t, uint32_t, uint32_t, uint32_t, uint32_t, const void*);   /* before every write of a task or job into game memory: the same, and the bytes (test builds) */
void (*ps3_mfc_reject_hook)(const void*, int, uint32_t, uint32_t, uint32_t, uint32_t, uint32_t);   /* every refused transfer: context, image, pc, cmd, lsa, ea, size */

typedef struct { uint32_t pc, cmd, lsa, ea, size; } spu_trap_ent;
#define TRAP_N 128
static SPU_THREAD_LOCAL spu_trap_ent t_ring[TRAP_N];
static SPU_THREAD_LOCAL unsigned t_n;
static volatile int s_fired;

int spu_trap_image(void)
{
    static int s_img = -2;
    if (s_img == -2) {
        const char* e = getenv("SPU_TRAP_IMG");
        s_img = e && *e ? atoi(e) : -1;
        if (s_img >= 0) fprintf(stderr, "[spu-trap] armed for image %d\n", s_img);
    }
    return s_img;
}

static const char* trap_dir(void)
{
    const char* e = getenv("SPU_TRAP_IMG");
    const char* c = e ? strchr(e, ',') : NULL;
    return c && c[1] ? c + 1 : ".";
}

void spu_trap_record(const spu_context* spu, uint32_t lsa, uint64_t ea, uint32_t size, uint32_t cmd)
{
    spu_trap_ent* r = &t_ring[t_n++ % TRAP_N];
    r->pc = (uint32_t)spu->pc & SPU_LS_MASK;
    r->cmd = cmd; r->lsa = lsa; r->ea = (uint32_t)ea; r->size = size;
}

void spu_trap_fire(const spu_context* spu, uint32_t lsa, uint64_t ea, uint32_t size, uint32_t cmd)
{
    if (__atomic_exchange_n(&s_fired, 1, __ATOMIC_ACQ_REL)) return;
    char path[512];
    const char* dir = trap_dir();
    FILE* f;
    snprintf(path, sizeof path, "%s/spu-trap-ls.bin", dir);
    if ((f = fopen(path, "wb"))) { fwrite(spu->ls, 1, SPU_LS_SIZE, f); fclose(f); }
    snprintf(path, sizeof path, "%s/spu-trap-regs.txt", dir);
    if ((f = fopen(path, "w"))) {
        fprintf(f, "img %d pc 0x%05X lr 0x%05X; rejected cmd 0x%X lsa 0x%05X ea 0x%08X size %u\n",
                spu->image_id, (uint32_t)spu->pc & SPU_LS_MASK, spu->gpr[0]._u32[0] & SPU_LS_MASK,
                cmd, lsa, (uint32_t)ea, size);
        for (int i = 0; i < 128; i++)
            fprintf(f, "r%-3d %08X %08X %08X %08X\n", i, spu->gpr[i]._u32[0], spu->gpr[i]._u32[1],
                    spu->gpr[i]._u32[2], spu->gpr[i]._u32[3]);
        fclose(f);
    }
    snprintf(path, sizeof path, "%s/spu-trap-dma.txt", dir);
    if ((f = fopen(path, "w"))) {
        const unsigned n = t_n < TRAP_N ? t_n : TRAP_N;
        for (unsigned k = 0; k < n; k++) {
            const spu_trap_ent* r = &t_ring[(t_n - n + k) % TRAP_N];
            fprintf(f, "%3u pc 0x%05X cmd 0x%02X lsa 0x%05X ea 0x%08X size %5u", k, r->pc, r->cmd & 0xFF,
                    r->lsa, r->ea, r->size);
            if ((r->cmd & 0xF0) == 0x40 && r->ea >= 0x10000u && r->ea < 0xF0000000u) {
                fprintf(f, "  now:");
                const unsigned m = r->size < 64 ? r->size : 64;
                for (unsigned i = 0; i < m; i++) fprintf(f, "%s%02X", (i & 3) ? "" : " ", vm_base[r->ea + i]);
            }
            fprintf(f, "\n");
        }
        fclose(f);
    }
    fprintf(stderr, "[spu-trap] FIRED: img %d pc 0x%05X cmd 0x%X lsa 0x%05X ea 0x%08X size %u -> %s/spu-trap-*\n",
            spu->image_id, (uint32_t)spu->pc & SPU_LS_MASK, cmd, lsa, (uint32_t)ea, size, dir);
    fflush(stderr);
}
