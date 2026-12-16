/* File reads into guest memory under the guest write watch (vm_watch.h).
 *
 * A read the C library hands to the kernel writes the guest buffer from kernel
 * mode. A watched (write-protected) page does not fault there: the read fails.
 * The callers announce the write first (vm_note_write), which releases the
 * pages -- but a read can block on the disk for hundreds of milliseconds, and
 * a consumer that arms its watch again in that time (a page the buffer shares
 * with data the renderer draws every frame) makes the kernel's copy fail
 * halfway through.
 *
 * vm_watch_fread closes that: while the watch is active the bytes are read
 * into host memory and copied to the guest buffer from user mode, where a
 * write to a watched page faults, is recorded and proceeds like any other.
 * While the watch is inactive (the default) it is fread itself. Each piece is
 * announced again after it was copied, for the software watch (vm_swatch.h),
 * which has no fault to go by and needs to hear of a write once it is made.
 */
#ifndef PS3_VM_WATCH_IO_H
#define PS3_VM_WATCH_IO_H

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "vm_watch_hooks.h"

static inline size_t vm_watch_fread(void* dst, size_t size, FILE* f)
{
    if (!ps3_vm_watch_hook.note_write || !size) return fread(dst, 1, size, f);
    unsigned char small[4096];
    const size_t cap = size < ((size_t)1 << 20) ? size : ((size_t)1 << 20);
    unsigned char* tmp = cap <= sizeof small ? small : (unsigned char*)malloc(cap);
    if (!tmp) return fread(dst, 1, size, f);    /* announced by the caller, as before */
    size_t total = 0;
    while (total < size) {
        const size_t want = size - total < cap ? size - total : cap;
        const size_t got = fread(tmp, 1, want, f);
        if (got) {
            memcpy((unsigned char*)dst + total, tmp, got);
            /* and once more now that the bytes are there: a watch that goes by
             * announcements alone (vm_swatch.h) needs the one after the write */
            vm_note_host_write((unsigned char*)dst + total, got);
        }
        total += got;
        if (got < want) break;
    }
    if (tmp != small) free(tmp);
    return total;
}

#endif /* PS3_VM_WATCH_IO_H */
