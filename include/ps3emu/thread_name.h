/*
 * ps3_thread_name: name the calling host thread ("ppu main", "spu <group>:0",
 * "audio mix", ...), so a debugger, a profiler or a per-thread CPU table can
 * tell the guest's PPU and SPU threads and the runtime's own threads apart.
 *
 * Windows only for now: SetThreadDescription (Windows 10 1607 and later) is
 * looked up at run time, so older systems just skip it. Elsewhere it does
 * nothing; pthread_setname_np needs _GNU_SOURCE on glibc before the first
 * pthread.h, which a header included this late cannot promise.
 */
#ifndef PS3EMU_THREAD_NAME_H
#define PS3EMU_THREAD_NAME_H

#include <stdarg.h>
#include <stdio.h>

#ifdef __cplusplus
extern "C" {
#endif
/* runtime/platform/thread_place.c: PS3_THREAD_PIN=1 core placement by name */
void ps3_thread_place(const char* name);
#ifdef __cplusplus
}
#endif

#ifdef _WIN32
#include <windows.h>

static inline void ps3_thread_name(const char* fmt, ...)
{
    typedef HRESULT (WINAPI *set_desc_fn)(HANDLE, PCWSTR);
    static set_desc_fn set_desc;
    static int looked_up;
    if (!looked_up) {
        set_desc = (set_desc_fn)(void*)GetProcAddress(GetModuleHandleA("kernel32.dll"),
                                                      "SetThreadDescription");
        looked_up = 1;
    }
    char s[64];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(s, sizeof s, fmt, ap);
    va_end(ap);
    ps3_thread_place(s);
    if (!set_desc) return;
    WCHAR w[64];
    int i = 0;
    for (; s[i] && i < 63; i++) w[i] = (WCHAR)(unsigned char)s[i];
    w[i] = 0;
    set_desc(GetCurrentThread(), w);
}
#else
/* Off Windows the name is not given to the OS (see the top), but it is handed
 * to ps3_thread_place: the POSIX sampling profiler (PS3_SAMPLE) registers the
 * threads it samples by name. */
static inline void ps3_thread_name(const char* fmt, ...)
{
    char s[64];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(s, sizeof s, fmt, ap);
    va_end(ap);
    ps3_thread_place(s);
}
#endif

#endif /* PS3EMU_THREAD_NAME_H */
