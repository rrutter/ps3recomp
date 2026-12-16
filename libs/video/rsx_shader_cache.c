/*
 * ps3recomp - on-disk cache of compiled guest shaders, for any backend.
 *
 * Guest vertex and fragment programs are decompiled to shader source and then
 * compiled by the host (D3DCompile today, a SPIR-V compiler for Vulkan). The
 * compile is the expensive part: Heavenly Sword meets ~680 new programs in
 * the first frames of a level, about 10 seconds of compiling during which only
 * seven frames reach the screen. Keyed on the generated source text itself
 * plus the target, a hit is exact by construction: any decompiler change makes
 * different text and so a different key, and no invalidation is needed.
 *
 * One file per shader: <dir>/<key>.<target>.bin. Directory: PS3_SHADER_CACHE,
 * else shader_cache\ next to the executable. PS3_SHADER_CACHE=0 disables it.
 * Writes go to a temporary name and are renamed into place, so a crash
 * mid-write never leaves a truncated entry that a later run would load.
 */
#include "rsx_shader_cache.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#ifdef _WIN32
  #ifndef WIN32_LEAN_AND_MEAN
    #define WIN32_LEAN_AND_MEAN
  #endif
  #include <windows.h>
#else
  #include <sys/stat.h>
  #include <unistd.h>
#endif

static int  s_state = -1;          /* -1 unread, 0 off, 1 on */
static char s_dir[1024];
static unsigned long s_hits, s_misses, s_puts;

static void cache_init(void)
{
    if (s_state >= 0) return;
    s_state = 0;
    const char* e = getenv("PS3_SHADER_CACHE");
    if (e && e[0] == '0' && e[1] == 0) return;
    if (e && e[0]) {
        snprintf(s_dir, sizeof s_dir, "%s", e);
    } else {
#ifdef _WIN32
        char exe[MAX_PATH];
        DWORD n = GetModuleFileNameA(NULL, exe, sizeof exe);
        if (n == 0 || n >= sizeof exe) return;
        char* slash = strrchr(exe, '\\');
        if (slash) *slash = 0;
        snprintf(s_dir, sizeof s_dir, "%s\\shader_cache", exe);
#else
        snprintf(s_dir, sizeof s_dir, "shader_cache");
#endif
    }
#ifdef _WIN32
    CreateDirectoryA(s_dir, NULL);
#else
    mkdir(s_dir, 0755);
#endif
    s_state = 1;
    printf("[shader-cache] %s\n", s_dir);
}

static unsigned long long cache_key(const char* src, size_t n, const char* target)
{
    unsigned long long h = 1469598103934665603ull;
    for (size_t i = 0; i < n; i++) { h ^= (unsigned char)src[i]; h *= 1099511628211ull; }
    for (const char* t = target; *t; t++) { h ^= (unsigned char)*t; h *= 1099511628211ull; }
    h ^= n; h *= 1099511628211ull;
    return h;
}

static void cache_path(char* out, size_t cap, unsigned long long key, const char* target, const char* suffix)
{
    snprintf(out, cap, "%s/%016llx.%s.bin%s", s_dir, key, target, suffix);
}

void* rsx_shader_cache_get(const char* src, size_t n, const char* target, size_t* out_size)
{
    cache_init();
    if (s_state != 1) return NULL;
    char path[1200];
    cache_path(path, sizeof path, cache_key(src, n, target), target, "");
    FILE* f = fopen(path, "rb");
    if (!f) { s_misses++; return NULL; }
    void* buf = NULL;
    long sz = -1;
    if (fseek(f, 0, SEEK_END) == 0) sz = ftell(f);
    if (sz > 0 && fseek(f, 0, SEEK_SET) == 0 && (buf = malloc((size_t)sz)) != NULL &&
        fread(buf, 1, (size_t)sz, f) != (size_t)sz) { free(buf); buf = NULL; }
    fclose(f);
    if (!buf) { s_misses++; return NULL; }
    s_hits++;
    *out_size = (size_t)sz;
    return buf;
}

void rsx_shader_cache_put(const char* src, size_t n, const char* target, const void* blob, size_t size)
{
    cache_init();
    if (s_state != 1 || !blob || !size) return;
    const unsigned long long key = cache_key(src, n, target);
    char path[1200], tmp[1200];
    cache_path(path, sizeof path, key, target, "");
    cache_path(tmp, sizeof tmp, key, target, ".tmp");
    FILE* f = fopen(tmp, "wb");
    if (!f) return;
    const int ok = fwrite(blob, 1, size, f) == size;
    if (fclose(f) != 0 || !ok) { remove(tmp); return; }
#ifdef _WIN32
    if (!MoveFileExA(tmp, path, MOVEFILE_REPLACE_EXISTING)) { remove(tmp); return; }
#else
    if (rename(tmp, path) != 0) { remove(tmp); return; }
#endif
    s_puts++;
}

void rsx_shader_cache_stats(unsigned long* hits, unsigned long* misses, unsigned long* puts)
{
    if (hits) *hits = s_hits;
    if (misses) *misses = s_misses;
    if (puts) *puts = s_puts;
}
