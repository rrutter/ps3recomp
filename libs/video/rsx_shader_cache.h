/*
 * ps3recomp - on-disk cache of compiled guest shaders (rsx_shader_cache.c).
 * Backend-neutral: the key is the generated shader source plus a target name
 * ("vs_5_0", "ps_5_0", "spirv-vert", ...); the value is the compiled blob.
 */
#ifndef RSX_SHADER_CACHE_H
#define RSX_SHADER_CACHE_H

#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

/* The compiled blob for (src, target), malloc'd (caller frees), or NULL. */
void* rsx_shader_cache_get(const char* src, size_t n, const char* target, size_t* out_size);
/* Store a compiled blob for (src, target). */
void  rsx_shader_cache_put(const char* src, size_t n, const char* target, const void* blob, size_t size);
void  rsx_shader_cache_stats(unsigned long* hits, unsigned long* misses, unsigned long* puts);

#ifdef __cplusplus
}
#endif
#endif
