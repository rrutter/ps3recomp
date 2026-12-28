/* HS_GPU_PROBE=1 (off by default): what can this Vulkan driver do for work that is not drawing? Run once, before the renderer makes
 * its device, on an instance and device of its own which are destroyed again; results go to the log as [gpu-probe] lines.
 *   1. extensions and limits, 2. float operations over a table against the CPU, bit for bit, 3. the round trip of a small dispatch,
 *   4. guest memory imported as a storage buffer (VK_EXT_external_memory_host): can a shader read it, does it see what the CPU has just
 *      written, and is the CPU as fast on it afterwards.
 * Every step may fail: it says so and the start goes on. hs-gpuprobe.run exists while the probe runs; found at a start, the last probe
 * ended the program, so it is skipped and the step it ended in is logged. HS_GPU_PROBE_SKIP=<bits>: 1 = math, 2 = round trip, 4 = import, 8 = the rounding modes. */
#define VK_NO_PROTOTYPES
#include <vulkan/vulkan.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <immintrin.h>
#ifdef _WIN32
#include <windows.h>
#else
#include <sys/mman.h>
#include <time.h>
#ifndef MAP_NORESERVE
#define MAP_NORESERVE 0      /* the PS5 headers have none */
#endif
#endif
#include "vulkan/rsx_gpu_probe.spv.h"
void rsx_gpu_probe(PFN_vkGetInstanceProcAddr gipa);

extern uint8_t* vm_base;
#define SAY(...) do { fprintf(stderr, "[gpu-probe] " __VA_ARGS__); fflush(stderr); } while (0)
#define FNS(X) X(vkDestroyInstance) X(vkEnumeratePhysicalDevices) X(vkGetPhysicalDeviceProperties) X(vkGetPhysicalDeviceProperties2) \
    X(vkGetPhysicalDeviceQueueFamilyProperties) X(vkGetPhysicalDeviceMemoryProperties) X(vkEnumerateDeviceExtensionProperties) \
    X(vkCreateDevice) X(vkDestroyDevice) X(vkGetDeviceProcAddr) X(vkGetDeviceQueue) X(vkCreateBuffer) X(vkDestroyBuffer) \
    X(vkGetBufferMemoryRequirements) X(vkAllocateMemory) X(vkFreeMemory) X(vkBindBufferMemory) X(vkMapMemory) \
    X(vkCreateShaderModule) X(vkDestroyShaderModule) X(vkCreateDescriptorSetLayout) X(vkDestroyDescriptorSetLayout) \
    X(vkCreatePipelineLayout) X(vkDestroyPipelineLayout) X(vkCreateComputePipelines) X(vkDestroyPipeline) X(vkCreateDescriptorPool) \
    X(vkDestroyDescriptorPool) X(vkAllocateDescriptorSets) X(vkUpdateDescriptorSets) X(vkResetDescriptorPool) X(vkCreateCommandPool) \
    X(vkDestroyCommandPool) X(vkAllocateCommandBuffers) X(vkBeginCommandBuffer) X(vkEndCommandBuffer) X(vkCmdBindPipeline) \
    X(vkCmdBindDescriptorSets) X(vkCmdPushConstants) X(vkCmdDispatch) X(vkCmdPipelineBarrier) X(vkQueueSubmit) X(vkCreateFence) \
    X(vkDestroyFence) X(vkWaitForFences) X(vkResetFences) X(vkCreateQueryPool) X(vkDestroyQueryPool) X(vkCmdResetQueryPool) \
    X(vkCmdWriteTimestamp) X(vkGetQueryPoolResults) X(vkDeviceWaitIdle)
#define DECL(n) static PFN_##n n;
FNS(DECL)
static PFN_vkGetMemoryHostPointerPropertiesEXT p_hostptr;

typedef struct { VkBuffer b; VkDeviceMemory m; void* p; VkDeviceSize n; } Buf;
static VkInstance g_i; static VkPhysicalDevice g_pd; static VkDevice g_d; static VkQueue g_q; static uint32_t g_fam;
static VkDescriptorSetLayout g_dl; static VkPipelineLayout g_pl; static VkDescriptorPool g_dp; static VkCommandPool g_cp;
static VkCommandBuffer g_cb; static VkFence g_f; static VkQueryPool g_qp; static float g_tick;
static VkPhysicalDeviceMemoryProperties g_mp; static VkPhysicalDeviceFloatControlsProperties g_fc;

static double now_us(void)
{
#ifdef _WIN32
    LARGE_INTEGER f, t; QueryPerformanceFrequency(&f); QueryPerformanceCounter(&t); return 1e6 * (double)t.QuadPart / (double)f.QuadPart;
#else
    struct timespec t; clock_gettime(CLOCK_MONOTONIC, &t); return 1e6 * (double)t.tv_sec + 1e-3 * (double)t.tv_nsec;
#endif
}
static void step(const char* s) { FILE* f = fopen("hs-gpuprobe.run", "w"); if (f) { fprintf(f, "%s\n", s); fclose(f); } SAY("step: %s\n", s); }
static int bad(VkResult r, const char* w) { if (r == VK_SUCCESS) return 0; SAY("%s failed (VkResult %d)\n", w, (int)r); return 1; }

static void buf_free(Buf* b)
{
    if (b->b) vkDestroyBuffer(g_d, b->b, NULL);
    if (b->m) vkFreeMemory(g_d, b->m, NULL);
    memset(b, 0, sizeof *b);
}
static int buf_make(Buf* b, VkDeviceSize n)
{
    memset(b, 0, sizeof *b); b->n = n;
    VkBufferCreateInfo ci = { .sType = VK_STRUCTURE_TYPE_BUFFER_CREATE_INFO, .size = n, .usage = VK_BUFFER_USAGE_STORAGE_BUFFER_BIT };
    if (bad(vkCreateBuffer(g_d, &ci, NULL, &b->b), "vkCreateBuffer")) return -1;
    VkMemoryRequirements r; vkGetBufferMemoryRequirements(g_d, b->b, &r);
    const VkMemoryPropertyFlags want = VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT | VK_MEMORY_PROPERTY_HOST_COHERENT_BIT;
    int t = -1;
    for (int pass = 0; pass < 2 && t < 0; pass++)                       /* cached first: the CPU reads the results */
        for (uint32_t i = 0; i < g_mp.memoryTypeCount && t < 0; i++) {
            const VkMemoryPropertyFlags f = g_mp.memoryTypes[i].propertyFlags;
            if ((r.memoryTypeBits >> i & 1) && (f & want) == want && (pass || (f & VK_MEMORY_PROPERTY_HOST_CACHED_BIT))) t = (int)i;
        }
    if (t < 0) { SAY("no host visible memory type\n"); buf_free(b); return -1; }
    VkMemoryAllocateInfo ai = { .sType = VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_INFO, .allocationSize = r.size, .memoryTypeIndex = (uint32_t)t };
    if (bad(vkAllocateMemory(g_d, &ai, NULL, &b->m), "vkAllocateMemory") || bad(vkBindBufferMemory(g_d, b->b, b->m, 0), "vkBindBufferMemory") ||
        bad(vkMapMemory(g_d, b->m, 0, VK_WHOLE_SIZE, 0, &b->p), "vkMapMemory")) { buf_free(b); return -1; }
    return 0;
}
static int buf_import(Buf* b, void* p, VkDeviceSize n)
{
    memset(b, 0, sizeof *b); b->n = n; b->p = p;
    VkMemoryHostPointerPropertiesEXT hp = { .sType = VK_STRUCTURE_TYPE_MEMORY_HOST_POINTER_PROPERTIES_EXT };
    if (bad(p_hostptr(g_d, VK_EXTERNAL_MEMORY_HANDLE_TYPE_HOST_ALLOCATION_BIT_EXT, p, &hp), "vkGetMemoryHostPointerPropertiesEXT")) return -1;
    VkExternalMemoryBufferCreateInfo ex = { .sType = VK_STRUCTURE_TYPE_EXTERNAL_MEMORY_BUFFER_CREATE_INFO,
                                            .handleTypes = VK_EXTERNAL_MEMORY_HANDLE_TYPE_HOST_ALLOCATION_BIT_EXT };
    VkBufferCreateInfo ci = { .sType = VK_STRUCTURE_TYPE_BUFFER_CREATE_INFO, .pNext = &ex, .size = n, .usage = VK_BUFFER_USAGE_STORAGE_BUFFER_BIT };
    if (bad(vkCreateBuffer(g_d, &ci, NULL, &b->b), "vkCreateBuffer (import)")) return -1;
    VkMemoryRequirements r; vkGetBufferMemoryRequirements(g_d, b->b, &r);
    const uint32_t bits = r.memoryTypeBits & hp.memoryTypeBits;
    SAY("import: memory types %08X for the pointer, %08X for the buffer\n", hp.memoryTypeBits, r.memoryTypeBits);
    if (!bits) { SAY("import: no common memory type\n"); buf_free(b); return -1; }
    uint32_t t = 0; while (!(bits >> t & 1)) t++;
    VkImportMemoryHostPointerInfoEXT im = { .sType = VK_STRUCTURE_TYPE_IMPORT_MEMORY_HOST_POINTER_INFO_EXT,
                                            .handleType = VK_EXTERNAL_MEMORY_HANDLE_TYPE_HOST_ALLOCATION_BIT_EXT, .pHostPointer = p };
    VkMemoryAllocateInfo ai = { .sType = VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_INFO, .pNext = &im, .allocationSize = n, .memoryTypeIndex = t };
    if (bad(vkAllocateMemory(g_d, &ai, NULL, &b->m), "vkAllocateMemory (import)") || bad(vkBindBufferMemory(g_d, b->b, b->m, 0), "vkBindBufferMemory (import)")) {
        buf_free(b); return -1;
    }
    return 0;
}
static VkPipeline pipe_make(const uint32_t* w, size_t n)
{
    VkShaderModule m = 0; VkPipeline p = 0;
    VkShaderModuleCreateInfo mi = { .sType = VK_STRUCTURE_TYPE_SHADER_MODULE_CREATE_INFO, .codeSize = n, .pCode = w };
    if (bad(vkCreateShaderModule(g_d, &mi, NULL, &m), "vkCreateShaderModule")) return 0;
    VkComputePipelineCreateInfo ci = { .sType = VK_STRUCTURE_TYPE_COMPUTE_PIPELINE_CREATE_INFO, .layout = g_pl,
        .stage = { .sType = VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO, .stage = VK_SHADER_STAGE_COMPUTE_BIT, .module = m, .pName = "main" } };
    if (bad(vkCreateComputePipelines(g_d, 0, 1, &ci, NULL, &p), "vkCreateComputePipelines")) p = 0;
    vkDestroyShaderModule(g_d, m, NULL);
    return p;
}
/* one dispatch of `items` over in -> out; the whole round trip in *us, the GPU's own time in *gpu_us */
static int run(VkPipeline p, const Buf* in, const Buf* out, uint32_t first, uint32_t items, double* us, double* gpu_us)
{
    vkResetDescriptorPool(g_d, g_dp, 0);
    VkDescriptorSet s;
    VkDescriptorSetAllocateInfo si = { .sType = VK_STRUCTURE_TYPE_DESCRIPTOR_SET_ALLOCATE_INFO, .descriptorPool = g_dp, .descriptorSetCount = 1, .pSetLayouts = &g_dl };
    if (bad(vkAllocateDescriptorSets(g_d, &si, &s), "vkAllocateDescriptorSets")) return -1;
    VkDescriptorBufferInfo bi[2] = { { in->b, 0, VK_WHOLE_SIZE }, { out->b, 0, VK_WHOLE_SIZE } };
    VkWriteDescriptorSet w[2];
    for (uint32_t i = 0; i < 2; i++) w[i] = (VkWriteDescriptorSet){ .sType = VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET, .dstSet = s, .dstBinding = i,
        .descriptorCount = 1, .descriptorType = VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, .pBufferInfo = &bi[i] };
    vkUpdateDescriptorSets(g_d, 2, w, 0, NULL);
    const double t0 = now_us();
    VkCommandBufferBeginInfo b = { .sType = VK_STRUCTURE_TYPE_COMMAND_BUFFER_BEGIN_INFO, .flags = VK_COMMAND_BUFFER_USAGE_ONE_TIME_SUBMIT_BIT };
    if (bad(vkBeginCommandBuffer(g_cb, &b), "vkBeginCommandBuffer")) return -1;
    VkMemoryBarrier mb = { .sType = VK_STRUCTURE_TYPE_MEMORY_BARRIER, .srcAccessMask = VK_ACCESS_HOST_WRITE_BIT, .dstAccessMask = VK_ACCESS_SHADER_READ_BIT };
    vkCmdPipelineBarrier(g_cb, VK_PIPELINE_STAGE_HOST_BIT, VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT, 0, 1, &mb, 0, NULL, 0, NULL);
    if (g_qp) { vkCmdResetQueryPool(g_cb, g_qp, 0, 2); vkCmdWriteTimestamp(g_cb, VK_PIPELINE_STAGE_TOP_OF_PIPE_BIT, g_qp, 0); }
    vkCmdBindPipeline(g_cb, VK_PIPELINE_BIND_POINT_COMPUTE, p);
    vkCmdBindDescriptorSets(g_cb, VK_PIPELINE_BIND_POINT_COMPUTE, g_pl, 0, 1, &s, 0, NULL);
    const uint32_t pc[2] = { first, items };
    vkCmdPushConstants(g_cb, g_pl, VK_SHADER_STAGE_COMPUTE_BIT, 0, sizeof pc, pc);
    vkCmdDispatch(g_cb, (items + 63) / 64, 1, 1);
    mb.srcAccessMask = VK_ACCESS_SHADER_WRITE_BIT; mb.dstAccessMask = VK_ACCESS_HOST_READ_BIT;
    vkCmdPipelineBarrier(g_cb, VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT, VK_PIPELINE_STAGE_HOST_BIT, 0, 1, &mb, 0, NULL, 0, NULL);
    if (g_qp) vkCmdWriteTimestamp(g_cb, VK_PIPELINE_STAGE_BOTTOM_OF_PIPE_BIT, g_qp, 1);
    if (bad(vkEndCommandBuffer(g_cb), "vkEndCommandBuffer")) return -1;
    VkSubmitInfo su = { .sType = VK_STRUCTURE_TYPE_SUBMIT_INFO, .commandBufferCount = 1, .pCommandBuffers = &g_cb };
    vkResetFences(g_d, 1, &g_f);
    if (bad(vkQueueSubmit(g_q, 1, &su, g_f), "vkQueueSubmit") || bad(vkWaitForFences(g_d, 1, &g_f, VK_TRUE, 2000000000ull), "vkWaitForFences (2 s)")) return -1;
    if (us) *us = now_us() - t0;
    if (gpu_us) {
        uint64_t q[2]; *gpu_us = -1;
        if (g_qp && vkGetQueryPoolResults(g_d, g_qp, 0, 2, sizeof q, q, 8, VK_QUERY_RESULT_64_BIT) == VK_SUCCESS) *gpu_us = (double)(q[1] - q[0]) * g_tick / 1000.0;
    }
    return 0;
}

static uint32_t g_seed = 0x2545F491u;
static uint32_t rnd(void) { g_seed ^= g_seed << 13; g_seed ^= g_seed >> 17; g_seed ^= g_seed << 5; return g_seed; }
static uint32_t fb(float f) { uint32_t u; memcpy(&u, &f, 4); return u; }
static float bf(uint32_t u) { float f; memcpy(&f, &u, 4); return f; }
static float span(int lo, int hi, int sign) { return bf((uint32_t)(127 + lo + (int)(rnd() % (uint32_t)(hi - lo))) << 23 | (rnd() & 0x7FFFFF) | (sign ? rnd() & 0x80000000u : 0)); }
enum { NOP = 10, NT = 1 << 18 };
static const char* const kOp[NOP] = { "a+b", "a-b", "a*b", "fma", "a*b+c", "a/b", "sqrt", "1/a", "a/b fixed", "sqrt fixed" };
#if defined(__GNUC__) || defined(__clang__)
__attribute__((target("fma"), noinline))
#endif
static void cpu_ops(const uint32_t* t, uint32_t* o)
{
    const __m128 a = _mm_set_ss(bf(t[0])), b = _mm_set_ss(bf(t[1])), c = _mm_set_ss(bf(t[2]));
    _mm_store_ss((float*)&o[0], _mm_add_ss(a, b)); _mm_store_ss((float*)&o[1], _mm_sub_ss(a, b));
    const __m128 m = _mm_mul_ss(a, b); _mm_store_ss((float*)&o[2], m);
    _mm_store_ss((float*)&o[3], _mm_fmadd_ss(a, b, c)); _mm_store_ss((float*)&o[4], _mm_add_ss(m, c));
    _mm_store_ss((float*)&o[5], _mm_div_ss(a, b)); _mm_store_ss((float*)&o[6], _mm_sqrt_ss(a));
    _mm_store_ss((float*)&o[7], _mm_div_ss(_mm_set_ss(1.0f), a)); o[8] = o[5]; o[9] = o[6];
}
static int tame(uint32_t u) { const uint32_t e = u >> 23 & 255; return (u << 1) == 0 || (e > 24 && e < 230); }
static void math(const char* name, const uint32_t* spv, size_t n, const Buf* in, const Buf* out, unsigned csr)
{
    VkPipeline p = pipe_make(spv, n);
    if (!p) { SAY("math %s: no pipeline\n", name); return; }
    memset(out->p, 0xCD, (size_t)out->n);
    double us = 0, gp = 0;
    if (run(p, in, out, 0, NT, &us, &gp) == 0) {
        const uint32_t *t = (const uint32_t*)in->p, *o = (const uint32_t*)out->p;
        uint32_t df[NOP] = { 0 }, dt[NOP] = { 0 }, nt[NOP] = { 0 }, mx[NOP] = { 0 }, ex[NOP][5]; memset(ex, 0, sizeof ex);
        const unsigned old = _mm_getcsr(); _mm_setcsr(csr);
        for (uint32_t k = 0; k < NT; k++) {
            uint32_t want[NOP]; cpu_ops(t + 3 * k, want);
            for (int j = 0; j < NOP; j++) {
                const uint32_t w = want[j], g = o[NOP * k + j];
                const int un = j == 6 || j == 7 || j == 9, all = tame(t[3 * k]) && (un || tame(t[3 * k + 1])) && ((j != 3 && j != 4) || tame(t[3 * k + 2])) && tame(w);
                nt[j] += (uint32_t)all;
                if (w == g || ((w & 0x7FFFFFFF) > 0x7F800000 && (g & 0x7FFFFFFF) > 0x7F800000)) continue;
                df[j]++;
                if (!all) continue;
                const uint32_t u = w > g ? w - g : g - w; if (u > mx[j]) mx[j] = u;
                if (!dt[j]++) { ex[j][0] = t[3 * k]; ex[j][1] = t[3 * k + 1]; ex[j][2] = t[3 * k + 2]; ex[j][3] = w; ex[j][4] = g; }
            }
        }
        _mm_setcsr(old);
        SAY("math %s: %d triples, dispatch %.0f us, GPU %.0f us\n", name, (int)NT, us, gp);
        for (int j = 0; j < NOP; j++) {
            SAY("math %s: %-10s differs %u of %d; ordinary numbers %u of %u, at most %u units in the last place", name, kOp[j], df[j], (int)NT, dt[j], nt[j], mx[j]);
            if (dt[j]) fprintf(stderr, " (a %08X b %08X c %08X: CPU %08X GPU %08X)", ex[j][0], ex[j][1], ex[j][2], ex[j][3], ex[j][4]);
            fprintf(stderr, "\n");
        }
    }
    vkDestroyPipeline(g_d, p, NULL);
}
static void math_all(int modes)
{
    Buf in, out;
    if (buf_make(&in, NT * 12)) return;
    if (buf_make(&out, NT * 4 * NOP)) { buf_free(&in); return; }
    uint32_t* t = (uint32_t*)in.p;
    for (uint32_t k = 0; k < NT; k++) {
        float a, b, c;
        switch (k & 3) {
        case 0: a = bf(rnd()); b = bf(rnd()); c = bf(rnd()); break;                                 /* any bits */
        case 1: a = span(-10, 10, 1); b = span(-10, 10, 1); c = span(-10, 10, 1); break;            /* positions, steps */
        case 2: a = span(-6, 6, 1); b = -a * (1.0f + (float)(rnd() & 255) * 1.1920929e-7f); c = -(a * b); break; /* near cancellation */
        default: a = span(-20, 14, 0); b = span(-20, 14, 0); c = span(-10, 1, 1); break;            /* squared lengths, weights */
        }
        t[3 * k] = fb(a); t[3 * k + 1] = fb(b); t[3 * k + 2] = fb(c);
    }
    /* only modes the driver offers; last of all, because NVIDIA's compiler (nvgpucomp64) stops the program on "nearest" although it offers it */
    if (!modes) {
    math("plain", rsx_gpu_probe_m0, sizeof rsx_gpu_probe_m0, &in, &out, 0x1F80);
    math("no contraction", rsx_gpu_probe_m1, sizeof rsx_gpu_probe_m1, &in, &out, 0x1F80);
    } else {
    if (g_fc.shaderRoundingModeRTEFloat32) { step("math nearest"); math("nearest", rsx_gpu_probe_m2, sizeof rsx_gpu_probe_m2, &in, &out, 0x1F80); }
    if (g_fc.shaderRoundingModeRTEFloat32 && g_fc.shaderDenormPreserveFloat32) {
        step("math nearest+keep"); math("nearest+keep", rsx_gpu_probe_m3, sizeof rsx_gpu_probe_m3, &in, &out, 0x1F80); }
    if (g_fc.shaderRoundingModeRTZFloat32) { step("math toward zero"); math("toward zero", rsx_gpu_probe_m4, sizeof rsx_gpu_probe_m4, &in, &out, 0x7F80); }
    if (g_fc.shaderRoundingModeRTZFloat32 && g_fc.shaderDenormFlushToZeroFloat32) {
        step("math toward zero+flush"); math("toward zero+flush", rsx_gpu_probe_m5, sizeof rsx_gpu_probe_m5, &in, &out, 0xFFC0); }
    }
    buf_free(&in); buf_free(&out);
}
static void round_trip(VkPipeline cp)
{
    Buf in, out;
    if (buf_make(&in, 65536)) return;
    if (buf_make(&out, 65536)) { buf_free(&in); return; }
    double mn = 1e9, mx = 0, sum = 0, gs = 0; int n = 0;
    for (; n < 200; n++) { double u, g; if (run(cp, &in, &out, 0, 64, &u, &g)) break; if (u < mn) mn = u; if (u > mx) mx = u; sum += u; gs += g; }
    if (n) SAY("round trip of a 64 item dispatch, record to fence: best %.0f us, mean %.0f, worst %.0f; GPU %.1f us (%d times)\n", mn, sum / n, mx, gs / n, n);
    buf_free(&in); buf_free(&out);
}
static uint64_t g_sink;
static void cpu_speed(const char* when, uint8_t* p, size_t n)
{
    double r = 1e9, w = 1e9;
    for (int k = 0; k < 6; k++) {
        double t = now_us(); __m128i s = _mm_setzero_si128();
        for (size_t i = 0; i < n; i += 64) s = _mm_add_epi64(s, _mm_add_epi64(_mm_add_epi64(_mm_load_si128((const __m128i*)(p + i)), _mm_load_si128((const __m128i*)(p + i + 16))),
                                                              _mm_add_epi64(_mm_load_si128((const __m128i*)(p + i + 32)), _mm_load_si128((const __m128i*)(p + i + 48)))));
        double e = now_us() - t; if (e < r) r = e;
        g_sink += (uint64_t)_mm_cvtsi128_si64(s);
        t = now_us(); s = _mm_set1_epi32(k * 0x01010101 + 7);
        for (size_t i = 0; i < n; i += 16) _mm_store_si128((__m128i*)(p + i), s);
        e = now_us() - t; if (e < w) w = e;
    }
    SAY("CPU on that memory, %s: %.0f MB read in %.0f us, written in %.0f us (best of 6)\n", when, (double)n / 1048576.0, r, w);
}
static void import_all(VkPipeline cp, VkDeviceSize align)
{
    const size_t N = 16u << 20; uint8_t* p;
    /* memory made the way the guest's is made (vm.h) */
#ifdef _WIN32
    p = (uint8_t*)VirtualAlloc(NULL, N, MEM_RESERVE | MEM_COMMIT, PAGE_READWRITE);
#else
    p = (uint8_t*)mmap(NULL, N, PROT_NONE, MAP_PRIVATE | MAP_ANONYMOUS | MAP_NORESERVE, -1, 0);
    if (p == (uint8_t*)MAP_FAILED || mprotect(p, N, PROT_READ | PROT_WRITE)) p = NULL;
#endif
    if (!p) { SAY("import: no test memory\n"); return; }
    if ((uintptr_t)p & (align - 1)) { SAY("import: test memory not aligned to %u\n", (unsigned)align); return; }
    memset(p, 1, N); cpu_speed("before the import", p, N);
    Buf im, out; double t = now_us();
    if (buf_import(&im, p, N)) return;
    SAY("import: 16 MB of our own memory imported in %.0f us\n", now_us() - t);
    cpu_speed("after the import", p, N);
    if (buf_make(&out, N)) { buf_free(&im); return; }
    uint32_t* w = (uint32_t*)p; uint32_t wrong = 0; int rounds = 0;
    for (; rounds < 32; rounds++) {                                       /* the CPU writes, the GPU reads at once */
        const uint32_t n = 16384, off = (rnd() % 200) * 16384;
        for (uint32_t i = 0; i < n; i++) w[off + i] = (uint32_t)rounds * 0x9E3779B9u + i;
        if (run(cp, &im, &out, off, n, NULL, NULL)) break;
        for (uint32_t i = 0; i < n; i++) wrong += ((uint32_t*)out.p)[i] != (uint32_t)rounds * 0x9E3779B9u + i;
    }
    SAY("import: %d rounds of 64 KB written by the CPU and read by a shader at once: %u words wrong\n", rounds, wrong);
    double u, g;
    if (rounds == 32 && run(cp, &im, &out, 0, (uint32_t)(N / 4), &u, &g) == 0) SAY("import: a shader read 16 MB in place in %.0f us (GPU %.0f)\n", u, g);
    Buf own;
    if (buf_make(&own, N) == 0) { if (run(cp, &own, &out, 0, (uint32_t)(N / 4), &u, &g) == 0) SAY("import: the same from the driver's own memory %.0f us (GPU %.0f)\n", u, g); buf_free(&own); }
    buf_free(&im);
    if (vm_base) {                                                        /* the guest's main memory, whole; read only */
        t = now_us();
        if (buf_import(&im, vm_base, 256u << 20) == 0) {
            SAY("import: the guest's 256 MB of main memory imported in %.0f us\n", now_us() - t);
            wrong = 0; int k = 0;
            for (; k < 16; k++) {
                const uint32_t off = (uint32_t)k * (4u << 20);
                if (run(cp, &im, &out, off, 1u << 20, NULL, NULL)) break;
                wrong += memcmp(out.p, vm_base + (size_t)off * 4, 4u << 20) != 0;
            }
            SAY("import: %d blocks of 4 MB of it read by a shader, %u differ from the CPU's view\n", k, wrong);
            buf_free(&im);
        }
    }
    buf_free(&out);
    cpu_speed("after everything", p, N);
}
static int setup(int* host, VkDeviceSize* align)
{
    uint32_t n = 1; VkResult r = vkEnumeratePhysicalDevices(g_i, &n, &g_pd);
    if ((r != VK_SUCCESS && r != VK_INCOMPLETE) || !n) { SAY("no device\n"); return -1; }
    VkPhysicalDeviceProperties pr; vkGetPhysicalDeviceProperties(g_pd, &pr); g_tick = pr.limits.timestampPeriod;
    SAY("%s, api %u.%u.%u, largest storage buffer %u MB, push constants %u, timestamp %.1f ns\n", pr.deviceName, VK_VERSION_MAJOR(pr.apiVersion),
        VK_VERSION_MINOR(pr.apiVersion), VK_VERSION_PATCH(pr.apiVersion), pr.limits.maxStorageBufferRange >> 20, pr.limits.maxPushConstantsSize, g_tick);
    n = 0; vkEnumerateDeviceExtensionProperties(g_pd, NULL, &n, NULL);
    VkExtensionProperties* e = (VkExtensionProperties*)calloc(n ? n : 1, sizeof *e);
    if (e && vkEnumerateDeviceExtensionProperties(g_pd, NULL, &n, e) == VK_SUCCESS)
        for (uint32_t i = 0; i < n; i++) {
            if (i % 8 == 0) fprintf(stderr, "%s[gpu-probe] extensions:", i ? "\n" : "");
            fprintf(stderr, " %s", e[i].extensionName);
            if (!strcmp(e[i].extensionName, "VK_EXT_external_memory_host")) *host = 1;
        }
    fprintf(stderr, "\n"); free(e);
    VkPhysicalDeviceExternalMemoryHostPropertiesEXT hp = { .sType = VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_EXTERNAL_MEMORY_HOST_PROPERTIES_EXT };
    VkPhysicalDeviceFloatControlsProperties fc = { .sType = VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_FLOAT_CONTROLS_PROPERTIES, .pNext = *host ? &hp : NULL };
    VkPhysicalDeviceProperties2 p2 = { .sType = VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_PROPERTIES_2, .pNext = &fc };
    vkGetPhysicalDeviceProperties2(g_pd, &p2); *align = hp.minImportedHostPointerAlignment;
    g_fc = fc;
    SAY("32 bit floats: keep denormals %d, flush %d, keep signed zero/inf/nan %d, round to nearest %d, toward zero %d; import alignment %u\n",
        fc.shaderDenormPreserveFloat32, fc.shaderDenormFlushToZeroFloat32, fc.shaderSignedZeroInfNanPreserveFloat32,
        fc.shaderRoundingModeRTEFloat32, fc.shaderRoundingModeRTZFloat32, (unsigned)*align);
    VkQueueFamilyProperties q[16]; n = 16; vkGetPhysicalDeviceQueueFamilyProperties(g_pd, &n, q); g_fam = ~0u;
    for (uint32_t i = 0; i < n; i++) {
        SAY("queue family %u: flags %X, %u queues, timestamp bits %u\n", i, q[i].queueFlags, q[i].queueCount, q[i].timestampValidBits);
        if (g_fam == ~0u && (q[i].queueFlags & VK_QUEUE_COMPUTE_BIT)) g_fam = i;
    }
    if (g_fam == ~0u) return -1;
    vkGetPhysicalDeviceMemoryProperties(g_pd, &g_mp);
    for (uint32_t i = 0; i < g_mp.memoryTypeCount; i++) SAY("memory type %u: flags %X, heap %u of %u MB\n", i, g_mp.memoryTypes[i].propertyFlags,
        g_mp.memoryTypes[i].heapIndex, (unsigned)(g_mp.memoryHeaps[g_mp.memoryTypes[i].heapIndex].size >> 20));
    const float pri = 1.0f; const char* ext = "VK_EXT_external_memory_host";
    VkDeviceQueueCreateInfo qi = { .sType = VK_STRUCTURE_TYPE_DEVICE_QUEUE_CREATE_INFO, .queueFamilyIndex = g_fam, .queueCount = 1, .pQueuePriorities = &pri };
    VkDeviceCreateInfo di = { .sType = VK_STRUCTURE_TYPE_DEVICE_CREATE_INFO, .queueCreateInfoCount = 1, .pQueueCreateInfos = &qi,
                              .enabledExtensionCount = *host ? 1u : 0u, .ppEnabledExtensionNames = &ext };
    if (bad(vkCreateDevice(g_pd, &di, NULL, &g_d), "vkCreateDevice")) { g_d = 0; return -1; }
    vkGetDeviceQueue(g_d, g_fam, 0, &g_q);
    if (*host) p_hostptr = (PFN_vkGetMemoryHostPointerPropertiesEXT)vkGetDeviceProcAddr(g_d, "vkGetMemoryHostPointerPropertiesEXT");
    if (!p_hostptr) *host = 0;
    VkDescriptorSetLayoutBinding b[2];
    for (uint32_t i = 0; i < 2; i++) b[i] = (VkDescriptorSetLayoutBinding){ i, VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, 1, VK_SHADER_STAGE_COMPUTE_BIT, NULL };
    VkDescriptorSetLayoutCreateInfo dl = { .sType = VK_STRUCTURE_TYPE_DESCRIPTOR_SET_LAYOUT_CREATE_INFO, .bindingCount = 2, .pBindings = b };
    VkPushConstantRange pr2 = { VK_SHADER_STAGE_COMPUTE_BIT, 0, 8 };
    VkPipelineLayoutCreateInfo pl = { .sType = VK_STRUCTURE_TYPE_PIPELINE_LAYOUT_CREATE_INFO, .setLayoutCount = 1, .pSetLayouts = &g_dl,
                                      .pushConstantRangeCount = 1, .pPushConstantRanges = &pr2 };
    VkDescriptorPoolSize ps = { VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, 2 };
    VkDescriptorPoolCreateInfo dp = { .sType = VK_STRUCTURE_TYPE_DESCRIPTOR_POOL_CREATE_INFO, .maxSets = 1, .poolSizeCount = 1, .pPoolSizes = &ps };
    VkCommandPoolCreateInfo cp = { .sType = VK_STRUCTURE_TYPE_COMMAND_POOL_CREATE_INFO, .flags = VK_COMMAND_POOL_CREATE_RESET_COMMAND_BUFFER_BIT, .queueFamilyIndex = g_fam };
    VkFenceCreateInfo fi = { .sType = VK_STRUCTURE_TYPE_FENCE_CREATE_INFO };
    VkQueryPoolCreateInfo qp = { .sType = VK_STRUCTURE_TYPE_QUERY_POOL_CREATE_INFO, .queryType = VK_QUERY_TYPE_TIMESTAMP, .queryCount = 2 };
    if (bad(vkCreateDescriptorSetLayout(g_d, &dl, NULL, &g_dl), "vkCreateDescriptorSetLayout") || bad(vkCreatePipelineLayout(g_d, &pl, NULL, &g_pl), "vkCreatePipelineLayout") ||
        bad(vkCreateDescriptorPool(g_d, &dp, NULL, &g_dp), "vkCreateDescriptorPool") || bad(vkCreateCommandPool(g_d, &cp, NULL, &g_cp), "vkCreateCommandPool") ||
        bad(vkCreateFence(g_d, &fi, NULL, &g_f), "vkCreateFence")) return -1;
    VkCommandBufferAllocateInfo ca = { .sType = VK_STRUCTURE_TYPE_COMMAND_BUFFER_ALLOCATE_INFO, .commandPool = g_cp, .level = VK_COMMAND_BUFFER_LEVEL_PRIMARY, .commandBufferCount = 1 };
    if (bad(vkAllocateCommandBuffers(g_d, &ca, &g_cb), "vkAllocateCommandBuffers")) return -1;
    if (!q[g_fam].timestampValidBits || bad(vkCreateQueryPool(g_d, &qp, NULL, &g_qp), "vkCreateQueryPool")) g_qp = 0;
    return 0;
}

void rsx_gpu_probe(PFN_vkGetInstanceProcAddr gipa)
{
    const char* on = getenv("HS_GPU_PROBE");
    if (!on || !*on || *on == '0') return;
    FILE* f = fopen("hs-gpuprobe.run", "r");
    if (f) {
        char l[96] = ""; if (!fgets(l, sizeof l, f)) l[0] = 0; fclose(f); l[strcspn(l, "\r\n")] = 0;
        SAY("SKIPPED: the last probe ended the program in step '%s' (delete hs-gpuprobe.run to try again)\n", l);
        return;
    }
    const char* sk = getenv("HS_GPU_PROBE_SKIP"); const int skip = sk ? atoi(sk) : 0; const double t0 = now_us();
    step("instance and device");
    PFN_vkCreateInstance mk = (PFN_vkCreateInstance)gipa(NULL, "vkCreateInstance");
    VkApplicationInfo app = { .sType = VK_STRUCTURE_TYPE_APPLICATION_INFO, .pApplicationName = "probe", .apiVersion = VK_API_VERSION_1_2 };
    VkInstanceCreateInfo ii = { .sType = VK_STRUCTURE_TYPE_INSTANCE_CREATE_INFO, .pApplicationInfo = &app };
    if (!mk || bad(mk(&ii, NULL, &g_i), "vkCreateInstance")) { remove("hs-gpuprobe.run"); return; }
    int ok = 1, host = 0; VkDeviceSize align = 0;
#define GET(n) if (!(n = (PFN_##n)gipa(g_i, #n))) { SAY("no " #n "\n"); ok = 0; }
    FNS(GET)
    if (ok && setup(&host, &align) == 0) {
        if (!(skip & 1)) { step("math"); math_all(0); }
        VkPipeline cp = pipe_make(rsx_gpu_probe_cp, sizeof rsx_gpu_probe_cp);
        if (cp && !(skip & 2)) { step("round trip"); round_trip(cp); }
        if (cp && !(skip & 4)) { if (host && align) { step("import"); import_all(cp, align); } else SAY("import: the driver does not offer it\n"); }
        if (!(skip & 9)) math_all(1);
        step("clean up");
        vkDeviceWaitIdle(g_d);
        if (cp) vkDestroyPipeline(g_d, cp, NULL);
    }
    if (g_d) {
        if (g_qp) vkDestroyQueryPool(g_d, g_qp, NULL);
        if (g_f) vkDestroyFence(g_d, g_f, NULL);
        if (g_cp) vkDestroyCommandPool(g_d, g_cp, NULL);
        if (g_dp) vkDestroyDescriptorPool(g_d, g_dp, NULL);
        if (g_pl) vkDestroyPipelineLayout(g_d, g_pl, NULL);
        if (g_dl) vkDestroyDescriptorSetLayout(g_d, g_dl, NULL);
        vkDestroyDevice(g_d, NULL);
    }
    if (vkDestroyInstance) vkDestroyInstance(g_i, NULL);
    remove("hs-gpuprobe.run");
    SAY("done in %.0f ms\n", (now_us() - t0) / 1000.0);
}
