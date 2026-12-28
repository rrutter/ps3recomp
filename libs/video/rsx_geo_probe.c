/* HS_GEO_PROBE=1 (off by default): can this driver and this memory carry "geometry read in place" (rsx_vk_inplace.h)?
 * Runs once before the renderer makes its device, on an instance, a device and a piece of memory of its own, which are given
 * back; it draws only into an off-screen target. Results go to the log as [geo-probe] lines, the last one sums them up.
 *   1 memory          the RSX's 249 MB in one piece, readable for the GPU (PS5: direct memory; =2 forces the 64 KB pieces)
 *   2 import          the piece as one buffer for storage and index use
 *   3 decode          28 vertex formats x 65,536 inputs in the vertex stage against the CPU, from both kinds of memory
 *   4 index lists     big-endian 16-bit lists and strips with cuts, read where they lie
 *   5 big programs    vertex programs of the game (hs-geoprobe.bin, made by geo_probe_input.py; never part of the source): the
 *                     outputs with inputs read in place against converted inputs, bit by bit, then both drawn and compared
 *   6 fresh writes    the CPU writes, the GPU reads at once
 *   7 lasting access  a page beside the piece is made and its edges are touched, then one format of 3 again
 *   8 time            GPU time to read vertices from each kind of memory, CPU speed on ours
 *   9 to 14           soldiers in one draw, rounding, compute programs, the decode's cost: rsx_geo_probe2.h
 * Every step may fail: it says so and the start goes on. hs-geoprobe.run holds the running step; found at a start, that step ended
 * the program: it is named and left out from then on (delete the file to try again).
 * Tests of the probe itself: HS_GEO_PROBE_PLANT=<step> spoils one expected value there; HS_GEO_PROBE_CRASH=<step> ends the program there. */
#define VK_NO_PROTOTYPES
#include <vulkan/vulkan.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <emmintrin.h>
#ifdef _WIN32
#include <windows.h>
#else
#include <sys/mman.h>
#include <time.h>
#ifndef MAP_NORESERVE
#define MAP_NORESERVE 0
#endif
#endif
#ifdef __PROSPERO__
#include <ps5platform/kernel.h>
#include <ps5platform/shm.h>
#endif
#include "rsx_shader_spirv.h"
#include "rsx_vertex_compact.h"
#include "rsx_vk_inplace_text.h"
void rsx_geo_probe(PFN_vkGetInstanceProcAddr gipa);

#define SAY(...) do { fprintf(stderr, "[geo-probe] " __VA_ARGS__); fflush(stderr); } while (0)
#define FNS(X) X(vkDestroyInstance) X(vkEnumeratePhysicalDevices) X(vkGetPhysicalDeviceProperties) X(vkGetPhysicalDeviceProperties2) X(vkGetPhysicalDeviceFeatures) \
    X(vkGetPhysicalDeviceQueueFamilyProperties) X(vkGetPhysicalDeviceMemoryProperties) X(vkEnumerateDeviceExtensionProperties) \
    X(vkCreateDevice) X(vkDestroyDevice) X(vkGetDeviceProcAddr) X(vkGetDeviceQueue) X(vkCreateBuffer) X(vkDestroyBuffer) \
    X(vkGetBufferMemoryRequirements) X(vkAllocateMemory) X(vkFreeMemory) X(vkBindBufferMemory) X(vkMapMemory) \
    X(vkCreateImage) X(vkDestroyImage) X(vkGetImageMemoryRequirements) X(vkBindImageMemory) X(vkCreateImageView) X(vkDestroyImageView) \
    X(vkCreateRenderPass) X(vkDestroyRenderPass) X(vkCreateFramebuffer) X(vkDestroyFramebuffer) \
    X(vkCreateShaderModule) X(vkDestroyShaderModule) X(vkCreateDescriptorSetLayout) X(vkDestroyDescriptorSetLayout) \
    X(vkCreatePipelineLayout) X(vkDestroyPipelineLayout) X(vkCreateGraphicsPipelines) X(vkDestroyPipeline) X(vkCreateDescriptorPool) \
    X(vkDestroyDescriptorPool) X(vkAllocateDescriptorSets) X(vkUpdateDescriptorSets) X(vkCreateCommandPool) \
    X(vkDestroyCommandPool) X(vkAllocateCommandBuffers) X(vkBeginCommandBuffer) X(vkEndCommandBuffer) X(vkCmdBindPipeline) \
    X(vkCmdBindDescriptorSets) X(vkCmdPushConstants) X(vkCmdBindVertexBuffers) X(vkCmdBindIndexBuffer) X(vkCmdDraw) X(vkCmdDrawIndexed) \
    X(vkCmdBeginRenderPass) X(vkCmdEndRenderPass) X(vkCmdCopyBuffer) X(vkCmdCopyImageToBuffer) X(vkCmdPipelineBarrier) \
    X(vkQueueSubmit) X(vkCreateFence) X(vkDestroyFence) X(vkWaitForFences) X(vkResetFences) X(vkCreateQueryPool) X(vkDestroyQueryPool) \
    X(vkCmdResetQueryPool) X(vkCmdWriteTimestamp) X(vkGetQueryPoolResults) X(vkDeviceWaitIdle)
#define DECL(n) static PFN_##n n;
FNS(DECL)
static PFN_vkGetMemoryHostPointerPropertiesEXT p_hostptr;

enum { S_DEVICE, S_MEMORY, S_IMPORT, S_DECODE, S_INDEX, S_BIG, S_FRESH, S_LASTING, S_TIME, S_SOLDIERS, S_ROUND_C, S_ROUND_V, S_SMALL, S_BONES, S_COST, S_CLEAN, STEPS, SUB_C = 16, SUB_V = 24 };   /* SUB: the float modes of steps 10 and 11 */
static const char* const kStep[STEPS] = { "0 device", "1 memory", "2 import", "3 decode", "4 index lists", "5 big programs", "6 fresh writes", "7 lasting access", "8 time",
    "9 instanced draws", "10 rounding, compute", "11 rounding, vertex", "12 small buffers", "13 bones on the card", "14 decode cost", "15 clean up" };
static uint32_t g_out;                      /* steps left out: they ended an earlier start */
static int g_plant, g_crash, g_dead;        /* g_dead: the GPU did not answer; nothing may be freed or tried any more */
static char g_res[STEPS][96];
static int g_now; static double g_gpu[STEPS], g_wall[STEPS], g_t0; static long g_subs[STEPS];     /* a step's time on the card, on the clock, its submissions */
#if defined(__GNUC__) || defined(__clang__)
#define NOINL __attribute__((noinline))
#else
#define NOINL __declspec(noinline)
#endif

#define SIDE  256u                          /* the off-screen target */
#define NV    65536u
#define LOC   ((size_t)0x0FA00000u)         /* 249 MB, rounded up to the PS5's 2 MB pages */
#define SPAN  ((size_t)0x10000000u)         /* what is reserved: room for the page beside it */
#define CAP   (NV * 224u)                   /* a program's 14 outputs for all vertices */

typedef struct { VkBuffer b; VkDeviceMemory m; uint8_t* p; VkDeviceSize n; } Buf;
typedef struct { uint32_t a[16]; uint32_t x[4]; } Push;
static VkInstance g_i; static VkPhysicalDevice g_pd; static VkDevice g_d; static VkQueue g_q; static uint32_t g_fam;
static VkDescriptorSetLayout g_dl[2]; static VkPipelineLayout g_pl; static VkDescriptorPool g_dp; static VkCommandPool g_cp;
static VkCommandBuffer g_cb; static VkFence g_f; static VkQueryPool g_qp; static float g_tick;
static VkPhysicalDeviceMemoryProperties g_mp;
static VkRenderPass g_rp; static VkFramebuffer g_fb; static VkImage g_img; static VkDeviceMemory g_im; static VkImageView g_iv;
static Buf g_ub, g_res_b, g_ex, g_cap, g_pic, g_imp;      /* set 0; result; expected; captured outputs; the picture; the import */
static VkDescriptorSet g_s0, g_s1[4];
static uint8_t* g_loc; static int g_form; static size_t g_len;
#ifdef __PROSPERO__
static int64_t g_phys = -1;
#endif
static uint32_t* g_spv; static uint32_t g_words;
static VkPhysicalDeviceFloatControlsProperties g_fc;

static double now_us(void)
{
#ifdef _WIN32
    LARGE_INTEGER f, t; QueryPerformanceFrequency(&f); QueryPerformanceCounter(&t); return 1e6 * (double)t.QuadPart / (double)f.QuadPart;
#else
    struct timespec t; clock_gettime(CLOCK_MONOTONIC, &t); return 1e6 * (double)t.tv_sec + 1e-3 * (double)t.tv_nsec;
#endif
}
static const char* run_path(void) { const char* p = getenv("HS_GEO_PROBE_RUN"); return p && *p ? p : "hs-geoprobe.run"; }
static void run_file(int step)              /* -1: no step runs; the file stays only if something was left out */
{
    if (step < 0 && !g_out) { remove(run_path()); return; }
    FILE* f = fopen(run_path(), "w"); if (f) { fprintf(f, "%u %d\n", g_out, step); fclose(f); }
}
static void step_end(void) { if (g_t0) g_wall[g_now] += now_us() - g_t0; g_t0 = 0; }
static int begin(int s)
{
    step_end();
    if (g_dead) { snprintf(g_res[s], 64, "not run (GPU gave no answer)"); return 0; }
    if (g_out >> s & 1) { snprintf(g_res[s], 64, "LEFT OUT (ended an earlier start)"); SAY("step %s: left out, it ended the program at an earlier start\n", kStep[s]); return 0; }
    run_file(s); SAY("step %s\n", kStep[s]); snprintf(g_res[s], 64, "FAILED");
    g_now = s; g_t0 = now_us();
    if (g_crash == s && s) { SAY("ends the program here as asked\n"); abort(); }
    return 1;
}
static int bad(VkResult r, const char* w) { if (r == VK_SUCCESS) return 0; SAY("%s failed (VkResult %d)\n", w, (int)r); return 1; }

/* ---- buffers ---- */
static void buf_free(Buf* b) { if (!g_dead) { if (b->b) vkDestroyBuffer(g_d, b->b, NULL); if (b->m) vkFreeMemory(g_d, b->m, NULL); } memset(b, 0, sizeof *b); }
enum { HOST = 0, GPU_ONLY = 1 };
static int buf_make(Buf* b, VkDeviceSize n, int kind)
{
    memset(b, 0, sizeof *b); b->n = n;
    VkBufferCreateInfo ci = { .sType = VK_STRUCTURE_TYPE_BUFFER_CREATE_INFO, .size = n, .usage = VK_BUFFER_USAGE_STORAGE_BUFFER_BIT | VK_BUFFER_USAGE_INDEX_BUFFER_BIT |
        VK_BUFFER_USAGE_VERTEX_BUFFER_BIT | VK_BUFFER_USAGE_UNIFORM_BUFFER_BIT | VK_BUFFER_USAGE_TRANSFER_SRC_BIT | VK_BUFFER_USAGE_TRANSFER_DST_BIT };
    if (bad(vkCreateBuffer(g_d, &ci, NULL, &b->b), "vkCreateBuffer")) return -1;
    VkMemoryRequirements r; vkGetBufferMemoryRequirements(g_d, b->b, &r);
    const VkMemoryPropertyFlags want = kind == GPU_ONLY ? VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT : VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT | VK_MEMORY_PROPERTY_HOST_COHERENT_BIT;
    int t = -1;
    for (int pass = 0; pass < 2 && t < 0; pass++)
        for (uint32_t i = 0; i < g_mp.memoryTypeCount && t < 0; i++) {
            const VkMemoryPropertyFlags f = g_mp.memoryTypes[i].propertyFlags;
            if ((r.memoryTypeBits >> i & 1) && (f & want) == want && (pass || kind == GPU_ONLY || (f & VK_MEMORY_PROPERTY_HOST_CACHED_BIT))) t = (int)i;
        }
    if (t < 0) { SAY("no memory type for a buffer\n"); buf_free(b); return -1; }
    VkMemoryAllocateInfo ai = { .sType = VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_INFO, .allocationSize = r.size, .memoryTypeIndex = (uint32_t)t };
    void* p = NULL;
    if (bad(vkAllocateMemory(g_d, &ai, NULL, &b->m), "vkAllocateMemory") || bad(vkBindBufferMemory(g_d, b->b, b->m, 0), "vkBindBufferMemory") ||
        (kind == HOST && bad(vkMapMemory(g_d, b->m, 0, VK_WHOLE_SIZE, 0, &p), "vkMapMemory"))) { buf_free(b); return -1; }
    b->p = (uint8_t*)p;
    return 0;
}

/* ---- the memory ---- */
#ifdef __PROSPERO__
static size_t ps5_free(void)
{
    int64_t at = 0; size_t n = 0;
    return sceKernelAvailableDirectMemorySize(0, sceKernelGetDirectMemorySize(), 0x10000, &at, &n) ? 0 : n;
}
static void ps5_prot(const char* when, void* at)
{
    void *a = NULL, *z = NULL; uint32_t p = 0;
    const int r = sceKernelQueryMemoryProtection(at, &a, &z, &p);
    SAY("memory, %s: %p lies in %p to %p, protection 0x%X (CPU read 1, write 2; GPU read 10, write 20), code 0x%X\n", when, at, a, z, p, (unsigned)r);
}
#endif
static int memory(int form)
{
    double t = now_us();
#if defined(__PROSPERO__)
    SAY("memory: largest free piece of direct memory %zu MB of %lld MB\n", ps5_free() >> 20, (long long)(sceKernelGetDirectMemorySize() >> 20));
    void* base = NULL; int r = ps5_vrange_reserve(SPAN, NULL, 0x200000, &base);
    SAY("memory: reserving %zu MB: code 0x%X, at %p\n", SPAN >> 20, (unsigned)r, base);
    if (r) return -1;
    g_loc = (uint8_t*)base;
    if (form != 2) {
        r = sceKernelAllocateDirectMemory(0, sceKernelGetDirectMemorySize(), LOC, 0x200000, PS5_KERNEL_DIRECT_TYPE_CPU, &g_phys);
        SAY("memory: %zu MB of direct memory in one piece: code 0x%X\n", LOC >> 20, (unsigned)r);
        if (r) g_phys = -1;
        else {
            void* at = base;
            r = sceKernelMapDirectMemory(&at, LOC, PS5_KERNEL_PROT_CPU_READ | PS5_KERNEL_PROT_CPU_WRITE | PS5_KERNEL_PROT_GPU_READ | PS5_KERNEL_PROT_GPU_WRITE,
                                         PS5_KERNEL_MAP_FIXED, g_phys, 0x200000);
            SAY("memory: mapped with access for the GPU: code 0x%X, at %p\n", (unsigned)r, at);
            if (!r && at == base) g_form = 1;
            else {
                if (!r) sceKernelMunmap(at, LOC);
                sceKernelReleaseDirectMemory(g_phys, LOC); g_phys = -1;
            }
        }
    }
    if (!g_form) {
        r = ps5_vrange_commit(base, LOC, PS5_SHM_READ | PS5_SHM_WRITE);
        SAY("memory: in pieces of 64 KB instead: code 0x%X\n", (unsigned)r);
        if (r) { ps5_vrange_release(base, SPAN); g_loc = NULL; return -1; }
        g_form = 2;
    }
    ps5_prot("made", base);
#elif defined(_WIN32)
    (void)form;
    g_loc = (uint8_t*)VirtualAlloc(NULL, SPAN, MEM_RESERVE, PAGE_READWRITE);
    if (!g_loc || !VirtualAlloc(g_loc, LOC, MEM_COMMIT, PAGE_READWRITE)) { SAY("memory: Windows gave none (error %lu)\n", GetLastError()); return -1; }
    g_form = 1;
#else
    (void)form;
    g_loc = (uint8_t*)mmap(NULL, SPAN, PROT_NONE, MAP_PRIVATE | MAP_ANONYMOUS | MAP_NORESERVE, -1, 0);
    if (g_loc == (uint8_t*)MAP_FAILED || mprotect(g_loc, LOC, PROT_READ | PROT_WRITE)) { SAY("memory: none\n"); g_loc = NULL; return -1; }
    g_form = 1;
#endif
    const double made = now_us() - t; t = now_us();
    memset(g_loc, 0, LOC);
    SAY("memory: %zu MB, way %d, made in %.0f us, cleared in %.0f us\n", LOC >> 20, g_form, made, now_us() - t);
    return 0;
}
static int beside(void)                     /* the page after the piece, made like any page of the guest */
{
#if defined(__PROSPERO__)
    const int r = ps5_vrange_commit(g_loc + LOC, 0x10000, PS5_SHM_READ | PS5_SHM_WRITE);
    SAY("lasting: a page beside the piece: code 0x%X\n", (unsigned)r);
    ps5_prot("page beside", g_loc + LOC); ps5_prot("last page of the piece", g_loc + LOC - 0x4000); ps5_prot("first page", g_loc);
    return r;
#elif defined(_WIN32)
    return VirtualAlloc(g_loc + LOC, 0x10000, MEM_COMMIT, PAGE_READWRITE) ? 0 : -1;
#else
    return mprotect(g_loc + LOC, 0x10000, PROT_READ | PROT_WRITE);
#endif
}
static void give_back(void)
{
    if (!g_loc) return;
#if defined(__PROSPERO__)
    int a = 0, b = 0;
    if (g_form == 1) {                      /* our own mapping goes, the reservation comes back in its place */
        void* at = g_loc; a = sceKernelReserveVirtualRange(&at, LOC, PS5_KERNEL_MAP_FIXED, 0x4000);
        b = sceKernelReleaseDirectMemory(g_phys, LOC);
    }
    const int c = ps5_vrange_release(g_loc, SPAN);
    SAY("memory given back: codes 0x%X 0x%X 0x%X; largest free piece now %zu MB\n", (unsigned)a, (unsigned)b, (unsigned)c, ps5_free() >> 20);
#elif defined(_WIN32)
    VirtualFree(g_loc, 0, MEM_RELEASE);
#else
    munmap(g_loc, SPAN);
#endif
    g_loc = NULL;
}
static uint64_t g_sink;
static void cpu_speed(const char* when, uint8_t* p)
{
    const size_t n = 16u << 20; double r = 1e9, w = 1e9;
    for (int k = 0; k < 6; k++) {
        double t = now_us(); __m128i s = _mm_setzero_si128();
        for (size_t i = 0; i < n; i += 16) s = _mm_add_epi64(s, _mm_load_si128((const __m128i*)(p + i)));
        double e = now_us() - t; if (e < r) r = e;
        g_sink += (uint64_t)_mm_cvtsi128_si64(s);
        t = now_us(); s = _mm_set1_epi32(k * 0x01010101 + 7);
        for (size_t i = 0; i < n; i += 16) _mm_store_si128((__m128i*)(p + i), s);
        e = now_us() - t; if (e < w) w = e;
    }
    SAY("CPU on the piece, %s: 16 MB read in %.0f us, written in %.0f us (best of 6)\n", when, r, w);
}
static int import_piece(void)
{
    const VkExternalMemoryHandleTypeFlagBits ht = VK_EXTERNAL_MEMORY_HANDLE_TYPE_HOST_ALLOCATION_BIT_EXT;
    const double t = now_us(); g_imp.n = LOC; g_imp.p = g_loc;
    VkMemoryHostPointerPropertiesEXT hp = { .sType = VK_STRUCTURE_TYPE_MEMORY_HOST_POINTER_PROPERTIES_EXT };
    if (bad(p_hostptr(g_d, ht, g_loc, &hp), "vkGetMemoryHostPointerPropertiesEXT")) return -1;
    VkExternalMemoryBufferCreateInfo ex = { .sType = VK_STRUCTURE_TYPE_EXTERNAL_MEMORY_BUFFER_CREATE_INFO, .handleTypes = ht };
    VkBufferCreateInfo ci = { .sType = VK_STRUCTURE_TYPE_BUFFER_CREATE_INFO, .pNext = &ex, .size = LOC, .usage = VK_BUFFER_USAGE_STORAGE_BUFFER_BIT | VK_BUFFER_USAGE_INDEX_BUFFER_BIT };
    if (bad(vkCreateBuffer(g_d, &ci, NULL, &g_imp.b), "vkCreateBuffer (import)")) return -1;
    VkMemoryRequirements r; vkGetBufferMemoryRequirements(g_d, g_imp.b, &r);
    const uint32_t bits = r.memoryTypeBits & hp.memoryTypeBits; uint32_t k = 0;
    while (k < 32 && !((bits >> k & 1) && (g_mp.memoryTypes[k].propertyFlags & VK_MEMORY_PROPERTY_HOST_COHERENT_BIT))) k++;
    SAY("import: memory types %08X for the pointer, %08X for the buffer, needs %llu bytes; type %u\n", hp.memoryTypeBits, r.memoryTypeBits, (unsigned long long)r.size, k);
    if (k == 32 || r.size > LOC) return -1;
    VkImportMemoryHostPointerInfoEXT im = { .sType = VK_STRUCTURE_TYPE_IMPORT_MEMORY_HOST_POINTER_INFO_EXT, .handleType = ht, .pHostPointer = g_loc };
    VkMemoryAllocateInfo ai = { .sType = VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_INFO, .pNext = &im, .allocationSize = LOC, .memoryTypeIndex = k };
    if (bad(vkAllocateMemory(g_d, &ai, NULL, &g_imp.m), "vkAllocateMemory (import)") || bad(vkBindBufferMemory(g_d, g_imp.b, g_imp.m, 0), "vkBindBufferMemory (import)")) return -1;
    SAY("import: %zu MB as one buffer in %.0f us\n", LOC >> 20, now_us() - t);
    return 0;
}

/* ---- programs, pipelines, one submission ---- */
static VkShaderModule module(const char* text, int stage)
{
    static char log[2048]; g_words = 0;
    if (rsx_hlsl_to_spirv(text, stage, g_spv, 262144u, &g_words, log, sizeof log) || !g_words) { SAY("a program did not translate: %s\n", log); return 0; }
    VkShaderModuleCreateInfo ci = { .sType = VK_STRUCTURE_TYPE_SHADER_MODULE_CREATE_INFO, .codeSize = (size_t)g_words * 4u, .pCode = g_spv };
    VkShaderModule m = 0; if (bad(vkCreateShaderModule(g_d, &ci, NULL, &m), "vkCreateShaderModule")) return 0;
    return m;
}
/* attrs: float4 inputs from vertex buffer 0, one array of 16-byte elements each (16 * NV bytes apart) */
static VkPipeline pipe_of(VkShaderModule vs, VkShaderModule fs, VkPrimitiveTopology topo, int restart, uint32_t attrs)
{
    if (!vs) return 0;
    VkPipelineShaderStageCreateInfo st[2] = { { .sType = VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO, .stage = VK_SHADER_STAGE_VERTEX_BIT, .module = vs, .pName = "main" },
                                              { .sType = VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO, .stage = VK_SHADER_STAGE_FRAGMENT_BIT, .module = fs, .pName = "main" } };
    VkVertexInputBindingDescription vb[16]; VkVertexInputAttributeDescription va[16];
    for (uint32_t i = 0; i < attrs; i++) { vb[i] = (VkVertexInputBindingDescription){ i, 16, VK_VERTEX_INPUT_RATE_VERTEX }; va[i] = (VkVertexInputAttributeDescription){ i, i, VK_FORMAT_R32G32B32A32_SFLOAT, 0 }; }
    VkPipelineVertexInputStateCreateInfo vi = { .sType = VK_STRUCTURE_TYPE_PIPELINE_VERTEX_INPUT_STATE_CREATE_INFO,
        .vertexBindingDescriptionCount = attrs, .pVertexBindingDescriptions = vb, .vertexAttributeDescriptionCount = attrs, .pVertexAttributeDescriptions = va };
    VkPipelineInputAssemblyStateCreateInfo ia = { .sType = VK_STRUCTURE_TYPE_PIPELINE_INPUT_ASSEMBLY_STATE_CREATE_INFO, .topology = topo, .primitiveRestartEnable = restart ? VK_TRUE : VK_FALSE };
    VkViewport vp = { 0, 0, SIDE, SIDE, 0, 1 }; VkRect2D sc = { { 0, 0 }, { SIDE, SIDE } };
    VkPipelineViewportStateCreateInfo vs2 = { .sType = VK_STRUCTURE_TYPE_PIPELINE_VIEWPORT_STATE_CREATE_INFO, .viewportCount = 1, .pViewports = &vp, .scissorCount = 1, .pScissors = &sc };
    VkPipelineRasterizationStateCreateInfo ra = { .sType = VK_STRUCTURE_TYPE_PIPELINE_RASTERIZATION_STATE_CREATE_INFO, .rasterizerDiscardEnable = fs ? VK_FALSE : VK_TRUE, .lineWidth = 1.0f };
    VkPipelineMultisampleStateCreateInfo ms = { .sType = VK_STRUCTURE_TYPE_PIPELINE_MULTISAMPLE_STATE_CREATE_INFO, .rasterizationSamples = VK_SAMPLE_COUNT_1_BIT };
    VkPipelineColorBlendAttachmentState ba = { .colorWriteMask = 15 };
    VkPipelineColorBlendStateCreateInfo cb = { .sType = VK_STRUCTURE_TYPE_PIPELINE_COLOR_BLEND_STATE_CREATE_INFO, .attachmentCount = 1, .pAttachments = &ba };
    VkGraphicsPipelineCreateInfo ci = { .sType = VK_STRUCTURE_TYPE_GRAPHICS_PIPELINE_CREATE_INFO, .stageCount = fs ? 2u : 1u, .pStages = st, .pVertexInputState = &vi, .pInputAssemblyState = &ia,
        .pViewportState = fs ? &vs2 : NULL, .pRasterizationState = &ra, .pMultisampleState = fs ? &ms : NULL, .pColorBlendState = fs ? &cb : NULL, .layout = g_pl, .renderPass = g_rp };
    VkPipeline p = 0;
    if (bad(vkCreateGraphicsPipelines(g_d, 0, 1, &ci, NULL, &p), "vkCreateGraphicsPipelines")) p = 0;
    return p;
}
static VkPipeline pipe_text(const char* text, VkPrimitiveTopology topo, int restart)
{
    VkShaderModule m = module(text, RSX_SHADER_STAGE_VERTEX); VkPipeline p = pipe_of(m, 0, topo, restart, 0);
    if (m) vkDestroyShaderModule(g_d, m, NULL);
    return p;
}
typedef struct { VkPipeline pipe; VkDescriptorSet set; Push push; uint32_t count; VkBuffer ib; VkDeviceSize ioff; VkIndexType it; const Buf* vb; uint32_t attrs; int picture; uint32_t inst; } Draw;
static double gpu_note(void)                /* the GPU's own time of the submission just waited for */
{
    uint64_t q[2]; double us = -1;
    if (g_qp && vkGetQueryPoolResults(g_d, g_qp, 0, 2, sizeof q, q, 8, VK_QUERY_RESULT_64_BIT) == VK_SUCCESS) { us = (double)(q[1] - q[0]) * g_tick / 1000.0; g_gpu[g_now] += us; }
    g_subs[g_now]++; return us;
}
/* one draw, waited for; gpu_us: the GPU's own time */
static int go(const Draw* d, double* gpu_us)
{
    if (!d->pipe || g_dead) return -1;
    VkCommandBufferBeginInfo b = { .sType = VK_STRUCTURE_TYPE_COMMAND_BUFFER_BEGIN_INFO, .flags = VK_COMMAND_BUFFER_USAGE_ONE_TIME_SUBMIT_BIT };
    if (bad(vkBeginCommandBuffer(g_cb, &b), "vkBeginCommandBuffer")) return -1;
    if (g_qp) { vkCmdResetQueryPool(g_cb, g_qp, 0, 2); vkCmdWriteTimestamp(g_cb, VK_PIPELINE_STAGE_TOP_OF_PIPE_BIT, g_qp, 0); }
    VkClearValue cv = { .color = { .float32 = { -1, -1, -1, -1 } } };
    VkRenderPassBeginInfo rb = { .sType = VK_STRUCTURE_TYPE_RENDER_PASS_BEGIN_INFO, .renderPass = g_rp, .framebuffer = g_fb, .renderArea = { { 0, 0 }, { SIDE, SIDE } }, .clearValueCount = 1, .pClearValues = &cv };
    vkCmdBeginRenderPass(g_cb, &rb, VK_SUBPASS_CONTENTS_INLINE);
    vkCmdBindPipeline(g_cb, VK_PIPELINE_BIND_POINT_GRAPHICS, d->pipe);
    const VkDescriptorSet s[2] = { g_s0, d->set };
    vkCmdBindDescriptorSets(g_cb, VK_PIPELINE_BIND_POINT_GRAPHICS, g_pl, 0, 2, s, 0, NULL);
    vkCmdPushConstants(g_cb, g_pl, VK_SHADER_STAGE_VERTEX_BIT, 0, sizeof d->push, &d->push);
    for (uint32_t i = 0; i < d->attrs; i++) { const VkDeviceSize o = (VkDeviceSize)i * NV * 16u; vkCmdBindVertexBuffers(g_cb, i, 1, &d->vb->b, &o); }
    if (d->ib) { vkCmdBindIndexBuffer(g_cb, d->ib, d->ioff, d->it); vkCmdDrawIndexed(g_cb, d->count, 1, 0, 0, 0); } else vkCmdDraw(g_cb, d->count, d->inst ? d->inst : 1, 0, 0);
    vkCmdEndRenderPass(g_cb);
    VkMemoryBarrier mb = { .sType = VK_STRUCTURE_TYPE_MEMORY_BARRIER, .srcAccessMask = VK_ACCESS_SHADER_WRITE_BIT, .dstAccessMask = VK_ACCESS_HOST_READ_BIT };
    if (d->picture) {
        VkBufferImageCopy c = { .imageSubresource = { VK_IMAGE_ASPECT_COLOR_BIT, 0, 0, 1 }, .imageExtent = { SIDE, SIDE, 1 } };
        vkCmdCopyImageToBuffer(g_cb, g_img, VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL, g_pic.b, 1, &c);
        mb.srcAccessMask |= VK_ACCESS_TRANSFER_WRITE_BIT;
    }
    vkCmdPipelineBarrier(g_cb, VK_PIPELINE_STAGE_VERTEX_SHADER_BIT | VK_PIPELINE_STAGE_TRANSFER_BIT, VK_PIPELINE_STAGE_HOST_BIT, 0, 1, &mb, 0, NULL, 0, NULL);
    if (g_qp) vkCmdWriteTimestamp(g_cb, VK_PIPELINE_STAGE_BOTTOM_OF_PIPE_BIT, g_qp, 1);
    if (bad(vkEndCommandBuffer(g_cb), "vkEndCommandBuffer")) return -1;
    VkSubmitInfo su = { .sType = VK_STRUCTURE_TYPE_SUBMIT_INFO, .commandBufferCount = 1, .pCommandBuffers = &g_cb };
    vkResetFences(g_d, 1, &g_f);
    if (bad(vkQueueSubmit(g_q, 1, &su, g_f), "vkQueueSubmit")) { g_dead = 1; return -1; }
    if (bad(vkWaitForFences(g_d, 1, &g_f, VK_TRUE, 5000000000ull), "waiting for the GPU (5 s)")) { g_dead = 1; return -1; }
    const double us = gpu_note(); if (gpu_us) *gpu_us = us;
    return 0;
}
static void set_write(VkDescriptorSet s, VkBuffer geometry, VkBuffer raw, VkBuffer expected, VkBuffer result)
{
    VkDescriptorBufferInfo bi[4] = { { geometry, 0, VK_WHOLE_SIZE }, { raw, 0, VK_WHOLE_SIZE }, { expected, 0, VK_WHOLE_SIZE }, { result, 0, VK_WHOLE_SIZE } };
    VkWriteDescriptorSet w[4];
    for (uint32_t i = 0; i < 4; i++) w[i] = (VkWriteDescriptorSet){ .sType = VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET, .dstSet = s, .dstBinding = i, .descriptorCount = 1,
                                                                   .descriptorType = VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, .pBufferInfo = &bi[i] };
    vkUpdateDescriptorSets(g_d, 4, w, 0, NULL);
}

static uint32_t g_seed = 0x2545F491u;
static uint32_t rnd(void) { g_seed ^= g_seed << 13; g_seed ^= g_seed >> 17; g_seed ^= g_seed << 5; return g_seed; }
static void be32(uint8_t* p, uint32_t w) { p[0] = (uint8_t)(w >> 24); p[1] = (uint8_t)(w >> 16); p[2] = (uint8_t)(w >> 8); p[3] = (uint8_t)w; }
static void be16(uint8_t* p, uint32_t w) { p[0] = (uint8_t)(w >> 8); p[1] = (uint8_t)w; }

/* ---- 3: every format, all inputs ---- */
/* src: where the inputs go (at + 7 * 16 * NV bytes); the renderer's sweep with its own decode text */
static long decode(const char* name, uint8_t* src, uint32_t at, VkDescriptorSet set, int only, int plant)
{
    static char text[32768]; static float row[NV * 4]; long wrong = 0, ran = 0; int formats = 0, told = 0;
    for (uint32_t type = 1; type <= 7; type++) {
        if (only && (int)type != only) continue;
        uint32_t r = 0x9E3779B9u * type; uint8_t* gen = src + at + (size_t)(type - 1) * NV * 16;
        for (uint32_t i = 0; i < NV; i++) {
            uint32_t w[4];
            for (int k = 0; k < 4; k++) { r ^= r << 13; r ^= r >> 17; r ^= r << 5; w[k] = r; }
            if (type == 6) w[0] = (i & 0x7FF) | (((i * 5 + (i >> 11)) & 0x7FF) << 11) | ((i & 0x3FF) << 22);
            else if (type == 4 || type == 7) w[0] = (i & 255) | ((i >> 8) << 8) | (((i + 85) & 255) << 16) | (((i >> 8) ^ 255) << 24);
            else if (type != 2) { w[0] = i | ((i ^ 0xFFFF) << 16); w[1] = ((i + 0x5555) & 0xFFFF) | (((i * 3) & 0xFFFF) << 16); }
            for (int k = 0; k < 4; k++) be32(gen + i * 16 + k * 4, w[k]);
        }
        for (uint32_t size = 1; size <= 4; size++) {
            for (uint32_t i = 0; i < NV; i++) rsx_vertex_decode_element(type, size, gen + i * 16, row + i * 4);
            memcpy(g_ex.p, row, sizeof row);
            if (plant && formats == 0) g_ex.p[12345 * 16] ^= 1;
            memset(g_res_b.p, 0, 65536);
            size_t o = (size_t)snprintf(text, sizeof text, "%s%s", kInpHelpers, kInpCheckTail);
            o += (size_t)vk_inp_put_fetch(text + o, sizeof text - o, 0, type | size << 4, "_v");
            snprintf(text + o, sizeof text - o, "    _cmp(_vi, _id, 0u, _v);\n    CkOut _o; _o.pos = float4(0, 0, 0, 1); _o.psz = 1.0; return _o;\n}\n");
            Draw d = { .pipe = pipe_text(text, VK_PRIMITIVE_TOPOLOGY_POINT_LIST, 0), .set = set, .count = NV };
            d.push.a[0] = (uint32_t)((at + (size_t)(type - 1) * NV * 16) >> 2) | 4u << 26;
            d.push.x[1] = 0xFFFFFFFFu; d.push.x[2] = 16;
            const int rc = go(&d, NULL); if (d.pipe && !g_dead) vkDestroyPipeline(g_d, d.pipe, NULL);
            if (rc) { SAY("%s: type %u size %u did not run\n", name, type, size); return -1; }
            const uint32_t* q = (const uint32_t*)g_res_b.p; formats++; wrong += q[0]; ran += q[1];
            if (q[1] < NV) { SAY("%s: type %u size %u: only %u of %u vertices ran\n", name, type, size, q[1], NV); return -1; }
            for (uint32_t k = 0; k < q[0] && k < 256 && told < 64; k++, told++) {
                const uint32_t* e = q + 16 + k * 12;
                SAY("%s DIFFERS: type %u size %u input %u: GPU %08X %08X %08X %08X, CPU %08X %08X %08X %08X\n", name, type, size, e[1], e[4], e[5], e[6], e[7], e[8], e[9], e[10], e[11]);
            }
        }
    }
    SAY("%s: %d formats, %ld vertices, %ld differ\n", name, formats, ran, wrong);
    return wrong;
}

/* ---- 4: index lists where they lie ---- */
static const char kSeen[] =
    "[[vk::binding(3, 1)]] RWByteAddressBuffer _rs;\nstruct O { float4 pos : SV_Position; };\n"
    "O main(uint _vi : SV_VertexID) { uint _id = ((_vi >> 8) & 0xFFu) | ((_vi & 0xFFu) << 8); uint n;\n"
    "    if (_vi > 0xFFFFu) _rs.InterlockedAdd(0u, 1u, n);\n"
    "    _rs.InterlockedOr(64u + ((_id >> 5) << 2), 1u << (_id & 31u), n); O o; o.pos = float4(0, 0, 0, 1); return o; }\n";
/* a 64 x 32 field of points moved about, and each point's number and depth carried to the pixels */
static const char kField[] =
    "struct O { float4 pos : SV_Position; float4 c : TEXCOORD0; };\n"
    "O main(uint _vi : SV_VertexID) { uint _id = %s; O o; uint h = _id * 2654435761u; h ^= h >> 15; h *= 2246822519u; h ^= h >> 13;\n"
    "    float x = (float)(_id & 63u) + (float)(h & 255u) / 400.0; float y = (float)(_id >> 6) + (float)((h >> 8) & 255u) / 400.0;\n"
    "    o.pos = float4(x / 32.0 - 1.0, y / 16.0 - 1.0, (float)((h >> 16) & 1023u) / 1100.0, 1.0); o.c = float4((float)_id, x, y, 1.0); return o; }\n";
static const char kFieldPix[] = "struct O { float4 pos : SV_Position; float4 c : TEXCOORD0; };\nfloat4 main(O i) : SV_Target0 { return float4(i.pos.z, i.c.x, i.c.y, i.c.z); }\n";
static void compare(const float* a, const float* b, long* cover, long* differ, float* most)
{
    *cover = *differ = 0; *most = 0;
    for (uint32_t i = 0; i < SIDE * SIDE; i++) {
        const float *x = a + i * 4, *y = b + i * 4;
        if ((x[0] == -1.0f && x[3] == -1.0f) != (y[0] == -1.0f && y[3] == -1.0f)) (*cover)++;
        else if (memcmp(x, y, 16)) { (*differ)++; for (int k = 0; k < 4; k++) { const float e = fabsf(x[k] - y[k]); if (e > *most) *most = e; } }
    }
}
static int index_lists(void)
{
    const uint32_t at[4] = { 0x01000002u, 0x05400006u, 0x0A00000Eu, 0x0F800004u }; int fail = 0;
    for (int k = 0; k < 4; k++) {           /* 0, 2: lists; 1, 3: strips with cuts. Offsets that are only even */
        static uint32_t want[2048]; memset(want, 0, sizeof want); memset(g_res_b.p, 0, 65536);
        const uint32_t n = 30000; uint8_t* q = g_loc + at[k];
        for (uint32_t i = 0; i < n; i++) {
            uint32_t v = rnd() % 65535u; const int cut = (k & 1) && i % 37 == 36;
            if (cut) v = 0xFFFFu; else want[v >> 5] |= 1u << (v & 31);
            be16(q + i * 2, v);
        }
        if (g_plant == S_INDEX && k == 1) want[100] ^= 1;
        Draw d = { .pipe = pipe_text(kSeen, (k & 1) ? VK_PRIMITIVE_TOPOLOGY_TRIANGLE_STRIP : VK_PRIMITIVE_TOPOLOGY_TRIANGLE_LIST, k & 1), .set = g_s1[0], .count = n, .ib = g_imp.b, .ioff = at[k], .it = VK_INDEX_TYPE_UINT16 };
        const int rc = go(&d, NULL); if (d.pipe && !g_dead) vkDestroyPipeline(g_d, d.pipe, NULL);
        if (rc) return -1;
        const uint32_t* r = (const uint32_t*)g_res_b.p; uint32_t miss = 0, extra = 0;
        for (int i = 0; i < 2048; i++) for (int j = 0; j < 32; j++) { const uint32_t w = want[i] >> j & 1, g = r[16 + i] >> j & 1; miss += w && !g; extra += g && !w; }
        SAY("index lists: %s of %u at offset 0x%08X: %u vertex numbers missing, %u too many, %u above 16 bits\n", (k & 1) ? "strips" : "a list", n, at[k], miss, extra, r[0]);
        fail += miss || extra || r[0];
    }
    /* the same strips as today's triangle list and in place, as pictures */
    static uint32_t list[31 * 126 * 3]; uint32_t nl = 0, ns = 0; const uint32_t off = 0x02000002u; uint8_t* q = g_loc + off;
    for (uint32_t y = 0; y < 31; y++) {
        uint32_t s[128];
        for (uint32_t x = 0; x < 64; x++) { s[2 * x] = y * 64 + x; s[2 * x + 1] = (y + 1) * 64 + x; }
        for (uint32_t i = 0; i < 128; i++) be16(q + 2 * ns++, s[i]);
        be16(q + 2 * ns++, 0xFFFFu);
        for (uint32_t i = 0; i + 2 < 128; i++) { list[nl++] = s[i + (i & 1)]; list[nl++] = s[i + 1 - (i & 1)]; list[nl++] = s[i + 2]; }     /* rsx_draw_engine_write_topology_indices */
    }
    memcpy(g_ex.p, list, sizeof list);
    static char ta[2048], tb[2048]; static float pa[SIDE * SIDE * 4];
    snprintf(ta, sizeof ta, kField, "_vi"); snprintf(tb, sizeof tb, kField, "((_vi >> 8) & 0xFFu) | ((_vi & 0xFFu) << 8)");
    VkShaderModule va = module(ta, RSX_SHADER_STAGE_VERTEX), vb = module(tb, RSX_SHADER_STAGE_VERTEX), fs = module(kFieldPix, RSX_SHADER_STAGE_FRAGMENT);
    if (!va || !vb || !fs) return -1;
    Draw a = { .pipe = pipe_of(va, fs, VK_PRIMITIVE_TOPOLOGY_TRIANGLE_LIST, 0, 0), .set = g_s1[0], .count = nl, .ib = g_ex.b, .it = VK_INDEX_TYPE_UINT32, .picture = 1 };
    Draw b = { .pipe = pipe_of(vb, fs, VK_PRIMITIVE_TOPOLOGY_TRIANGLE_STRIP, 1, 0), .set = g_s1[0], .count = ns, .ib = g_imp.b, .ioff = off, .it = VK_INDEX_TYPE_UINT16, .picture = 1 };
    int rc = go(&a, NULL); if (!rc) { memcpy(pa, g_pic.p, sizeof pa); rc = go(&b, NULL); }
    if (!rc) {
        long c, n, drawn = 0; float m; compare(pa, (const float*)g_pic.p, &c, &n, &m);
        for (uint32_t i = 0; i < SIDE * SIDE; i++) drawn += pa[i * 4 + 3] != -1.0f;
        SAY("index lists: %ld pixels drawn; strips in place against today's list: %ld covered by one only, %ld with other bits (at most %g)\n", drawn, c, n, m);
        fail += c != 0 || drawn < 10000;
        snprintf(g_res[S_INDEX], 64, fail ? "FAILED" : n ? "ok (strips interpolate %ld pixels otherwise)" : "ok", n);
    }
    if (!g_dead) { if (a.pipe) vkDestroyPipeline(g_d, a.pipe, NULL); if (b.pipe) vkDestroyPipeline(g_d, b.pipe, NULL); vkDestroyShaderModule(g_d, va, NULL); vkDestroyShaderModule(g_d, vb, NULL); vkDestroyShaderModule(g_d, fs, NULL); }
    return rc;
}

/* ---- 5: the game's vertex programs ---- */
static const char kOutPix[] =
    "struct VSOutput { float4 pos:SV_Position; float4 col0:COLOR0; float4 col1:COLOR1; float4 fog:FOG;\n"
    "    float4 t0:TEXCOORD0; float4 t1:TEXCOORD1; float4 t2:TEXCOORD2; float4 t3:TEXCOORD3; float4 t4:TEXCOORD4;\n"
    "    float4 t5:TEXCOORD5; float4 t6:TEXCOORD6; float4 t7:TEXCOORD7; float4 t8:TEXCOORD8; float4 t9:TEXCOORD9; };\n"
    "float4 main(VSOutput i) : SV_Target0 { return float4(i.pos.z, i.pos.w, i.t0.x, i.t0.y); }\n";
static const char kCapture[] =
    "void _cap(uint i, VSOutput o) { uint a = _gx.x + i * 224u; _rs.Store4(a, asuint(o.pos)); _rs.Store4(a + 16u, asuint(o.col0)); _rs.Store4(a + 32u, asuint(o.col1)); _rs.Store4(a + 48u, asuint(o.fog));\n"
    "    _rs.Store4(a + 64u, asuint(o.t0)); _rs.Store4(a + 80u, asuint(o.t1)); _rs.Store4(a + 96u, asuint(o.t2)); _rs.Store4(a + 112u, asuint(o.t3)); _rs.Store4(a + 128u, asuint(o.t4));\n"
    "    _rs.Store4(a + 144u, asuint(o.t5)); _rs.Store4(a + 160u, asuint(o.t6)); _rs.Store4(a + 176u, asuint(o.t7)); _rs.Store4(a + 192u, asuint(o.t8)); _rs.Store4(a + 208u, asuint(o.t9)); }\n";
static uint32_t half_of(uint32_t f)         /* a float that is exactly a half, else something wrong: the caller compares */
{
    const uint32_t e = f >> 23 & 255, s = f >> 16 & 0x8000;
    return !(f & 0x7FFFFFFF) ? s : (e >= 113 && e <= 142) ? s | (e - 112) << 10 | (f >> 13 & 0x3FF) : 0x7FFF;
}
static void put(uint32_t type, uint32_t size, const float* v, uint8_t* p)
{
    memset(p, 0, 16);
    if (type == 6) { be32(p, ((uint32_t)lrintf(v[0] * 1023.f) & 0x7FF) | ((uint32_t)lrintf(v[1] * 1023.f) & 0x7FF) << 11 | ((uint32_t)lrintf(v[2] * 511.f) & 0x3FF) << 22); return; }
    for (uint32_t i = 0; i < size; i++) {
        uint32_t u; memcpy(&u, v + i, 4);
        const float x = fabsf(v[i]) < 40000.f ? v[i] : 0.f;
        switch (type) {
        case 1: be16(p + 2 * i, (uint32_t)lrintf(x * 32767.f)); break;
        case 2: be32(p + 4 * i, u); break;
        case 3: be16(p + 2 * i, half_of(u)); break;
        case 4: p[i] = (uint8_t)lrintf(x * 255.f); break;
        case 5: be16(p + 2 * i, (uint32_t)lrintf(x)); break;
        case 7: p[i] = (uint8_t)lrintf(x); break;
        }
    }
}
/* the smallest of the RSX's formats that gives back exactly these floats: what the disc held, or as good */
static uint32_t pack(const float* v, uint32_t n, uint8_t* out)
{
    static const uint8_t order[] = { 0x16, 0x47, 0x44, 0x15, 0x25, 0x11, 0x21, 0x13, 0x23, 0x35, 0x45, 0x31, 0x41, 0x33, 0x43, 0x12, 0x22, 0x32, 0x42 };
    for (size_t k = 0; k < sizeof order; k++) {
        const uint32_t type = order[k] & 15, size = order[k] >> 4; uint32_t i = 0; float g[4];
        for (; i < n; i++) { put(type, size, v + i * 4, out + i * 16); rsx_vertex_decode_element(type, size, out + i * 16, g); if (memcmp(g, v + i * 4, 16)) break; }
        if (i == n) return order[k];
    }
    return 0;
}
static char* slurp(const char* path, size_t* n)
{
    FILE* f = fopen(path, "rb"); if (!f) return NULL;
    fseek(f, 0, SEEK_END); const long l = ftell(f); fseek(f, 0, SEEK_SET);
    char* p = l > 0 ? (char*)malloc((size_t)l + 1) : NULL;
    if (p && fread(p, 1, (size_t)l, f) != (size_t)l) { free(p); p = NULL; }
    fclose(f); if (p) { p[l] = 0; *n = (size_t)l; }
    return p;
}
static int big_programs(void)
{
    static const char head[] = "VSOutput main(VSInput input) {\n"; static char t1[262144], t2[262144];
    const char* path = getenv("HS_GEO_PROBE_FILE"); size_t len = 0; if (!path || !*path) path = "hs-geoprobe.bin";
    char* file = slurp(path, &len);
    if (!file || len < 8 || memcmp(file, "HSGP", 4)) { SAY("big programs: no input file %s, not run\n", path); snprintf(g_res[S_BIG], 64, "not run (no input file)"); free(file); return 1; }
    VkShaderModule fs = module(kOutPix, RSX_SHADER_STAGE_FRAGMENT); Buf vb; long wrong = 0, bits = 0; int done = 0, rc = 0;
    if (!fs || buf_make(&vb, (VkDeviceSize)NV * 16 * 16, HOST)) { free(file); return -1; }
    const uint32_t base = 0x03000000u; const char* p = file + 8; uint32_t np; memcpy(&np, file + 4, 4);
    for (uint32_t k = 0; k < np && !rc; k++) {      /* each: id, attributes, their numbers[16], vertices, constant bytes, text bytes; text; constants; vertices */
        uint32_t h[21]; memcpy(h, p, sizeof h); p += sizeof h;
        const uint32_t na = h[1], n = h[18] / 3 * 3, vb_bytes = h[19], tn = h[20]; char* text = (char*)p; const char* c = p + tn;
        const float* v = (const float*)(c + vb_bytes); p = (const char*)v + (size_t)h[18] * na * 16;
        if (na > 16 || h[18] > NV || p > file + len || vb_bytes > g_ub.n) { SAY("big programs: the input file is damaged\n"); rc = -1; break; }
        char* save = (char*)malloc(tn + 1); memcpy(save, text, tn); save[tn] = 0; text = save;
        const char* m = strstr(text, head); if (!m) { SAY("big programs: program %u has no main\n", h[0]); free(save); rc = -1; break; }
        memset(g_ub.p, 0, (size_t)g_ub.n); memcpy(g_ub.p, c, vb_bytes);
        char fm[128] = ""; uint32_t fmt[16]; Push push; memset(&push, 0, sizeof push);
        float* col = (float*)malloc((size_t)NV * 16);
        for (uint32_t a = 0; a < na; a++) {
            for (uint32_t i = 0; i < n; i++) memcpy(col + i * 4, v + ((size_t)i * na + a) * 4, 16);
            memcpy(vb.p + (size_t)a * NV * 16, col, (size_t)n * 16);
            if (g_plant == S_BIG && k == 0 && a == 0) vb.p[777 * 16] ^= 1;
            fmt[a] = pack(col, n, g_loc + base + (size_t)a * NV * 16);
            push.a[a] = (uint32_t)((base + (size_t)a * NV * 16) >> 2) | 4u << 26;
            snprintf(fm + strlen(fm), sizeof fm - strlen(fm), " %u%s", fmt[a] >> 4, (const char*[]){ "?", "S1", "F", "SF", "UB", "S32K", "CMP", "UB256" }[fmt[a] & 7]);
        }
        free(col);
        /* the renderer's own way to put the reads in front of the program (vk_inp_vertex_module), then the same with every output noted */
        const size_t pre = (size_t)(m - text); const char* body = m + sizeof head - 1; char fetch[8192]; size_t fo = 0; fetch[0] = 0;
        for (uint32_t a = 0; a < na; a++) { char lhs[24]; snprintf(lhs, sizeof lhs, "input.a%u", h[2 + a]); fo += (size_t)vk_inp_put_fetch(fetch + fo, sizeof fetch - fo, a, fmt[a], lhs); }
        VkShaderModule mod[4]; VkPipeline pp[4];
        snprintf(t1, sizeof t1, "%.*s%sVSOutput main(uint _vi : SV_VertexID) {\n    uint _id = _vi;\n    VSInput input;\n%s%s", (int)pre, text, kInpHelpers, fetch, body);
        mod[0] = module(text, RSX_SHADER_STAGE_VERTEX); mod[1] = module(t1, RSX_SHADER_STAGE_VERTEX);
        const char* rs = "[[vk::binding(3, 1)]] RWByteAddressBuffer _rs;\n";
        snprintf(t2, sizeof t2, "%.*s%s%s%sVSOutput _prog(VSInput input) {\n%s\nVSOutput main(VSInput input, uint _vi : SV_VertexID) { VSOutput o = _prog(input); _cap(_vi, o); return o; }\n", (int)pre, text, kInpHelpers, rs, kCapture, body);
        mod[2] = module(t2, RSX_SHADER_STAGE_VERTEX);
        snprintf(t2, sizeof t2, "%.*s%s%s%sVSOutput _prog(VSInput input) {\n%s\nVSOutput main(uint _vi : SV_VertexID) { uint _id = _vi; VSInput input;\n%s    VSOutput o = _prog(input); _cap(_vi, o); return o; }\n", (int)pre, text, kInpHelpers, rs, kCapture, body, fetch);
        mod[3] = module(t2, RSX_SHADER_STAGE_VERTEX);
        for (int i = 0; i < 4; i++) pp[i] = pipe_of(mod[i], i < 2 ? fs : 0, i < 2 ? VK_PRIMITIVE_TOPOLOGY_TRIANGLE_LIST : VK_PRIMITIVE_TOPOLOGY_POINT_LIST, 0, i & 1 ? 0 : na);
        memset(g_cap.p, 0xCD, (size_t)g_cap.n);
        for (int i = 2; i < 4 && !rc; i++) {
            Draw d = { .pipe = pp[i], .set = g_s1[2], .push = push, .count = n, .vb = &vb, .attrs = i & 1 ? 0 : na }; d.push.x[0] = (uint32_t)(i - 2) * CAP;
            rc = go(&d, NULL);
        }
        if (!rc) {
            const uint32_t *x = (const uint32_t*)g_cap.p, *y = x + CAP / 4; long dv = 0, dw = 0, unwritten = 0; float most = 0; int told = 0;
            for (uint32_t i = 0; i < n; i++) {
                int d = 0; unwritten += x[i * 56] == 0xCDCDCDCDu || y[i * 56] == 0xCDCDCDCDu;
                for (uint32_t j = 0; j < 56; j++) if (x[i * 56 + j] != y[i * 56 + j]) {
                    float f, g; memcpy(&f, x + i * 56 + j, 4); memcpy(&g, y + i * 56 + j, 4); if (fabsf(f - g) > most) most = fabsf(f - g);
                    d++; if (told++ < 8) SAY("program %u DIFFERS: vertex %u output %u.%c: converted %08X, in place %08X\n", h[0], i, j / 4, "xyzw"[j & 3], x[i * 56 + j], y[i * 56 + j]);
                }
                dv += d != 0; dw += d;
            }
            long nan = 0; for (uint32_t i = 0; i < n; i++) nan += (x[i * 56] & 0x7FFFFFFF) > 0x7F800000u;
            SAY("program %u: %u inputs (%s ), %u vertices, 14 outputs: %ld vertices differ (%ld values, at most %g); %ld not written, %ld without a position\n", h[0], na, fm, n, dv, dw, most, unwritten, nan);
            wrong += dv + unwritten;
        }
        static float pa[SIDE * SIDE * 4]; long c1 = 0, d1 = 0, drawn = 0; float m1 = 0;
        for (int i = 0; i < 2 && !rc; i++) {
            Draw d = { .pipe = pp[i], .set = g_s1[0], .push = push, .count = n, .vb = &vb, .attrs = i & 1 ? 0 : na, .picture = 1 };
            rc = go(&d, NULL); if (!rc && !i) memcpy(pa, g_pic.p, sizeof pa);
        }
        if (!rc) {
            compare(pa, (const float*)g_pic.p, &c1, &d1, &m1);
            for (uint32_t i = 0; i < SIDE * SIDE; i++) drawn += pa[i * 4 + 3] != -1.0f || pa[i * 4] != -1.0f;
            SAY("program %u drawn both ways: %ld pixels; %ld covered by one only, %ld with other bits (at most %g)\n", h[0], drawn, c1, d1, m1);
            bits += c1 + d1; done++;
        }
        if (!g_dead) for (int i = 0; i < 4; i++) { if (pp[i]) vkDestroyPipeline(g_d, pp[i], NULL); if (mod[i]) vkDestroyShaderModule(g_d, mod[i], NULL); }
        free(save);
    }
    if (!g_dead) vkDestroyShaderModule(g_d, fs, NULL);
    buf_free(&vb); free(file);
    if (!rc) snprintf(g_res[S_BIG], 64, wrong || bits || !done ? "FAILED: %ld vertices, %ld pixels" : "ok", wrong, bits);
    return rc;
}

/* ---- 6: the CPU writes, the GPU reads at once ---- */
static int fresh(void)
{
    static const char t[] =
        "[[vk::binding(0, 1)]] ByteAddressBuffer _gb;\n[[vk::binding(3, 1)]] RWByteAddressBuffer _rs;\n[[vk::push_constant]] cbuffer P { uint4 _ga[4]; uint4 _gx; };\nstruct O { float4 pos : SV_Position; };\n"
        "O main(uint v : SV_VertexID) { uint n; _rs.InterlockedAdd(4u, 1u, n); if (_gb.Load(_gx.x + v * 4u) != _gx.y + v) _rs.InterlockedAdd(0u, 1u, n); O o; o.pos = float4(0, 0, 0, 1); return o; }\n";
    Draw d = { .pipe = pipe_text(t, VK_PRIMITIVE_TOPOLOGY_POINT_LIST, 0), .set = g_s1[0], .count = 16384 }; int rc = 0, k = 0; memset(g_res_b.p, 0, 64);
    for (; k < 32 && !rc; k++) {            /* 16 places twice: the second time the GPU has the old bytes in its caches */
        d.push.x[0] = 0x04000000u + (uint32_t)(k & 15) * 0x90000u; d.push.x[1] = (uint32_t)k * 0x9E3779B9u + 1;
        uint32_t* w = (uint32_t*)(g_loc + d.push.x[0]);
        for (uint32_t i = 0; i < 16384; i++) w[i] = d.push.x[1] + i;
        if (g_plant == S_FRESH && k == 20) w[5] ^= 1;
        rc = go(&d, NULL);
    }
    if (d.pipe && !g_dead) vkDestroyPipeline(g_d, d.pipe, NULL);
    const uint32_t* r = (const uint32_t*)g_res_b.p;
    SAY("fresh writes: %d rounds of 64 KB, %u words read, %u stale\n", k, r[1], r[0]);
    if (!rc) snprintf(g_res[S_FRESH], 64, r[0] || r[1] < 32u * 16384u ? "FAILED: %u stale" : "ok", r[0]);
    return rc;
}

/* ---- 8: time ---- */
static int timing(void)
{
    /* 2,097,152 vertices of 32 bytes: 64 MB, all of it read; the result is used, so the reads cannot be dropped */
    static const char t[] =
        "[[vk::binding(0, 1)]] ByteAddressBuffer _gb;\n[[vk::binding(3, 1)]] RWByteAddressBuffer _rs;\n[[vk::push_constant]] cbuffer P { uint4 _ga[4]; uint4 _gx; };\nstruct O { float4 pos : SV_Position; };\n"
        "O main(uint v : SV_VertexID) { uint4 a = _gb.Load4(v * 32u); uint4 b = _gb.Load4(v * 32u + 16u); a += b; uint n;\n"
        "    if ((a.x ^ a.y ^ a.z ^ a.w) == _gx.x) _rs.InterlockedAdd(0u, 1u, n); O o; o.pos = float4(0, 0, 0, 1); return o; }\n";
    const uint32_t n = 2097152u; const VkDeviceSize bytes = (VkDeviceSize)n * 32; Buf host = { 0 }, gpu = { 0 }; int rc = -1; double us[3][3];
    for (size_t i = 0; i < bytes / 4; i++) ((uint32_t*)g_loc)[i] = (uint32_t)i * 2654435761u;
    Draw d = { .pipe = pipe_text(t, VK_PRIMITIVE_TOPOLOGY_POINT_LIST, 0), .count = n, .push = { .x = { 0x12345678u } } };
    if (d.pipe && !buf_make(&host, bytes, HOST) && !buf_make(&gpu, bytes, GPU_ONLY)) {
        memcpy(host.p, g_loc, (size_t)bytes);
        VkCommandBufferBeginInfo b = { .sType = VK_STRUCTURE_TYPE_COMMAND_BUFFER_BEGIN_INFO }; VkBufferCopy c = { 0, 0, bytes };
        VkSubmitInfo su = { .sType = VK_STRUCTURE_TYPE_SUBMIT_INFO, .commandBufferCount = 1, .pCommandBuffers = &g_cb };
        vkBeginCommandBuffer(g_cb, &b); vkCmdCopyBuffer(g_cb, host.b, gpu.b, 1, &c); vkEndCommandBuffer(g_cb); vkResetFences(g_d, 1, &g_f);
        if (vkQueueSubmit(g_q, 1, &su, g_f) || vkWaitForFences(g_d, 1, &g_f, VK_TRUE, 5000000000ull)) { g_dead = 1; return -1; }
        set_write(g_s1[1], host.b, host.b, g_ex.b, g_res_b.b); set_write(g_s1[3], gpu.b, gpu.b, g_ex.b, g_res_b.b);
        rc = 0;
        for (int k = 0; k < 3 && !rc; k++) for (int j = 0; j < 3 && !rc; j++) { d.set = g_s1[j == 0 ? 0 : j == 1 ? 1 : 3]; rc = go(&d, &us[j][k]); }
    }
    if (!rc) {
        static const char* const nm[3] = { "in place", "the driver's memory for the CPU", "the GPU's own memory" };
        for (int j = 0; j < 3; j++) SAY("time: 2,097,152 vertices of 32 bytes, %s: %.0f %.0f %.0f us\n", nm[j], us[j][0], us[j][1], us[j][2]);
        snprintf(g_res[S_TIME], 64, "ok (%.0f / %.0f / %.0f us)", us[0][2], us[1][2], us[2][2]);
    }
    if (d.pipe && !g_dead) vkDestroyPipeline(g_d, d.pipe, NULL);
    buf_free(&host); buf_free(&gpu);
    return rc;
}

#include "rsx_geo_probe2.h"

/* ---- set-up ---- */
static int device(void)
{
    uint32_t n = 1; const VkResult r = vkEnumeratePhysicalDevices(g_i, &n, &g_pd);
    if ((r != VK_SUCCESS && r != VK_INCOMPLETE) || !n) { SAY("no device\n"); return -1; }
    VkPhysicalDeviceProperties pr; vkGetPhysicalDeviceProperties(g_pd, &pr); g_tick = pr.limits.timestampPeriod;
    int host = 0, fc = 0; n = 0; vkEnumerateDeviceExtensionProperties(g_pd, NULL, &n, NULL);
    VkExtensionProperties* e = (VkExtensionProperties*)calloc(n ? n : 1, sizeof *e);
    if (e && vkEnumerateDeviceExtensionProperties(g_pd, NULL, &n, e) == VK_SUCCESS) for (uint32_t i = 0; i < n; i++) { host |= !strcmp(e[i].extensionName, "VK_EXT_external_memory_host"); fc |= !strcmp(e[i].extensionName, VK_KHR_SHADER_FLOAT_CONTROLS_EXTENSION_NAME); }
    free(e);
    VkPhysicalDeviceExternalMemoryHostPropertiesEXT hp = { .sType = VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_EXTERNAL_MEMORY_HOST_PROPERTIES_EXT };
    VkPhysicalDeviceProperties2 p2 = { .sType = VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_PROPERTIES_2, .pNext = host ? &hp : NULL }; vkGetPhysicalDeviceProperties2(g_pd, &p2);
    memset(&g_fc, 0, sizeof g_fc); g_fc.sType = VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_FLOAT_CONTROLS_PROPERTIES;
    if (fc) { VkPhysicalDeviceProperties2 p3 = { .sType = VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_PROPERTIES_2, .pNext = &g_fc }; vkGetPhysicalDeviceProperties2(g_pd, &p3); }
    VkPhysicalDeviceFeatures fe; vkGetPhysicalDeviceFeatures(g_pd, &fe);
    SAY("%s, api %u.%u.%u; storage buffer up to %u MB, push constants %u, import %s (alignment %u), writes in the vertex stage %d\n", pr.deviceName, VK_VERSION_MAJOR(pr.apiVersion), VK_VERSION_MINOR(pr.apiVersion),
        VK_VERSION_PATCH(pr.apiVersion), pr.limits.maxStorageBufferRange >> 20, pr.limits.maxPushConstantsSize, host ? "yes" : "NO", (unsigned)hp.minImportedHostPointerAlignment, fe.vertexPipelineStoresAndAtomics);
    if (!host || !fe.vertexPipelineStoresAndAtomics || pr.limits.maxStorageBufferRange < LOC) { SAY("this device cannot read geometry in place\n"); return -1; }
    VkQueueFamilyProperties q[16]; n = 16; vkGetPhysicalDeviceQueueFamilyProperties(g_pd, &n, q); g_fam = ~0u;
    for (uint32_t i = 0; i < n && g_fam == ~0u; i++) if (q[i].queueFlags & VK_QUEUE_GRAPHICS_BIT) g_fam = i;
    if (g_fam == ~0u) return -1;
    vkGetPhysicalDeviceMemoryProperties(g_pd, &g_mp);
    for (uint32_t i = 0; i < g_mp.memoryTypeCount; i++) SAY("memory type %u: flags %X, heap %u of %u MB\n", i, g_mp.memoryTypes[i].propertyFlags, g_mp.memoryTypes[i].heapIndex, (unsigned)(g_mp.memoryHeaps[g_mp.memoryTypes[i].heapIndex].size >> 20));
    const float pri = 1.0f; const char* ext[2] = { "VK_EXT_external_memory_host", VK_KHR_SHADER_FLOAT_CONTROLS_EXTENSION_NAME }; VkPhysicalDeviceFeatures on = { .vertexPipelineStoresAndAtomics = VK_TRUE };
    VkDeviceQueueCreateInfo qi = { .sType = VK_STRUCTURE_TYPE_DEVICE_QUEUE_CREATE_INFO, .queueFamilyIndex = g_fam, .queueCount = 1, .pQueuePriorities = &pri };
    VkDeviceCreateInfo di = { .sType = VK_STRUCTURE_TYPE_DEVICE_CREATE_INFO, .queueCreateInfoCount = 1, .pQueueCreateInfos = &qi, .enabledExtensionCount = fc ? 2u : 1u, .ppEnabledExtensionNames = ext, .pEnabledFeatures = &on };
    if (bad(vkCreateDevice(g_pd, &di, NULL, &g_d), "vkCreateDevice")) { g_d = 0; return -1; }
    vkGetDeviceQueue(g_d, g_fam, 0, &g_q);
    p_hostptr = (PFN_vkGetMemoryHostPointerPropertiesEXT)vkGetDeviceProcAddr(g_d, "vkGetMemoryHostPointerPropertiesEXT");
    if (!p_hostptr) return -1;
    VkDescriptorSetLayoutBinding b0 = { 0, VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER, 1, VK_SHADER_STAGE_VERTEX_BIT, NULL }, b[4];
    for (uint32_t i = 0; i < 4; i++) b[i] = (VkDescriptorSetLayoutBinding){ i, VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, 1, VK_SHADER_STAGE_VERTEX_BIT, NULL };
    VkDescriptorSetLayoutCreateInfo l0 = { .sType = VK_STRUCTURE_TYPE_DESCRIPTOR_SET_LAYOUT_CREATE_INFO, .bindingCount = 1, .pBindings = &b0 }, l1 = l0; l1.bindingCount = 4; l1.pBindings = b;
    VkPushConstantRange pc = { VK_SHADER_STAGE_VERTEX_BIT, 0, sizeof(Push) };
    VkPipelineLayoutCreateInfo pl = { .sType = VK_STRUCTURE_TYPE_PIPELINE_LAYOUT_CREATE_INFO, .setLayoutCount = 2, .pSetLayouts = g_dl, .pushConstantRangeCount = 1, .pPushConstantRanges = &pc };
    VkDescriptorPoolSize ps[2] = { { VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, 16 }, { VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER, 1 } };
    VkDescriptorPoolCreateInfo dp = { .sType = VK_STRUCTURE_TYPE_DESCRIPTOR_POOL_CREATE_INFO, .maxSets = 5, .poolSizeCount = 2, .pPoolSizes = ps };
    VkCommandPoolCreateInfo cp = { .sType = VK_STRUCTURE_TYPE_COMMAND_POOL_CREATE_INFO, .flags = VK_COMMAND_POOL_CREATE_RESET_COMMAND_BUFFER_BIT, .queueFamilyIndex = g_fam };
    VkFenceCreateInfo fi = { .sType = VK_STRUCTURE_TYPE_FENCE_CREATE_INFO };
    VkQueryPoolCreateInfo qp = { .sType = VK_STRUCTURE_TYPE_QUERY_POOL_CREATE_INFO, .queryType = VK_QUERY_TYPE_TIMESTAMP, .queryCount = 2 };
    if (bad(vkCreateDescriptorSetLayout(g_d, &l0, NULL, &g_dl[0]), "vkCreateDescriptorSetLayout") || bad(vkCreateDescriptorSetLayout(g_d, &l1, NULL, &g_dl[1]), "vkCreateDescriptorSetLayout") ||
        bad(vkCreatePipelineLayout(g_d, &pl, NULL, &g_pl), "vkCreatePipelineLayout") || bad(vkCreateDescriptorPool(g_d, &dp, NULL, &g_dp), "vkCreateDescriptorPool") ||
        bad(vkCreateCommandPool(g_d, &cp, NULL, &g_cp), "vkCreateCommandPool") || bad(vkCreateFence(g_d, &fi, NULL, &g_f), "vkCreateFence")) return -1;
    VkCommandBufferAllocateInfo ca = { .sType = VK_STRUCTURE_TYPE_COMMAND_BUFFER_ALLOCATE_INFO, .commandPool = g_cp, .level = VK_COMMAND_BUFFER_LEVEL_PRIMARY, .commandBufferCount = 1 };
    if (bad(vkAllocateCommandBuffers(g_d, &ca, &g_cb), "vkAllocateCommandBuffers")) return -1;
    if (!q[g_fam].timestampValidBits || bad(vkCreateQueryPool(g_d, &qp, NULL, &g_qp), "vkCreateQueryPool")) g_qp = 0;
    /* the target: four floats a pixel, so a picture shows any changed bit */
    VkImageCreateInfo ii = { .sType = VK_STRUCTURE_TYPE_IMAGE_CREATE_INFO, .imageType = VK_IMAGE_TYPE_2D, .format = VK_FORMAT_R32G32B32A32_SFLOAT, .extent = { SIDE, SIDE, 1 }, .mipLevels = 1, .arrayLayers = 1,
        .samples = VK_SAMPLE_COUNT_1_BIT, .tiling = VK_IMAGE_TILING_OPTIMAL, .usage = VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT | VK_IMAGE_USAGE_TRANSFER_SRC_BIT };
    if (bad(vkCreateImage(g_d, &ii, NULL, &g_img), "vkCreateImage")) return -1;
    VkMemoryRequirements mr; vkGetImageMemoryRequirements(g_d, g_img, &mr); uint32_t t = 0;
    while (t < g_mp.memoryTypeCount && !((mr.memoryTypeBits >> t & 1) && (g_mp.memoryTypes[t].propertyFlags & VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT))) t++;
    if (t == g_mp.memoryTypeCount) for (t = 0; !(mr.memoryTypeBits >> t & 1); t++) {}
    VkMemoryAllocateInfo ai = { .sType = VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_INFO, .allocationSize = mr.size, .memoryTypeIndex = t };
    if (bad(vkAllocateMemory(g_d, &ai, NULL, &g_im), "vkAllocateMemory (target)") || bad(vkBindImageMemory(g_d, g_img, g_im, 0), "vkBindImageMemory")) return -1;
    VkImageViewCreateInfo vi = { .sType = VK_STRUCTURE_TYPE_IMAGE_VIEW_CREATE_INFO, .image = g_img, .viewType = VK_IMAGE_VIEW_TYPE_2D, .format = ii.format, .subresourceRange = { VK_IMAGE_ASPECT_COLOR_BIT, 0, 1, 0, 1 } };
    VkAttachmentDescription ad = { .format = ii.format, .samples = VK_SAMPLE_COUNT_1_BIT, .loadOp = VK_ATTACHMENT_LOAD_OP_CLEAR, .storeOp = VK_ATTACHMENT_STORE_OP_STORE, .stencilLoadOp = VK_ATTACHMENT_LOAD_OP_DONT_CARE,
        .stencilStoreOp = VK_ATTACHMENT_STORE_OP_DONT_CARE, .initialLayout = VK_IMAGE_LAYOUT_UNDEFINED, .finalLayout = VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL };
    VkAttachmentReference ar = { 0, VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL }; VkSubpassDescription sd = { .pipelineBindPoint = VK_PIPELINE_BIND_POINT_GRAPHICS, .colorAttachmentCount = 1, .pColorAttachments = &ar };
    VkSubpassDependency de = { 0, VK_SUBPASS_EXTERNAL, VK_PIPELINE_STAGE_COLOR_ATTACHMENT_OUTPUT_BIT, VK_PIPELINE_STAGE_TRANSFER_BIT, VK_ACCESS_COLOR_ATTACHMENT_WRITE_BIT, VK_ACCESS_TRANSFER_READ_BIT, 0 };
    VkRenderPassCreateInfo rp = { .sType = VK_STRUCTURE_TYPE_RENDER_PASS_CREATE_INFO, .attachmentCount = 1, .pAttachments = &ad, .subpassCount = 1, .pSubpasses = &sd, .dependencyCount = 1, .pDependencies = &de };
    if (bad(vkCreateImageView(g_d, &vi, NULL, &g_iv), "vkCreateImageView") || bad(vkCreateRenderPass(g_d, &rp, NULL, &g_rp), "vkCreateRenderPass")) return -1;
    VkFramebufferCreateInfo fb = { .sType = VK_STRUCTURE_TYPE_FRAMEBUFFER_CREATE_INFO, .renderPass = g_rp, .attachmentCount = 1, .pAttachments = &g_iv, .width = SIDE, .height = SIDE, .layers = 1 };
    if (bad(vkCreateFramebuffer(g_d, &fb, NULL, &g_fb), "vkCreateFramebuffer")) return -1;
    if (buf_make(&g_ub, 16384, HOST) || buf_make(&g_res_b, 65536, HOST) || buf_make(&g_ex, (VkDeviceSize)NV * 16, HOST) || buf_make(&g_cap, (VkDeviceSize)CAP * 2, HOST) || buf_make(&g_pic, SIDE * SIDE * 16, HOST)) return -1;
    memset(g_ub.p, 0, 16384);
    VkDescriptorSetLayout sl[5] = { g_dl[0], g_dl[1], g_dl[1], g_dl[1], g_dl[1] }; VkDescriptorSet got[5];
    VkDescriptorSetAllocateInfo si = { .sType = VK_STRUCTURE_TYPE_DESCRIPTOR_SET_ALLOCATE_INFO, .descriptorPool = g_dp, .descriptorSetCount = 5, .pSetLayouts = sl };
    if (bad(vkAllocateDescriptorSets(g_d, &si, got), "vkAllocateDescriptorSets")) return -1;
    g_s0 = got[0]; memcpy(g_s1, got + 1, sizeof g_s1);
    VkDescriptorBufferInfo ui = { g_ub.b, 0, VK_WHOLE_SIZE };
    VkWriteDescriptorSet w = { .sType = VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET, .dstSet = g_s0, .descriptorCount = 1, .descriptorType = VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER, .pBufferInfo = &ui };
    vkUpdateDescriptorSets(g_d, 1, &w, 0, NULL);
    return 0;
}
static void steps(int form)
{
    if (!begin(S_MEMORY) || memory(form)) return;
    snprintf(g_res[S_MEMORY], 64, "ok (way %d)", g_form); cpu_speed("before the import", g_loc);
    if (!begin(S_IMPORT) || import_piece()) return;
    snprintf(g_res[S_IMPORT], 64, "ok"); cpu_speed("after the import", g_loc);
    set_write(g_s1[0], g_imp.b, g_imp.b, g_ex.b, g_res_b.b); set_write(g_s1[2], g_imp.b, g_imp.b, g_ex.b, g_cap.b);
    const uint32_t sw = NV * 16 * 7, at = (uint32_t)LOC - sw;       /* the far end: the largest addresses the program can name */
    if (begin(S_DECODE)) {
        const long a = decode("decode in place", g_loc, at, g_s1[0], 0, g_plant == S_DECODE); Buf own; long b = -1;
        if (!g_dead && !buf_make(&own, sw, HOST)) { set_write(g_s1[1], own.b, own.b, g_ex.b, g_res_b.b); b = decode("decode from the driver's memory", own.p, 0, g_s1[1], 0, 0); buf_free(&own); }
        if (a >= 0 && b >= 0) snprintf(g_res[S_DECODE], 64, a || b ? "FAILED: %ld and %ld differ" : "ok", a, b);
    }
    if (begin(S_INDEX)) index_lists();
    if (begin(S_BIG)) big_programs();
    if (begin(S_FRESH)) fresh();
    if (begin(S_LASTING)) {
        const int r = beside(); if (!r) memset(g_loc + LOC, 0x5A, 0x10000);
        g_loc[0] ^= 1; g_loc[LOC - 1] ^= 1;
        const long a = decode("decode after that", g_loc, at, g_s1[0], 1, g_plant == S_LASTING);
        if (a >= 0) snprintf(g_res[S_LASTING], 64, a || r ? "FAILED: %ld differ" : "ok", a);
    }
    if (begin(S_TIME)) { timing(); cpu_speed("after everything", g_loc); }
}
int rsx_geo_probe_started(void) { return !strcmp(g_res[S_DEVICE], "ok"); }   /* the device came up, so the steps ran */
void rsx_geo_probe(PFN_vkGetInstanceProcAddr gipa)
{
    const char* on = getenv("HS_GEO_PROBE"); const int form = on ? atoi(on) : 0;
    if (form <= 0) return;
    const char* e = getenv("HS_GEO_PROBE_PLANT"); g_plant = e ? atoi(e) : 0; e = getenv("HS_GEO_PROBE_CRASH"); g_crash = e ? atoi(e) : 0;
    FILE* f = fopen(run_path(), "r");
    if (f) {
        unsigned m = 0; int s = -1; if (fscanf(f, "%u %d", &m, &s) < 1) m = 0; fclose(f); g_out = m;
        if (s >= 0 && s < 32) { g_out |= 1u << s; SAY("an earlier start ended in step %s%s\n", kStep[s < SUB_C ? s : s < SUB_V ? S_ROUND_C : S_ROUND_V], s < SUB_C ? "" : ", in one of its float modes"); }
    }
    for (int i = 0; i < STEPS; i++) snprintf(g_res[i], 64, "not run");
    const double t0 = now_us(); g_spv = (uint32_t*)malloc(1u << 20);
    if (g_spv && !(g_out & 1u) && begin(S_DEVICE)) {
        PFN_vkCreateInstance mk = (PFN_vkCreateInstance)gipa(NULL, "vkCreateInstance"); int ok = 1;
        VkApplicationInfo app = { .sType = VK_STRUCTURE_TYPE_APPLICATION_INFO, .pApplicationName = "probe", .apiVersion = VK_API_VERSION_1_1 };
        VkInstanceCreateInfo ii = { .sType = VK_STRUCTURE_TYPE_INSTANCE_CREATE_INFO, .pApplicationInfo = &app };
        if (mk && !bad(mk(&ii, NULL, &g_i), "vkCreateInstance")) {
#define GET(n) if (!(n = (PFN_##n)gipa(g_i, #n))) { SAY("no " #n "\n"); ok = 0; }
            FNS(GET) G2(GET)
            if (ok && device() == 0) { snprintf(g_res[S_DEVICE], 64, "ok"); steps(form); steps2(); }
            step_end();
            if (!g_dead && (g_out >> S_CLEAN & 1)) SAY("step %s: left out, it ended the program at an earlier start\n", kStep[S_CLEAN]);
            else if (!g_dead) {
                run_file(S_CLEAN);
                if (g_d) {
                    vkDeviceWaitIdle(g_d);
                    buf_free(&g_ub); buf_free(&g_res_b); buf_free(&g_ex); buf_free(&g_cap); buf_free(&g_pic); buf_free(&g_imp);
                    if (g_fb) vkDestroyFramebuffer(g_d, g_fb, NULL);
                    if (g_rp) vkDestroyRenderPass(g_d, g_rp, NULL);
                    if (g_iv) vkDestroyImageView(g_d, g_iv, NULL);
                    if (g_img) vkDestroyImage(g_d, g_img, NULL);
                    if (g_im) vkFreeMemory(g_d, g_im, NULL);
                    if (g_qp) vkDestroyQueryPool(g_d, g_qp, NULL);
                    if (g_f) vkDestroyFence(g_d, g_f, NULL);
                    if (g_cp) vkDestroyCommandPool(g_d, g_cp, NULL);
                    parts_end();
                    if (g_dp) vkDestroyDescriptorPool(g_d, g_dp, NULL);
                    if (g_pl) vkDestroyPipelineLayout(g_d, g_pl, NULL);
                    for (int i = 0; i < 2; i++) if (g_dl[i]) vkDestroyDescriptorSetLayout(g_d, g_dl[i], NULL);
                    vkDestroyDevice(g_d, NULL);
                }
                if (vkDestroyInstance) vkDestroyInstance(g_i, NULL);
                give_back(); snprintf(g_res[S_CLEAN], 64, "ok");
            }
        }
    }
    run_file(-1); free(g_spv); g_spv = NULL;
    for (int i = S_IMPORT; i < S_CLEAN; i++) if (g_wall[i]) SAY("time of step %s: %.2f ms on the card in %ld submissions, %.0f ms on the clock\n", kStep[i], g_gpu[i] / 1000.0, g_subs[i], g_wall[i] / 1000.0);
    fprintf(stderr, "[geo-probe] RESULT in %.0f ms:", (now_us() - t0) / 1000.0);
    for (int i = 0; i < STEPS; i++) fprintf(stderr, "%s %s: %s", i ? ";" : "", kStep[i], g_res[i]);
    fprintf(stderr, "\n"); fflush(stderr);
}
