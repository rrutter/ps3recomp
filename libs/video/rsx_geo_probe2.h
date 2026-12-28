/* rsx_geo_probe.c, second part: what soldiers, animation and cloth on the graphics card would need. Same rules as the first part.
 *   9 instanced draws   bones in a table on the card, read by the instance's number: a plain skinning program against the CPU, then the
 *                       game's skinned programs, one instanced draw against one draw a soldier; vertices, pixels and time
 *  10 rounding, compute 24 operations in 5 float modes over 4,194,304 inputs against the CPU's bits
 *  11 rounding, vertex  the same in the vertex stage
 *  12 small buffers     a compute program on buffers of its own and on the imported piece, both ways, with guard words; there and back
 *  13 bones on the card a compute program walks 600 skeletons, an instanced draw of the same submission reads them
 *  14 decode cost       the game's programs, 1,048,560 vertices: converted inputs against inputs read in place, card time
 * Nothing here maps or imports memory: 12 uses the piece of steps 1 and 2 (250 MB of the probe's own), the rest the driver's buffers. */
#pragma STDC FP_CONTRACT OFF
#include <math.h>
#include <immintrin.h>
#if defined(_MSC_VER) && defined(__clang__)     /* its immintrin.h leaves these out unless the whole file is built for them */
#include <smmintrin.h>
#include <fmaintrin.h>
#include <f16cintrin.h>
#endif
#define G2(X) X(vkCreateComputePipelines) X(vkCmdDispatch) X(vkCmdFillBuffer)
#ifndef VK_KHR_SHADER_FLOAT_CONTROLS_EXTENSION_NAME
#define VK_KHR_SHADER_FLOAT_CONTROLS_EXTENSION_NAME "VK_KHR_shader_float_controls"
#endif
G2(DECL)
#define MEN   600u                          /* soldiers of a 5-1 frame */
#define BONES 32u
#define SLOT  8448u                         /* a program's constants, 8,240 bytes, at the 256 a dynamic offset needs */
#define BATCH 262144u
static VkDescriptorSetLayout g_dl2, g_dlu; static VkPipelineLayout g_pl2, g_plg; static VkDescriptorPool g_dp2;
static VkDescriptorSet g_n[8], g_u, g_t[3];  /* new layout; dynamic constants; the first part's four buffers again */

/* ---- one submission ---- */
static int sub_begin(void)
{
    if (g_dead) return -1;
    VkCommandBufferBeginInfo b = { .sType = VK_STRUCTURE_TYPE_COMMAND_BUFFER_BEGIN_INFO, .flags = VK_COMMAND_BUFFER_USAGE_ONE_TIME_SUBMIT_BIT };
    if (bad(vkBeginCommandBuffer(g_cb, &b), "vkBeginCommandBuffer")) return -1;
    if (g_qp) { vkCmdResetQueryPool(g_cb, g_qp, 0, 2); vkCmdWriteTimestamp(g_cb, VK_PIPELINE_STAGE_TOP_OF_PIPE_BIT, g_qp, 0); }
    return 0;
}
static void sub_barrier(VkPipelineStageFlags from, VkPipelineStageFlags to, VkAccessFlags read)
{
    VkMemoryBarrier mb = { .sType = VK_STRUCTURE_TYPE_MEMORY_BARRIER, .srcAccessMask = (from & ~VK_PIPELINE_STAGE_TRANSFER_BIT ? VK_ACCESS_SHADER_WRITE_BIT : 0) | (from & VK_PIPELINE_STAGE_TRANSFER_BIT ? VK_ACCESS_TRANSFER_WRITE_BIT : 0), .dstAccessMask = read };
    vkCmdPipelineBarrier(g_cb, from, to, 0, 1, &mb, 0, NULL, 0, NULL);
}
static int sub_end(double* us)
{
    sub_barrier(VK_PIPELINE_STAGE_VERTEX_SHADER_BIT | VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT | VK_PIPELINE_STAGE_TRANSFER_BIT, VK_PIPELINE_STAGE_HOST_BIT, VK_ACCESS_HOST_READ_BIT);
    if (g_qp) vkCmdWriteTimestamp(g_cb, VK_PIPELINE_STAGE_BOTTOM_OF_PIPE_BIT, g_qp, 1);
    if (bad(vkEndCommandBuffer(g_cb), "vkEndCommandBuffer")) return -1;
    VkSubmitInfo su = { .sType = VK_STRUCTURE_TYPE_SUBMIT_INFO, .commandBufferCount = 1, .pCommandBuffers = &g_cb };
    vkResetFences(g_d, 1, &g_f);
    if (bad(vkQueueSubmit(g_q, 1, &su, g_f), "vkQueueSubmit")) { g_dead = 1; return -1; }
    if (bad(vkWaitForFences(g_d, 1, &g_f, VK_TRUE, 5000000000ull), "waiting for the GPU (5 s)")) { g_dead = 1; return -1; }
    const double t = gpu_note(); if (us) *us = t;
    return 0;
}
static void pass_begin(void)
{
    VkClearValue cv = { .color = { .float32 = { -1, -1, -1, -1 } } };
    VkRenderPassBeginInfo rb = { .sType = VK_STRUCTURE_TYPE_RENDER_PASS_BEGIN_INFO, .renderPass = g_rp, .framebuffer = g_fb, .renderArea = { { 0, 0 }, { SIDE, SIDE } }, .clearValueCount = 1, .pClearValues = &cv };
    vkCmdBeginRenderPass(g_cb, &rb, VK_SUBPASS_CONTENTS_INLINE);
}
static void use(VkPipelineBindPoint bp, VkPipeline p, VkDescriptorSet s, const Push* c)
{
    vkCmdBindPipeline(g_cb, bp, p); vkCmdBindDescriptorSets(g_cb, bp, g_pl2, 0, 1, &s, 0, NULL);
    vkCmdPushConstants(g_cb, g_pl2, VK_SHADER_STAGE_VERTEX_BIT | VK_SHADER_STAGE_COMPUTE_BIT, 0, sizeof *c, c);
}
static int run_cs(VkPipeline p, VkDescriptorSet s, const Push* c, uint32_t groups, double* us)
{
    if (!p || sub_begin()) return -1;
    use(VK_PIPELINE_BIND_POINT_COMPUTE, p, s, c); vkCmdDispatch(g_cb, groups, 1, 1);
    return sub_end(us);
}
static int run_vs(VkPipeline p, VkDescriptorSet s, const Push* c, uint32_t count, uint32_t inst, double* us)
{
    if (!p || sub_begin()) return -1;
    pass_begin(); use(VK_PIPELINE_BIND_POINT_GRAPHICS, p, s, c); vkCmdDraw(g_cb, count, inst, 0, 0); vkCmdEndRenderPass(g_cb);
    return sub_end(us);
}
static int copy_buf(const Buf* from, const Buf* to, VkDeviceSize n)
{
    if (sub_begin()) return -1;
    VkBufferCopy c = { 0, 0, n }; vkCmdCopyBuffer(g_cb, from->b, to->b, 1, &c);
    return sub_end(NULL);
}

/* ---- programs with a float mode ---- */
enum { M_ASIS, M_NEAR_KEEP, M_NEAR_FLUSH, M_ZERO_KEEP, M_ZERO_FLUSH, MODES };
static const char* const kMode[MODES] = { "as the driver has it", "nearest, small kept", "nearest, small to zero", "toward zero, small kept", "toward zero, small to zero" };
static int small_there(int m) { return m == M_NEAR_KEEP || m == M_ZERO_KEEP ? g_fc.shaderDenormPreserveFloat32 : g_fc.shaderDenormFlushToZeroFloat32; }
static int mode_there(int m)
{
    if (m == M_ASIS) return 1;
    if (!(m <= M_NEAR_FLUSH ? g_fc.shaderRoundingModeRTEFloat32 : g_fc.shaderRoundingModeRTZFloat32)) return 0;
    return small_there(m) || m == M_NEAR_FLUSH || m == M_ZERO_FLUSH;    /* without it: the rounding alone, small numbers as the driver has them */
}
/* SPV_KHR_float_controls put into a translated program: capabilities, the extension's name, the entry point's modes */
static VkShaderModule module_mode(const char* text, int stage, int m)
{
    static char log[2048]; g_words = 0;
    if (rsx_hlsl_to_spirv(text, stage, g_spv, 262144u, &g_words, log, sizeof log) || !g_words) { SAY("a program did not translate: %s\n", log); return 0; }
    uint32_t* o = (uint32_t*)malloc((size_t)(g_words + 64) * 4); if (!o) return 0;
    uint32_t n = 5, i = 5, entry = 0; int caps = 0; memcpy(o, g_spv, 20);
    const int near_ = m == M_NEAR_KEEP || m == M_NEAR_FLUSH, keep = m == M_NEAR_KEEP || m == M_ZERO_KEEP;
    while (i < g_words) {
        const uint32_t w = g_spv[i], op = w & 0xFFFF, len = w >> 16; if (!len || i + len > g_words) { free(o); return 0; }
        if (m && op != 17 && !caps) {       /* after the capabilities */
            const uint32_t c[3] = { near_ ? 4467u : 4468u, 4466u, keep ? 4464u : 4465u };
            for (int k = 0; k < 3; k++) if (k == 0 || (k == 1 ? g_fc.shaderSignedZeroInfNanPreserveFloat32 : (VkBool32)small_there(m))) { o[n++] = 2u << 16 | 17u; o[n++] = c[k]; }
            static const char name[24] = "SPV_KHR_float_controls"; o[n++] = 7u << 16 | 10u; memcpy(o + n, name, 24); n += 6; caps = 1;
        }
        if (op == 15) entry = g_spv[i + 2];
        else if (entry && m) {              /* after the entry point */
            const uint32_t c[3] = { near_ ? 4462u : 4463u, 4461u, keep ? 4459u : 4460u };
            for (int k = 0; k < 3; k++) if (k == 0 || (k == 1 ? g_fc.shaderSignedZeroInfNanPreserveFloat32 : (VkBool32)small_there(m))) { o[n++] = 4u << 16 | 16u; o[n++] = entry; o[n++] = c[k]; o[n++] = 32; }
            entry = 0;
        }
        memcpy(o + n, g_spv + i, (size_t)len * 4); n += len; i += len;
    }
    const char* dump = getenv("HS_GEO_PROBE_SPV"); if (dump && m) { char f[512]; snprintf(f, sizeof f, "%s-%d-%d.spv", dump, stage, m); FILE* h = fopen(f, "wb"); if (h) { fwrite(o, 4, n, h); fclose(h); } }
    VkShaderModuleCreateInfo ci = { .sType = VK_STRUCTURE_TYPE_SHADER_MODULE_CREATE_INFO, .codeSize = (size_t)n * 4u, .pCode = o };
    VkShaderModule r = 0; if (bad(vkCreateShaderModule(g_d, &ci, NULL, &r), "vkCreateShaderModule")) r = 0;
    free(o); return r;
}
static VkPipeline pipe_cs(const char* text, int m)
{
    VkShaderModule mo = module_mode(text, RSX_SHADER_STAGE_COMPUTE, m); if (!mo) return 0;
    VkComputePipelineCreateInfo ci = { .sType = VK_STRUCTURE_TYPE_COMPUTE_PIPELINE_CREATE_INFO, .layout = g_pl2,
        .stage = { .sType = VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO, .stage = VK_SHADER_STAGE_COMPUTE_BIT, .module = mo, .pName = "main" } };
    VkPipeline p = 0; if (bad(vkCreateComputePipelines(g_d, 0, 1, &ci, NULL, &p), "vkCreateComputePipelines")) p = 0;
    vkDestroyShaderModule(g_d, mo, NULL); return p;
}
static VkPipeline pipe_in(VkPipelineLayout l, VkShaderModule vs, VkShaderModule fs, VkPrimitiveTopology t, uint32_t attrs)
{
    const VkPipelineLayout was = g_pl; g_pl = l; VkPipeline p = pipe_of(vs, fs, t, 0, attrs); g_pl = was; return p;
}
static VkPipeline pipe_vs(const char* text, int m)
{
    VkShaderModule mo = module_mode(text, RSX_SHADER_STAGE_VERTEX, m); VkPipeline p = pipe_in(g_pl2, mo, 0, VK_PRIMITIVE_TOPOLOGY_POINT_LIST, 0);
    if (mo) vkDestroyShaderModule(g_d, mo, NULL);
    return p;
}
static void pipe_end(VkPipeline p) { if (p && !g_dead) vkDestroyPipeline(g_d, p, NULL); }
static int parts(void)                      /* the second part's own layouts and sets */
{
    if (g_dl2) return g_n[0] ? 0 : -1;
    const VkShaderStageFlags both = VK_SHADER_STAGE_VERTEX_BIT | VK_SHADER_STAGE_COMPUTE_BIT; VkDescriptorSetLayoutBinding b[4];
    for (uint32_t i = 0; i < 4; i++) b[i] = (VkDescriptorSetLayoutBinding){ i, VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, 1, both, NULL };
    VkDescriptorSetLayoutBinding u = { 0, VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER_DYNAMIC, 1, VK_SHADER_STAGE_VERTEX_BIT, NULL };
    VkDescriptorSetLayoutCreateInfo l = { .sType = VK_STRUCTURE_TYPE_DESCRIPTOR_SET_LAYOUT_CREATE_INFO, .bindingCount = 4, .pBindings = b }, lu = l; lu.bindingCount = 1; lu.pBindings = &u;
    if (bad(vkCreateDescriptorSetLayout(g_d, &l, NULL, &g_dl2), "vkCreateDescriptorSetLayout") || bad(vkCreateDescriptorSetLayout(g_d, &lu, NULL, &g_dlu), "vkCreateDescriptorSetLayout")) return -1;
    VkPushConstantRange pc = { both, 0, sizeof(Push) }, pv = { VK_SHADER_STAGE_VERTEX_BIT, 0, sizeof(Push) }; const VkDescriptorSetLayout two[2] = { g_dlu, g_dl[1] };
    VkPipelineLayoutCreateInfo pl = { .sType = VK_STRUCTURE_TYPE_PIPELINE_LAYOUT_CREATE_INFO, .setLayoutCount = 1, .pSetLayouts = &g_dl2, .pushConstantRangeCount = 1, .pPushConstantRanges = &pc }, pg = pl;
    pg.setLayoutCount = 2; pg.pSetLayouts = two; pg.pPushConstantRanges = &pv;
    VkDescriptorPoolSize ps[2] = { { VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, 4 * 11 }, { VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER_DYNAMIC, 1 } };
    VkDescriptorPoolCreateInfo dp = { .sType = VK_STRUCTURE_TYPE_DESCRIPTOR_POOL_CREATE_INFO, .maxSets = 12, .poolSizeCount = 2, .pPoolSizes = ps };
    if (bad(vkCreatePipelineLayout(g_d, &pl, NULL, &g_pl2), "vkCreatePipelineLayout") || bad(vkCreatePipelineLayout(g_d, &pg, NULL, &g_plg), "vkCreatePipelineLayout") ||
        bad(vkCreateDescriptorPool(g_d, &dp, NULL, &g_dp2), "vkCreateDescriptorPool")) return -1;
    VkDescriptorSetLayout sl[12]; VkDescriptorSet got[12];
    for (int i = 0; i < 12; i++) sl[i] = i < 8 ? g_dl2 : i == 8 ? g_dlu : g_dl[1];
    VkDescriptorSetAllocateInfo si = { .sType = VK_STRUCTURE_TYPE_DESCRIPTOR_SET_ALLOCATE_INFO, .descriptorPool = g_dp2, .descriptorSetCount = 12, .pSetLayouts = sl };
    if (bad(vkAllocateDescriptorSets(g_d, &si, got), "vkAllocateDescriptorSets")) return -1;
    memcpy(g_n, got, sizeof g_n); g_u = got[8]; memcpy(g_t, got + 9, sizeof g_t);
    return 0;
}
static void parts_end(void)
{
    if (g_dp2) vkDestroyDescriptorPool(g_d, g_dp2, NULL);
    if (g_pl2) vkDestroyPipelineLayout(g_d, g_pl2, NULL);
    if (g_plg) vkDestroyPipelineLayout(g_d, g_plg, NULL);
    if (g_dl2) vkDestroyDescriptorSetLayout(g_d, g_dl2, NULL);
    if (g_dlu) vkDestroyDescriptorSetLayout(g_d, g_dlu, NULL);
}
static float rndf(float lo, float hi) { return lo + (hi - lo) * (float)(rnd() >> 8) / 16777216.f; }

/* ---- 9 and 13: soldiers ---- */
#define SKV 100u                            /* vertices of the plain soldier */
/* 0: vertices, 64 bytes: place, four bone numbers; normal; weights. 1: the table, 3 rows a bone. 2: results, 32 bytes a vertex */
static const char kSkin[] =
    "[[vk::binding(0, 0)]] ByteAddressBuffer _in;\n[[vk::binding(1, 0)]] ByteAddressBuffer _tab;\n[[vk::binding(2, 0)]] RWByteAddressBuffer _out;\n[[vk::push_constant]] cbuffer P { uint4 _ga[4]; uint4 _gx; };\n"
    "struct O { float4 pos : SV_Position; };\n"
    "float4 row(uint i, uint b, uint r) { return asfloat(_tab.Load4(_gx.x + (i * 96u + b * 3u + r) * 16u)); }\n"
    "O main(uint v : SV_VertexID, uint i : SV_InstanceID) {\n"
    "    uint4 a = _in.Load4(v * 64u); float4 n = asfloat(_in.Load4(v * 64u + 16u)); float4 w = asfloat(_in.Load4(v * 64u + 32u)); float3 p = asfloat(a.xyz);\n"
    "    uint4 b = uint4(a.w & 255u, (a.w >> 8) & 255u, (a.w >> 16) & 255u, a.w >> 24); float q[3]; float m[3];\n"
    "    for (uint r = 0u; r < 3u; r++) {\n"
    "        precise float4 t = ((w.x * row(i, b.x, r) + w.y * row(i, b.y, r)) + w.z * row(i, b.z, r)) + w.w * row(i, b.w, r);\n"
    "        precise float x = ((t.x * p.x + t.y * p.y) + t.z * p.z) + t.w; precise float y = (t.x * n.x + t.y * n.y) + t.z * n.z; q[r] = x; m[r] = y; }\n"
    "    uint o = (i * 100u + v) * 32u; _out.Store4(o, uint4(asuint(q[0]), asuint(q[1]), asuint(q[2]), i)); _out.Store4(o + 16u, uint4(asuint(m[0]), asuint(m[1]), asuint(m[2]), v));\n"
    "    O z; z.pos = float4(0, 0, 0, 1); return z; }\n";
typedef struct { float p[3]; uint32_t b; float n[4], w[4], pad[4]; } SkV;
static void skin_vertices(SkV* s)
{
    for (uint32_t v = 0; v < SKV; v++) {
        for (int k = 0; k < 3; k++) { s[v].p[k] = rndf(-1, 1); s[v].n[k] = rndf(-1, 1); }
        s[v].n[3] = 0; s[v].b = (rnd() & 31) | (rnd() & 31) << 8 | (rnd() & 31) << 16 | (rnd() & 31) << 24;
        const float a = rndf(0.1f, 1), b = rndf(0, 1 - a), c = rndf(0, 1 - a - b); s[v].w[0] = a; s[v].w[1] = b; s[v].w[2] = c; s[v].w[3] = 1 - a - b - c; memset(s[v].pad, 0, 16);
    }
}
static void NOINL skin_cpu(const SkV* s, const float* tab, uint32_t* out)
{
    for (uint32_t i = 0; i < MEN; i++) for (uint32_t v = 0; v < SKV; v++, out += 8) {
        const SkV* z = s + v; const float* m = tab + (size_t)i * BONES * 12;
        for (uint32_t r = 0; r < 3; r++) {
            float t[4];
            for (int k = 0; k < 4; k++) {
                float e = z->w[0] * m[(z->b & 255) * 12 + r * 4 + k], f = z->w[1] * m[(z->b >> 8 & 255) * 12 + r * 4 + k]; e = e + f;
                f = z->w[2] * m[(z->b >> 16 & 255) * 12 + r * 4 + k]; e = e + f; f = z->w[3] * m[(z->b >> 24) * 12 + r * 4 + k]; t[k] = e + f;
            }
            float x = t[0] * z->p[0], y = t[1] * z->p[1]; x = x + y; y = t[2] * z->p[2]; x = x + y; x = x + t[3];
            float n = t[0] * z->n[0], o = t[1] * z->n[1]; n = n + o; o = t[2] * z->n[2]; n = n + o;
            memcpy(out + r, &x, 4); memcpy(out + 4 + r, &n, 4);
        }
        out[3] = i; out[7] = v;
    }
}
static long skin_check(const char* name, const uint32_t* want, const uint32_t* got)
{
    long wrong = 0, words = 0;
    for (uint32_t k = 0; k < MEN * SKV; k++) {
        int d = 0; for (int j = 0; j < 8; j++) d += want[k * 8 + j] != got[k * 8 + j];
        if (d && wrong < 4) SAY("%s DIFFERS: soldier %u vertex %u: card %08X %08X %08X, CPU %08X %08X %08X (it saw soldier %u)\n", name, k / SKV, k % SKV, got[k * 8], got[k * 8 + 1], got[k * 8 + 2], want[k * 8], want[k * 8 + 1], want[k * 8 + 2], got[k * 8 + 3]);
        wrong += d != 0; words += d;
    }
    SAY("%s: %u soldiers, %u vertices in one draw, %ld differ (%ld words)\n", name, MEN, MEN * SKV, wrong, words);
    return wrong;
}
/* the game's programs out of hs-geoprobe.bin */
typedef struct { uint32_t id, na, slot[16], n, cbytes, tn; char* text; const char* c; const float* v; } Prog;
static const char* prog_next(const char* p, const char* end, Prog* g)
{
    uint32_t h[21]; if (p + sizeof h > end) return NULL;
    memcpy(h, p, sizeof h); p += sizeof h; g->id = h[0]; g->na = h[1]; memcpy(g->slot, h + 2, 64); g->n = h[18]; g->cbytes = h[19]; g->tn = h[20];
    if (g->na > 16 || g->n > NV || g->cbytes > SLOT || g->tn > (size_t)(end - p)) return NULL;
    g->text = (char*)malloc(g->tn + 1); memcpy(g->text, p, g->tn); g->text[g->tn] = 0;
    g->c = p + g->tn; g->v = (const float*)(g->c + g->cbytes); p = (const char*)g->v + (size_t)g->n * g->na * 16;
    if (p > end) { free(g->text); return NULL; }
    return p;
}
static const char kProgHead[] = "VSOutput main(VSInput input) {\n";
/* the constants by name become reads of the table: vp_c[x] -> _vc(x), but not where they are declared */
static void to_table(const char* s, char* o, size_t cap)
{
    size_t n = 0; int depth = 0, open[64], opens = 0; const char* const from = s;
    for (; *s && n + 8 < cap; s++) {
        if (!strncmp(s, "vp_c[", 5) && !(s - from >= 7 && !strncmp(s - 7, "float4 ", 7)) && opens < 64) { memcpy(o + n, "_vc(", 4); n += 4; s += 4; open[opens++] = depth++; continue; }
        if (*s == '[') depth++;
        if (*s == ']') { depth--; if (opens && open[opens - 1] == depth) { opens--; o[n++] = ')'; continue; } }
        o[n++] = *s;
    }
    o[n] = 0;
}
static const char kTable[] =
    "[[vk::binding(2, 1)]] ByteAddressBuffer _tab;\nstatic uint _slot;\nfloat4 _vc(uint i) { return asfloat(_tab.Load4(_slot + i * 16u)); }\n";
static const char kKeep[] = "    { uint4 s = asuint(o.pos) ^ asuint(o.t0) ^ asuint(o.t1) ^ asuint(o.t2) ^ asuint(o.t3) ^ asuint(o.col0); uint n; if ((s.x ^ s.y ^ s.z ^ s.w) == _gx.y) _rs.InterlockedAdd(0u, 1u, n); }\n";
/* which: 0 one draw a soldier, constants bound; 1 instanced, constants from the table. how: 0 plain (for a picture), 1 outputs noted, 2 only used (for time).
 * push x: where outputs go; y: a number that never comes; z: vertices a soldier; w: the first soldier */
static VkShaderModule prog_module(const Prog* g, int which, int how)
{
    static char body[262144], t[393216]; const char* m = strstr(g->text, kProgHead); if (!m) return 0;
    const int pre = (int)(m - g->text); m += sizeof kProgHead - 1;
    if (which) { to_table(m, body, sizeof body); m = body; }
    snprintf(t, sizeof t, "%.*s%s[[vk::binding(3, 1)]] RWByteAddressBuffer _rs;\n%s%sVSOutput _prog(VSInput input) {\n%s\n"
             "VSOutput main(VSInput input, uint _vi : SV_VertexID, uint _ii : SV_InstanceID) {\n    uint _man = _gx.w%s;\n%s    VSOutput o = _prog(input);\n%s    return o; }\n",
             pre, g->text, kInpHelpers, how == 1 ? kCapture : "", which ? kTable : "", m, which ? " + _ii" : "", which ? "    _slot = _man * 8448u;\n" : "",
             how == 1 ? "    _cap(_man * _gx.z + _vi, o);\n" : how == 2 ? kKeep : "");
    return module(t, RSX_SHADER_STAGE_VERTEX);
}
typedef struct { VkPipeline p; int which; uint32_t men, run, nv; const Buf* vb; uint32_t na; Push push; VkDescriptorSet set; int picture; uint32_t first; } Army;
static int army(const Army* a, double* us, double* rec)
{
    if (!a->p || sub_begin()) return -1;
    const double t = now_us();
    pass_begin(); vkCmdBindPipeline(g_cb, VK_PIPELINE_BIND_POINT_GRAPHICS, a->p);
    for (uint32_t i = 0; i < a->na; i++) { const VkDeviceSize o = (VkDeviceSize)i * NV * 16u; vkCmdBindVertexBuffers(g_cb, i, 1, &a->vb->b, &o); }
    Push c = a->push; c.x[2] = a->nv; const VkDescriptorSet s[2] = { g_u, a->set };
    for (uint32_t k = 0; k < a->men; k += a->run) {
        const uint32_t dyn = a->which ? 0 : k * SLOT, n = a->men - k < a->run ? a->men - k : a->run;
        if (!a->which || !k) vkCmdBindDescriptorSets(g_cb, VK_PIPELINE_BIND_POINT_GRAPHICS, g_plg, 0, 2, s, 1, &dyn);
        c.x[3] = k; vkCmdPushConstants(g_cb, g_plg, VK_SHADER_STAGE_VERTEX_BIT, 0, sizeof c, &c);
        vkCmdDraw(g_cb, a->nv, n, 0, a->first);
    }
    vkCmdEndRenderPass(g_cb); if (rec) *rec = now_us() - t;
    if (a->picture) {
        VkBufferImageCopy ic = { .imageSubresource = { VK_IMAGE_ASPECT_COLOR_BIT, 0, 0, 1 }, .imageExtent = { SIDE, SIDE, 1 } };
        vkCmdCopyImageToBuffer(g_cb, g_img, VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL, g_pic.b, 1, &ic);
    }
    return sub_end(us);
}
static char* prog_file(size_t* len)
{
    const char* path = getenv("HS_GEO_PROBE_FILE"); if (!path || !*path) path = "hs-geoprobe.bin";
    char* f = slurp(path, len); if (f && (*len < 8 || memcmp(f, "HSGP", 4))) { free(f); f = NULL; }
    if (!f) SAY("no input file %s\n", path);
    return f;
}
static int soldiers(void)
{
    Buf vb = { 0 }, own = { 0 }, card = { 0 }, res = { 0 }, ub = { 0 }, ubc = { 0 }; int rc = -1; long wrong = 0; int real = 0;
    const size_t tn = (size_t)MEN * BONES * 48; uint32_t* want = (uint32_t*)malloc((size_t)MEN * SKV * 32); VkPipeline p = 0; char* file = NULL;
    if (!want || parts() || buf_make(&vb, (VkDeviceSize)NV * 16 * 16, HOST) || buf_make(&own, tn, HOST) || buf_make(&card, tn, GPU_ONLY) || buf_make(&res, (VkDeviceSize)MEN * SKV * 32, HOST) ||
        buf_make(&ub, (VkDeviceSize)MEN * SLOT, HOST) || buf_make(&ubc, (VkDeviceSize)MEN * SLOT, GPU_ONLY)) goto out;
    /* a plain soldier against the CPU, the table in three kinds of memory */
    float* tab = (float*)own.p; for (size_t i = 0; i < tn / 4; i++) tab[i] = (i & 3) == 3 ? rndf(-50, 50) : rndf(-1, 1);
    skin_vertices((SkV*)vb.p); skin_cpu((SkV*)vb.p, tab, want); if (g_plant == S_SOLDIERS) want[8 * 12345] ^= 1;
    const uint32_t at = 0x02000000u; p = pipe_vs(kSkin, 0); if (!p || copy_buf(&own, &card, tn)) goto out;
    for (int k = 0; k < 3; k++) {
        static const char* const nm[3] = { "instanced, table in the driver's memory for the CPU", "instanced, table on the card", "instanced, table in the imported piece" };
        if (k == 2) { if (!g_imp.b) { SAY("%s: not run, no imported piece\n", nm[k]); break; } memcpy(g_loc + at, tab, tn); }
        set_write(g_n[k], vb.b, k == 0 ? own.b : k == 1 ? card.b : g_imp.b, res.b, g_res_b.b);
        Push c = { .x = { k == 2 ? at : 0 } }; double us; memset(res.p, 0xCD, (size_t)res.n);
        if (run_vs(p, g_n[k], &c, SKV, MEN, &us)) goto out;
        wrong += skin_check(nm[k], want, (const uint32_t*)res.p); SAY("%s: %.0f us on the card\n", nm[k], us);
    }
    /* the game's skinned programs */
    size_t len = 0; file = prog_file(&len); if (!file) { rc = 0; goto done; }
    const char* q = file + 8; uint32_t np; memcpy(&np, file + 4, 4); Prog g;
    set_write(g_t[0], g_ex.b, g_ex.b, ub.b, g_cap.b); set_write(g_t[1], g_ex.b, g_ex.b, ub.b, g_res_b.b); set_write(g_t[2], g_ex.b, g_ex.b, ubc.b, g_res_b.b);
    VkDescriptorBufferInfo ui = { ub.b, 0, SLOT };
    VkWriteDescriptorSet w = { .sType = VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET, .dstSet = g_u, .descriptorCount = 1, .descriptorType = VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER_DYNAMIC, .pBufferInfo = &ui };
    vkUpdateDescriptorSets(g_d, 1, &w, 0, NULL);
    for (uint32_t k = 0; k < np && (q = prog_next(q, file + len, &g)) != NULL; k++) {
        if (!strstr(g.text, "vp_c[(")) { free(g.text); continue; }              /* no bones in it */
        const uint32_t nv = 1200, few = NV / nv; int bad_ = 0;
        for (uint32_t m = 0; m < MEN; m++) {        /* each soldier: the recorded constants, rows 256 and up moved a little */
            float* c = (float*)(ub.p + (size_t)m * SLOT); memset(c, 0, SLOT); memcpy(c, g.c, g.cbytes);
            for (int r = 256; r < 512; r++) c[r * 4 + 3] += 0.0625f * (float)m;
        }
        for (uint32_t a = 0; a < g.na; a++) for (uint32_t i = 0; i < nv; i++) memcpy(vb.p + ((size_t)a * NV + i) * 16, g.v + ((size_t)i * g.na + a) * 4, 16);
        if (copy_buf(&ub, &ubc, ub.n)) { free(g.text); goto out; }
        VkShaderModule mo[6], fs = module(kOutPix, RSX_SHADER_STAGE_FRAGMENT); VkPipeline pp[6];
        for (int i = 0; i < 6; i++) { mo[i] = prog_module(&g, i & 1, i >> 1); pp[i] = pipe_in(g_plg, mo[i], i < 2 ? fs : 0, i < 2 ? VK_PRIMITIVE_TOPOLOGY_TRIANGLE_LIST : VK_PRIMITIVE_TOPOLOGY_POINT_LIST, g.na); bad_ |= !pp[i]; }
        if (g_plant == S_SOLDIERS && !real) ((uint32_t*)(ub.p + 5 * SLOT))[260 * 4 + 1] ^= 1u << 12;     /* the card's copy keeps the right one */
        set_write(g_t[0], g_ex.b, g_ex.b, g_plant == S_SOLDIERS ? ubc.b : ub.b, g_cap.b);
        memset(g_cap.p, 0xCD, (size_t)g_cap.n);
        for (int i = 0; i < 2 && !bad_; i++) {
            Army a = { .p = pp[2 + i], .which = i, .men = few, .run = i ? few : 1, .nv = nv, .vb = &vb, .na = g.na, .set = g_t[0], .push = { .x = { (uint32_t)i * CAP } } };
            bad_ |= army(&a, NULL, NULL) != 0;
        }
        if (!bad_) {
            const uint32_t *x = (const uint32_t*)g_cap.p, *y = x + CAP / 4; long dv = 0, un = 0; int told = 0;
            for (uint32_t i = 0; i < few * nv; i++) {
                un += x[i * 56] == 0xCDCDCDCDu || y[i * 56] == 0xCDCDCDCDu;
                if (memcmp(x + i * 56, y + i * 56, 224)) { dv++; if (told++ < 3) SAY("program %u DIFFERS: soldier %u vertex %u: alone %08X %08X, instanced %08X %08X\n", g.id, i / nv, i % nv, x[i * 56], x[i * 56 + 1], y[i * 56], y[i * 56 + 1]); }
            }
            SAY("program %u: %u soldiers of %u vertices, 14 outputs, one draw each against one instanced draw: %ld vertices differ, %ld not written\n", g.id, few, nv, dv, un);
            wrong += dv + un;
            /* does the instance's number count from the draw's first instance? */
            memset(g_cap.p, 0xCD, (size_t)g_cap.n);
            Army a = { .p = pp[3], .which = 1, .men = 1, .run = 1, .nv = nv, .vb = &vb, .na = g.na, .set = g_t[0], .first = 7 }; bad_ |= army(&a, NULL, NULL) != 0;
            if (!bad_) SAY("program %u: first instance 7: the program sees %s\n", g.id, x[7 * nv * 56] != 0xCDCDCDCDu ? "7, as Vulkan says" : x[0] != 0xCDCDCDCDu ? "0 (it does not count: pass it in the push constants)" : "something else");
        }
        static float pa[SIDE * SIDE * 4];
        for (int i = 0; i < 2 && !bad_; i++) {
            Army a = { .p = pp[i], .which = i, .men = few, .run = i ? few : 1, .nv = nv, .vb = &vb, .na = g.na, .set = g_plant == S_SOLDIERS ? g_t[2] : g_t[1], .picture = 1 };
            bad_ |= army(&a, NULL, NULL) != 0; if (!i) memcpy(pa, g_pic.p, sizeof pa);
        }
        if (!bad_) {
            long c1, d1, drawn = 0; float m1; compare(pa, (const float*)g_pic.p, &c1, &d1, &m1);
            for (uint32_t i = 0; i < SIDE * SIDE; i++) drawn += pa[i * 4 + 3] != -1.0f || pa[i * 4] != -1.0f;
            SAY("program %u drawn both ways: %ld pixels, %ld covered by one only, %ld with other bits\n", g.id, drawn, c1, d1); wrong += c1 + d1;
        }
        for (int i = 0; i < 5 && !bad_; i++) {
            static const char* const nm[5] = { "one draw a soldier, constants bound", "runs of 4, table for the CPU", "runs of 16, table for the CPU", "one draw, table for the CPU", "one draw, table on the card" };
            double best = 1e9, rec = 1e9;
            for (int r = 0; r < 4 && !bad_; r++) {
                Army a = { .p = pp[4 + (i > 0)], .which = i > 0, .men = MEN, .run = i == 0 ? 1 : i == 1 ? 4 : i == 2 ? 16 : MEN, .nv = nv, .vb = &vb, .na = g.na, .set = g_t[i == 4 ? 2 : 1], .push = { .x = { 0, 0x12345678u } } };
                double us, re; bad_ |= army(&a, &us, &re) != 0; if (us < best) best = us; if (re < rec) rec = re;
            }
            if (!bad_) SAY("program %u, %u soldiers of %u vertices, %s: card %.0f us, CPU writes the commands in %.0f us (best of 4)\n", g.id, MEN, nv, nm[i], best, rec);
        }
        if (!g_dead) { for (int i = 0; i < 6; i++) { if (pp[i]) vkDestroyPipeline(g_d, pp[i], NULL); if (mo[i]) vkDestroyShaderModule(g_d, mo[i], NULL); } if (fs) vkDestroyShaderModule(g_d, fs, NULL); }
        free(g.text); real++; if (bad_) goto out;
    }
    rc = 0;
done:
    snprintf(g_res[S_SOLDIERS], 64, wrong ? "FAILED: %ld" : real ? "ok (%ld wrong, %d game programs)" : "ok, but no game programs (%ld wrong)", wrong, real);
out:
    pipe_end(p); free(file); free(want); buf_free(&vb); buf_free(&own); buf_free(&card); buf_free(&res); buf_free(&ub); buf_free(&ubc);
    return rc;
}

/* 13: 0 skeleton (32 bones: 3 rows, then the parents), 1 one float4 a soldier, 2 the table */
static const char kWalk[] =
    "[[vk::binding(0, 0)]] ByteAddressBuffer _in;\n[[vk::binding(1, 0)]] ByteAddressBuffer _man;\n[[vk::binding(2, 0)]] RWByteAddressBuffer _tab;\n[[vk::push_constant]] cbuffer P { uint4 _ga[4]; uint4 _gx; };\n"
    "[numthreads(64, 1, 1)] void main(uint3 id : SV_DispatchThreadID) {\n"
    "    if (id.x >= _gx.x) return; float4 d = asfloat(_man.Load4(id.x * 16u)); uint base = id.x * 1536u;\n"
    "    for (uint b = 0u; b < 32u; b++) {\n"
    "        precise float4 l0 = asfloat(_in.Load4(b * 48u)) + d; precise float4 l1 = asfloat(_in.Load4(b * 48u + 16u)) + d; precise float4 l2 = asfloat(_in.Load4(b * 48u + 32u)) + d;\n"
    "        uint up = _in.Load(1536u + b * 4u);\n"
    "        for (uint r = 0u; r < 3u; r++) {\n"
    "            float4 t = r == 0u ? l0 : r == 1u ? l1 : l2;\n"
    "            if (up < 32u) { float4 p = asfloat(_tab.Load4(base + (up * 3u + r) * 16u)); precise float4 s = (p.x * l0 + p.y * l1) + p.z * l2; precise float w = s.w + p.w; t = float4(s.xyz, w); }\n"
    "            _tab.Store4(base + (b * 3u + r) * 16u, asuint(t)); } } }\n";
static void NOINL walk_cpu(const float* sk, const uint32_t* up, const float* man, float* tab)
{
    for (uint32_t i = 0; i < MEN; i++) for (uint32_t b = 0; b < BONES; b++) {
        float l[3][4], *o = tab + ((size_t)i * BONES + b) * 12; for (int r = 0; r < 3; r++) for (int k = 0; k < 4; k++) l[r][k] = sk[b * 12 + r * 4 + k] + man[i * 4 + k];
        for (int r = 0; r < 3; r++) {
            if (up[b] >= BONES) { memcpy(o + r * 4, l[r], 16); continue; }
            const float* p = tab + ((size_t)i * BONES + up[b]) * 12 + r * 4;
            for (int k = 0; k < 4; k++) { float x = p[0] * l[0][k], y = p[1] * l[1][k]; x = x + y; y = p[2] * l[2][k]; x = x + y; if (k == 3) x = x + p[3]; o[r * 4 + k] = x; }
        }
    }
}
static int bones_on_card(void)
{
    Buf in = { 0 }, man = { 0 }, vb = { 0 }, card = { 0 }, back = { 0 }, res = { 0 }; const size_t tn = (size_t)MEN * BONES * 48; int rc = -1; long wrong = 0, w2 = 0;
    uint32_t* want = (uint32_t*)malloc((size_t)MEN * SKV * 32); float* tab = (float*)malloc(tn); VkPipeline cs = 0, vs = 0;
    if (!want || !tab || parts() || buf_make(&in, 4096, HOST) || buf_make(&man, MEN * 16, HOST) || buf_make(&vb, SKV * 64, HOST) || buf_make(&card, tn, GPU_ONLY) || buf_make(&back, tn, HOST) ||
        buf_make(&res, (VkDeviceSize)MEN * SKV * 32, HOST)) goto out;
    float* sk = (float*)in.p; uint32_t* up = (uint32_t*)(in.p + 1536);
    for (uint32_t b = 0; b < BONES; b++) {      /* turns about one axis, a short way from the parent */
        const float a = rndf(-1.5f, 1.5f), c = cosf(a), s = sinf(a); const int x = (int)(b % 3), y = (x + 1) % 3, z = (x + 2) % 3; float* m = sk + b * 12; memset(m, 0, 48);
        m[x * 4 + x] = 1; m[y * 4 + y] = c; m[y * 4 + z] = -s; m[z * 4 + y] = s; m[z * 4 + z] = c; for (int k = 0; k < 3; k++) m[k * 4 + 3] = rndf(-0.5f, 0.5f);
        up[b] = b ? (b - 1) / 2 : 0xFFFFFFFFu;
    }
    for (uint32_t i = 0; i < MEN * 4; i++) ((float*)man.p)[i] = rndf(-0.01f, 0.01f);
    skin_vertices((SkV*)vb.p); walk_cpu(sk, up, (float*)man.p, tab); skin_cpu((SkV*)vb.p, tab, want); if (g_plant == S_BONES) want[8 * 23456 + 1] ^= 1;
    cs = pipe_cs(kWalk, 0); vs = pipe_vs(kSkin, 0); if (!cs || !vs) goto out;
    set_write(g_n[0], in.b, man.b, card.b, g_res_b.b); set_write(g_n[1], vb.b, card.b, res.b, g_res_b.b);
    double us = 0, all = 0; const Push c = { .x = { MEN } }, d = { .x = { 0 } };
    for (int k = 0; k < 8; k++) {               /* compute, barrier, draw, all in one submission; the old table wiped before it */
        if (sub_begin()) goto out;
        vkCmdFillBuffer(g_cb, card.b, 0, VK_WHOLE_SIZE, 0x7FC00000u);
        sub_barrier(VK_PIPELINE_STAGE_TRANSFER_BIT, VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT, VK_ACCESS_SHADER_READ_BIT | VK_ACCESS_SHADER_WRITE_BIT);
        use(VK_PIPELINE_BIND_POINT_COMPUTE, cs, g_n[0], &c); vkCmdDispatch(g_cb, (MEN + 63) / 64, 1, 1);
        sub_barrier(VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT, VK_PIPELINE_STAGE_VERTEX_SHADER_BIT, VK_ACCESS_SHADER_READ_BIT);
        pass_begin(); use(VK_PIPELINE_BIND_POINT_GRAPHICS, vs, g_n[1], &d); vkCmdDraw(g_cb, SKV, MEN, 0, 0); vkCmdEndRenderPass(g_cb);
        memset(res.p, 0xCD, (size_t)res.n); if (sub_end(&all)) goto out;
        long n = 0; for (uint32_t i = 0; i < MEN * SKV * 8; i++) n += ((uint32_t*)res.p)[i] != want[i];
        w2 += n; if (!k || n) wrong += skin_check("walked and drawn in one submission", want, (const uint32_t*)res.p);
        if (n) break;
    }
    if (run_cs(cs, g_n[0], &c, (MEN + 63) / 64, &us) || copy_buf(&card, &back, tn)) goto out;
    long m = 0; for (size_t i = 0; i < tn / 4; i++) m += ((uint32_t*)back.p)[i] != ((uint32_t*)tab)[i];
    SAY("bones: %u soldiers of %u bones, each from its parent: %ld of %zu words differ from the CPU; the walk alone %.0f us on the card, with the draw %.0f\n", MEN, BONES, m, tn / 4, us, all);
    snprintf(g_res[S_BONES], 64, wrong || m || w2 ? "FAILED: %ld vertices, %ld bone words" : "ok", wrong, m); rc = 0;
out:
    pipe_end(cs); pipe_end(vs); free(want); free(tab); buf_free(&in); buf_free(&man); buf_free(&vb); buf_free(&card); buf_free(&back); buf_free(&res);
    return rc;
}

/* ---- 10 and 11: rounding ---- */
enum { O_ADD, O_SUB, O_MUL, O_MADD, O_MSUB, O_NMSUB, O_FMA, O_DIV, O_SQRT, O_RSQRT, O_RCP, O_I2F, O_U2F, O_F2I, O_F2U, O_H2F, O_F2H, O_MIN, O_MAX, O_CMP, O_FLOOR, O_TRUNC, O_EVEN, O_NEG, OPS };
static const char* const kOp[OPS] = { "a+b", "a-b", "a*b", "a*b, then +c", "a*b, then -c", "c-(a*b)", "fma", "a/b", "sqrt", "1/sqrt", "1/a", "int to float", "unsigned to float", "float to int", "float to unsigned",
    "half to float", "float to half", "min", "max", "< <= == !=", "floor", "cut off", "round to even", "-a" };
/* which of a, b, c an operation reads as a number (1 2 4) */
static const uint8_t kUses[OPS] = { 3, 3, 3, 7, 7, 7, 7, 3, 1, 1, 1, 0, 0, 1, 1, 0, 1, 3, 3, 3, 1, 1, 1, 1 };
/* what exact animation and cloth are made of */
#define EXACT_SET (1u << O_ADD | 1u << O_SUB | 1u << O_MUL | 1u << O_MADD | 1u << O_MSUB | 1u << O_NMSUB | 1u << O_I2F | 1u << O_F2I | 1u << O_CMP)
static const char kCensus[] =
    "[[vk::binding(0, 0)]] ByteAddressBuffer _in;\n[[vk::binding(2, 0)]] RWByteAddressBuffer _out;\n"
    "void census(uint i) {\n"
    "    uint4 u = _in.Load4(i * 16u); float a = asfloat(u.x); float b = asfloat(u.y); float c = asfloat(u.z); uint o = i * 96u;\n"
    "    precise float p = a * b; precise float r0 = a + b; precise float r1 = a - b; precise float r3 = p + c; precise float r4 = p - c; precise float r5 = c - p; precise float r6 = mad(a, b, c);\n"
    "#ifdef NODIV\n    float r7 = 0; float r8 = 0; float r9 = 0; float r10 = 0;\n#else\n    precise float r7 = a / b; precise float r8 = sqrt(a); precise float r9 = rsqrt(a); precise float r10 = 1.0 / a;\n#endif\n"
    "    float r11 = (float)asint(u.x); float r12 = (float)u.x; int r13 = (int)a; uint r14 = (uint)a; float r15 = f16tof32(u.x & 0xFFFFu); uint r16 = f32tof16(a);\n"
    "    uint r19 = (a < b ? 1u : 0u) | (a <= b ? 2u : 0u) | (a == b ? 4u : 0u) | (a != b ? 8u : 0u);\n"
    "    _out.Store4(o, uint4(asuint(r0), asuint(r1), asuint(p), asuint(r3))); _out.Store4(o + 16u, uint4(asuint(r4), asuint(r5), asuint(r6), asuint(r7)));\n"
    "    _out.Store4(o + 32u, uint4(asuint(r8), asuint(r9), asuint(r10), asuint(r11))); _out.Store4(o + 48u, uint4(asuint(r12), (uint)r13, r14, asuint(r15)));\n"
    "    _out.Store4(o + 64u, uint4(r16, asuint(min(a, b)), asuint(max(a, b)), r19)); _out.Store4(o + 80u, uint4(asuint(floor(a)), asuint(trunc(a)), asuint(round(a)), asuint(-a))); }\n";
static const char kCensusC[] = "[numthreads(64, 1, 1)] void main(uint3 id : SV_DispatchThreadID) { census(id.x); }\n";
static const char kCensusV[] = "struct O { float4 pos : SV_Position; };\nO main(uint v : SV_VertexID) { census(v); O o; o.pos = float4(0, 0, 0, 1); return o; }\n";
/* inputs: batch 0 every trio of 64 edge values; then all bits, ordinary numbers, near misses of a sum, products near the smallest number, whole numbers */
static void census_inputs(uint32_t batch, uint32_t* q)
{
    static const uint32_t half[32] = { 0x00000000, 0x00000001, 0x00000002, 0x00400000, 0x007FFFFF, 0x00800000, 0x00800001, 0x01000000, 0x0C800000, 0x1F800000, 0x20000000, 0x33800000, 0x34000000, 0x3EAAAAAB, 0x3EFFFFFF, 0x3F000000,
        0x3F7FFFFF, 0x3F800000, 0x3F800001, 0x3FC00000, 0x40000000, 0x40490FDB, 0x477FE000, 0x47800000, 0x4B7FFFFF, 0x4B800000, 0x4F000000, 0x4F800000, 0x5F7FFFFF, 0x7E000000, 0x7F7FFFFF, 0x7F800000 };
    g_seed = 0x2545F491u + batch * 0x9E3779B9u;
    for (uint32_t i = 0; i < BATCH; i++, q += 4) {
        uint32_t a = rnd(), b = rnd(), c = rnd(); const uint32_t k = batch ? (batch - 1) % 5 : 9;
        if (k == 9) { a = half[i & 31] | (i >> 5 & 1) << 31; b = half[i >> 6 & 31] | (i >> 11 & 1) << 31; c = half[i >> 12 & 31] | (i >> 17 & 1) << 31; if ((i & 63) == 63) a = 0x7FC00000u; }
        else if (k == 1) { a = (a & 0x807FFFFFu) | (107u + (a >> 23) % 40u) << 23; b = (b & 0x807FFFFFu) | (107u + (b >> 23) % 40u) << 23; c = (c & 0x807FFFFFu) | (107u + (c >> 23) % 40u) << 23; }
        else if (k == 2) { a = (a & 0x807FFFFFu) | (100u + (a >> 23) % 54u) << 23; b = (a ^ 0x80000000u) + (b & 7u) - 3u; if (i & 1) { float x, y; memcpy(&x, &a, 4); b = c; b = (b & 0x807FFFFFu) | 127u << 23; memcpy(&y, &b, 4); x = -(x * y); memcpy(&c, &x, 4); c += (i >> 1) & 3u; } }
        else if (k == 3) { const uint32_t e = 1u + (a >> 23) % 126u; a = (a & 0x807FFFFFu) | e << 23; b = (b & 0x807FFFFFu) | (128u - e + (b >> 23) % 5u - 2u) << 23; c = (c & 0x80FFFFFFu); }
        else if (k == 4) { const int m = (int)(b >> 27); int v = (int)a >> (m > 31 ? 31 : m); float x = (float)v * ((i & 1) ? 0.5f : 1.0f); if (i & 2) a = (uint32_t)v; else memcpy(&a, &x, 4); }
        q[0] = a; q[1] = b; q[2] = c; q[3] = 0;
    }
}
#if defined(__GNUC__) || defined(__clang__)
#define HWFMA __attribute__((target("sse4.1,fma,f16c")))
#else
#define HWFMA
#endif
static HWFMA void NOINL census_cpu(const uint32_t* q, uint32_t* o)   /* under the caller's rounding mode */
{
    for (uint32_t i = 0; i < BATCH; i++, q += 4, o += OPS) {
        const __m128 a = _mm_castsi128_ps(_mm_cvtsi32_si128((int)q[0])), b = _mm_castsi128_ps(_mm_cvtsi32_si128((int)q[1])), c = _mm_castsi128_ps(_mm_cvtsi32_si128((int)q[2])), z = _mm_setzero_ps();
#define PUT(k, v) o[k] = (uint32_t)_mm_cvtsi128_si32(_mm_castps_si128(v))
        const __m128 p = _mm_mul_ss(a, b), one = _mm_set_ss(1.f); PUT(O_ADD, _mm_add_ss(a, b)); PUT(O_SUB, _mm_sub_ss(a, b)); PUT(O_MUL, p); PUT(O_MADD, _mm_add_ss(p, c)); PUT(O_MSUB, _mm_sub_ss(p, c)); PUT(O_NMSUB, _mm_sub_ss(c, p));
        PUT(O_FMA, _mm_fmadd_ss(a, b, c)); PUT(O_DIV, _mm_div_ss(a, b)); PUT(O_SQRT, _mm_sqrt_ss(a)); PUT(O_RCP, _mm_div_ss(one, a));
        const __m128d d = _mm_cvtss_sd(_mm_setzero_pd(), a); PUT(O_RSQRT, _mm_cvtsd_ss(z, _mm_div_sd(_mm_set_sd(1.0), _mm_sqrt_sd(d, d))));
        PUT(O_I2F, _mm_cvtsi32_ss(z, (int)q[0])); PUT(O_U2F, _mm_cvtsd_ss(z, _mm_cvtsi64_sd(_mm_setzero_pd(), (long long)q[0])));
        o[O_F2I] = (uint32_t)_mm_cvttss_si32(a); o[O_F2U] = (uint32_t)_mm_cvttsd_si64(d);
        PUT(O_H2F, _mm_cvtph_ps(_mm_cvtsi32_si128((int)(q[0] & 0xFFFF)))); o[O_F2H] = (uint32_t)_mm_cvtsi128_si32(_mm_cvtps_ph(a, _MM_FROUND_CUR_DIRECTION)) & 0xFFFF;
        PUT(O_MIN, _mm_min_ss(a, b)); PUT(O_MAX, _mm_max_ss(a, b));
        o[O_CMP] = (uint32_t)(_mm_comilt_ss(a, b) | _mm_comile_ss(a, b) << 1 | _mm_comieq_ss(a, b) << 2 | _mm_comineq_ss(a, b) << 3);
        PUT(O_FLOOR, _mm_floor_ss(z, a)); PUT(O_TRUNC, _mm_round_ss(z, a, _MM_FROUND_TO_ZERO | _MM_FROUND_NO_EXC)); PUT(O_EVEN, _mm_round_ss(z, a, _MM_FROUND_TO_NEAREST_INT | _MM_FROUND_NO_EXC));
        o[O_NEG] = q[0] ^ 0x80000000u;
#undef PUT
    }
}
typedef struct { long ordinary, tiny, nan, open; uint32_t q[3], cpu, gpu, ulp; int cls; } Diff;
static int f_nan(uint32_t u) { return (u & 0x7FFFFFFFu) > 0x7F800000u; }
static int f_tiny(uint32_t u) { u &= 0x7FFFFFFFu; return u && u < 0x00800000u; }
static void census_compare(const uint32_t* q, const uint32_t* w, const uint32_t* g, Diff* d)
{
    for (uint32_t i = 0; i < BATCH; i++, q += 4, w += OPS, g += OPS) {
        if (!memcmp(w, g, OPS * 4)) continue;
        for (uint32_t k = 0; k < OPS; k++) {
            if (w[k] == g[k]) continue;
            const uint32_t u = kUses[k]; const int fl = k != O_F2I && k != O_F2U && k != O_F2H && k != O_CMP; Diff* e = d + k; int cls;
            const int in_nan = (u & 1 && f_nan(q[0])) || (u & 2 && f_nan(q[1])) || (u & 4 && f_nan(q[2]));
            float a; memcpy(&a, q, 4);
            if ((k == O_F2I && !(a > -2147483648.f && a < 2147483648.f)) || (k == O_F2U && !(a > -1.f && a < 4294967296.f)) || ((k == O_MIN || k == O_MAX || k == O_F2H) && in_nan)) { e->open++; continue; }
            if ((k == O_MIN || k == O_MAX) && !((q[0] | q[1]) << 1)) { e->open++; continue; }     /* min(+0, -0) is open too */
            if (fl && f_nan(w[k]) && f_nan(g[k])) { e->nan++; cls = 1; }
            else if ((u & 1 && f_tiny(q[0])) || (u & 2 && f_tiny(q[1])) || (u & 4 && f_tiny(q[2])) || (fl && (f_tiny(w[k]) || f_tiny(g[k])))) { e->tiny++; cls = 2; }
            else {
                e->ordinary++; cls = 3;
                const int64_t x = (w[k] & 0x80000000u) ? -(int64_t)(w[k] & 0x7FFFFFFF) : (int64_t)w[k], y = (g[k] & 0x80000000u) ? -(int64_t)(g[k] & 0x7FFFFFFF) : (int64_t)g[k]; const int64_t s = x > y ? x - y : y - x;
                if (s > e->ulp) e->ulp = s > 0xFFFFFFFF ? 0xFFFFFFFFu : (uint32_t)s;
            }
            if (cls > e->cls) { e->cls = cls; memcpy(e->q, q, 12); e->cpu = w[k]; e->gpu = g[k]; }
        }
    }
}
static int census(int step, int vertex)
{
    static const uint32_t csr[MODES] = { 0x1F80, 0x1F80, 0x1F80 | 0x8040, 0x7F80, 0x7F80 | 0x8040 }; static char text[8192]; static Diff d[2][OPS];
    Buf in = { 0 }; uint32_t* want = (uint32_t*)malloc((size_t)BATCH * OPS * 4); int rc = -1; char sum[96] = ""; int all = 1; const uint32_t batches = 16;
    if (!want || parts() || buf_make(&in, BATCH * 16u, HOST)) goto out;
    set_write(g_n[2], in.b, in.b, g_cap.b, g_res_b.b); 
    SAY("%s: card offers for 32 bit: keep small %d, small to zero %d, nearest %d, toward zero %d, zero's sign and NaN %d\n", kStep[step], g_fc.shaderDenormPreserveFloat32, g_fc.shaderDenormFlushToZeroFloat32,
        g_fc.shaderRoundingModeRTEFloat32, g_fc.shaderRoundingModeRTZFloat32, g_fc.shaderSignedZeroInfNanPreserveFloat32);
    for (int m = 0; m < MODES; m++) {
        if (!mode_there(m)) { SAY("%s, %s: the card does not offer it\n", kStep[step], kMode[m]); continue; }
        const int sub = (vertex ? SUB_V : SUB_C) + m;                   /* a mode is a step of its own for the crash rule */
        if (g_out >> sub & 1) { SAY("%s, %s: LEFT OUT, it ended the program at an earlier start\n", kStep[step], kMode[m]); snprintf(sum + strlen(sum), sizeof sum - strlen(sum), "%s%d:left out", m ? " " : "", m); continue; }
        run_file(sub); if (g_crash == sub) { SAY("ends the program here as asked\n"); abort(); }
        /* the PC's NVIDIA driver ends the program when a compute program has a forced rounding and a division or a root in it (its compiler) */
        const int nodiv = !vertex && m && !small_there(m); snprintf(text, sizeof text, "%s%s%s", nodiv ? "#define NODIV 1\n" : "", kCensus, vertex ? kCensusV : kCensusC);
        VkPipeline p = vertex ? pipe_vs(text, m) : pipe_cs(text, m); const Push c = { .x = { 0 } }; double gpu = 0; int bad_ = !p; memset(d, 0, sizeof d);
        for (uint32_t b = 0; b < batches && !bad_; b++) {
            census_inputs(b, (uint32_t*)in.p); memset(g_cap.p, 0xCD, (size_t)BATCH * OPS * 4); double us = 0;
            bad_ |= vertex ? run_vs(p, g_n[2], &c, BATCH, 1, &us) : run_cs(p, g_n[2], &c, BATCH / 64, &us); if (bad_) break;
            gpu += us;
            const int two = m == M_ASIS || !small_there(m);
            for (int r = 0; r < (two ? 2 : 1); r++) {       /* where the driver decides, held against both ways of small numbers */
                const uint32_t was = _mm_getcsr(); _mm_setcsr(r ? csr[m] ^ 0x8040 : csr[m]); census_cpu((const uint32_t*)in.p, want); _mm_setcsr(was);
                if (g_plant == step && b == 3 && m == M_ASIS) want[777 * OPS + O_ADD] ^= 1;
                census_compare((const uint32_t*)in.p, want, (const uint32_t*)g_cap.p, d[r]);
            }
        }
        pipe_end(p); if (bad_) goto out;
        int r = 0; const int two = m == M_ASIS || !small_there(m); if (two) { long t[2] = { 0, 0 }; for (int j = 0; j < 2; j++) for (int k = 0; k < OPS; k++) t[j] += d[j][k].tiny; r = t[1] < t[0]; }
        uint32_t same = 0; SAY("%s, %s%s: %u inputs, %.0f us on the card\n", kStep[step], kMode[m], !two ? "" : (csr[m] >> 6 & 1) != (uint32_t)r ? " (small numbers are the driver's choice; to zero fits better)" : " (small numbers are the driver's choice; kept fits better)", batches * BATCH, gpu);
        for (int k = 0; k < OPS; k++) {
            const Diff* e = d[r] + k; if (nodiv && k >= O_DIV && k <= O_RCP) { SAY("  %-18s not asked in this mode\n", kOp[k]); continue; }
            if (!e->ordinary && !e->tiny) same |= 1u << k;
            if (!e->cls) { SAY("  %-18s same bits: yes%s\n", kOp[k], e->open ? " (where the result is defined)" : ""); continue; }
            SAY("  %-18s same bits: %s; differ: ordinary %ld (at most %u in the last place), very small %ld, NaN's own bits %ld; first: a %08X b %08X c %08X CPU %08X card %08X\n", kOp[k],
                e->ordinary ? "NO" : e->tiny ? "only without very small numbers" : "yes, but for a NaN's own bits", e->ordinary, e->ulp > 99999 ? 99999u : e->ulp, e->tiny, e->nan, e->q[0], e->q[1], e->q[2], e->cpu, e->gpu);
        }
        const int ok = (same & EXACT_SET) == EXACT_SET; if (m == M_NEAR_FLUSH || m == M_ZERO_FLUSH || (m == M_ASIS && g_plant == step)) all &= ok;
        SAY("%s, %s: what exact animation and cloth need (add, subtract, multiply, in two steps, whole numbers, compare): %s\n", kStep[step], kMode[m], ok ? "SAME BITS" : "NOT the same");
        snprintf(sum + strlen(sum), sizeof sum - strlen(sum), "%s%d:%s", m ? " " : "", m, ok ? "same" : "NOT");
    }
    snprintf(g_res[step], sizeof g_res[step], "%s (modes %.52s)", all ? "ok" : "DIFFERS", sum); rc = 0;
out:
    free(want); buf_free(&in); return rc;
}

/* ---- 12: small buffers ---- */
static const char kMix[] =
    "[[vk::binding(0, 0)]] ByteAddressBuffer _in;\n[[vk::binding(2, 0)]] RWByteAddressBuffer _out;\n[[vk::push_constant]] cbuffer P { uint4 _ga[4]; uint4 _gx; };\n"
    "[numthreads(64, 1, 1)] void main(uint3 id : SV_DispatchThreadID) { if (id.x >= _gx.z) return; uint v = _in.Load(_gx.x + id.x * 4u) * 2654435761u; v ^= v >> 15; _out.Store(_gx.y + id.x * 4u, v + id.x + _gx.w); }\n";
static uint32_t mix(uint32_t v, uint32_t i, uint32_t k) { v *= 2654435761u; v ^= v >> 15; return v + i + k; }
static int small_buffers(void)
{
    const uint32_t n = 65536, guard = 4096, mb = (n + 2 * guard) * 4; Buf a = { 0 }, b = { 0 }; int rc = -1; long bad_ = 0, over = 0; VkPipeline p = 0;
    if (parts() || buf_make(&a, mb, HOST) || buf_make(&b, mb, HOST) || !(p = pipe_cs(kMix, 0))) goto out;
    set_write(g_n[3], a.b, a.b, b.b, g_res_b.b);
    if (g_imp.b) { set_write(g_n[4], g_imp.b, g_imp.b, b.b, g_res_b.b); set_write(g_n[5], a.b, a.b, g_imp.b, g_res_b.b); }
    static const char* const nm[3] = { "own buffer to own buffer", "imported piece to own buffer", "own buffer to imported piece" };
    for (int way = 0; way < (g_imp.b ? 3 : 1); way++) {
        long w = 0, o = 0;
        for (uint32_t k = 0; k < 32; k++) {     /* the CPU writes, the card at once, the CPU reads at once; places in the piece move about */
            const uint32_t at = 0x05000000u + (k & 7) * 0x01230000u + (k & 3) * 4u;
            uint8_t *src = way == 1 ? g_loc + at : a.p, *dst = way == 2 ? g_loc + at : b.p; uint32_t *s = (uint32_t*)src, *d = (uint32_t*)dst;
            for (uint32_t i = 0; i < n + 2 * guard; i++) { s[i] = rnd(); }
            for (uint32_t i = 0; i < n + 2 * guard; i++) d[i] = 0xA5000000u + i;
            const Push c = { .x = { (way == 1 ? at : 0) + guard * 4, (way == 2 ? at : 0) + guard * 4, n, k } };
            if (run_cs(p, g_n[3 + way], &c, n / 64, NULL)) goto out;
            if (g_plant == S_SMALL && way == 2 && k == 9) d[guard + 77] ^= 1;
            for (uint32_t i = 0; i < n; i++) w += d[guard + i] != mix(s[guard + i], i, k);
            for (uint32_t i = 0; i < guard; i++) o += (d[i] != 0xA5000000u + i) + (d[guard + n + i] != 0xA5000000u + guard + n + i);
        }
        SAY("small buffers, %s: 32 rounds of 256 KB, %ld words wrong, %ld words beside it changed\n", nm[way], w, o); bad_ += w; over += o;
    }
    for (int k = 0; k < 2; k++) {
        double best = 1e9, worst = 0, sum = 0, g = 0, us; const Push c = { .x = { 0, 0, k ? n : 64, 0 } };
        for (int i = 0; i < 200; i++) { const double t = now_us(); if (run_cs(p, g_n[3], &c, k ? n / 64 : 1, &us)) goto out; const double e = now_us() - t; if (e < best) best = e; if (e > worst) worst = e; sum += e; g += us; }
        SAY("small buffers, there and back, %s: best %.0f us, mean %.0f, worst %.0f; on the card %.1f us\n", k ? "256 KB" : "256 bytes", best, sum / 200, worst, g / 200);
    }
    snprintf(g_res[S_SMALL], 64, bad_ || over ? "FAILED: %ld wrong, %ld beside" : g_imp.b ? "ok" : "ok, without the imported piece", bad_, over); rc = 0;
out:
    pipe_end(p); buf_free(&a); buf_free(&b); return rc;
}

/* ---- 14: what the decode costs ---- */
static int decode_cost(void)
{
    if (!g_imp.b) { snprintf(g_res[S_COST], sizeof g_res[S_COST], "not run (no imported piece)"); return 0; }
    size_t len = 0; char* file = prog_file(&len); if (!file) { snprintf(g_res[S_COST], 64, "not run (no input file)"); return 0; }
    Buf vb = { 0 }, vc = { 0 }; int rc = -1, done = 0; const uint32_t base = 0x03000000u; const char* q = file + 8; uint32_t np; memcpy(&np, file + 4, 4); Prog g; double sum[3] = { 0, 0, 0 };
    static char t[393216]; float* col = (float*)malloc((size_t)NV * 16);
    if (!col || buf_make(&vb, (VkDeviceSize)NV * 16 * 16, HOST) || buf_make(&vc, (VkDeviceSize)NV * 16 * 16, GPU_ONLY)) goto out;
    for (uint32_t k = 0; k < np && (q = prog_next(q, file + len, &g)) != NULL; k++) {
        const char* m = strstr(g.text, kProgHead); uint32_t fmt[16], bytes = 0; Push push; memset(&push, 0, sizeof push); char fetch[8192]; size_t fo = 0; fetch[0] = 0; const uint32_t n = 65535; int bad_ = !m;
        static const uint8_t wide[8] = { 0, 2, 4, 2, 1, 2, 4, 1 };
        for (uint32_t a = 0; a < g.na && !bad_; a++) {
            for (uint32_t i = 0; i < n; i++) memcpy(col + i * 4, g.v + ((size_t)i * g.na + a) * 4, 16);
            memcpy(vb.p + (size_t)a * NV * 16, col, (size_t)n * 16); fmt[a] = pack(col, n, g_loc + base + (size_t)a * NV * 16); push.a[a] = (uint32_t)((base + (size_t)a * NV * 16) >> 2) | 4u << 26;
            bytes += (fmt[a] & 15) == 6 ? 4 : (fmt[a] >> 4) * wide[fmt[a] & 7];
            char lhs[24]; snprintf(lhs, sizeof lhs, "input.a%u", g.slot[a]); fo += (size_t)vk_inp_put_fetch(fetch + fo, sizeof fetch - fo, a, fmt[a], lhs);
        }
        memset(g_ub.p, 0, (size_t)g_ub.n); memcpy(g_ub.p, g.c, g.cbytes); push.x[1] = 0x12345678u;
        if (!bad_) bad_ |= copy_buf(&vb, &vc, vb.n) != 0;
        VkShaderModule mo[2] = { 0, 0 }; VkPipeline pp[2] = { 0, 0 }; double best[3] = { 1e9, 1e9, 1e9 };
        for (int i = 0; i < 2 && !bad_; i++) {
            snprintf(t, sizeof t, "%.*s%s[[vk::binding(3, 1)]] RWByteAddressBuffer _rs;\nVSOutput _prog(VSInput input) {\n%s\nVSOutput main(%suint _vi : SV_VertexID) { uint _id = _vi;\n%s%s    VSOutput o = _prog(input);\n%s    return o; }\n",
                     (int)(m - g.text), g.text, kInpHelpers, m + sizeof kProgHead - 1, i ? "" : "VSInput input, ", i ? "    VSInput input;\n" : "", i ? fetch : "", kKeep);
            mo[i] = module(t, RSX_SHADER_STAGE_VERTEX); pp[i] = pipe_of(mo[i], 0, VK_PRIMITIVE_TOPOLOGY_POINT_LIST, 0, i ? 0 : g.na); bad_ |= !pp[i];
        }
        for (int r = 0; r < 4 && !bad_; r++) for (int w = 0; w < 3 && !bad_; w++) {
            Draw d = { .pipe = pp[w == 2], .set = g_s1[0], .push = push, .count = n, .vb = w ? &vb : &vc, .attrs = w == 2 ? 0 : g.na, .inst = 16 }; double us;
            bad_ |= go(&d, &us) != 0; if (us < best[w]) best[w] = us;
        }
        if (!bad_) { SAY("decode cost, program %u: 1,048,560 vertices, %u inputs, %u bytes each as the disc has them: converted, on the card %.0f us; converted, for the CPU %.0f us; read in place %.0f us (best of 4)\n", g.id, g.na, bytes, best[0], best[1], best[2]);
            for (int i = 0; i < 3; i++) sum[i] += best[i]; done++; }
        if (!g_dead) for (int i = 0; i < 2; i++) { if (pp[i]) vkDestroyPipeline(g_d, pp[i], NULL); if (mo[i]) vkDestroyShaderModule(g_d, mo[i], NULL); }
        free(g.text); if (bad_) goto out;
    }
    snprintf(g_res[S_COST], 64, done ? "ok (%.0f / %.0f / %.0f us a million)" : "FAILED", sum[0] / (done + !done), sum[1] / (done + !done), sum[2] / (done + !done)); rc = 0;
out:
    free(col); free(file); buf_free(&vb); buf_free(&vc); return rc;
}
static void steps2(void)                    /* each stands alone; those that need the piece say so */
{
    if (begin(S_SOLDIERS)) soldiers();
    if (begin(S_ROUND_C)) census(S_ROUND_C, 0);
    if (begin(S_ROUND_V)) census(S_ROUND_V, 1);
    if (begin(S_SMALL)) small_buffers();
    if (begin(S_BONES)) bones_on_card();
    if (begin(S_COST)) decode_cost();
}
