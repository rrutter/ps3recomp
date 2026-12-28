/* Geometry read in place (PS3RECOMP_ENG_GEO_INPLACE): the RSX's whole local memory is imported once as
 * one Vulkan buffer (VK_EXT_external_memory_host), and the vertex stage reads the game's own big-endian
 * vertex bytes from it at the game's own offsets. No conversion, no hash and no copy on the CPU.
 *
 * Included by rsx_vulkan_backend.c only (it uses that file's statics), in two parts:
 *   RSX_VK_INPLACE_DECL   state and the switch, before the device is created
 *   RSX_VK_INPLACE_BODY   the shader text, the pipelines and the check, before vk_eng_draw
 *
 * The decode must give the same 32 bits as rsx_vertex_compact.c for every input:
 *   F, SF          integer operations and a reinterpretation
 *   UB256, S32K    integer to float, exact for these ranges
 *   S1 /32767, UB /255, CMP /1023 /1023 /511
 *                  x*h + x*l with h + l close to 1/n beyond float precision; both products and the sum are
 *                  `precise` (NoContraction in the SPIR-V), so no compiler may fuse them. That this equals
 *                  the correctly rounded division for every input was swept on the CPU; the sweep below
 *                  repeats it through this GPU's real vertex stage.
 *
 * PS3RECOMP_ENG_GEO_CHECK=1: the picture comes from today's path; a second vertex-only draw decodes the
 * same vertices in place and compares the raw bits with the CPU's conversion. The first such draw also
 * sweeps all inputs of every format. PS3RECOMP_ENG_GEO_PLANT=1 flips one expected bit now and then: the
 * check must report exactly those. */

#ifdef RSX_VK_INPLACE_DECL

#define VK_INP_LOCAL_EA    0xC0000000u
#define VK_INP_LOCAL_BYTES 0x0F900000u          /* 249 MB, cellGcmSys.c's localSize */
#define VK_INP_CHK_SLOT    (64u << 20)          /* the check's expected data, one part per batch slot */
#define VK_INP_RAW_SLOT    (16u << 20)          /* the raw copies of one batch slot */
#define VK_INP_QUADS       65536u               /* the fixed index pattern's quads */
#define VK_INP_REC         12u                  /* words of one recorded mismatch */
#define VK_INP_RECS        256u

typedef struct { u8 fmt[RSX_BE_INPLACE_SLOTS]; u8 nslots, swap, restart, topo; } vk_inp_sig;   /* fmt = type | size << 4 */
typedef struct vk_inp_var { vk_inp_sig sig; VkShaderModule vs; VkPipeline pipe; struct vk_inp_job* job; } vk_inp_var;   /* job: being made (below) */
typedef struct { u32 a[16]; u32 x[4]; } vk_inp_push;

static struct {
    int want, check;                /* the switches, read once */
    int dev_ok;                     /* the device was made with the import extension */
    int state;                      /* 0 untried, 1 up, -1 unavailable */
    PFN_vkGetMemoryHostPointerPropertiesEXT hostptr;
    VkDescriptorSetLayout set_layout;
    VkPipelineLayout layout[2];     /* of the in-place programs: 0 the plain set 0, 1 the split one */
    VkDescriptorPool pool;
    VkDescriptorSet set, sweep_set;
    VkBuffer loc; VkDeviceMemory loc_mem;
    vk_buffer chk, res, sweep_src, raw, quads;
    u64 raw_draws, raw_bytes, raw_full;
    const rsx_be_inplace* d;        /* vk_eng_draw: this draw reads in place */
    int streamed_list;              /* ... with a triangle list made on the CPU */
    struct { vk_inp_sig sig; VkRenderPass rp; VkShaderModule vs; VkPipeline pipe; } chkp[256];
    u32 n_chkp;
    u32 serial, swept;
    u64 made_qpc;
    u64 variants, failed, checks, check_verts, no_pass, no_room, planted;
    struct { u32 serial; rsx_be_inplace d; } info[4096];
} s_inp = { .want = -1 };
static VkDeviceSize s_inp_chk_head, s_inp_raw_head;     /* start over with the batch slot's other rings */

static int vk_inp_want(void)
{
    if (s_inp.want < 0) {
        const char* e = getenv("PS3RECOMP_ENG_GEO_INPLACE");
        const char* c = getenv("PS3RECOMP_ENG_GEO_CHECK");
        s_inp.want = e && atoi(e) > 0;
        s_inp.check = s_inp.want && c && atoi(c) > 0;
    }
    return s_inp.want;
}

/* Set 1 of the in-place programs' layouts: 0 the geometry, 1 the raw copies, 2 and 3 the check's expected data and result. */
static VkDescriptorSetLayout vk_inp_set_layout(void)
{
    if (!s_inp.set_layout) {
        VkDescriptorSetLayoutBinding b[4];
        for (u32 i = 0; i < 4; i++)
            b[i] = (VkDescriptorSetLayoutBinding){ i, VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, 1, VK_SHADER_STAGE_VERTEX_BIT, NULL };
        VkDescriptorSetLayoutCreateInfo ci = { .sType = VK_STRUCTURE_TYPE_DESCRIPTOR_SET_LAYOUT_CREATE_INFO,
                                               .bindingCount = s_inp.check ? 4u : 2u, .pBindings = b };
        if (pvkCreateDescriptorSetLayout(s_vk.device, &ci, NULL, &s_inp.set_layout) != VK_SUCCESS)
            s_inp.set_layout = VK_NULL_HANDLE;
    }
    return s_inp.set_layout;
}
/* The in-place programs' layout: today's set 0, set 1 and the attribute addresses. Theirs alone: today's programs keep the
 * layout they always had. A driver's saved programs are found by a key that has the layout in it, so with one layout for
 * both every program of the game was made again (flights 243 to 245: seconds of standstill as a level came in). */
static VkPipelineLayout vk_inp_layout(int split, VkDescriptorSetLayout set0)
{
    if (!s_inp.layout[split]) {
        VkDescriptorSetLayout sl[2] = { set0, vk_inp_set_layout() };
        VkPushConstantRange pr = { VK_SHADER_STAGE_VERTEX_BIT, 0, sizeof(vk_inp_push) };
        VkPipelineLayoutCreateInfo ci = { .sType = VK_STRUCTURE_TYPE_PIPELINE_LAYOUT_CREATE_INFO,
                                          .setLayoutCount = 2, .pSetLayouts = sl, .pushConstantRangeCount = 1, .pPushConstantRanges = &pr };
        if (!sl[0] || !sl[1] || pvkCreatePipelineLayout(s_vk.device, &ci, NULL, &s_inp.layout[split]) != VK_SUCCESS)
            s_inp.layout[split] = VK_NULL_HANDLE;
    }
    return s_inp.layout[split];
}
#endif /* RSX_VK_INPLACE_DECL */

#ifdef RSX_VK_INPLACE_BODY
#include "rsx_vk_inplace_text.h"
#include "ps3emu/thread_name.h"

/* ---- the shader text (decode and check: rsx_vk_inplace_text.h) ---- */
/* Every float multiply and add of the module without a NoContraction decoration (w, just translated);
 * *marked: those with one. */
static u32 vk_inp_unmarked(const u32* w, u32 words, u32* marked)
{
    u32 bare = 0; *marked = 0;
    if (words < 6) return 0;
    const u32 bound = w[3];
    u8* nc = (u8*)calloc(bound ? bound : 1u, 1);
    if (!nc) return 0;
    for (int pass = 0; pass < 2; pass++)
        for (u32 i = 5; i < words;) {
            const u32 n = w[i] >> 16, op = w[i] & 0xFFFFu;
            if (!n || i + n > words) break;
            if (!pass && op == 71u && n >= 3 && w[i + 2] == 42u && w[i + 1] < bound) nc[w[i + 1]] = 1;
            if (pass && (op == 129u || op == 131u || op == 133u || op == 142u) && n >= 3 && w[i + 2] < bound) {
                if (nc[w[i + 2]]) (*marked)++; else bare++;
            }
            i += n;
        }
    free(nc);
    return bare;
}

/* The game's vertex program with its inputs read in place. text: VK_ENG_HLSL_MAX bytes, the calling thread's own, as is t. */
static VkShaderModule vk_inp_vertex_module(const vk_eng_pipe* P, const vk_inp_sig* sig, char* text, vk_eng_tr* t)
{
    const size_t cap = VK_ENG_HLSL_MAX;
    static const char head[] = "VSOutput main(VSInput input) {\n";
    const char* at = P->vs_text ? strstr(P->vs_text, head) : NULL;
    if (!at) return VK_NULL_HANDLE;
    const size_t pre = (size_t)(at - P->vs_text);
    if (strlen(P->vs_text) + sizeof kInpHelpers + 8192u > cap) return VK_NULL_HANDLE;
    memcpy(text, P->vs_text, pre);
    size_t o = pre;
    o += (size_t)snprintf(text + o, cap - o, "%sVSOutput main(uint _vi : SV_VertexID) {\n    uint _id = %s;\n    VSInput input;\n",
                          kInpHelpers, sig->swap ? "((_vi >> 8) & 0xFFu) | ((_vi & 0xFFu) << 8)" : "_vi");
    for (u32 k = 0; k < sig->nslots; k++) {
        char lhs[24];
        snprintf(lhs, sizeof lhs, "input.a%u", P->attrs[k]);
        o += (size_t)vk_inp_put_fetch(text + o, cap - o, k, sig->fmt[k], lhs);
    }
    snprintf(text + o, cap - o, "%s", at + sizeof head - 1);
    VkShaderModule m = VK_NULL_HANDLE;
    if (vk_eng_translate_with(t, text, RSX_SHADER_STAGE_VERTEX, &m)) return VK_NULL_HANDLE;
    static u32 said;
    if (__atomic_load_n(&said, __ATOMIC_RELAXED) < 4u) {
        u32 marked; __atomic_fetch_add(&said, 1u, __ATOMIC_RELAXED);
        vk_inp_unmarked(t->spv, t->words, &marked);
        VK_LOG("in place: vertex program variant, %u attributes, %u exact float operations marked\n", sig->nslots, marked);
    }
    return m;
}

static void vk_inp_sig_of(const rsx_be_inplace* d, u32 topo, vk_inp_sig* s)
{
    memset(s, 0, sizeof *s);
    s->nslots = (u8)d->nslots;
    for (u32 k = 0; k < d->nslots; k++) s->fmt[k] = (u8)(d->type[k] | d->size[k] << 4 | (d->raw[k] ? 128u : 0u));
    s->swap = d->indexed && !s_inp.streamed_list;
    s->restart = d->restart && !s_inp.streamed_list;
    s->topo = (u8)topo;
}

/* ---- the programs, made at once or on a thread of their own ----
 * Making one stops the thread that asks: 13 ms of translating and 19 ms in the driver on the PS5 the first time, a millisecond or
 * less when both are saved from an earlier start. In flight 248 that was 2.1 s as 5-1 came in, and 15 to 54 ms at a time in the
 * fight. HS_GEO_MAKER=1 (default): the render thread only asks (vk_eng_inplace_have) and draws the mesh today's way, which gives
 * the same bits, until the program is there. =0: made at once by the render thread, as in flights 242 to 249.
 *
 * What the two threads share:
 *   the queue            under s_mk.m
 *   a job                the render thread fills it before it goes into the queue; the maker alone writes vs, pipe and ticks and then
 *                        sets done (release); the render thread reads them only after it has seen done (acquire), and frees it
 *   P's modules, text    never written after the pipeline is made; destroyed only after vk_inp_settle, which waits for P's jobs
 *   P->inp, s_inp, s_e2  the render thread's alone; what the maker needs of them is in the job (o)
 *   s_vk                 never changes once the device is up
 *   the driver           the calls the maker makes (module and pipeline, no pipeline cache object) need no lock by Vulkan's rules
 * Tests: HS_GEO_MAKER_SLOW=<ms> every program takes that much longer; HS_GEO_MAKER_MIX=<n> one ready draw in n is treated as not
 * ready, so that one picture has both kinds. */
typedef struct vk_inp_job {
    struct vk_inp_job* next;
    vk_eng_pipe P;                          /* a copy; its handles and vs_text belong to the pipeline */
    vk_inp_sig sig; u32 topo, refuse;
    vk_eng_shared o;
    VkShaderModule vs; VkPipeline pipe; u64 ticks;
    u32 dropped, done;
} vk_inp_job;
static struct {
    int on, slow, quit, up;
    u32 mix, mixed;
    CRITICAL_SECTION m; CONDITION_VARIABLE c;    /* a job came, or one is done, or quit (off Windows: win32_compat.h) */
    vk_inp_job *first, *last;
    HANDLE t;
    char* text; char* fixed; u32* spv; char log[4096];
} s_mk = { .on = -1 };

static void vk_inp_make(const vk_eng_pipe* P, const vk_inp_sig* sig, u32 topo_idx, const vk_eng_shared* o, int refuse,
                        char* text, vk_eng_tr* t, VkShaderModule* vs, VkPipeline* pipe, u64* ticks)
{
    LARGE_INTEGER t0, t1; QueryPerformanceCounter(&t0);
    *vs = refuse ? VK_NULL_HANDLE : vk_inp_vertex_module(P, sig, text, t);
    *pipe = *vs ? vk_eng_variant_build(P, topo_idx, *vs, 0u, sig->restart, o) : VK_NULL_HANDLE;
    QueryPerformanceCounter(&t1); *ticks = (u64)(t1.QuadPart - t0.QuadPart);
}
static void vk_inp_maker_loop(void)
{
    ps3_thread_name("geo maker");
    vk_eng_tr t = { rsx_maker_hlsl_to_spirv, s_mk.spv, s_mk.fixed, s_mk.log, sizeof s_mk.log, 0u };
    EnterCriticalSection(&s_mk.m);
    for (;;) {
        while (!s_mk.first && !s_mk.quit) SleepConditionVariableCS(&s_mk.c, &s_mk.m, INFINITE);
        vk_inp_job* j = s_mk.first;
        if (!j) break;                      /* quit, and nothing left */
        s_mk.first = j->next; if (!j->next) s_mk.last = NULL;
        const int drop = s_mk.quit, slow = s_mk.slow;
        LeaveCriticalSection(&s_mk.m);
        if (drop) j->dropped = 1;
        else {
            if (slow > 0) Sleep((DWORD)slow);
            vk_inp_make(&j->P, &j->sig, j->topo, &j->o, (int)j->refuse, s_mk.text, &t, &j->vs, &j->pipe, &j->ticks);
        }
        EnterCriticalSection(&s_mk.m);
        __atomic_store_n(&j->done, 1u, __ATOMIC_RELEASE);      /* j is the render thread's from here on */
        WakeAllConditionVariable(&s_mk.c);
    }
    LeaveCriticalSection(&s_mk.m);
}
static DWORD WINAPI vk_inp_maker_thread(LPVOID p) { (void)p; vk_inp_maker_loop(); return 0; }
#ifndef STACK_SIZE_PARAM_IS_A_RESERVATION
#define STACK_SIZE_PARAM_IS_A_RESERVATION 0
#endif
static int vk_inp_maker_on(void)
{
    if (s_mk.on >= 0) return s_mk.on;
    const char* e = getenv("HS_GEO_MAKER");
    s_mk.on = !(e && *e == '0');
    if (!s_mk.on) return 0;
    if ((e = getenv("HS_GEO_MAKER_SLOW")) != NULL) s_mk.slow = atoi(e);
    if ((e = getenv("HS_GEO_MAKER_MIX")) != NULL) s_mk.mix = (u32)atoi(e);
    s_mk.text = (char*)malloc(VK_ENG_HLSL_MAX); s_mk.fixed = (char*)malloc(VK_ENG_HLSL_MAX); s_mk.spv = (u32*)malloc((size_t)VK_SPV_WORDS * 4u);
    InitializeCriticalSection(&s_mk.m); InitializeConditionVariable(&s_mk.c);
    int ok = s_mk.text && s_mk.fixed && s_mk.spv;
    if (ok) {
        s_mk.t = CreateThread(NULL, 16u << 20, vk_inp_maker_thread, NULL, STACK_SIZE_PARAM_IS_A_RESERVATION, NULL);     /* the translator and the driver's compiler go deep */
        ok = s_mk.t != NULL;
    }
    s_mk.up = s_mk.on = ok;
    VK_LOG("in place: programs are made %s\n", ok ? "on a thread of their own (HS_GEO_MAKER)" : "at once, the thread for them did not start");
    return s_mk.on;
}

static vk_inp_var* vk_inp_find(vk_eng_pipe* P, const vk_inp_sig* sig)
{
    for (u32 i = 0; i < P->n_inp; i++)
        if (!memcmp(&P->inp[i].sig, sig, sizeof *sig)) return &P->inp[i];
    return NULL;
}
static vk_inp_var* vk_inp_new(vk_eng_pipe* P, const vk_inp_sig* sig)
{
    vk_inp_var* n = (vk_inp_var*)realloc(P->inp, (P->n_inp + 1u) * sizeof *n);
    if (!n) return NULL;
    P->inp = n;
    vk_inp_var* v = &n[P->n_inp++];
    memset(v, 0, sizeof *v);
    v->sig = *sig;
    return v;
}
static int vk_inp_refuse(void)              /* RSX_GEO_REFUSE=<n>: the n-th program fails (a test) */
{
    static int fail = -1; static u32 asked;
    if (fail < 0) { const char* no = getenv("RSX_GEO_REFUSE"); fail = no && atoi(no) > 1 ? atoi(no) : 0; }
    return ++asked == (u32)fail;
}
static void vk_inp_counted(const vk_inp_var* v, u64 ticks)
{
    s_inp.made_qpc += ticks;
    if (v->pipe) s_inp.variants++;
    else { s_inp.failed++; s_inp.state = -1; VK_LOG("in place: a vertex program variant failed; everything is drawn today's way from here on\n"); }
}
static void vk_inp_adopt(vk_inp_var* v)     /* the maker has finished v's job */
{
    vk_inp_job* j = v->job;
    v->vs = j->vs; v->pipe = j->pipe; v->job = NULL;
    if (!j->dropped) vk_inp_counted(v, j->ticks);
    free(j);
}
/* 1: v can be drawn with. 0: not yet, or never. */
static int vk_inp_ready(vk_inp_var* v)
{
    if (v->job && __atomic_load_n(&v->job->done, __ATOMIC_ACQUIRE)) vk_inp_adopt(v);
    return v->pipe != VK_NULL_HANDLE;
}
/* Shutdown begins: what still waits in the queue is dropped, the maker finishes the one it is at and ends. */
static void vk_inp_maker_quit(void)
{
    if (!s_mk.up) return;
    EnterCriticalSection(&s_mk.m); s_mk.quit = 1; WakeAllConditionVariable(&s_mk.c); LeaveCriticalSection(&s_mk.m);
}
/* All of P's jobs finished: before P's modules go. */
static void vk_inp_settle(vk_eng_pipe* P)
{
    for (u32 i = 0; i < P->n_inp; i++) {
        vk_inp_var* v = &P->inp[i];
        if (!v->job) continue;
        EnterCriticalSection(&s_mk.m);
        while (!__atomic_load_n(&v->job->done, __ATOMIC_ACQUIRE)) SleepConditionVariableCS(&s_mk.c, &s_mk.m, INFINITE);
        LeaveCriticalSection(&s_mk.m);
        vk_inp_adopt(v);
    }
}
static vk_inp_var* vk_inp_ask(vk_eng_pipe* P, u32 topo_idx, const vk_inp_sig* sig)
{
    vk_inp_job* j = (vk_inp_job*)calloc(1, sizeof *j);
    if (!j || !vk_eng_shared_get(P, 1, &j->o)) { free(j); return NULL; }
    vk_inp_var* v = vk_inp_new(P, sig);
    if (!v) { free(j); return NULL; }
    j->P = *P; j->sig = *sig; j->topo = topo_idx; j->refuse = (u32)vk_inp_refuse(); j->o.quiet = 1;
    v->job = j;
    EnterCriticalSection(&s_mk.m);
    if (s_mk.last) s_mk.last->next = j; else s_mk.first = j;
    s_mk.last = j;
    WakeAllConditionVariable(&s_mk.c);
    LeaveCriticalSection(&s_mk.m);
    return v;
}

static VkPipeline vk_inp_variant(vk_eng_pipe* P, u32 topo_idx)
{
    vk_inp_sig sig;
    vk_inp_sig_of(s_inp.d, topo_idx, &sig);
    vk_inp_var* v = vk_inp_find(P, &sig);
    if (v && v->job) return vk_inp_ready(v) ? v->pipe : VK_NULL_HANDLE;
    if (v) return v->pipe;
    static char* text; static char* fixed;
    if (!text) { text = (char*)malloc(VK_ENG_HLSL_MAX); fixed = (char*)malloc(VK_ENG_HLSL_MAX); }
    vk_eng_shared o;
    if (!text || !fixed || !(v = vk_inp_new(P, &sig))) return VK_NULL_HANDLE;
    vk_eng_tr t = { rsx_hlsl_to_spirv, s_g.spv, fixed, s_g.log, sizeof s_g.log, 0u };
    u64 ticks = 0;
    if (vk_eng_shared_get(P, 1, &o)) vk_inp_make(P, &sig, topo_idx, &o, vk_inp_refuse(), text, &t, &v->vs, &v->pipe, &ticks);
    vk_inp_counted(v, ticks);
    return v->pipe;
}
static void vk_inp_release_pipe(vk_eng_pipe* P)
{
    for (u32 i = 0; i < P->n_inp; i++) {
        if (P->inp[i].pipe) pvkDestroyPipeline(s_vk.device, P->inp[i].pipe, NULL);
        if (P->inp[i].vs) pvkDestroyShaderModule(s_vk.device, P->inp[i].vs, NULL);
    }
    free(P->inp); free(P->vs_text);
    P->inp = NULL; P->vs_text = NULL; P->n_inp = 0;
}

/* ---- the import ---- */
/* The arena is only reserved, and each 64 KB are committed at their first touch (port/main.cpp). The driver locks the
 * pages it imports, so all of them must exist: the first run got VK_ERROR_OUT_OF_DEVICE_MEMORY without this. Only what
 * is still reserved is committed; pages in use keep their bytes and their protection. */
static u64 vk_inp_commit(u8* host, u64 bytes)
{
    u64 made = 0;
#ifdef _WIN32
    for (u8* p = host; p < host + bytes;) {
        MEMORY_BASIC_INFORMATION mi;
        if (!VirtualQuery(p, &mi, sizeof mi)) break;
        u8* end = (u8*)mi.BaseAddress + mi.RegionSize;
        if (end > host + bytes) end = host + bytes;
        if (mi.State == MEM_RESERVE) {
            if (!VirtualAlloc(p, (SIZE_T)(end - p), MEM_COMMIT, PAGE_READWRITE)) { VK_LOG("in place: could not commit %llu KB\n", (unsigned long long)(end - p) >> 10); break; }
            made += (u64)(end - p);
        }
        p = end;
    }
#else
    (void)host; (void)bytes;
#endif
    return made;
}
static int vk_inp_import(void* host, VkDeviceSize bytes)
{
    const VkExternalMemoryHandleTypeFlagBits ht = VK_EXTERNAL_MEMORY_HANDLE_TYPE_HOST_ALLOCATION_BIT_EXT;
    VkExternalMemoryBufferCreateInfo xb = { .sType = VK_STRUCTURE_TYPE_EXTERNAL_MEMORY_BUFFER_CREATE_INFO, .handleTypes = ht };
    VkBufferCreateInfo bci = { .sType = VK_STRUCTURE_TYPE_BUFFER_CREATE_INFO, .pNext = &xb, .size = bytes,
                               .usage = VK_BUFFER_USAGE_STORAGE_BUFFER_BIT | VK_BUFFER_USAGE_INDEX_BUFFER_BIT | VK_BUFFER_USAGE_TRANSFER_SRC_BIT,
                               .sharingMode = VK_SHARING_MODE_EXCLUSIVE };
    VK_CHECK(pvkCreateBuffer(s_vk.device, &bci, NULL, &s_inp.loc), "vkCreateBuffer(import)");
    VkMemoryRequirements req;
    pvkGetBufferMemoryRequirements(s_vk.device, s_inp.loc, &req);
    VkMemoryHostPointerPropertiesEXT hp = { .sType = VK_STRUCTURE_TYPE_MEMORY_HOST_POINTER_PROPERTIES_EXT };
    VK_CHECK(s_inp.hostptr(s_vk.device, ht, host, &hp), "vkGetMemoryHostPointerPropertiesEXT");
    u32 type;
    if (req.size > bytes || vk_find_memory_type(req.memoryTypeBits & hp.memoryTypeBits, VK_MEMORY_PROPERTY_HOST_COHERENT_BIT, &type)) {
        VK_LOG("in place: no coherent memory type for the import (buffer needs %llu, types %x and %x)\n",
               (unsigned long long)req.size, req.memoryTypeBits, hp.memoryTypeBits);
        return -1;
    }
    VkImportMemoryHostPointerInfoEXT im = { .sType = VK_STRUCTURE_TYPE_IMPORT_MEMORY_HOST_POINTER_INFO_EXT,
                                            .handleType = ht, .pHostPointer = host };
    VkMemoryAllocateInfo mai = { .sType = VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_INFO, .pNext = &im,
                                 .allocationSize = bytes, .memoryTypeIndex = type };
    VK_CHECK(pvkAllocateMemory(s_vk.device, &mai, NULL, &s_inp.loc_mem), "vkAllocateMemory(import)");
    VK_CHECK(pvkBindBufferMemory(s_vk.device, s_inp.loc, s_inp.loc_mem, 0), "vkBindBufferMemory(import)");
    return 0;
}

static void vk_inp_write_set(VkDescriptorSet set, VkBuffer geometry)
{
    VkDescriptorBufferInfo bi[4] = { { geometry, 0, VK_WHOLE_SIZE }, { s_inp.raw.buf ? s_inp.raw.buf : geometry, 0, VK_WHOLE_SIZE }, { s_inp.chk.buf, 0, VK_WHOLE_SIZE }, { s_inp.res.buf, 0, VK_WHOLE_SIZE } };
    VkWriteDescriptorSet w[4];
    for (u32 i = 0; i < 4; i++)
        w[i] = (VkWriteDescriptorSet){ .sType = VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET, .dstSet = set, .dstBinding = i,
                                       .descriptorCount = 1, .descriptorType = VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, .pBufferInfo = &bi[i] };
    pvkUpdateDescriptorSets(s_vk.device, s_inp.check ? 4u : 2u, w, 0, NULL);
}

/* HS_GEO_WALK=1: the GPU copies the imported range, a megabyte a submission, each one written to the log (and the log to
 * the drive) before it is read: if one ends the program, its number is the last thing in the log. */
extern unsigned ps3_gpu_range_check(const char* when);              /* runtime/spu/spu_vm_pagemap.c */
extern void ps3_gpu_range_granted(void);
static void vk_eng_inplace_walk(void* user, const char* when)
{
    (void)user;
    static VkCommandPool pool; static VkCommandBuffer cb; static VkFence fence; static vk_buffer to; static int bad;
    if (!s_inp.loc || bad) return;
    if (!pool) {
        VkCommandPoolCreateInfo pci = { .sType = VK_STRUCTURE_TYPE_COMMAND_POOL_CREATE_INFO, .flags = VK_COMMAND_POOL_CREATE_RESET_COMMAND_BUFFER_BIT, .queueFamilyIndex = s_vk.queue_family };
        VkFenceCreateInfo fi = { .sType = VK_STRUCTURE_TYPE_FENCE_CREATE_INFO };
        bad = 1;
        if (pvkCreateCommandPool(s_vk.device, &pci, NULL, &pool) != VK_SUCCESS || pvkCreateFence(s_vk.device, &fi, NULL, &fence) != VK_SUCCESS) return;
        VkCommandBufferAllocateInfo ai = { .sType = VK_STRUCTURE_TYPE_COMMAND_BUFFER_ALLOCATE_INFO, .commandPool = pool, .level = VK_COMMAND_BUFFER_LEVEL_PRIMARY, .commandBufferCount = 1 };
        if (pvkAllocateCommandBuffers(s_vk.device, &ai, &cb) != VK_SUCCESS || vk_create_host_buffer(&to, 1u << 20, VK_BUFFER_USAGE_TRANSFER_DST_BIT)) return;
        bad = 0;
    }
    LARGE_INTEGER t0, t1; QueryPerformanceCounter(&t0);
    u32 mb = 0, other = 0;
    fprintf(stderr, "[geo-walk] %s: the GPU reads megabyte", when);
    for (; mb < VK_INP_LOCAL_BYTES >> 20; mb++) {
        fprintf(stderr, " %u", mb); fflush(stderr);
        VkCommandBufferBeginInfo bi = { .sType = VK_STRUCTURE_TYPE_COMMAND_BUFFER_BEGIN_INFO, .flags = VK_COMMAND_BUFFER_USAGE_ONE_TIME_SUBMIT_BIT };
        VkBufferCopy c = { (VkDeviceSize)mb << 20, 0, 1u << 20 };
        VkMemoryBarrier b = { .sType = VK_STRUCTURE_TYPE_MEMORY_BARRIER, .srcAccessMask = VK_ACCESS_TRANSFER_WRITE_BIT, .dstAccessMask = VK_ACCESS_HOST_READ_BIT };
        VkSubmitInfo si = { .sType = VK_STRUCTURE_TYPE_SUBMIT_INFO, .commandBufferCount = 1, .pCommandBuffers = &cb };
        if (pvkBeginCommandBuffer(cb, &bi) != VK_SUCCESS) break;
        pvkCmdCopyBuffer(cb, s_inp.loc, to.buf, 1, &c);
        pvkCmdPipelineBarrier(cb, VK_PIPELINE_STAGE_TRANSFER_BIT, VK_PIPELINE_STAGE_HOST_BIT, 0, 1, &b, 0, NULL, 0, NULL);
        if (pvkEndCommandBuffer(cb) != VK_SUCCESS || pvkResetFences(s_vk.device, 1, &fence) != VK_SUCCESS || vk_queue_submit(&si, fence) != VK_SUCCESS) break;
        if (pvkWaitForFences(s_vk.device, 1, &fence, VK_TRUE, 2000000000ull) != VK_SUCCESS) { bad = 1; fprintf(stderr, " NO ANSWER in 2 s"); break; }
        for (u32 at = 0; at < 1u << 20; at += 65536u) other += memcmp((u8*)to.ptr + at, vm_base + VK_INP_LOCAL_EA + (mb << 20) + at, 64) != 0;
    }
    QueryPerformanceCounter(&t1);
    fprintf(stderr, "\n[geo-walk] %s: %u of %u MB read in %.1f ms; %u of %u samples other than the CPU sees them (the game may have written meanwhile)\n",
            when, mb, VK_INP_LOCAL_BYTES >> 20, (double)(t1.QuadPart - t0.QuadPart) / rsx_vk_qpc_per_ms(), other, mb * 16u);
    fflush(stderr);
}
static int vk_eng_inplace_ready(void* user)
{
    (void)user;
    if (s_inp.state) return s_inp.state > 0;
    s_inp.state = -1;
    const char* no = getenv("RSX_GEO_REFUSE");        /* a test: 1 = as if the card refused the memory, <n> > 1 = as if program n failed */
    if (no && atoi(no) == 1) { VK_LOG("in place: REFUSED (a test); geometry goes today's way\n"); return 0; }
    if (!vk_inp_want() || !s_inp.dev_ok || !vk_inp_set_layout() || !vm_base || !vk_eb_on()) {
        VK_LOG("in place: not available (device %d, layout %d, batching %d)\n", s_inp.dev_ok, s_inp.set_layout != VK_NULL_HANDLE, s_eb.on);
        return 0;
    }
    { const u64 made = vk_inp_commit(vm_base + VK_INP_LOCAL_EA, VK_INP_LOCAL_BYTES);
      if (made) VK_LOG("in place: %llu MB of the local memory had never been touched and are committed now\n", (unsigned long long)(made >> 20)); }
    if (vk_inp_import(vm_base + VK_INP_LOCAL_EA, VK_INP_LOCAL_BYTES)) { VK_LOG("in place: the card did not take the local memory; geometry goes today's way\n"); return 0; }
    ps3_gpu_range_granted();        /* the driver has just given every page its rights */
    { const char* e = getenv("HS_GEO_RIGHTS"); const char* w = getenv("HS_GEO_WALK");
      if (ps3_gpu_range_check("after the import") && !(e && *e == '2')) { VK_LOG("in place: REFUSED, the GPU may not read every page; geometry goes today's way\n"); return 0; }
      if (w && *w == '1') vk_eng_inplace_walk(user, "after the import"); }
    if (s_inp.check &&
        (vk_create_host_buffer(&s_inp.chk, (VkDeviceSize)VK_INP_CHK_SLOT * VK_EB_SLOTS_MAX, VK_BUFFER_USAGE_STORAGE_BUFFER_BIT) || !s_inp.chk.coherent ||
         vk_create_host_buffer(&s_inp.res, 65536u, VK_BUFFER_USAGE_STORAGE_BUFFER_BIT) || !s_inp.res.coherent)) return 0;
    if (s_inp.check) memset(s_inp.res.ptr, 0, 65536u);
    if (vk_create_host_buffer(&s_inp.raw, (VkDeviceSize)VK_INP_RAW_SLOT * VK_EB_SLOTS_MAX, VK_BUFFER_USAGE_STORAGE_BUFFER_BIT | VK_BUFFER_USAGE_INDEX_BUFFER_BIT) || !s_inp.raw.coherent ||
        vk_create_host_buffer(&s_inp.quads, (VkDeviceSize)VK_INP_QUADS * 24u, VK_BUFFER_USAGE_INDEX_BUFFER_BIT) || !s_inp.quads.coherent) return 0;
    for (u32 q = 0; q < VK_INP_QUADS; q++) {       /* rsx_draw_engine_write_topology_indices, QUADS */
        static const u32 at[6] = { 0, 1, 2, 2, 3, 0 };
        for (u32 i = 0; i < 6; i++) ((u32*)s_inp.quads.ptr)[q * 6u + i] = q * 4u + at[i];
    }
    VkDescriptorPoolSize ps = { VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, 8 };
    VkDescriptorPoolCreateInfo pci = { .sType = VK_STRUCTURE_TYPE_DESCRIPTOR_POOL_CREATE_INFO, .maxSets = 2, .poolSizeCount = 1, .pPoolSizes = &ps };
    VK_CHECK(pvkCreateDescriptorPool(s_vk.device, &pci, NULL, &s_inp.pool), "vkCreateDescriptorPool(in place)");
    VkDescriptorSetLayout two[2] = { s_inp.set_layout, s_inp.set_layout };
    VkDescriptorSet got[2];
    VkDescriptorSetAllocateInfo dai = { .sType = VK_STRUCTURE_TYPE_DESCRIPTOR_SET_ALLOCATE_INFO, .descriptorPool = s_inp.pool,
                                        .descriptorSetCount = 2, .pSetLayouts = two };
    if (pvkAllocateDescriptorSets(s_vk.device, &dai, got) != VK_SUCCESS) return 0;
    s_inp.set = got[0]; s_inp.sweep_set = got[1];
    vk_inp_write_set(s_inp.set, s_inp.loc);
    s_inp.state = 1;
    VK_LOG("in place: local memory imported, %u MB at 0x%08X%s\n", VK_INP_LOCAL_BYTES >> 20, VK_INP_LOCAL_EA,
           s_inp.check ? "; CHECK MODE: the picture comes from the converted copies" : "");
    return 1;
}

/* The game's bytes of a draw's main memory arrays, copied into the current batch slot's buffer; a[]: the addresses for
 * the shader. Called with the batch settled, so the copy lives as long as the draw. at: where each range went. */
static u32 vk_inp_raw_need(const rsx_be_inplace* d)
{
    u32 n = 0;
    for (u32 i = 0; i < d->n_raw; i++) n += (d->range[i].bytes + 31u) & ~15u;
    return n;
}
static int vk_inp_raw_put(const rsx_be_inplace* d, u32* a, u32* at)
{
    memcpy(a, d->addr, sizeof d->addr);
    if (!d->n_raw) return 1;
    if (s_inp_raw_head + vk_inp_raw_need(d) > VK_INP_RAW_SLOT) { s_inp.raw_full++; return 0; }
    const u32 slot0 = VK_INP_RAW_SLOT * (u32)s_ebs_cur;
    for (u32 i = 0; i < d->n_raw; i++) {
        at[i] = slot0 + (u32)s_inp_raw_head;
        memcpy((u8*)s_inp.raw.ptr + at[i], d->range[i].p, d->range[i].bytes);
        s_inp_raw_head += (d->range[i].bytes + 31u) & ~15u;
        s_inp.raw_bytes += d->range[i].bytes;
    }
    for (u32 k = 0; k < d->nslots; k++)
        if (d->raw[k]) a[k] = (a[k] & 0xFC000000u) | (((a[k] & 0x3FFFFFFu) + (at[d->raw[k] - 1u] >> 2)) & 0x3FFFFFFu);
    s_inp.raw_draws++;
    return 1;
}

/* ---- the check ---- */
static VkPipeline vk_inp_check_pipe(const rsx_be_inplace* d, VkRenderPass rp)
{
    vk_inp_sig sig;
    memset(&sig, 0, sizeof sig);
    sig.nslots = (u8)d->nslots;
    for (u32 k = 0; k < d->nslots; k++) sig.fmt[k] = (u8)(d->type[k] | d->size[k] << 4 | (d->raw[k] ? 128u : 0u));
    for (u32 i = 0; i < s_inp.n_chkp; i++)
        if (s_inp.chkp[i].rp == rp && !memcmp(&s_inp.chkp[i].sig, &sig, sizeof sig)) return s_inp.chkp[i].pipe;
    if (s_inp.n_chkp >= 256u) return VK_NULL_HANDLE;
    const u32 at = s_inp.n_chkp++;
    s_inp.chkp[at].sig = sig; s_inp.chkp[at].rp = rp;
    static char text[32768];
    size_t o = (size_t)snprintf(text, sizeof text, "%s%s", kInpHelpers, kInpCheckTail);
    for (u32 k = 0; k < d->nslots; k++) {
        o += (size_t)vk_inp_put_fetch(text + o, sizeof text - o, k, sig.fmt[k], "_v");
        o += (size_t)snprintf(text + o, sizeof text - o, "    _cmp(_vi, _id, %uu, _v);\n", k);
    }
    snprintf(text + o, sizeof text - o, "    CkOut _o; _o.pos = float4(0, 0, 0, 1); _o.psz = 1.0; return _o;\n}\n");
    if (vk_eng_translate(text, RSX_SHADER_STAGE_VERTEX, &s_inp.chkp[at].vs)) return VK_NULL_HANDLE;
    u32 marked;
    const u32 bare = vk_inp_unmarked(s_g.spv, s_eng_words, &marked);
    if (bare || at < 2u)
        VK_LOG("in place: check program %u, %u exact float operations marked, %u NOT marked%s\n", at, marked, bare, bare ? " (WRONG)" : "");
    VkPipelineShaderStageCreateInfo st = { .sType = VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO,
                                           .stage = VK_SHADER_STAGE_VERTEX_BIT, .module = s_inp.chkp[at].vs, .pName = "main" };
    VkPipelineVertexInputStateCreateInfo vi = { .sType = VK_STRUCTURE_TYPE_PIPELINE_VERTEX_INPUT_STATE_CREATE_INFO };
    VkPipelineInputAssemblyStateCreateInfo ia = { .sType = VK_STRUCTURE_TYPE_PIPELINE_INPUT_ASSEMBLY_STATE_CREATE_INFO,
                                                  .topology = VK_PRIMITIVE_TOPOLOGY_POINT_LIST };
    VkPipelineRasterizationStateCreateInfo ras = { .sType = VK_STRUCTURE_TYPE_PIPELINE_RASTERIZATION_STATE_CREATE_INFO,
                                                   .rasterizerDiscardEnable = VK_TRUE, .lineWidth = 1.0f };
    VkGraphicsPipelineCreateInfo gci = { .sType = VK_STRUCTURE_TYPE_GRAPHICS_PIPELINE_CREATE_INFO, .stageCount = 1, .pStages = &st,
                                         .pVertexInputState = &vi, .pInputAssemblyState = &ia, .pRasterizationState = &ras,
                                         .layout = vk_inp_layout(0, s_g.set_layout), .renderPass = rp, .subpass = 0 };
    if (pvkCreateGraphicsPipelines(s_vk.device, VK_NULL_HANDLE, 1, &gci, NULL, &s_inp.chkp[at].pipe) != VK_SUCCESS) {
        VK_LOG("in place: a check pipeline failed\n");
        s_inp.chkp[at].pipe = VK_NULL_HANDLE;
    }
    return s_inp.chkp[at].pipe;
}

static void vk_inp_check_record(VkPipeline p, VkDescriptorSet set, const vk_inp_push* pc, u32 n)
{
    pvkCmdBindPipeline(s_vk.cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, p);
    pvkCmdBindDescriptorSets(s_vk.cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, s_inp.layout[0], 1, 1, &set, 0, NULL);
    pvkCmdPushConstants(s_vk.cmd, s_inp.layout[0], VK_SHADER_STAGE_VERTEX_BIT, 0, sizeof *pc, pc);
    pvkCmdDraw(s_vk.cmd, n, 1, 0, 0);
    s_dyn.valid = 0;                /* the game's pipeline and dynamic state are set again by the next draw */
}

/* All inputs of every format, 65536 vertices each, through the same decode text: the 16-bit formats see every
 * value in every component, the bytes too; CMP sees every x, y and z; floats see a spread of bit patterns. */
static void vk_inp_sweep(void)
{
    const u32 N = 65536u, types = 7u;
    s_inp.swept = 1;
    if (vk_create_host_buffer(&s_inp.sweep_src, (VkDeviceSize)N * 16u * types, VK_BUFFER_USAGE_STORAGE_BUFFER_BIT)) return;
    u8* src = (u8*)s_inp.sweep_src.ptr;
    u8* ex = (u8*)s_inp.chk.ptr + (VkDeviceSize)VK_INP_CHK_SLOT * (u32)s_ebs_cur;
    float* row = (float*)malloc((size_t)N * 16u);
    u8* gen = (u8*)malloc((size_t)N * 16u);
    if (!row || !gen) { free(row); free(gen); return; }
    vk_inp_write_set(s_inp.sweep_set, s_inp.sweep_src.buf);
    u32 made = 0;
    for (u32 type = 1; type <= types; type++) {
        u32 r = 0x9E3779B9u * type;
        for (u32 i = 0; i < N; i++) {
            u8* p = gen + i * 16u;
            u32 w[4];
            for (u32 k = 0; k < 4; k++) { r ^= r << 13; r ^= r >> 17; r ^= r << 5; w[k] = r; }
            if (type == 6u) w[0] = (i & 0x7FFu) | (((i * 5u + (i >> 11)) & 0x7FFu) << 11) | ((i & 0x3FFu) << 22);
            else if (type == 4u || type == 7u) w[0] = (i & 255u) | ((i >> 8) << 8) | (((i + 85u) & 255u) << 16) | (((i >> 8) ^ 255u) << 24);
            else if (type != 2u) { w[0] = i | ((i ^ 0xFFFFu) << 16); w[1] = ((i + 0x5555u) & 0xFFFFu) | (((i * 3u) & 0xFFFFu) << 16); }
            for (u32 k = 0; k < 4; k++) { p[k * 4] = (u8)(w[k] >> 24); p[k * 4 + 1] = (u8)(w[k] >> 16); p[k * 4 + 2] = (u8)(w[k] >> 8); p[k * 4 + 3] = (u8)w[k]; }
        }
        memcpy(src + (size_t)(type - 1u) * N * 16u, gen, (size_t)N * 16u);
        for (u32 size = 1; size <= 4u; size++) {
            const VkDeviceSize at = (s_inp_chk_head + 15u) & ~(VkDeviceSize)15u;
            if (at + N * 16u > VK_INP_CHK_SLOT) { s_inp.no_room++; continue; }
            for (u32 i = 0; i < N; i++) rsx_vertex_decode_element(type, size, gen + i * 16u, row + i * 4u);
            memcpy(ex + at, row, (size_t)N * 16u);
            s_inp_chk_head = at + N * 16u;
            rsx_be_inplace d;
            memset(&d, 0, sizeof d);
            d.nslots = 1; d.type[0] = (u8)type; d.size[0] = (u8)size;
            const VkPipeline p = vk_inp_check_pipe(&d, s_dp.rp);
            if (!p) continue;
            vk_inp_push pc;
            memset(&pc, 0, sizeof pc);
            pc.a[0] = ((type - 1u) * N * 16u >> 2) | (16u >> 2) << 26;
            pc.x[0] = (u32)(VK_INP_CHK_SLOT * (u32)s_ebs_cur + at); pc.x[1] = 0xFFFFFFFFu; pc.x[2] = 16u;
            pc.x[3] = 0xF0000000u | type << 4 | size;
            vk_inp_check_record(p, s_inp.sweep_set, &pc, N);
            s_inp.check_verts += N; made++;
        }
    }
    free(row); free(gen);
    VK_LOG("in place: sweep of all inputs recorded, %u formats of 28, %u vertices each\n", made, N);
}

static void vk_eng_check_inplace(void* user, const rsx_be_inplace* d, const void* expected, u32 stride, const u32* ids, u32 n)
{
    (void)user;
    if (s_inp.state != 1 || !s_inp.check || !n) return;
    if (!s_dp.open || !vk_eb_active()) { s_inp.no_pass++; return; }     /* the draw just before filled the batch */
    if (!s_inp.swept) vk_inp_sweep();
    const u32 slot0 = VK_INP_CHK_SLOT * (u32)s_ebs_cur;
    const VkDeviceSize eat = (s_inp_chk_head + 15u) & ~(VkDeviceSize)15u, iat = eat + (VkDeviceSize)n * stride;
    if (iat + (VkDeviceSize)n * 4u > VK_INP_CHK_SLOT) { s_inp.no_room++; return; }
    const VkPipeline p = vk_inp_check_pipe(d, s_dp.rp);
    if (!p) { s_inp.failed++; return; }
    vk_inp_push pc;
    memset(&pc, 0, sizeof pc);
    u32 at[RSX_BE_INPLACE_RANGES];
    if (!vk_inp_raw_put(d, pc.a, at)) return;
    memcpy((u8*)s_inp.chk.ptr + slot0 + eat, expected, (size_t)n * stride);
    memcpy((u8*)s_inp.chk.ptr + slot0 + iat, ids, (size_t)n * 4u);
    s_inp_chk_head = iat + (VkDeviceSize)n * 4u;
    s_inp.serial = (s_inp.serial + 1u) & 0x0FFFFFFFu;
    static int plant = -1;
    if (plant < 0) { const char* e = getenv("PS3RECOMP_ENG_GEO_PLANT"); plant = e && *e == '1'; }
    if (plant && s_inp.serial % 100000u == 0) { ((u8*)s_inp.chk.ptr)[slot0 + eat] ^= 1u; s_inp.planted++; }
    s_inp.info[s_inp.serial & 4095u].serial = s_inp.serial; s_inp.info[s_inp.serial & 4095u].d = *d;
    pc.x[0] = slot0 + (u32)eat; pc.x[1] = slot0 + (u32)iat; pc.x[2] = stride; pc.x[3] = s_inp.serial;
    vk_inp_check_record(p, s_inp.set, &pc, n);
    s_inp.checks++; s_inp.check_verts += n;
}

/* Called about once a second. The GPU's counters may trail the CPU's by the batches still in flight. */
static void vk_eng_inplace_report(void* user)
{
    (void)user;
    if (s_inp.state != 1) return;
    static u32 told;
    const volatile u32* r = (const volatile u32*)s_inp.res.ptr;
    fprintf(stderr, "[geo-vk] variants %llu, failed %llu", (unsigned long long)s_inp.variants, (unsigned long long)s_inp.failed);
    fprintf(stderr, "; raw copies %llu draws, %llu KB, no room %llu", (unsigned long long)s_inp.raw_draws, (unsigned long long)(s_inp.raw_bytes >> 10), (unsigned long long)s_inp.raw_full);
    if (s_inp.check)
        fprintf(stderr, "; checked %llu draws, %llu vertices recorded, %u run on the GPU (low 32 bits), not checked %llu (batch full) %llu (no room), "
                        "planted %llu, MISMATCHES %u",
                (unsigned long long)s_inp.checks, (unsigned long long)s_inp.check_verts, r[1], (unsigned long long)s_inp.no_pass,
                (unsigned long long)s_inp.no_room, (unsigned long long)s_inp.planted, r[0]);
    fprintf(stderr, "\n");
    for (; s_inp.check && told < r[0] && told < VK_INP_RECS; told++) {
        const volatile u32* q = r + 16u + told * VK_INP_REC;
        if (told >= 40u) continue;
        const u32 ser = q[0], slot = q[3] & 15u;
        if (ser >= 0xF0000000u) {
            fprintf(stderr, "[geo-vk] MISMATCH sweep type %u size %u input %u: got %08X %08X %08X %08X expected %08X %08X %08X %08X\n",
                    (ser >> 4) & 15u, ser & 15u, q[1], q[4], q[5], q[6], q[7], q[8], q[9], q[10], q[11]);
            continue;
        }
        const rsx_be_inplace* d = &s_inp.info[ser & 4095u].d;
        const int known = s_inp.info[ser & 4095u].serial == ser;
        const u32 rel = known ? ((d->addr[slot] & 0x3FFFFFFu) << 2) + q[2] * ((d->addr[slot] >> 26) << 2) : 0u;
        const u32 ea = !known ? 0u : d->raw[slot] ? d->range[d->raw[slot] - 1u].ea + (rel & 0xFFFFFFFu) : VK_INP_LOCAL_EA + rel;
        float now[4] = { 0, 0, 0, 0 }; u32 nw[4];
        if (known) rsx_vertex_decode_element(d->type[slot], d->size[slot], vm_base + ea, now);
        memcpy(nw, now, 16);
        fprintf(stderr, "[geo-vk] MISMATCH draw %u vertex %u slot %u type %u size %u at %08X: got %08X %08X %08X %08X expected %08X %08X %08X %08X; memory now %s\n",
                ser, q[2], slot, known ? d->type[slot] : 0u, known ? d->size[slot] : 0u, ea, q[4], q[5], q[6], q[7], q[8], q[9], q[10], q[11],
                !known ? "unknown" : (nw[0] == q[4] && nw[1] == q[5] && nw[2] == q[6] && nw[3] == q[7]) ? "= got (REWRITTEN after the draw)"
                       : (nw[0] == q[8] && nw[1] == q[9] && nw[2] == q[10] && nw[3] == q[11]) ? "= expected (DECODE differs)" : "= neither");
    }
}

static int vk_eng_inplace_cold(void* user)
{
    (void)user;
    if (!s_e2.pipeline) return 0;
    vk_eng_pipe* P = &s_epipe[s_e2.pipeline - 1u];
    if (P->inp_asked || P->n_inp) return 0;
    P->inp_asked = 1;
    return 1;
}
static int vk_eng_inplace_have(void* user, u32 pipeline, rsx_topology topology, const rsx_be_inplace* d)
{
    (void)user;
    if (s_inp.state != 1 || !pipeline || pipeline > VK_ENG_MAX_PIPE || !vk_inp_maker_on()) return 1;
    vk_eng_pipe* P = &s_epipe[pipeline - 1u];
    if (d->nslots != P->nslots) return 1;           /* vk_eng_draw_inplace counts it as failed, as ever */
    vk_inp_sig sig;
    s_inp.streamed_list = 0;
    vk_inp_sig_of(d, (u32)topology - 1u, &sig);
    vk_inp_var* v = vk_inp_find(P, &sig);
    if (!v && !(v = vk_inp_ask(P, (u32)topology - 1u, &sig))) return 0;
    if (s_mk.mix && ++s_mk.mixed % s_mk.mix == 0u) return 0;
    return vk_inp_ready(v);
}
static void vk_eng_warm_inplace(void* user, rsx_topology topology, const rsx_be_inplace* d)
{
    (void)user;
    if (s_inp.state != 1 || !s_e2.pipeline || d->nslots != s_epipe[s_e2.pipeline - 1u].nslots) return;
    if (vk_inp_maker_on()) { (void)vk_eng_inplace_have(user, s_e2.pipeline, topology, d); return; }
    s_inp.d = d; s_inp.streamed_list = 0;
    vk_inp_variant(&s_epipe[s_e2.pipeline - 1u], (u32)topology - 1u);
    s_inp.d = NULL;
}
static void vk_eng_inplace_counts(void* user, u64 out[6])
{
    (void)user;
    out[0] = s_inp.raw_bytes; out[1] = s_inp.checks; out[2] = s_inp.res.ptr ? ((const volatile u32*)s_inp.res.ptr)[0] : 0u;
    out[3] = s_inp.variants; out[4] = s_inp.made_qpc; out[5] = s_inp.failed;
}

static void vk_eng_draw_inplace(void* user, rsx_topology topology, const rsx_be_inplace* d, const u32* list, u32 n_list)
{
    static const u8 none[256];      /* vk_eng_draw wants a vertex: it streams this one, which nothing reads */
    if (!s_inp.set || !s_e2.pipeline) return;       /* set, not state: a draw handed over before a program failed is still drawn (rsx_be_stage.h) */
    const u32 stride = s_epipe[s_e2.pipeline - 1u].stride;
    if (stride > sizeof none || d->nslots != s_epipe[s_e2.pipeline - 1u].nslots) { s_inp.failed++; return; }
    if (d->n_raw) {     /* room first: vk_eng_draw may still open a new batch, which has an empty buffer */
        const u32 need = vk_inp_raw_need(d);
        if (need > VK_INP_RAW_SLOT) { s_inp.raw_full++; return; }
        if (s_inp_raw_head + need > VK_INP_RAW_SLOT) vk_eng_flush();
    }
    s_inp.d = d; s_inp.streamed_list = list != NULL;
    if (list) vk_eng_draw(user, RSX_TOPOLOGY_TRIANGLES, none, 1u, stride, list, n_list);
    else { s_res.on = 1; s_res.voff = s_res.ioff = 0; vk_eng_draw(user, topology, none, 1u, stride, NULL, 0u); s_res.on = 0; }
    s_inp.d = NULL;
}

/* vk_eng_draw's last step for such a draw: addresses, set 1, the draw itself. */
static void vk_inp_issue(VkPipelineLayout layout, VkBuffer list_buf, VkDeviceSize list_off, u32 list_count)
{
    const rsx_be_inplace* d = s_inp.d;
    vk_inp_push pc;
    memset(&pc, 0, sizeof pc);
    u32 at[RSX_BE_INPLACE_RANGES];
    if (!vk_inp_raw_put(d, pc.a, at)) return;
    pvkCmdBindDescriptorSets(s_vk.cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, layout, 1, 1, &s_inp.set, 0, NULL);
    pvkCmdPushConstants(s_vk.cmd, layout, VK_SHADER_STAGE_VERTEX_BIT, 0, sizeof pc, &pc);
    if (s_inp.streamed_list) {
        pvkCmdBindIndexBuffer(s_vk.cmd, list_buf, list_off, VK_INDEX_TYPE_UINT32);
        s_dyn.ib_ok = 0;
        pvkCmdDrawIndexed(s_vk.cmd, list_count, 1, 0, 0, 0);
    } else if (d->quads) {
        pvkCmdBindIndexBuffer(s_vk.cmd, s_inp.quads.buf, 0, VK_INDEX_TYPE_UINT32);
        s_dyn.ib_ok = 0;
        pvkCmdDrawIndexed(s_vk.cmd, d->count / 4u * 6u, 1, 0, (int32_t)d->first, 0);
    } else if (d->indexed) {
        if (d->index_raw) pvkCmdBindIndexBuffer(s_vk.cmd, s_inp.raw.buf, at[d->index_raw - 1u], VK_INDEX_TYPE_UINT16);
        else pvkCmdBindIndexBuffer(s_vk.cmd, s_inp.loc, d->index_offset, VK_INDEX_TYPE_UINT16);
        s_dyn.ib_ok = 0;
        pvkCmdDrawIndexed(s_vk.cmd, d->count, 1, 0, 0, 0);
    } else {
        pvkCmdDraw(s_vk.cmd, d->count, 1, d->first, 0);
    }
}

static void vk_inp_shutdown(void)
{
    if (s_mk.up) {              /* the pipelines are gone, and with them every job */
        vk_inp_maker_quit();
        WaitForSingleObject(s_mk.t, INFINITE); CloseHandle(s_mk.t);
        DeleteCriticalSection(&s_mk.m);
        free(s_mk.text); free(s_mk.fixed); free(s_mk.spv);
        memset(&s_mk, 0, sizeof s_mk); s_mk.on = -1;
    }
    if (!s_vk.device) return;
    for (u32 i = 0; i < s_inp.n_chkp; i++) {
        if (s_inp.chkp[i].pipe) pvkDestroyPipeline(s_vk.device, s_inp.chkp[i].pipe, NULL);
        if (s_inp.chkp[i].vs) pvkDestroyShaderModule(s_vk.device, s_inp.chkp[i].vs, NULL);
    }
    for (u32 i = 0; i < 2u; i++) if (s_inp.layout[i]) pvkDestroyPipelineLayout(s_vk.device, s_inp.layout[i], NULL);
    if (s_inp.pool) pvkDestroyDescriptorPool(s_vk.device, s_inp.pool, NULL);
    if (s_inp.loc) pvkDestroyBuffer(s_vk.device, s_inp.loc, NULL);
    if (s_inp.loc_mem) pvkFreeMemory(s_vk.device, s_inp.loc_mem, NULL);     /* the guest's memory itself stays */
    vk_destroy_buffer(&s_inp.chk); vk_destroy_buffer(&s_inp.res); vk_destroy_buffer(&s_inp.sweep_src);
    vk_destroy_buffer(&s_inp.raw); vk_destroy_buffer(&s_inp.quads);
    if (s_inp.set_layout) pvkDestroyDescriptorSetLayout(s_vk.device, s_inp.set_layout, NULL);
    const int want = s_inp.want, check = s_inp.check;
    memset(&s_inp, 0, sizeof s_inp);
    s_inp.want = want; s_inp.check = check;
}
#endif /* RSX_VK_INPLACE_BODY */
