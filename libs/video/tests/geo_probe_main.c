/* rsx_geo_probe.c without a game: loads the Vulkan loader and runs the probe once (set HS_GEO_PROBE=1). The renderer calls the same
 * function at its start. Built by hand, see docs of the port ("Probe design"). */
#define VK_NO_PROTOTYPES
#include <vulkan/vulkan.h>
#ifdef _WIN32
#include <windows.h>
#else
#include <dlfcn.h>
#endif
void rsx_geo_probe(PFN_vkGetInstanceProcAddr gipa);
int main(void)
{
#ifdef _WIN32
    HMODULE l = LoadLibraryA("vulkan-1.dll"); if (!l) return 2;
    PFN_vkGetInstanceProcAddr g = (PFN_vkGetInstanceProcAddr)(void*)GetProcAddress(l, "vkGetInstanceProcAddr");
#else
    void* l = dlopen("libvulkan.so.1", RTLD_NOW); if (!l) return 2;
    PFN_vkGetInstanceProcAddr g = (PFN_vkGetInstanceProcAddr)dlsym(l, "vkGetInstanceProcAddr");
#endif
    if (!g) return 3;
    rsx_geo_probe(g); return 0;
}
/* what rsx_shader_spirv.cpp and rsx_vertex_compact.c name but the probe never reaches */
volatile unsigned long long g_rsx_spirv_translations;
void rsx_dsp_vertex_default(void) {}
void rsx_dsp_vertex_data_base_offset(void) {}
void rsx_dsp_get_vertex_attr(void) {}
