/* The shader translator a second time, for the thread that makes the in-place programs (HS_GEO_MAKER, rsx_vk_inplace.h).
 *
 * rsx_hlsl_to_spirv holds one lock for a lookup and for a whole translation. With one instance for both threads the render thread,
 * asking for a program that is saved already, would wait until the other thread's translation (about 13 ms on the PS5) is over.
 * This instance has its own lock and its own memory cache; the folder of saved translations is the same (a file is written under a
 * temporary name and renamed). glslang and SPIRV-Tools keep no state between two translations on two threads; glslang takes its
 * own lock for the tables they share (glslangValidator's -t runs that way).
 *
 * A file of its own, not a change in rsx_shader_spirv.cpp: the text of that file and of its header is the key of every saved
 * translation (CMakeLists.txt), and one changed word there makes every player's console translate everything again. */
#define rsx_hlsl_to_spirv_available   rsx_maker_hlsl_to_spirv_available
#define rsx_hlsl_to_spirv             rsx_maker_hlsl_to_spirv
#define rsx_hlsl_to_spirv_cache_stats rsx_maker_hlsl_to_spirv_cache_stats
#define rsx_hlsl_to_spirv_cache_reset rsx_maker_hlsl_to_spirv_cache_reset
#include "rsx_shader_spirv.cpp"
