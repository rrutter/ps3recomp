/*
 * ps3recomp - cellPad HLE implementation
 *
 * Reads real gamepad input from the host and translates to PS3 pad format.
 *
 * Backend selection:
 *   - Windows default: XInput, loaded at run time from System32 (XInput1_4.dll,
 *     XInput1_3.dll, XInput9_1_0.dll); no XInput DLL means no XInput pads.
 *     A DualSense / DualShock 4 (Bluetooth or USB) is read as raw HID and
 *     serves port 0 when no XInput pad is there (pad_poll_dualsense).
 *   - Everywhere else / if PS3RECOMP_PAD_USE_SDL2 is defined: SDL2 GameController
 *
 * Define PS3RECOMP_PAD_USE_SDL2 to force SDL2 backend on Windows.
 */

#include <time.h>
#include "cellPad.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include "../../runtime/platform/win32_compat.h"   /* GetTickCount64 on POSIX */
#include "../../runtime/ppu/ppu_memory.h"   /* GUEST_PTR, vm_write*: guest EA -> host */
#include "ps3emu/log_first.h"

/* PAD_CLOCK=flips: PAD_SCRIPT and PAD_STICK times count guest flips instead of
 * wall-clock seconds. A loaded machine runs a title at a third of its usual
 * frame rate, and a wall-clock schedule then presses START on the logos; a
 * flip schedule replays the same screens however slow the run is. */
extern u32 cellGcm_flip_request_count(void);
static double pad_clock(unsigned long long t0_ms)
{
    static int flips = -1;
    if (flips < 0) { const char* e = getenv("PAD_CLOCK"); flips = e && !strcmp(e, "flips"); }
    return flips ? (double)cellGcm_flip_request_count()
                 : (double)(GetTickCount64() - t0_ms) / 1000.0;
}

/* ---------------------------------------------------------------------------
 * Backend selection
 * -----------------------------------------------------------------------*/

#if defined(PS3RECOMP_NULL_HOST_IO)
  /* no host pad backend (a console build brings its own, or none yet) */
  #define PAD_BACKEND_SDL2  0
  #define PAD_BACKEND_XINPUT 0
#elif defined(PS3RECOMP_PAD_USE_SDL2)
  #define PAD_BACKEND_SDL2  1
  #define PAD_BACKEND_XINPUT 0
#elif defined(_WIN32)
  #define PAD_BACKEND_SDL2  0
  #define PAD_BACKEND_XINPUT 1
#else
  #define PAD_BACKEND_SDL2  1
  #define PAD_BACKEND_XINPUT 0
#endif

#if PAD_BACKEND_XINPUT
  #ifndef WIN32_LEAN_AND_MEAN
    #define WIN32_LEAN_AND_MEAN
  #endif
  #include <windows.h>
  /* Types only. The exe must not import an XInput DLL: MinGW's libxinput is
   * xinput1_3.dll, which only the DirectX June 2010 redistributable installs,
   * so on a stock Windows 10/11 the exe did not start (0xC0000135). The DLL is
   * loaded at run time instead, see pad_xinput_load(). */
  #include <xinput.h>
#endif

#if PAD_BACKEND_SDL2
  #include <SDL2/SDL.h>
#endif

/* ---------------------------------------------------------------------------
 * Internal state
 * -----------------------------------------------------------------------*/

#define PAD_MAX_HOST_PORTS  4  /* XInput supports max 4; SDL may support more */

typedef struct {
    int  connected;
    u16  buttons;           /* CELL_PAD_CTRL_* bitmask */
    u8   analog_lx;         /* 0-255, center=128 */
    u8   analog_ly;
    u8   analog_rx;
    u8   analog_ry;
    u8   trigger_l2;        /* 0-255 */
    u8   trigger_r2;        /* 0-255 */
    /* Pressure-sensitive face buttons (0-255) */
    u8   press_right;
    u8   press_left;
    u8   press_up;
    u8   press_down;
    u8   press_triangle;
    u8   press_circle;
    u8   press_cross;
    u8   press_square;
    u8   press_l1;
    u8   press_r1;
    /* SIXAXIS sensors in the PS3's 10-bit form (accel X Y Z, gyro yaw;
     * 512 = still, about 113 per g), from a pad that reports motion */
    int  has_motion;
    u16  sensor[4];
} PadHostState;

static int           s_pad_initialized = 0;
static u32           s_max_connect = 0;
static u32           s_port_setting[CELL_PAD_MAX_PORT_NUM];
static PadHostState  s_host_state[PAD_MAX_HOST_PORTS];
/* Per-port "a report has arrived since your last read" flag; see cellPadGetData. */
static int s_data_fresh[PAD_MAX_HOST_PORTS];

#if PAD_BACKEND_SDL2
/* PS3 port i's controller, by SDL instance id (-1 = none); the port keeps the
 * GUID of the last one it had so that pad gets the same port back. */
static SDL_GameController* s_sdl_controllers[PAD_MAX_HOST_PORTS];
static SDL_JoystickID      s_sdl_ids[PAD_MAX_HOST_PORTS] = { -1, -1, -1, -1 };
static SDL_JoystickGUID    s_sdl_last_guid[PAD_MAX_HOST_PORTS];
static int                 s_sdl_had[PAD_MAX_HOST_PORTS];
static unsigned long long  s_sdl_scan_ms;   /* last device-list scan (pad_now_ms) */
static int s_sdl_inited = 0;
#endif

/* A port with no device behind it: nothing pressed and both sticks CENTRED.
 * Zero is not neutral for a stick -- 0 is full deflection up / left. Port 0 is
 * served even with no device (see cellPadGetData), and with the SDL2 backend
 * and no controller plugged in its state was the zeroed array: every title
 * read both sticks pushed to the top-left corner. Twisted Metal's car drove
 * itself in circles and its chase camera pitched up at the sky, so the
 * player's own vehicle left the screen within seconds of a match starting.
 * A pad unplugged mid-game kept its last report the same way. */
static void pad_host_release(PadHostState* hs)
{
    memset(hs, 0, sizeof(*hs));
    hs->analog_lx = hs->analog_ly = 128;
    hs->analog_rx = hs->analog_ry = 128;
}

/* One poll at a time: the guest polls from several threads, and a poll that
 * opens or closes a controller must not race another one using it.
 * cellPadSetActDirect takes it too (it talks to the controller). */
#ifdef _WIN32
  #define pad_yield() Sleep(0)
#else
  #include <sched.h>
  #define pad_yield() sched_yield()
#endif
static volatile char s_poll_lock;
static int  pad_lock_try(void) { return !__atomic_test_and_set(&s_poll_lock, __ATOMIC_ACQUIRE); }
static void pad_lock(void)     { while (!pad_lock_try()) pad_yield(); }
static void pad_unlock(void)   { __atomic_clear(&s_poll_lock, __ATOMIC_RELEASE); }

/* HS_PAD_REOPEN=1 (off by default): port 0 is what the host says, so a lost controller reads as not connected, as on a PS3. Without it port 0 is
 * always a connected (virtual) pad. PAD_LOSE=<from>-<to> (seconds from the first poll, tests only): the controller is gone for that time. */
static int pad_port0_real(void)
{
    static int on = -1;
    if (on < 0) { const char* e = getenv("HS_PAD_REOPEN"); on = e && *e == '1'; }
    return on;
}

/* HS_PAD_MENU_BIT=1 (off by default): while the host's own menu has the controller, the game is told what a PS3 tells it while the PS3's menu has it:
 * bit 0 of system_info in the three info calls (CELL_PAD_INFO_INTERCEPTED) and an empty answer (len 0) from cellPadGetData. Off, as before: the bit
 * stays 0 and the last reading before the menu is repeated, so a stick or button held at that moment stays held.
 * PAD_MENU=<from>-<to> (seconds from the first poll, tests only): the menu has the controller for that time. */
static int s_intercepted, s_menu_test;
static int pad_menu_bit(void)
{
    static int on = -1;
    if (on < 0) { const char* e = getenv("HS_PAD_MENU_BIT"); on = e && *e == '1'; }
    return on && s_intercepted;
}

/* CELL_PAD_STATUS_ASSIGN_CHANGES: a port whose reported connection changed
 * since the title last asked (cellPadGetInfo/GetInfo2/PeriphGetInfo), as
 * libpad reports a controller plugged in or taken away. */
static int s_port_reported[PAD_MAX_HOST_PORTS];
static int s_port_changed[PAD_MAX_HOST_PORTS];
static void pad_track_assign(void)
{
    for (int i = 0; i < PAD_MAX_HOST_PORTS; i++) {
        const int on = s_host_state[i].connected || (i == 0 && !pad_port0_real());   /* port 0: the virtual pad */
        if (on != s_port_reported[i]) { s_port_reported[i] = on; s_port_changed[i] = 1; }
    }
}
static u32 pad_status_take(u32 port)
{
    if (port >= PAD_MAX_HOST_PORTS) return 0;
    const int ch = __atomic_exchange_n(&s_port_changed[port], 0, __ATOMIC_RELAXED);
    return ch ? CELL_PAD_STATUS_ASSIGN_CHANGES : 0;
}

/* ---------------------------------------------------------------------------
 * Rumble (cellPadSetActDirect)
 *
 * A DualShock 3 has two motors: the small one (motor[0]) is on or off, the
 * large one (motor[1]) takes 0-255. A title sets them and they stay that way
 * until it sets them again; some titles only call when the value changes.
 * SDL's rumble runs for a duration instead, so the last request per port is
 * kept and renewed from the pad poll while it is non-zero. If the title stops
 * polling (a hang, a closed window), the motors stop within
 * PAD_RUMBLE_HOLD_MS. Large -> the host's low-frequency motor, small -> the
 * high-frequency one, which is how DualShock 4, DualSense and Xbox pads are
 * laid out too.
 * -------------------------------------------------------------------------*/

#define PAD_RUMBLE_HOLD_MS     1000   /* one SDL request lasts this long ... */
#define PAD_RUMBLE_RENEW_MS     400   /* ... and is renewed this often */

typedef struct {
    u16 lo, hi;                 /* what the host motors were last asked for */
    unsigned long long sent_ms; /* when (pad_now_ms), 0 = nothing to renew */
} PadRumble;
static PadRumble s_rumble[PAD_MAX_HOST_PORTS];

static unsigned long long pad_now_ms(void);

/* The two host motor levels (0-65535) for a PS3 actuator request. */
static void pad_rumble_levels(u8 small_on, u8 large, u16* lo, u16* hi)
{
    *lo = (u16)(large * 257u);
    *hi = small_on ? 0xFFFFu : 0u;
}

/* Keyboard fallback for port 0.
 *
 * On a machine with no controller plugged in a title gets a pad that is reported
 * present and never presses anything -- it can be watched but not played. That is
 * what The Simpsons Arcade Game hit: it reached its attract loop and no input
 * existed to start a game.
 *
 * Only fills in for port 0, only when the backend found no controller there, so a
 * real controller always wins and nothing changes for a port that has one. Keys
 * are read only while a window of THIS process is in the foreground, so typing in
 * another application does not drive the game. Set PAD_NO_KEYBOARD=1 to
 * disable it entirely.
 *
 * Arrows = d-pad, Z/X/A/S = cross/circle/square/triangle, Q/W = L1/R1,
 * 1/2 = L2/R2, Enter = START, Tab = SELECT. The left stick mirrors the d-pad
 * so a title that reads the stick instead is playable too.
 *
 * Where the keys come from: GetAsyncKeyState with the XInput backend; on macOS
 * CGEventSourceKeyState, which needs no event tap and no window; elsewhere SDL's
 * keyboard state, which is kept current by whoever pumps SDL's events (in
 * practice the window of the video backend). PS3RECOMP_PAD_KEYBOARD_SDL selects
 * the SDL source on macOS too, which is how the keyboard test is built. */
#if PAD_BACKEND_XINPUT
static int pad_host_window_focused(void)
{
    HWND fg = GetForegroundWindow();
    if (!fg) return 0;
    DWORD pid = 0;
    GetWindowThreadProcessId(fg, &pid);
    return pid == GetCurrentProcessId();
}
static int pad_key_down(int key) { return (GetAsyncKeyState(key) & 0x8000) != 0; }
#define PADKEY_UP VK_UP
#define PADKEY_DOWN VK_DOWN
#define PADKEY_LEFT VK_LEFT
#define PADKEY_RIGHT VK_RIGHT
#define PADKEY_Z 'Z'
#define PADKEY_X 'X'
#define PADKEY_A 'A'
#define PADKEY_S 'S'
#define PADKEY_Q 'Q'
#define PADKEY_W 'W'
#define PADKEY_1 '1'
#define PADKEY_2 '2'
#define PADKEY_RETURN VK_RETURN
#define PADKEY_TAB VK_TAB
#elif defined(__APPLE__) && !defined(PS3RECOMP_PAD_KEYBOARD_SDL)
/* macOS: virtual key codes (Carbon HIToolbox/Events.h kVK_*), polled with CGEventSourceKeyState,
 * which needs no event tap and no window. "Focused" is NSApplication.isActive of this process,
 * queried through the Objective-C runtime so this file stays plain C. */
/* The system headers are not included on purpose: ApplicationServices / objc.h clash with this
 * project's own `bool` and GetCurrentThread/GetCurrentProcess names, so the three entry points
 * are declared by hand (CGKeyCode is uint16_t, kCGEventSourceStateCombinedSessionState is 0). */
extern unsigned char CGEventSourceKeyState(int stateID, unsigned short key);
extern void* objc_getClass(const char* name);
extern void* sel_registerName(const char* name);
extern void objc_msgSend(void);
static int pad_host_window_focused(void)
{
    void* cls = objc_getClass("NSApplication");
    if (!cls) return 0;
    void* app = ((void* (*)(void*, void*))objc_msgSend)(cls, sel_registerName("sharedApplication"));
    return app && ((signed char (*)(void*, void*))objc_msgSend)(app, sel_registerName("isActive"));
}
static int pad_key_down(int key)
{
    return CGEventSourceKeyState(0, (unsigned short)key) != 0;
}
#define PADKEY_UP 126
#define PADKEY_DOWN 125
#define PADKEY_LEFT 123
#define PADKEY_RIGHT 124
#define PADKEY_Z 6
#define PADKEY_X 7
#define PADKEY_A 0
#define PADKEY_S 1
#define PADKEY_Q 12
#define PADKEY_W 13
#define PADKEY_1 18
#define PADKEY_2 19
#define PADKEY_RETURN 36
#define PADKEY_TAB 48
#elif PAD_BACKEND_SDL2
/* Everywhere else the keyboard is SDL's: scancodes are physical keys, like the macOS codes above. The state is kept
 * current by whoever pumps SDL's events (the window of the RSX backend); without a video subsystem nothing is ever
 * pressed. "Focused" is that some window of this process has the keyboard focus. */
static int pad_host_window_focused(void)
{
    return SDL_GetKeyboardFocus() != NULL;
}
static int pad_key_down(int key)
{
    return SDL_GetKeyboardState(NULL)[key] != 0;
}
#define PADKEY_UP SDL_SCANCODE_UP
#define PADKEY_DOWN SDL_SCANCODE_DOWN
#define PADKEY_LEFT SDL_SCANCODE_LEFT
#define PADKEY_RIGHT SDL_SCANCODE_RIGHT
#define PADKEY_Z SDL_SCANCODE_Z
#define PADKEY_X SDL_SCANCODE_X
#define PADKEY_A SDL_SCANCODE_A
#define PADKEY_S SDL_SCANCODE_S
#define PADKEY_Q SDL_SCANCODE_Q
#define PADKEY_W SDL_SCANCODE_W
#define PADKEY_1 SDL_SCANCODE_1
#define PADKEY_2 SDL_SCANCODE_2
#define PADKEY_RETURN SDL_SCANCODE_RETURN
#define PADKEY_TAB SDL_SCANCODE_TAB
#endif

#if !PAD_BACKEND_XINPUT && !PAD_BACKEND_SDL2
/* No host pad backend (PS3RECOMP_NULL_HOST_IO): no keyboard, no window focus;
 * port 0 reads as a connected pad with nothing pressed. */
static int pad_host_window_focused(void) { return 0; }
static int pad_key_down(int key) { (void)key; return 0; }
#define PADKEY_UP 0
#define PADKEY_DOWN 0
#define PADKEY_LEFT 0
#define PADKEY_RIGHT 0
#define PADKEY_Z 0
#define PADKEY_X 0
#define PADKEY_A 0
#define PADKEY_S 0
#define PADKEY_Q 0
#define PADKEY_W 0
#define PADKEY_1 0
#define PADKEY_2 0
#define PADKEY_RETURN 0
#define PADKEY_TAB 0
static void pad_init_backend(void) {}
static void pad_shutdown_backend(void) {}
#endif

#if PAD_BACKEND_XINPUT || PAD_BACKEND_SDL2
/* HS_STICK_STRETCH: a diagonal push gets more reach, all of it at a full push, less and less towards the centre; the direction stays and straight
 * pushes do not change. 0 in hs-env.txt = off. Windows and Linux; a host program's pad (the PS5) is passed on as it is. With it running starts at
 * about the same share of the push in every direction (84 to 87%; 86 to 98% without), so a stick that stays a little short of round runs too. The amount is
 * an estimate of the PS3's own pad, which is said to reach further into the corners than a round stick: the curve is the game's (0xB44444, not in
 * use while playing), by which 0.92 on both axes is a full push at 45 degrees. */
static int pad_stick_stretch_on(void)
{
    static int on = -1;
    if (on < 0) { const char* e = getenv("HS_STICK_STRETCH"); on = !(e && *e == '0'); }
    return on;
}
/* x, y: -1..1 with the dead zone already off. */
static void pad_stick_reach(float* x, float* y)
{
    const float l = sqrtf(*x * *x + *y * *y);
    float a, k, g, c, d;
    if (l < 0.001f) return;
    c = fabsf(*x) / l; d = fabsf(*y) / l;
    a = atan2f(c < d ? c : d, c < d ? d : c);       /* 0 on an axis .. pi/4 on the diagonal */
    k = a * 0.2090825f;                             /* the curve of 0xB44444, per unit of length */
    g = 1.0f / sqrtf((c - k) * (c - k) + (d - k) * (d - k));
    g = 1.0f + (g - 1.0f) * (l < 1.0f ? l : 1.0f);
    *x *= g; *y *= g;
    if (*x > 1.0f) *x = 1.0f; else if (*x < -1.0f) *x = -1.0f;
    if (*y > 1.0f) *y = 1.0f; else if (*y < -1.0f) *y = -1.0f;
}
#endif

/* ps3emu/host_io.h: a host program's pad (the PS5 title's), polled with the
 * game's own poll. Only consulted by a build with no backend of its own. */
#include "ps3emu/host_io.h"
void (*ps3recomp_host_pad_poll)(int port, ps3recomp_host_pad* out);
#if !PAD_BACKEND_XINPUT && !PAD_BACKEND_SDL2
static void pad_poll_host_program(void)
{
    if (!ps3recomp_host_pad_poll) return;
    for (int i = 0; i < PAD_MAX_HOST_PORTS && i < PS3RECOMP_HOST_PAD_PORTS; i++) {
        ps3recomp_host_pad p;
        memset(&p, 0, sizeof p);
        p.lx = p.ly = p.rx = p.ry = 128;
        ps3recomp_host_pad_poll(i, &p);
        PadHostState* hs = &s_host_state[i];
        if (i == 0) s_intercepted = p.intercepted != 0;
        hs->connected = p.connected;
        if (!p.connected) continue;
        const u16 b = p.buttons;
        hs->buttons = b;
        hs->analog_lx = p.lx; hs->analog_ly = p.ly; hs->analog_rx = p.rx; hs->analog_ry = p.ry;
        hs->trigger_l2 = p.l2; hs->trigger_r2 = p.r2;
        hs->press_right = (b & CELL_PAD_CTRL_RIGHT) ? 255 : 0;
        hs->press_left = (b & CELL_PAD_CTRL_LEFT) ? 255 : 0;
        hs->press_up = (b & CELL_PAD_CTRL_UP) ? 255 : 0;
        hs->press_down = (b & CELL_PAD_CTRL_DOWN) ? 255 : 0;
        hs->press_triangle = (b & CELL_PAD_CTRL_TRIANGLE) ? 255 : 0;
        hs->press_circle = (b & CELL_PAD_CTRL_CIRCLE) ? 255 : 0;
        hs->press_cross = (b & CELL_PAD_CTRL_CROSS) ? 255 : 0;
        hs->press_square = (b & CELL_PAD_CTRL_SQUARE) ? 255 : 0;
        hs->press_l1 = (b & CELL_PAD_CTRL_L1) ? 255 : 0;
        hs->press_r1 = (b & CELL_PAD_CTRL_R1) ? 255 : 0;
        hs->has_motion = p.has_motion;
        for (int k = 0; k < 4; k++) hs->sensor[k] = p.sensor[k];
    }
}
#endif

static void pad_poll_keyboard(void)
{
    static int off = -1;
    if (off < 0) off = getenv("PAD_NO_KEYBOARD") ? 1 : 0;
    if (off) return;

    PadHostState* hs = &s_host_state[0];
    if (!pad_host_window_focused()) {
        /* Release everything on focus loss, or a key held while alt-tabbing
         * would stay down forever. */
        hs->buttons = 0;
        hs->analog_lx = hs->analog_ly = 128;
        hs->analog_rx = hs->analog_ry = 128;
        hs->connected = 1;
        return;
    }

    static const struct { int vk; u16 btn; } map[] = {
        { PADKEY_UP,     CELL_PAD_CTRL_UP },      { PADKEY_DOWN,  CELL_PAD_CTRL_DOWN },
        { PADKEY_LEFT,   CELL_PAD_CTRL_LEFT },    { PADKEY_RIGHT, CELL_PAD_CTRL_RIGHT },
        { PADKEY_Z,      CELL_PAD_CTRL_CROSS },   { PADKEY_X,     CELL_PAD_CTRL_CIRCLE },
        { PADKEY_A,      CELL_PAD_CTRL_SQUARE },  { PADKEY_S,     CELL_PAD_CTRL_TRIANGLE },
        { PADKEY_Q,      CELL_PAD_CTRL_L1 },      { PADKEY_W,     CELL_PAD_CTRL_R1 },
        { PADKEY_1,      CELL_PAD_CTRL_L2 },      { PADKEY_2,     CELL_PAD_CTRL_R2 },
        { PADKEY_RETURN, CELL_PAD_CTRL_START },   { PADKEY_TAB,   CELL_PAD_CTRL_SELECT },
    };

    u16 btns = 0;
    for (unsigned i = 0; i < sizeof map / sizeof map[0]; i++)
        if (pad_key_down(map[i].vk)) btns |= map[i].btn;

    hs->buttons   = btns;
    hs->connected = 1;
    hs->analog_lx = (u8)((btns & CELL_PAD_CTRL_LEFT) ? 0 :
                         (btns & CELL_PAD_CTRL_RIGHT) ? 255 : 128);
    hs->analog_ly = (u8)((btns & CELL_PAD_CTRL_UP) ? 0 :
                         (btns & CELL_PAD_CTRL_DOWN) ? 255 : 128);
    hs->analog_rx = hs->analog_ry = 128;
    hs->trigger_l2 = (u8)((btns & CELL_PAD_CTRL_L2) ? 255 : 0);
    hs->trigger_r2 = (u8)((btns & CELL_PAD_CTRL_R2) ? 255 : 0);

    { static int said = 0;
      if (!said && btns) { said = 1;
          printf("[cellPad] keyboard fallback active on port 0 (no controller)\n");
          fflush(stdout); } }
}

/* ---------------------------------------------------------------------------
 * XInput backend
 * -----------------------------------------------------------------------*/

#if PAD_BACKEND_XINPUT

/* Deadzone for analog sticks (same as XINPUT_GAMEPAD_LEFT_THUMB_DEADZONE) */
#define PAD_STICK_DEADZONE  7849
#define PAD_TRIGGER_THRESHOLD 30

/* XInput is resolved at run time. Only XInputGetState and XInputSetState are
 * called, and XInput9_1_0.dll exports both, so any of the three DLLs serves.
 * Loaded once, from System32 only (not the exe folder, the working directory
 * or PATH), and kept loaded until exit. No DLL, or one without the two entry
 * points, means every slot reads as unplugged. */
typedef DWORD (WINAPI *pad_xi_get_state_fn)(DWORD, XINPUT_STATE*);
typedef DWORD (WINAPI *pad_xi_set_state_fn)(DWORD, XINPUT_VIBRATION*);
static pad_xi_get_state_fn p_xi_get_state;
static pad_xi_set_state_fn p_xi_set_state;
static int s_xi_tried;

static int pad_xinput_load(void)
{
    static const wchar_t* const names[] = { L"XInput1_4.dll", L"XInput1_3.dll", L"XInput9_1_0.dll" };
    if (s_xi_tried) return p_xi_get_state != NULL;
    s_xi_tried = 1;
    for (size_t k = 0; k < sizeof(names) / sizeof(names[0]); k++) {
        HMODULE m = LoadLibraryExW(names[k], NULL, LOAD_LIBRARY_SEARCH_SYSTEM32);
        pad_xi_get_state_fn g;
        pad_xi_set_state_fn st;
        if (!m) continue;
        g  = (pad_xi_get_state_fn)(void (*)(void))GetProcAddress(m, "XInputGetState");
        st = (pad_xi_set_state_fn)(void (*)(void))GetProcAddress(m, "XInputSetState");
        if (!g || !st) { FreeLibrary(m); continue; }
        p_xi_get_state = g;
        p_xi_set_state = st;
        printf("[cellPad] XInput from %ls\n", names[k]);
        return 1;
    }
    printf("[cellPad] no XInput DLL (XInput1_4, XInput1_3, XInput9_1_0): no XInput pads\n");
    return 0;
}

static u8 pad_xinput_stick_to_u8(short raw, short deadzone)
{
    float normalized;
    if (raw > deadzone)
        normalized = (float)(raw - deadzone) / (float)(32767 - deadzone);
    else if (raw < -deadzone)
        normalized = (float)(raw + deadzone) / (float)(32767 - deadzone);
    else
        normalized = 0.0f;

    /* Map -1.0..1.0 to 0..255 with center at 128 */
    int val = (int)(normalized * 127.0f) + 128;
    if (val < 0) val = 0;
    if (val > 255) val = 255;
    return (u8)val;
}

/* Both axes of one stick. The dead zone is taken off the length of the push, not off each axis: taken off each axis, as up to 0.2.1, it made a
 * round stick's full diagonal 13% shorter and left a straight push alone. Heavenly Sword then walked at a full diagonal push (measured in 1-1 with
 * fixed values: she runs from 0.81 straight and from 0.675 on both axes at 45 degrees; such a push came out as 0.61 and is 0.71 now). */
static void pad_stick_to_u8(short rx, short ry, u8* ox, u8* oy)
{
    const float dz = (float)PAD_STICK_DEADZONE / 32767.0f;
    float x, y, l;
    if (!rx || !ry) {                               /* along an axis: one number, as ever */
        *ox = pad_xinput_stick_to_u8(rx, PAD_STICK_DEADZONE); *oy = pad_xinput_stick_to_u8(ry, PAD_STICK_DEADZONE);
        return;
    }
    x = (float)rx / 32767.0f; y = (float)ry / 32767.0f; l = sqrtf(x * x + y * y);
    if (l <= dz) { *ox = *oy = 128; return; }
    l = (l - dz) / (1.0f - dz) / l; x *= l; y *= l;
    if (pad_stick_stretch_on()) pad_stick_reach(&x, &y);
    if (x > 1.0f) x = 1.0f; else if (x < -1.0f) x = -1.0f;
    if (y > 1.0f) y = 1.0f; else if (y < -1.0f) y = -1.0f;
    *ox = (u8)((int)(x * 127.0f) + 128); *oy = (u8)((int)(y * 127.0f) + 128);
}

/* XInputGetState on a slot with nothing plugged in costs about 140 us (2 us on
 * a connected one), and the backend is polled at least once a frame: three
 * empty slots beside one pad were 0.6 ms of every frame on God of War HD's
 * main thread. An empty slot is looked at again once a second, which is how
 * soon a pad plugged in there is seen; the slots are staggered so one poll
 * never pays for all of them. */
#define PAD_EMPTY_RECHECK_MS 1000
static unsigned long long s_pad_empty_until[PAD_MAX_HOST_PORTS];

static void pad_poll_xinput(void)
{
    const unsigned long long now = pad_now_ms();
    for (int i = 0; i < PAD_MAX_HOST_PORTS; i++) {
        if (s_pad_empty_until[i] && now < s_pad_empty_until[i]) {
            s_host_state[i].connected = 0;
            continue;
        }
        XINPUT_STATE state;
        memset(&state, 0, sizeof(state));

        DWORD result = p_xi_get_state ? p_xi_get_state((DWORD)i, &state)
                                      : ERROR_DEVICE_NOT_CONNECTED;
        if (result != ERROR_SUCCESS) {
            pad_host_release(&s_host_state[i]);
            s_pad_empty_until[i] = now + PAD_EMPTY_RECHECK_MS
                                 + (unsigned long long)i * (PAD_EMPTY_RECHECK_MS / PAD_MAX_HOST_PORTS);
            continue;
        }
        s_pad_empty_until[i] = 0;

        s_host_state[i].connected = 1;
        XINPUT_GAMEPAD* gp = &state.Gamepad;

        /* Map XInput buttons to PS3 CELL_PAD_CTRL_* */
        u16 btns = 0;
        if (gp->wButtons & XINPUT_GAMEPAD_BACK)           btns |= CELL_PAD_CTRL_SELECT;
        if (gp->wButtons & XINPUT_GAMEPAD_LEFT_THUMB)     btns |= CELL_PAD_CTRL_L3;
        if (gp->wButtons & XINPUT_GAMEPAD_RIGHT_THUMB)    btns |= CELL_PAD_CTRL_R3;
        if (gp->wButtons & XINPUT_GAMEPAD_START)          btns |= CELL_PAD_CTRL_START;
        if (gp->wButtons & XINPUT_GAMEPAD_DPAD_UP)        btns |= CELL_PAD_CTRL_UP;
        if (gp->wButtons & XINPUT_GAMEPAD_DPAD_RIGHT)     btns |= CELL_PAD_CTRL_RIGHT;
        if (gp->wButtons & XINPUT_GAMEPAD_DPAD_DOWN)      btns |= CELL_PAD_CTRL_DOWN;
        if (gp->wButtons & XINPUT_GAMEPAD_DPAD_LEFT)      btns |= CELL_PAD_CTRL_LEFT;
        if (gp->bLeftTrigger > PAD_TRIGGER_THRESHOLD)     btns |= CELL_PAD_CTRL_L2;
        if (gp->bRightTrigger > PAD_TRIGGER_THRESHOLD)    btns |= CELL_PAD_CTRL_R2;
        if (gp->wButtons & XINPUT_GAMEPAD_LEFT_SHOULDER)  btns |= CELL_PAD_CTRL_L1;
        if (gp->wButtons & XINPUT_GAMEPAD_RIGHT_SHOULDER) btns |= CELL_PAD_CTRL_R1;
        if (gp->wButtons & XINPUT_GAMEPAD_Y)              btns |= CELL_PAD_CTRL_TRIANGLE;
        if (gp->wButtons & XINPUT_GAMEPAD_B)              btns |= CELL_PAD_CTRL_CIRCLE;
        if (gp->wButtons & XINPUT_GAMEPAD_A)              btns |= CELL_PAD_CTRL_CROSS;
        if (gp->wButtons & XINPUT_GAMEPAD_X)              btns |= CELL_PAD_CTRL_SQUARE;

        s_host_state[i].buttons = btns;

        /* Analog sticks. PS3 Y axis is inverted vs XInput (up = 0). Reflect about
         * 128 (256 - x), NOT 255 - x: the latter turns a centered stick into 127,
         * whose bits (0x7F) alias SELECT+START and can make the guest self-exit.
         * (via sagemono, PR #42) */
        pad_stick_to_u8(gp->sThumbLX, gp->sThumbLY, &s_host_state[i].analog_lx, &s_host_state[i].analog_ly);
        pad_stick_to_u8(gp->sThumbRX, gp->sThumbRY, &s_host_state[i].analog_rx, &s_host_state[i].analog_ry);
        s_host_state[i].analog_ly = (u8)(256 - s_host_state[i].analog_ly);
        s_host_state[i].analog_ry = (u8)(256 - s_host_state[i].analog_ry);

        /* Triggers */
        s_host_state[i].trigger_l2 = gp->bLeftTrigger;
        s_host_state[i].trigger_r2 = gp->bRightTrigger;

        /* Pressure-sensitive buttons: XInput has digital only, so 0 or 255 */
        s_host_state[i].press_up       = (btns & CELL_PAD_CTRL_UP)       ? 255 : 0;
        s_host_state[i].press_down     = (btns & CELL_PAD_CTRL_DOWN)     ? 255 : 0;
        s_host_state[i].press_left     = (btns & CELL_PAD_CTRL_LEFT)     ? 255 : 0;
        s_host_state[i].press_right    = (btns & CELL_PAD_CTRL_RIGHT)    ? 255 : 0;
        s_host_state[i].press_triangle = (btns & CELL_PAD_CTRL_TRIANGLE) ? 255 : 0;
        s_host_state[i].press_circle   = (btns & CELL_PAD_CTRL_CIRCLE)   ? 255 : 0;
        s_host_state[i].press_cross    = (btns & CELL_PAD_CTRL_CROSS)    ? 255 : 0;
        s_host_state[i].press_square   = (btns & CELL_PAD_CTRL_SQUARE)   ? 255 : 0;
        s_host_state[i].press_l1       = (btns & CELL_PAD_CTRL_L1)       ? 255 : 0;
        s_host_state[i].press_r1       = (btns & CELL_PAD_CTRL_R1)       ? 255 : 0;
    }
}

static void pad_init_backend(void)
{
    /* XInput needs no explicit init, only the run-time load of the DLL */
    pad_xinput_load();
}

static void pad_shutdown_backend(void)
{
    /* XInput needs no explicit shutdown */
}

/* ---------------------------------------------------------------------------
 * DualSense / DualShock 4 over Bluetooth or USB (raw HID, Windows)
 *
 * Neither is an XInput device: without Steam Input or DS4Windows in between,
 * a paired DualSense was invisible to the XInput backend. This reads the
 * controller's HID input reports directly, so it is a PS3-layout pad with no
 * remapping and no third-party driver. A reader thread blocks in ReadFile
 * and keeps the newest report; the poll converts it. It serves port 0 when no
 * XInput pad is there. hid.dll and setupapi.dll are loaded at run time (the
 * same rule as XInput: no import of a DLL a stock install might lack).
 *
 * Report layouts (sticks 0..255 with up/left = 0, as on the PS3):
 *   DualSense USB 0x01 (64 bytes)     LX LY RX RY L2 R2 seq B0 B1 B2 at 1..10
 *   DualSense BT  0x31 (78 bytes)     the same, one byte later (2..11)
 *   DualSense BT  0x01 (simple mode)  LX LY RX RY B0 B1 B2 L2 R2 at 1..9
 *   DualShock 4 USB 0x01 / BT 0x11    LX LY RX RY B0 B1 B2 L2 R2 at 1.. / 3..
 *   DualShock 4 BT 0x01 (simple mode) as the DualSense's simple mode
 * USB or Bluetooth is told by the longest input report Windows says the device
 * has (HidP_GetCaps): 64 bytes on USB; on Bluetooth 78 (DualSense) or 547
 * (DualShock 4). A ReadFile with a smaller buffer than that fails, so the
 * buffer is made to that length. The report number alone does not tell: 0x01
 * is the full report on USB and the simple one on Bluetooth, and the simple
 * one can arrive padded with zeros to the longest length.
 * B0: hat (0 = up, clockwise, 8 = none) | square 0x10 cross 0x20 circle 0x40
 * triangle 0x80; B1: L1 R1 L2 R2 create/share options L3 R3; B2: PS, touchpad.
 * PAD_DUALSENSE=0 turns it off.
 *
 * On Bluetooth both controllers start with the simple report, which has no
 * motion, and go over to the full one when a program asks for certain feature
 * reports (DualShock 4: 0x02, as Linux and RPCS3 do; DualSense: 0x09, as SDL
 * does). A thread of its own asks, through its own handle, so a slow answer
 * never holds up the buttons. A controller that was just switched on can
 * answer "busy" (error 170), so it is asked half a second after its first
 * simple report and again, at growing intervals, for as long as the simple
 * reports go on; from the start again when it comes back after a silence or
 * falls back to simple reports. The controller stays in full mode until it is
 * switched off, for other programs too. HS_PAD_BT_MOTION=0: never ask (no
 * motion on Bluetooth).
 * -----------------------------------------------------------------------*/
#include <setupapi.h>

typedef struct { ULONG Size; USHORT VendorID, ProductID, VersionNumber; } pad_hidd_attributes;
typedef BOOLEAN (__stdcall *pad_hidd_getattr_fn)(HANDLE, pad_hidd_attributes*);
typedef struct { USHORT Usage, UsagePage, InputReportByteLength, OutputReportByteLength, FeatureReportByteLength,
                 Reserved[17], Counts[10]; } pad_hidp_caps;      /* HIDP_CAPS */
typedef BOOLEAN (__stdcall *pad_hidd_getprep_fn)(HANDLE, void**);
typedef BOOLEAN (__stdcall *pad_hidd_freeprep_fn)(void*);
typedef LONG (__stdcall *pad_hidp_getcaps_fn)(void*, pad_hidp_caps*);
typedef BOOLEAN (__stdcall *pad_hidd_getfeature_fn)(HANDLE, void*, ULONG);
#define PAD_HIDP_STATUS_SUCCESS 0x00110000L
#define PAD_DS_USB_REPORT_LEN   64
typedef HDEVINFO (WINAPI *pad_sdi_getclassdevs_fn)(const GUID*, PCWSTR, HWND, DWORD);
typedef BOOL (WINAPI *pad_sdi_enumif_fn)(HDEVINFO, PSP_DEVINFO_DATA, const GUID*, DWORD, PSP_DEVICE_INTERFACE_DATA);
typedef BOOL (WINAPI *pad_sdi_getdetail_fn)(HDEVINFO, PSP_DEVICE_INTERFACE_DATA, PSP_DEVICE_INTERFACE_DETAIL_DATA_W,
                                            DWORD, PDWORD, PSP_DEVINFO_DATA);
typedef BOOL (WINAPI *pad_sdi_destroy_fn)(HDEVINFO);

static pad_hidd_getattr_fn     p_hidd_getattr;
static pad_hidd_getprep_fn     p_hidd_getprep;
static pad_hidd_freeprep_fn    p_hidd_freeprep;
static pad_hidp_getcaps_fn     p_hidp_getcaps;
static pad_hidd_getfeature_fn  p_hidd_getfeature;
static pad_sdi_getclassdevs_fn p_sdi_getclassdevs;
static pad_sdi_enumif_fn       p_sdi_enumif;
static pad_sdi_getdetail_fn    p_sdi_getdetail;
static pad_sdi_destroy_fn      p_sdi_destroy;

static SRWLOCK       s_ds_lock = SRWLOCK_INIT;
static u8            s_ds_report[80];
static DWORD         s_ds_len;          /* 0: nothing connected */
static int           s_ds_kind;         /* 1 DualSense, 2 DualShock 4 */
static int           s_ds_bt;           /* 1 Bluetooth, 0 USB */
static int           s_ds_short;        /* 1: the reports are the simple Bluetooth ones, without motion */
static ULONGLONG     s_ds_at;           /* when the newest report came */
static DWORD         s_ds_feature;      /* longest feature report */
static LONG          s_ds_episode;      /* +1 each time simple reports begin: connected, back after a silence, fell back */
static HANDLE        s_ds_ask_ev;       /* auto-reset: they began */
static volatile LONG s_ds_asks;         /* requests in this episode */
static int           s_ds_started;
static wchar_t       s_ds_path[512];    /* device path, for the rumble writer's own handle */
static HANDLE        s_ds_rumble_ev;    /* auto-reset: new motor levels to send */
static volatile LONG s_ds_motor;        /* large << 8 | small, 0..255 each */

static int pad_ds_is_sony_pad(USHORT vid, USHORT pid)
{
    if (vid != 0x054C) return 0;
    if (pid == 0x0CE6 || pid == 0x0DF2) return 1;                 /* DualSense, DualSense Edge */
    if (pid == 0x05C4 || pid == 0x09CC || pid == 0x0BA0) return 2; /* DualShock 4 v1/v2, dongle */
    return 0;
}

/* Vendor or product number out of a device path: "vid_054c&pid_0ce6" on USB, "vid&0002054c_pid&0ce6" on Bluetooth. */
static unsigned pad_ds_path_id(const wchar_t* path, wchar_t first)
{
    for (const wchar_t* c = path; *c; c++)
        if ((c[0] | 32) == first && (c[1] | 32) == L'i' && (c[2] | 32) == L'd' && (c[3] == L'_' || c[3] == L'&'))
            return (unsigned)(wcstoul(c + 4, NULL, 16) & 0xFFFF);
    return 0;
}

/* A Sony pad that Windows lists but does not let us open (another program holds it for itself): said once per device
 * and error, the search goes on every 2 s. Other devices are refused all the time (keyboards, mice) and are not named. */
static struct { DWORD err; wchar_t path[512]; } s_ds_refused[4];
static unsigned s_ds_refused_n;
static void pad_ds_refused(const wchar_t* path, DWORD err)
{
    const unsigned pid = pad_ds_path_id(path, L'p');
    const int k = pad_ds_is_sony_pad((USHORT)pad_ds_path_id(path, L'v'), (USHORT)pid);
    if (!k) return;
    for (unsigned i = 0; i < s_ds_refused_n && i < 4; i++)
        if (s_ds_refused[i].err == err && !wcsncmp(s_ds_refused[i].path, path, 511)) return;
    const unsigned at = s_ds_refused_n++ & 3;
    s_ds_refused[at].err = err; wcsncpy(s_ds_refused[at].path, path, 511); s_ds_refused[at].path[511] = 0;
    printf("[cellPad] %s (VID 054C PID %04X) is there but cannot be opened: error %lu%s\n", k == 1 ? "DualSense" : "DualShock 4", pid,
           (unsigned long)err, err == ERROR_SHARING_VIOLATION || err == ERROR_ACCESS_DENIED ? ", another program may hold it" : "");
}

static HANDLE pad_ds_open(int* kind, unsigned* pid)
{
    static const GUID hid_guid = { 0x4D1E55B2, 0xF16F, 0x11CF, { 0x88, 0xCB, 0x00, 0x11, 0x11, 0x00, 0x00, 0x30 } };
    HANDLE found = INVALID_HANDLE_VALUE;
    HDEVINFO set = p_sdi_getclassdevs(&hid_guid, NULL, NULL, DIGCF_PRESENT | DIGCF_DEVICEINTERFACE);
    if (set == INVALID_HANDLE_VALUE) return found;
    SP_DEVICE_INTERFACE_DATA ifd; ifd.cbSize = sizeof ifd;
    for (DWORD i = 0; found == INVALID_HANDLE_VALUE && p_sdi_enumif(set, NULL, &hid_guid, i, &ifd); i++) {
        union { SP_DEVICE_INTERFACE_DETAIL_DATA_W d; char buf[1024]; } det;
        det.d.cbSize = sizeof(SP_DEVICE_INTERFACE_DETAIL_DATA_W);
        if (!p_sdi_getdetail(set, &ifd, &det.d, sizeof det, NULL, NULL)) continue;
        HANDLE h = CreateFileW(det.d.DevicePath, GENERIC_READ | GENERIC_WRITE,
                               FILE_SHARE_READ | FILE_SHARE_WRITE, NULL, OPEN_EXISTING, 0, NULL);
        if (h == INVALID_HANDLE_VALUE) { pad_ds_refused(det.d.DevicePath, GetLastError()); continue; }
        pad_hidd_attributes at; at.Size = sizeof at;
        const int k = p_hidd_getattr(h, &at) ? pad_ds_is_sony_pad(at.VendorID, at.ProductID) : 0;
        if (k) { found = h; *kind = k; *pid = at.ProductID;
                 AcquireSRWLockExclusive(&s_ds_lock);
                 wcsncpy(s_ds_path, det.d.DevicePath, 511); s_ds_path[511] = 0;
                 ReleaseSRWLockExclusive(&s_ds_lock); }
        else CloseHandle(h);
    }
    p_sdi_destroy(set);
    return found;
}

/* The device's longest input report in bytes, report number included; 0 when Windows does not say. *feature: the
 * longest feature report. */
static DWORD pad_ds_input_len(HANDLE h, DWORD* feature)
{
    void* prep = NULL; pad_hidp_caps c; DWORD len = 0;
    *feature = 0;
    if (!p_hidd_getprep || !p_hidd_freeprep || !p_hidp_getcaps || !p_hidd_getprep(h, &prep)) return 0;
    memset(&c, 0, sizeof c);
    if (p_hidp_getcaps(prep, &c) == PAD_HIDP_STATUS_SUCCESS) { len = c.InputReportByteLength; *feature = c.FeatureReportByteLength; }
    p_hidd_freeprep(prep);
    return len;
}

static void pad_ds_found_line(int kind, unsigned pid, DWORD in_len)
{
    printf("[cellPad] %s found (VID 054C PID %04X, input report %lu bytes: %s)\n", kind == 1 ? "DualSense" : "DualShock 4", pid,
           (unsigned long)in_len, !in_len ? "length unknown" : in_len == PAD_DS_USB_REPORT_LEN ? "USB" : "Bluetooth");
}

/* The Bluetooth lines below can come again and again with a bad connection: 40 of them, then no more. */
static int pad_ds_may_say(void)
{
    static volatile LONG said;
    const LONG n = InterlockedIncrement(&said);
    if (n == 41) printf("[cellPad] Bluetooth: no more lines about short and full reports\n");
    if (n > 41) InterlockedDecrement(&said);
    return n <= 40;
}

/* Asking for the full reports, in ms: the first time, the next times (doubled up to the longest; much rarer after two
 * minutes or so), and how long without a report counts as a silence. A test divides them. */
#ifndef PAD_DS_ASK_DIV
#define PAD_DS_ASK_DIV 1
#endif
#define PAD_DS_ASK_FIRST   (500 / PAD_DS_ASK_DIV)
#define PAD_DS_ASK_NEXT    (250 / PAD_DS_ASK_DIV)
#define PAD_DS_ASK_LONGEST (5000 / PAD_DS_ASK_DIV)
#define PAD_DS_ASK_RARE    (30000 / PAD_DS_ASK_DIV)
#define PAD_DS_SILENCE     (2000 / PAD_DS_ASK_DIV)

/* One request through a handle of its own (Windows does one thing at a time per handle, and the reader's is always
 * waiting in a read). 0 or the Windows error. */
static DWORD pad_ds_ask_full(const wchar_t* path, int kind, DWORD feature_len)
{
    const DWORD len = feature_len > 64 ? feature_len : 64;
    u8* b = (u8*)calloc(1, len);
    if (!b) return ERROR_NOT_ENOUGH_MEMORY;
    DWORD err = 0;
    HANDLE h = CreateFileW(path, GENERIC_READ | GENERIC_WRITE, FILE_SHARE_READ | FILE_SHARE_WRITE, NULL, OPEN_EXISTING, 0, NULL);
    if (h == INVALID_HANDLE_VALUE) err = GetLastError();
    else {
        b[0] = kind == 1 ? 0x09 : 0x02;
        if (!p_hidd_getfeature(h, b, len)) { err = GetLastError(); if (!err) err = ERROR_GEN_FAILURE; }
        CloseHandle(h);
    }
    free(b);
    return err;
}

static DWORD WINAPI pad_ds_ask_thread(LPVOID unused)
{
    (void)unused;
    const char* e = getenv("HS_PAD_BT_MOTION");
    if (e && *e == '0') {
        WaitForSingleObject(s_ds_ask_ev, INFINITE);
        printf("[cellPad] Bluetooth: short reports, no motion (HS_PAD_BT_MOTION=0)\n");
        return 0;
    }
    static wchar_t path[512];
    LONG begun = 0; int failed = 0, granted = 0;
    DWORD wait = INFINITE, next = PAD_DS_ASK_NEXT;
    for (;;) {
        const int began = WaitForSingleObject(s_ds_ask_ev, wait) == WAIT_OBJECT_0;
        AcquireSRWLockShared(&s_ds_lock);
        const int want = s_ds_len && s_ds_short && GetTickCount64() - s_ds_at <= PAD_DS_SILENCE;
        const int kind = s_ds_kind; const DWORD feature = s_ds_feature; const LONG episode = s_ds_episode;
        memcpy(path, s_ds_path, sizeof path);
        ReleaseSRWLockShared(&s_ds_lock);
        if (began) { begun = episode; failed = granted = 0; s_ds_asks = 0; wait = PAD_DS_ASK_FIRST; next = PAD_DS_ASK_NEXT; continue; }
        if (episode != begun) continue;                         /* they began this moment: the event is set */
        if (!want) { wait = INFINITE; continue; }               /* full reports, gone or silent: the reader calls again */
        const LONG asks = InterlockedIncrement(&s_ds_asks);
        const ULONGLONG t0 = GetTickCount64();
        const DWORD err = pad_ds_ask_full(path, kind, feature);
        const unsigned long ms = (unsigned long)(GetTickCount64() - t0);
        if (err && !failed) {
            failed = 1;
            if (pad_ds_may_say()) printf("[cellPad] Bluetooth: short reports, asking for the full ones failed (error %lu, %lu ms): buttons work, "
                                         "no motion yet, asking again\n", (unsigned long)err, ms);
        } else if (!err && !granted) {
            granted = 1;
            if (pad_ds_may_say()) printf("[cellPad] Bluetooth: short reports, the full ones with motion asked for (request %ld, %lu ms)\n", (long)asks, ms);
        }
        wait = asks >= 24 ? PAD_DS_ASK_RARE : next;
        if (!err && wait < PAD_DS_ASK_FIRST) wait = PAD_DS_ASK_FIRST;        /* granted: time for the change to show */
        next = next * 2 < PAD_DS_ASK_LONGEST ? next * 2 : PAD_DS_ASK_LONGEST;
    }
}

static DWORD WINAPI pad_ds_thread(LPVOID unused)
{
    (void)unused;
    static wchar_t bad_path[512];   /* the last connection gave no report at all: this device, this error */
    DWORD bad_err = 0;
    for (;;) {
        int kind = 0; unsigned pid = 0;
        HANDLE h = pad_ds_open(&kind, &pid);
        if (h == INVALID_HANDLE_VALUE) { Sleep(2000); continue; }
        DWORD feature_len;
        const DWORD in_len = pad_ds_input_len(h, &feature_len);
        const DWORD cap = !in_len ? 1024 : in_len > sizeof s_ds_report ? in_len : (DWORD)sizeof s_ds_report;
        u8* buf = (u8*)malloc(cap);
        if (!buf) { CloseHandle(h); Sleep(2000); continue; }
        /* A device that fails again and again is tried every second: the log says so once, not once a second. */
        const int again = bad_path[0] && !wcscmp(bad_path, s_ds_path);
        if (!again) pad_ds_found_line(kind, pid, in_len);
        DWORD n, err;
        int first = 1, full = 0;
        for (;;) {
            n = 0;
            if (!ReadFile(h, buf, cap, &n, NULL)) { err = GetLastError(); break; }
            if (!n) { err = 0; break; }
            if (first) {
                first = 0;
                if (again) pad_ds_found_line(kind, pid, in_len);
                printf("[cellPad] first report: %lu bytes:", (unsigned long)n);
                for (DWORD k = 0; k < 12 && k < n; k++) printf(" %02X", buf[k]);
                printf("\n");
            }
            /* The first 80 bytes hold everything that is read here. */
            const DWORD keep = n < sizeof s_ds_report ? n : (DWORD)sizeof s_ds_report;
            AcquireSRWLockExclusive(&s_ds_lock);
            memcpy(s_ds_report, buf, keep); s_ds_len = keep; s_ds_kind = kind;
            const int bt = in_len ? in_len != PAD_DS_USB_REPORT_LEN : n != PAD_DS_USB_REPORT_LEN;
            s_ds_bt = bt;
            const ULONGLONG now = GetTickCount64();
            const int is_short = bt && buf[0] == 0x01, is_full = bt && buf[0] == (kind == 1 ? 0x31 : 0x11);
            const int begins = is_short && (!s_ds_short || now - s_ds_at > PAD_DS_SILENCE);
            if (is_short || is_full) s_ds_short = is_short;
            s_ds_at = now; s_ds_feature = feature_len;
            if (begins) { s_ds_episode++; if (s_ds_ask_ev) SetEvent(s_ds_ask_ev); }
            ReleaseSRWLockExclusive(&s_ds_lock);
            if (is_short) full = 0;
            if (is_full && !full) {
                full = 1;
                if (pad_ds_may_say()) printf("[cellPad] Bluetooth: full reports (%02X), with motion (requests: %ld)\n", buf[0], (long)s_ds_asks);
            }
        }
        if (!first || !again || err != bad_err)
            printf("[cellPad] DualSense/DualShock 4 disconnected: read error %lu %s, input report %lu bytes, buffer %lu\n",
                   (unsigned long)err, first ? "before any report" : "after reports", (unsigned long)in_len, (unsigned long)cap);
        if (first) { memcpy(bad_path, s_ds_path, sizeof bad_path); bad_err = err; }
        else bad_path[0] = 0;
        AcquireSRWLockExclusive(&s_ds_lock);
        s_ds_len = 0; s_ds_short = 0;
        ReleaseSRWLockExclusive(&s_ds_lock);
        free(buf);
        CloseHandle(h);
        Sleep(1000);
    }
    return 0;
}

/* Rumble: DualSense USB output report 0x02 (48 bytes): flags 0x03 (compatible
 * vibration), then the right (high-frequency, PS3 small) and left (low-frequency,
 * PS3 large) motor. Sent from this thread through its own handle, so neither the
 * game thread nor the reader's pending ReadFile waits on the other. Bluetooth
 * needs report 0x31 with a CRC and is not sent (the pad stays still). */
static DWORD WINAPI pad_ds_rumble_thread(LPVOID unused)
{
    (void)unused;
    HANDLE h = INVALID_HANDLE_VALUE;
    LONG sent = 0;
    for (;;) {
        WaitForSingleObject(s_ds_rumble_ev, INFINITE);
        const LONG m = s_ds_motor;
        AcquireSRWLockShared(&s_ds_lock);
        const int usb = s_ds_len && !s_ds_bt && s_ds_kind == 1;
        ReleaseSRWLockShared(&s_ds_lock);
        if (!usb || m == sent) continue;
        if (h == INVALID_HANDLE_VALUE)
            h = CreateFileW(s_ds_path, GENERIC_WRITE, FILE_SHARE_READ | FILE_SHARE_WRITE, NULL, OPEN_EXISTING, 0, NULL);
        if (h == INVALID_HANDLE_VALUE) continue;
        u8 rep[48]; memset(rep, 0, sizeof rep);
        rep[0] = 0x02; rep[1] = 0x03;
        rep[3] = (u8)(m & 0xFF); rep[4] = (u8)((m >> 8) & 0xFF);
        DWORD w;
        if (WriteFile(h, rep, sizeof rep, &w, NULL)) sent = m;
        else { CloseHandle(h); h = INVALID_HANDLE_VALUE; }   /* unplugged: reopen next time */
    }
    return 0;
}

static void pad_ds_rumble(u8 small_on, u8 large)
{
    if (!s_ds_rumble_ev) return;
    InterlockedExchange(&s_ds_motor, (LONG)large << 8 | (small_on ? 0xFF : 0));
    SetEvent(s_ds_rumble_ev);
}

static void pad_ds_start(void)
{
    if (s_ds_started) return;
    s_ds_started = 1;
    const char* e = getenv("PAD_DUALSENSE");
    if (e && e[0] == '0') return;
    HMODULE hid = LoadLibraryW(L"hid.dll"), sdi = LoadLibraryW(L"setupapi.dll");
    if (!hid || !sdi) return;
    p_hidd_getattr     = (pad_hidd_getattr_fn)(void (*)(void))GetProcAddress(hid, "HidD_GetAttributes");
    p_hidd_getprep     = (pad_hidd_getprep_fn)(void (*)(void))GetProcAddress(hid, "HidD_GetPreparsedData");
    p_hidd_freeprep    = (pad_hidd_freeprep_fn)(void (*)(void))GetProcAddress(hid, "HidD_FreePreparsedData");
    p_hidp_getcaps     = (pad_hidp_getcaps_fn)(void (*)(void))GetProcAddress(hid, "HidP_GetCaps");
    p_hidd_getfeature  = (pad_hidd_getfeature_fn)(void (*)(void))GetProcAddress(hid, "HidD_GetFeature");
    p_sdi_getclassdevs = (pad_sdi_getclassdevs_fn)(void (*)(void))GetProcAddress(sdi, "SetupDiGetClassDevsW");
    p_sdi_enumif       = (pad_sdi_enumif_fn)(void (*)(void))GetProcAddress(sdi, "SetupDiEnumDeviceInterfaces");
    p_sdi_getdetail    = (pad_sdi_getdetail_fn)(void (*)(void))GetProcAddress(sdi, "SetupDiGetDeviceInterfaceDetailW");
    p_sdi_destroy      = (pad_sdi_destroy_fn)(void (*)(void))GetProcAddress(sdi, "SetupDiDestroyDeviceInfoList");
    if (!p_hidd_getattr || !p_sdi_getclassdevs || !p_sdi_enumif || !p_sdi_getdetail || !p_sdi_destroy) return;
    HANDLE t;
    if (p_hidd_getfeature && (s_ds_ask_ev = CreateEventW(NULL, FALSE, FALSE, NULL)) != NULL) {
        t = CreateThread(NULL, 0, pad_ds_ask_thread, NULL, 0, NULL);
        if (t) CloseHandle(t);
    }
    t = CreateThread(NULL, 0, pad_ds_thread, NULL, 0, NULL);
    if (t) CloseHandle(t);
    s_ds_rumble_ev = CreateEventW(NULL, FALSE, FALSE, NULL);
    if (s_ds_rumble_ev) { t = CreateThread(NULL, 0, pad_ds_rumble_thread, NULL, 0, NULL); if (t) CloseHandle(t); }
}

/* Fills hs from the newest report; 0 when no Sony pad is connected. */
static int pad_poll_dualsense(PadHostState* hs)
{
    pad_ds_start();
    u8 r[sizeof s_ds_report]; DWORD n; int kind, bt;
    AcquireSRWLockShared(&s_ds_lock);
    n = s_ds_len; kind = s_ds_kind; bt = s_ds_bt;
    if (n) memcpy(r, s_ds_report, n);
    ReleaseSRWLockShared(&s_ds_lock);
    if (!n) return 0;

    /* sticks at s, buttons B0 B1 B2 at b, triggers at t */
    int s, b, t;
    if (!bt && kind == 1 && r[0] == 0x01 && n >= 64)     { s = 1; t = 5; b = 8; }   /* DualSense USB */
    else if (bt && kind == 1 && r[0] == 0x31 && n >= 12) { s = 2; t = 6; b = 9; }   /* DualSense BT full */
    else if (r[0] == 0x01 && n >= 10)                    { s = 1; b = 5; t = 8; }   /* BT simple, DS4 USB */
    else if (bt && kind == 2 && r[0] == 0x11 && n >= 12) { s = 3; b = 7; t = 10; }  /* DS4 BT full */
    else return hs->connected;                                                       /* other report: keep state */

    const u8 b0 = r[b], b1 = r[b + 1], b2 = r[b + 2];
    u16 btns = 0;
    switch (b0 & 0x0F) {
    case 0: btns |= CELL_PAD_CTRL_UP; break;
    case 1: btns |= CELL_PAD_CTRL_UP | CELL_PAD_CTRL_RIGHT; break;
    case 2: btns |= CELL_PAD_CTRL_RIGHT; break;
    case 3: btns |= CELL_PAD_CTRL_DOWN | CELL_PAD_CTRL_RIGHT; break;
    case 4: btns |= CELL_PAD_CTRL_DOWN; break;
    case 5: btns |= CELL_PAD_CTRL_DOWN | CELL_PAD_CTRL_LEFT; break;
    case 6: btns |= CELL_PAD_CTRL_LEFT; break;
    case 7: btns |= CELL_PAD_CTRL_UP | CELL_PAD_CTRL_LEFT; break;
    default: break;
    }
    if (b0 & 0x10) btns |= CELL_PAD_CTRL_SQUARE;
    if (b0 & 0x20) btns |= CELL_PAD_CTRL_CROSS;
    if (b0 & 0x40) btns |= CELL_PAD_CTRL_CIRCLE;
    if (b0 & 0x80) btns |= CELL_PAD_CTRL_TRIANGLE;
    if (b1 & 0x01) btns |= CELL_PAD_CTRL_L1;
    if (b1 & 0x02) btns |= CELL_PAD_CTRL_R1;
    if (r[t] > PAD_TRIGGER_THRESHOLD)     btns |= CELL_PAD_CTRL_L2;
    if (r[t + 1] > PAD_TRIGGER_THRESHOLD) btns |= CELL_PAD_CTRL_R2;
    if (b1 & 0x10) btns |= CELL_PAD_CTRL_SELECT;      /* Create / Share */
    if (b1 & 0x20) btns |= CELL_PAD_CTRL_START;       /* Options */
    if (b1 & 0x40) btns |= CELL_PAD_CTRL_L3;
    if (b1 & 0x80) btns |= CELL_PAD_CTRL_R3;
    if (b2 & 0x02) btns |= CELL_PAD_CTRL_SELECT;      /* touchpad click: SELECT too */

    hs->connected = 1;
    hs->buttons = btns;
    /* Motion: little-endian s16 gyro X Y Z then accel X Y Z, at fixed offsets
     * in the full reports (Linux hid-playstation's layouts); the BT simple
     * report has none, whatever its length (zeros after byte 9 are padding). Converted as RPCS3 converts a DualSense/DS4 to a
     * SIXAXIS: accel / 8192 per g, negated, * 113 + 512 (at rest, flat: Y =
     * 399, as the old fixed values had it); yaw rate / 16 per deg/s, negated,
     * * 123/90 + 512. Heavenly Sword steers Kai's arrows (aftertouch) by tilt.
     * PAD_DS_MOTION=0: the fixed at-rest values. */
    {
        static int motion = -1;
        if (motion < 0) { const char* e = getenv("PAD_DS_MOTION"); motion = !(e && *e == '0'); }
        int g = -1;
        if (!bt && kind == 1 && r[0] == 0x01 && n >= 64)     g = 16;   /* DualSense USB */
        else if (bt && kind == 1 && r[0] == 0x31 && n >= 35) g = 17;   /* DualSense BT full */
        else if (!bt && kind == 2 && r[0] == 0x01 && n >= 32) g = 14;  /* DS4 USB */
        else if (bt && kind == 2 && r[0] == 0x11 && n >= 35) g = 16;   /* DS4 BT full */
        hs->has_motion = motion && g >= 0;
        if (hs->has_motion) {
#define PAD_S16(o) ((int)(short)(u16)(r[(o)] | (r[(o) + 1] << 8)))
#define PAD_10BIT(v) ((u16)((v) < 0.0f ? 0 : (v) > 1023.0f ? 1023 : (int)((v) + 0.5f)))
            const int a = g + 6;
            for (int k = 0; k < 3; k++)
                hs->sensor[k] = PAD_10BIT(-(float)PAD_S16(a + 2 * k) / 8192.0f * 113.0f + 512.0f);
            /* gyro X, as before 12-09 (12-15: the 12-09 change to gyro Y broke aiming up in play; reverted). */
            hs->sensor[3] = PAD_10BIT(-(float)PAD_S16(g) / 16.0f * (123.0f / 90.0f) + 512.0f);
#undef PAD_S16
#undef PAD_10BIT
            static int lg = -1; static ULONGLONG lt;
            if (lg < 0) { const char* e = getenv("PAD_DS_MOTION_LOG"); lg = e && *e == '1'; }
            if (lg && GetTickCount64() - lt >= 1000) {
                lt = GetTickCount64();
                fprintf(stderr, "[pad motion] accel %u %u %u gyro %u%c",
                        hs->sensor[0], hs->sensor[1], hs->sensor[2], hs->sensor[3], 10);
            }
        }
    }
    /* The same dead zone as the XInput path. A DualSense at rest reports
     * a few counts off centre (7D 80 84 7E here); passed raw, the title saw the
     * sticks always slightly deflected -- Heavenly Sword never showed its
     * attack / ladder / camera tutorials, which wait for an idle stick. */
#define PAD_DS_AXIS(v) ((short)((int)(v) <= 0 ? -32768 : ((int)(v) - 128) * 258))
    pad_stick_to_u8(PAD_DS_AXIS(r[s]), PAD_DS_AXIS(r[s + 1]), &hs->analog_lx, &hs->analog_ly);
    pad_stick_to_u8(PAD_DS_AXIS(r[s + 2]), PAD_DS_AXIS(r[s + 3]), &hs->analog_rx, &hs->analog_ry);
#undef PAD_DS_AXIS
    hs->trigger_l2 = r[t];    hs->trigger_r2 = r[t + 1];
    hs->press_up       = (btns & CELL_PAD_CTRL_UP)       ? 255 : 0;
    hs->press_down     = (btns & CELL_PAD_CTRL_DOWN)     ? 255 : 0;
    hs->press_left     = (btns & CELL_PAD_CTRL_LEFT)     ? 255 : 0;
    hs->press_right    = (btns & CELL_PAD_CTRL_RIGHT)    ? 255 : 0;
    hs->press_triangle = (btns & CELL_PAD_CTRL_TRIANGLE) ? 255 : 0;
    hs->press_circle   = (btns & CELL_PAD_CTRL_CIRCLE)   ? 255 : 0;
    hs->press_cross    = (btns & CELL_PAD_CTRL_CROSS)    ? 255 : 0;
    hs->press_square   = (btns & CELL_PAD_CTRL_SQUARE)   ? 255 : 0;
    hs->press_l1       = (btns & CELL_PAD_CTRL_L1)       ? 255 : 0;
    hs->press_r1       = (btns & CELL_PAD_CTRL_R1)       ? 255 : 0;
    return 1;
}

#endif /* PAD_BACKEND_XINPUT */

/* ---------------------------------------------------------------------------
 * SDL2 backend
 * -----------------------------------------------------------------------*/

#if PAD_BACKEND_SDL2

static u8 pad_sdl_axis_to_u8(int raw)
{
    /* SDL axis: -32768..32767 -> 0..255 with center at 128 */
    int val = ((raw + 32768) * 255) / 65535;
    if (val < 0) val = 0;
    if (val > 255) val = 255;
    return (u8)val;
}
/* Both axes of one stick. No dead zone here, only HS_STICK_STRETCH. */
static void pad_sdl_stick_to_u8(int rx, int ry, u8* ox, u8* oy)
{
    if (pad_stick_stretch_on() && rx && ry) {
        float x = (float)rx / 32767.0f, y = (float)ry / 32767.0f;
        pad_stick_reach(&x, &y);
        rx = (int)(x * 32767.0f); ry = (int)(y * 32767.0f);
    }
    *ox = pad_sdl_axis_to_u8(rx); *oy = pad_sdl_axis_to_u8(ry);
}

static u8 pad_sdl_trigger_to_u8(int raw)
{
    /* SDL trigger: 0..32767 -> 0..255 */
    int val = (raw * 255) / 32767;
    if (val < 0) val = 0;
    if (val > 255) val = 255;
    return (u8)val;
}

/* Send port i's rumble state to its controller, with a fresh duration. */
static void pad_sdl_rumble_send(int i)
{
    SDL_GameController* gc = s_sdl_controllers[i];
    if (!gc) return;
    PadRumble* r = &s_rumble[i];
    const int on = r->lo || r->hi;
    SDL_GameControllerRumble(gc, r->lo, r->hi, on ? PAD_RUMBLE_HOLD_MS : 0);
    r->sent_ms = on ? pad_now_ms() : 0;
}

/* ---- hot-plug ------------------------------------------------------------
 * A DualSense over Bluetooth drops off when it is switched off or idles, and
 * comes back as a NEW SDL device (a new instance id, maybe another index).
 * This used to open controllers by device index == PS3 port and ask
 * SDL_IsGameController(port) again on every poll. With Homebrew's SDL2, which
 * is sdl2-compat over SDL3, a device index is resolved through a list that is
 * refreshed only by SDL_NumJoysticks() or by the SDL2 event filter (installed
 * with an SDL window, which the Metal build never makes): the list kept the
 * switched-off pad's instance id, SDL_IsGameController(0) stayed false, and
 * the pad that came back was never opened until the game was restarted.
 *
 * Now each poll drains SDL's joystick/controller events (nothing else here
 * reads them, and without a window nothing else does either, so they piled up
 * in the queue), closes a controller SDL says is gone, by its own handle, and
 * on a device event -- or every PAD_SDL_RESCAN_MS while a port is free, in
 * case a window's event loop ate the event -- walks the device list from
 * SDL_NumJoysticks() and opens every game controller that is not open yet:
 * into the port its GUID had last (the same pad reconnecting gets its port
 * back), else the lowest free one. A new controller starts with its motors
 * off and no rumble left over. The port reads connected again on the next
 * poll, and cellPadGetInfo/GetInfo2/PeriphGetInfo flag the change once with
 * CELL_PAD_STATUS_ASSIGN_CHANGES (port 0 is the virtual pad and never reads
 * disconnected). */
#define PAD_SDL_RESCAN_MS 1000

static int pad_sdl_port_of(SDL_JoystickID id)
{
    for (int p = 0; p < PAD_MAX_HOST_PORTS; p++)
        if (s_sdl_controllers[p] && s_sdl_ids[p] == id) return p;
    return -1;
}

/* Close port p's controller (gone, or shutting down). */
static void pad_sdl_close(int p, int gone)
{
    SDL_GameController* gc = s_sdl_controllers[p];
    if (!gc) return;
    if (gone) fprintf(stderr, "[cellPad] SDL controller on port %d disconnected (instance %d)\n", p, (int)s_sdl_ids[p]);
    else      SDL_GameControllerRumble(gc, 0, 0, 0);
    SDL_GameControllerClose(gc);
    s_sdl_controllers[p] = NULL;
    s_sdl_ids[p] = -1;
    memset(&s_rumble[p], 0, sizeof s_rumble[p]);
    pad_host_release(&s_host_state[p]);
}

/* Open every game controller SDL lists that no port has yet. */
static void pad_sdl_scan(void)
{
    const int n = SDL_NumJoysticks();   /* also refreshes sdl2-compat's index list */
    for (int idx = 0; idx < n; idx++) {
        if (!SDL_IsGameController(idx)) continue;
        const SDL_JoystickID id = SDL_JoystickGetDeviceInstanceID(idx);
        if (id < 0 || pad_sdl_port_of(id) >= 0) continue;
        const SDL_JoystickGUID guid = SDL_JoystickGetDeviceGUID(idx);
        int port = -1, back = 0;
        for (int p = 0; p < PAD_MAX_HOST_PORTS && port < 0; p++)
            if (!s_sdl_controllers[p] && s_sdl_had[p] && !memcmp(&s_sdl_last_guid[p], &guid, sizeof guid)) { port = p; back = 1; }
        for (int p = 0; p < PAD_MAX_HOST_PORTS && port < 0; p++)
            if (!s_sdl_controllers[p]) port = p;
        if (port < 0) return;                 /* every port has a controller */
        SDL_GameController* gc = SDL_GameControllerOpen(idx);
        if (!gc) {
            fprintf(stderr, "[cellPad] SDL controller %d: open failed: %s\n", idx, SDL_GetError());
            continue;
        }
        s_sdl_controllers[port] = gc;
        s_sdl_ids[port] = id;
        s_sdl_last_guid[port] = guid;
        s_sdl_had[port] = 1;
        memset(&s_rumble[port], 0, sizeof s_rumble[port]);   /* nothing left over from before */
        SDL_GameControllerRumble(gc, 0, 0, 0);
        const char* name = SDL_GameControllerName(gc);
        fprintf(stderr, "[cellPad] SDL controller %s on port %d: %s (instance %d)%s\n",
                back ? "reconnected" : "connected", port, name ? name : "?", (int)id,
                SDL_GameControllerHasRumble(gc) ? "" : " (no rumble)");
    }
}

/* Device changes since the last poll; force = scan now (init). */
static void pad_sdl_hotplug(int force)
{
    int changed = force;
    SDL_Event ev[32];
    int got;
    /* SDL_JOYAXISMOTION (0x600) up to the touch events (0x700): every
     * joystick and game controller event, which only this file uses. */
    while ((got = SDL_PeepEvents(ev, 32, SDL_GETEVENT, SDL_JOYAXISMOTION, SDL_JOYAXISMOTION + 0xFF)) > 0)
        for (int i = 0; i < got; i++)
            if (ev[i].type == SDL_JOYDEVICEADDED || ev[i].type == SDL_JOYDEVICEREMOVED ||
                ev[i].type == SDL_CONTROLLERDEVICEADDED || ev[i].type == SDL_CONTROLLERDEVICEREMOVED)
                changed = 1;
    for (int p = 0; p < PAD_MAX_HOST_PORTS; p++)
        if (s_sdl_controllers[p] && !SDL_GameControllerGetAttached(s_sdl_controllers[p])) {
            pad_sdl_close(p, 1);
            changed = 1;
        }
    int free_port = 0;
    for (int p = 0; p < PAD_MAX_HOST_PORTS; p++) if (!s_sdl_controllers[p]) free_port = 1;
    if (!free_port) return;
    const unsigned long long now = pad_now_ms();
    if (!changed && s_sdl_scan_ms && now - s_sdl_scan_ms < PAD_SDL_RESCAN_MS) return;
    s_sdl_scan_ms = now;
    pad_sdl_scan();
}

static void pad_poll_sdl2(void)
{
    SDL_GameControllerUpdate();
    pad_sdl_hotplug(0);

    for (int i = 0; i < PAD_MAX_HOST_PORTS; i++) {
        SDL_GameController* gc = s_sdl_controllers[i];
        if (!gc) {
            pad_host_release(&s_host_state[i]);
            memset(&s_rumble[i], 0, sizeof s_rumble[i]);
            continue;
        }

        s_host_state[i].connected = 1;

        /* Keep a rumble the title set going (see PAD_RUMBLE_HOLD_MS). */
        if (s_rumble[i].sent_ms && pad_now_ms() - s_rumble[i].sent_ms >= PAD_RUMBLE_RENEW_MS)
            pad_sdl_rumble_send(i);

        u16 btns = 0;
        if (SDL_GameControllerGetButton(gc, SDL_CONTROLLER_BUTTON_BACK))          btns |= CELL_PAD_CTRL_SELECT;
        if (SDL_GameControllerGetButton(gc, SDL_CONTROLLER_BUTTON_LEFTSTICK))     btns |= CELL_PAD_CTRL_L3;
        if (SDL_GameControllerGetButton(gc, SDL_CONTROLLER_BUTTON_RIGHTSTICK))    btns |= CELL_PAD_CTRL_R3;
        if (SDL_GameControllerGetButton(gc, SDL_CONTROLLER_BUTTON_START))         btns |= CELL_PAD_CTRL_START;
        if (SDL_GameControllerGetButton(gc, SDL_CONTROLLER_BUTTON_DPAD_UP))       btns |= CELL_PAD_CTRL_UP;
        if (SDL_GameControllerGetButton(gc, SDL_CONTROLLER_BUTTON_DPAD_RIGHT))    btns |= CELL_PAD_CTRL_RIGHT;
        if (SDL_GameControllerGetButton(gc, SDL_CONTROLLER_BUTTON_DPAD_DOWN))     btns |= CELL_PAD_CTRL_DOWN;
        if (SDL_GameControllerGetButton(gc, SDL_CONTROLLER_BUTTON_DPAD_LEFT))     btns |= CELL_PAD_CTRL_LEFT;
        if (SDL_GameControllerGetButton(gc, SDL_CONTROLLER_BUTTON_LEFTSHOULDER))  btns |= CELL_PAD_CTRL_L1;
        if (SDL_GameControllerGetButton(gc, SDL_CONTROLLER_BUTTON_RIGHTSHOULDER)) btns |= CELL_PAD_CTRL_R1;
        if (SDL_GameControllerGetButton(gc, SDL_CONTROLLER_BUTTON_Y))             btns |= CELL_PAD_CTRL_TRIANGLE;
        if (SDL_GameControllerGetButton(gc, SDL_CONTROLLER_BUTTON_B))             btns |= CELL_PAD_CTRL_CIRCLE;
        if (SDL_GameControllerGetButton(gc, SDL_CONTROLLER_BUTTON_A))             btns |= CELL_PAD_CTRL_CROSS;
        if (SDL_GameControllerGetButton(gc, SDL_CONTROLLER_BUTTON_X))             btns |= CELL_PAD_CTRL_SQUARE;

        /* Triggers via axis */
        int lt = SDL_GameControllerGetAxis(gc, SDL_CONTROLLER_AXIS_TRIGGERLEFT);
        int rt = SDL_GameControllerGetAxis(gc, SDL_CONTROLLER_AXIS_TRIGGERRIGHT);
        if (lt > 3000) btns |= CELL_PAD_CTRL_L2;
        if (rt > 3000) btns |= CELL_PAD_CTRL_R2;

        s_host_state[i].buttons = btns;

        /* Analog sticks */
        pad_sdl_stick_to_u8(SDL_GameControllerGetAxis(gc, SDL_CONTROLLER_AXIS_LEFTX), SDL_GameControllerGetAxis(gc, SDL_CONTROLLER_AXIS_LEFTY),
                            &s_host_state[i].analog_lx, &s_host_state[i].analog_ly);
        pad_sdl_stick_to_u8(SDL_GameControllerGetAxis(gc, SDL_CONTROLLER_AXIS_RIGHTX), SDL_GameControllerGetAxis(gc, SDL_CONTROLLER_AXIS_RIGHTY),
                            &s_host_state[i].analog_rx, &s_host_state[i].analog_ry);

        /* Triggers */
        s_host_state[i].trigger_l2 = pad_sdl_trigger_to_u8(lt);
        s_host_state[i].trigger_r2 = pad_sdl_trigger_to_u8(rt);

        /* Pressure: SDL has digital buttons, so 0 or 255 */
        s_host_state[i].press_up       = (btns & CELL_PAD_CTRL_UP)       ? 255 : 0;
        s_host_state[i].press_down     = (btns & CELL_PAD_CTRL_DOWN)     ? 255 : 0;
        s_host_state[i].press_left     = (btns & CELL_PAD_CTRL_LEFT)     ? 255 : 0;
        s_host_state[i].press_right    = (btns & CELL_PAD_CTRL_RIGHT)    ? 255 : 0;
        s_host_state[i].press_triangle = (btns & CELL_PAD_CTRL_TRIANGLE) ? 255 : 0;
        s_host_state[i].press_circle   = (btns & CELL_PAD_CTRL_CIRCLE)   ? 255 : 0;
        s_host_state[i].press_cross    = (btns & CELL_PAD_CTRL_CROSS)    ? 255 : 0;
        s_host_state[i].press_square   = (btns & CELL_PAD_CTRL_SQUARE)   ? 255 : 0;
        s_host_state[i].press_l1       = (btns & CELL_PAD_CTRL_L1)       ? 255 : 0;
        s_host_state[i].press_r1       = (btns & CELL_PAD_CTRL_R1)       ? 255 : 0;
    }
}

static void pad_init_backend(void)
{
    if (!s_sdl_inited) {
        /* Face buttons by position, as on a PlayStation pad: SDL's A is
         * the bottom one (Cross), B the right one (Circle). By default
         * SDL 2 maps a Nintendo controller by its printed labels, which
         * put Cross on the right (the button marked A) and Circle at the
         * bottom: confirm and cancel swapped against a PS3 pad, with
         * Square and Triangle swapped too. Everything a PS3 title shows
         * is a PS3 symbol, so the position is what counts. Xbox and
         * PlayStation pads are the same either way. Set before the
         * subsystem is started (or found already started), so it holds for
         * the first controller.
         * SDL_GAMECONTROLLER_USE_BUTTON_LABELS=1 in the environment
         * still wins over this. */
        SDL_SetHint(SDL_HINT_GAMECONTROLLER_USE_BUTTON_LABELS, "0");
        if (SDL_WasInit(SDL_INIT_GAMECONTROLLER) == 0) {
            /* The game is not always the focused app: on macOS its window
             * can belong to another process (the launcher in
             * tools/host_window), and then this process is never in the
             * foreground. Controller input must not depend on focus. The
             * hint stops SDL dropping joystick events while it has no
             * focused window and lets Apple's GameController framework
             * deliver them to a background process
             * (GCController.shouldMonitorBackgroundEvents). The HIDAPI
             * drivers (DualShock 4, DualSense) read IOKit directly and never
             * cared. SDL_JOYSTICK_ALLOW_BACKGROUND_EVENTS=0 in the
             * environment still wins over this. */
            SDL_SetHint(SDL_HINT_JOYSTICK_ALLOW_BACKGROUND_EVENTS, "1");
            SDL_InitSubSystem(SDL_INIT_GAMECONTROLLER);
        }
        s_sdl_inited = 1;
    }
    memset(s_sdl_controllers, 0, sizeof(s_sdl_controllers));
    for (int p = 0; p < PAD_MAX_HOST_PORTS; p++) s_sdl_ids[p] = -1;

    /* Open any controllers already connected */
    pad_sdl_hotplug(1);
}

static void pad_shutdown_backend(void)
{
    for (int i = 0; i < PAD_MAX_HOST_PORTS; i++) pad_sdl_close(i, 0);
    memset(s_rumble, 0, sizeof s_rumble);
}

#endif /* PAD_BACKEND_SDL2 */

/* ---------------------------------------------------------------------------
 * Poll dispatcher
 * -----------------------------------------------------------------------*/

/* Re-poll the host at most every PAD_POLL_INTERVAL_MS; serve cached state in
 * between.
 *
 * XInputGetState is a driver call, and on a slot with nothing plugged in it is
 * an expensive one: measured at 97.6 us for a sweep of the 7 host ports on a
 * machine with no controller attached. cellPadGetData ran that sweep on EVERY
 * call, and a guest that polls the pad from a spin loop -- The Simpsons Arcade
 * Game does, in its input stage -- therefore spends its whole main thread
 * inside the input driver.
 *
 * 4 ms is 250 Hz, well above the 60 Hz a title can actually observe (and above
 * a real DualShock 3's own report rate), so no game can tell the difference,
 * including one sampling for button-press edges. */
#define PAD_POLL_INTERVAL_MS 4

static unsigned long long pad_now_ms(void)
{
#ifdef _WIN32
    return (unsigned long long)GetTickCount64();
#else
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (unsigned long long)ts.tv_sec * 1000ull +
           (unsigned long long)ts.tv_nsec / 1000000ull;
#endif
}

/* HS_PADLOG=1 (lab builds): one line per change at each station, first 5 minutes only, and every 5 s for the first 3 minutes how often the title
 * asked and how often the answer was "new data". Stations: 1 = the console (the title program), 1b = our pad state after a poll, 2 = what
 * cellPadGetData returned, 3 = what the game makes of it (the port's hook). Reads only. */
extern unsigned long long ps3_qpc_us(void);
extern unsigned long long cellGcm_flips_completed(void);
static unsigned long long s_pl_t0;
static int pad_log_on(void)      /* 0 off or over, 1 on */
{
    static int on = -1;
    if (on < 0) { const char* e = getenv("HS_PADLOG"); on = e && *e == '1'; }
    if (!on) return 0;
    if (!s_pl_t0) s_pl_t0 = ps3_qpc_us();
    return ps3_qpc_us() - s_pl_t0 < 3600000000ull;      /* an hour; the changes only, the 5 s lines stop after 3 minutes */
}
static void pad_log_state(void)
{
    static u16 was; static int con = -1;
    const PadHostState* hs = &s_host_state[0];
    if (hs->buttons == was && hs->connected == con) return;
    if (pad_log_on())
        fprintf(stderr, "[padlog] 1b our state: buttons %04x -> %04x, connected %d | %.3f s flip %llu\n", was, hs->buttons, hs->connected, ps3_qpc_us() / 1e6, cellGcm_flips_completed());
    was = hs->buttons; con = hs->connected;
}
static void pad_log_answer(const CellPadData* data)      /* port 0 */
{
    static volatile int readers; static unsigned was, asks, fresh; static unsigned long long t5;
    static _Thread_local int me;
    if (!pad_log_on()) return;
    const unsigned long long t = ps3_qpc_us();
    if (!me) { me = __atomic_add_fetch(&readers, 1, __ATOMIC_RELAXED);
        fprintf(stderr, "[padlog] 2 reader thread %d starts to ask | %.3f s flip %llu\n", me, t / 1e6, cellGcm_flips_completed()); }
    asks++; fresh += data->len > 0;
    const unsigned d = ((unsigned)data->button[2] << 16) | data->button[3];
    if (d != was) {
        fprintf(stderr, "[padlog] 2 given to the game: %08x -> %08x, %s (len %d), reader thread %d | %.3f s flip %llu\n", was, d, data->len > 0 ? "new data" : "NOTHING NEW", (int)data->len, me, t / 1e6, cellGcm_flips_completed());
        if (data->len > 0) was = d;
    }
    if (!t5) t5 = t;
    if (t - t5 >= 5000000 && t - s_pl_t0 < 180000000ull) {
        fprintf(stderr, "[padlog] 2 in %.1f s: asked %u times, new data %u times, %d reader thread(s) so far, buttons %08x | %.3f s flip %llu\n", (t - t5) / 1e6, asks, fresh, readers, was, t / 1e6, cellGcm_flips_completed());
        asks = fresh = 0; t5 = t;
    }
}

static void pad_poll_backend(void)
{
    static unsigned long long s_last_ms = 0;
    unsigned long long now = pad_now_ms();
    if (s_last_ms && now - s_last_ms < PAD_POLL_INTERVAL_MS) return;
    if (!pad_lock_try()) return;   /* another thread is polling: its result serves this read */
    s_last_ms = now;
    /* A real pad streams reports at roughly this rate whether or not anything
     * changed, and libpad buffers them; a fresh sweep is a fresh report for
     * every port. cellPadGetData hands each one out exactly once. */
    for (int _i = 0; _i < PAD_MAX_HOST_PORTS; _i++) s_data_fresh[_i] = 1;

#if PAD_BACKEND_XINPUT
    pad_poll_xinput();
    if (!s_host_state[0].connected) pad_poll_dualsense(&s_host_state[0]);
#elif PAD_BACKEND_SDL2
    pad_poll_sdl2();
#else
    pad_poll_host_program();
#endif
#if !PAD_BACKEND_XINPUT && !PAD_BACKEND_SDL2
    if (!pad_port0_real() || !ps3recomp_host_pad_poll)      /* a host program's lost controller stays lost */
#endif
    if (!s_host_state[0].connected) pad_poll_keyboard();
    if (pad_port0_real()) {
        static int set = -1; static double from, to; static unsigned long long t0;
        if (set < 0) { const char* e = getenv("PAD_LOSE"); set = e && sscanf(e, "%lf-%lf", &from, &to) == 2; t0 = now; }
        const double at = (double)(now - t0) / 1000.0;
        if (set && at >= from && at < to) { s_host_state[0].connected = 0; s_host_state[0].buttons = 0; }
    }
    {   static int set = -1; static double from, to; static unsigned long long t0;
        if (set < 0) { const char* e = getenv("PAD_MENU"); set = e && sscanf(e, "%lf-%lf", &from, &to) == 2; t0 = now; }
        if (set) {
            const double at = (double)(now - t0) / 1000.0; const int m = at >= from && at < to;
            if (m != s_menu_test) printf("[cellPad] test: the menu %s the controller at %.2f s\n", m ? "TAKES" : "gives back", at);
            s_menu_test = m; s_intercepted = m;
        }
    }
    pad_track_assign();
    pad_log_state();
    pad_unlock();
}

/* ---------------------------------------------------------------------------
 * API implementations
 * -----------------------------------------------------------------------*/

s32 cellPadInit(u32 max_connect)
{
    printf("[cellPad] Init(max_connect=%u)\n", max_connect);

    if (s_pad_initialized)
        return CELL_PAD_ERROR_ALREADY_OPENED;

    /* The bound is the 127-slot pad table, not the 7 ports: larger requests
     * are accepted and clamped. Resistance: Fall of Man asks for 8; rejected,
     * the library stayed closed, every GetInfo failed and the title never
     * polled the pad -- stuck on "Press the START button". */
    if (max_connect == 0 || max_connect > 127)
        return CELL_PAD_ERROR_INVALID_PARAMETER;

    s_pad_initialized = 1;
    s_max_connect = max_connect > CELL_PAD_MAX_PORT_NUM ? CELL_PAD_MAX_PORT_NUM : max_connect;
    memset(s_port_setting, 0, sizeof(s_port_setting));
    for (int i = 0; i < PAD_MAX_HOST_PORTS; i++)
        pad_host_release(&s_host_state[i]);

    pad_lock();
    pad_init_backend();
    pad_unlock();

    /* Do an initial poll to detect connected controllers */
    pad_poll_backend();
    /* What is there at start is the baseline; only later changes are
     * flagged CELL_PAD_STATUS_ASSIGN_CHANGES. */
    for (int i = 0; i < PAD_MAX_HOST_PORTS; i++) {
        s_port_reported[i] = s_host_state[i].connected || (i == 0 && !pad_port0_real());
        s_port_changed[i] = 0;
    }

    return CELL_OK;
}

s32 cellPadEnd(void)
{
    printf("[cellPad] End()\n");

    if (!s_pad_initialized)
        return CELL_PAD_ERROR_NOT_OPENED;

    pad_lock();
    pad_shutdown_backend();
    pad_unlock();

    s_pad_initialized = 0;
    s_max_connect = 0;
    return CELL_OK;
}

void cellPad_poll(void)
{
    if (s_pad_initialized) {
        pad_poll_backend();
    }
}

/* HLE args are GUEST effective addresses; guest structs are BIG-ENDIAN. The
 * vm_write helpers from ppu_memory.h translate + byte-swap. (cellPad was
 * written for host pointers and was never actually invoked until its NIDs
 * were fixed.) These used to be redeclared here with a 64-bit address
 * parameter, which conflicts with the header now that it is included. */

/* PAD_REC=<path>: record what port 0 hands the game -- every packet whose words
 * 2..23 (digital buttons, both sticks, pressures, motion) differ from the last
 * one, as "<flip> w2 .. w23" in hex, keyed on the guest flip count. A human's
 * fight can then be replayed on another machine (the PS5) instead of a fixed
 * script. PAD_REPLAY=<path>[,<flip shift>]: feed such a file back -- each packet
 * of port 0 carries the last recorded state at or before the current flip (plus
 * shift), overriding the host pad. Flips, not wall time, so a slower machine
 * replays the same frames; the game's own timing still drifts apart from the
 * recording after a while (enemies will not decide identically). */
#define PADGAP_MS   150   /* a frame this slow is a loading frame */
#define PADGAP_SPAN 180   /* slow frames closer than this (flips) are one load */
#define PADREC_W0 2
#define PADREC_N  22
static void pad_rec_replay(CellPadData* data)
{
    static int mode = -1;                 /* 0 off, 1 rec, 2 replay */
    static FILE* rf;
    static u16 last[PADREC_N];
    static u32 last_flush;
    static u32* rp_flip; static u16* rp_w; static int rp_n, rp_i; static long rp_shift;
    /* Load anchors. A loading screen takes a different number of frames on every
     * run, so a replay keyed on flips drifts by that much at every load. The
     * recording notes each slow frame (>= PADGAP_MS) as "# gap <flip> <ms>"; slow
     * frames less than PADGAP_SPAN flips apart are one load, whose anchor is the
     * flip after its last slow frame. The replay counts loads the same way and, on
     * every slow frame of load k, re-keys the recording so that "now" is anchor k:
     * the frame after the load lines up with the frame after the recorded load.
     * PAD_REPLAY_ANCHOR=0: off. */
    static u32 rp_anchor[64]; static int rp_na;
    static u32 g_prev_flip; static unsigned long long g_prev_t; static u32 g_last_gap; static int g_load = -1;
    if (mode < 0) {
        const char* r = getenv("PAD_REC");
        const char* p = getenv("PAD_REPLAY");
        mode = 0;
        if (p && *p) {
            char path[512]; strncpy(path, p, sizeof path - 1); path[sizeof path - 1] = 0;
            char* c = strrchr(path, ',');
            if (c && c > path + 2) { rp_shift = strtol(c + 1, 0, 0); *c = 0; }
            FILE* f = fopen(path, "rb");
            if (f) {
                int cap = 4096; char line[512];
                rp_flip = (u32*)malloc(sizeof(u32) * cap); rp_w = (u16*)malloc(sizeof(u16) * PADREC_N * cap);
                while (rp_flip && rp_w && fgets(line, sizeof line, f)) {
                    if (line[0] == '#') {
                        unsigned long gf, gms;
                        if (sscanf(line, "# gap %lu %lu", &gf, &gms) == 2) {
                            if (rp_na == 0 || gf - g_last_gap >= PADGAP_SPAN) { if (rp_na < 64) rp_anchor[rp_na++] = (u32)gf; }
                            else rp_anchor[rp_na - 1] = (u32)gf;
                            g_last_gap = (u32)gf;
                        }
                        continue;
                    }
                    char* q = line; unsigned long fl = strtoul(q, &q, 10); int k;
                    if (rp_n == cap) { cap *= 2; rp_flip = (u32*)realloc(rp_flip, sizeof(u32) * cap);
                                       rp_w = (u16*)realloc(rp_w, sizeof(u16) * PADREC_N * cap);
                                       if (!rp_flip || !rp_w) break; }
                    for (k = 0; k < PADREC_N; k++) { char* e; unsigned long v = strtoul(q, &e, 16); if (e == q) break; q = e; rp_w[rp_n * PADREC_N + k] = (u16)v; }
                    if (k == PADREC_N) rp_flip[rp_n++] = (u32)fl;
                }
                fclose(f);
                mode = rp_n ? 2 : 0;
            }
            g_last_gap = 0;
            { const char* a = getenv("PAD_REPLAY_ANCHOR"); if (a && *a == '0') rp_na = 0; }
            printf("[cellPad] PAD_REPLAY %s: %d states, flip shift %ld, %d load anchors%s\n", path, rp_n, rp_shift, rp_na, mode == 2 ? "" : " (NOT replaying)");
            fflush(stdout);
        } else if (r && *r) {
            rf = fopen(r, "w");
            if (rf) { mode = 1; fprintf(rf, "# flip, then cellPad words 2..23 (hex)\n"); }
            printf("[cellPad] PAD_REC %s%s\n", r, rf ? "" : " (could not open)"); fflush(stdout);
            for (int k = 0; k < PADREC_N; k++) last[k] = 0xFFFF;
        }
    }
    if (!mode || data->len <= 0) return;
    const u32 flip = cellGcm_flip_request_count();
    int slow = 0; unsigned long long slow_ms = 0;
    if (flip != g_prev_flip) {
        const unsigned long long t = GetTickCount64();
        if (g_prev_t && (t - g_prev_t) >= (unsigned long long)PADGAP_MS * (flip - g_prev_flip)) { slow = 1; slow_ms = t - g_prev_t; }
        g_prev_flip = flip; g_prev_t = t;
    }
    if (mode == 1) {
        if (slow) fprintf(rf, "# gap %u %llu\n", flip, slow_ms);
        if (memcmp(last, &data->button[PADREC_W0], sizeof last)) {
            memcpy(last, &data->button[PADREC_W0], sizeof last);
            fprintf(rf, "%u", flip);
            for (int k = 0; k < PADREC_N; k++) fprintf(rf, " %X", last[k]);
            fputc('\n', rf);
        }
        if (flip - last_flush >= 30) { last_flush = flip; fflush(rf); }
        return;
    }
    /* PAD_REPLAY_SYNC=<rec flip>@<sec>: hold the replay off (the host pad and
     * PAD_SCRIPT drive the menus) until <sec> on the PAD_SCRIPT clock, then play
     * the recording from <rec flip> on. Menus and loading screens take a different
     * number of frames on every run, so a recording replayed from boot goes out of
     * step on the title screen; synced at a known point (the cutscene skip into a
     * level) it starts where the human's play started.
     * PAD_REPLAY_SYNC=<rec flip>@file:<path>: the same, but from the moment <path> exists: a driver that reads
     * the screen decides, however long the menus and the loading took.
     * PAD_REPLAY_HZ=60: from the sync on, by time at the recording's frame rate instead of by flips: a run at 27
     * frames a second would otherwise hold a one second walk for more than two. */
    {
        static int sync = -1; static unsigned long sync_rec; static double sync_sec; static unsigned long long t0; static char sync_file[512];
        if (sync < 0) {
            const char* s = getenv("PAD_REPLAY_SYNC");
            sync = 0;
            if (s && *s) { char* e; sync_rec = strtoul(s, &e, 10); if (!strncmp(e, "@file:", 6)) { strncpy(sync_file, e + 6, sizeof sync_file - 1); sync = 1; } else if (*e == '@') { sync_sec = strtod(e + 1, 0); sync = 1; t0 = GetTickCount64(); } }
            if (sync) { printf("[cellPad] PAD_REPLAY_SYNC: recording flip %lu at %.1f s\n", sync_rec, sync_sec); fflush(stdout); }
        }
        if (sync == 1) {
            if (sync_file[0]) { FILE* sf = fopen(sync_file, "rb"); if (!sf) return; fclose(sf); }
            else if (pad_clock(t0) < sync_sec) return;
            sync = 2; rp_shift = (long)sync_rec - (long)flip; rp_i = 0;
            printf("[cellPad] PAD_REPLAY_SYNC: replay starts at flip %u (recording flip %lu, shift %ld)\n", flip, sync_rec, rp_shift); fflush(stdout);
        }
    }
    if (slow && rp_na) {
        if (g_load < 0 || flip - g_last_gap >= PADGAP_SPAN) g_load++;
        g_last_gap = flip;
        if (g_load < rp_na) {
            const long ns = (long)rp_anchor[g_load] - (long)flip;
            if (ns != rp_shift) {
                /* re-key; rp_i is re-found from the start (a negative step) */
                if (ns < rp_shift) rp_i = 0;
                { static int n; if (n++ < 200) { printf("[cellPad] PAD_REPLAY load %d: flip %u = recording flip %u (shift %ld -> %ld)\n", g_load, flip, rp_anchor[g_load], rp_shift, ns); fflush(stdout); } }
                rp_shift = ns;
            }
        }
    }
    long now = (long)flip + rp_shift;
    { static double hz = -1.0; static unsigned long long t_sync; static long from;
      if (hz < 0.0) { const char* h = getenv("PAD_REPLAY_HZ"); hz = h ? atof(h) : 0.0; }
      if (hz > 0.0) { if (!t_sync) { t_sync = GetTickCount64(); from = now; } now = from + (long)((double)(GetTickCount64() - t_sync) * hz / 1000.0); } }
    while (rp_i + 1 < rp_n && (long)rp_flip[rp_i + 1] <= now) rp_i++;
    if ((long)rp_flip[rp_i] > now) return;          /* before the first recorded state */
    memcpy(&data->button[PADREC_W0], &rp_w[rp_i * PADREC_N], sizeof(u16) * PADREC_N);
    { static int done; if (!done && rp_i + 1 == rp_n) { done = 1; printf("[cellPad] PAD_REPLAY reached its last state at flip %u\n", flip); fflush(stdout); } }
}

volatile long long g_pad_read_qpc;   /* measuring only (the port's HS_PACE_LOG): when the title last read port 0 */
s32 cellPadGetData(u32 port_no, CellPadData* data_guest)
{
    { static int s_pace = -1; if (s_pace < 0) { const char* e = getenv("HS_PACE_LOG"); s_pace = e && *e == '1'; }
      if (s_pace && port_no == 0) { LARGE_INTEGER t; QueryPerformanceCounter(&t); g_pad_read_qpc = t.QuadPart; } }
    { static int _once = 0;
      if (!_once++) printf("[cellPad] GetData polling begins (port %u)\n", port_no); }
    if (!s_pad_initialized)
        return CELL_PAD_ERROR_NOT_OPENED;

    /* libio (FW 4.93) cellPadGetData: port_no > 126 (unsigned) or data == NULL
     * is INVALID_PARAMETER; a port whose connection byte is not set is
     * NO_DEVICE. libio has no comparison with max_connect, the byte is simply
     * never set for a port the connect handler refused, and a port at or past
     * max_connect is such a port. RPCS3 cellPad.cpp agrees. */
    if (port_no >= CELL_MAX_PADS || !data_guest)
        return CELL_PAD_ERROR_INVALID_PARAMETER;
    if (port_no >= s_max_connect)
        return CELL_PAD_ERROR_NO_DEVICE;

    /* Build in a local host struct, then copy to guest memory big-endian. */
    CellPadData _d; CellPadData* data = &_d;
    memset(data, 0, sizeof(CellPadData));

    /* Poll fresh state */
    pad_poll_backend();

    /* YDKJ_INJECT_PAD: the game's wait loop polls the pad (cellPadSetActDirect /
     * GetData) -- if it's parked on a "press button" prompt after loading, no
     * host input means it waits forever. Inject a real button PULSE (CROSS+START+
     * CIRCLE) so it advances. Legit input simulation, not forged pixels. */
    /* NOTE: cache getenv() -- this runs on every poll from multiple threads, and the
     * uncached version crashed deterministically (varying fault address = race). Every
     * other probe in this tree uses the cached `static int x=-1` pattern; match it. */
    static int  s_inj   = -1;
    static u16  s_btn   = 0x0008u;   /* default START */
    static long s_delay = 3000;
    if (s_inj < 0) {
        s_inj = getenv("YDKJ_INJECT_PAD") ? 1 : 0;
        const char* be = getenv("YDKJ_PAD_BTN");   if (be) s_btn   = (u16)strtoul(be,0,0);
        const char* de = getenv("YDKJ_PAD_DELAY"); if (de) s_delay = strtol(de,0,0);
    }
    /* Gate on WALL-CLOCK, not poll count: the game polls the pad hundreds of thousands
     * of times inside an early wait loop, so any count-based delay fires during init
     * (crash: guest ctr=0x0005F8A0 r3=0 -- button handler on an unconstructed object).
     * YDKJ_PAD_DELAY is now SECONDS to wait before the first injected press. */
    if (s_inj && port_no < PAD_MAX_HOST_PORTS) {
        static long _pc = 0; _pc++;
        /* Cheap counter gate FIRST: clock() is a slow call and this poll loop is hammered
         * by the guest from multiple threads; sampling it every poll perturbs timing. Only
         * consult the clock once every 256 polls, and never after arming. */
        static int     s_armed = 0;
        static clock_t s_t0    = 0;
        if (!s_armed) {
            if ((_pc & 0xFF) == 0) {
                if (!s_t0) s_t0 = clock();
                else if ((double)(clock() - s_t0) / (double)CLOCKS_PER_SEC >= (double)s_delay) s_armed = 1;
            }
            goto skip_inject;
        }
        u16 btn = s_btn; long delay = 0;
        /* Delay past init, then a single clean pulse every ~180 calls (press 15, release 165). */
        if (_pc > delay) {
            long ph = (_pc - delay) % 180;
            if (ph < 15) s_host_state[port_no].buttons |= btn;
            else         s_host_state[port_no].buttons &= ~btn;
            s_host_state[port_no].connected = 1;
        }
    }
skip_inject: ;

    if (port_no >= PAD_MAX_HOST_PORTS || (!s_host_state[port_no].connected && (port_no != 0 || pad_port0_real())) || pad_menu_bit()) {
        goto emit;   /* data stays zeroed -> len=0 */
    }
    /* port 0 is always a valid (virtual) pad; s_host_state[0] is neutral if no
     * physical device, which yields no-buttons-pressed data below. */

    {
    PadHostState* hs = &s_host_state[port_no];
    u32 setting = s_port_setting[port_no];

    /* Determine data length based on port settings */
    s32 len = CELL_PAD_LEN_CHANGE_DEFAULT;
    if (setting & CELL_PAD_SETTING_SENSOR_ON)
        len = CELL_PAD_LEN_CHANGE_SENSOR_ON;
    else if (setting & CELL_PAD_SETTING_PRESS_ON)
        len = CELL_PAD_LEN_CHANGE_PRESS_ON;

    data->len = len;
    /* Finalize this call's packet freshness before any injected hold budget
     * advances. len=0 drain reads still build the ordinary payload, but do
     * not consume a PAD_FILE report. See the emission contract below. */
    {
        static int always = -1;
        if (always < 0) always = getenv("PAD_ALWAYS_CHANGE") ? 1 : 0;
        if (!always && port_no < PAD_MAX_HOST_PORTS && data->len) {
            if (!s_data_fresh[port_no]) data->len = 0;   /* nothing new: end the drain */
            else                        s_data_fresh[port_no] = 0;
        }
    }
    /* button[0] is reserved and 0 on hardware; button[1] carries the pad mode
     * in its high nibble (0x7) and len/2 in its low one. GH3 drops any packet
     * whose button[0] is non-zero -- with len (8) there, every press was
     * received and thrown away, and "Press any button" never advanced. */
    data->button[0] = 0;
    data->button[1] = (u16)(0x70 | ((len / 2) & 0xF));

    /* Digital buttons. hs->buttons packs both halves into one 16-bit mask
     * (SELECT=bit0..LEFT=bit7 = DIGITAL1; L2=bit8..SQUARE=bit15 = DIGITAL2).
     * Split correctly — writing the whole value into DIGITAL1 with DIGITAL2=0
     * left every face button (cross/circle/triangle/square, L1/L2/R1/R2) dead.
     * (via sagemono, PR #42) */
    data->button[CELL_PAD_BTN_OFFSET_DIGITAL1] = (u16)(hs->buttons & 0xFF);
    data->button[CELL_PAD_BTN_OFFSET_DIGITAL2] = (u16)((hs->buttons >> 8) & 0xFF);

    /* PAD_AUTOPRESS: headless bring-up input -- pulse CROSS then START every few
     * seconds of polling so boot screens that wait for input advance without a
     * human at the pad. Env-gated test scaffolding, off by default. */
    { static int s_ap = -1; static unsigned s_apn = 0;
      if (s_ap < 0) s_ap = getenv("PAD_AUTOPRESS") ? 1 : 0;
      if (s_ap && port_no == 0) {
          unsigned ph = s_apn++ % 240;
          if (ph < 12)
              data->button[CELL_PAD_BTN_OFFSET_DIGITAL2] |= 0x40;   /* CROSS */
          else if (ph >= 120 && ph < 132)
              data->button[CELL_PAD_BTN_OFFSET_DIGITAL1] |= 0x08;   /* START */
      } }

    /* PAD_SCRIPT="<sec>:<mask>,<sec>:<mask>,..." -- press a NAMED button at a
     * given wall-clock second (or flip, under PAD_CLOCK=flips), each held ~250 ms. PAD_AUTOPRESS only pulses
     * CROSS and START, which is enough to clear a "press start" screen but not
     * to navigate a menu: You Don't Know Jack needs DOWN to move off its name
     * field before CROSS means anything. Masks are CELL_PAD_CTRL_* packed as
     * (DIGITAL2 << 8) | DIGITAL1: START 0x0008, UP 0x0010, DOWN 0x0040,
     * LEFT 0x0080, RIGHT 0x0020, CROSS 0x4000, CIRCLE 0x2000, TRIANGLE 0x1000.
     * Legit input simulation on the same footing as PAD_AUTOPRESS/PAD_STICK. */
    { static int s_sc = -1;
      static struct { double t; unsigned mask; } ev[256]; static int n_ev = 0;
      static unsigned long long t0 = 0;   /* not ULONGLONG: this builds on POSIX too */
      if (s_sc < 0) {
          s_sc = 0;
          const char* e = getenv("PAD_SCRIPT");
          if (e && *e) {
              s_sc = 1; t0 = GetTickCount64();
              const char* p = e;
              while (*p && n_ev < 256) {
                  double t = strtod(p, (char**)&p);
                  if (*p == ':') p++;
                  unsigned m = (unsigned)strtoul(p, (char**)&p, 0);
                  ev[n_ev].t = t; ev[n_ev].mask = m; n_ev++;
                  while (*p == ',' || *p == ' ') p++;
              }
              printf("[cellPad] PAD_SCRIPT: %d event(s)%s\n", n_ev,
                     *p ? " -- TRUNCATED at 256, the rest are ignored" : "");
          }
      }
      if (s_sc && port_no == 0) {
          double now = pad_clock(t0);
          /* Latch, do not window. A fixed time window is missed whenever the
           * title stops polling the pad for longer than the window (it does
           * exactly that on a loading screen), so the press silently never
           * happens. Fire on the first poll at or after the event time and
           * hold it for a fixed number of polls, which is what a real press
           * looks like regardless of poll rate. */
          static int hold; if (!hold) { const char* h = getenv("PAD_SCRIPT_HOLD"); hold = h && atoi(h) > 0 ? atoi(h) : 40; }   /* polls; 40 moves a menu by two rows */
          static int fired[256], held[256];
          for (int i = 0; i < n_ev; i++) {
              if (!fired[i] && now >= ev[i].t) { fired[i] = 1; held[i] = hold; }
              if (held[i] > 0) {
                  held[i]--;
                  data->button[CELL_PAD_BTN_OFFSET_DIGITAL1] |= (u16)(ev[i].mask & 0xFF);
                  data->button[CELL_PAD_BTN_OFFSET_DIGITAL2] |= (u16)((ev[i].mask >> 8) & 0xFF);
                  static int said[256];
                  if (!said[i]) { said[i] = 1;
                      printf("[cellPad] PAD_SCRIPT t=%.1fs press 0x%04X\n", ev[i].t, ev[i].mask); }
              }
          }
      } }

    /* PAD_FILE=<path> -- closed-loop input. Each poll, if the file holds a
     * button mask (same encoding as PAD_SCRIPT), press it for a fixed number
     * of positive guest reports and empty the file on admission. A driver
     * outside the process can look at the log or a frame dump, decide which
     * screen the title is on, and
     * write the next button -- which a fixed time schedule cannot do, because
     * a menu system with several screens wanders when driven blind.
     *
     *   echo 0x0008 > pad.txt    # START
     *   echo 0x4000 > pad.txt    # CROSS
     *   echo 0x0040 4 > pad.txt  # DOWN for 4 reports (menus auto-repeat a
     *                            # long hold; the default is 40)
     *   echo 0 8 128 200 > pad.txt  # left stick (0-255, 128 = centred) for 8
     *                            # reports; two more numbers are the right one
     */
    { static int s_pf = -1; static char pf_path[512];
      static unsigned held_mask = 0; static int held_n = 0; static int held_st[4] = {-1,-1,-1,-1};
      if (s_pf < 0) { const char* e = getenv("PAD_FILE");
                      s_pf = (e && *e) ? 1 : 0;
                      if (s_pf) { strncpy(pf_path, e, sizeof pf_path - 1); pf_path[sizeof pf_path - 1] = 0; } }
      if (s_pf && port_no == 0) {
          if (held_n <= 0) {
              FILE* f = fopen(pf_path, "rb");
              if (f) {
                  char buf[64]; buf[0] = 0;
                  if (fgets(buf, sizeof buf, f)) {
                      char* rest;
                      unsigned m = (unsigned)strtoul(buf, &rest, 0);
                      int n = (int)strtol(rest, &rest, 0), st[4] = {-1,-1,-1,-1};
                      int ns = sscanf(rest, "%d %d %d %d", &st[0], &st[1], &st[2], &st[3]);
                      if (m || ns >= 2) { for (int k = 0; k < 4; k++) held_st[k] = ns >= 2 && st[k] >= 0 && st[k] < 256 ? st[k] : -1;
                               held_mask = m; held_n = n > 0 ? n : 40;
                               printf("[cellPad] PAD_FILE press 0x%04X\n", m); fflush(stdout); }
                  }
                  fclose(f);
                  if (held_n > 0) { FILE* w = fopen(pf_path, "wb"); if (w) fclose(w); }
              }
          }
          if (held_n > 0) {
              if (data->len > 0) held_n--;
              if (held_st[0] >= 0) { hs->analog_lx = (u8)held_st[0]; hs->analog_ly = (u8)held_st[1]; hs->connected = 1; }
              if (held_st[2] >= 0 && held_st[3] >= 0) { hs->analog_rx = (u8)held_st[2]; hs->analog_ry = (u8)held_st[3]; hs->connected = 1; }
              data->button[CELL_PAD_BTN_OFFSET_DIGITAL1] |= (u16)(held_mask & 0xFF);
              data->button[CELL_PAD_BTN_OFFSET_DIGITAL2] |= (u16)((held_mask >> 8) & 0xFF); }
      } }

    /* Analog sticks */
    /* PAD_STICK="lx,ly,rx,ry" (0-255, 128 = centred): hold the analog sticks at
     * fixed positions. Rubber Ducky drives its camera from the sticks and never
     * moves on its own, so with no host pad the view is frozen wherever it
     * started -- which can leave the subject of the demo off-screen or too far
     * away to make out. Legit input simulation, same footing as YDKJ_INJECT_PAD. */
    { static int s_st = -1;
      static unsigned char s_v[4] = {128,128,128,128};
      /* Optional 5th/6th fields: the seconds the hold starts and ends, so the menus
       * before gameplay are not driven by it (PAD_STICK="128,0,128,128,300,320"). */
      static double s_from = 0, s_until = 1e30; static unsigned long long s_t0 = 0;
      if (!s_t0) s_t0 = GetTickCount64();
      if (s_st < 0) { const char* e = getenv("PAD_STICK");
        s_st = e ? 1 : 0;
        if (e) { int a=128,b=128,c=128,d=128;
                 sscanf(e, "%d,%d,%d,%d,%lf,%lf", &a,&b,&c,&d,&s_from,&s_until);
                 s_v[0]=(unsigned char)a; s_v[1]=(unsigned char)b;
                 s_v[2]=(unsigned char)c; s_v[3]=(unsigned char)d; } }
      if (s_st && pad_clock(s_t0) >= s_from && pad_clock(s_t0) < s_until) { hs->analog_lx = s_v[0]; hs->analog_ly = s_v[1];
                  hs->analog_rx = s_v[2]; hs->analog_ry = s_v[3];
                  hs->connected = 1; }
      /* PAD_SWEEP=<seconds per step>: walk the sticks through a fixed set of
       * deflections instead of holding one. Guessing a single stick position and
       * re-running costs ~5 minutes a try; a sweep answers "can input move the
       * camera anywhere useful" in one run, and the frame dumps say which step
       * paid off. Steps: centre, each left-stick direction, then each right. */
      { static int sw = -1; static clock_t t0 = 0;
        if (sw < 0) { const char* e = getenv("PAD_SWEEP");
                      sw = e ? atoi(e) : 0; if (sw < 0) sw = 0; }
        if (sw) {
            static const unsigned char steps[9][4] = {
                {128,128,128,128},
                {128,  0,128,128}, {128,255,128,128},
                {  0,128,128,128}, {255,128,128,128},
                {128,128,128,  0}, {128,128,128,255},
                {128,128,  0,128}, {128,128,255,128},
            };
            if (!t0) t0 = clock();
            long el = (long)((double)(clock() - t0) / (double)CLOCKS_PER_SEC);
            int k = (int)((el / (sw > 0 ? sw : 1)) % 9);
            hs->analog_lx = steps[k][0]; hs->analog_ly = steps[k][1];
            hs->analog_rx = steps[k][2]; hs->analog_ry = steps[k][3];
            hs->connected = 1;
            { static int lastk = -1;
              if (k != lastk) { lastk = k;
                fprintf(stderr, "[PADSWEEP] step %d: l=(%u,%u) r=(%u,%u)%c", k,
                        steps[k][0], steps[k][1], steps[k][2], steps[k][3], 10); } }
        } } }
    data->button[CELL_PAD_BTN_OFFSET_ANALOG_RIGHT_X] = hs->analog_rx;
    data->button[CELL_PAD_BTN_OFFSET_ANALOG_RIGHT_Y] = hs->analog_ry;
    data->button[CELL_PAD_BTN_OFFSET_ANALOG_LEFT_X]  = hs->analog_lx;
    data->button[CELL_PAD_BTN_OFFSET_ANALOG_LEFT_Y]  = hs->analog_ly;

    /* Pressure-sensitive buttons (only meaningful if PRESS_ON) */
    if (setting & CELL_PAD_SETTING_PRESS_ON) {
        data->button[CELL_PAD_BTN_OFFSET_PRESS_RIGHT]    = hs->press_right;
        data->button[CELL_PAD_BTN_OFFSET_PRESS_LEFT]     = hs->press_left;
        data->button[CELL_PAD_BTN_OFFSET_PRESS_UP]       = hs->press_up;
        data->button[CELL_PAD_BTN_OFFSET_PRESS_DOWN]     = hs->press_down;
        data->button[CELL_PAD_BTN_OFFSET_PRESS_TRIANGLE] = hs->press_triangle;
        data->button[CELL_PAD_BTN_OFFSET_PRESS_CIRCLE]   = hs->press_circle;
        data->button[CELL_PAD_BTN_OFFSET_PRESS_CROSS]    = hs->press_cross;
        data->button[CELL_PAD_BTN_OFFSET_PRESS_SQUARE]   = hs->press_square;
        data->button[CELL_PAD_BTN_OFFSET_PRESS_L1]       = hs->press_l1;
        data->button[CELL_PAD_BTN_OFFSET_PRESS_R1]       = hs->press_r1;
        data->button[CELL_PAD_BTN_OFFSET_PRESS_L2]       = hs->trigger_l2;
        data->button[CELL_PAD_BTN_OFFSET_PRESS_R2]       = hs->trigger_r2;
        /* A button whose digital bit is set reads full pressure. Injected
         * input (PAD_FILE/PAD_SCRIPT/PAD_AUTOPRESS, keyboard) only sets the
         * digital bits, and the host values above zeroed any pressure it had
         * written -- so a title keying its menus off the pressure words (GH3,
         * Tornado Outbreak's title screen) never saw the press. */
        static const struct { u8 word; u8 bit; u8 off; } pm[] = {
            { CELL_PAD_BTN_OFFSET_DIGITAL1, 0x20, CELL_PAD_BTN_OFFSET_PRESS_RIGHT },
            { CELL_PAD_BTN_OFFSET_DIGITAL1, 0x80, CELL_PAD_BTN_OFFSET_PRESS_LEFT },
            { CELL_PAD_BTN_OFFSET_DIGITAL1, 0x10, CELL_PAD_BTN_OFFSET_PRESS_UP },
            { CELL_PAD_BTN_OFFSET_DIGITAL1, 0x40, CELL_PAD_BTN_OFFSET_PRESS_DOWN },
            { CELL_PAD_BTN_OFFSET_DIGITAL2, 0x10, CELL_PAD_BTN_OFFSET_PRESS_TRIANGLE },
            { CELL_PAD_BTN_OFFSET_DIGITAL2, 0x20, CELL_PAD_BTN_OFFSET_PRESS_CIRCLE },
            { CELL_PAD_BTN_OFFSET_DIGITAL2, 0x40, CELL_PAD_BTN_OFFSET_PRESS_CROSS },
            { CELL_PAD_BTN_OFFSET_DIGITAL2, 0x80, CELL_PAD_BTN_OFFSET_PRESS_SQUARE },
            { CELL_PAD_BTN_OFFSET_DIGITAL2, 0x04, CELL_PAD_BTN_OFFSET_PRESS_L1 },
            { CELL_PAD_BTN_OFFSET_DIGITAL2, 0x08, CELL_PAD_BTN_OFFSET_PRESS_R1 },
            { CELL_PAD_BTN_OFFSET_DIGITAL2, 0x01, CELL_PAD_BTN_OFFSET_PRESS_L2 },
            { CELL_PAD_BTN_OFFSET_DIGITAL2, 0x02, CELL_PAD_BTN_OFFSET_PRESS_R2 } };
        for (unsigned k = 0; k < sizeof pm / sizeof pm[0]; k++)
            if ((data->button[pm[k].word] & pm[k].bit) && data->button[pm[k].off] < 255)
                data->button[pm[k].off] = 255;
    }

    /* Sensor data (only meaningful if SENSOR_ON) */
    if (setting & CELL_PAD_SETTING_SENSOR_ON) {
        /* Left stick as tilt, for a pad with no motion sensor (Xbox pads,
         * SDL2 pads, keyboard). Heavenly Sword steers Kai's arrows and the
         * cannonballs (aftertouch) by tilt alone, so without a gyro they could
         * not be steered at all. The stick's position is the pad's tilt: right
         * = tipped right, up = nose up, centred = level (the same 512/399/512
         * at-rest words as before). The left stick, not the right: while Kai
         * aims she stands still, but the right stick zooms her aim and, outside
         * aiming, makes her evade (played on the PS5, 12-20). The stick itself still
         * goes to the game unchanged; the game ignores tilt outside aftertouch.
         * Words as the real DS3 reads them (12-09 logger: ~113 counts per g,
         * full left ax 396, nose up az ~592-619): gravity components of the
         * tilted pad, ax = 512 + 113 sin(roll), az = 512 + 113 sin(pitch),
         * ay = 512 - 113 cos. PAD_STICK_TILT=0: off (fixed level words);
         * =2: also on a pad WITH motion (stick replaces the gyro, for testing
         * on a DualSense). PAD_STICK_TILT_STICK=right: the right stick instead.
         * PAD_STICK_TILT_INVERT=1: stick up = nose down.
         * PAD_STICK_TILT_DEG=<1..90>: tilt at full stick (default 60). */
        static int st_mode = -1, st_inv, st_right; static float st_max;
        if (st_mode < 0) {
            /* st_mode is set last: another polling thread that sees it set
             * must also see st_inv / st_right / st_max. */
            const char* e = getenv("PAD_STICK_TILT");
            const int mode = !e || !*e ? 1 : (*e == '0' ? 0 : *e == '2' ? 2 : 1);
            const char* iv = getenv("PAD_STICK_TILT_INVERT"); st_inv = iv && *iv == '1';
            const char* sk = getenv("PAD_STICK_TILT_STICK"); st_right = sk && (*sk == 'r' || *sk == 'R');
            const char* dg = getenv("PAD_STICK_TILT_DEG");
            float deg = dg && *dg ? (float)atof(dg) : 60.0f;
            if (!(deg >= 1.0f)) deg = 1.0f;
            if (deg > 90.0f) deg = 90.0f;
            st_max = deg * 3.14159265f / 180.0f;
            printf("[cellPad] %s stick as tilt: %s (full stick %.0f deg%s)\n",
                   st_right ? "right" : "left",
                   mode == 0 ? "off" : mode == 2 ? "on, gyro replaced" : "on for pads without motion",
                   deg, st_inv ? ", up = nose down" : "");
            fflush(stdout);
            st_mode = mode;
        }
        if (st_mode == 2 || (st_mode == 1 && !hs->has_motion)) {
            const u8 stx = st_right ? hs->analog_rx : hs->analog_lx;
            const u8 sty = st_right ? hs->analog_ry : hs->analog_ly;
            float sx = ((float)stx - 128.0f) / 127.0f;
            float sy = (128.0f - (float)sty) / 127.0f;   /* up = + */
            if (st_inv) sy = -sy;
            if (sx > 1.0f) sx = 1.0f; else if (sx < -1.0f) sx = -1.0f;
            if (sy > 1.0f) sy = 1.0f; else if (sy < -1.0f) sy = -1.0f;
            const float r = sqrtf(sx * sx + sy * sy);
            if (r > 1.0f) { sx /= r; sy /= r; }       /* round gate: corners = full */
            const float gx = sinf(sx * st_max), gz = sinf(sy * st_max);
            float gy2 = 1.0f - gx * gx - gz * gz; if (gy2 < 0.0f) gy2 = 0.0f;
            data->button[CELL_PAD_BTN_OFFSET_SENSOR_X] = (u16)(512.0f + 113.0f * gx + 0.5f);
            data->button[CELL_PAD_BTN_OFFSET_SENSOR_Y] = (u16)(512.0f - 113.0f * sqrtf(gy2) + 0.5f);
            data->button[CELL_PAD_BTN_OFFSET_SENSOR_Z] = (u16)(512.0f + 113.0f * gz + 0.5f);
            data->button[CELL_PAD_BTN_OFFSET_SENSOR_G] = 512;
        } else
        if (hs->has_motion) {   /* a DualSense / DS4 (pad_poll_dualsense) */
            data->button[CELL_PAD_BTN_OFFSET_SENSOR_X] = hs->sensor[0];
            data->button[CELL_PAD_BTN_OFFSET_SENSOR_Y] = hs->sensor[1];
            data->button[CELL_PAD_BTN_OFFSET_SENSOR_Z] = hs->sensor[2];
            data->button[CELL_PAD_BTN_OFFSET_SENSOR_G] = hs->sensor[3];
        } else {
        /* Default sensor values: accelerometer at rest (512 = 1g center) */
        data->button[CELL_PAD_BTN_OFFSET_SENSOR_X] = 512;
        data->button[CELL_PAD_BTN_OFFSET_SENSOR_Y] = 399; /* gravity */
        data->button[CELL_PAD_BTN_OFFSET_SENSOR_Z] = 512;
        data->button[CELL_PAD_BTN_OFFSET_SENSOR_G] = 512;
        }
    }
    }  /* end connected block */

emit:
    /* A non-zero len means "here is a CHANGE packet" -- the constant is literally
     * named CELL_PAD_LEN_CHANGE_DEFAULT. Hardware reports len = 0 once the port
     * has nothing new, and titles DRAIN on that: The Simpsons Arcade Game's
     * input stage is
     *
     *     while (cellPadGetData(port, &d) == CELL_OK && d.len > 0) { ... }
     *
     * (func_0013CFA8, loop 0x13D648 -> 0x13D040). Reporting a change on every
     * call made that loop infinite: the main thread pegged one core inside
     * libpad and the title never got past its first rendered screen.
     *
     * Freshness was finalized before input injection above. Hand out one
     * packet per host report and report len = 0 for any read
     * after that until the next one arrives (pad_poll_backend sets the flag when
     * it actually re-polls, every PAD_POLL_INTERVAL_MS). That is what the
     * hardware does: a pad streams reports at a fixed rate whether or not
     * anything changed, and libpad buffers them.
     *
     * Reporting only on CHANGE instead is wrong and was tried: a HELD button
     * produces exactly one packet, so a title that reads button[] only when
     * len > 0 sees the press for a single frame and then sees nothing. In this
     * game that came out as jump being the only control that seemed to work and
     * attack firing once.
     *
     * PAD_ALWAYS_CHANGE=1 restores the old always-a-packet behaviour. */
    if (port_no == 0 && !pad_menu_bit()) pad_rec_replay(data);
    if (port_no == 0 && data->len > 0) { extern void (*volatile g_fight_pad)(unsigned short*); void (*f)(unsigned short*) = g_fight_pad; if (f) f(&data->button[PADREC_W0]); }
    if (port_no == 0) {     /* PAD_MENU without the bit: the last reading again and again, which is what the PS5 title gives while its menu has the pad */
        static CellPadData s_before;
        if (!s_menu_test) s_before = *data; else if (!pad_menu_bit()) *data = s_before;
    }
    if (port_no == 0) pad_log_answer(data);
    {
        unsigned int ea = (unsigned int)(uintptr_t)data_guest;
        vm_write32((unsigned long long)ea + 0, (unsigned int)data->len);   /* len (s32) */
        for (int _i = 0; _i < CELL_PAD_MAX_CODES; _i++)                    /* button[] u16 */
            vm_write16((unsigned long long)ea + 4 + (unsigned int)_i * 2, data->button[_i]);
    }
    return CELL_OK;
}

/* cellPadGetInfo (v1 API, NID 0x3AAAD464) — used by PSL1GHT's ioPadGetInfo.
 * Layout (RPCS3 cellPad.h CellPadInfo, all big-endian):
 *   +0x00 u32 max_connect        +0x04 u32 now_connect   +0x08 u32 system_info
 *   +0x0C u16 vendor_id[127]     +0x10A u16 product_id[127] +0x208 u8 status[127]
 *   (CELL_MAX_PADS / PSL1GHT MAX_PADS = 127 -- NOT 7; see below)
 * Leaving this unimplemented let the guest read stack garbage as pad state and
 * run off into the weeds before ever reaching gcm init. */
s32 cellPadGetInfo(CellPadInfo2* info)
{
    uint32_t gaddr = (uint32_t)(uintptr_t)info;
    if (!s_pad_initialized)
        return CELL_PAD_ERROR_NOT_OPENED;
    if (!gaddr)
        return CELL_PAD_ERROR_INVALID_PARAMETER;

    pad_poll_backend();

    /* Present a virtual pad on port 0 when nothing physical is attached, the
     * same as cellPadGetInfo2 does.
     *
     * The two entry points disagreed: GetInfo2 carried the fallback and GetInfo
     * did not, so which one a title imports decided whether it believed a
     * controller existed. The Orange Box's chooser imports GetInfo (v1) and
     * never GetInfo2, so it saw zero pads, opened "SIXAXIS wireless controller
     * not detected", took the auto-OK, and opened it again -- forever, before
     * it ever finished booting. Both entry points describe the same hardware
     * and have to answer the same way. */
    u32 connected = 0;
    for (u32 i = 0; i < s_max_connect && i < PAD_MAX_HOST_PORTS; i++)
        if (s_host_state[i].connected || (i == 0 && !pad_port0_real())) connected++;

    vm_write32(gaddr + 0x00, s_max_connect);
    vm_write32(gaddr + 0x04, connected);
    vm_write32(gaddr + 0x08, pad_menu_bit() ? 1u : 0u);    /* system_info: CELL_PAD_INFO_INTERCEPTED */
    /* CellPadInfo (v1) sizes its arrays by CELL_MAX_PADS = 127, not by the 7
     * ports: vendor_id[127] @0x0C, product_id[127] @0x10A, status[127] @0x208.
     * Packed for 7 ports, status landed at 0x28 and GH3 -- which reads
     * info+0x208+port -- saw port 0 disconnected and never polled the pad. */
    for (u32 i = 0; i < CELL_PAD_MAX_PORT_NUM; i++) {
        int on = (i < s_max_connect && i < PAD_MAX_HOST_PORTS &&
                  (s_host_state[i].connected || (i == 0 && !pad_port0_real())));
        vm_write16(gaddr + 0x00C + i * 2, on ? 0x054C : 0);   /* vendor: Sony  */
        vm_write16(gaddr + 0x10A + i * 2, on ? 0x0268 : 0);   /* product: DS3  */
        vm_write8(gaddr + 0x208 + i, (u8)((on ? CELL_PAD_STATUS_CONNECTED : 0) | pad_status_take(i)));
    }
    return CELL_OK;
}

s32 cellPadGetInfo2(CellPadInfo2* info_guest)
{
    if (!s_pad_initialized)
        return CELL_PAD_ERROR_NOT_OPENED;

    if (!info_guest)
        return CELL_PAD_ERROR_INVALID_PARAMETER;

    /* Poll to get latest connection state */
    pad_poll_backend();

    /* Build in a local host struct, then copy to guest memory big-endian. */
    CellPadInfo2 _in; CellPadInfo2* info = &_in;
    memset(info, 0, sizeof(CellPadInfo2));
    info->max_connect = s_max_connect;
    info->system_info = pad_menu_bit() ? 1u : 0u;

    u32 connected = 0;
    for (u32 i = 0; i < s_max_connect && i < PAD_MAX_HOST_PORTS; i++) {
        /* Always present a virtual pad on port 0 (standard emulator behavior) so
         * boot flows that block until a controller is connected can proceed even
         * with no physical device attached. */
        if (s_host_state[i].connected || (i == 0 && !pad_port0_real())) {
            info->port_status[i]       = CELL_PAD_STATUS_CONNECTED | pad_status_take(i);
            info->port_setting[i]      = s_port_setting[i];
            info->device_capability[i] = CELL_PAD_CAPABILITY_PS3_CONFORMITY
                                       | CELL_PAD_CAPABILITY_PRESS_MODE
                                       | CELL_PAD_CAPABILITY_SENSOR_MODE
                                       | CELL_PAD_CAPABILITY_HP_ANALOG_STICK
                                       | CELL_PAD_CAPABILITY_ACTUATOR;
            info->device_type[i]       = CELL_PAD_DEV_TYPE_STANDARD;
            connected++;
        } else {
            info->port_status[i] = CELL_PAD_STATUS_DISCONNECTED | pad_status_take(i);
        }
    }
    info->now_connect = connected;

    /* copy to guest big-endian (CellPadInfo2 is all u32 fields) */
    {
        unsigned int ea = (unsigned int)(uintptr_t)info_guest;
        for (unsigned int _o = 0; _o < sizeof(CellPadInfo2); _o += 4)
            vm_write32((unsigned long long)ea + _o, *(u32*)((char*)info + _o));
    }
    return CELL_OK;
}

/* cellPadPeriphGetInfo -- the peripheral-class view of the pad ports (NID
 * 0x4CC9B68D). LBP polls this during boot; leaving it unresolved returned
 * CELL_OK with the caller's CellPadPeriphInfo left as uninitialised stack
 * garbage, so the game read junk port_status/pclass_type for all 7 ports.
 *
 * Layout (SDK cell/pad/pad_codes.h) -- all u32, so the whole struct marshals
 * big-endian in one sweep like cellPadGetInfo2:
 *   max_connect, now_connect, system_info,
 *   port_status[7], port_setting[7], device_capability[7],
 *   device_type[7], pclass_type[7], pclass_profile[7]
 * We report a standard DUALSHOCK-class pad (pclass_type STANDARD = 0, no
 * profile bits) mirroring the ports cellPadGetInfo2 already reports. */
s32 cellPadPeriphGetInfo(CellPadPeriphInfo* info_guest)
{
    if (!s_pad_initialized)
        return CELL_PAD_ERROR_NOT_OPENED;
    if (!info_guest)
        return CELL_PAD_ERROR_INVALID_PARAMETER;

    pad_poll_backend();

    CellPadPeriphInfo _in; CellPadPeriphInfo* info = &_in;
    memset(info, 0, sizeof(CellPadPeriphInfo));
    info->max_connect = s_max_connect;
    info->system_info = pad_menu_bit() ? 1u : 0u;

    u32 connected = 0;
    for (u32 i = 0; i < s_max_connect && i < CELL_PAD_MAX_PORT_NUM; i++) {
        /* Same virtual-pad-on-port-0 rule as cellPadGetInfo2, so both views of
         * the ports agree (a game that cross-checks them must see one truth). */
        if ((i < PAD_MAX_HOST_PORTS && s_host_state[i].connected) || (i == 0 && !pad_port0_real())) {
            info->port_status[i]       = CELL_PAD_STATUS_CONNECTED | pad_status_take(i);
            info->port_setting[i]      = s_port_setting[i];
            info->device_capability[i] = CELL_PAD_CAPABILITY_PS3_CONFORMITY
                                       | CELL_PAD_CAPABILITY_PRESS_MODE
                                       | CELL_PAD_CAPABILITY_SENSOR_MODE
                                       | CELL_PAD_CAPABILITY_HP_ANALOG_STICK
                                       | CELL_PAD_CAPABILITY_ACTUATOR;
            info->device_type[i]       = CELL_PAD_DEV_TYPE_STANDARD;
            info->pclass_type[i]       = CELL_PAD_PCLASS_TYPE_STANDARD;
            info->pclass_profile[i]    = 0;
            connected++;
        } else {
            info->port_status[i] = CELL_PAD_STATUS_DISCONNECTED | pad_status_take(i);
        }
    }
    info->now_connect = connected;

    { unsigned int ea = (unsigned int)(uintptr_t)info_guest;
      for (unsigned int _o = 0; _o < sizeof(CellPadPeriphInfo); _o += 4)
          vm_write32((unsigned long long)ea + _o, *(u32*)((char*)info + _o)); }

    { static int _n = 0;
      if (PS3_LOG_FIRST(_n, 2))
          printf("[cellPad] PeriphGetInfo(max=%u now=%u) -> STANDARD class\n",
                 info->max_connect, connected); }
    return CELL_OK;
}

s32 cellPadSetPortSetting(u32 port_no, u32 port_setting)
{
    printf("[cellPad] SetPortSetting(port=%u, setting=0x%X)\n",
           port_no, port_setting);

    if (!s_pad_initialized)
        return CELL_PAD_ERROR_NOT_OPENED;

    if (port_no >= CELL_PAD_MAX_PORT_NUM)
        return CELL_PAD_ERROR_INVALID_PARAMETER;

    s_port_setting[port_no] = port_setting;
    return CELL_OK;
}

/* cellPadInfoPressMode (NID 0x0E2DFAAD) / cellPadSetPressMode (NID 0xF83F8182)
 *
 * Press mode makes the digital buttons report an analog 0..255 pressure in the
 * extended part of CellPadData. A DS3 supports it, and the virtual pad reported
 * by cellPadGetInfo/GetInfo2 already advertises CELL_PAD_CAPABILITY_PRESS_MODE,
 * so these have to agree with that claim rather than fall through to the
 * unresolved-NID path.
 *
 * Info returns 1 when the port supports press mode; Set toggles it, recorded in
 * the same s_port_setting word cellPadSetPortSetting uses so a title that reads
 * the setting back sees what it asked for. */
s32 cellPadInfoPressMode(u32 port_no)
{
    if (!s_pad_initialized)
        return CELL_PAD_ERROR_NOT_OPENED;
    if (port_no >= CELL_PAD_MAX_PORT_NUM)
        return CELL_PAD_ERROR_INVALID_PARAMETER;
    return 1;                                  /* supported */
}

s32 cellPadSetPressMode(u32 port_no, u32 mode)
{
    if (!s_pad_initialized)
        return CELL_PAD_ERROR_NOT_OPENED;
    if (port_no >= CELL_PAD_MAX_PORT_NUM)
        return CELL_PAD_ERROR_INVALID_PARAMETER;
    if (mode)
        s_port_setting[port_no] |= CELL_PAD_SETTING_PRESS_ON;
    else
        s_port_setting[port_no] &= ~(u32)CELL_PAD_SETTING_PRESS_ON;
    return CELL_OK;
}

/* cellPadInfoSensorMode (NID 0x78200559) / cellPadSetSensorMode (NID 0xBE5BE3BA)
 *
 * The same pair for the SIXAXIS sensors, which the virtual pad also advertises
 * (CELL_PAD_CAPABILITY_SENSOR_MODE). Unresolved, Info answered 0 -- "no
 * sensors" from a pad whose capability word says otherwise -- and Set never
 * turned the sensor block of CellPadData on. With SENSOR_ON the packet grows to
 * CELL_PAD_LEN_CHANGE_SENSOR_ON and carries the at-rest readings (see
 * cellPadGetData), which is what a DS3 lying still reports. */
s32 cellPadInfoSensorMode(u32 port_no)
{
    if (!s_pad_initialized)
        return CELL_PAD_ERROR_NOT_OPENED;
    if (port_no >= CELL_PAD_MAX_PORT_NUM)
        return CELL_PAD_ERROR_INVALID_PARAMETER;
    return 1;                                  /* supported */
}

s32 cellPadSetSensorMode(u32 port_no, u32 mode)
{
    if (!s_pad_initialized)
        return CELL_PAD_ERROR_NOT_OPENED;
    if (port_no >= CELL_PAD_MAX_PORT_NUM)
        return CELL_PAD_ERROR_INVALID_PARAMETER;
    const u32 was = s_port_setting[port_no] & CELL_PAD_SETTING_SENSOR_ON;
    if (mode)
        s_port_setting[port_no] |= CELL_PAD_SETTING_SENSOR_ON;
    else
        s_port_setting[port_no] &= ~(u32)CELL_PAD_SETTING_SENSOR_ON;
    if (was != (s_port_setting[port_no] & CELL_PAD_SETTING_SENSOR_ON))
        printf("[cellPad] SetSensorMode(port %u) -> %s\n", port_no, mode ? "on" : "off");
    return CELL_OK;
}

s32 cellPadGetCapabilityInfo(u32 port_no, CellPadCapabilityInfo* info)
{
    if (!s_pad_initialized)
        return CELL_PAD_ERROR_NOT_OPENED;

    if (port_no >= CELL_PAD_MAX_PORT_NUM || !info)
        return CELL_PAD_ERROR_INVALID_PARAMETER;

    u32 info_ea = (u32)(uintptr_t)info;
    for (u32 i = 0; i < CELL_PAD_MAX_CODES; i++)
        vm_write32(info_ea + i * 4, 0);

    /* Report standard DualShock 3 capabilities */
    vm_write32(info_ea, CELL_PAD_CAPABILITY_PS3_CONFORMITY
                        | CELL_PAD_CAPABILITY_PRESS_MODE
                        | CELL_PAD_CAPABILITY_SENSOR_MODE
                        | CELL_PAD_CAPABILITY_HP_ANALOG_STICK
                        | CELL_PAD_CAPABILITY_ACTUATOR);

    return CELL_OK;
}

s32 cellPadSetActDirect(u32 port_no, CellPadActParam* param)
{
    if (!s_pad_initialized)
        return CELL_PAD_ERROR_NOT_OPENED;

    if (port_no >= CELL_PAD_MAX_PORT_NUM || !param)
        return CELL_PAD_ERROR_INVALID_PARAMETER;

    param = GUEST_PTR(param, CellPadActParam*);

    if (port_no >= PAD_MAX_HOST_PORTS)
        return CELL_OK;

    u16 lo, hi;
    pad_rumble_levels(param->motor[CELL_PAD_ACTUATOR_PARAM_SMALL],
                      param->motor[CELL_PAD_ACTUATOR_PARAM_LARGE], &lo, &hi);
    s_rumble[port_no].lo = lo;
    s_rumble[port_no].hi = hi;

#if PAD_BACKEND_XINPUT
    /* XInput keeps the motors at what they were last set to: no renewal. */
    if (s_host_state[port_no].connected) {
        XINPUT_VIBRATION vib;
        vib.wLeftMotorSpeed  = (WORD)lo;
        vib.wRightMotorSpeed = (WORD)hi;
        if (p_xi_set_state) p_xi_set_state((DWORD)port_no, &vib);
    }
    if (port_no == 0)   /* a DualSense serving port 0 (no-op otherwise) */
        pad_ds_rumble(param->motor[CELL_PAD_ACTUATOR_PARAM_SMALL], param->motor[CELL_PAD_ACTUATOR_PARAM_LARGE]);
#endif

#if PAD_BACKEND_SDL2
    pad_lock();
    pad_sdl_rumble_send((int)port_no);
    pad_unlock();
#endif

    return CELL_OK;
}

s32 cellPadClearBuf(u32 port_no)
{
    if (!s_pad_initialized)
        return CELL_PAD_ERROR_NOT_OPENED;

    /* libio (FW 4.93) cellPadClearBuf: port_no > 126 -> INVALID_PARAMETER, a
     * port that is not connected -> NO_DEVICE, as for cellPadGetData. */
    if (port_no >= CELL_MAX_PADS)
        return CELL_PAD_ERROR_INVALID_PARAMETER;
    if (port_no >= s_max_connect)
        return CELL_PAD_ERROR_NO_DEVICE;

    /* Nothing to clear in our implementation -- state is polled fresh */
    return CELL_OK;
}
