/* DualSense / DualShock 4 on Windows: the raw HID reader and the report decoder, against made-up devices and reports.
 * No controller, no XInput and no game is touched. The made-up device follows Windows' rule that a read with a buffer
 * smaller than the longest input report fails.
 *
 *   clang-cl /std:c17 /I include libs/input/tests/test_pad_sony_reports.c /Fetest_pad_sony.exe user32.lib && test_pad_sony.exe
 *
 * "test_pad_sony.exe dump" prints what the decoder makes of 200000 random 64-byte USB reports of each controller. Built a
 * second time with /DPAD_OLD /DPAD_SOURCE="\"path/to/older/cellPad.c\"" the output of the two must be the same file.
 */
#include <winsock2.h>
#include <windows.h>
#include <setupapi.h>
#include <stdio.h>
#include <stdint.h>

/* ---- the made-up device ---- */
static struct { int kind; USHORT pid; DWORD in_len; const unsigned char* rep; DWORD rep_len; int pad_to; int reads; int fails; int caps_ok; int feature_ok, features; const unsigned char* full; DWORD full_len; unsigned char feature_id; } dev;
static volatile LONG dev_stop, dev_opens;
/* ---- a made-up Bluetooth controller that lives in time (ms since the start of its case) ---- */
static struct { int on; ULONGLONG t0; DWORD from, off, back, fall;      /* reports from; silent from off to back; short again at fall */
                int busy; DWORD err, slow; int grants_nothing;          /* this many requests refused with err, each answer after slow ms */
                volatile LONG asks, full, same_handle, asking; HANDLE reader; DWORD ask_at[64]; volatile ULONGLONG sent; } live;
static DWORD live_ms(void) { return (DWORD)(GetTickCount64() - live.t0); }
static BOOL live_read(HANDLE h, unsigned char* buf, DWORD* n);
static DWORD open_err; static const wchar_t* open_path = L"made-up";
static BOOL fake_ReadFile(HANDLE h, void* buf, DWORD cap, DWORD* n, OVERLAPPED* o)
{
    (void)h; (void)o; *n = 0;
    if (live.on) return live_read(h, (unsigned char*)buf, n);
    if (dev_stop) { SetLastError(ERROR_DEVICE_NOT_CONNECTED); return FALSE; }
    if (cap < dev.in_len) { dev.fails++; SetLastError(ERROR_INVALID_USER_BUFFER); return FALSE; }
    const int full = dev.features && dev.feature_ok && dev.full;
    const unsigned char* src = full ? dev.full : dev.rep;
    const DWORD sl = full ? dev.full_len : dev.rep_len;
    memset(buf, 0, cap); memcpy(buf, src, sl);
    *n = dev.pad_to ? dev.in_len : sl;
    if (++dev.reads > 3) { dev_stop = 1; }
    return TRUE;
}
static HANDLE fake_CreateFileW(const wchar_t* p, DWORD a, DWORD s, void* sa, DWORD d, DWORD f, HANDLE t)
{ (void)p; (void)a; (void)s; (void)sa; (void)d; (void)f; (void)t; InterlockedIncrement(&dev_opens);
  if (open_err) { SetLastError(open_err); return INVALID_HANDLE_VALUE; } return (HANDLE)(intptr_t)(0x1234 + 4 * dev_opens); }
static BOOL fake_CloseHandle(HANDLE h) { (void)h; return TRUE; }
static void fake_Sleep(DWORD ms) { (void)ms; if (dev_stop || dev_opens >= 4) ExitThread(0); }
#define ReadFile fake_ReadFile
#define CreateFileW fake_CreateFileW
#define CloseHandle fake_CloseHandle
#define Sleep fake_Sleep
#define PAD_DS_ASK_DIV 10            /* the waits between two requests, ten times shorter */
#ifndef PAD_SOURCE
#define PAD_SOURCE "../cellPad.c"
#endif
#include PAD_SOURCE
#undef ReadFile
#undef CreateFileW
#undef CloseHandle
#undef Sleep

uint8_t* vm_base;
uint32_t ppu_vm_size;
int g_resv_store_active;
uint32_t g_ww_lo, g_ww_hi;
void ppu_resv_break_store(uint64_t ea) { (void)ea; }
void ps3_ww_report_inline(uint32_t a, uint64_t v, int w) { (void)a; (void)v; (void)w; }
int spu_coh_is_reserved(uint32_t a) { (void)a; return 0; }
void spu_coh_notify_write(uint32_t a) { (void)a; }
void spu_lockline_lock(void) {}
void spu_lockline_unlock(void) {}
u32 cellGcm_flip_request_count(void) { return 0; }
unsigned long long cellGcm_flips_completed(void) { return 0; }
unsigned long long ps3_qpc_us(void) { return 0; }
void (*volatile g_fight_pad)(unsigned short*);

static HDEVINFO WINAPI f_class(const GUID* g, PCWSTR e, HWND w, DWORD f) { (void)g; (void)e; (void)w; (void)f; return (HDEVINFO)(intptr_t)1; }
static BOOL WINAPI f_enum(HDEVINFO s, PSP_DEVINFO_DATA d, const GUID* g, DWORD i, PSP_DEVICE_INTERFACE_DATA o) { (void)s; (void)d; (void)g; (void)o; return i == 0; }
static BOOL WINAPI f_detail(HDEVINFO s, PSP_DEVICE_INTERFACE_DATA i, PSP_DEVICE_INTERFACE_DETAIL_DATA_W d, DWORD l, PDWORD r, PSP_DEVINFO_DATA x)
{ (void)s; (void)i; (void)l; (void)r; (void)x; wcscpy(d->DevicePath, open_path); return TRUE; }
static BOOL WINAPI f_destroy(HDEVINFO s) { (void)s; return TRUE; }
static BOOLEAN __stdcall f_attr(HANDLE h, pad_hidd_attributes* a) { (void)h; a->VendorID = 0x054C; a->ProductID = dev.pid; return TRUE; }
#ifndef PAD_OLD
static BOOLEAN __stdcall f_prep(HANDLE h, void** p) { (void)h; *p = &dev; return (BOOLEAN)dev.caps_ok; }
static BOOLEAN __stdcall f_free(void* p) { (void)p; return TRUE; }
static LONG __stdcall f_caps(void* p, pad_hidp_caps* c) { (void)p; c->InputReportByteLength = (USHORT)dev.in_len; c->FeatureReportByteLength = 64; return PAD_HIDP_STATUS_SUCCESS; }
#endif
#ifndef PAD_OLD
static BOOLEAN live_feature(HANDLE h, unsigned char* b, ULONG l)
{
    const LONG k = InterlockedIncrement(&live.asks) - 1;
    if (k < 64) live.ask_at[k] = live_ms();
    if (h == live.reader) live.same_handle = 1;       /* would wait for the reader's read, and the read for it */
    dev.feature_id = b[0];
    live.asking = 1;
    if (live.slow) Sleep(live.slow);
    live.asking = 0;
    if (l < 64 || k < live.busy) { SetLastError(live.err); return FALSE; }
    if (!live.grants_nothing) live.full = 1;
    return TRUE;
}
static BOOLEAN __stdcall f_feature(HANDLE h, void* b, ULONG l) { if (live.on) return live_feature(h, (unsigned char*)b, l); dev.features++; dev.feature_id = *(unsigned char*)b; if (l < 64 || !dev.feature_ok) { SetLastError(ERROR_GEN_FAILURE); return FALSE; } return TRUE; }
#endif

static int bad;
#define CHECK(c) do { if (!(c)) { bad++; printf("    FAILED line %d: %s\n", __LINE__, #c); } } while (0)

/* A made-up report: cross + right + L1 + options, left stick hard right, right stick centred, R2 pulled, motion words. */
static void put(unsigned char* r, int sticks, int buttons, int trig, int motion)
{
    r[sticks] = 0xFF; r[sticks + 1] = 0x80; r[sticks + 2] = 0x80; r[sticks + 3] = 0x80;
    r[buttons] = 0x20 | 2; r[buttons + 1] = 0x01 | 0x20; r[buttons + 2] = 0;
    r[trig] = 0; r[trig + 1] = 200;
    if (motion) { r[motion + 6] = 0x00; r[motion + 7] = 0x20; }        /* accel X = 8192 = 1 g: word 399 */
}

static void check_state(const char* name, const PadHostState* hs, int motion)
{
    const int was = bad;
    CHECK(hs->connected == 1);
    CHECK(hs->buttons == (CELL_PAD_CTRL_CROSS | CELL_PAD_CTRL_RIGHT | CELL_PAD_CTRL_L1 | CELL_PAD_CTRL_START | CELL_PAD_CTRL_R2));
    CHECK(hs->analog_lx == 255 || hs->analog_lx == 254); CHECK(hs->analog_ly == 128); CHECK(hs->analog_rx == 128); CHECK(hs->analog_ry == 128);
    CHECK(hs->trigger_l2 == 0); CHECK(hs->trigger_r2 == 200);
    CHECK(hs->has_motion == motion);
    if (motion) CHECK(hs->sensor[0] == 399);
    printf("%-58s %s\n", name, bad == was ? "ok" : "FAILED");
}

/* The whole way: device -> reader thread -> stored report -> poll. */
static int next_ok, next_nocaps; static const unsigned char* next_full;
static void run(const char* name, int kind, USHORT pid, DWORD in_len, const unsigned char* rep, DWORD len, int pad_to, int motion)
{
    memset(&dev, 0, sizeof dev);
    dev.kind = kind; dev.pid = pid; dev.in_len = in_len; dev.rep = rep; dev.rep_len = len; dev.pad_to = pad_to; dev.caps_ok = !next_nocaps;
    dev.feature_ok = next_ok; dev.full = next_full; dev.full_len = 78;
    dev_stop = 0; dev_opens = 0; s_ds_len = 0;
    PadHostState got; memset(&got, 0, sizeof got);
    /* The reader clears the report when the device goes, so the state is taken by a poll beside it: hold the end open. */
    HANDLE t = CreateThread(NULL, 0, pad_ds_thread, NULL, 0, NULL);
    WaitForSingleObject(t, 5000); CloseHandle(t);
    AcquireSRWLockExclusive(&s_ds_lock);
    s_ds_len = dev.reads ? (pad_to ? in_len : len) : 0;              /* what the last read left, before the "gone" mark */
    if (s_ds_len > sizeof s_ds_report) s_ds_len = sizeof s_ds_report;
    ReleaseSRWLockExclusive(&s_ds_lock);
    pad_poll_dualsense(&got);
    check_state(name, &got, motion);
    if (dev.fails) printf("    (%d reads refused for a short buffer, %ld opens)\n", dev.fails, dev_opens);
}

static void set_fakes(void)
{
    s_ds_started = 1;                /* no real device search */
    p_hidd_getattr = f_attr; p_sdi_getclassdevs = f_class; p_sdi_enumif = f_enum; p_sdi_getdetail = f_detail; p_sdi_destroy = f_destroy;
#ifndef PAD_OLD
    p_hidd_getprep = f_prep; p_hidd_freeprep = f_free; p_hidp_getcaps = f_caps; p_hidd_getfeature = f_feature;
#endif
}

static void dump(void)
{
    unsigned x = 12345;
    PadHostState hs; memset(&hs, 0, sizeof hs);
    for (int kind = 1; kind <= 2; kind++)
        for (int i = 0; i < 200000; i++) {
            for (int k = 0; k < 64; k++) { x = x * 1103515245u + 12345u; s_ds_report[k] = (u8)(x >> 16); }
            s_ds_report[0] = 0x01;                                        /* the only input report on USB */
            s_ds_len = 64; s_ds_kind = kind;
            const int r = pad_poll_dualsense(&hs);
            printf("%d", r);
            const unsigned char* p = &hs.analog_lx;
            printf(" %d %04x %d %d %d %d %d", hs.connected, hs.buttons, hs.has_motion, hs.sensor[0], hs.sensor[1], hs.sensor[2], hs.sensor[3]);
            for (int k = 0; k < 16; k++) printf(" %02x", p[k]);
            printf("\n");
        }
}

/* A report every 2 ms. Cross is down in every second 200 ms, so a poll can tell how old its picture is. */
static BOOL live_read(HANDLE h, unsigned char* buf, DWORD* n)
{
    static DWORD last;
    live.reader = h;
    for (;;) {
        if (dev_stop) { SetLastError(ERROR_DEVICE_NOT_CONNECTED); return FALSE; }
        const DWORD t = live_ms();
        if (t >= live.from && !(live.off && t >= live.off && t < live.back)) {
            if (live.fall && last < live.fall && t >= live.fall) live.full = 0;
            last = t;
            memset(buf, 0, dev.in_len);
            if (live.full) memcpy(buf, dev.full, dev.full_len); else memcpy(buf, dev.rep, dev.rep_len);
            const int b = !live.full ? (dev.in_len == 64 ? 8 : 5) : dev.kind == 1 ? 9 : 7;
            buf[b] = (unsigned char)((buf[b] & ~0x20) | ((t / 200) & 1 ? 0x20 : 0));
            *n = dev.in_len; live.sent = GetTickCount64();
            Sleep(2);
            return TRUE;
        }
        if (t >= live.from) live.full = 0;                        /* switched off: short again when it comes back */
        last = t; Sleep(1);
    }
}

#ifndef PAD_OLD
/* One case. want: requests expected (-1: at least 5), motion: whether there is motion at the end. */
static void live_run(const char* name, int kind, DWORD in_len, const unsigned char* rep, DWORD rep_len, const unsigned char* full, DWORD secs_ms, int want, int motion)
{
    const int was = bad;
    memset(&dev, 0, sizeof dev); dev.kind = kind; dev.pid = kind == 1 ? 0x0CE6 : 0x09CC; dev.in_len = in_len; dev.rep = rep; dev.rep_len = rep_len;
    dev.full = full; dev.full_len = 78; dev.caps_ok = 1;
    dev_stop = 0; dev_opens = 0; live.asks = live.full = live.same_handle = 0; live.t0 = GetTickCount64(); live.on = 1;
    HANDLE t = CreateThread(NULL, 0, pad_ds_thread, NULL, 0, NULL);
    PadHostState hs; memset(&hs, 0, sizeof hs);
    DWORD late = 0, since = 0, motion_at = 0;
    while (live_ms() < secs_ms) {
        Sleep(1);
        const int have = pad_poll_dualsense(&hs);
        const DWORD now = live_ms();
        const int quiet = now < live.from + 60 || (live.off && now >= live.off && now < live.back + 60);
        if (have && !quiet && !!(hs.buttons & CELL_PAD_CTRL_CROSS) != (int)((now / 200) & 1)) { if (!since) since = now; if (now - since > late) late = now - since; } else since = 0;
        if (have && hs.has_motion && !motion_at) motion_at = now;
    }
    CHECK(hs.connected == 1); CHECK(hs.has_motion == motion);
    CHECK(late < 100);                                                         /* the buttons never wait for a request */
    CHECK(!live.same_handle);
    if (want >= 0) CHECK(live.asks == want); else CHECK(live.asks >= 5);
    if (live.asks) { CHECK(dev.feature_id == (kind == 1 ? 0x09 : 0x02)); CHECK((int)live.ask_at[0] >= (int)live.from + PAD_DS_ASK_FIRST - 32); }
    dev_stop = 1; WaitForSingleObject(t, 5000); CloseHandle(t);
    while (live.asking) Sleep(5);
    Sleep(20);
    printf("%-58s %s (requests %ld, motion from %lu ms, buttons at most %lu ms late)\n", name, bad == was ? "ok" : "FAILED", (long)live.asks, (unsigned long)motion_at, (unsigned long)late);
    live.on = 0; live.from = live.off = live.back = live.fall = live.err = live.slow = 0; live.busy = live.grants_nothing = 0;
}

static void live_cases(const unsigned char* ds4_s, const unsigned char* ds4_f, const unsigned char* ds_s, const unsigned char* ds_f, const unsigned char* ds_usb)
{
    HANDLE t;
#ifndef PAD_PREV
    s_ds_ask_ev = CreateEventW(NULL, FALSE, FALSE, NULL);
    _putenv("HS_PAD_BT_MOTION=0");
    t = CreateThread(NULL, 0, pad_ds_ask_thread, NULL, 0, NULL); Sleep(20);
    live_run("HS_PAD_BT_MOTION=0: never asked", 1, 78, ds_s, 10, ds_f, 800, 0, 0);
    CHECK(WaitForSingleObject(t, 1000) == WAIT_OBJECT_0); CloseHandle(t);
    _putenv("HS_PAD_BT_MOTION=");
    t = CreateThread(NULL, 0, pad_ds_ask_thread, NULL, 0, NULL); CloseHandle(t);
#endif
    live.from = 700; live.busy = 1; live.err = ERROR_BUSY;
    live_run("DualSense switched on after the game, busy once", 1, 78, ds_s, 10, ds_f, 1500, 2, 1);
    live.from = 700; live.busy = 1; live.err = ERROR_BUSY;
    live_run("DualShock 4 switched on after the game, busy once", 2, 547, ds4_s, 10, ds4_f, 1500, 2, 1);
    live_run("DualSense on before the game, granted at once", 1, 78, ds_s, 10, ds_f, 900, 1, 1);
    live_run("DualShock 4 on before the game, granted at once", 2, 547, ds4_s, 10, ds4_f, 900, 1, 1);
    live.from = 300; live.busy = 10; live.err = ERROR_BUSY;
    live_run("busy ten times", 1, 78, ds_s, 10, ds_f, 4200, 11, 1);
    live.busy = 1000; live.err = ERROR_BUSY;
    live_run("always busy: buttons work", 1, 78, ds_s, 10, ds_f, 2500, -1, 0);
    live.busy = 2; live.err = ERROR_BUSY; live.slow = 700;
    live_run("busy twice, each answer 0.7 s late", 1, 78, ds_s, 10, ds_f, 3200, 3, 1);
    live.off = 800; live.back = 1500; live.err = ERROR_BUSY;
    live_run("silent for a while and back: asked again", 1, 78, ds_s, 10, ds_f, 2300, 2, 1);
    live.fall = 900;
    live_run("falls back to short reports: asked again", 1, 78, ds_s, 10, ds_f, 1700, 2, 1);
    live.busy = 1000; live.err = ERROR_GEN_FAILURE;
    live_run("refused with another error: buttons work", 2, 547, ds4_s, 10, ds4_f, 1500, -1, 0);
    live.busy = 3; live.err = ERROR_SEM_TIMEOUT;
    live_run("another error three times, then granted", 2, 547, ds4_s, 10, ds4_f, 1500, 4, 1);
    live.grants_nothing = 1;
    live_run("granted, but the reports stay short: asked again", 1, 78, ds_s, 10, ds_f, 2500, -1, 0);
    live_run("DualSense on USB: never asked", 1, 64, ds_usb, 64, NULL, 700, 0, 1);
}
#endif

int main(int argc, char** argv)
{
    set_fakes();
    if (argc > 1 && !strcmp(argv[1], "dump")) { dump(); return 0; }
    static unsigned char ds4_usb[64], ds4_s[10], ds4_f[78], ds_usb[64], ds_s[10], ds_f[78];
    ds4_usb[0] = 0x01; put(ds4_usb, 1, 5, 8, 14);
    ds4_s[0] = 0x01;   put(ds4_s, 1, 5, 8, 0);
    ds4_f[0] = 0x11;   put(ds4_f, 3, 7, 10, 16);
    ds_usb[0] = 0x01;  put(ds_usb, 1, 8, 5, 16);
    ds_s[0] = 0x01;    put(ds_s, 1, 5, 8, 0);
    ds_f[0] = 0x31;    put(ds_f, 2, 9, 6, 17);

    run("DualShock 4, USB, 64 bytes",                          2, 0x09CC, 64, ds4_usb, 64, 0, 1);
    run("DualShock 4 wireless adapter, USB, 64 bytes",         2, 0x0BA0, 64, ds4_usb, 64, 0, 1);
    run("DualShock 4, Bluetooth short, 10 bytes",              2, 0x09CC, 547, ds4_s, 10, 0, 0);
    run("DualShock 4, Bluetooth short, padded to 547",         2, 0x05C4, 547, ds4_s, 10, 1, 0);
    run("DualShock 4, Bluetooth full 0x11, 78 bytes",          2, 0x09CC, 547, ds4_f, 78, 0, 1);
    run("DualShock 4, Bluetooth full 0x11, padded to 547",     2, 0x05C4, 547, ds4_f, 78, 1, 1);
    run("DualSense, USB, 64 bytes",                            1, 0x0CE6, 64, ds_usb, 64, 0, 1);
    run("DualSense, Bluetooth short, 10 bytes",                1, 0x0CE6, 78, ds_s, 10, 0, 0);
    run("DualSense, Bluetooth short, padded to 78",            1, 0x0CE6, 78, ds_s, 10, 1, 0);
    run("DualSense, Bluetooth full 0x31, 78 bytes",            1, 0x0CE6, 78, ds_f, 78, 0, 1);

#ifndef PAD_OLD
    live_cases(ds4_s, ds4_f, ds_s, ds_f, ds_usb);

    /* A pad that is listed but cannot be opened: one line per device and error, four tries each. */
    static const struct { const wchar_t* path; DWORD err; unsigned lines; const char* name; } z[] = {
        { L"\\\\?\\hid#{00001124-0000-1000-8000-00805f9b34fb}_vid&0002054c_pid&0ce6#b&25a6a75b&0&0000#{4d1e55b2}", ERROR_SHARING_VIOLATION, 1, "DualSense on Bluetooth, held by another program" },
        { L"\\\\?\\hid#{00001124-0000-1000-8000-00805f9b34fb}_vid&0002054c_pid&0ce6#b&25a6a75b&0&0000#{4d1e55b2}", ERROR_ACCESS_DENIED, 2, "the same one, another error" },
        { L"\\\\?\\hid#vid_054c&pid_09cc&mi_03#8&1bb039a1&0&0000#{4d1e55b2}", ERROR_ACCESS_DENIED, 3, "DualShock 4 on USB" },
        { L"\\\\?\\hid#vid_046d&pid_c52b&mi_00#8&1bb039a1&0&0000#{4d1e55b2}", ERROR_ACCESS_DENIED, 3, "somebody else's keyboard: not named" },
    };
    for (int i = 0; i < 4; i++) {
        const int was = bad;
        dev_stop = 0; dev_opens = 0; open_err = z[i].err; open_path = z[i].path;
        HANDLE t = CreateThread(NULL, 0, pad_ds_thread, NULL, 0, NULL); WaitForSingleObject(t, 5000); CloseHandle(t);
        CHECK(dev_opens >= 4); CHECK(s_ds_refused_n == z[i].lines);
        printf("%-58s %s\n", z[i].name, bad == was ? "ok" : "FAILED");
    }
    open_err = 0; open_path = L"made-up";
    run("DualSense, USB: nothing is asked for", 1, 0x0CE6, 64, ds_usb, 64, 0, 1); CHECK(dev.features == 0);
    run("DualShock 4, USB: nothing is asked for", 2, 0x09CC, 64, ds4_usb, 64, 0, 1); CHECK(dev.features == 0);
#endif

    /* A real report: a DualSense at rest on Bluetooth, as Windows 10 gave it (longest input report 78 bytes, about 769 reports a
     * second, always number 01, zeros after the tenth byte). Byte 7 counts up in its upper six bits. Then the same with Cross. */
    {
        static unsigned char real[78] = { 0x01, 0x83, 0x7D, 0x82, 0x81, 0x08, 0x00, 0x1C, 0x00, 0x00, 0x00, 0x00 };
        for (int cross = 0; cross < 2; cross++) {
            const int was = bad;
            PadHostState hs; memset(&hs, 0, sizeof hs);
            real[5] = (unsigned char)(0x08 | (cross ? 0x20 : 0));
            memcpy(s_ds_report, real, sizeof real); s_ds_len = sizeof real; s_ds_kind = 1;
#ifndef PAD_OLD
            s_ds_bt = 1;
#endif
            CHECK(pad_poll_dualsense(&hs) == 1);
            CHECK(hs.buttons == (cross ? CELL_PAD_CTRL_CROSS : 0));
            CHECK(hs.analog_lx == 128 && hs.analog_ly == 128 && hs.analog_rx == 128 && hs.analog_ry == 128);
            CHECK(hs.trigger_l2 == 0); CHECK(hs.trigger_r2 == 0); CHECK(hs.has_motion == 0);
            printf("%-58s %s (buttons %04x, L2 %d, motion %d)\n", cross ? "real DualSense report, Cross pressed" : "real DualSense report, at rest",
                   bad == was ? "ok" : "FAILED", hs.buttons, hs.trigger_l2, hs.has_motion);
        }
    }

    /* The short mode through cellPadGetData: the left stick still stands in for the tilt. */
    {
        static unsigned char mem[1 << 16];
        vm_base = mem;
        memset(s_ds_report, 0, sizeof s_ds_report); memcpy(s_ds_report, ds4_s, 10); s_ds_len = sizeof s_ds_report; s_ds_kind = 2;
#ifndef PAD_OLD
        s_ds_bt = 1;
#endif
        s_xi_tried = 1;                     /* no real XInput pad; set before the init, which polls once */
        cellPadInit(1);
        s_port_setting[0] |= CELL_PAD_SETTING_SENSOR_ON;
        const int was = bad;
        cellPadGetData(0, (CellPadData*)(uintptr_t)0x1000);
        const unsigned o = 0x1004 + 2 * CELL_PAD_BTN_OFFSET_SENSOR_X;
        const unsigned tilt = (unsigned)mem[o] << 8 | mem[o + 1];
        CHECK(tilt >= 608 && tilt <= 610);          /* 512 + 113 sin 60: stick hard right */
        printf("%-58s %s (%u)\n", "short padded report: left stick steers the tilt", bad == was ? "ok" : "FAILED", tilt);
    }
    printf("%s, %d failed checks\n", bad ? "FAILED" : "all passed", bad);
    return bad != 0;
}
