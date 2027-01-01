/* The dead zone of a stick, straight and on the diagonals, on Windows (XInput and Sony pads). No controller and no game is touched.
 *
 *   clang-cl /std:c17 /I include libs/input/tests/test_pad_stick_range.c /Fetest_pad_stick.exe user32.lib && test_pad_stick.exe
 *
 * "test_pad_stick.exe table" prints the bytes the game gets for full and partial pushes, before and after.
 */
#include <winsock2.h>
#include <windows.h>
#include <setupapi.h>
#include <stdio.h>
#include <stdint.h>
#include <string.h>
#include "../cellPad.c"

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

static int bad;
#define CHECK(c, ...) do { if (!(c)) { bad++; printf("FAIL %s: ", #c); printf(__VA_ARGS__); printf("\n"); } } while (0)
static void old_way(int x, int y, u8* a, u8* b)
{ *a = pad_xinput_stick_to_u8((short)x, PAD_STICK_DEADZONE); *b = pad_xinput_stick_to_u8((short)y, PAD_STICK_DEADZONE); }
static int raw(double v) { v *= 32767.0; return v > 32767 ? 32767 : v < -32768 ? -32768 : (int)v; }
static double len(u8 a, u8 b) { return sqrt((a - 128.0) * (a - 128.0) + (b - 128.0) * (b - 128.0)) / 127.0; }
/* The limit between walking and running, measured in the game at seven angles from an axis (the length that ran, in 1/127.5). */
static int runs(u8 a, u8 b)
{
    static const double at[7] = { .816, .815, .845, .875, .913, .946, .954 };
    const double x = fabs(a - 128.0) / 127.5, y = fabs(b - 128.0) / 127.5; double t = atan2(x < y ? x : y, x < y ? y : x) * 180 / 3.14159265358979 / 7.5;
    int k = (int)t; if (k > 5) k = 5; t -= k;
    return sqrt(x * x + y * y) >= at[k] + (at[k + 1] - at[k]) * t;
}
int main(int argc, char** argv)
{
    /* run it twice: as it is, and with HS_STICK_STRETCH=0 in the environment; both must pass */
    u8 a, b, c, d; int k;
    if (argc > 1 && !strcmp(argv[1], "table")) {
        for (double deg = 0; deg <= 45; deg += 15) for (double p = 0.5; p < 1.13; p += p < 0.95 ? 0.1 : 0.11) {
            const double r = deg * 3.14159265358979 / 180; const int x = raw(p * sin(r)), y = raw(p * cos(r));
            old_way(x, y, &a, &b); pad_stick_to_u8((short)x, (short)y, &c, &d);
            printf("%2.0f deg, push %.2f: before %3d %3d %s, now %3d %3d %s\n", deg, p, a, b, runs(a, b) ? "run " : "walk", c, d, runs(c, d) ? "run" : "walk");
        }
        return 0;
    }
    /* straight pushes: the same bytes as before, for every value, also with the other axis dead centre */
    for (k = -32768; k <= 32767; k++) {
        old_way(k, 0, &a, &b); pad_stick_to_u8((short)k, 0, &c, &d); CHECK(a == c && b == d, "x %d: %d %d, was %d %d", k, c, d, a, b);
        old_way(0, k, &a, &b); pad_stick_to_u8(0, (short)k, &c, &d); CHECK(a == c && b == d, "y %d: %d %d, was %d %d", k, c, d, a, b);
        if (bad > 5) break;
    }
    /* and with a few counts of play on the other axis, within one step */
    for (k = -32768; k <= 32767; k += 7) { old_way(k, 0, &a, &b); pad_stick_to_u8((short)k, 516, &c, &d); CHECK(abs(a - c) <= 1 && abs(d - 128) <= 2, "x %d beside 516: %d %d, was %d", k, c, d, a); }
    /* at rest: nothing but the centre inside the dead zone, in every direction */
    for (k = 0; k < 3600; k++) for (int m = 1; m <= 7800; m += 311) {
        const double r = k * 3.14159265358979 / 1800; pad_stick_to_u8((short)(m * cos(r)), (short)(m * sin(r)), &a, &b);
        CHECK(a == 128 && b == 128, "rest, angle %.1f size %d: %d %d", k / 10.0, m, a, b);
    }
    /* a full push of a round stick runs in every direction; the direction stays; the four quarters are alike */
    for (k = 0; k < 3600; k++) {
        const double r = k * 3.14159265358979 / 1800; const int x = raw(cos(r)), y = raw(sin(r)); u8 e, f;
        pad_stick_to_u8((short)x, (short)y, &a, &b); CHECK(runs(a, b), "full push, angle %.1f: %d %d walks", k / 10.0, a, b);
        double w = atan2(b - 128.0, a - 128.0) - r; while (w > 3.1416) w -= 6.28318531; while (w < -3.1416) w += 6.28318531;
        CHECK(fabs(w) < 0.012, "angle %.1f turned by %.3f", k / 10.0, w);
        pad_stick_to_u8((short)-x, (short)-y, &e, &f); CHECK(abs((a - 128) + (e - 128)) <= 1 && abs((b - 128) + (f - 128)) <= 1, "angle %.1f: %d %d against %d %d", k / 10.0, a, b, e, f);
    }
    /* a longer push never gives less; no jump anywhere */
    for (k = 0; k <= 45; k++) {
        const double r = k * 3.14159265358979 / 180; double last = 0;
        for (int m = 0; m <= 1414; m++) {
            pad_stick_to_u8((short)raw(m / 1000.0 * cos(r)), (short)raw(m / 1000.0 * sin(r)), &a, &b); const double l = len(a, b);
            CHECK(l >= last - 0.012, "angle %d, push %.3f: %.3f after %.3f", k, m / 1000.0, l, last); CHECK(l <= last + 0.03, "angle %d, push %.3f jumps %.3f to %.3f", k, m / 1000.0, last, l); last = l;
        }
    }
    /* half a push stays a walk in every direction; a full push has room to spare */
    double lo = 9, hi = 0;
    for (k = 0; k <= 90; k++) {
        const double r = k * 3.14159265358979 / 180; double p = 0.3;
        for (; p < 1.2; p += 0.002) { pad_stick_to_u8((short)raw(p * cos(r)), (short)raw(p * sin(r)), &a, &b); if (runs(a, b)) break; }
        CHECK(p > 0.7, "angle %d runs from %.3f", k, p); if (p < lo) lo = p; if (p > hi) hi = p;
    }
    printf("she runs from %.3f to %.3f of a round stick's push, by angle\n", lo, hi); CHECK(hi < 1.0, "%.3f", hi);
    /* a round stick at 45 degrees: a walk before, a run now */
    old_way(raw(0.7071), raw(0.7071), &a, &b); pad_stick_to_u8((short)raw(0.7071), (short)raw(0.7071), &c, &d); printf("full diagonal: %d %d before, %d %d now\n", a, b, c, d); CHECK(!runs(a, b) && runs(c, d), "-");
    printf(bad ? "%d FAILED\n" : "all passed\n", bad); return bad != 0;
}
