/*
 * host_io.h -- a host program feeding the runtime its pad and taking its sound,
 * for builds with no host I/O backend of their own (PS3RECOMP_NULL_HOST_IO:
 * the PS5 title, whose platform layer owns the controllers and the audio port).
 *
 * Pad: set ps3recomp_host_pad_poll before the game starts. cellPad calls it on
 * the game's poll (on the polling thread, at most every few ms) for ports
 * 0..PS3RECOMP_HOST_PAD_PORTS-1; the callback fills in that port's state in
 * the PS3's terms (CELL_PAD_CTRL_* buttons = the PS3RECOMP_PAD_* bits below,
 * sticks/triggers 0-255 with 128 at rest, y down-positive as on the PS3).
 * Pressure-sensitive values are derived (255 while a button is down).
 *
 * Sound: ps3recomp_host_audio_enable(1), then call ps3recomp_host_audio_pull
 * from the host's audio thread: 48 kHz interleaved stereo signed 16-bit, the
 * PS3's mix (cellAudio's 256-frame blocks). It returns the frames it had;
 * the rest of the buffer is silence. While enabled, the mixer is paced by how
 * fast the host pulls (four blocks of latency), as by a real device.
 */
#ifndef PS3EMU_HOST_IO_H
#define PS3EMU_HOST_IO_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define PS3RECOMP_HOST_PAD_PORTS 4

/* the PS3's digital buttons (CELL_PAD_CTRL_*) */
enum {
    PS3RECOMP_PAD_SELECT = 1 << 0,  PS3RECOMP_PAD_L3 = 1 << 1,     PS3RECOMP_PAD_R3 = 1 << 2,
    PS3RECOMP_PAD_START = 1 << 3,   PS3RECOMP_PAD_UP = 1 << 4,     PS3RECOMP_PAD_RIGHT = 1 << 5,
    PS3RECOMP_PAD_DOWN = 1 << 6,    PS3RECOMP_PAD_LEFT = 1 << 7,   PS3RECOMP_PAD_L2 = 1 << 8,
    PS3RECOMP_PAD_R2 = 1 << 9,      PS3RECOMP_PAD_L1 = 1 << 10,    PS3RECOMP_PAD_R1 = 1 << 11,
    PS3RECOMP_PAD_TRIANGLE = 1 << 12, PS3RECOMP_PAD_CIRCLE = 1 << 13,
    PS3RECOMP_PAD_CROSS = 1 << 14,  PS3RECOMP_PAD_SQUARE = 1 << 15,
};

typedef struct ps3recomp_host_pad {
    int      connected;
    uint16_t buttons;                 /* PS3RECOMP_PAD_* */
    uint8_t  lx, ly, rx, ry;          /* 0..255, 128 at rest */
    uint8_t  l2, r2;                  /* 0..255 */
    int      has_motion;              /* sensor[] is valid */
    uint16_t sensor[4];               /* SIXAXIS: accel X, Y, Z, gyro yaw; 512 = rest, ~113 per g */
    int      intercepted;             /* the host's own menu has the controller (cellPad.c, HS_PAD_MENU_BIT) */
} ps3recomp_host_pad;

extern void (*ps3recomp_host_pad_poll)(int port, ps3recomp_host_pad* out);

void ps3recomp_host_audio_enable(int on);
int  ps3recomp_host_audio_pull(int16_t* frames, int count);

#ifdef __cplusplus
}
#endif

#endif /* PS3EMU_HOST_IO_H */
