// acam: camera A of the dual-rate pipeline, on the Pi 4B (since 2026-12-08), started by
// follow3d_dual.py, which reads its frame lines on stdout and sends commands to its -C port; the
// stereo calibration's camera B. Camera B is fastcam.c on the Pi 3B (fastcam.sh). Runs on either
// Pi; for a camera on the other Pi, -t / -u send the lines over the UART / UDP instead.
// The OV9281 stays in its full 1280x800 mode and switches between two
// settings, each written in one I2C burst under the sensor's group hold (no stream restart):
//
//   FAST  a band of rows (full width) at 1 ms exposure (-e) and gain -g, at the highest frame rate
//         that exposure allows: VTS = max(exposure + 30, band rows + VB_BAND) lines, so ~800 fps for
//         bands up to 100 rows (taller bands, when the object is uncertain, run slower). The band
//         follows this camera's own constant-acceleration filter, as fastcam's.
//   SLOW  the whole frame at 100 fps (-f) with the longest exposure that fits (VTS - 30 lines:
//         9.75 ms; -E), gain -j. Used for acquisition (new-object search) and whenever FAST missed
//         the object in -W (2) frames in a row; it searches from the prediction outwards and goes
//         back to FAST as soon as it finds the object.
//
// Brightness: at 1 ms the wall is only a few levels above black (recordings/ball_20261202: median
//   4 above the black level 16 at gain 154; at gain 248 64 % of the frame is less than 10 above
//   black, too dark for the detector), so FAST uses a high gain (248) and SLOW, whose point is to see
//   more, is brighter: 9.75 ms at gain 64 (4x), 2.5x FAST (~30 % too dark). One running background
//   (det3.h) at SLOW's brightness serves both: every frame is scaled to it around the black level by
//   its measured brightness (median of (p - black) / (bg - black) on a sparse grid), which also takes
//   out the lamps' 100 Hz flicker (+-12 % at 1 ms). FAST frames are noisier after the scaling.
// Settling: which frame a write lands in is known (the band writer's schedule, as fastcam), but
//   not whether the exposure of the first frame after a switch is the old or the new one. The
//   frame's measured brightness decides, with the line halfway (in log) between the two settings'
//   brightness (SLOW is 2.5x FAST, so a factor 1.59): close to its own settings' it is an ordinary
//   frame; close to the previous frame's settings' it still had those (exposure and gain) and is
//   searched, timed with the previous exposure (expo_us); neither: not searched (flag 2). Until
//   2026-12-15 any frame more than 35 % off its own settings was skipped: on that day's run 12 %
//   of camera A's frames while tracking, mostly the first band after a whole frame, which had the
//   whole frame's 9.75 ms exposure and gain (brightness 0.99 of SLOW, 10 ms after it), and mid-band
//   frames that were bright by flicker (0.56 against 0.40). The expected brightness is scaled by the
//   scene's light level, which follows the frames at their settings (~20 frames) and jumps to the
//   measured one after 2 exposure / gain rewrites that didn't help, so a real change of the light
//   can't get every frame skipped for good (skipped frames don't update the background). On
//   2026-12-17 that happened twice, at 0.62: not the light but the background, which crept up while
//   SLOW rows went into it scaled (see "running background" in main; now they go in raw).
// Frame sync: the frames are not phase locked (the period changes with the mode, and steering would
//   cost an I2C write per frame); the 10 Hz reference pulse only timestamps them: since_us = frame
//   timestamp - the latest edge before it, edge_rt_us = that edge's realtime, which is what puts
//   the other Pi's frames onto this one's clock (follow3d_dual.py's ClockMap: on the Pi 4B, acam's
//   frames give the edges, fastcam's are mapped). locked = 1 when the pulse is seen.
// Band in this mode: the array window is the default window's first row + y0 .. + h + (default
//   window rows - 800) - 1, as in the 640x400 mode (tools/crop/band_test.c measured that mode; this
//   one is unmeasured: check with a band test before trusting the band's rows). VB_BAND, the
//   blanking a band frame needs, is the 640x400 mode's 56 lines, to check as well.
// Frames: when frames queue up (a long search), the older ones are discarded ("drops").
// Detector: v3 (det3.h) scaled to 1280x800. Background: learned from the first -N slow frames, then
//   running: -U rows per slow frame, and the band of every -V th fast frame (rate 2^-A, dark 2^-D,
//   the target's box left out); -F threshold rows are rebuilt per slow frame and per updating fast
//   frame.
//
// Modes in the frame line (cmode): 0 FAST (band, following), 1 acquisition (SLOW, whole frames,
//   no target: the k darkest blobs; the fusion picks the object), 3 acquisition frame not searched
//   (-a rate), 4 SLOW re-search (the target was missed in FAST: window from the prediction, growing
//   until it is the whole frame or the next frame has arrived). miss counts the frames in a row
//   without the object, FAST and SLOW; after -W + -x of them (-x SLOW frames) the target is dropped
//   (acquisition).
// Commands (UDP -C port, and lines on the -t serial port; from follow3d_dual.py):
//   pred U V HU HV   the object is predicted at (U, V), search +-HU, +-HV (1280x800 px): in
//                    acquisition this starts the target there (SLOW re-search); while following,
//                    a target farther from it than the window is replaced by it
//   acq              drop the target, acquisition
//   hint U V R | line U1 V1 U2 V2 R   with -I: which blob to start on (as aimcam_crop)
//   spot 0|1         laser spot detection off / on (SLOW, whole frames, no target; galvo zero)
//   bg               learn the background from scratch again (-N slow frames)
// Frame line: aimcam_crop's layout, so one parser reads both cameras (follow3d_dual.py):
//   seq ts_us obj_u obj_v obj_px mode spot_u spot_v spot_status proc_us locked edge_rt_us m e_us
//   k [u v px]*k  y0 h gain trk tu tv tr flag  miss since_us wx0 wy0 wx1 wy1 grow cmode drops expo_us
//   (1280x800 px; y0 h = this frame's rows, 0 800 in SLOW; flag 1 = rows of this frame unknown,
//   2 = settling after a switch, both not searched; m = 0, e_us = 0; expo_us = this frame's exposure as
//   it really was: after an increase the first frame still has the old one, see expo_t).
//
// -P file.raw: replay, no camera: 1280x800 8-bit frames back to back (tools/record_ball.sh). Each file
//   frame is the next sensor frame, in FAST only its band rows are used; timestamps follow the
//   settings' frame periods; settings apply from the next frame; "the next frame has arrived" = a
//   frame period of CPU time. Tests the mode logic and the cost per frame, not the motion.
//
// usage: acam [-e fast_exposure_us (1000)] [-g fast_gain (248)] [-f slow_fps (100)] [-E slow_exposure_us
//             (longest)] [-j slow_gain (64)] [-M fast_fps_cap (none)] [-W misses_to_slow (2)]
//             [-x slow_misses_to_drop (5)] [-y band_min (48)] [-Y band_max (240)] [-p margin_px (20)]
//             [-G grow (2)] [-q jerk_psd px^2/s^5 (4e9)] [-a acq_fps] [-b black (16)] [-r percent (50)]
//             [-m min_px at 640x400 (12)] [-d dark_max (0.8)] [-k K (5)] [-U slow_update_rows (100)]
//             [-V fast_update_every (16)] [-A shift (4)] [-D dark_shift (8)] [-F refresh_rows (40)]
//             [-s spot_exposure_us (1000)] [-i spot_gain (16 = 1x)]
//             [-N learn_frames (25)] [-c spot_contrast (40)] [-n frames] [-l gpio_line (17)] [-S] [-Z] [-K]
//             [-u host:port] [-t tty] [-B baud] [-C port] [-Q n] [-I] [-v] [-P file.raw] [-O snapshot_file] [-o MB/s (24)]
//   -T h: band test (laser on, galvo still): 3 SLOW frames, then 7 FAST bands of h rows around the spot (offset
//     0, -16, +16, -32, +32 rows in turn); the spot is found in both, so its row in the band frames (y0 + row) can be
//     checked against the whole frames (frame line: spot_u spot_v, y0 h)
//   -s / -i: "spot 1" (galvo zero / start-of-run recal) takes whole frames at this exposure and gain, not SLOW's:
//     at SLOW's ~10 ms the laser spot is a saturated blob too big for the spot finder (seen 2026-12-16)
//   -K: laser always on: pixels > 1.5x the background stay out of it, small bright blobs out of the learn
//   -Q n: on stdout only every n-th FAST frame line (the UART and UDP get all of them)
//   -J s: test: at s seconds FAST's exposure and gain go to the sensor without the writer knowing (a
//     lost write); the brightness check should write them again within a few frames
//   -O file: snapshots, the raw rows of searched frames with their frame lines, and the background every
//     2 s, for snap_view.py (see snap_hdr_t). -o: at most this many MB/s of frames (the SD card writes ~28):
//     bands of ~150 rows at 400 fps are ~77 MB/s, so a band is saved every few frames and a whole SLOW frame
//     every ~4th; frames over the budget, or while the writer is >192 MB behind, are skipped, never waited for
// build: gcc -O3 -Wall -pthread -o acam acam.c -lm
#define _GNU_SOURCE
#include <errno.h>
#include <fcntl.h>
#include <getopt.h>
#include <linux/gpio.h>
#include <linux/i2c-dev.h>
#include <linux/i2c.h>
#include <linux/media-bus-format.h>
#include <linux/v4l2-subdev.h>
#include <linux/videodev2.h>
#include <math.h>
#include <netdb.h>
#include <netinet/in.h>
#include <poll.h>
#include <pthread.h>
#include <sched.h>
#include <signal.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <sys/socket.h>
#include <termios.h>
#include <time.h>
#include <unistd.h>

#define SPOT_WIN 48                // aimcam's 24 at 640x400
#include "spot.h"
#include "framesync.h"
#include "det3.h"

#define W 1280
#define H 800
#define S 2
#define NBUF 4
#define HBLANK 250                 // HTS 1530 px, as 640 + 890 at 640x400: the same line time
#define LINE_US (1530 / 192.0)
#define VB_FULL 110                // blanking lines of a whole frame
#define VB_BAND 56                 // ... of a band frame (640x400 mode's value; check in this mode)
#define EXPO_OFF 30                // exposure <= VTS - 30 lines
#define GH_LEAD_US 100.0           // a group-hold launch ending this long before the next frame start lands there
#define GH_GUARD_US 60.0           // ... and none ends closer than this to that boundary
#define PRED_US 15000.0            // a "pred" is used for this long
#define I2C_ADDR 0x60
#define KMAX 8
#define R_MEAS (1.0 * S * S)       // px^2, blob centroid

static volatile sig_atomic_t stop;
static void on_sig(int s) { (void)s; stop = 1; }
static double now_us(void) {
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return t.tv_sec * 1e6 + t.tv_nsec / 1e3;
}
static void die(const char *what) { perror(what); exit(1); }
static void set_ctrl(int fd, uint32_t id, int32_t val, const char *name) {
    struct v4l2_control c = {.id = id, .value = val};
    if (ioctl(fd, VIDIOC_S_CTRL, &c) < 0) die(name);
}
static speed_t baud_const(int b) {
    switch (b) {
        case 115200: return B115200;   case 230400: return B230400;   case 460800: return B460800;
        case 921600: return B921600;   case 1000000: return B1000000; case 1500000: return B1500000;
        case 2000000: return B2000000; case 2500000: return B2500000; case 3000000: return B3000000;
        case 3500000: return B3500000; case 4000000: return B4000000;
    }
    return 0;
}
static int open_tty(const char *path, int baud) {
    speed_t sp = baud_const(baud);
    if (!sp) { fprintf(stderr, "-B: unsupported baud rate %d\n", baud); exit(1); }
    int t = open(path, O_RDWR | O_NOCTTY | O_NONBLOCK);
    if (t < 0) die(path);
    struct termios tio;
    if (tcgetattr(t, &tio) < 0) die("tcgetattr");
    cfmakeraw(&tio);
    tio.c_cflag |= CLOCAL | CREAD;
    tio.c_cflag &= ~CRTSCTS;
    cfsetispeed(&tio, sp);
    cfsetospeed(&tio, sp);
    if (tcsetattr(t, TCSANOW, &tio) < 0) die("tcsetattr");
    tcflush(t, TCIOFLUSH);
    return t;
}
static double seg_dist(double u, double v, double u1, double v1, double u2, double v2) {
    double du = u2 - u1, dv = v2 - v1, l2 = du * du + dv * dv;
    double t = l2 > 0 ? ((u - u1) * du + (v - v1) * dv) / l2 : 0;
    t = t < 0 ? 0 : t > 1 ? 1 : t;
    return hypot(u - u1 - t * du, v - v1 - t * dv);
}

// ---------------------------------------------------------------- sensor settings and their schedule
// settings in effect from frame `seq` on, until the next entry
typedef struct { uint32_t seq; int y0, h, vts, expo, gain; } sched_t;
#define NSCHED 32
static sched_t sched[NSCHED];
static int nsched;
static uint32_t unc_seq[8];                       // frames whose settings aren't known
static int nunc;
static sched_t settings_for(uint32_t seq) {
    sched_t s = sched[0];
    for (int i = 0; i < nsched; i++)
        if ((int32_t)(sched[i].seq - seq) <= 0) s = sched[i];
    return s;
}
static void sched_add(sched_t s) {
    int n = 0;                                    // entries at or after s.seq are replaced
    for (int i = 0; i < nsched; i++)
        if ((int32_t)(sched[i].seq - s.seq) < 0) sched[n++] = sched[i];
    if (n == NSCHED) { memmove(sched, sched + 1, (NSCHED - 1) * sizeof *sched); n--; }
    sched[n++] = s;
    nsched = n;
}
static void sched_trim(uint32_t seq) {            // keep one entry at or before seq, and all later ones
    int keep = 0;
    for (int i = 0; i < nsched; i++)
        if ((int32_t)(sched[i].seq - seq) <= 0) keep = i;
    if (keep > 0) { memmove(sched, sched + keep, (nsched - keep) * sizeof *sched); nsched -= keep; }
}
static int is_uncertain(uint32_t seq) {
    for (int i = 0; i < nunc; i++) if (unc_seq[i] == seq) return 1;
    return 0;
}
static void add_uncertain(uint32_t seq) {
    if (nunc == 8) { memmove(unc_seq, unc_seq + 1, 7 * sizeof *unc_seq); nunc--; }
    unc_seq[nunc++] = seq;
}
static int same_set(sched_t a, sched_t b) {
    return a.y0 == b.y0 && a.h == b.h && a.vts == b.vts && a.expo == b.expo && a.gain == b.gain;
}

// ---------------------------------------------------------------- sensor registers over I2C
static int i2c_fd = -1;
static int reg_rd16(int reg) {
    uint8_t a[2] = {reg >> 8, reg & 0xff}, d[2];
    struct i2c_msg m[2] = {{I2C_ADDR, 0, 2, a}, {I2C_ADDR, I2C_M_RD, 2, d}};
    struct i2c_rdwr_ioctl_data x = {m, 2};
    if (ioctl(i2c_fd, I2C_RDWR, &x) < 0) return -1;
    return d[0] << 8 | d[1];
}
static int x_end = 1295, hts = 765, win_y0 = 0, win_extra = 16;   // read from the sensor at start
static int wr_raw(const uint8_t *b, int n) { return write(i2c_fd, b, n) == n ? 0 : -1; }
// Window, output size and VTS (one burst 0x3802..0x380f), and exposure (0x3500..2, lines x 16) and
// gain (0x3509) when eg, under group hold 0, then launch: separate writes, as fastcam.
static int write_set(sched_t s, int eg) {
    int ys = win_y0 + s.y0, ye = ys + s.h + win_extra - 1, r = 0;
    uint8_t gs[3] = {0x32, 0x08, 0x00}, ge[3] = {0x32, 0x08, 0x10}, gl[3] = {0x32, 0x08, 0xa0};
    uint8_t b[16] = {0x38, 0x02, ys >> 8, ys & 0xff, x_end >> 8, x_end & 0xff, ye >> 8, ye & 0xff,
                     W >> 8, W & 0xff, s.h >> 8, s.h & 0xff, hts >> 8, hts & 0xff, s.vts >> 8, s.vts & 0xff};
    uint32_t e = (uint32_t)s.expo << 4;
    uint8_t be[5] = {0x35, 0x00, (e >> 16) & 0x0f, (e >> 8) & 0xff, e & 0xff}, bg[3] = {0x35, 0x09, (uint8_t)s.gain};
    r |= wr_raw(gs, 3);
    r |= wr_raw(b, 16);
    if (eg) { r |= wr_raw(be, 5); r |= wr_raw(bg, 3); }
    r |= wr_raw(ge, 3);
    r |= wr_raw(gl, 3);
    return r;
}

// ---------------------------------------------------------------- settings writer thread (fastcam's)
// The frame loop posts the settings it wants for the next frame (the newest request wins); this
// thread writes them, never opens a group hold while the last launched group is still waiting for
// its frame boundary, avoids ending a write within GH_GUARD_US of a boundary, and enters in the
// schedule the frame the write lands in.
static pthread_mutex_t smu = PTHREAD_MUTEX_INITIALIZER;
static pthread_cond_t scv = PTHREAD_COND_INITIALIZER;
typedef struct { int valid; uint32_t seq; sched_t s; double bnd[6]; } wreq_t;   // bnd[i]: boundary of frame seq+i, us
static wreq_t wq;
static double w_est = 900, w_min = 1e9;
static int st_writes, st_k[6], st_unc, st_wait, st_drop;
static double st_wsum;
static sched_t written;                           // the last settings written (for the exposure / gain part)
static void *settings_writer(void *arg) {
    (void)arg;
    double pending = 0;
    for (;;) {
        pthread_mutex_lock(&smu);
        while (!wq.valid && !stop) pthread_cond_wait(&scv, &smu);
        if (stop) { pthread_mutex_unlock(&smu); break; }
        wreq_t r = wq;
        wq.valid = 0;
        double we = w_est, wm = w_min;
        pthread_mutex_unlock(&smu);
        if (pending > r.bnd[1] - GH_GUARD_US) {   // the frame it is for already gets the last write
            pthread_mutex_lock(&smu);
            st_drop++;
            pthread_mutex_unlock(&smu);
            continue;
        }
        int waited = 0;
        while (now_us() < pending + 30) waited = 1;
        double tw = now_us();
        for (int i = 1; i < 6; i++)
            if (tw + we > r.bnd[i] - GH_GUARD_US && tw + wm < r.bnd[i] + GH_GUARD_US) {
                double until = r.bnd[i] + GH_GUARD_US - wm;
                while (now_us() < until) {}
                waited = 1;
                break;
            }
        int eg = r.s.expo != written.expo || r.s.gain != written.gain;
        double w0 = now_us();
        int err = write_set(r.s, eg);
        double done = now_us(), wd = done - w0;
        int land = 1;
        while (land < 5 && done > r.bnd[land]) land++;
        pthread_mutex_lock(&smu);
        if (err) perror("settings write");
        else written = r.s;
        w_est = wd > w_est ? wd : 0.98 * w_est + 0.02 * wd;
        if (wd < w_min) w_min = wd;
        if (land > 1 && done - r.bnd[land - 1] < GH_GUARD_US / 2) { add_uncertain(r.seq + land - 1); st_unc++; }
        if (land < 5 && r.bnd[land] - done < GH_GUARD_US / 2) { add_uncertain(r.seq + land); st_unc++; land++; }
        sched_t e = r.s;
        e.seq = r.seq + land;
        if (!err) sched_add(e);
        st_writes++;
        st_k[land < 5 ? land : 5]++;
        st_wsum += wd;
        st_wait += waited;
        pthread_mutex_unlock(&smu);
        pending = r.bnd[land < 5 ? land : 5];
    }
    return NULL;
}

// ---------------------------------------------------------------- the frame being searched
// Rows are copied out of the buffer only when something needs them (window, background rows), with
// the brightness scaling applied; only the rows this frame has (its band) exist.
static det3_t D;
static uint8_t img[W * H];
static uint8_t rawimg[W * H];                     // unscaled SLOW rows for the running background
static uint32_t rowmark[H], cur_mark = 1;
static const uint8_t *src;                        // buffer: row y of the frame at src + (y - src_y0) * src_bpl
static int src_bpl = W, src_y0 = 0, src_y1 = H;
static uint8_t lut[256];
static int use_lut;
static void ensure_rows(int y0, int y1) {
    if (y0 < src_y0) y0 = src_y0;
    if (y1 > src_y1) y1 = src_y1;
    for (int y = y0; y < y1; y++) {
        if (rowmark[y] == cur_mark) continue;
        uint8_t *d = img + y * W;
        memcpy(d, src + (size_t)(y - src_y0) * src_bpl, W);
        if (use_lut) for (int x = 0; x < W; x++) d[x] = lut[d[x]];
        rowmark[y] = cur_mark;
    }
}
// brightness above black against the background's (det3_gain's rule, but relative to the black level,
// since FAST frames are ~2.5x darker than the background): median of (p - black) / (bg - black) on a
// sparse grid of rows [src_y0, src_y1), straight from the buffer
static double frame_gain(void) {
    uint32_t hist[512] = {0}, cnt = 0;
    for (int y = src_y0 + 4; y < src_y1; y += 8)
        for (int x = 8; x < W; x += 16) {
            int bgv = D.bg[y * W + x] - D.black;
            if (bgv < 8 || bgv + D.black >= D3_BRIGHT || D.near[y * W + x]) continue;
            int p = src[(size_t)(y - src_y0) * src_bpl + x] - D.black;
            int r = (int)(256.0 * (p > 0 ? p : 0) / bgv + 0.5);
            hist[r > 511 ? 511 : r]++;
            cnt++;
        }
    if (cnt < 50) return 1.0;
    uint32_t acc = 0;
    for (int r = 0; r < 512; r++) if ((acc += hist[r]) * 2 >= cnt) return r / 256.0 > 0.02 ? r / 256.0 : 0.02;
    return 1.0;
}

// ---- -O: snapshots, the raw pixels of the frames searched (before the brightness scaling) with their
//      frame line, for checking the detection offline (snap_view.py). The main loop copies a frame
//      into a RAM ring (only if the -o rate budget and the ring allow it: never waits); a writer
//      thread at normal priority streams the ring to the file. Records, back to back:
//        snap_hdr_t (32 bytes), line_len bytes of the frame line (with its '\n'), w * h pixels
//      kind 0: a frame, rows y0 .. y0 + h - 1 of the 1280x800 picture; kind 1: the background (det3's
//      8-bit bg, whole frame, after each learn and every 2 s; line_len 0).
typedef struct {
    char magic[4];                                // "ASN1"
    uint16_t kind, w, y0, h;
    uint32_t seq;
    int64_t ts;                                   // the frame's timestamp, us (as in the frame line)
    uint32_t line_len, reserved;
} snap_hdr_t;
_Static_assert(sizeof(snap_hdr_t) == 32, "snapshot header");
#define SNAP_RING (192u << 20)                    // bytes: ~7 s of writing at the SD card's ~28 MB/s
static const char *snap_path;
static double snap_mbps = 24, snap_tokens, snap_t;
static uint8_t *snap_ring;
static size_t snap_w, snap_r, snap_used;
static int snap_fd = -1, snap_stop, snap_dead;
static long long snap_written;
static int st_snap, st_snap_rate, st_snap_full;
static long long snap_n, snap_rate_n, snap_full_n;
static pthread_mutex_t snap_mu = PTHREAD_MUTEX_INITIALIZER;
static pthread_cond_t snap_cv = PTHREAD_COND_INITIALIZER;
static size_t snap_put(size_t pos, const void *p, size_t n) {
    const uint8_t *s = p;
    while (n) {
        size_t k = SNAP_RING - pos;
        if (k > n) k = n;
        memcpy(snap_ring + pos, s, k);
        pos = (pos + k) % SNAP_RING;
        s += k;
        n -= k;
    }
    return pos;
}
static void snap_add(int kind, uint32_t seq, int64_t ts, int y0, int h, const uint8_t *rows, int bpl, const char *line,
                     int len) {
    if (!snap_ring || snap_dead) return;
    size_t need = sizeof(snap_hdr_t) + (size_t)len + (size_t)W * h;
    if (kind == 0) {                              // rate budget: -o MB/s, bursts up to 1 s of it
        double now = now_us();
        snap_tokens += (now - snap_t) * snap_mbps;    // MB/s x us = bytes
        snap_t = now;
        if (snap_tokens > snap_mbps * 1e6) snap_tokens = snap_mbps * 1e6;
        if (snap_tokens < (double)need) { st_snap_rate++; snap_rate_n++; return; }
    }
    pthread_mutex_lock(&snap_mu);
    size_t freeb = SNAP_RING - snap_used;
    pthread_mutex_unlock(&snap_mu);
    if (need > freeb) { st_snap_full++; snap_full_n++; return; }   // the writer is behind: skip, don't wait
    if (kind == 0) snap_tokens -= need;
    snap_hdr_t hd = {{'A', 'S', 'N', '1'}, (uint16_t)kind, W, (uint16_t)y0, (uint16_t)h, seq, ts, (uint32_t)len, 0};
    size_t pos = snap_put(snap_w, &hd, sizeof hd);
    pos = snap_put(pos, line, len);
    for (int y = 0; y < h; y++) pos = snap_put(pos, rows + (size_t)y * bpl, W);
    pthread_mutex_lock(&snap_mu);
    snap_w = pos;
    snap_used += need;
    pthread_cond_signal(&snap_cv);
    pthread_mutex_unlock(&snap_mu);
    if (kind == 0) { st_snap++; snap_n++; }
}
static void *snap_writer(void *arg) {
    (void)arg;
    struct sched_param sp = {.sched_priority = 0};
    pthread_setschedparam(pthread_self(), SCHED_OTHER, &sp);   // not the main loop's real-time priority
    pthread_mutex_lock(&snap_mu);
    for (;;) {
        while (!snap_used && !snap_stop) pthread_cond_wait(&snap_cv, &snap_mu);
        if (!snap_used) break;
        size_t r = snap_r, n = snap_used;
        if (n > SNAP_RING - r) n = SNAP_RING - r;
        if (n > (4u << 20)) n = 4u << 20;
        pthread_mutex_unlock(&snap_mu);
        ssize_t wr = write(snap_fd, snap_ring + r, n);
        pthread_mutex_lock(&snap_mu);
        if (wr <= 0) {
            perror("snapshot file (snapshots stop)");
            snap_dead = 1;
            break;
        }
        snap_r = (r + (size_t)wr) % SNAP_RING;
        snap_used -= (size_t)wr;
        snap_written += wr;
    }
    pthread_mutex_unlock(&snap_mu);
    return NULL;
}

typedef struct {
    int state;                                    // 0 none, 1 measured this frame, 2 coasting
    d3kf_t ku, kv;
    double t, r, v_meas;                          // filter time (us), object radius (px), last measured v
} target_t;

int main(int argc, char **argv) {
    double test_stuck = 0;                        // -J s: test the rewrite (see usage)
    double expo_spot_us = 1000;
    int gain_spot = 16;
    double expo_f_us = 1000, expo_s_us = -1, slow_fps = 100, fast_cap = 0, margin = 20, grow = 2, q = 4e9, acq_fps = -1;
    int gain_f = 248, gain_s = -1, switch_after = 2, lost_runs = 5, hmin = 48, hmax = 240, kmax = 5, minc = 40;
    int upd_rows = 100, fast_every = 16, ref_rows = 40, nlearn = 25, nmax = 0, gline = 17, use_sync = 1, fill_static = 1, laser_on = 0, band_test = 0;
    int baud = 3000000, ctrl_port = 0, indep = 0, verbose = 0, qevery = 1, o;
    const char *peer = NULL, *tty = NULL, *replay = NULL;
    det3_init(&D, W, H, S);
    D.black = 16; D.shift = 4; D.dark_shift = 8;
    while ((o = getopt(argc, argv, "e:g:f:E:j:M:W:x:y:Y:p:G:q:a:b:r:m:d:k:U:V:A:D:F:N:c:n:l:Su:t:B:C:Q:IvP:ZKT:O:o:J:s:i:")) != -1) switch (o) {
        case 'e': expo_f_us = atof(optarg); break;
        case 'g': gain_f = atoi(optarg); break;
        case 'f': slow_fps = atof(optarg); break;
        case 'E': expo_s_us = atof(optarg); break;
        case 'j': gain_s = atoi(optarg); break;
        case 'M': fast_cap = atof(optarg); break;
        case 'W': switch_after = atoi(optarg); break;
        case 'x': lost_runs = atoi(optarg); break;
        case 'y': hmin = atoi(optarg); break;
        case 'Y': hmax = atoi(optarg); break;
        case 'p': margin = atof(optarg); break;
        case 'G': grow = atof(optarg); break;
        case 'q': q = atof(optarg); break;
        case 'a': acq_fps = atof(optarg); break;
        case 'b': D.black = atoi(optarg); break;
        case 'r': D.ratio = atoi(optarg); break;
        case 'm': D.nmin = atoi(optarg); break;
        case 'd': D.dark_max = atof(optarg); break;
        case 'k': kmax = atoi(optarg); if (kmax < 1) kmax = 1; if (kmax > KMAX) kmax = KMAX; break;
        case 'U': upd_rows = atoi(optarg); break;
        case 'V': fast_every = atoi(optarg); break;
        case 'A': D.shift = atoi(optarg); break;
        case 'D': D.dark_shift = atoi(optarg); break;
        case 'F': ref_rows = atoi(optarg); break;
        case 'N': nlearn = atoi(optarg); break;
        case 'c': minc = atoi(optarg); break;
        case 'n': nmax = atoi(optarg); break;
        case 'l': gline = atoi(optarg); break;
        case 'S': use_sync = 0; break;
        case 'Z': fill_static = 0; break;
        case 'K': laser_on = 1; break;
        case 'T': band_test = atoi(optarg); break;
        case 'u': peer = optarg; break;
        case 't': tty = optarg; break;
        case 'B': baud = atoi(optarg); break;
        case 'C': ctrl_port = atoi(optarg); break;
        case 'Q': qevery = atoi(optarg); if (qevery < 1) qevery = 1; break;
        case 'I': indep = 1; break;
        case 'v': verbose = 1; break;
        case 'P': replay = optarg; break;
        case 'O': snap_path = optarg; break;
        case 'o': snap_mbps = atof(optarg); break;
        case 'J': test_stuck = atof(optarg); break;
        case 's': expo_spot_us = atof(optarg); break;
        case 'i': gain_spot = atoi(optarg); break;
        default:
            fprintf(stderr, "usage: see the comments at the top of acam.c\n");
            return 1;
    }
    // ---- the two settings
    int vts_s = (int)lround(1e6 / slow_fps / LINE_US - 0.95);
    if (vts_s < H + VB_FULL) { fprintf(stderr, "-f %.0f: too fast for whole 1280x800 frames\n", slow_fps); return 1; }
    int expo_s = expo_s_us > 0 ? (int)lround(expo_s_us / LINE_US) : vts_s - EXPO_OFF;
    if (expo_s < 1 || expo_s > vts_s - EXPO_OFF) {
        fprintf(stderr, "-E: the slow exposure must be at most %.0f us at %.0f fps\n", (vts_s - EXPO_OFF) * LINE_US, slow_fps);
        return 1;
    }
    int expo_f = (int)lround(expo_f_us / LINE_US);
    if (expo_f < 1 || expo_f >= expo_s) { fprintf(stderr, "-e: the fast exposure must be shorter than the slow one\n"); return 1; }
    if (gain_s < 0) gain_s = 64;
    if (gain_s < 16) gain_s = 16;
    if (gain_s > 255 || gain_f < 16 || gain_f > 255) { fprintf(stderr, "gains must be 16..255\n"); return 1; }
    hmin &= ~1; hmax &= ~1;
    if (hmin < 16 || hmin > hmax || hmax > H) { fprintf(stderr, "need 16 <= -y <= -Y <= %d\n", H); return 1; }
    int vts_fmin = expo_f + EXPO_OFF > hmin + VB_BAND ? expo_f + EXPO_OFF : hmin + VB_BAND;
    if (fast_cap > 0) {
        int vc = (int)lround(1e6 / fast_cap / LINE_US - 0.95);
        if (vc > vts_fmin) vts_fmin = vc;
    }
    if (acq_fps <= 0) acq_fps = slow_fps;
    if (grow < 1.1) grow = 1.1;
    if (lost_runs < 1) lost_runs = 1;
    if (switch_after < 1) switch_after = 1;
    if (D.shift < 1 || D.dark_shift < D.shift || upd_rows < 1 || ref_rows < 1 || fast_every < 1) {
        fprintf(stderr, "need 1 <= -A <= -D, -U, -V, -F >= 1\n");
        return 1;
    }
    const sched_t SLOW = {0, 0, H, vts_s, expo_s, gain_s};
    int expo_sp = (int)lround(expo_spot_us / LINE_US);
    if (expo_sp < 1) expo_sp = 1;
    if (expo_sp > vts_s - EXPO_OFF) expo_sp = vts_s - EXPO_OFF;
    if (gain_spot < 16) gain_spot = 16;
    const sched_t SPOT = {0, 0, H, vts_s, expo_sp, gain_spot};   // "spot 1": whole frames short enough for the laser spot
    double expo_fs = expo_f * LINE_US / 1e6;
#define FAST_SET(y0_, h_) ((sched_t){0, (y0_), (h_), (h_) + VB_BAND > vts_fmin ? (h_) + VB_BAND : vts_fmin, expo_f, gain_f})
#define PERIOD_US(s_) (((s_).vts + 0.95) * LINE_US)

    // ---- outputs, commands
    int ufd = -1;
    struct sockaddr_storage paddr;
    socklen_t plen = 0;
    if (peer) {
        char hostbuf[128], *colon;
        snprintf(hostbuf, sizeof hostbuf, "%s", peer);
        if (!(colon = strrchr(hostbuf, ':'))) { fprintf(stderr, "-u wants host:port\n"); return 1; }
        *colon = 0;
        struct addrinfo hints = {.ai_family = AF_INET, .ai_socktype = SOCK_DGRAM}, *ai;
        if (getaddrinfo(hostbuf, colon + 1, &hints, &ai) != 0) { fprintf(stderr, "can't resolve %s\n", peer); return 1; }
        memcpy(&paddr, ai->ai_addr, ai->ai_addrlen);
        plen = ai->ai_addrlen;
        freeaddrinfo(ai);
        if ((ufd = socket(AF_INET, SOCK_DGRAM, 0)) < 0) die("socket");
    }
    int tfd = tty ? open_tty(tty, baud) : -1;
    int cfd_ctrl = -1;
    if (ctrl_port > 0) {
        struct sockaddr_in ca = {.sin_family = AF_INET, .sin_port = htons(ctrl_port), .sin_addr.s_addr = htonl(INADDR_ANY)};
        if ((cfd_ctrl = socket(AF_INET, SOCK_DGRAM | SOCK_NONBLOCK, 0)) < 0 || bind(cfd_ctrl, (struct sockaddr *)&ca, sizeof ca) < 0)
            die("control port (-C)");
    }
    signal(SIGINT, on_sig);
    signal(SIGTERM, on_sig);
    signal(SIGHUP, on_sig);
    signal(SIGPIPE, SIG_IGN);

    // ---- camera (or replay file)
    fsync_t fsy = {0};
    int gfd = -1, sd = -1, fd = -1, type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    uint8_t *map[NBUF];
    FILE *rf = NULL;
    static uint8_t rbuf[W * H];
    sched[0] = SLOW;
    nsched = 1;
    written = SLOW;
    pthread_t wth;
    if (replay) {
        if (!(rf = fopen(replay, "rb"))) die(replay);
        use_sync = 0;
    } else {
        if (use_sync) {                           // the pulse's edges only (no phase lock)
            fs_init(&fsy, 10, 10, 0, 0, 0);
            int cfd = open("/dev/gpiochip0", O_RDWR);
            struct gpio_v2_line_request req = {.num_lines = 1, .event_buffer_size = 64};
            req.offsets[0] = gline;
            snprintf(req.consumer, sizeof req.consumer, "acam");
            req.config.flags = GPIO_V2_LINE_FLAG_INPUT | GPIO_V2_LINE_FLAG_EDGE_RISING | GPIO_V2_LINE_FLAG_BIAS_PULL_DOWN;
            if (cfd >= 0 && ioctl(cfd, GPIO_V2_GET_LINE_IOCTL, &req) == 0) gfd = req.fd;
            else { perror("gpio line for the reference pulse (frames without since_us)"); use_sync = 0; }
        }
        // Lock memory only as root: as a normal user MCL_FUTURE can succeed under the 8 MB
        // RLIMIT_MEMLOCK and then make every later allocation (the background learn) fail.
        if (geteuid() == 0 && mlockall(MCL_CURRENT | MCL_FUTURE) < 0) { /* fine without */ }
        struct sched_param spar = {.sched_priority = 50};
        sched_setscheduler(0, SCHED_FIFO, &spar);
        sd = open("/dev/v4l-subdev0", O_RDWR);
        fd = open("/dev/video0", O_RDWR | O_NONBLOCK);
        if (sd < 0 || fd < 0) die("open camera");
        if ((i2c_fd = open("/dev/i2c-10", O_RDWR)) < 0 || ioctl(i2c_fd, I2C_SLAVE_FORCE, I2C_ADDR) < 0) die("/dev/i2c-10");
        struct v4l2_subdev_format sf = {.which = V4L2_SUBDEV_FORMAT_ACTIVE, .pad = 0};
        sf.format = (struct v4l2_mbus_framefmt){.width = W, .height = H, .code = MEDIA_BUS_FMT_Y8_1X8, .field = V4L2_FIELD_NONE};
        if (ioctl(sd, VIDIOC_SUBDEV_S_FMT, &sf) < 0) die("subdev format");
        struct v4l2_format f = {.type = V4L2_BUF_TYPE_VIDEO_CAPTURE};
        f.fmt.pix = (struct v4l2_pix_format){.width = W, .height = H, .pixelformat = V4L2_PIX_FMT_GREY, .field = V4L2_FIELD_NONE};
        if (ioctl(fd, VIDIOC_S_FMT, &f) < 0) die("video format");
        src_bpl = f.fmt.pix.bytesperline;
        set_ctrl(sd, V4L2_CID_HBLANK, HBLANK, "hblank");
        set_ctrl(sd, V4L2_CID_VBLANK, vts_s - H, "vblank");   // SLOW until the first switch
        set_ctrl(sd, V4L2_CID_EXPOSURE, expo_s, "exposure");
        set_ctrl(sd, V4L2_CID_ANALOGUE_GAIN, gain_s, "gain (slow)");
        { struct v4l2_queryctrl qc = {.id = V4L2_CID_ANALOGUE_GAIN};
          if (ioctl(sd, VIDIOC_QUERYCTRL, &qc) == 0 && gain_f > qc.maximum) {
              fprintf(stderr, "-g %d: the sensor's analogue gain goes up to %d\n", gain_f, qc.maximum);
              return 1;
          } }
        set_ctrl(sd, V4L2_CID_HFLIP, 0, "hflip");     // as the calibration (see aimcam.c)
        set_ctrl(sd, V4L2_CID_VFLIP, 0, "vflip");
        struct v4l2_requestbuffers rb = {.count = NBUF, .type = V4L2_BUF_TYPE_VIDEO_CAPTURE, .memory = V4L2_MEMORY_MMAP};
        if (ioctl(fd, VIDIOC_REQBUFS, &rb) < 0) die("reqbufs");
        for (int i = 0; i < NBUF; i++) {
            struct v4l2_buffer b = {.index = i, .type = rb.type, .memory = rb.memory};
            if (ioctl(fd, VIDIOC_QUERYBUF, &b) < 0) die("querybuf");
            map[i] = mmap(NULL, b.length, PROT_READ, MAP_SHARED, fd, b.m.offset);
            if (map[i] == MAP_FAILED) die("mmap");
            if (ioctl(fd, VIDIOC_QBUF, &b) < 0) die("qbuf");
        }
        if (ioctl(fd, VIDIOC_STREAMON, &type) < 0) die("streamon");
        int xe = reg_rd16(0x3804), hh = reg_rd16(0x380c), wy0 = reg_rd16(0x3802), wy1 = reg_rd16(0x3806);
        if (xe > 0) x_end = xe;
        if (hh > 0) hts = hh;
        if (wy0 >= 0 && wy1 > wy0) { win_y0 = wy0; win_extra = wy1 - wy0 + 1 - H; }
        printf("# sensor window: rows %d..%d for %d output rows (a band from y0 with h rows: %d + y0 .. + h + %d)\n",
               win_y0, win_y0 + H + win_extra - 1, H, win_y0, win_extra - 1);
        if (pthread_create(&wth, NULL, settings_writer, NULL) != 0) die("settings writer thread");
    }
    pthread_t snth;
    if (snap_path) {
        if ((snap_fd = open(snap_path, O_WRONLY | O_CREAT | O_TRUNC, 0644)) < 0) die(snap_path);
        if (!(snap_ring = malloc(SNAP_RING))) die("snapshot ring");
        memset(snap_ring, 0, SNAP_RING);          // fault its pages in now, not in the frame loop
        snap_t = now_us();
        snap_tokens = snap_mbps * 1e6;
        if (pthread_create(&snth, NULL, snap_writer, NULL) != 0) die("snapshot writer thread");
        printf("# snapshots to %s: up to %.0f MB/s of searched frames, the background every 2 s\n", snap_path, snap_mbps);
    }
    printf("# acam: 1280x800. FAST: band %d..%d rows, exposure %d lines (%.3f ms), gain %d, VTS >= %d (%.0f fps for bands up "
           "to %d rows). SLOW: whole frames at %.2f fps (VTS %d), exposure %d lines (%.2f ms), gain %d (brightness %.3f x FAST)\n",
           hmin, hmax, expo_f, expo_f * LINE_US / 1000, gain_f, vts_fmin, 1e6 / ((vts_fmin + 0.95) * LINE_US),
           vts_fmin - VB_BAND, 1e6 / PERIOD_US(SLOW), vts_s, expo_s, expo_s * LINE_US / 1000, gain_s,
           (double)expo_s * gain_s / ((double)expo_f * gain_f));
    printf("# detector v3 x%d: dark below %d%% of background above black %d, min %d px, dark max %.2f; to SLOW after %d "
           "FAST misses, target dropped after %d SLOW misses; search margin %.0f px, grows x%.1f until the next frame; "
           "acquisition at most %.0f per s%s\n", S, D.ratio, D.black, D.nmin * S * S, D.dark_max, switch_after, lost_runs,
           margin, grow, acq_fps, indep ? ", picks the darkest blob itself (-I)" : "");
    printf("# background: first %d SLOW frames, then running (%d rows per SLOW frame, the band of every %d th FAST frame; "
           "rate 2^-%d, dark 2^-%d; thresholds %d rows): keep the object out of view for %.1f s\n", nlearn, upd_rows,
           fast_every, D.shift, D.dark_shift, ref_rows, nlearn / slow_fps);
    printf("# reference pulse: %s\n", replay ? "off (replay)" : use_sync ? "timestamps only, frames not phase locked" : "off");
    if (peer) printf("# sending frame lines to %s (UDP)\n", peer);
    if (tty) printf("# sending frame lines over %s at %d baud, reading commands from it\n", tty, baud);
    if (cfd_ctrl >= 0) printf("# listening for commands on UDP port %d\n", ctrl_port);
    fflush(stdout);

    // ---- state
    target_t tg = {0};
    double bt_v = -1;                             // -T: the spot's row in the last SLOW frame
    int learning = 1, learn_n = 0, miss = 0, want_slow = 1, spot_on = 0, n = 0, uy = 0, nfast = 0;
    det3_learn_reset(&D, 1);
    double pred_u = 0, pred_v = 0, pred_hu = 0, pred_hv = 0, pred_t = -1e18, t_last_acq = -1e18;
    double hint_u = -1, hint_v = -1, hint_u2 = -1, hint_v2 = -1, hint_r = 0, hint_t = -1e18;
    int hint_line = 0, last_ref = -1;
    char cmdbuf[256];
    int cmdlen = 0;
    int st_f = 0, st_s = 0, st_fdrop = 0, st_sdrop = 0, st_trk = 0, st_acq = 0, st_grow = 0, st_abandon = 0, st_settle = 0;
    int st_toslow = 0, st_tofast = 0, st_unk = 0, st_oldexpo = 0, st_rewrite = 0, bad_run = 0, force_rw = 0, drops_line = 0;
    int rw_tries = 0;                             // exposure / gain rewrites since a frame clearly at its settings
    double scene = 1.0, scene_said = 1.0;         // the light's level against the background's (brightness check)
    double st_fproc = 0, st_sproc = 0, st_fmax = 0, st_smax = 0, st_h = 0, t_last_frame = now_us(), t_stat = now_us();
    double t_begin = now_us();
    double Lns = LINE_US * 1000;                  // line time, ns (learned from frame intervals, as fastcam)
    int64_t rts = (int64_t)now_us(), prev_ts = 0;
    uint32_t prev_seq = 0;
    int have_prev = 0;

    while (!stop && (nmax == 0 || n < nmax)) {
        // ---- wait for a frame, edges and commands
        int have = 0;
        uint32_t seq = 0;
        int64_t ts = 0;
        struct v4l2_buffer cb = {0};
        char cmds[4][128];
        int ncmd = 0;
        if (replay) {
            if (fread(rbuf, W * H, 1, rf) != 1) break;
            seq = (uint32_t)n;
            if (have_prev) rts += (int64_t)llround(PERIOD_US(settings_for(seq - 1)));
            ts = rts;
            have = have_prev = 1;
        } else {
            struct pollfd pf[4] = {{.fd = fd, .events = POLLIN}, {.fd = gfd, .events = POLLIN},
                                   {.fd = cfd_ctrl, .events = POLLIN}, {.fd = tfd, .events = POLLIN}};
            int pr = poll(pf, 4, 1000);
            if (pr < 0 && errno == EINTR) continue;
            // hung = no frame waiting and none for 0.5 s; not "0.5 s since the last dequeue" alone, which
            // a long step of our own (finishing the background learn: ~0.6 s with a still dark blob to
            // fill, e.g. at -f 75 or slower) triggered with frames waiting (until 2026-12-15)
            if (pr <= 0 || (!(pf[0].revents & POLLIN) && now_us() - t_last_frame > 500e3)) {
                fprintf(stderr, "# no frame for 0.5 s: stream hung\n");
                break;
            }
            if (gfd >= 0 && (pf[1].revents & POLLIN)) {
                struct gpio_v2_line_event ev[16];
                ssize_t r = read(gfd, ev, sizeof ev);
                for (int i = 0; r > 0 && i < (int)(r / sizeof ev[0]); i++) fs_edge(&fsy, (int64_t)ev[i].timestamp_ns);
            }
            if (cfd_ctrl >= 0 && (pf[2].revents & POLLIN)) {
                ssize_t r;
                char c[128];
                while (ncmd < 4 && (r = recv(cfd_ctrl, c, sizeof c - 1, 0)) > 0) { c[r] = 0; snprintf(cmds[ncmd++], 128, "%s", c); }
            }
            if (tfd >= 0 && (pf[3].revents & POLLIN)) {
                ssize_t r = read(tfd, cmdbuf + cmdlen, sizeof cmdbuf - 1 - cmdlen);
                if (r > 0) {
                    cmdlen += r;
                    cmdbuf[cmdlen] = 0;
                    char *nl;
                    while ((nl = memchr(cmdbuf, '\n', cmdlen))) {
                        *nl = 0;
                        if (ncmd < 4) snprintf(cmds[ncmd++], 128, "%.127s", cmdbuf);
                        int rest = cmdlen - (int)(nl + 1 - cmdbuf);
                        memmove(cmdbuf, nl + 1, rest);
                        cmdlen = rest;
                    }
                    if (cmdlen > 200) cmdlen = 0;
                }
            }
            if (pf[0].revents & POLLIN) {
                // only the newest waiting frame is searched; the line time is learned from all of them
                struct v4l2_buffer b = {.type = type, .memory = V4L2_MEMORY_MMAP};
                while (ioctl(fd, VIDIOC_DQBUF, &b) == 0) {
                    int64_t bts = (int64_t)b.timestamp.tv_sec * 1000000 + b.timestamp.tv_usec;
                    pthread_mutex_lock(&smu);
                    if (have) {
                        if (ioctl(fd, VIDIOC_QBUF, &cb) < 0) die("qbuf");
                        drops_line++;
                        if (settings_for(seq).h < H) st_fdrop++; else st_sdrop++;
                    }
                    if (have_prev && b.sequence == prev_seq + 1 && !is_uncertain(prev_seq) && !is_uncertain(b.sequence)) {
                        double lo = (double)(bts - prev_ts) * 1000 / (settings_for(prev_seq).vts + 0.95);
                        if (fabs(lo / Lns - 1) < 3e-4) Lns += 0.02 * (lo - Lns);
                    }
                    pthread_mutex_unlock(&smu);
                    prev_ts = bts; prev_seq = b.sequence; have_prev = 1;
                    cb = b; have = 1;
                    ts = bts; seq = b.sequence;
                    b = (struct v4l2_buffer){.type = type, .memory = V4L2_MEMORY_MMAP};
                }
                if (errno != EAGAIN && errno != EINTR) die("dqbuf");
                if (have) t_last_frame = now_us();
            }
        }
        for (int c = 0; c < ncmd; c++) {
            char *s = cmds[c];
            double u, v, a, b2, r, u2, v2;
            int k;
            if (sscanf(s, "pred %lf %lf %lf %lf", &u, &v, &a, &b2) == 4) {
                pred_u = u; pred_v = v; pred_hu = a > 4 ? a : 4; pred_hv = b2 > 4 ? b2 : 4; pred_t = now_us();
                // no target, or ours is outside the predicted window: start / move the target there
                if (!learning && !spot_on && (!tg.state || fabs(tg.ku.x[0] - u) > pred_hu || fabs(tg.kv.x[0] - v) > pred_hv)) {
                    d3kf_init(&tg.ku, u, pred_hu * pred_hu / 9, tg.state ? fabs(tg.ku.x[1]) + 500 : 3000, 4e4);
                    d3kf_init(&tg.kv, v, pred_hv * pred_hv / 9, tg.state ? fabs(tg.kv.x[1]) + 500 : 3000, 4e4);
                    if (!tg.state) { tg.r = 8.0 * S; want_slow = 1; miss = 0; }
                    tg.t = -1;                // set by the next frame
                    tg.state = 2;
                }
            } else if (!strncmp(s, "acq", 3)) {
                tg.state = 0; miss = 0; want_slow = 1;
                printf("# acquisition (command)\n");
            } else if (sscanf(s, "spot %d", &k) == 1) {
                spot_on = k != 0;
                if (spot_on) { tg.state = 0; want_slow = 1; }
            } else if (!strncmp(s, "bg", 2)) {
                learning = 1; learn_n = 0; scene = scene_said = 1.0; rw_tries = 0; det3_learn_reset(&D, 1); tg.state = 0; want_slow = 1;
                printf("# learning the background again (command): keep the object out of view\n");
            } else if (sscanf(s, "hint %lf %lf %lf", &u, &v, &r) == 3) {
                hint_u = u; hint_v = v; hint_r = r; hint_t = now_us(); hint_line = 0;
            } else if (sscanf(s, "line %lf %lf %lf %lf %lf", &u, &v, &u2, &v2, &r) == 5) {
                hint_u = u; hint_v = v; hint_u2 = u2; hint_v2 = v2; hint_r = r; hint_t = now_us(); hint_line = 1;
            }
            fflush(stdout);
        }
        if (!have) continue;
        double t0 = now_us(), t = (double)ts;
        n++;
        cur_mark++;

        if (test_stuck > 0 && !replay && !learning && t0 - t_begin > test_stuck * 1e6) {
            // -J: FAST's exposure and gain straight to the sensor, behind the writer's back (as a lost write)
            uint32_t e = (uint32_t)expo_f << 4;
            uint8_t be[5] = {0x35, 0x00, (e >> 16) & 0x0f, (e >> 8) & 0xff, e & 0xff}, bg[3] = {0x35, 0x09, (uint8_t)gain_f};
            pthread_mutex_lock(&smu);
            wr_raw(be, 5);
            wr_raw(bg, 3);
            pthread_mutex_unlock(&smu);
            printf("# test (-J): FAST exposure and gain written behind the writer's back\n");
            test_stuck = 0;
        }
        // ---- this frame's settings, rows and time
        pthread_mutex_lock(&smu);
        sched_trim(seq > 8 ? seq - 8 : 0);
        sched_t cs = settings_for(seq);
        sched_t ps = settings_for(seq - 1);
        int unknown = is_uncertain(seq);
        pthread_mutex_unlock(&smu);
        int slow = cs.h >= H;
        // the exposure this frame really had, for its time (expo_us in the frame line): a longer exposure
        // takes effect one frame late (its start would lie before the write), a shorter one at once.
        // Measured optically 2026-12-15 (timing_check.py, 3 runs): the first SLOW frame after FAST is
        // timed like a 1 ms FAST frame (-27..-54 us from FAST), the later ones as their 9.75 ms (within
        // ~15 us of the middle-of-exposure model)
        int expo_t = !replay && ps.expo < cs.expo ? ps.expo : cs.expo;
        if (replay) { src = rbuf + (size_t)cs.y0 * W; src_bpl = W; }
        else src = map[cb.index];
        src_y0 = cs.y0; src_y1 = cs.y0 + cs.h;
        long long edge_rt = -1;
        double since_ns = use_sync ? fs_since_last_edge_ns(&fsy, ts * 1000, &edge_rt) : -1;
        int ref_ok = since_ns >= 0;
        if (use_sync && ref_ok != last_ref) {
            printf("# reference pulse: %s\n", ref_ok ? "seen" : "missing");
            last_ref = ref_ok;
        }
        double es = cs.expo * LINE_US / 1e6;
        // "the next frame has arrived": a newer buffer is waiting (replay: a frame period of CPU time)
#define NEXT_FRAME() (replay ? now_us() - t0 > PERIOD_US(cs) \
                             : poll(&(struct pollfd){.fd = fd, .events = POLLIN}, 1, 0) > 0)

        // ---- brightness (flicker, gain rounding) and settling
        double g = 1.0;
        int flag = unknown ? 1 : 0;
        use_lut = 0;
        if (!learning && !unknown && !(spot_on && cs.expo == expo_sp && cs.gain == gain_spot)) {
            // (spot frames are skipped: at their short exposure the scene is near the black level)
            // expected: this frame's exposure x gain against SLOW's (the background's); FAST frames are
            // scaled up around the black level, every frame by its measured brightness (flicker)
            // scene: the light's level against the background's (1 = as learned); the expected brightness
            // follows it, or a darker room (seen 2026-12-17: 0.61..0.63 for whole SLOW frames, the line at
            // 0.63) gets every frame skipped, and skipped frames don't update the background: camera A blind
            // for good, with an exposure / gain rewrite every 3 frames that can't help
            double ge = (replay ? 1.0 : (double)cs.expo * cs.gain / ((double)expo_s * gain_s)) * scene;   // replay: as recorded
            double gp = (double)ps.expo * ps.gain / ((double)expo_s * gain_s) * scene;              // ... the previous frame's
            double half = 0.5 * fabs(log((double)expo_s * gain_s / ((double)expo_f * gain_f)));
            g = frame_gain();
            if (fabs(log(g / ge)) <= half) {
                // its own settings (an exposure increase still counts from the next frame: expo_t above);
                // the scene level follows slowly (~20 frames; FAST's flicker averages out)
                scene *= exp(0.05 * log(g / ge));
                if (fabs(log(g / ge)) < half / 2) rw_tries = 0;
                if (fabs(log(scene / scene_said)) > 0.1) {
                    printf("# scene brightness now %.2f of the background's\n", scene);
                    scene_said = scene;
                }
            } else if (!replay && (ps.expo != cs.expo || ps.gain != cs.gain) && fabs(log(g / gp)) <= half) {
                expo_t = ps.expo;                 // it still had the previous settings: searched, timed with them
                st_oldexpo++;
            } else {
                flag = 2;
                st_settle++;
                // the same settings for a while and still the wrong brightness: the sensor didn't take
                // a write's exposure / gain (seen 2026-12-15: whole frames at the band's 1 ms and gain
                // 248 for 38 s, every one skipped), and the writer only writes them when they change.
                // Three such frames in a row: write exposure and gain again. Still wrong after two
                // rewrites: it's the light, not the sensor; the scene level jumps to it and the frame is
                // searched (scaled by its measured brightness like any other)
                if (ps.expo == cs.expo && ps.gain == cs.gain && ++bad_run >= 3 && !force_rw) {
                    if (rw_tries < 2) {
                        force_rw = 1;
                        rw_tries++;
                        st_rewrite++;
                        printf("# %d frames in a row at brightness %.2f (settings: %.2f): exposure and gain written again\n",
                               bad_run, g, ge);
                    } else {
                        scene *= g / ge;
                        scene_said = scene;
                        rw_tries = 0;
                        bad_run = 0;
                        flag = unknown ? 1 : 0;
                        st_settle--;
                        printf("# brightness %.2f (settings: %.2f) after 2 rewrites: the light changed; scene brightness "
                               "now %.2f of the background's\n", g, ge, scene);
                    }
                }
            }
            if (flag != 2) bad_run = 0;
            if (flag != 2 && fabs(g - 1) > 0.004) {
                for (int v = 0; v < 256; v++) {
                    int qv = (int)lround(D.black + (v - D.black) / g);
                    lut[v] = qv < 0 ? 0 : qv > 255 ? 255 : qv;
                }
                use_lut = 1;
            }
        }
        st_unk += unknown;

        int mode = 0, ngrow = 0, out_cmode = slow ? (tg.state ? 4 : 1) : 0, wx0 = 0, wy0 = cs.y0, wx1 = 0, wy1 = cs.y0;
        double ou = -1, ov = -1;
        uint32_t opx = 0;
        spot_t sp = {.u = -1, .v = -1, .status = SPOT_NONE};
        D.spot_x = D.spot_y = -1;
        D.ndet = 0;

        // ---- first learn: whole SLOW frames
        if (learning) {
            if (slow && !unknown && cs.expo == expo_s) {
                ensure_rows(0, H);
                det3_learn_add(&D, img, 0, H, 0);
                if (++learn_n >= nlearn) {
                    int blind = det3_learn_finish(&D);
                    if (fill_static) {                   // a still object there during the learn: out of the background
                        double fu[8], fv[8];
                        int nf = det3_fill_static(&D, fu, fv, 8);
                        blind = det3_refresh_all(&D);
                        printf("# background: %d still dark blob(s) taken out of it (-Z: keep them)", nf);
                        for (int k = 0; k < nf && k < 8; k++) printf(" %.0f,%.0f", fu[k], fv[k]);
                        printf("\n");
                    }
                    if (laser_on) {                    // -K: the laser dot parked in view during the learn: out of it
                        D.bright_out = 1;                 // from now on the dot stays out of the running background
                        double fu[8], fv[8];
                        int nb = det3_fill_bright(&D, fu, fv, 8);
                        blind = det3_refresh_all(&D);
                        printf("# background: %d small bright blob(s) (laser dot) taken out of it (-K)", nb);
                        for (int k = 0; k < nb && k < 8; k++) printf(" %.0f,%.0f", fu[k], fv[k]);
                        printf("\n");
                    }
                    learning = 0;
                    if (snap_ring) snap_add(1, seq, ts, 0, H, D.bg, W, "", 0);   // the new background
                    printf("# background from %d frames: %d px (%.1f%%) too dark; then updated continuously\n", learn_n, blind,
                           100.0 * blind / (W * H));
                    printf("# seq ts_us obj_u obj_v obj_px mode spot_u spot_v spot_status proc_us locked edge_rt_us m e_us "
                           "[k u v px ...] y0 h gain trk tu tv tr flag miss since_us wx0 wy0 wx1 wy1 grow cmode drops expo_us\n");
                }
            }
            fflush(stdout);
            goto next;
        }
        if (flag == 1 || (flag && !band_test)) goto output;

        // ---- laser spot (zero, tests): SLOW, whole frame
        if (band_test && !slow) {               // -T: the laser spot in the band, in frame rows
            ensure_rows(cs.y0, cs.y0 + cs.h);
            spot_find(img + (size_t)cs.y0 * W, W, cs.h, W, minc, &sp);
            if (sp.status != SPOT_NONE) { sp.v += sp.v >= 0 ? cs.y0 : 0; sp.py += cs.y0; }
        }
        if ((spot_on || band_test) && slow) {
            ensure_rows(0, H);
            spot_find(img, W, H, W, minc, &sp);
            if (band_test && sp.status == SPOT_OK) bt_v = sp.v;
            if (sp.status == SPOT_OK) { D.spot_x = sp.u; D.spot_y = sp.v; }
            else if (sp.status == SPOT_TOO_BIG) { D.spot_x = sp.px; D.spot_y = sp.py; }
        }

        // ---- search
        D.small_streaks = slow && expo_t * LINE_US > 2500 && !spot_on;
        if (tg.state) {
            if (tg.t < 0) tg.t = t;
            double dt = (t - tg.t) / 1e6;
            if (dt > 0) { d3kf_predict(&tg.ku, dt, q); d3kf_predict(&tg.kv, dt, q); tg.t = t; }
            // window: SLOW starts at a fresh "pred" if there is one, else (and in FAST) the filter's
            // prediction for this frame (a second-order Taylor step); radius + 3 sigma + half the blur + margin
            double cu = tg.ku.x[0], cv = tg.kv.x[0];
            double hu = tg.r + 3 * sqrt(tg.ku.P[0][0]) + fabs(tg.ku.x[1]) * es / 2 + margin;
            double hv = tg.r + 3 * sqrt(tg.kv.P[0][0]) + fabs(tg.kv.x[1]) * es / 2 + margin;
            if (slow && tg.state == 2 && t0 - pred_t < PRED_US) { cu = pred_u; cv = pred_v; hu = pred_hu; hv = pred_hv; }
            double hu0 = hu, hv0 = hv;
            for (;;) {
                wx0 = (int)floor(cu - hu); wx1 = (int)ceil(cu + hu) + 1;
                wy0 = (int)floor(cv - hv); wy1 = (int)ceil(cv + hv) + 1;
                wx0 = wx0 < 0 ? 0 : wx0; wx1 = wx1 > W ? W : wx1;
                wy0 = wy0 < src_y0 ? src_y0 : wy0; wy1 = wy1 > src_y1 ? src_y1 : wy1;
                int whole = wx0 == 0 && wx1 == W && wy0 == src_y0 && wy1 == src_y1;
                int bi = -1, cut_near = 0;
                double best = 1e18;
                if (wy0 < wy1) {
                    ensure_rows(wy0, wy1);
                    det3_detect(&D, img, wx0, wy0, wx1, wy1);
                    for (int i = 0; i < D.ndet; i++) {
                        double du = (D.det[i].u - cu) / hu0, dv = (D.det[i].v - cv) / hv0, d2 = du * du + dv * dv;
                        // a cut blob counts only once the window is all of this frame's rows (then the
                        // band edge cut it: used with more error); before that, look wider
                        if (D.det[i].cut && !whole) { cut_near |= d2 < 1; continue; }
                        if (d2 < best) { best = d2; bi = i; }
                    }
                }
                if (bi >= 0 && !(cut_near && best >= 1)) {
                    d3det_t *d = &D.det[bi];
                    int band_cut = d->cut;        // only possible when whole: cut by the band's edge
                    if (band_cut) d->cut = 0;
                    ou = d->u; ov = d->v; opx = d->n;
                    mode = d->kind == 3 ? 3 : 1;
                    d3kf_update(&tg.ku, d->u, R_MEAS);
                    d3kf_update(&tg.kv, d->v, band_cut ? R_MEAS + tg.r * tg.r / 4 : R_MEAS);
                    if (!band_cut) tg.r = 0.8 * tg.r + 0.2 * sqrt(d->n / M_PI);
                    tg.v_meas = d->v;
                    tg.state = 1;
                    break;
                }
                if (whole) break;
                if (NEXT_FRAME()) { st_abandon++; break; }
                hu *= grow; hv *= grow;
                ngrow++;
            }
            st_grow += ngrow;
            if (mode) {
                miss = 0;
                st_trk++;
                if (slow && want_slow) { want_slow = 0; st_tofast++; }   // found again: back to FAST
            } else {
                tg.state = 2;
                miss++;
                if (!slow && miss >= switch_after && !want_slow) {
                    want_slow = 1; st_toslow++;   // miss runs on: the fusion sees how long it has been
                    if (verbose) printf("# %d FAST misses in a row: SLOW\n", switch_after);
                } else if (slow && miss >= switch_after + lost_runs) {
                    tg.state = 0; miss = 0; want_slow = 1;
                    if (verbose) printf("# %d SLOW misses in a row: acquisition\n", lost_runs);
                }
            }
        } else if (slow && !spot_on && t - t_last_acq >= 1e6 / acq_fps - PERIOD_US(cs) / 2) {
            // acquisition: the whole frame; the fusion picks (or -I: the darkest / hinted blob)
            t_last_acq = t;
            st_acq++;
            wx0 = 0; wy0 = 0; wx1 = W; wy1 = H;
            ensure_rows(0, H);
            det3_detect(&D, img, 0, 0, W, H);
            int hint_ok = t0 - hint_t < 200e3;
            if (indep) {
                int bi = -1;
                double best = 1e18;
                for (int i = 0; i < D.ndet; i++) {
                    if (D.det[i].cut) continue;
                    double d = !hint_ok ? (double)-D.det[i].dk
                             : hint_line ? seg_dist(D.det[i].u, D.det[i].v, hint_u, hint_v, hint_u2, hint_v2)
                                         : hypot(D.det[i].u - hint_u, D.det[i].v - hint_v);
                    if (hint_ok && d > hint_r + 20 * S) continue;
                    if (d < best) { best = d; bi = i; }
                }
                if (bi >= 0) {
                    d3det_t *d = &D.det[bi];
                    d3kf_init(&tg.ku, d->u, R_MEAS, 3000, 4e4);
                    d3kf_init(&tg.kv, d->v, R_MEAS, 3000, 4e4);
                    tg.r = sqrt(d->n / M_PI);
                    tg.t = t;
                    tg.v_meas = d->v;
                    tg.state = 1;
                    ou = d->u; ov = d->v; opx = d->n; mode = 2;
                    miss = 0; want_slow = 0; st_tofast++;
                }
            }
        } else if (slow && !spot_on) {
            out_cmode = 3;                        // acquisition, not searched this frame
        }
        if (!tg.state && !want_slow) want_slow = 1;

        // ---- running background: SLOW a stripe of rows, FAST the band of every -V th frame; the
        //      target's box left out; then a stripe of thresholds.
        //      SLOW rows go in raw (not scaled by the frame's measured brightness): SLOW has the learn's
        //      exposure and gain, so the raw rows hold the background to the real light. Scaled, every
        //      frame was matched to the background's own median, and nothing held its level: a darker
        //      foreground (the thrower) pulls the median down, the rest of the frame is scaled up into
        //      the background, and so on. On 2026-12-16/17 it rose ~1 % per 2 s while the raw frames
        //      stayed level, until SLOW frames measured 0.62 and were all skipped (brightness check).
        {
            int y0 = 0, y1 = 0, raw = 0;
            if (slow && spot_on && cs.expo == expo_sp && cs.gain == gain_spot) {
                // spot frames (1 ms, gain 1x: ~1/80 of SLOW's brightness, not scaled) stay out of the background
            } else if (slow) {
                // only frames that really had SLOW's exposure and gain (not the first after FAST: expo_t)
                if (cs.expo == expo_s && cs.gain == gain_s && expo_t == expo_s) {
                    y0 = uy; y1 = uy + upd_rows > H ? H : uy + upd_rows; uy = y1 >= H ? 0 : y1;
                    raw = 1;
                }
            }
            else if (++nfast % fast_every == 0) { y0 = src_y0; y1 = src_y1; }
            if (y1 > y0) {
                const uint8_t *uimg = img;
                if (raw) {                        // straight from the buffer (img's rows may be scaled)
                    for (int y = y0; y < y1; y++)
                        memcpy(rawimg + (size_t)y * W, src + (size_t)(y - src_y0) * src_bpl, W);
                    uimg = rawimg;
                } else ensure_rows(y0, y1);
                d3box_t ex[2];
                int nex = 0;
                if (tg.state) {
                    double hx = 2 * (tg.r + margin) + fabs(tg.ku.x[1]) * es, hy = 2 * (tg.r + margin) + fabs(tg.kv.x[1]) * es;
                    ex[nex++] = (d3box_t){(int)(tg.ku.x[0] - hx), (int)(tg.kv.x[0] - hy), (int)(tg.ku.x[0] + hx) + 1,
                                          (int)(tg.kv.x[0] + hy) + 1};
                }
                if (mode) ex[nex++] = (d3box_t){(int)(ou - 2 * (tg.r + margin)), (int)(ov - 2 * (tg.r + margin)),
                                                (int)(ou + 2 * (tg.r + margin)) + 1, (int)(ov + 2 * (tg.r + margin)) + 1};
                det3_update(&D, uimg, y0, y1, ex, nex);
                det3_refresh_next(&D, ref_rows);
            }
        }

    output:
        // ---- frame line
        {
            char line[640];
            double proc = now_us() - t0;
            int len = snprintf(line, sizeof line, "%u %lld %.2f %.2f %u %d %.3f %.3f %d %d %d %lld 0 0.00", seq,
                               (long long)ts, ou, ov, opx, mode, sp.u, sp.v, sp.status, (int)proc, ref_ok, edge_rt);
            int k = 0, idx[KMAX];
            for (int i = 0; i < D.ndet && k < kmax; i++) if (!D.det[i].cut) idx[k++] = i;
            len += snprintf(line + len, sizeof line - len, " %d", k);
            for (int i = 0; i < k; i++)
                len += snprintf(line + len, sizeof line - len, " %.2f %.2f %u", D.det[idx[i]].u, D.det[idx[i]].v, D.det[idx[i]].n);
            len += snprintf(line + len, sizeof line - len, " %d %d %.4f %d %.2f %.2f %.1f %d %d %.0f %d %d %d %d %d %d %d %.0f\n",
                            cs.y0, cs.h, g, tg.state, tg.state ? tg.ku.x[0] : -1.0, tg.state ? tg.kv.x[0] : -1.0,
                            tg.state ? tg.r : 0.0, flag, miss, since_ns < 0 ? -1.0 : since_ns / 1e3, wx0, wy0, wx1, wy1, ngrow,
                            out_cmode, drops_line, expo_t * LINE_US);
            drops_line = 0;
            if (tfd >= 0 && len > 1 && len < (int)sizeof line - 5) {
                char tl[sizeof line];
                uint8_t x = 0;
                for (int i = 0; i < len - 1; i++) x ^= (uint8_t)line[i];
                memcpy(tl, line, len - 1);
                int tn = len - 1 + snprintf(tl + len - 1, sizeof tl - (len - 1), " *%02x\n", x);
                if (write(tfd, tl, tn) < 0) { /* buffer full: line dropped */ }
            }
            if (ufd >= 0) sendto(ufd, line, len, MSG_DONTWAIT, (struct sockaddr *)&paddr, plen);
            if (slow || qevery == 1 || seq % (uint32_t)qevery == 0) fputs(line, stdout);
            fflush(stdout);
            // after the line has gone out, so the copy doesn't delay it
            if (snap_ring && len > 0 && len < (int)sizeof line) snap_add(0, seq, ts, cs.y0, cs.h, src, src_bpl, line, len);
            if (slow) { st_s++; st_sproc += proc; if (proc > st_smax) st_smax = proc; }
            else { st_f++; st_fproc += proc; if (proc > st_fmax) st_fmax = proc; st_h += cs.h; }
        }

    next:
        // ---- settings for the next frames: SLOW, or the band around the target's prediction for the
        //      frames a write can land in (the next three)
        {
            sched_t want;
            if (band_test && !learning) {         // -T h: 3 SLOW, then 7 FAST bands of h rows around the spot
                static const int offs[5] = {0, -16, 16, -32, 32};
                int k = (int)(n % 10);
                if (k < 3 || bt_v < 0) want = SLOW;
                else {
                    int y0 = (int)lround(bt_v - band_test / 2.0) + offs[(n / 10) % 5];
                    y0 = y0 < 0 ? 0 : y0 > H - band_test ? H - band_test : y0;
                    want = FAST_SET(y0, band_test);
                }
            } else if (spot_on && !learning) want = SPOT;
            else if (want_slow || learning || spot_on || !tg.state || tg.t < 0) want = SLOW;
            else {
                double tt = t, lo = 1e9, hi = -1e9, vel = fabs(tg.kv.x[1]);
                sched_t pl = FAST_SET(0, hmin);
                for (int i = 1; i <= 3; i++) {
                    tt += PERIOD_US(i == 1 ? cs : pl);
                    double var, pv = d3kf_at(&tg.kv, (tt - tg.t) / 1e6, q, &var);
                    double half = tg.r + 3 * sqrt(var) + vel * expo_fs / 2 + margin;
                    if (pv - half < lo) lo = pv - half;
                    if (pv + half > hi) hi = pv + half;
                }
                if (tg.state == 2) {              // coasting: also where it was last seen
                    if (tg.v_meas - tg.r - margin < lo) lo = tg.v_meas - tg.r - margin;
                    if (tg.v_meas + tg.r + margin > hi) hi = tg.v_meas + tg.r + margin;
                }
                int nh = 2 * (int)ceil((hi - lo) / 2);
                nh = nh < hmin ? hmin : nh > hmax ? hmax : nh;
                pthread_mutex_lock(&smu);
                sched_t have_s = settings_for(seq + 1);
                pthread_mutex_unlock(&smu);
                int y0;
                if (have_s.h < H && have_s.expo == expo_f && have_s.h >= nh && have_s.h <= nh + 24 &&
                    lo >= have_s.y0 + 2 && hi <= have_s.y0 + have_s.h - 2)
                    y0 = have_s.y0, nh = have_s.h;
                else y0 = (int)lround((lo + hi) / 2 - nh / 2.0);
                y0 = y0 < 0 ? 0 : y0 > H - nh ? H - nh : y0;
                want = FAST_SET(y0, nh);
            }
            if (replay) {
                if (force_rw) { force_rw = 0; bad_run = 0; }   // nothing to write again: done at once
                if (!same_set(settings_for(seq + 1), want)) { want.seq = seq + 1; sched_add(want); }
                written = want;
            } else {
                double bnd[6], tsv = (double)ts;
                pthread_mutex_lock(&smu);
                bnd[0] = tsv - GH_LEAD_US;
                for (int i = 1; i <= 5; i++) { tsv += (settings_for(seq + i - 1).vts + 0.95) * Lns / 1000; bnd[i] = tsv - GH_LEAD_US; }
                sched_t have_s = settings_for(seq + 1);
                if (force_rw) { written.expo = -1; bad_run = 0; }   // the next write includes exposure and gain
                if (!same_set(have_s, want) || force_rw) {
                    force_rw = 0;
                    wq = (wreq_t){.valid = 1, .seq = seq, .s = want};
                    memcpy(wq.bnd, bnd, sizeof bnd);
                    pthread_cond_signal(&scv);
                }
                pthread_mutex_unlock(&smu);
            }
        }

        if (t0 - t_stat >= 2e6) {
            if (snap_ring && !learning) snap_add(1, seq, ts, 0, H, D.bg, W, "", 0);   // the background, every 2 s
            pthread_mutex_lock(&smu);
            printf("# 2 s: FAST %d frames (%d discarded, band %.0f rows avg, proc %.0f us avg %.0f max), SLOW %d frames (%d "
                   "discarded, proc %.0f us avg %.0f max); object found in %d, to SLOW %d times, back to FAST %d times, "
                   "%d full-frame searches, window grew %d times, %d searches cut short; %d writes (%.0f us avg, k+1 %d, "
                   "k+2 %d, k+3 %d, later %d, waited %d, dropped %d), %d frames with unknown settings, %d settling (not searched), "
                   "%d with the previous exposure (searched), %d exposure / gain rewrites",
                   st_f, st_fdrop, st_f ? st_h / st_f : 0.0, st_f ? st_fproc / st_f : 0.0, st_fmax, st_s, st_sdrop,
                   st_s ? st_sproc / st_s : 0.0, st_smax, st_trk, st_toslow, st_tofast, st_acq, st_grow, st_abandon, st_writes,
                   st_writes ? st_wsum / st_writes : 0.0, st_k[1], st_k[2], st_k[3], st_k[4] + st_k[5], st_wait, st_drop,
                   st_unk, st_settle, st_oldexpo, st_rewrite);
            if (snap_ring) {                      // same line: follow3d_dual.py keeps the last "# 2 s" line
                printf("; snapshots: %d frames saved, %d skipped (rate), %d skipped (writer behind), %.0f MB written%s",
                       st_snap, st_snap_rate, st_snap_full, snap_written / 1e6, snap_dead ? ", STOPPED (write error)" : "");
                st_snap = st_snap_rate = st_snap_full = 0;
            }
            printf("\n");
            st_writes = st_unc = st_wait = st_drop = 0;
            memset(st_k, 0, sizeof st_k);
            st_wsum = 0;
            pthread_mutex_unlock(&smu);
            fflush(stdout);
            st_f = st_s = st_fdrop = st_sdrop = st_trk = st_acq = st_grow = st_abandon = st_settle = st_toslow = st_tofast = st_unk = st_oldexpo = st_rewrite = 0;
            st_fproc = st_sproc = st_fmax = st_smax = st_h = 0;
            t_stat = t0;
        }
        if (!replay && ioctl(fd, VIDIOC_QBUF, &cb) < 0) die("qbuf");
    }
    stop = 1;
    if (snap_ring) {                              // the writer empties the ring first
        pthread_mutex_lock(&snap_mu);
        snap_stop = 1;
        pthread_cond_signal(&snap_cv);
        pthread_mutex_unlock(&snap_mu);
        pthread_join(snth, NULL);
        close(snap_fd);
        fprintf(stderr, "# snapshots: %lld frames saved to %s (%.0f MB), %lld skipped for the rate, %lld with the writer behind\n",
                snap_n, snap_path, snap_written / 1e6, snap_rate_n, snap_full_n);
    }
    if (!replay) {
        pthread_mutex_lock(&smu);
        pthread_cond_signal(&scv);
        pthread_mutex_unlock(&smu);
        pthread_join(wth, NULL);
        ioctl(fd, VIDIOC_STREAMOFF, &type);
    }
    return 0;
}
