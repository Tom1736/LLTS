// fastcam: the fast camera of the dual-rate pipeline (plan.md, tools/track/follow3d_dual.py).
// Camera B; runs on the Pi 3B since 2026-12-08 (fastcam.sh: lines over the UART -t and UDP -u to the
// Pi 4B, commands from both); camera A is acam.c on the Pi 4B under follow3d_dual.py. A copy of
// aimcam_crop.c (which stays as it is for follow3d_crop.py) with these changes:
//
// Band (crop): as aimcam_crop, 640x400 skipping mode, a band of rows at 300 fps (-f; 400 until
//   2026-12-15, but on the Pi 3B a frame takes ~2.5 ms to process, the whole 400 fps period: frames
//   are lost, band writes land late and the phase lock swings +-60 us around its 50 us limit), moved with
//   the camera's own constant-acceleration filter, written under group hold by the writer thread.
//   The band is recomputed after every frame; by default it is only rewritten when the target
//   would leave it ("when necessary"); -A rewrites it centred on the prediction every frame
//   ("whenever possible"). Which is better needs the latency numbers (band writes per 2 s, and
//   the frame line's proc_us); both are logged.
// Search window: in the band only the predicted spot is searched: centre = the filter's
//   prediction for this frame (a second-order Taylor step), half-size = radius + 3 sigma + half
//   the motion blur + -p margin, per axis. Nothing found: the window grows by -G and is searched
//   again, until it is the whole band or the next frame has arrived (then the frame counts as a
//   miss). After -x misses in a row the target is dropped (miss in the frame line counts them;
//   follow3d_dual.py switches the system to acquisition on its own count).
// Detector: v3 (det3.h, the same rules as aimcam_crop at 640x400), and the background is not
//   frozen: after the first learn (the band sweeps the frame, every row in every flicker phase,
//   as aimcam_crop) det3_update folds the band of every frame into a running average (rate 2^-a,
//   dark pixels 2^-D, the target's box left out), after the flicker scaling, and the thresholds
//   are rebuilt -F rows per frame.
// Idle ("idle" command): acquisition is the slow camera's job, so this camera stops searching;
//   the band (-y rows high, so idle frames stay cheap) keeps sweeping the frame so the background
//   stays current. "track" ends it; "line"
//   (the slow camera's view ray) and "hint" end it too and put the band there.
//   "idle", "line" and "hint" also end "sweep" (search only, set for the galvo zero): before, a
//   "line" after the zero left the band unsearched and camera A's candidates were never confirmed.
// Frame line: aimcam_crop's, then " miss since_us wx0 wy0 wx1 wy1 grow cmode drops expo_us" as
//   acam's (cmode 0 following / searching, 2 idle; drops 0; since_us: frame timestamp minus
//   its reference edge).
//
// usage: fastcam [aimcam_crop's options, but -x = misses in a row before the target is dropped (5)]
//                [-A] [-G grow (2)] [-a shift (7)] [-D dark_shift (11)] [-F refresh_rows (16)]
//                [-Z: keep still dark blobs in the learned background (no det3_fill_static)]
//                [-K: laser always on: keep its dot out of the background (det3 bright_out, det3_fill_bright)]
// build: gcc -O3 -Wall -pthread -o fastcam fastcam.c -lm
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
#include <sys/stat.h>
#include <termios.h>
#include <time.h>
#include <unistd.h>

#define SPOT_WIN 24
#include "spot.h"
#include "framesync.h"
#include "det3.h"

#define W 640
#define H 400
#define FS (W * H)
#define NBUF 4
#define HBLANK 890
#define LINE_US (1530 / 192.0)
#define VBLANK_MIN 56
#define CALIB_N 8              // background samples per row and flicker phase
#define MAXPH 8
#define GH_LEAD_US 100.0       // a group-hold launch ending this long before the next frame start lands there
#define GH_GUARD_US 60.0       // ... and none ends closer than this to that boundary
#define SPOT_CUT 3
#define I2C_ADDR 0x60

typedef struct {
    uint32_t n; uint64_t sx, sy, sp, st, sxx, syy; int64_t sxy; int x0, x1, y0, y1;
    int touch;
} blob_t;

static volatile sig_atomic_t stop;
static void on_sig(int s) { (void)s; stop = 1; }
static double now_us(void) {
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return t.tv_sec * 1e6 + t.tv_nsec / 1e3;
}
static void die(const char *what) { perror(what); exit(1); }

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
static void set_ctrl(int fd, uint32_t id, int32_t val, const char *name) {
    struct v4l2_control c = {.id = id, .value = val};
    if (ioctl(fd, VIDIOC_S_CTRL, &c) < 0) die(name);
}

// ---------------------------------------------------------------- sensor registers over I2C
static int i2c_fd;
static int reg_rd16(int reg) {
    uint8_t a[2] = {reg >> 8, reg & 0xff}, d[2];
    struct i2c_msg m[2] = {{I2C_ADDR, 0, 2, a}, {I2C_ADDR, I2C_M_RD, 2, d}};
    struct i2c_rdwr_ioctl_data x = {m, 2};
    if (ioctl(i2c_fd, I2C_RDWR, &x) < 0) return -1;
    return d[0] << 8 | d[1];
}
static int x_end = 1295, hts = 765;
// Band (y0, h) and VTS in one burst 0x3802..0x380f under group hold 0, then launch: four separate
// writes, as in tools/crop/band_test.c (one I2C_RDWR with repeated starts hung the stream).
static int wr_raw(const uint8_t *b, int n) { return write(i2c_fd, b, n) == n ? 0 : -1; }
static int write_band(int y0, int h, int vts) {
    int ys = 2 * y0, ye = 2 * y0 + 2 * h + 15, r = 0;
    uint8_t gs[3] = {0x32, 0x08, 0x00}, ge[3] = {0x32, 0x08, 0x10}, gl[3] = {0x32, 0x08, 0xa0};
    uint8_t b[16] = {0x38, 0x02, ys >> 8, ys & 0xff, x_end >> 8, x_end & 0xff, ye >> 8, ye & 0xff,
                     W >> 8, W & 0xff, h >> 8, h & 0xff, hts >> 8, hts & 0xff, vts >> 8, vts & 0xff};
    r |= wr_raw(gs, 3);
    r |= wr_raw(b, 16);
    r |= wr_raw(ge, 3);
    r |= wr_raw(gl, 3);
    return r;
}
// the last band writes, printed when the stream stops (diagnosis)
typedef struct { uint32_t seq, land; int y0, h, vts; float wd, done_rel; } wlog_t;
#define NWLOG 24
static wlog_t wlog[NWLOG];
static int nwlog;
static void wlog_dump(void) {
    for (int i = nwlog > NWLOG ? nwlog - NWLOG : 0; i < nwlog; i++) {
        wlog_t *w = &wlog[i % NWLOG];
        fprintf(stderr, "#   request at frame %u: y0 %d h %d vts %d, %.0f us, ended %.0f us after the next frame's start, lands in %u\n",
                w->seq, w->y0, w->h, w->vts, w->wd, w->done_rel, w->land);   // done_rel: after the next frame's start
    }
}

// ---------------------------------------------------------------- band schedule
// settings in effect from frame `seq` on, until the next entry
typedef struct { uint32_t seq; int y0, h, vts; } sched_t;
#define NSCHED 32
static sched_t sched[NSCHED];
static int nsched;
static uint32_t unc_seq[8];                       // frames whose band isn't known
static int nunc;
static sched_t settings_for(uint32_t seq) {
    sched_t s = sched[0];
    for (int i = 0; i < nsched; i++)
        if ((int32_t)(sched[i].seq - seq) <= 0) s = sched[i];
    return s;
}
static void sched_add(sched_t s) {
    // entries at or after s.seq are replaced (a later write overrides an earlier one landing later)
    int n = 0;
    for (int i = 0; i < nsched; i++)
        if ((int32_t)(sched[i].seq - s.seq) < 0) sched[n++] = sched[i];
    if (n == NSCHED) { memmove(sched, sched + 1, (NSCHED - 1) * sizeof *sched); n--; }
    sched[n++] = s;
    nsched = n;
}
static void sched_trim(uint32_t seq) {          // keep one entry at or before seq, and all later ones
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

// ---------------------------------------------------------------- band writer thread
// The frame loop posts the settings it wants for the next frame (the newest request wins); this
// thread writes them, so the 0.7 ms of I2C run while the frame is copied and searched. It never
// opens a group hold while the last launched group is still waiting for its frame boundary (that
// overlap hung the stream), avoids ending a write within GH_GUARD_US of a boundary, and enters in
// the schedule the frame the write lands in.
static pthread_mutex_t smu = PTHREAD_MUTEX_INITIALIZER;     // schedule, uncertain list, request, stats
static pthread_cond_t scv = PTHREAD_COND_INITIALIZER;
typedef struct { int valid; uint32_t seq; int y0, h, vts; double bnd[6]; } wreq_t;   // bnd[i]: boundary of frame seq+i, us
static wreq_t wq;
static double w_est = 800, w_min = 1e9;
static int st_writes, st_k[6], st_unc, st_wait, st_drop;
static double st_wsum;
static void *band_writer(void *arg) {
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
        // the frame this request is for already gets the last write (still waiting for its boundary):
        // drop it; writing it after that boundary would put every later write a frame behind as well
        if (pending > r.bnd[1] - GH_GUARD_US) {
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
        double w0 = now_us();
        int err = write_band(r.y0, r.h, r.vts);
        double done = now_us(), wd = done - w0;
        int land = 1;
        while (land < 5 && done > r.bnd[land]) land++;
        pthread_mutex_lock(&smu);
        if (err) perror("band write");
        w_est = wd > w_est ? wd : 0.98 * w_est + 0.02 * wd;
        if (wd < w_min) w_min = wd;
        if (land > 1 && done - r.bnd[land - 1] < GH_GUARD_US / 2) { add_uncertain(r.seq + land - 1); st_unc++; }
        if (land < 5 && r.bnd[land] - done < GH_GUARD_US / 2) { add_uncertain(r.seq + land); st_unc++; land++; }
        sched_add((sched_t){r.seq + land, r.y0, r.h, r.vts});
        wlog[nwlog++ % NWLOG] = (wlog_t){r.seq, r.seq + land, r.y0, r.h, r.vts, (float)wd, (float)(done - (r.bnd[1] + GH_LEAD_US))};
        st_writes++;
        st_k[land < 5 ? land : 5]++;
        st_wsum += wd;
        st_wait += waited;
        pthread_mutex_unlock(&smu);
        pending = r.bnd[land < 5 ? land : 5];
    }
    return NULL;
}

// ---------------------------------------------------------------- detector: det3.h
static det3_t D;
static int band_y0 = 0, band_y1 = H;              // rows of the current frame
static int verbose, spot_target;
#define KMAX 8
static int kmax = 1;
typedef d3det_t det_t;

// ---------------------------------------------------------------- target filter (per axis, constant acceleration)
typedef struct { double x[3], P[3][3]; } kf1_t;
static double kf_q = 1e9;                         // white-jerk PSD, px^2/s^5
static void kf_init(kf1_t *k, double z, double r) {
    memset(k, 0, sizeof *k);
    k->x[0] = z;
    k->P[0][0] = r; k->P[1][1] = 1500.0 * 1500.0; k->P[2][2] = 2e4 * 2e4;
}
static void kf_predict(kf1_t *k, double dt) {
    double F[3][3] = {{1, dt, dt * dt / 2}, {0, 1, dt}, {0, 0, 1}}, FP[3][3], x[3];
    for (int i = 0; i < 3; i++) x[i] = F[i][0] * k->x[0] + F[i][1] * k->x[1] + F[i][2] * k->x[2];
    memcpy(k->x, x, sizeof x);
    for (int i = 0; i < 3; i++)
        for (int j = 0; j < 3; j++) FP[i][j] = F[i][0] * k->P[0][j] + F[i][1] * k->P[1][j] + F[i][2] * k->P[2][j];
    double d2 = dt * dt, d3 = d2 * dt, d4 = d3 * dt, d5 = d4 * dt, q = kf_q;
    double Q[3][3] = {{d5 / 20, d4 / 8, d3 / 6}, {d4 / 8, d3 / 3, d2 / 2}, {d3 / 6, d2 / 2, dt}};
    for (int i = 0; i < 3; i++)
        for (int j = 0; j < 3; j++)
            k->P[i][j] = FP[i][0] * F[j][0] + FP[i][1] * F[j][1] + FP[i][2] * F[j][2] + q * Q[i][j];
}
static void kf_update(kf1_t *k, double z, double r) {
    double S = k->P[0][0] + r, K[3], y = z - k->x[0];
    for (int i = 0; i < 3; i++) K[i] = k->P[i][0] / S;
    for (int i = 0; i < 3; i++) k->x[i] += K[i] * y;
    double P0[3];
    for (int j = 0; j < 3; j++) P0[j] = k->P[0][j];
    for (int i = 0; i < 3; i++)
        for (int j = 0; j < 3; j++) k->P[i][j] -= K[i] * P0[j];
}
static double kf_at(const kf1_t *k, double dt, double *var) {   // position and its variance dt ahead
    kf1_t t = *k;
    kf_predict(&t, dt);
    if (var) *var = t.P[0][0];
    return t.x[0];
}

typedef struct {
    int state;                                    // 0 none, 1 measured this frame, 2 coasting
    kf1_t ku, kv;
    double t, t_meas, r, v_meas;                  // filter time, last measurement (us); object radius (px); last measured v
} target_t;
static target_t tg;
#define R_MEAS 1.0                                // px^2, blob centroid

// distance of (u, v) from the hint: a point, or the segment (u1, v1)-(u2, v2)
static double seg_dist(double u, double v, double u1, double v1, double u2, double v2) {
    double du = u2 - u1, dv = v2 - v1, l2 = du * du + dv * dv;
    double t = l2 > 0 ? ((u - u1) * du + (v - v1) * dv) / l2 : 0;
    t = t < 0 ? 0 : t > 1 ? 1 : t;
    return hypot(u - u1 - t * du, v - v1 - t * dv);
}

// ---------------------------------------------------------------- -R: band recorder
// dir/bands.bin: one record per recorded frame, a 24-byte header (uint32 magic "BAND", uint32 seq,
// int64 ts_us, uint16 y0, uint16 h, uint32 flags; little endian) and the band's h x 640 raw pixels
// (before the flicker scaling). flags: 1 learning, 2 following a target, 4 hint active, 8 band fixed.
// Recorded: every learning frame, every -N th frame while following (or hinted, or fixed), every
// 5 x N th while searching. N not a multiple of 4, so the frames cycle through the flicker phases.
// The frame loop copies into a RAM ring, a thread writes it to the file; a frame that doesn't fit
// in the ring is dropped (counted in the 2 s line).
typedef struct { uint32_t magic, seq; int64_t ts; uint16_t y0, h; uint32_t flags; } rec_hdr_t;
#define REC_MAGIC 0x444e4142u
#define REC_RING (128u << 20)
static uint8_t *rring;
static uint64_t rhead, rtail;                     // bytes put in / written out, ever
static pthread_mutex_t rmu = PTHREAD_MUTEX_INITIALIZER;
static pthread_cond_t rcv = PTHREAD_COND_INITIALIZER;
static int rec_fd = -1, rec_stop;
static uint32_t rec_n, rec_drop;
static void ring_put(uint64_t at, const void *src, size_t n) {
    size_t o = at % REC_RING, a = n < REC_RING - o ? n : REC_RING - o;
    memcpy(rring + o, src, a);
    if (n > a) memcpy(rring, (const uint8_t *)src + a, n - a);
}
static void rec_push(uint32_t seq, int64_t ts, int y0, int h, uint32_t flags, const uint8_t *rows) {
    rec_hdr_t hd = {REC_MAGIC, seq, ts, (uint16_t)y0, (uint16_t)h, flags};
    size_t need = sizeof hd + (size_t)h * W;
    pthread_mutex_lock(&rmu);
    uint64_t head = rhead, used = rhead - rtail;
    pthread_mutex_unlock(&rmu);
    if (used + need > REC_RING) { rec_drop++; return; }
    ring_put(head, &hd, sizeof hd);               // only this thread moves rhead; the writer stays behind it
    ring_put(head + sizeof hd, rows, (size_t)h * W);
    pthread_mutex_lock(&rmu);
    rhead = head + need;
    pthread_cond_signal(&rcv);
    pthread_mutex_unlock(&rmu);
    rec_n++;
}
static void *rec_writer(void *arg) {
    (void)arg;
    for (;;) {
        pthread_mutex_lock(&rmu);
        while (rhead == rtail && !rec_stop) pthread_cond_wait(&rcv, &rmu);
        uint64_t head = rhead, tail = rtail;
        int last = rec_stop;
        pthread_mutex_unlock(&rmu);
        while (tail < head) {
            size_t o = tail % REC_RING, n = head - tail;
            if (n > REC_RING - o) n = REC_RING - o;
            if (n > (4u << 20)) n = 4u << 20;
            ssize_t w = write(rec_fd, rring + o, n);
            if (w <= 0) { perror("band recorder"); w = (ssize_t)n; }   // keep the ring moving
            tail += (uint64_t)w;
            pthread_mutex_lock(&rmu);
            rtail = tail;
            pthread_mutex_unlock(&rmu);
        }
        if (last) break;
    }
    return NULL;
}

// ---------------------------------------------------------------- main
int main(int argc, char **argv) {
    double fps = 300, sync_off_us = 0, margin = 10, grow = 2;
    int lost_runs = 5, always = 0, ref_rows = 16;
    det3_init(&D, W, H, 1);
    D.shift = 7; D.dark_shift = 11;
    int expo = 125, gain = 154, minc = 40, nmax = 0, o, hmin = 48, hmax = -1, hsearch = 160;
    const char *peer = NULL, *tty = NULL, *save_bg = NULL, *wdir = NULL, *rdir = NULL;
    int nsaved = 0, rec_every = 0;                 // 0: 3, or 4 when 3 is a multiple of the flicker phases
    double t_saved = 0;
    int baud = 3000000, gline = 17, use_sync = 1, ctrl_port = 0, fill_static = 1, laser_on = 0;
    while ((o = getopt(argc, argv, "f:e:g:r:m:b:d:c:n:l:Su:t:B:O:k:C:vy:Y:h:p:q:x:Ls:w:R:N:AG:a:D:F:ZK")) != -1) switch (o) {
        case 'f': fps = atof(optarg); break;
        case 'e': expo = atoi(optarg); break;
        case 'g': gain = atoi(optarg); break;
        case 'r': D.ratio = atoi(optarg); break;
        case 'm': D.nmin = atoi(optarg); break;
        case 'b': D.black = atoi(optarg); break;
        case 'd': D.dark_max = atof(optarg); break;
        case 'c': minc = atoi(optarg); break;
        case 'n': nmax = atoi(optarg); break;
        case 'l': gline = atoi(optarg); break;
        case 'S': use_sync = 0; break;
        case 'Z': fill_static = 0; break;
        case 'K': laser_on = 1; break;
        case 'u': peer = optarg; break;
        case 't': tty = optarg; break;
        case 'B': baud = atoi(optarg); break;
        case 'O': sync_off_us = atof(optarg); break;
        case 'k': kmax = atoi(optarg); if (kmax < 1) kmax = 1; if (kmax > KMAX) kmax = KMAX; break;
        case 'C': ctrl_port = atoi(optarg); break;
        case 'v': verbose = 1; break;
        case 'y': hmin = atoi(optarg); break;
        case 'Y': hmax = atoi(optarg); break;
        case 'h': hsearch = atoi(optarg); break;
        case 's': save_bg = optarg; break;
        case 'w': wdir = optarg; break;
        case 'R': rdir = optarg; break;
        case 'N': rec_every = atoi(optarg); break;
        case 'p': margin = atof(optarg); break;
        case 'q': kf_q = atof(optarg); break;
        case 'x': lost_runs = atoi(optarg); break;
        case 'A': always = 1; break;
        case 'G': grow = atof(optarg); break;
        case 'a': D.shift = atoi(optarg); break;
        case 'D': D.dark_shift = atoi(optarg); break;
        case 'F': ref_rows = atoi(optarg); break;
        case 'L': spot_target = 1; break;
        default:
            fprintf(stderr, "usage: see the comments at the top of fastcam.c and aimcam_crop.c\n");
            return 1;
    }
    // frame period, VTS range: the sync may shorten a frame by FS_SLACK lines; every band must fit
    int vts_nom = (int)lround(1e6 / fps / LINE_US - 0.95);
    int vts_lo = vts_nom - (use_sync ? FS_SLACK : 0);
    int hcap = vts_lo - VBLANK_MIN;
    if (hmax < 0) hmax = hcap < 240 ? hcap : 240;
    if (hmax > hcap) { fprintf(stderr, "-Y %d: at most %d rows at %.0f fps\n", hmax, hcap, fps); return 1; }
    hmin &= ~1; hmax &= ~1; hsearch &= ~1;
    if (hsearch > hmax) hsearch = hmax;
    if (hmin < 16 || hmin > hmax) { fprintf(stderr, "need 16 <= -y <= -Y\n"); return 1; }
    if (expo < 1 || expo > vts_lo - 30) { fprintf(stderr, "exposure must be 1..%d lines at this fps\n", vts_lo - 30); return 1; }
    int hlearn = hmax >= 200 ? 200 : hmax, nlearn = (H + hlearn - 1) / hlearn;
    // idle sweep: narrow bands, so idle frames stay cheap (on the Pi 3B each band row costs ~15-20 us)
    int hidle = hmin, nidle = (H + hidle - 1) / hidle;
    int ov = 48, npos = hsearch >= H ? 1 : (H - ov + (hsearch - ov) - 1) / (hsearch - ov);
    if (npos < 2 && hsearch < H) npos = 2;
    int nph = fabs(fps / 100 - lround(fps / 100)) < 1e-6 && lround(fps / 100) <= MAXPH ? (int)lround(fps / 100) : 1;
    if (grow < 1.1) grow = 1.1;
    if (lost_runs < 1) lost_runs = 1;
    if (D.shift < 1 || D.dark_shift < D.shift || ref_rows < 1) { fprintf(stderr, "need 1 <= -a <= -D, -F >= 1\n"); return 1; }
    if (rec_every == 0) rec_every = nph > 1 && 3 % nph == 0 ? 4 : 3;
    if (rec_every < 1 || (nph > 1 && rec_every % nph == 0)) {
        fprintf(stderr, "-N %d: must be >= 1 and not a multiple of %d (the flicker cycle)\n", rec_every, nph);
        return 1;
    }

    fsync_t fsy = {0};
    int gfd = -1;
    double T_ns = 1e9 / fps;
    if (use_sync) {
        if (fs_init(&fsy, fps, 10, 0, vts_nom, vts_lo) < 0) { fprintf(stderr, "fps must be a multiple of 10 for the sync (or -S)\n"); return 1; }
        fsy.off += sync_off_us * 1e3;
        T_ns = fsy.tp_nom / fsy.N;
        int cfd = open("/dev/gpiochip0", O_RDWR);
        struct gpio_v2_line_request req = {.num_lines = 1, .event_buffer_size = 64};
        req.offsets[0] = gline;
        snprintf(req.consumer, sizeof req.consumer, "fastcam");
        req.config.flags = GPIO_V2_LINE_FLAG_INPUT | GPIO_V2_LINE_FLAG_EDGE_RISING | GPIO_V2_LINE_FLAG_BIAS_PULL_DOWN;
        if (cfd >= 0 && ioctl(cfd, GPIO_V2_GET_LINE_IOCTL, &req) == 0) gfd = req.fd;
        else { perror("gpio line for the frame sync (running unsynced)"); use_sync = 0; }
    }
    double Lns = LINE_US * 1000;                  // line time, ns (learned like framesync.h)
    int vts_hi = vts_nom + (int)lround(T_ns / Lns);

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
    // Lock memory only as root: as a normal user MCL_FUTURE can succeed under the 8 MB
    // RLIMIT_MEMLOCK and then make every later allocation (the background learn) fail.
    if (geteuid() == 0 && mlockall(MCL_CURRENT | MCL_FUTURE) < 0) { /* fine without */ }
    struct sched_param spar = {.sched_priority = 50};
    sched_setscheduler(0, SCHED_FIFO, &spar);

    int sd = open("/dev/v4l-subdev0", O_RDWR), fd = open("/dev/video0", O_RDWR);
    if (sd < 0 || fd < 0) die("open camera");
    if ((i2c_fd = open("/dev/i2c-10", O_RDWR)) < 0 || ioctl(i2c_fd, I2C_SLAVE_FORCE, I2C_ADDR) < 0) die("/dev/i2c-10");
    struct v4l2_subdev_format sf = {.which = V4L2_SUBDEV_FORMAT_ACTIVE, .pad = 0};
    sf.format = (struct v4l2_mbus_framefmt){.width = W, .height = H, .code = MEDIA_BUS_FMT_Y8_1X8, .field = V4L2_FIELD_NONE};
    if (ioctl(sd, VIDIOC_SUBDEV_S_FMT, &sf) < 0) die("subdev format");
    struct v4l2_format f = {.type = V4L2_BUF_TYPE_VIDEO_CAPTURE};
    f.fmt.pix = (struct v4l2_pix_format){.width = W, .height = H, .pixelformat = V4L2_PIX_FMT_GREY, .field = V4L2_FIELD_NONE};
    if (ioctl(fd, VIDIOC_S_FMT, &f) < 0) die("video format");
    int bpl = f.fmt.pix.bytesperline;
    set_ctrl(sd, V4L2_CID_HBLANK, HBLANK, "hblank");
    set_ctrl(sd, V4L2_CID_VBLANK, VBLANK_MIN, "vblank");   // full frames until the first band write
    set_ctrl(sd, V4L2_CID_EXPOSURE, expo, "exposure");
    set_ctrl(sd, V4L2_CID_ANALOGUE_GAIN, gain, "gain");
    set_ctrl(sd, V4L2_CID_HFLIP, 0, "hflip");
    set_ctrl(sd, V4L2_CID_VFLIP, 0, "vflip");
    struct v4l2_requestbuffers rb = {.count = NBUF, .type = V4L2_BUF_TYPE_VIDEO_CAPTURE, .memory = V4L2_MEMORY_MMAP};
    if (ioctl(fd, VIDIOC_REQBUFS, &rb) < 0) die("reqbufs");
    uint8_t *map[NBUF];
    for (int i = 0; i < NBUF; i++) {
        struct v4l2_buffer b = {.index = i, .type = rb.type, .memory = rb.memory};
        if (ioctl(fd, VIDIOC_QUERYBUF, &b) < 0) die("querybuf");
        map[i] = mmap(NULL, b.length, PROT_READ, MAP_SHARED, fd, b.m.offset);
        if (map[i] == MAP_FAILED) die("mmap");
        if (ioctl(fd, VIDIOC_QBUF, &b) < 0) die("qbuf");
    }
    signal(SIGINT, on_sig);
    signal(SIGTERM, on_sig);
    signal(SIGHUP, on_sig);
    signal(SIGPIPE, SIG_IGN);           // follow3d_dual may close our stdout first: still drain the recorder
    int type = rb.type;
    if (ioctl(fd, VIDIOC_STREAMON, &type) < 0) die("streamon");
    int xe = reg_rd16(0x3804), hh = reg_rd16(0x380c);
    if (xe > 0) x_end = xe;
    if (hh > 0) hts = hh;
    sched[0] = (sched_t){0, 0, H, H + VBLANK_MIN};
    nsched = 1;
    printf("# 640x400 band mode @ %.2f fps (VTS %d, %d..%d), exposure %d lines (%.2f ms), gain %d, dark below %d%% of background "
           "above black %d, min %d px, dark max %.2f\n", 1e6 / ((vts_nom + 0.95) * LINE_US), vts_nom, vts_lo, vts_hi, expo,
           expo * LINE_US / 1000, gain, D.ratio, D.black, D.nmin, D.dark_max);
    printf("# band %d..%d rows (%s), search %d rows in %d positions, margin %.0f px, jerk PSD %.3g px^2/s^5; search window "
           "grows x%.1f until the next frame, target dropped after %d misses; flicker phases %d\n", hmin, hmax,
           always ? "rewritten every frame, -A" : "rewritten when needed", hsearch, npos, margin, kf_q, grow, lost_runs, nph);
    printf("# background: first learn, then running (band rows, rate 2^-%d, dark 2^-%d; thresholds %d rows per frame)\n",
           D.shift, D.dark_shift, ref_rows);
    printf("# learning the background (band sweep, %d samples per row and flicker phase): keep the object out of view\n", CALIB_N);
    printf("# frame sync: %s", use_sync ? "locking to the pulse on GPIO line" : "off (free-running)");
    if (use_sync && sync_off_us != 0) printf(", target shifted %+.0f us (-O)", sync_off_us);
    printf("\n");
    if (peer) printf("# sending frame lines to %s (UDP)\n", peer);
    if (tty) printf("# sending frame lines over %s at %d baud, reading commands from it\n", tty, baud);
    if (cfd_ctrl >= 0) printf("# listening for commands on UDP port %d\n", ctrl_port);
    fflush(stdout);

    static uint8_t img[FS];
    int learning = 1, learn_frames = 0;
    det3_learn_reset(&D, nph);
    int fixed = 0, fix_y0 = 0, fix_h = hsearch, sweep_only = 0, idle = 0, miss = 0;
    double hint_u = -1, hint_v = -1, hint_r = 0, hint_t = -1e18, hint_u2 = -1, hint_v2 = -1;
    int hint_line = 0;
    int n = 0, last_locked = -1, inlock = 0;
    int64_t prev_ts = 0;
    uint32_t prev_seq = 0;
    int have_prev = 0;
    int st_frames = 0, st_trk = 0, st_gap = 0, st_grow = 0, st_abandon = 0;   // stats since the last report (writes: band_writer)
    double st_proc = 0, st_h = 0;
    pthread_t wth, rth;
    if (pthread_create(&wth, NULL, band_writer, NULL) != 0) die("band writer thread");
    if (rdir) {
        char rp[512];
        if (mkdir(rdir, 0755) < 0 && errno != EEXIST) die(rdir);
        snprintf(rp, sizeof rp, "%s/bands.bin", rdir);
        if ((rec_fd = open(rp, O_WRONLY | O_CREAT | O_TRUNC, 0644)) < 0) die(rp);
        if (!(rring = malloc(REC_RING))) die("record ring");
        if (pthread_create(&rth, NULL, rec_writer, NULL) != 0) die("record thread");
        printf("# recording raw bands to %s: learning frames, every %d th following, every %d th searching\n", rp,
               rec_every, 5 * rec_every);
        fflush(stdout);
    }
    char cmdbuf[256];
    int cmdlen = 0;
    double t_last_frame = now_us();

    while (!stop && (nmax == 0 || n < nmax)) {
        struct pollfd pf[4] = {{.fd = fd, .events = POLLIN}, {.fd = gfd, .events = POLLIN},
                               {.fd = cfd_ctrl, .events = POLLIN}, {.fd = tfd, .events = POLLIN}};
        int pr = poll(pf, 4, 1000);
        if (pr < 0 && errno == EINTR) continue;
        // the sync pulse's edges also wake poll; hung = no frame waiting and none for 0.5 s (not 0.5 s
        // since the last dequeue alone: a long step of our own, e.g. the background learn, isn't a hang)
        if (pr <= 0 || (!(pf[0].revents & POLLIN) && now_us() - t_last_frame > 500e3)) {
            fprintf(stderr, "# no frame for 0.5 s: stream hung; last band writes:\n");
            wlog_dump();
            break;
        }
        if (gfd >= 0 && (pf[1].revents & POLLIN)) {
            struct gpio_v2_line_event ev[16];
            ssize_t r = read(gfd, ev, sizeof ev);
            for (int i = 0; r > 0 && i < (int)(r / sizeof ev[0]); i++) fs_edge(&fsy, (int64_t)ev[i].timestamp_ns);
        }
        // commands: UDP datagrams, or lines on the serial port
        char cmds[4][128];
        int ncmd = 0;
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
        for (int c = 0; c < ncmd; c++) {
            char *s = cmds[c];
            int a, b;
            double u, v, r;
            if (!strncmp(s, "bg", 2)) {
                learning = 1; learn_frames = 0;
                det3_learn_reset(&D, nph);
                tg.state = 0;
                printf("# learning the background again (command): keep the object out of view\n");
            } else if (sscanf(s, "band %d %d", &a, &b) == 2) {
                fixed = 1; fix_h = b & ~1; if (fix_h < 16) fix_h = 16; if (fix_h > hmax) fix_h = hmax;
                fix_y0 = a < 0 ? 0 : a > H - fix_h ? H - fix_h : a;
                printf("# band fixed at %d..%d (command)\n", fix_y0, fix_y0 + fix_h);
            } else if (!strncmp(s, "band auto", 9)) {
                fixed = 0;
                printf("# band automatic (command)\n");
            } else if (!strncmp(s, "sweep", 5)) {
                sweep_only = 1; tg.state = 0;
                printf("# search only (command)\n");
            } else if (!strncmp(s, "idle", 4)) {
                idle = 1; sweep_only = 0; tg.state = 0; miss = 0;
                printf("# idle (command)\n");
            } else if (!strncmp(s, "track", 5)) {
                sweep_only = 0; idle = 0;
                printf("# following targets (command)\n");
            } else if (sscanf(s, "hint %lf %lf %lf", &u, &v, &r) == 3) {
                hint_u = u; hint_v = v; hint_r = r; hint_t = now_us(); hint_line = 0; idle = 0; sweep_only = 0;
            } else {
                double u2, v2;
                if (sscanf(s, "line %lf %lf %lf %lf %lf", &u, &v, &u2, &v2, &r) == 5) {
                    hint_u = u; hint_v = v; hint_u2 = u2; hint_v2 = v2; hint_r = r; hint_t = now_us(); hint_line = 1; idle = 0; sweep_only = 0;
                }
            }
            fflush(stdout);
        }
        if (!(pf[0].revents & POLLIN)) continue;

        struct v4l2_buffer b = {.type = rb.type, .memory = rb.memory};
        if (ioctl(fd, VIDIOC_DQBUF, &b) < 0) { if (errno == EINTR || errno == EAGAIN) continue; die("dqbuf"); }
        double t0 = now_us();
        t_last_frame = t0;
        int64_t ts = (int64_t)b.timestamp.tv_sec * 1000000 + b.timestamp.tv_usec;
        uint32_t seq = b.sequence;
        pthread_mutex_lock(&smu);
        sched_trim(seq > 8 ? seq - 8 : 0);
        sched_t cs = settings_for(seq);
        int unc = is_uncertain(seq);
        int prev_ok = have_prev && !is_uncertain(prev_seq);
        sched_t ps = settings_for(prev_seq);
        pthread_mutex_unlock(&smu);
        band_y0 = cs.y0; band_y1 = cs.y0 + cs.h;
        int gap = have_prev && seq != prev_seq + 1;
        st_gap += gap ? (int)(seq - prev_seq - 1) : 0;

        // ---- frame sync label (framesync.h's fs_frame, with VTS from the schedule)
        fs_label_t lab = {.edge_rt_us = -1, .m = -1, .e_us = NAN};
        double e_ns = 0;
        int64_t mi = 0;
        if (use_sync) {
            if (prev_ok && !gap && !unc) {
                double lo = (double)(ts - prev_ts) * 1000 / (ps.vts + 0.95);
                if (fabs(lo / Lns - 1) < 3e-4) Lns += 0.02 * (lo - Lns);
            }
            lab.ref_ok = fsy.nedge >= 4 && ts * 1000 - fsy.last_edge < 3 * fsy.tp_hat;
            if (lab.ref_ok) {
                double T = fsy.tp_hat / fsy.N, d = (ts * 1000 - fsy.t0) - fsy.e_hat - fsy.off;
                mi = (int64_t)floor(d / T + 0.5);
                e_ns = d - mi * T;
                lab.e_us = e_ns / 1e3;
                inlock = fabs(e_ns) < FS_LOCK_US * 1e3 ? inlock + 1 : 0;
                lab.locked = inlock >= FS_LOCK_FRAMES;
                int64_t k = (int64_t)floor((double)mi / fsy.N);
                lab.m = (int)(mi - k * fsy.N);
                lab.edge_rt_us = llround((fsy.e_hat + k * fsy.tp_hat + fsy.t0 + fsy.real_minus_mono) / 1e3);
            } else inlock = 0;
            if (lab.locked != last_locked) {
                printf("# frame sync: %s\n", lab.locked ? "LOCKED" : lab.ref_ok ? "acquiring" : "no reference pulse");
                last_locked = lab.locked;
            }
        }
        double since_ns = use_sync ? fs_since_edge_ns(&fsy, ts * 1000) : -1;
        prev_ts = ts; prev_seq = seq; have_prev = 1;

        // ---- band for the next frame from what is known now (the filter includes the last frame);
        //      the writer thread applies it while this frame is copied and searched
        {
            double bnd[6], tsv = (double)ts;
            pthread_mutex_lock(&smu);
            bnd[0] = tsv - GH_LEAD_US;
            for (int i = 1; i <= 5; i++) { tsv += (settings_for(seq + i - 1).vts + 0.95) * Lns / 1000; bnd[i] = tsv - GH_LEAD_US; }
            sched_t have = settings_for(seq + 1);
            pthread_mutex_unlock(&smu);
            uint32_t mseq = seq + 1;
            double t_m = bnd[1] + GH_LEAD_US;
            int mlabel = lab.ref_ok ? (int)(((mi + 1) % fsy.N + fsy.N) % fsy.N) : (int)(mseq % 1000);
            int ny0, nh;
            if (learning) {
                int k = (int)((mseq / (nph > 1 ? nph : 2)) % nlearn);
                nh = hlearn;
                ny0 = nlearn > 1 ? (int)lround(k * (double)(H - hlearn) / (nlearn - 1)) : 0;
            } else if (idle) {
                int k = (int)((mseq / (nph > 1 ? nph : 2)) % nidle);
                nh = hidle;
                ny0 = nidle > 1 ? (int)lround(k * (double)(H - hidle) / (nidle - 1)) : 0;
            } else if (fixed) {
                ny0 = fix_y0; nh = fix_h;
            } else if (tg.state) {
                double dt = (t_m - tg.t) / 1e6, var;
                double pv = kf_at(&tg.kv, dt, &var), vel = fabs(tg.kv.x[1]);
                double half = tg.r + 3 * sqrt(var) + vel * expo * LINE_US / 2e6 + margin;
                nh = 2 * (int)ceil(half);
                if (nh < hmin) nh = hmin;
                if (nh > hmax) nh = hmax;
                nh &= ~1;
                // coasting (no measurement in the last frame): also cover where it was last seen, so an
                // object that stopped or turned abruptly is still in the band
                double lo = pv - half, hi = pv + half;
                if (tg.state == 2) {
                    if (tg.v_meas - tg.r - margin < lo) lo = tg.v_meas - tg.r - margin;
                    if (tg.v_meas + tg.r + margin > hi) hi = tg.v_meas + tg.r + margin;
                    int need = 2 * (int)ceil((hi - lo) / 2);
                    if (need > nh) nh = need > hmax ? hmax : need & ~1;
                }
                // keep the band if it still holds [lo, hi] with 2 px to spare
                if (!always && have.h <= hmax && have.h >= nh && have.h <= nh + 24 && lo >= have.y0 + 2 && hi <= have.y0 + have.h - 2) {
                    ny0 = have.y0; nh = have.h;
                } else ny0 = (int)lround((lo + hi) / 2 - nh / 2.0);
            } else if (hint_t > t0 - 100e3) {
                double va = hint_line && hint_v2 < hint_v ? hint_v2 : hint_v, vb = hint_line && hint_v2 > hint_v ? hint_v2 : hint_v;
                nh = 2 * (int)ceil((vb - va) / 2 + hint_r + 30);
                if (nh < hmin) nh = hmin;           // not hsearch: a 160-row band is too slow on the Pi 3B
                if (nh > hmax) nh = hmax;
                ny0 = (int)lround((va + vb) / 2 - nh / 2.0);
            } else {
                int k = mlabel % npos;
                nh = hsearch;
                ny0 = npos > 1 ? (int)lround(k * (double)(H - hsearch) / (npos - 1)) : 0;
            }
            if (ny0 < 0) ny0 = 0;
            if (ny0 > H - nh) ny0 = H - nh;
            // VTS of the next frame (its interval to the one after): remove FS_G of that frame's phase error
            int nvts = vts_nom;
            if (use_sync && lab.ref_ok) {
                double T = fsy.tp_hat / fsy.N, em = e_ns + (cs.vts + 0.95) * Lns - T;
                em -= T * floor(em / T + 0.5);
                nvts = (int)lround((T - FS_G * em) / Lns - 0.95);
                if (nvts < vts_lo) nvts = vts_lo;
                if (nvts > vts_hi) nvts = vts_hi;
            }
            if (ny0 != have.y0 || nh != have.h || nvts != have.vts) {
                pthread_mutex_lock(&smu);
                wq = (wreq_t){.valid = 1, .seq = seq, .y0 = ny0, .h = nh, .vts = nvts};
                memcpy(wq.bnd, bnd, sizeof bnd);
                pthread_cond_signal(&scv);
                pthread_mutex_unlock(&smu);
            }
        }
        if (!unc) for (int y = 0; y < cs.h; y++) memcpy(img + (cs.y0 + y) * W, map[b.index] + y * bpl, W);
        if (ioctl(fd, VIDIOC_QBUF, &b) < 0) die("qbuf");
        if (rring && !unc && cs.h < H) {         // -R: raw band, before the flicker scaling
            uint32_t fl = (learning ? 1 : 0) | (tg.state ? 2 : 0) | (t0 - hint_t < 100e3 ? 4 : 0) | (fixed ? 8 : 0);
            if (learning || seq % (uint32_t)(fl ? rec_every : 5 * rec_every) == 0)
                rec_push(seq, ts, cs.y0, cs.h, fl, img + cs.y0 * W);
        }

        // ---- first background learn (the band sweeps the frame); afterwards it runs on (below)
        if (learning) {
            if (!unc && cs.h < H) det3_learn_add(&D, img, band_y0, band_y1, nph > 1 ? (int)(seq % nph) : 0);
            learn_frames++;
            if (det3_learn_ready(&D, CALIB_N)) {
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
                printf("# background learned: %d px (%.1f%%) too dark; updated continuously from now on\n", blind, 100.0 * blind / FS);
                if (save_bg) {
                    char tp[512];
                    snprintf(tp, sizeof tp, "%s.thr.pgm", save_bg);
                    FILE *f1 = fopen(save_bg, "wb"), *f2 = fopen(tp, "wb");
                    if (f1) { fprintf(f1, "P5 %d %d 255\n", W, H); fwrite(D.bg, FS, 1, f1); fclose(f1); }
                    if (f2) { fprintf(f2, "P5 %d %d 255\n", W, H); fwrite(D.thr, FS, 1, f2); fclose(f2); }
                }
                learning = 0;
                printf("# background from %d frames\n", learn_frames);
                printf("# seq ts_us obj_u obj_v obj_px mode spot_u spot_v spot_status proc_us locked edge_rt_us m e_us "
                       "[k u v px ...] y0 h gain trk tu tv tr flag miss since_us wx0 wy0 wx1 wy1 grow cmode drops expo_us\n");
            }
        }

        // ---- detection on the band: the predicted spot first, growing while there is time
        double g = 1.0;
        spot_t s = {.u = -1, .v = -1, .status = SPOT_NONE};
        int mode = 0, ngrow = 0, cmode = idle ? 2 : 0, wx0 = 0, wy0 = band_y0, wx1 = 0, wy1 = band_y0;
        double ou = -1, ov = -1;
        uint32_t opx = 0;
        D.ndet = 0;
        if (!learning && !unc) {
            g = det3_gain(&D, img, band_y0, band_y1);
            if (fabs(g - 1) > 0.004) {
                uint8_t lut[256];
                for (int v = 0; v < 256; v++) { int q = (int)(v / g + 0.5); lut[v] = q > 255 ? 255 : q; }
                for (int i = band_y0 * W; i < band_y1 * W; i++) img[i] = lut[img[i]];
            }
            spot_find(img + band_y0 * W, W, band_y1 - band_y0, W, minc, &s);
            if (s.status != SPOT_NONE) { s.v += s.v >= 0 ? band_y0 : 0; s.py += band_y0; }
            if (s.status == SPOT_OK && ((band_y0 > 0 && s.v - band_y0 < 4) || (band_y1 < H && band_y1 - 1 - s.v < 4)))
                s.status = SPOT_CUT;
            D.spot_x = D.spot_y = -1;
            if (s.status == SPOT_OK) { D.spot_x = s.u; D.spot_y = s.v; }
            else if (s.status == SPOT_TOO_BIG) { D.spot_x = s.px; D.spot_y = s.py; }

            // ---- target: predict to this frame
            double t = (double)ts;
            int hint_ok = t0 - hint_t < 100e3;
            if (tg.state) {
                double dt = (t - tg.t) / 1e6;
                if (dt > 0) { kf_predict(&tg.ku, dt); kf_predict(&tg.kv, dt); tg.t = t; }
                // re-target: the hint is far from our target
                if (hint_ok) {
                    double hd = hint_line ? seg_dist(tg.ku.x[0], tg.kv.x[0], hint_u, hint_v, hint_u2, hint_v2)
                                          : hypot(hint_u - tg.ku.x[0], hint_v - tg.kv.x[0]);
                    if (hd > (hint_line ? hint_r : 3 * (hint_r > 8 ? hint_r : 8)) + 10) tg.state = 0;
                }
            }
            if (idle) {
                tg.state = 0;
            } else if (spot_target) {            // -L: the laser spot is the target, the whole band
                det_t sdet = {s.u, s.v, (uint32_t)s.area, 0, 1, s.status == SPOT_CUT};
                wx0 = 0; wx1 = W; wy0 = band_y0; wy1 = band_y1;
                if (s.status == SPOT_OK || s.status == SPOT_CUT) {
                    D.det[0] = sdet; D.ndet = 1;
                    if (!tg.state) {
                        kf_init(&tg.ku, s.u, R_MEAS); kf_init(&tg.kv, s.v, R_MEAS);
                        tg.r = sqrt(s.area / M_PI); tg.t = tg.t_meas = t; mode = 2;
                    } else {
                        kf_update(&tg.ku, s.u, R_MEAS);
                        kf_update(&tg.kv, s.v, s.status == SPOT_CUT ? R_MEAS + tg.r * tg.r / 4 : R_MEAS);
                        tg.t_meas = t; mode = 1;
                    }
                    tg.v_meas = s.v; tg.state = 1;
                    ou = s.u; ov = s.v; opx = s.area;
                } else if (tg.state) tg.state = 2;
            } else if (tg.state) {
                // window around the prediction (second-order Taylor step of the filter), per axis
                double cu = tg.ku.x[0], cv = tg.kv.x[0], es = expo * LINE_US / 1e6;
                double hu = tg.r + 3 * sqrt(tg.ku.P[0][0]) + fabs(tg.ku.x[1]) * es / 2 + margin;
                double hv = tg.r + 3 * sqrt(tg.kv.P[0][0]) + fabs(tg.kv.x[1]) * es / 2 + margin;
                double hu0 = hu, hv0 = hv;
                for (;;) {
                    wx0 = (int)floor(cu - hu); wx1 = (int)ceil(cu + hu) + 1;
                    wy0 = (int)floor(cv - hv); wy1 = (int)ceil(cv + hv) + 1;
                    wx0 = wx0 < 0 ? 0 : wx0; wx1 = wx1 > W ? W : wx1;
                    wy0 = wy0 < band_y0 ? band_y0 : wy0; wy1 = wy1 > band_y1 ? band_y1 : wy1;
                    int whole = wx0 == 0 && wx1 == W && wy0 == band_y0 && wy1 == band_y1;
                    int bi = -1;
                    double best = 1e18;
                    if (wy0 < wy1) {
                        det3_detect(&D, img, wx0, wy0, wx1, wy1);
                        // a cut blob counts only once the window is the whole band (then the band
                        // edge cut it, used with more error below); before that, look wider
                        for (int i = 0; i < D.ndet; i++) {
                            double du = (D.det[i].u - cu) / hu0, dv = (D.det[i].v - cv) / hv0, d2 = du * du + dv * dv;
                            if (D.det[i].cut && !whole) continue;
                            if (d2 < best) { best = d2; bi = i; }
                        }
                    }
                    if (bi >= 0) {
                        det_t *d = &D.det[bi];
                        int band_cut = d->cut && whole;
                        // the band edge cut it: the centroid is pulled inward by up to half its radius
                        if (band_cut) d->cut = 0;
                        ou = d->u; ov = d->v; opx = d->n;
                        mode = d->kind == 3 ? 3 : 1;
                        kf_update(&tg.ku, d->u, R_MEAS);
                        kf_update(&tg.kv, d->v, band_cut ? R_MEAS + tg.r * tg.r / 4 : R_MEAS);
                        if (!band_cut) tg.r = 0.8 * tg.r + 0.2 * sqrt(d->n / M_PI);
                        tg.t_meas = t;
                        tg.v_meas = d->v;
                        tg.state = 1;
                        break;
                    }
                    if (whole) break;
                    if (poll(&(struct pollfd){.fd = fd, .events = POLLIN}, 1, 0) > 0) { st_abandon++; break; }
                    hu *= grow; hv *= grow;
                    ngrow++;
                }
                st_grow += ngrow;
                if (!mode) tg.state = 2;
            }
            if (!idle && !spot_target && !tg.state && !sweep_only) {
                // no target: the whole band, the darkest blob (or the one the hint points at)
                wx0 = 0; wx1 = W; wy0 = band_y0; wy1 = band_y1;
                det3_detect(&D, img, 0, band_y0, W, band_y1);
                int bi = -1;
                double best = 1e18;
                for (int i = 0; i < D.ndet; i++) {
                    det_t *c = &D.det[i];
                    if (c->cut) continue;
                    double d = !hint_ok ? (double)-c->dk
                             : hint_line ? seg_dist(c->u, c->v, hint_u, hint_v, hint_u2, hint_v2)
                                         : hypot(c->u - hint_u, c->v - hint_v);
                    if (hint_ok && d > (hint_line ? hint_r : 3 * (hint_r > 8 ? hint_r : 8)) + 20) continue;
                    if (d < best) { best = d; bi = i; }
                }
                if (bi >= 0) {
                    det_t *d = &D.det[bi];
                    kf_init(&tg.ku, d->u, R_MEAS);
                    kf_init(&tg.kv, d->v, R_MEAS);
                    tg.r = sqrt(d->n / M_PI);
                    tg.v_meas = d->v;
                    tg.t = tg.t_meas = t;
                    tg.state = 1;
                    ou = d->u; ov = d->v; opx = d->n;
                    mode = 2;
                }
            }
            if (!idle) {
                miss = mode ? 0 : miss + 1;
                if (tg.state && miss >= lost_runs) tg.state = 0;
            } else miss = 0;
            st_trk += tg.state == 1;

            // ---- running background: this band, the target's box left out; then a stripe of thresholds
            {
                d3box_t ex[2];
                int nex = 0;
                double es = expo * LINE_US / 1e6;
                if (tg.state) {
                    double hx = 2 * (tg.r + margin) + fabs(tg.ku.x[1]) * es, hy = 2 * (tg.r + margin) + fabs(tg.kv.x[1]) * es;
                    ex[nex++] = (d3box_t){(int)(tg.ku.x[0] - hx), (int)(tg.kv.x[0] - hy), (int)(tg.ku.x[0] + hx) + 1,
                                          (int)(tg.kv.x[0] + hy) + 1};
                }
                if (mode) {
                    double hr = 2 * (tg.r + margin);
                    ex[nex++] = (d3box_t){(int)(ou - hr), (int)(ov - hr), (int)(ou + hr) + 1, (int)(ov + hr) + 1};
                }
                if (cs.h < H) det3_update(&D, img, band_y0, band_y1, ex, nex);
                det3_refresh_next(&D, ref_rows);
            }
            if (wdir && tg.state == 2 && nsaved < 400 && t0 - t_saved > 40e3) {
                char path[512];
                snprintf(path, sizeof path, "%s/%06u_y%03d.pgm", wdir, seq, band_y0);
                FILE *f = fopen(path, "wb");
                if (f) {
                    fprintf(f, "P5\n# band %d..%d, target predicted at %.1f %.1f r %.1f, gain %.3f\n%d %d\n255\n",
                            band_y0, band_y1, tg.ku.x[0], tg.kv.x[0], tg.r, g, W, band_y1 - band_y0);
                    fwrite(img + band_y0 * W, W * (band_y1 - band_y0), 1, f);
                    fclose(f);
                    nsaved++;
                    t_saved = t0;
                }
            }
        }

        // ---- frame line
        if (!learning) {
            char line[640];
            int len = snprintf(line, sizeof line, "%u %lld %.2f %.2f %u %d %.3f %.3f %d %d %d %lld %d %.2f", seq,
                               (long long)ts, ou, ov, opx, mode, s.u, s.v, s.status, (int)(now_us() - t0),
                               lab.locked, lab.edge_rt_us, lab.m, lab.e_us);
            if (spot_target) {                   // -L: the spot is the only "blob", so follow3d_dual matches it
                int k = s.status == SPOT_OK;
                len += snprintf(line + len, sizeof line - len, " %d", k);
                if (k) len += snprintf(line + len, sizeof line - len, " %.2f %.2f %d", s.u, s.v, s.area);
            } else {                             // the k darkest uncut blobs of the last window searched
                int k = 0, idx[KMAX];
                for (int i = 0; i < D.ndet && k < kmax; i++) if (!D.det[i].cut) idx[k++] = i;
                len += snprintf(line + len, sizeof line - len, " %d", k);
                for (int i = 0; i < k; i++)
                    len += snprintf(line + len, sizeof line - len, " %.2f %.2f %u", D.det[idx[i]].u, D.det[idx[i]].v, D.det[idx[i]].n);
            }
            len += snprintf(line + len, sizeof line - len, " %d %d %.4f %d %.2f %.2f %.1f %d %d %.0f %d %d %d %d %d %d 0 %.0f\n",
                            band_y0, band_y1 - band_y0, g, tg.state, tg.state ? tg.ku.x[0] : -1.0, tg.state ? tg.kv.x[0] : -1.0,
                            tg.state ? tg.r : 0.0, unc, miss, since_ns < 0 ? -1.0 : since_ns / 1e3, wx0, wy0, wx1, wy1, ngrow,
                            cmode, expo * LINE_US);
            if (tfd >= 0 && len > 1 && len < (int)sizeof line - 5) {
                char tl[sizeof line];
                uint8_t x = 0;
                for (int i = 0; i < len - 1; i++) x ^= (uint8_t)line[i];
                memcpy(tl, line, len - 1);
                int tn = len - 1 + snprintf(tl + len - 1, sizeof tl - (len - 1), " *%02x\n", x);
                if (write(tfd, tl, tn) < 0) { /* buffer full: line dropped */ }
            }
            if (ufd >= 0) sendto(ufd, line, len, MSG_DONTWAIT, (struct sockaddr *)&paddr, plen);
            fputs(line, stdout);
            fflush(stdout);
        }
        st_proc += now_us() - t0;
        st_frames++;
        st_h += cs.h;

        if (++n % (int)(2 * fps) == 0) {
            pthread_mutex_lock(&smu);
            printf("# 2 s: %d frames (%d lost), band %.0f rows avg, proc %.0f us avg, target in %.0f%%, window grew %d times, "
                   "%d searches cut short by the next frame; %d band writes "
                   "(%.0f us avg, k+1 %d, k+2 %d, k+3 %d, later %d, waited %d, dropped %d, unknown band %d); flicker gain now %.3f",
                   st_frames, st_gap, st_h / st_frames, st_proc / st_frames, 100.0 * st_trk / st_frames, st_grow, st_abandon, st_writes,
                   st_writes ? st_wsum / st_writes : 0.0, st_k[1], st_k[2], st_k[3], st_k[4] + st_k[5], st_wait, st_drop, st_unc, g);
            st_writes = st_unc = st_wait = st_drop = 0;
            memset(st_k, 0, sizeof st_k);
            st_wsum = 0;
            pthread_mutex_unlock(&smu);
            if (rring) {
                pthread_mutex_lock(&rmu);
                double ring = 100.0 * (rhead - rtail) / REC_RING, mb = rtail / 1048576.0;
                pthread_mutex_unlock(&rmu);
                printf("; recorded %u frames (%u dropped), %.0f MB written, ring %.0f%% full", rec_n, rec_drop, mb, ring);
            }
            printf("\n");
            fflush(stdout);
            st_frames = st_trk = st_gap = st_grow = st_abandon = 0;
            st_proc = st_h = 0;
        }
    }
    stop = 1;
    pthread_mutex_lock(&smu);
    pthread_cond_signal(&scv);
    pthread_mutex_unlock(&smu);
    pthread_join(wth, NULL);
    if (rring) {
        pthread_mutex_lock(&rmu);
        rec_stop = 1;
        pthread_cond_signal(&rcv);
        pthread_mutex_unlock(&rmu);
        pthread_join(rth, NULL);
        close(rec_fd);
        printf("# recorder: %u frames, %u dropped, %.0f MB\n", rec_n, rec_drop, rtail / 1048576.0);
    }
    ioctl(fd, VIDIOC_STREAMOFF, &type);
    return 0;
}
