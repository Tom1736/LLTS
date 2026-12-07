// aimcam_crop: aimcam (tools/track/aimcam.c) with a moving sensor window. Copy of aimcam with
// the same frame lines and aimcam's detector (-V 2) tuned for distance (v3, detect_ref.py), plus:
//
// Detector v3 (2026-12-02): the ball at 2-3 m is only ~30-70 px, and much of a dim wall was blind.
//   Thresholds are ratios above the black level (-b, 4): thr = black + (bg - black) * 50 %, the
//   darkness test too (average below -d 0.8 of the thresholds, above black); blind only where the
//   background is less than V3_SIG_MIN above black; blobs from -m 12 px (cores V3_CORE_NMIN).
//   On recordings/ball_20261202 the ball is among the blobs in 77-98 % of frames at 0.5-2.5 m
//   (v2: 0 % beyond 1.5 m).
//
// Band: the OV9281 reads only a band of h rows (full width) of the 640x400 skipping mode. The
//   frame period stays fixed (VTS, for the frame sync); a band only shortens the readout and the
//   work per frame, so the frame rate can go up: 400 fps by default (2.5 ms) instead of 100.
//   Measured 2026-12-02 on both Pis (tools/crop/band_test.c):
//   - output row y = array row 8 + 2y, so a band from y0 with h rows is the array window
//     2*y0 .. 2*y0 + 2h + 15 (Y_OUTPUT_SIZE h); pixel-exact at every tested position and height.
//   - the window, output size and VTS are written in one I2C burst under the sensor's group hold
//     (0x3208): applied at one frame boundary, never half (writes without it that straddled the
//     boundary cost a frame). A write whose launch ends >= 100 us before the next frame's V4L2
//     timestamp shows from that frame on, later ones one frame later; sharp to < 50 us on both
//     Pis. The tracker writes after its frame line is out, notes which frame each write lands in
//     (the schedule), and waits a little instead of ending a write within GH_GUARD_US of the
//     boundary, so every frame's band is known.
//   - the band height doesn't move the frame start; the readout ends h * 8 us after it.
// Flicker: the lamp flickers at 100 Hz by +-12 % at 1 ms exposure (a 4-frame cycle at 400 fps).
//   Each frame is scaled to the background's brightness (median ratio on a sparse grid, then a
//   lookup table) before the detector, and the background is learned evenly over the flicker
//   phases (frame seq mod fps/100).
// Background: learned while the band sweeps the whole frame (two positions of 200 rows, each held
//   for one flicker cycle), until every row has CALIB_N samples in every phase.
// Search: with no target, the band sweeps the frame in npos positions chosen from the frame's sync
//   label, so both cameras look at the same rows in the same frame.
// Target: the darkest blob (or the one nearest a hint) is followed with a constant-acceleration
//   Kalman filter per image axis (position, speed, acceleration). The band for a coming frame is
//   centred on the filter's prediction for that frame, and its height covers the object's radius,
//   3 sigma of the prediction, the motion blur and -p px, between -y and -Y rows. A blob cut by
//   the band edge is not used to update the filter and not reported to follow3d. After -x ms
//   without a measurement the target is dropped and the search starts again.
// Commands (UDP -C port, and lines on the -t serial port, e.g. from the Pi 4B to the Pi 3B):
//   bg                 learn the background again
//   band Y0 H | band auto   fix the band (for tests, the galvo delay test) / back to automatic
//   sweep | track      search only, never follow / follow again (default)
//   hint U V R         the object is near (U, V) with radius R (640x400 px): follow the blob there
//   line U1 V1 U2 V2 R the object is within R of this segment (the other camera's view ray, the
//                      epipolar line): follow the blob nearest to it
// -L: test mode, the target is the laser spot instead of a dark blob (move it with the galvo).
// -s path: after each background learn, write the background (path) and the threshold map
//   (path.thr.pgm) as 640x400 PGM.
// -R dir [-N n]: record raw bands to dir/bands.bin (format and rule: see rec_push below), every n-th
//   frame while following (default 3). For the detector's development data (docs/detection-plan.md).
// -w dir: diagnosis: save the band of frames where the camera follows a target that the predicted
//   band holds but no blob was found (coasting), as dir/<seq>_y<y0>.pgm (the band's rows only,
//   after the flicker scaling, so they compare with the background), at most one per 40 ms and 400
//   in all. Put dir on a RAM disk (/tmp), the frame loop writes them.
//
// Frame line: aimcam's 14 fields and " k u v px ..." (-k), then " y0 h gain trk tu tv tr flag":
//   y0 h   the band of this frame; gain = flicker scale of this frame (1 = background level)
//   trk    0 no target, 1 measured in this frame, 2 coasting; tu tv tr = filter position and the
//          object's radius (640x400 px); flag 1 = the band of this frame is not known (no detection)
//   obj_* / mode: the target's blob in this frame (mode 1 followed, 2 new, 3 streak), else -1 -1 0 0
//   spot status 3 = cut by the band edge (not used)
//
// usage: aimcam_crop [-f fps (400)] [-e exposure_lines (125)] [-g gain (154)] [-y hmin (48)] [-Y hmax]
//                    [-h search_h (160)] [-p margin_px (10)] [-q jerk_psd px^2/s^5 (1e9)] [-x lost_ms (25)]
//                    [-r percent] [-m min_px] [-b black] [-d dark_max] [-c spot_contrast] [-n frames]
//                    [-l gpio_line] [-S] [-u host:port] [-t tty] [-B baud] [-O sync_offset_us] [-k K]
//                    [-C port] [-v] [-L] [-s bg.pgm] [-w dir] [-R dir] [-N n]
// build: gcc -O3 -Wall -pthread -o aimcam_crop aimcam_crop.c -lm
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

#define W 640
#define H 400
#define FS (W * H)
#define NBUF 4
#define HBLANK 890
#define LINE_US (1530 / 192.0)
#define VBLANK_MIN 56
#define BRIGHT 200
#define MASK_R 8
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

// ---------------------------------------------------------------- detector (aimcam -T -V 2 on the band rows)
static uint8_t thr_map[FS], thr2_map[FS], thr3_map[FS], bg_img[FS], near_map[FS];
static const uint8_t *cur_thr = thr_map;
static int band_y0 = 0, band_y1 = H;              // rows of the current frame
#define V2_FILL_R 20
#define V2_NMAX 3000
#define V2_SPOT_R 30
#define V2_SPOT_NMIN 150
#define V2_CORE_RATIO 35
#define V2_CORE_SPOT_NMIN 75
#define V2_MERGE_R 15
#define V2_STREAK_RATIO 80
#define V2_STREAK_NMIN 300
#define V2_STREAK_NMAX 4000
#define V2_STREAK_ELONG 2.0
#define V2_STREAK_WMIN 18
#define V2_STREAK_WMAX 40
#define V2_STREAK_LMAX 100
#define V2_STREAK_FILL_MIN 0.7
#define V2_STREAK_FILL_MAX 1.2
#define V2_STREAK_CONTRAST 6.0
#define V3_SIG_MIN 10              // background less than this above black: blind
#define V3_CORE_NMIN 8
static double spot_x = -1, spot_y = -1;
static uint16_t stamp[FS], cur;
static int32_t stack[FS];
static int nmin = 12, black = 4, verbose, spot_target;
static float dark_max = 0.8f;
#define KMAX 8
static int kmax = 1;

static int64_t darkness(const blob_t *b) { return (int64_t)b->st - (int64_t)b->sp; }

static blob_t fill(const uint8_t *p, int i) {
    blob_t b = {.x0 = W, .y0 = H, .x1 = -1, .y1 = -1};
    int sp = 0;
    stack[sp++] = i; stamp[i] = cur;
    while (sp) {
        int j = stack[--sp], x = j % W, y = j / W;
        b.n++; b.sx += x; b.sy += y; b.sp += p[j]; b.st += cur_thr[j];
        if (spot_x >= 0 && !b.touch) {
            double dx = x - spot_x, dy = y - spot_y;
            b.touch = dx * dx + dy * dy <= (double)V2_SPOT_R * V2_SPOT_R;
        }
        b.sxx += (uint64_t)x * x; b.syy += (uint64_t)y * y; b.sxy += (int64_t)x * y;
        if (x < b.x0) b.x0 = x;
        if (x > b.x1) b.x1 = x;
        if (y < b.y0) b.y0 = y;
        if (y > b.y1) b.y1 = y;
#define PUSH(k) if (stamp[k] != cur && p[k] < cur_thr[k]) { stamp[k] = cur; stack[sp++] = k; }
        if (x > 0) PUSH(j - 1)
        if (x < W - 1) PUSH(j + 1)
        if (y > band_y0) PUSH(j - W)
        if (y < band_y1 - 1) PUSH(j + W)
    }
    return b;
}
static int blob_cut(const blob_t *b) {
    return (b->y0 == band_y0 && band_y0 > 0) || (b->y1 == band_y1 - 1 && band_y1 < H);
}

typedef struct { double u, v; uint32_t n; int64_t dk; int kind, cut; } det_t;
#define NDET 256
static det_t dets[NDET];
static int ndet;
static void det_add(double u, double v, uint32_t n, int64_t dk, int kind, int cut) {
    if (ndet < NDET) dets[ndet++] = (det_t){u, v, n, dk, kind, cut};
}
static void new_stamp(void) { if (++cur == 0) { memset(stamp, 0, sizeof stamp); cur = 1; } }

static void v2_pass(const uint8_t *p, const uint8_t *map, int nmin_, int spot_nmin, int kind, int merge) {
    int first = ndet;
    cur_thr = map;
    new_stamp();
    for (int y = band_y0; y < band_y1; y++)
        for (int xs = 0; xs < W; xs += 32) {
            const uint8_t *pr = p + y * W, *tr = map + y * W;
            uint8_t any = 0;
            for (int x = xs; x < xs + 32; x++) any |= pr[x] < tr[x];
            if (!any) continue;
            for (int i = y * W + xs; i < y * W + xs + 32; i++) {
                if (p[i] >= map[i] || stamp[i] == cur) continue;
                blob_t b = fill(p, i);
                uint32_t need = (uint32_t)(b.touch && spot_nmin < nmin_ ? spot_nmin : nmin_);
                if (b.n < need || b.n > V2_NMAX) continue;
                double nb = (double)b.n * black;          // darkness test above the black level
                if ((double)b.sp - nb >= ((double)b.st - nb) * (double)dark_max) continue;
                double u = (double)b.sx / b.n, v = (double)b.sy / b.n;
                if (merge) {
                    int near = 0;
                    for (int k = 0; k < first && !near; k++)
                        if (dets[k].kind == 1) {
                            double du = u - dets[k].u, dv = v - dets[k].v;
                            near = du * du + dv * dv <= (double)V2_MERGE_R * V2_MERGE_R;
                        }
                    if (near) continue;
                }
                det_add(u, v, b.n, darkness(&b), kind, blob_cut(&b));
            }
        }
    cur_thr = thr_map;
}
static void v2_streaks(const uint8_t *p) {
    cur_thr = thr3_map;
    double sx_ = spot_x;
    spot_x = -1;
    new_stamp();
    for (int y = band_y0; y < band_y1; y++)
        for (int xs = 0; xs < W; xs += 32) {
            const uint8_t *pr = p + y * W, *tr = thr3_map + y * W;
            uint8_t any = 0;
            for (int x = xs; x < xs + 32; x++) any |= pr[x] < tr[x];
            if (!any) continue;
            for (int i = y * W + xs; i < y * W + xs + 32; i++) {
                if (p[i] >= thr3_map[i] || stamp[i] == cur) continue;
                blob_t b = fill(p, i);
                if (b.n < V2_STREAK_NMIN || b.n > V2_STREAK_NMAX) continue;
                double n = b.n, mx = b.sx / n, my = b.sy / n;
                double cxx = b.sxx / n - mx * mx, cyy = b.syy / n - my * my, cxy = b.sxy / n - mx * my;
                double h = sqrt((cxx - cyy) * (cxx - cyy) / 4 + cxy * cxy);
                double l1 = (cxx + cyy) / 2 + h, l2 = (cxx + cyy) / 2 - h;
                if (l2 <= 0) continue;
                double L = sqrt(12 * l1), Wd = sqrt(12 * l2), fillr = n / (L * Wd);
                double contrast = (double)darkness(&b) / n;
                if (L / Wd < V2_STREAK_ELONG || Wd < V2_STREAK_WMIN || Wd > V2_STREAK_WMAX || L > V2_STREAK_LMAX ||
                    fillr < V2_STREAK_FILL_MIN || fillr > V2_STREAK_FILL_MAX || contrast < V2_STREAK_CONTRAST)
                    continue;
                det_add(mx, my, b.n, darkness(&b), 3, blob_cut(&b));
            }
        }
    spot_x = sx_;
    cur_thr = thr_map;
}
static void v2_detect(const uint8_t *p) {
    ndet = 0;
    v2_pass(p, thr_map, nmin, V2_SPOT_NMIN, 1, 0);
    v2_pass(p, thr2_map, V3_CORE_NMIN, V2_CORE_SPOT_NMIN, 2, 1);
    if (!ndet) v2_streaks(p);
    for (int i = 1; i < ndet; i++) {
        det_t d = dets[i];
        int j = i;
        while (j > 0 && dets[j - 1].dk < d.dk) { dets[j] = dets[j - 1]; j--; }
        dets[j] = d;
    }
}

// Thresholds from bg_img (v3: ratios above black; bright mask filled from the wall around it).
static void make_thresholds(int ratio) {
    static uint8_t bright[FS], rowmax[FS];
    for (int i = 0; i < FS; i++) bright[i] = bg_img[i] >= BRIGHT;
    for (int y = 0; y < H; y++)
        for (int x = 0; x < W; x++) {
            uint8_t m = 0;
            for (int xx = x - MASK_R; xx <= x + MASK_R && !m; xx++)
                if (xx >= 0 && xx < W) m = bright[y * W + xx];
            rowmax[y * W + x] = m;
        }
    for (int y = 0; y < H; y++)
        for (int x = 0; x < W; x++) {
            int i = y * W + x, near = 0;
            for (int yy = y - MASK_R; yy <= y + MASK_R && !near; yy++)
                if (yy >= 0 && yy < H) near = rowmax[yy * W + x];
            near_map[i] = near;
        }
    static int64_t s_bg[(H + 1) * (W + 1)], s_n[(H + 1) * (W + 1)];
    const int SW = W + 1;
    for (int i = 0; i < SW; i++) s_bg[i] = s_n[i] = 0;
    for (int y = 0; y < H; y++) {
        int64_t rb = 0, rn = 0;
        s_bg[(y + 1) * SW] = s_n[(y + 1) * SW] = 0;
        for (int x = 0; x < W; x++) {
            int i = y * W + x, valid = !near_map[i];
            rb += valid ? bg_img[i] : 0;
            rn += valid;
            s_bg[(y + 1) * SW + x + 1] = s_bg[y * SW + x + 1] + rb;
            s_n[(y + 1) * SW + x + 1] = s_n[y * SW + x + 1] + rn;
        }
    }
    int blind = 0, filled = 0;
    for (int y = 0; y < H; y++)
        for (int x = 0; x < W; x++) {
            int i = y * W + x, bg = bg_img[i], off = 0;
            if (near_map[i]) {
                int y0 = y - V2_FILL_R < 0 ? 0 : y - V2_FILL_R, y1 = y + V2_FILL_R + 1 > H ? H : y + V2_FILL_R + 1;
                int x0 = x - V2_FILL_R < 0 ? 0 : x - V2_FILL_R, x1 = x + V2_FILL_R + 1 > W ? W : x + V2_FILL_R + 1;
                int64_t n = s_n[y1 * SW + x1] - s_n[y0 * SW + x1] - s_n[y1 * SW + x0] + s_n[y0 * SW + x0];
                int64_t t = s_bg[y1 * SW + x1] - s_bg[y0 * SW + x1] - s_bg[y1 * SW + x0] + s_bg[y0 * SW + x0];
                if (n > 0) { bg = (int)((t + n / 2) / n); filled++; }
                else off = 1;
            }
            int sig = bg - black, dim = off || sig < V3_SIG_MIN;
            thr_map[i] = dim ? 0 : black + sig * ratio / 100;
            thr2_map[i] = dim ? 0 : black + sig * V2_CORE_RATIO / 100;
            thr3_map[i] = thr_map[i] ? bg * V2_STREAK_RATIO / 100 : 0;
            blind += !thr_map[i];
        }
    printf("# background learned: %d px (%.1f%%) too dark, %d px under the laser filled from the wall around them\n",
           blind, 100.0 * blind / FS, filled);
}

// Flicker: this frame's brightness against the background, median of p/bg on a sparse grid of
// the band (rows every 4, columns every 8), where the background is usable (24..199, not masked).
static double flicker_gain(const uint8_t *p) {
    static uint32_t hist[512];
    memset(hist, 0, sizeof hist);
    uint32_t n = 0;
    for (int y = band_y0 + 2; y < band_y1; y += 4)
        for (int x = 4; x < W; x += 8) {
            int i = y * W + x, b = bg_img[i];
            if (b < 24 || b >= BRIGHT || near_map[i]) continue;
            int r = (int)(256.0 * p[i] / b + 0.5);     // ratio in 1/256, 0..2
            if (r > 511) r = 511;
            hist[r]++;
            n++;
        }
    if (n < 50) return 1.0;
    uint32_t acc = 0;
    for (int r = 0; r < 512; r++) if ((acc += hist[r]) * 2 >= n) return r / 256.0 > 0.3 ? r / 256.0 : 1.0;
    return 1.0;
}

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
    double fps = 400, sync_off_us = 0, margin = 10, lost_ms = 25;
    int expo = 125, gain = 154, ratio = 50, minc = 40, nmax = 0, o, hmin = 48, hmax = -1, hsearch = 160;
    const char *peer = NULL, *tty = NULL, *save_bg = NULL, *wdir = NULL, *rdir = NULL;
    int nsaved = 0, rec_every = 3;
    double t_saved = 0;
    int baud = 3000000, gline = 17, use_sync = 1, ctrl_port = 0;
    while ((o = getopt(argc, argv, "f:e:g:r:m:b:d:c:n:l:Su:t:B:O:k:C:vy:Y:h:p:q:x:Ls:w:R:N:")) != -1) switch (o) {
        case 'f': fps = atof(optarg); break;
        case 'e': expo = atoi(optarg); break;
        case 'g': gain = atoi(optarg); break;
        case 'r': ratio = atoi(optarg); break;
        case 'm': nmin = atoi(optarg); break;
        case 'b': black = atoi(optarg); break;
        case 'd': dark_max = atof(optarg); break;
        case 'c': minc = atoi(optarg); break;
        case 'n': nmax = atoi(optarg); break;
        case 'l': gline = atoi(optarg); break;
        case 'S': use_sync = 0; break;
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
        case 'x': lost_ms = atof(optarg); break;
        case 'L': spot_target = 1; break;
        default:
            fprintf(stderr, "usage: see the comment at the top of aimcam_crop.c\n");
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
    int ov = 48, npos = hsearch >= H ? 1 : (H - ov + (hsearch - ov) - 1) / (hsearch - ov);
    if (npos < 2 && hsearch < H) npos = 2;
    int nph = fabs(fps / 100 - lround(fps / 100)) < 1e-6 && lround(fps / 100) <= MAXPH ? (int)lround(fps / 100) : 1;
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
        snprintf(req.consumer, sizeof req.consumer, "aimcam_crop");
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
    if (mlockall(MCL_CURRENT | MCL_FUTURE) < 0) { /* needs sudo; fine without */ }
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
    signal(SIGPIPE, SIG_IGN);           // follow3d_crop may close our stdout first: still drain the recorder
    int type = rb.type;
    if (ioctl(fd, VIDIOC_STREAMON, &type) < 0) die("streamon");
    int xe = reg_rd16(0x3804), hh = reg_rd16(0x380c);
    if (xe > 0) x_end = xe;
    if (hh > 0) hts = hh;
    sched[0] = (sched_t){0, 0, H, H + VBLANK_MIN};
    nsched = 1;
    printf("# 640x400 band mode @ %.2f fps (VTS %d, %d..%d), exposure %d lines (%.2f ms), gain %d, dark below %d%% of background "
           "above black %d, min %d px, dark max %.2f\n", 1e6 / ((vts_nom + 0.95) * LINE_US), vts_nom, vts_lo, vts_hi, expo,
           expo * LINE_US / 1000, gain, ratio, black, nmin, dark_max);
    printf("# band %d..%d rows, search %d rows in %d positions, margin %.0f px, jerk PSD %.3g px^2/s^5, lost after %.0f ms; "
           "flicker phases %d\n", hmin, hmax, hsearch, npos, margin, kf_q, lost_ms, nph);
    printf("# learning the background (band sweep, %d samples per row and flicker phase): keep the object out of view\n", CALIB_N);
    printf("# frame sync: %s", use_sync ? "locking to the pulse on GPIO line" : "off (free-running)");
    if (use_sync && sync_off_us != 0) printf(", target shifted %+.0f us (-O)", sync_off_us);
    printf("\n");
    if (peer) printf("# sending frame lines to %s (UDP)\n", peer);
    if (tty) printf("# sending frame lines over %s at %d baud, reading commands from it\n", tty, baud);
    if (cfd_ctrl >= 0) printf("# listening for commands on UDP port %d\n", ctrl_port);
    fflush(stdout);

    static uint8_t img[FS];
    static uint32_t acc[MAXPH][FS];
    static uint16_t rcnt[MAXPH][H];
    int learning = 1, learn_frames = 0;
    memset(acc, 0, sizeof acc);
    memset(rcnt, 0, sizeof rcnt);
    int fixed = 0, fix_y0 = 0, fix_h = hsearch, sweep_only = 0;
    double hint_u = -1, hint_v = -1, hint_r = 0, hint_t = -1e18, hint_u2 = -1, hint_v2 = -1;
    int hint_line = 0;
    int n = 0, last_locked = -1, inlock = 0;
    int64_t prev_ts = 0;
    uint32_t prev_seq = 0;
    int have_prev = 0;
    int st_frames = 0, st_trk = 0, st_gap = 0;   // stats since the last report (writes: band_writer)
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
        if (pr <= 0 || now_us() - t_last_frame > 500e3) {   // the sync pulse's edges also wake poll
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
                memset(acc, 0, sizeof acc);
                memset(rcnt, 0, sizeof rcnt);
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
            } else if (!strncmp(s, "track", 5)) {
                sweep_only = 0;
                printf("# following targets (command)\n");
            } else if (sscanf(s, "hint %lf %lf %lf", &u, &v, &r) == 3) {
                hint_u = u; hint_v = v; hint_r = r; hint_t = now_us(); hint_line = 0;
            } else {
                double u2, v2;
                if (sscanf(s, "line %lf %lf %lf %lf %lf", &u, &v, &u2, &v2, &r) == 5) {
                    hint_u = u; hint_v = v; hint_u2 = u2; hint_v2 = v2; hint_r = r; hint_t = now_us(); hint_line = 1;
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
                if (have.h <= hmax && have.h >= nh && have.h <= nh + 24 && lo >= have.y0 + 2 && hi <= have.y0 + have.h - 2) {
                    ny0 = have.y0; nh = have.h;
                } else ny0 = (int)lround((lo + hi) / 2 - nh / 2.0);
            } else if (hint_t > t0 - 100e3) {
                double va = hint_line && hint_v2 < hint_v ? hint_v2 : hint_v, vb = hint_line && hint_v2 > hint_v ? hint_v2 : hint_v;
                nh = 2 * (int)ceil((vb - va) / 2 + hint_r + 30);
                if (nh < hsearch) nh = hsearch;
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

        // ---- background learning
        if (learning) {
            if (!unc && cs.h < H) {             // band frames only (not the full frames before the first write)
                int ph = nph > 1 ? (int)(seq % nph) : 0;
                for (int y = band_y0; y < band_y1; y++) {
                    uint32_t *a = acc[ph] + y * W;
                    const uint8_t *p = img + y * W;
                    for (int x = 0; x < W; x++) a[x] += p[x];
                    rcnt[ph][y]++;
                }
            }
            learn_frames++;
            int done = 1;
            for (int ph = 0; ph < nph && done; ph++)
                for (int y = 0; y < H && done; y++) done = rcnt[ph][y] >= CALIB_N;
            if (done) {
                for (int i = 0; i < FS; i++) {
                    double s = 0;
                    for (int ph = 0; ph < nph; ph++) s += (double)acc[ph][i] / rcnt[ph][i / W];
                    int v = (int)(s / nph + 0.5);
                    bg_img[i] = v > 255 ? 255 : v;
                }
                make_thresholds(ratio);
                if (save_bg) {
                    char tp[512];
                    snprintf(tp, sizeof tp, "%s.thr.pgm", save_bg);
                    FILE *f1 = fopen(save_bg, "wb"), *f2 = fopen(tp, "wb");
                    if (f1) { fprintf(f1, "P5 %d %d 255\n", W, H); fwrite(bg_img, FS, 1, f1); fclose(f1); }
                    if (f2) { fprintf(f2, "P5 %d %d 255\n", W, H); fwrite(thr_map, FS, 1, f2); fclose(f2); }
                }
                learning = 0;
                printf("# background from %d frames\n", learn_frames);
                printf("# seq ts_us obj_u obj_v obj_px mode spot_u spot_v spot_status proc_us locked edge_rt_us m e_us "
                       "[k u v px ...] y0 h gain trk tu tv tr flag\n");
            }
        }

        // ---- detection on the band
        double g = 1.0;
        spot_t s = {.u = -1, .v = -1, .status = SPOT_NONE};
        int mode = 0;
        double ou = -1, ov = -1;
        uint32_t opx = 0;
        if (!learning && !unc) {
            g = flicker_gain(img);
            if (fabs(g - 1) > 0.004) {
                uint8_t lut[256];
                for (int v = 0; v < 256; v++) { int q = (int)(v / g + 0.5); lut[v] = q > 255 ? 255 : q; }
                for (int i = band_y0 * W; i < band_y1 * W; i++) img[i] = lut[img[i]];
            }
            spot_find(img + band_y0 * W, W, band_y1 - band_y0, W, minc, &s);
            if (s.status != SPOT_NONE) { s.v += s.v >= 0 ? band_y0 : 0; s.py += band_y0; }
            if (s.status == SPOT_OK && ((band_y0 > 0 && s.v - band_y0 < 4) || (band_y1 < H && band_y1 - 1 - s.v < 4)))
                s.status = SPOT_CUT;
            spot_x = spot_y = -1;
            if (s.status == SPOT_OK) { spot_x = s.u; spot_y = s.v; }
            else if (s.status == SPOT_TOO_BIG) { spot_x = s.px; spot_y = s.py; }
            v2_detect(img);
            det_t sdet = {s.u, s.v, (uint32_t)s.area, 0, 1, s.status == SPOT_CUT};
            det_t *cand = dets;
            int ncand = ndet;
            if (spot_target) { cand = &sdet; ncand = s.status == SPOT_OK || s.status == SPOT_CUT; }

            // ---- target: predict to this frame, pick the blob, update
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
            if (tg.state) {
                double su = tg.ku.P[0][0] + R_MEAS, sv = tg.kv.P[0][0] + R_MEAS, best = 1e18;
                int bi = -1;
                for (int i = 0; i < ncand; i++) {
                    double du = cand[i].u - tg.ku.x[0], dv = cand[i].v - tg.kv.x[0];
                    double gate = 5 + tg.r;
                    double d2 = du * du / su + dv * dv / sv;
                    if ((d2 < 25 || hypot(du, dv) < gate) && d2 < best) { best = d2; bi = i; }
                }
                if (bi >= 0) {
                    det_t *d = &cand[bi];
                    ou = d->u; ov = d->v; opx = d->n;
                    mode = d->kind == 3 ? 3 : 1;
                    // a blob cut by the band edge still says where the object is, with its centroid
                    // pulled inward by up to half its radius: used with that much more error
                    double rv = d->cut ? R_MEAS + tg.r * tg.r / 4 : R_MEAS;
                    kf_update(&tg.ku, d->u, R_MEAS);
                    kf_update(&tg.kv, d->v, rv);
                    if (!d->cut) tg.r = 0.8 * tg.r + 0.2 * sqrt(d->n / M_PI);
                    tg.t_meas = t;
                    tg.v_meas = d->v;
                    tg.state = 1;
                } else tg.state = 2;
                if (tg.state == 2 && t - tg.t_meas > lost_ms * 1e3) tg.state = 0;
            }
            if (!tg.state && !sweep_only) {
                int bi = -1;
                double best = 1e18;
                for (int i = 0; i < ncand; i++) {
                    if (cand[i].cut) continue;
                    double d = !hint_ok ? (double)-cand[i].dk
                             : hint_line ? seg_dist(cand[i].u, cand[i].v, hint_u, hint_v, hint_u2, hint_v2)
                                         : hypot(cand[i].u - hint_u, cand[i].v - hint_v);
                    if (hint_ok && d > (hint_line ? hint_r : 3 * (hint_r > 8 ? hint_r : 8)) + 20) continue;
                    if (d < best) { best = d; bi = i; }
                }
                if (bi >= 0) {
                    det_t *d = &cand[bi];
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
            st_trk += tg.state == 1;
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
            char line[512];
            int len = snprintf(line, sizeof line, "%u %lld %.2f %.2f %u %d %.3f %.3f %d %d %d %lld %d %.2f", seq,
                               (long long)ts, ou, ov, opx, mode, s.u, s.v, s.status, (int)(now_us() - t0),
                               lab.locked, lab.edge_rt_us, lab.m, lab.e_us);
            if (spot_target) {                   // -L: the spot is the only "blob", so follow3d_crop matches it
                int k = s.status == SPOT_OK;
                len += snprintf(line + len, sizeof line - len, " %d", k);
                if (k) len += snprintf(line + len, sizeof line - len, " %.2f %.2f %d", s.u, s.v, s.area);
            } else {                             // the k darkest blobs that the band doesn't cut (always, so the extras have a fixed place)
                int k = 0, idx[KMAX];
                for (int i = 0; i < ndet && k < kmax; i++) if (!dets[i].cut) idx[k++] = i;
                len += snprintf(line + len, sizeof line - len, " %d", k);
                for (int i = 0; i < k; i++)
                    len += snprintf(line + len, sizeof line - len, " %.2f %.2f %u", dets[idx[i]].u, dets[idx[i]].v, dets[idx[i]].n);
            }
            len += snprintf(line + len, sizeof line - len, " %d %d %.4f %d %.2f %.2f %.1f %d\n", band_y0, band_y1 - band_y0, g,
                            tg.state, tg.state ? tg.ku.x[0] : -1.0, tg.state ? tg.kv.x[0] : -1.0, tg.state ? tg.r : 0.0, unc);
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
            printf("# 2 s: %d frames (%d lost), band %.0f rows avg, proc %.0f us avg, target in %.0f%%; %d band writes "
                   "(%.0f us avg, k+1 %d, k+2 %d, k+3 %d, later %d, waited %d, dropped %d, unknown band %d); flicker gain now %.3f",
                   st_frames, st_gap, st_h / st_frames, st_proc / st_frames, 100.0 * st_trk / st_frames, st_writes,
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
            st_frames = st_trk = st_gap = 0;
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
