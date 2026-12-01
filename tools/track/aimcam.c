// Camera side of the single-camera aiming loop: per frame, find a dark object (e.g. an apple)
// and the laser spot, and print both. tools/track/follow.py reads this and moves the galvo.
//
// OV9281 at 640x400 Y8 (2x skipping), raw V4L2 capture via unicam, like track.c.
// Dark object: like track.c, against a background learned over the first second, so the
//   object must be out of view (or moving) at the start. Differences to track.c:
//   - thresholds count above the sensor black level (-b, default 4 = this mode's; 16 at 1280x800):
//     dark if  p < black + ratio * (background - black)
//   - pixels whose background is bright (>= BRIGHT, the laser spot and its glow while the
//     background is learned) are ignored, with a margin of MASK_R px, so the place the laser
//     leaves doesn't look like a dark object.
//   - the blob must be compact and round, at most -M px, and must not touch the frame edge
//     (shape_ok), so a hand or arm reaching in isn't taken for the object. A hand holding
//     the object merges with it into one blob that is rejected: hang the object on a string.
//     Rejected blobs are counted in a "# rejected" comment line every 2 s.
// Laser spot: spot.h, in the same frame. With the exposure needed for the object the spot is
//   saturated; its centroid is still the centre of the saturated disc. Keep exposure x gain at
//   about today's: at gain 48 and 9.6 ms the lamp-lit part of the wall saturates and the spot
//   disappears in it.
// Exposure: 1 ms (125 lines) at gain 154 by default since 2026-12-02 (was 9.6 ms at gain 16, the
//   same brightness): the object is sampled ~4.3 ms later in each frame and a fast ball stays a
//   round blob instead of a streak. Same detection and stereo quality in a side-by-side run.
//
// Frame sync (framesync.h): frames are locked to the 10 Hz reference pulse on GPIO17 (-l), so
//   the cameras of both Pis expose at the same moments (+-10 us). Without a pulse the camera
//   free-runs and the sync fields read 0 -1 -1 nan. -S turns the lock off.
//
// Output on stdout, one line per frame after the background is learned (# lines are comments):
//   seq ts_us obj_u obj_v obj_px mode spot_u spot_v spot_status proc_us locked edge_rt_us m e_us
//   ts_us   V4L2 timestamp (frame start), CLOCK_MONOTONIC us
//   obj_*   centroid and size of the dark object in 640x400 px, -1 -1 0 if none
//   mode    0 = no object, 1 = found near the last position, 2 = found by full-frame search
//   spot_*  laser spot in 640x400 px (-1 -1 if none), status as in spot.h
//   locked, edge_rt_us, m: frame m (0..9 at 100 fps) after the reference edge at CLOCK_REALTIME
//           edge_rt_us; the same physical frame has the same m on both Pis and edge times within
//           a few ms (NTP). e_us = phase error of this frame.
// -u host:port also sends every frame line (and nothing else) as one UDP datagram, e.g. from the
//   Pi 3B to the Pi 4B, where follow.py --peer pairs them with its own frames.
// -t tty  sends every frame line over a serial port as well (the Pis' UART link, GPIO14/15, PL011
//   /dev/ttyAMA0), raw at -B baud (default 3000000), with " *XX" before the newline: XX = XOR of
//   all bytes before " *" in hex, so the receiver (follow3d.py --serial) drops damaged lines.
//
// usage: aimcam [-f fps] [-e exposure_lines (125)] [-g gain (154)] [-r percent] [-m min_px] [-b black]
//               [-d dark_max] [-M max_px] [-R round_min] [-c spot_contrast] [-n frames] [-s bg.pgm] [-w dir]
//               [-l gpio_line] [-S] [-u host:port] [-t tty] [-B baud]
//   -d  the blob must average below this fraction of its thresholds (above black), default
//       0.85; lower rejects more shadows, but the apple under the lamp light is only ~0.8
//   -M  largest blob, px (default 12000; the apple at 0.5 m is ~4000 px at 640x400)
//   -R  smallest roundness, 0..1 (default 0.6, see shape_ok)
//   -k K  also print the K darkest qualifying blobs of every frame (whole-frame search), after
//       e_us: " k u v px ..." in 640x400 px, darkest first (follow3d.py matches them in 3D)
//   -C port  listen for UDP commands on this port: "bg" learns the background again (1 s)
//   -O us  frame sync: start the frames this much later than the sync target (negative = earlier),
//       to cancel a fixed difference between the two cameras that the software can't see
//       (camera/driver latency). Measured with sync_check.py: the Pi 4B's frames started 160 us
//       after the Pi 3B's (2026-12-01), so follow3d.py runs the Pi 4B's aimcam with -O -160.
//   -T  track.c's detector instead: dark if p < ratio * background (default -r 50, -b 0),
//       background whose threshold is below 15 ignored, blob average below 0.7 of its
//       thresholds (-d 0.7), no shape check (size, edge, roundness), centroid = mass of the
//       dark pixels. The bright mask (laser/lamp) stays. -r, -b, -d still override.
//   -V 1|2  with -T: 2 (default) adds the changes described at V2_* below (filled laser mask,
//       size cap, laser rule, dark cores, fast-ball streaks = object mode 3); 1 = as before.
//       -P (replay) prints the blobs of each frame, to compare with tools/track/detect_ref.py.
//   -v  print every candidate blob and its measurements (# lines)
//   -P bg.pgm frame.pgm...  no camera: background from bg.pgm, run the detector on the frames
//   -w dir  save frames for diagnosis as dir/<seq>_<why>.pgm, at most one per 0.3 s and 60
//           in all: why = "bigspot" (spot status 2) or "rejected" (no object, blobs rejected)
//   -W dir  record every frame that differs from the background (see rec_push): dir/<seq>.pgm,
//           dir/bg_<seq>.pgm, dir/index.txt. -D diff,min_px (default 25,300) = what counts as a
//           change, -X MB caps the run (default 2000), -Q frames = RAM queue (default 512, 128 MB)
// build: gcc -O3 -Wall -pthread -o aimcam aimcam.c -lm
#define _GNU_SOURCE              // sync_file_range
#include <errno.h>
#include <pthread.h>
#include <sys/stat.h>
#include <fcntl.h>
#include <getopt.h>
#include <linux/gpio.h>
#include <linux/media-bus-format.h>
#include <netdb.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <linux/v4l2-subdev.h>
#include <linux/videodev2.h>
#include <math.h>
#include <poll.h>
#include <sched.h>
#include <signal.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <termios.h>
#include <time.h>
#include <unistd.h>

// The laser lights up the object from inside when it hits it; that glow is larger than a spot
// on the wall and needs a larger window than spot.h's default.
#define SPOT_WIN 24
#include "spot.h"
#include "framesync.h"

#define W 640
#define H 400
#define FS (W * H)
#define NBUF 4
#define HBLANK 890              // line = (640 + 890) px, as track.c
#define LINE_US (1530 / 192.0)
#define VBLANK_MIN 56
#define CALIB 25                // background samples, one every CALIB_STEP frames
#define CALIB_STEP 4
#define SIG_MIN 8               // background less than this above black: too dark to see a darker object
#define BRIGHT 200              // background at or above this: laser or lamp, ignore
#define MASK_R 8                // ... plus this margin
#define SEARCH_R 60             // tracking window half-size, px

// n, sx.. : the dark pixels. fn, fsx.. : the same blob filled row by row from its leftmost to its
// rightmost pixel, so a ring (the object lit up by the laser from inside) or a disc with a bite
// becomes a solid disc again; shape and centroid use the filled blob.
typedef struct {
    uint32_t n; uint64_t sx, sy, sp, st, sxx, syy; int64_t sxy; int x0, x1, y0, y1;
    double fn, fsx, fsy, fsxx, fsyy, fsxy;
    int touch;                    // -V 2: a pixel within V2_SPOT_R of the laser
} blob_t;

static volatile sig_atomic_t stop;
static void on_sig(int s) { (void)s; stop = 1; }

static uint64_t now_us(void) {
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return t.tv_sec * 1000000ull + t.tv_nsec / 1000;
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

// Raw serial port for the frame lines, written non-blocking (a full buffer drops the line).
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

static uint8_t thr_map[FS];
static uint8_t thr2_map[FS], thr3_map[FS];        // -V 2: dark cores, streaks (make_thresholds)
static const uint8_t *cur_thr = thr_map;          // threshold map of the pass being run (fill, find)
static uint32_t bg_sum[FS];
// -T -V 2 (default with -T): track.c's rule plus five changes, worked out on recorded frames
// (docs/detection-dev.md; tools/track/detect_ref.py is the same in Python):
//  - fill: the background under the bright mask (the laser where the galvo was parked while the
//    background was learned) is the mean of the unmasked background within V2_FILL_R, instead
//    of being switched off: the ball passing there was invisible.
//  - size cap: blobs over V2_NMAX px (hand, arm, the ball merged with a shadow) are rejected.
//  - laser: a blob with a pixel within V2_SPOT_R of the laser needs only V2_SPOT_NMIN px (the
//    spot and its glow cover part of the ball). Laser = the spot, or its brightest point when
//    the spot finder calls it too big.
//  - cores: a second pass at V2_CORE_RATIO % of the background finds the very dark ball where
//    at 50 % it is joined to a soft shadow; added where pass 1 has nothing within V2_MERGE_R.
//  - streaks: only when passes 1 and 2 find nothing, a third pass at V2_STREAK_RATIO % looks for
//    a fast ball smeared over its path during the exposure (a capsule ~30 % darker than the
//    wall): elongated, one ball wide, filling its rectangle. Reported with mode 3.
// -V 1 is track.c's rule exactly as before.
static int det_v = 2;
#define V2_FILL_R 20
#define V2_NMAX 3000
#define V2_SPOT_R 30
#define V2_SPOT_NMIN 150
#define V2_CORE_RATIO 35
#define V2_CORE_THR_MIN 10
#define V2_CORE_NMIN 150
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
static double spot_x = -1, spot_y = -1;           // laser in this frame (-V 2), -1 = none
static uint16_t stamp[FS], cur;
static int32_t stack[FS];
static int nmin = 300, nmax_px = 12000, black = 4;
static float dark_max = 0.85f, round_min = 0.6f;
static int tc_mode;                               // -T: track.c's detector (see make_thresholds, find)
#define TC_THR_MIN 15                             // track.c: threshold below this = too dark, ignored
// -k K: also report the K darkest qualifying blobs of the frame (for stereo matching on the Pi 4B)
#define KMAX 8
static int kmax = 1, ntop;
static blob_t top[KMAX];                          // sorted by darkness, darkest first

static int64_t darkness(const blob_t *b) { return (int64_t)b->st - (int64_t)b->sp; }

static void top_insert(const blob_t *b) {
    int64_t d = darkness(b);
    int i;
    if (ntop < kmax) i = ntop++;
    else if (darkness(&top[kmax - 1]) >= d) return;
    else i = kmax - 1;
    while (i > 0 && darkness(&top[i - 1]) < d) { top[i] = top[i - 1]; i--; }
    top[i] = *b;
}
static uint32_t rej_size, rej_edge, rej_round;   // rejected blobs (>= min px) since the last report
static int verbose;                               // -v: print every candidate blob
static int16_t rmin[H], rmax[H];                  // per-row extent of the blob being filled
static uint32_t rstamp[H], blob_id;

static double sq_sum(double a, double b) {        // sum of x^2 for x = a..b
    return (b * (b + 1) * (2 * b + 1) - (a - 1) * a * (2 * a - 1)) / 6;
}

static blob_t fill(const uint8_t *p, int i) {
    blob_t b = {.x0 = W, .y0 = H, .x1 = -1, .y1 = -1};
    int sp = 0;
    blob_id++;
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
        if (rstamp[y] != blob_id) { rstamp[y] = blob_id; rmin[y] = rmax[y] = x; }
        else if (x < rmin[y]) rmin[y] = x;
        else if (x > rmax[y]) rmax[y] = x;
#define PUSH(k) if (stamp[k] != cur && p[k] < cur_thr[k]) { stamp[k] = cur; stack[sp++] = k; }
        if (x > 0) PUSH(j - 1)
        if (x < W - 1) PUSH(j + 1)
        if (y > 0) PUSH(j - W)
        if (y < H - 1) PUSH(j + W)
    }
    for (int y = b.y0; y <= b.y1; y++) {
        if (rstamp[y] != blob_id) continue;
        double a = rmin[y], e = rmax[y], c = e - a + 1, sx = (a + e) * c / 2;
        b.fn += c; b.fsx += sx; b.fsy += y * c;
        b.fsxx += sq_sum(a, e); b.fsyy += (double)y * y * c; b.fsxy += y * sx;
    }
    return b;
}

// The object must be a compact round blob of limited size that doesn't touch the frame edge.
// That rejects a hand and arm (it reaches in from the edge, is big and elongated) and also the
// apple while a hand holds it, since then both are one blob: hang the object on a string.
// Roundness = area / area of the ellipse with the same second moments (1 for a disc or ellipse
// filled solid, lower for elongated, ragged or hollow shapes): area / (4 pi sqrt(det cov)).
static int shape_ok(const blob_t *b) {
    if (b->fn > nmax_px) { rej_size++; return 0; }
    if (b->x0 == 0 || b->y0 == 0 || b->x1 == W - 1 || b->y1 == H - 1) { rej_edge++; return 0; }
    double n = b->fn, mx = b->fsx / n, my = b->fsy / n;
    double cxx = b->fsxx / n - mx * mx, cyy = b->fsyy / n - my * my, cxy = b->fsxy / n - mx * my;
    double det = cxx * cyy - cxy * cxy;
    double round = det > 0 ? n / (4 * M_PI * sqrt(det)) : 0;
    double h = sqrt((cxx - cyy) * (cxx - cyy) / 4 + cxy * cxy);       // principal axes
    double l1 = (cxx + cyy) / 2 + h, l2 = (cxx + cyy) / 2 - h;
    double elong = l2 > 0 ? sqrt(l1 / l2) : 99;
    if (verbose)
        printf("#   blob at %.0f,%.0f: %u dark px, %.0f filled, round %.2f, elong %.2f\n", mx, my, b->n, n, round, elong);
    if (round < round_min || elong > 2.5) { rej_round++; return 0; }
    return 1;
}

static int find(const uint8_t *p, int x0, int y0, int x1, int y1, blob_t *best) {
    int found = 0;
    x0 = x0 < 0 ? 0 : x0; y0 = y0 < 0 ? 0 : y0;
    x1 = x1 > W ? W : x1; y1 = y1 > H ? H : y1;
    for (int y = y0; y < y1; y++)
        for (int xs = x0; xs < x1; xs += 32) {
            int xe = xs + 32 < x1 ? xs + 32 : x1;
            const uint8_t *pr = p + y * W, *tr = thr_map + y * W;
            uint8_t any = 0;
            for (int x = xs; x < xe; x++) any |= pr[x] < tr[x];
            if (!any) continue;
            for (int i = y * W + xs; i < y * W + xe; i++) {
                if (p[i] >= thr_map[i] || stamp[i] == cur) continue;
                blob_t b = fill(p, i);
                // darkness above black: sum(p - black) vs sum(thr - black)
                float dark = (float)b.sp - (float)b.n * black, lim = ((float)b.st - (float)b.n * black) * dark_max;
                if (verbose && b.n >= (uint32_t)nmin)
                    printf("#   candidate %u px, bbox x %d-%d y %d-%d, darkness %.2f of threshold (max %.2f)\n",
                           b.n, b.x0, b.x1, b.y0, b.y1, dark / (lim / dark_max), dark_max);
                if (b.n < (uint32_t)nmin || dark >= lim) continue;
                if (!tc_mode && !shape_ok(&b)) continue;   // track.c has no shape check
                if (!found || b.st - b.sp > best->st - best->sp) { *best = b; found = 1; }
                if (kmax > 1) top_insert(&b);
            }
        }
    return found;
}

static float blob_u(const blob_t *b) { return tc_mode ? (float)b->sx / b->n : b->fsx / b->fn; }
static float blob_v(const blob_t *b) { return tc_mode ? (float)b->sy / b->n : b->fsy / b->fn; }

static int have;                 // track(): an object was found in the last frame

// -V 2 detections of one frame, darkest first: (u, v, px, darkness, pass 1/2/3)
typedef struct { double u, v; uint32_t n; int64_t dk; int kind; } det_t;
#define NDET 256
static det_t dets[NDET];
static int ndet;

static void det_add(double u, double v, uint32_t n, int64_t dk, int kind) {
    if (ndet < NDET) dets[ndet++] = (det_t){u, v, n, dk, kind};
}

// One whole-frame pass over the threshold map `map`: blobs of at least nmin px (spot_nmin if
// they touch the laser), at most nmax, averaging below dark_max of their thresholds.
static void v2_pass(const uint8_t *p, const uint8_t *map, int nmin_, int spot_nmin, int kind, int merge) {
    int first = ndet;
    cur_thr = map;
    if (++cur == 0) { memset(stamp, 0, sizeof stamp); cur = 1; }
    for (int y = 0; y < H; y++)
        for (int xs = 0; xs < W; xs += 32) {
            const uint8_t *pr = p + y * W, *tr = map + y * W;
            uint8_t any = 0;
            for (int x = xs; x < xs + 32; x++) any |= pr[x] < tr[x];
            if (!any) continue;
            for (int i = y * W + xs; i < y * W + xs + 32; i++) {
                if (p[i] >= map[i] || stamp[i] == cur) continue;
                blob_t b = fill(p, i);
                uint32_t need = (uint32_t)(b.touch ? spot_nmin : nmin_);
                if (b.n < need || b.n > V2_NMAX) continue;
                if ((double)b.sp >= (double)b.st * (double)dark_max) continue;
                double u = (double)b.sx / b.n, v = (double)b.sy / b.n;
                if (merge) {                 // pass 2: only where pass 1 found nothing
                    int near = 0;
                    for (int k = 0; k < first && !near; k++)
                        if (dets[k].kind == 1) {
                            double du = u - dets[k].u, dv = v - dets[k].v;
                            near = du * du + dv * dv <= (double)V2_MERGE_R * V2_MERGE_R;
                        }
                    if (near) continue;
                }
                det_add(u, v, b.n, darkness(&b), kind);
            }
        }
    cur_thr = thr_map;
}

// Pass 3: a fast ball smeared over its path. Pixels below thr3_map; a blob must be elongated,
// one ball wide, not longer than V2_STREAK_LMAX, fill the rectangle with its second moments
// (side = sqrt(12 * variance)) and average V2_STREAK_CONTRAST grey levels below its thresholds.
static void v2_streaks(const uint8_t *p) {
    cur_thr = thr3_map;
    double sx_ = spot_x;
    spot_x = -1;                         // no laser rule here
    if (++cur == 0) { memset(stamp, 0, sizeof stamp); cur = 1; }
    for (int y = 0; y < H; y++)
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
                det_add(mx, my, b.n, darkness(&b), 3);
            }
        }
    spot_x = sx_;
    cur_thr = thr_map;
}

static void v2_detect(const uint8_t *p) {
    ndet = 0;
    v2_pass(p, thr_map, nmin, V2_SPOT_NMIN, 1, 0);
    v2_pass(p, thr2_map, V2_CORE_NMIN, V2_CORE_SPOT_NMIN, 2, 1);
    if (!ndet) v2_streaks(p);
    for (int i = 1; i < ndet; i++) {     // darkest first, stable
        det_t d = dets[i];
        int j = i;
        while (j > 0 && dets[j - 1].dk < d.dk) { dets[j] = dets[j - 1]; j--; }
        dets[j] = d;
    }
}

static int track(const uint8_t *p, float *cx, float *cy, uint32_t *n) {
    static float lx, ly;
    blob_t b = {0};
    int mode = 0;
    if (tc_mode && det_v >= 2) {
        v2_detect(p);
        ntop = 0;
        if (!ndet) { have = 0; *cx = *cy = -1; *n = 0; return 0; }
        *cx = dets[0].u; *cy = dets[0].v; *n = dets[0].n;
        have = 1;
        return dets[0].kind == 3 ? 3 : 2;
    }
    if (++cur == 0) { memset(stamp, 0, sizeof stamp); cur = 1; }
    ntop = 0;
    if (have && kmax == 1) {           // -k > 1: always the whole frame, so every candidate is seen
        int px = lroundf(lx), py = lroundf(ly);
        if (find(p, px - SEARCH_R, py - SEARCH_R, px + SEARCH_R + 1, py + SEARCH_R + 1, &b)) mode = 1;
    }
    if (!mode && find(p, 0, 0, W, H, &b)) mode = 2;
    if (!mode) { have = 0; *cx = *cy = -1; *n = 0; return 0; }
    *cx = blob_u(&b); *cy = blob_v(&b);      // track.c (-T): mass of the dark pixels; else the filled blob
    *n = b.n;
    lx = *cx; ly = *cy; have = 1;
    return mode;
}

// -W dir: record every frame that differs from the background, for working on the detector.
// A pixel has changed if it is more than rec_diff grey levels from its background; pixels near a
// bright background (laser, lamp: the detector's own mask), at or above BRIGHT now (the laser
// spot), or within REC_SPOT_R of the spot found in this frame (its glow) don't count. A frame with
// at least rec_minpx changed pixels is copied into a RAM queue and written as dir/<seq>.pgm by a
// writer thread, so the frame loop never waits for the SD card; with the queue full the frame is
// dropped (counted). dir/index.txt: one line per frame, "file changed_px background_file" and
// then aimcam's frame line for it. Every learned background is written as dir/bg_<seq>.pgm (the
// mean the thresholds come from), so  aimcam -T -P dir/bg_X.pgm dir/*.pgm  replays the detector.
#define REC_SPOT_R 36
static uint8_t bg_img[FS], rec_lo[FS], rec_hi[FS];
static uint8_t near_map[FS];                      // within MASK_R of a bright background pixel
static int rec_diff = 25, rec_minpx = 300;

typedef struct { int kind; uint32_t seq; int px; char line[400]; uint8_t *img; } rec_t;   // kind 1 = background
static rec_t *rq;
static int rq_n = 512, rq_head, rq_tail, rq_count, rq_stop;
static pthread_mutex_t rq_mu = PTHREAD_MUTEX_INITIALIZER;
static pthread_cond_t rq_cv = PTHREAD_COND_INITIALIZER;
static const char *rec_dir;
static FILE *rec_index;
static uint64_t rec_max = 2000ull << 20;          // bytes per run (-X MB)
static uint32_t rec_saved, rec_dropped, rec_capped;

static int changed_px(const uint8_t *p, float su, float sv) {
    int n = 0, sx0 = W, sx1 = W, sy0 = -1, sy1 = -1;
    if (su >= 0) {
        sx0 = (int)su - REC_SPOT_R; sx1 = (int)su + REC_SPOT_R + 1; sy0 = (int)sv - REC_SPOT_R; sy1 = (int)sv + REC_SPOT_R;
        if (sx0 < 0) sx0 = 0;
        if (sx1 > W) sx1 = W;
    }
    for (int y = 0; y < H; y++) {
        const uint8_t *r = p + y * W, *lo = rec_lo + y * W, *hi = rec_hi + y * W;
        int a = W, b = W;                          // skip [a, b) in rows near the spot
        if (y >= sy0 && y <= sy1) { a = sx0; b = sx1; }
        for (int x = 0; x < a; x++) n += (r[x] < lo[x]) | ((r[x] > hi[x]) & (r[x] < BRIGHT));
        for (int x = b; x < W; x++) n += (r[x] < lo[x]) | ((r[x] > hi[x]) & (r[x] < BRIGHT));
    }
    return n;
}

// Queue a frame (kind 0) or a background (kind 1). Never blocks on the disk.
static void rec_push(int kind, uint32_t seq, int px, const uint8_t *img, const char *line) {
    pthread_mutex_lock(&rq_mu);
    if (rq_count == rq_n) { rec_dropped++; pthread_mutex_unlock(&rq_mu); return; }
    if (kind == 0 && (uint64_t)(rec_saved + rq_count + 1) * FS > rec_max) { rec_capped++; pthread_mutex_unlock(&rq_mu); return; }
    rec_t *r = &rq[rq_head];
    pthread_mutex_unlock(&rq_mu);              // the slot is ours until rq_count says so
    r->kind = kind; r->seq = seq; r->px = px;
    memcpy(r->img, img, FS);
    snprintf(r->line, sizeof r->line, "%s", line ? line : "");
    size_t l = strlen(r->line);
    if (l && r->line[l - 1] == '\n') r->line[l - 1] = 0;
    pthread_mutex_lock(&rq_mu);
    rq_head = (rq_head + 1) % rq_n;
    rq_count++;
    pthread_cond_signal(&rq_cv);
    pthread_mutex_unlock(&rq_mu);
}

static void *rec_writer(void *arg) {
    (void)arg;
    char bgname[32] = "-";
    for (;;) {
        pthread_mutex_lock(&rq_mu);
        while (!rq_count && !rq_stop) pthread_cond_wait(&rq_cv, &rq_mu);
        if (!rq_count) { pthread_mutex_unlock(&rq_mu); break; }
        rec_t *r = &rq[rq_tail];
        pthread_mutex_unlock(&rq_mu);
        char name[32], path[600];
        snprintf(name, sizeof name, r->kind ? "bg_%06u.pgm" : "%06u.pgm", r->seq);
        snprintf(path, sizeof path, "%s/%s", rec_dir, name);
        FILE *f = fopen(path, "wb");
        if (f) {
            fprintf(f, "P5 %d %d 255\n", W, H);
            fwrite(r->img, FS, 1, f);
            fflush(f);
            // Write the data out now and drop it from the page cache, so unwritten pages never pile
            // up (the SD takes 11 MB/s on the Pi 3B; with a full cache the kernel throttles every
            // writer). sync_file_range, not fdatasync: no journal commit per file, which made
            // the writer crawl (5 frames/s) and blocked other writers on the card.
            sync_file_range(fileno(f), 0, 0, SYNC_FILE_RANGE_WAIT_BEFORE | SYNC_FILE_RANGE_WRITE |
                                             SYNC_FILE_RANGE_WAIT_AFTER);
            posix_fadvise(fileno(f), 0, 0, POSIX_FADV_DONTNEED);
            fclose(f);
        }
        if (r->kind) snprintf(bgname, sizeof bgname, "%s", name);
        else if (rec_index) { fprintf(rec_index, "%s %d %s %s\n", name, r->px, bgname, r->line); fflush(rec_index); }
        pthread_mutex_lock(&rq_mu);
        rq_tail = (rq_tail + 1) % rq_n;
        rq_count--;
        if (!r->kind) rec_saved++;
        pthread_mutex_unlock(&rq_mu);
    }
    return NULL;
}

static void make_thresholds(int ratio) {
    static uint8_t bright[FS], rowmax[FS];
    int blind = 0, masked = 0;
    for (int i = 0; i < FS; i++) bright[i] = bg_sum[i] / CALIB >= BRIGHT;
    // "a bright pixel within MASK_R in x and y" as a row pass and a column pass (the square
    // neighbourhood took ~0.45 s on the Pi 3B, during which ~45 frames were lost)
    for (int y = 0; y < H; y++)
        for (int x = 0; x < W; x++) {
            uint8_t m = 0;
            for (int xx = x - MASK_R; xx <= x + MASK_R && !m; xx++)
                if (xx >= 0 && xx < W) m = bright[y * W + xx];
            rowmax[y * W + x] = m;
        }
    for (int y = 0; y < H; y++)
        for (int x = 0; x < W; x++) {
            int i = y * W + x, bg = bg_sum[i] / CALIB, sig = bg - black, near = 0;
            for (int yy = y - MASK_R; yy <= y + MASK_R && !near; yy++)
                if (yy >= 0 && yy < H) near = rowmax[yy * W + x];
            near_map[i] = near;
            bg_img[i] = bg;                                  // -W: background image and change limits
            rec_lo[i] = near ? 0 : bg > rec_diff ? bg - rec_diff : 0;
            rec_hi[i] = near ? 255 : bg + rec_diff < 255 ? bg + rec_diff : 255;
            if (near) { thr_map[i] = 0; masked++; continue; }
            if (tc_mode) {                                   // track.c: percent of the plain mean
                int t = bg * ratio / 100;
                if (t < TC_THR_MIN) { thr_map[i] = 0; blind++; continue; }
                thr_map[i] = t;
                continue;
            }
            if (sig < SIG_MIN) { thr_map[i] = 0; blind++; continue; }
            thr_map[i] = black + sig * ratio / 100;
        }
    if (tc_mode && det_v >= 2) {          // -V 2: fill the bright mask, three threshold maps
        static int64_t s_bg[(H + 1) * (W + 1)], s_n[(H + 1) * (W + 1)];
        const int SW = W + 1;
        for (int i = 0; i < SW; i++) s_bg[i] = s_n[i] = 0;
        for (int y = 0; y < H; y++) {    // integral images of the unmasked background and its count
            int64_t rb = 0, rn = 0;
            s_bg[(y + 1) * SW] = s_n[(y + 1) * SW] = 0;
            for (int x = 0; x < W; x++) {
                int i = y * W + x, valid = !near_map[i];
                rb += valid ? (int64_t)(bg_sum[i] / CALIB) : 0;
                rn += valid;
                s_bg[(y + 1) * SW + x + 1] = s_bg[y * SW + x + 1] + rb;
                s_n[(y + 1) * SW + x + 1] = s_n[y * SW + x + 1] + rn;
            }
        }
        blind = 0;
        int filled = 0;
        for (int y = 0; y < H; y++)
            for (int x = 0; x < W; x++) {
                int i = y * W + x, bg = bg_sum[i] / CALIB, off = 0;
                if (near_map[i]) {
                    int y0 = y - V2_FILL_R < 0 ? 0 : y - V2_FILL_R, y1 = y + V2_FILL_R + 1 > H ? H : y + V2_FILL_R + 1;
                    int x0 = x - V2_FILL_R < 0 ? 0 : x - V2_FILL_R, x1 = x + V2_FILL_R + 1 > W ? W : x + V2_FILL_R + 1;
                    int64_t n = s_n[y1 * SW + x1] - s_n[y0 * SW + x1] - s_n[y1 * SW + x0] + s_n[y0 * SW + x0];
                    int64_t t = s_bg[y1 * SW + x1] - s_bg[y0 * SW + x1] - s_bg[y1 * SW + x0] + s_bg[y0 * SW + x0];
                    if (n > 0) { bg = (int)((t + n / 2) / n); filled++; }
                    else off = 1;
                }
                int t1 = bg * ratio / 100, t2 = bg * V2_CORE_RATIO / 100;
                thr_map[i] = off || t1 < TC_THR_MIN ? 0 : t1;
                thr2_map[i] = off || t2 < V2_CORE_THR_MIN ? 0 : t2;
                thr3_map[i] = thr_map[i] ? bg * V2_STREAK_RATIO / 100 : 0;
                blind += !thr_map[i];
            }
        printf("# background learned: %d px (%.1f%%) too dark, %d px under the laser filled from the wall around "
               "them (-V 2)\n", blind, 100.0 * blind / FS, filled);
        return;
    }
    printf("# background learned: %d px (%.1f%%) too dark, %d px masked as bright (laser/lamp)\n",
           blind, 100.0 * blind / FS, masked);
}

// " k u v px u v px ..." of the current frame's blobs (darkest first, at most kmax), 640x400 px
static int blobs_str(char *s, int size) {
    int len = 0;
    if (tc_mode && det_v >= 2) {
        int k = ndet < kmax ? ndet : kmax;
        len += snprintf(s + len, size - len, " %d", k);
        for (int i = 0; i < k; i++) len += snprintf(s + len, size - len, " %.2f %.2f %u", dets[i].u, dets[i].v, dets[i].n);
        return len;
    }
    len += snprintf(s + len, size - len, " %d", ntop);
    for (int i = 0; i < ntop; i++)
        len += snprintf(s + len, size - len, " %.2f %.2f %u", blob_u(&top[i]), blob_v(&top[i]), top[i].n);
    return len;
}

// The laser position the -V 2 rule uses: the spot, or its brightest point when it is too big.
static void set_spot(const spot_t *s) {
    spot_x = spot_y = -1;
    if (!tc_mode || det_v < 2) return;
    if (s->status == SPOT_OK) { spot_x = s->u; spot_y = s->v; }
    else if (s->status == SPOT_TOO_BIG) { spot_x = s->px; spot_y = s->py; }
}

static int load_pgm(const char *path, uint8_t *dst) {
    FILE *f = fopen(path, "rb");
    int w, h, mx;
    if (!f || fscanf(f, "P5 %d %d %d", &w, &h, &mx) != 3 || fgetc(f) < 0 || w != W || h != H ||
        fread(dst, FS, 1, f) != 1) {
        fprintf(stderr, "%s: not a %dx%d PGM\n", path, W, H);
        if (f) fclose(f);
        return -1;
    }
    fclose(f);
    return 0;
}

// -P: learn the background from one saved frame (a bg_*.pgm of a -W recording), then run the
// detector on saved frames, each on its own (no tracking window). One line per frame:
//   <file> mode <m> obj <u> <v> <px> spot <u> <v> <status> blobs <k> <u> <v> <px> ...
// (blobs as on the frame line; -k sets how many).
static int replay(const char *bgpath, char **frames, int nf, int ratio, int minc) {
    static uint8_t img[FS];
    if (load_pgm(bgpath, img) < 0) return 1;
    for (int i = 0; i < FS; i++) bg_sum[i] = img[i] * CALIB;
    make_thresholds(ratio);
    for (int k = 0; k < nf; k++) {
        if (load_pgm(frames[k], img) < 0) continue;
        rej_size = rej_edge = rej_round = 0;
        spot_t s;
        spot_find(img, W, H, W, minc, &s);
        set_spot(&s);
        have = 0;
        float cx, cy;
        uint32_t npx;
        int mode = track(img, &cx, &cy, &npx);
        char bl[400];
        blobs_str(bl, sizeof bl);
        printf("%s mode %d obj %.2f %.2f %u spot %.3f %.3f %d blobs%s\n", frames[k], mode, cx, cy, npx, s.u, s.v,
               s.status, bl);
    }
    return 0;
}

int main(int argc, char **argv) {
    double fps = 100;
    int expo = 125, gain = 154, ratio = 65, minc = 40, nmax = 0, o;
    const char *save = NULL, *wdir = NULL, *replay_bg = NULL, *peer = NULL, *tty = NULL;
    int baud = 3000000;
    int nsaved = 0, gline = 17, use_sync = 1;
    uint64_t t_saved = 0;
    int set_r = 0, set_b = 0, set_d = 0, ctrl_port = 0;
    double sync_off_us = 0;
    while ((o = getopt(argc, argv, "f:e:g:r:m:b:d:M:R:c:n:s:w:P:vl:Su:Tk:C:t:B:O:W:D:X:Q:V:")) != -1) switch (o) {
        case 'V': det_v = atoi(optarg); break;
        case 't': tty = optarg; break;
        case 'B': baud = atoi(optarg); break;
        case 'C': ctrl_port = atoi(optarg); break;
        case 'O': sync_off_us = atof(optarg); break;
        case 'W': rec_dir = optarg; break;
        case 'D': if (sscanf(optarg, "%d,%d", &rec_diff, &rec_minpx) < 1) rec_diff = 25; break;
        case 'X': rec_max = (uint64_t)atoll(optarg) << 20; break;
        case 'Q': rq_n = atoi(optarg) < 4 ? 4 : atoi(optarg); break;
        case 'T': tc_mode = 1; break;
        case 'k': kmax = atoi(optarg); if (kmax < 1) kmax = 1; if (kmax > KMAX) kmax = KMAX; break;
        case 'l': gline = atoi(optarg); break;
        case 'S': use_sync = 0; break;
        case 'u': peer = optarg; break;
        case 'P': replay_bg = optarg; break;
        case 'v': verbose = 1; break;
        case 'w': wdir = optarg; break;
        case 'M': nmax_px = atoi(optarg); break;
        case 'R': round_min = atof(optarg); break;
        case 'f': fps = atof(optarg); break;
        case 'e': expo = atoi(optarg); break;
        case 'g': gain = atoi(optarg); break;
        case 'r': ratio = atoi(optarg); set_r = 1; break;
        case 'm': nmin = atoi(optarg); break;
        case 'b': black = atoi(optarg); set_b = 1; break;
        case 'd': dark_max = atof(optarg); set_d = 1; break;
        case 'c': minc = atoi(optarg); break;
        case 'n': nmax = atoi(optarg); break;
        case 's': save = optarg; break;
        default:
            fprintf(stderr, "usage: %s [-f fps] [-e exposure_lines] [-g gain] [-r percent] [-m min_px] "
                            "[-b black] [-d dark_max] [-M max_px] [-R round_min] [-c spot_contrast] [-n frames] [-s bg.pgm] [-w dir] [-l gpio_line] [-S] [-u host:port] [-t tty] [-B baud] [-O sync_offset_us] [-T] [-k K] [-C port] [-W dir] [-D diff,min_px] [-X MB] [-Q frames] [-V 1|2]\n", argv[0]);
            return 1;
    }
    if (tc_mode) {                     // track.c's defaults, unless given explicitly
        if (!set_r) ratio = 50;
        if (!set_b) black = 0;
        if (!set_d) dark_max = 0.7f;
    }
    if (replay_bg) return replay(replay_bg, argv + optind, argc - optind, ratio, minc);
    int vblank = (int)lround(1e6 / fps / LINE_US - 0.95) - H;
    if (vblank < VBLANK_MIN) { fprintf(stderr, "fps too high\n"); return 1; }
    int vts = H + vblank;
    int slack = use_sync ? FS_SLACK : 0;        // lines the sync loop may shorten a frame by
    if (expo < 0) expo = vts - 30 - slack;
    if (expo < 1 || expo > vts - 30 - slack) {
        fprintf(stderr, "exposure must be 1..%d lines at this fps\n", vts - 30 - slack); return 1;
    }

    // Frame sync: reference edges on gpiochip0, pulled down so a missing wire reads as no pulse.
    fsync_t fsy = {0};
    int gfd = -1;
    if (use_sync) {
        int vb_min = expo + 30 - H < VBLANK_MIN ? VBLANK_MIN : expo + 30 - H;
        if (fs_init(&fsy, fps, 10, H, vblank, vb_min) < 0) { fprintf(stderr, "fps must be a multiple of 10 for the sync (or -S)\n"); return 1; }
        fsy.off += sync_off_us * 1e3;           // -O: shifted target (ns)
        int cfd = open("/dev/gpiochip0", O_RDWR);
        struct gpio_v2_line_request req = {.num_lines = 1, .event_buffer_size = 64};
        req.offsets[0] = gline;
        snprintf(req.consumer, sizeof req.consumer, "aimcam");
        req.config.flags = GPIO_V2_LINE_FLAG_INPUT | GPIO_V2_LINE_FLAG_EDGE_RISING | GPIO_V2_LINE_FLAG_BIAS_PULL_DOWN;
        if (cfd >= 0 && ioctl(cfd, GPIO_V2_GET_LINE_IOCTL, &req) == 0) gfd = req.fd;
        else { perror("gpio line for the frame sync (running unsynced)"); use_sync = 0; }
    }

    // Peer: send every frame line as a UDP datagram.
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

    pthread_t rec_thread;
    if (rec_dir) {                       // -W: queue + writer thread
        if (mkdir(rec_dir, 0755) < 0 && errno != EEXIST) die(rec_dir);
        rq = calloc(rq_n, sizeof *rq);
        if (!rq) die("record queue");
        for (int i = 0; i < rq_n; i++)
            if (!(rq[i].img = malloc(FS))) die("record queue");
            else memset(rq[i].img, 0, FS);   // touch it now: no page faults in the frame loop
        char ip[600];
        snprintf(ip, sizeof ip, "%s/index.txt", rec_dir);
        if (!(rec_index = fopen(ip, "a"))) die(ip);
        fprintf(rec_index, "# file changed_px background seq ts_us obj_u obj_v obj_px mode spot_u spot_v spot_status "
                           "proc_us locked edge_rt_us m e_us [k u v px ...]\n");
        if (pthread_create(&rec_thread, NULL, rec_writer, NULL) != 0) die("record thread");
    }

    // Control: -C port listens for UDP commands; "bg" learns the background again (follow3d.py
    // sends it to both cameras after the galvo zero, with the laser parked and the scene empty).
    int cfd_ctrl = -1;
    if (ctrl_port > 0) {
        struct sockaddr_in ca = {.sin_family = AF_INET, .sin_port = htons(ctrl_port), .sin_addr.s_addr = htonl(INADDR_ANY)};
        if ((cfd_ctrl = socket(AF_INET, SOCK_DGRAM | SOCK_NONBLOCK, 0)) < 0 || bind(cfd_ctrl, (struct sockaddr *)&ca, sizeof ca) < 0)
            die("control port (-C)");
    }

    if (mlockall(MCL_CURRENT | MCL_FUTURE) < 0) perror("mlockall (sudo for real-time)");
    struct sched_param sp = {.sched_priority = 50};
    if (sched_setscheduler(0, SCHED_FIFO, &sp) < 0) { /* fine without sudo, just less precise */ }

    int sd = open("/dev/v4l-subdev0", O_RDWR), fd = open("/dev/video0", O_RDWR);
    if (sd < 0 || fd < 0) die("open camera");
    struct v4l2_subdev_format sf = {.which = V4L2_SUBDEV_FORMAT_ACTIVE, .pad = 0};
    sf.format = (struct v4l2_mbus_framefmt){.width = W, .height = H, .code = MEDIA_BUS_FMT_Y8_1X8, .field = V4L2_FIELD_NONE};
    if (ioctl(sd, VIDIOC_SUBDEV_S_FMT, &sf) < 0) die("subdev format");
    struct v4l2_format f = {.type = V4L2_BUF_TYPE_VIDEO_CAPTURE};
    f.fmt.pix = (struct v4l2_pix_format){.width = W, .height = H, .pixelformat = V4L2_PIX_FMT_GREY, .field = V4L2_FIELD_NONE};
    if (ioctl(fd, VIDIOC_S_FMT, &f) < 0) die("video format");
    int bpl = f.fmt.pix.bytesperline;
    set_ctrl(sd, V4L2_CID_HBLANK, HBLANK, "hblank");
    set_ctrl(sd, V4L2_CID_VBLANK, vblank, "vblank");
    set_ctrl(sd, V4L2_CID_EXPOSURE, expo, "exposure");
    set_ctrl(sd, V4L2_CID_ANALOGUE_GAIN, gain, "gain");
    // Orientation as libcamera (rpicam-*) leaves it, which is what the stereo/galvo calibration was
    // recorded with. The driver's default after a boot is flip = 1/1, i.e. the image turned 180 deg;
    // the flips then stay wherever the last program put them, so set them every time.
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
    int type = rb.type;
    if (ioctl(fd, VIDIOC_STREAMON, &type) < 0) die("streamon");
    printf("# 640x400 @ %.2f fps, exposure %d lines (%.2f ms), gain %d, dark below black %d + %d%% of background, "
           "min %d px\n", 1e6 / ((vts + 0.95) * LINE_US), expo, expo * LINE_US / 1000, gain, black, ratio, nmin);
    printf("# learning the background for %.1f s: keep the object out of view\n", CALIB * CALIB_STEP / fps);
    printf("# detector: %s\n", !tc_mode ? "aimcam (shape checks)"
                                 : det_v >= 2 ? "track.c (-T) -V 2: + filled laser mask, size cap, laser rule, dark cores, streaks"
                                              : "track.c (-T) -V 1: no shape check, dark-pixel centroid");
    printf("# frame sync: %s", use_sync ? "locking to the pulse on GPIO line" : "off (free-running)");
    if (use_sync && sync_off_us != 0) printf(", target shifted %+.0f us (-O)", sync_off_us);
    printf("\n");
    if (peer) printf("# sending frame lines to %s (UDP)\n", peer);
    if (tty) printf("# sending frame lines over %s at %d baud\n", tty, baud);
    if (rec_dir) printf("# recording frames with >= %d px changed by > %d from the background to %s "
                        "(queue %d frames, cap %llu MB)\n", rec_minpx, rec_diff, rec_dir, rq_n,
                        (unsigned long long)(rec_max >> 20));
    if (cfd_ctrl >= 0) printf("# listening for commands on UDP port %d (\"bg\" = learn the background again)\n", ctrl_port);
    fflush(stdout);

    static uint8_t img[FS];
    int calib = CALIB * CALIB_STEP, n = 0, last_locked = -1;
    while (!stop && (nmax == 0 || n < nmax)) {
        struct pollfd pf[3] = {{.fd = fd, .events = POLLIN}, {.fd = gfd, .events = POLLIN}, {.fd = cfd_ctrl, .events = POLLIN}};
        int pr = poll(pf, 3, 1000);
        if (pr < 0 && errno == EINTR) continue;
        if (pr <= 0) { fprintf(stderr, "no frame for 1 s, stream hung\n"); break; }
        if (gfd >= 0 && (pf[1].revents & POLLIN)) {    // edges first, so a frame next to an edge sees it
            struct gpio_v2_line_event ev[16];
            ssize_t r = read(gfd, ev, sizeof ev);
            for (int i = 0; r > 0 && i < (int)(r / sizeof ev[0]); i++) fs_edge(&fsy, (int64_t)ev[i].timestamp_ns);
        }
        if (cfd_ctrl >= 0 && (pf[2].revents & POLLIN)) {
            char cmd[32];
            ssize_t r;
            while ((r = recv(cfd_ctrl, cmd, sizeof cmd - 1, 0)) > 0) {
                cmd[r] = 0;
                if (!strncmp(cmd, "bg", 2)) {
                    calib = CALIB * CALIB_STEP;
                    memset(bg_sum, 0, sizeof bg_sum);
                    have = 0;
                    printf("# learning the background again (command) for %.1f s: keep the object out of view\n",
                           CALIB * CALIB_STEP / fps);
                    fflush(stdout);
                }
            }
        }
        if (!(pf[0].revents & POLLIN)) continue;
        struct v4l2_buffer b = {.type = rb.type, .memory = rb.memory};
        if (ioctl(fd, VIDIOC_DQBUF, &b) < 0) { if (errno == EINTR || errno == EAGAIN) continue; die("dqbuf"); }
        uint64_t t0 = now_us(), ts = b.timestamp.tv_sec * 1000000ull + b.timestamp.tv_usec;
        uint32_t seq = b.sequence;
        if (bpl == W) memcpy(img, map[b.index], FS);
        else for (int y = 0; y < H; y++) memcpy(img + y * W, map[b.index] + y * bpl, W);
        if (ioctl(fd, VIDIOC_QBUF, &b) < 0) die("qbuf");
        fs_label_t lab = {.edge_rt_us = -1, .m = -1, .e_us = NAN};
        if (use_sync) {
            int vb = fs_frame(&fsy, (int64_t)ts * 1000, seq, &lab);
            if (vb >= 0) set_ctrl(sd, V4L2_CID_VBLANK, vb, "vblank");
            if (!lab.ref_ok) lab.m = -1;
            if (lab.locked != last_locked) {
                printf("# frame sync: %s\n", lab.locked ? "LOCKED" : lab.ref_ok ? "acquiring" : "no reference pulse");
                fflush(stdout);
                last_locked = lab.locked;
            }
        }

        if (calib) {
            if (calib % CALIB_STEP == 0) for (int i = 0; i < FS; i++) bg_sum[i] += img[i];
            if (--calib == 0) {
                make_thresholds(ratio);
                if (rec_dir) rec_push(1, seq, 0, bg_img, NULL);
                if (save) {
                    FILE *p = fopen(save, "wb");
                    if (p) { fprintf(p, "P5 %d %d 255\n", W, H); fwrite(thr_map, FS, 1, p); fclose(p); }
                }
                printf("# seq ts_us obj_u obj_v obj_px mode spot_u spot_v spot_status proc_us locked edge_rt_us m e_us\n");
                fflush(stdout);
            }
            continue;
        }
        float cx, cy;
        uint32_t npx;
        uint32_t rej0 = rej_size + rej_edge + rej_round;
        spot_t s;
        spot_find(img, W, H, W, minc, &s);   // first: -V 2 uses the laser position
        set_spot(&s);
        int mode = track(img, &cx, &cy, &npx);
        if (wdir && nsaved < 60 && t0 - t_saved > 300000) {
            const char *why = s.status == SPOT_TOO_BIG ? "bigspot"
                            : !mode && rej_size + rej_edge + rej_round > rej0 ? "rejected" : NULL;
            if (why) {
                char path[160];
                snprintf(path, sizeof path, "%s/%06u_%s.pgm", wdir, seq, why);
                FILE *p = fopen(path, "wb");
                if (p) { fprintf(p, "P5 %d %d 255\n", W, H); fwrite(img, FS, 1, p); fclose(p); nsaved++; t_saved = t0; }
            }
        }
        char line[400];
        int len = snprintf(line, sizeof line, "%u %llu %.2f %.2f %u %d %.3f %.3f %d %d %d %lld %d %.2f", seq,
                           (unsigned long long)ts, cx, cy, npx, mode, s.u, s.v, s.status, (int)(now_us() - t0),
                           lab.locked, lab.edge_rt_us, lab.m, lab.e_us);
        if (kmax > 1) len += blobs_str(line + len, sizeof line - len);   // -k: " k u v px ..." darkest first
        len += snprintf(line + len, sizeof line - len, "\n");
        if (tfd >= 0 && len > 1 && len < (int)sizeof line - 5) {        // serial: line + " *XX\n"
            char tl[sizeof line];
            uint8_t x = 0;
            for (int i = 0; i < len - 1; i++) x ^= (uint8_t)line[i];
            memcpy(tl, line, len - 1);
            int tn = len - 1 + snprintf(tl + len - 1, sizeof tl - (len - 1), " *%02x\n", x);
            if (write(tfd, tl, tn) < 0) { /* buffer full: line dropped */ }
        }
        if (ufd >= 0) sendto(ufd, line, len, MSG_DONTWAIT, (struct sockaddr *)&paddr, plen);   // the peer waits for it
        fputs(line, stdout);
        fflush(stdout);                  // the frame line is out; recording below doesn't delay it
        if (rec_dir) {
            // the spot's surroundings don't count; also when the spot finder called it too big
            float eu = s.status == SPOT_OK ? s.u : s.status == SPOT_TOO_BIG ? s.px : -1;
            float ev = s.status == SPOT_OK ? s.v : s.py;
            int px = changed_px(img, eu, ev);
            if (px >= rec_minpx) rec_push(0, seq, px, img, line);
        }
        if (++n % (int)(2 * fps) == 0) {
            if (rej_size + rej_edge + rej_round) {
                printf("# rejected blobs in the last 2 s: %u too big, %u at the frame edge, %u not round\n",
                       rej_size, rej_edge, rej_round);
                rej_size = rej_edge = rej_round = 0;
            }
            static uint32_t rep_saved = 0, rep_lost = 0;
            pthread_mutex_lock(&rq_mu);
            uint32_t sv = rec_saved, lost = rec_dropped + rec_capped;
            int queued = rq_count;
            pthread_mutex_unlock(&rq_mu);
            if (rec_dir && (sv != rep_saved || lost != rep_lost)) {
                printf("# recorded %u frames (%u queued), %u dropped as the queue was full, %u over the -X cap\n",
                       sv, queued, rec_dropped, rec_capped);
                rep_saved = sv; rep_lost = lost;
            }
            fflush(stdout);
        }
    }
    ioctl(fd, VIDIOC_STREAMOFF, &type);
    if (rec_dir) {                       // write out what is queued
        pthread_mutex_lock(&rq_mu);
        rq_stop = 1;
        pthread_cond_signal(&rq_cv);
        pthread_mutex_unlock(&rq_mu);
        pthread_join(rec_thread, NULL);
        printf("# recorded %u frames to %s, %u dropped (queue full), %u over the cap\n", rec_saved, rec_dir,
               rec_dropped, rec_capped);
        if (rec_index) fclose(rec_index);
    }
    return 0;
}
