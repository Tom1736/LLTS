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
//   saturated; its centroid is still the centre of the saturated disc. Keep the gain low: at
//   gain 48 and 9.6 ms the lamp-lit part of the wall saturates and the spot disappears in it.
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
//
// usage: aimcam [-f fps] [-e exposure_lines] [-g gain] [-r percent] [-m min_px] [-b black]
//               [-d dark_max] [-M max_px] [-R round_min] [-c spot_contrast] [-n frames] [-s bg.pgm] [-w dir]
//               [-l gpio_line] [-S] [-u host:port]
//   -d  the blob must average below this fraction of its thresholds (above black), default
//       0.85; lower rejects more shadows, but the apple under the lamp light is only ~0.8
//   -M  largest blob, px (default 12000; the apple at 0.5 m is ~4000 px at 640x400)
//   -R  smallest roundness, 0..1 (default 0.6, see shape_ok)
//   -v  print every candidate blob and its measurements (# lines)
//   -P bg.pgm frame.pgm...  no camera: background from bg.pgm, run the detector on the frames
//   -w dir  save frames for diagnosis as dir/<seq>_<why>.pgm, at most one per 0.3 s and 60
//           in all: why = "bigspot" (spot status 2) or "rejected" (no object, blobs rejected)
// build: gcc -O3 -Wall -o aimcam aimcam.c -lm
#include <errno.h>
#include <fcntl.h>
#include <getopt.h>
#include <linux/gpio.h>
#include <linux/media-bus-format.h>
#include <netdb.h>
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
} blob_t;

static volatile sig_atomic_t stop;
static void on_sig(int s) { (void)s; stop = 1; }

static uint64_t now_us(void) {
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return t.tv_sec * 1000000ull + t.tv_nsec / 1000;
}

static void die(const char *what) { perror(what); exit(1); }

static void set_ctrl(int fd, uint32_t id, int32_t val, const char *name) {
    struct v4l2_control c = {.id = id, .value = val};
    if (ioctl(fd, VIDIOC_S_CTRL, &c) < 0) die(name);
}

static uint8_t thr_map[FS];
static uint32_t bg_sum[FS];
static uint16_t stamp[FS], cur;
static int32_t stack[FS];
static int nmin = 300, nmax_px = 12000, black = 4;
static float dark_max = 0.85f, round_min = 0.6f;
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
        b.n++; b.sx += x; b.sy += y; b.sp += p[j]; b.st += thr_map[j];
        b.sxx += (uint64_t)x * x; b.syy += (uint64_t)y * y; b.sxy += (int64_t)x * y;
        if (x < b.x0) b.x0 = x;
        if (x > b.x1) b.x1 = x;
        if (y < b.y0) b.y0 = y;
        if (y > b.y1) b.y1 = y;
        if (rstamp[y] != blob_id) { rstamp[y] = blob_id; rmin[y] = rmax[y] = x; }
        else if (x < rmin[y]) rmin[y] = x;
        else if (x > rmax[y]) rmax[y] = x;
#define PUSH(k) if (stamp[k] != cur && p[k] < thr_map[k]) { stamp[k] = cur; stack[sp++] = k; }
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
                if (!shape_ok(&b)) continue;
                if (!found || b.st - b.sp > best->st - best->sp) { *best = b; found = 1; }
            }
        }
    return found;
}

static int track(const uint8_t *p, float *cx, float *cy, uint32_t *n) {
    static int have;
    static float lx, ly;
    blob_t b = {0};
    int mode = 0;
    if (++cur == 0) { memset(stamp, 0, sizeof stamp); cur = 1; }
    if (have) {
        int px = lroundf(lx), py = lroundf(ly);
        if (find(p, px - SEARCH_R, py - SEARCH_R, px + SEARCH_R + 1, py + SEARCH_R + 1, &b)) mode = 1;
    }
    if (!mode && find(p, 0, 0, W, H, &b)) mode = 2;
    if (!mode) { have = 0; *cx = *cy = -1; *n = 0; return 0; }
    *cx = b.fsx / b.fn; *cy = b.fsy / b.fn; *n = b.n;
    lx = *cx; ly = *cy; have = 1;
    return mode;
}

static void make_thresholds(int ratio) {
    static uint8_t bright[FS];
    int blind = 0, masked = 0;
    for (int i = 0; i < FS; i++) bright[i] = bg_sum[i] / CALIB >= BRIGHT;
    for (int y = 0; y < H; y++)
        for (int x = 0; x < W; x++) {
            int i = y * W + x, bg = bg_sum[i] / CALIB, sig = bg - black, near = 0;
            for (int dy = -MASK_R; dy <= MASK_R && !near; dy++)
                for (int dx = -MASK_R; dx <= MASK_R; dx++) {
                    int yy = y + dy, xx = x + dx;
                    if (yy >= 0 && yy < H && xx >= 0 && xx < W && bright[yy * W + xx]) { near = 1; break; }
                }
            if (near) { thr_map[i] = 0; masked++; continue; }
            if (sig < SIG_MIN) { thr_map[i] = 0; blind++; continue; }
            thr_map[i] = black + sig * ratio / 100;
        }
    printf("# background learned: %d px (%.1f%%) too dark, %d px masked as bright (laser/lamp)\n",
           blind, 100.0 * blind / FS, masked);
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

// -P: learn the background from one saved frame, then run the detector on saved frames.
static int replay(const char *bgpath, char **frames, int nf, int ratio, int minc) {
    static uint8_t img[FS];
    if (load_pgm(bgpath, img) < 0) return 1;
    for (int i = 0; i < FS; i++) bg_sum[i] = img[i] * CALIB;
    make_thresholds(ratio);
    for (int k = 0; k < nf; k++) {
        if (load_pgm(frames[k], img) < 0) continue;
        printf("# %s\n", frames[k]);
        if (++cur == 0) { memset(stamp, 0, sizeof stamp); cur = 1; }
        rej_size = rej_edge = rej_round = 0;
        blob_t b;
        int found = find(img, 0, 0, W, H, &b);
        spot_t s;
        spot_find(img, W, H, W, minc, &s);
        if (found) printf("object %.1f %.1f (%u dark px, %.0f filled)", b.fsx / b.fn, b.fsy / b.fn, b.n, b.fn);
        else printf("no object (rejected: %u too big, %u edge, %u shape)", rej_size, rej_edge, rej_round);
        printf("   spot %.1f %.1f status %d area %d\n", s.u, s.v, s.status, s.area);
    }
    return 0;
}

int main(int argc, char **argv) {
    double fps = 100;
    int expo = -1, gain = 16, ratio = 65, minc = 40, nmax = 0, o;
    const char *save = NULL, *wdir = NULL, *replay_bg = NULL, *peer = NULL;
    int nsaved = 0, gline = 17, use_sync = 1;
    uint64_t t_saved = 0;
    while ((o = getopt(argc, argv, "f:e:g:r:m:b:d:M:R:c:n:s:w:P:vl:Su:")) != -1) switch (o) {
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
        case 'r': ratio = atoi(optarg); break;
        case 'm': nmin = atoi(optarg); break;
        case 'b': black = atoi(optarg); break;
        case 'd': dark_max = atof(optarg); break;
        case 'c': minc = atoi(optarg); break;
        case 'n': nmax = atoi(optarg); break;
        case 's': save = optarg; break;
        default:
            fprintf(stderr, "usage: %s [-f fps] [-e exposure_lines] [-g gain] [-r percent] [-m min_px] "
                            "[-b black] [-d dark_max] [-M max_px] [-R round_min] [-c spot_contrast] [-n frames] [-s bg.pgm] [-w dir] [-l gpio_line] [-S] [-u host:port]\n", argv[0]);
            return 1;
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
    printf("# frame sync: %s\n", use_sync ? "locking to the pulse on GPIO line" : "off (free-running)");
    if (peer) printf("# sending frame lines to %s (UDP)\n", peer);
    fflush(stdout);

    static uint8_t img[FS];
    int calib = CALIB * CALIB_STEP, n = 0, last_locked = -1;
    while (!stop && (nmax == 0 || n < nmax)) {
        struct pollfd pf[2] = {{.fd = fd, .events = POLLIN}, {.fd = gfd, .events = POLLIN}};
        int pr = poll(pf, 2, 1000);
        if (pr < 0 && errno == EINTR) continue;
        if (pr <= 0) { fprintf(stderr, "no frame for 1 s, stream hung\n"); break; }
        if (gfd >= 0 && (pf[1].revents & POLLIN)) {    // edges first, so a frame next to an edge sees it
            struct gpio_v2_line_event ev[16];
            ssize_t r = read(gfd, ev, sizeof ev);
            for (int i = 0; r > 0 && i < (int)(r / sizeof ev[0]); i++) fs_edge(&fsy, (int64_t)ev[i].timestamp_ns);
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
        int mode = track(img, &cx, &cy, &npx);
        spot_t s;
        spot_find(img, W, H, W, minc, &s);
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
        char line[200];
        int len = snprintf(line, sizeof line, "%u %llu %.2f %.2f %u %d %.3f %.3f %d %d %d %lld %d %.2f\n", seq,
                           (unsigned long long)ts, cx, cy, npx, mode, s.u, s.v, s.status, (int)(now_us() - t0),
                           lab.locked, lab.edge_rt_us, lab.m, lab.e_us);
        fputs(line, stdout);
        if (ufd >= 0) sendto(ufd, line, len, MSG_DONTWAIT, (struct sockaddr *)&paddr, plen);
        if (++n % (int)(2 * fps) == 0 && rej_size + rej_edge + rej_round) {
            printf("# rejected blobs in the last 2 s: %u too big, %u at the frame edge, %u not round\n",
                   rej_size, rej_edge, rej_round);
            rej_size = rej_edge = rej_round = 0;
        }
        fflush(stdout);
    }
    ioctl(fd, VIDIOC_STREAMOFF, &type);
    return 0;
}
