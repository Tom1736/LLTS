// slowcam: the slow camera of the dual-rate pipeline (plan.md, tools/track/follow3d_dual.py).
// Runs on the Pi 3B (camera A). The fast camera is fastcam.c on the Pi 4B (camera B).
//
// Sensor: the full 1280x800 mode (no skipping, no band), 10 ms exposure (-e, us), 50 fps (-f),
//   locked to the 10 Hz reference pulse (framesync.h, same as aimcam). Gain 64 (-g, 4x): 10 ms at
//   1x is only as bright as the tracker's 1 ms at gain 154, and at that brightness 77 % of the
//   wall in the 1280x800 recording (recordings/ball_20261202) was too dark for the detector (less
//   than 10 above black); scaled to 4x, 30 %, with nothing near saturation (6x: 21 %). 10 ms is one whole period of the lamps' 100 Hz
//   flicker, so the flicker cancels in every frame; with another exposure the frame is scaled to
//   the background's brightness first (det3_gain), as in aimcam_crop.
// Frames: the camera never crops. When a frame is still being searched while newer ones arrive,
//   the older ones are discarded: after each search all waiting buffers are dequeued, every one
//   goes through the frame sync (so the lock holds), and only the newest is searched ("drops" in
//   the frame line counts the discarded ones).
// Detector: v3 as in aimcam_crop (det3.h), scaled to 1280x800 (radii x2, pixel counts x4), on a
//   search window. The background is not learned once: det3_update folds -U rows of every frame
//   into a running average (rate 2^-A, dark pixels 2^-D; boxes around the target are left out),
//   and det3_refresh_next rebuilds the thresholds of -F rows per frame from it.
//
// Modes (cmode in the frame line):
//   0 track    the window is centred on the predicted position for this frame: the fusion's
//              "pred" for this frame if one arrived (its 3D filter projected into this camera),
//              else this camera's own constant-acceleration filter, i.e. a second-order Taylor
//              step from the last state. Half-size = radius + 3 sigma + half the motion blur of
//              the exposure + -p margin. Nothing found: the window grows by -G and is searched
//              again, until it is the whole frame or the next frame has arrived (then this frame
//              counts as a miss and the newest frame is taken). After -x misses in a row the
//              target is dropped and the camera goes to acquisition.
//   1 acq      new-object search: the whole frame, at most -a times per second (frames in
//              between are only used for the background; cmode 3 in their lines). The fusion
//              picks the object (stereo check with the fast camera) and sends "pred", which
//              starts tracking there. With -I the camera picks the darkest blob itself
//              (standalone, replay).
// Commands (UDP -C port, and lines on the -t serial port, from the Pi 4B):
//   pred U V HU HV   the object is predicted at (U, V) in the next frame, search +-HU, +-HV first
//                    (1280x800 px); in acquisition this also starts tracking there
//   acq              drop the target, acquisition mode
//   hint U V R | line U1 V1 U2 V2 R   with -I: which blob to start on (as aimcam_crop)
//   spot 0|1         laser spot detection off / on (full frame; for the galvo zero)
//   bg               learn the background from scratch again (-N frames)
//
// Frame line: aimcam_crop's layout, so one parser reads both cameras (follow3d_dual.py):
//   seq ts_us obj_u obj_v obj_px mode spot_u spot_v spot_status proc_us locked edge_rt_us m e_us
//   k [u v px]*k  y0 h gain trk tu tv tr flag  miss since_us wx0 wy0 wx1 wy1 grow cmode drops expo_us
//   (all in 1280x800 px; y0 h = 0 800 and flag 0 here: no band). miss = searches in a row without
//   the object; since_us = frame timestamp - its reference edge (us, -1 without the pulse), which
//   puts the frame on the Pi 4B's clock; wx0..wy1 = the last window searched, grow = how often it
//   grew; drops = frames discarded since the last line; expo_us = exposure.
//
// -P file.raw: replay, no camera: 1280x800 8-bit frames back to back (tools/record_ball.sh), at -f
//   fps (timestamps made up); the "next frame has arrived" test is one frame period of CPU time.
//
// usage: slowcam [-f fps (50)] [-e exposure_us (10000)] [-g gain (64)] [-b black (16)] [-r percent (50)]
//                [-m min_px at 640x400 (12)] [-d dark_max (0.8)] [-k K (5)] [-x lost_runs (5)] [-a acq_fps]
//                [-G grow (2)] [-p margin_px (20)] [-q jerk_psd px^2/s^5 (4e9)] [-U update_rows (100)]
//                [-A shift (4)] [-D dark_shift (8)] [-F refresh_rows (40)] [-N learn_frames (25)]
//                [-c spot_contrast (40)] [-n frames] [-l gpio_line] [-S] [-O sync_offset_us] [-u host:port]
//                [-t tty] [-B baud] [-C port] [-I] [-Z] [-v] [-P file.raw]
// build: gcc -O3 -Wall -pthread -o slowcam slowcam.c -lm
#define _GNU_SOURCE
#include <errno.h>
#include <fcntl.h>
#include <getopt.h>
#include <linux/gpio.h>
#include <linux/media-bus-format.h>
#include <linux/v4l2-subdev.h>
#include <linux/videodev2.h>
#include <math.h>
#include <netdb.h>
#include <netinet/in.h>
#include <poll.h>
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
#define HBLANK 250                 // HTS 1530 px, as 640 + 890 at 640x400
#define LINE_US (1530 / 192.0)
#define VBLANK_MIN 110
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

// ---------------------------------------------------------------- the frame being searched
// Rows are copied out of the DMA buffer only when something needs them (window, background stripe),
// so tracking reads a few percent of the frame; acquisition copies it all.
static uint8_t img[W * H];
static uint32_t rowmark[H], cur_mark = 1;
static const uint8_t *src;          // mapped buffer (or the replay frame)
static int src_bpl = W;
static uint8_t lut[256];
static int use_lut;
static void ensure_rows(int y0, int y1) {
    if (y0 < 0) y0 = 0;
    if (y1 > H) y1 = H;
    for (int y = y0; y < y1; y++) {
        if (rowmark[y] == cur_mark) continue;
        uint8_t *d = img + y * W;
        memcpy(d, src + (size_t)y * src_bpl, W);
        if (use_lut) for (int x = 0; x < W; x++) d[x] = lut[d[x]];
        rowmark[y] = cur_mark;
    }
}

typedef struct {
    int state;                      // 0 none, 1 measured this frame, 2 coasting
    d3kf_t ku, kv;
    double t, r;                    // filter time (us), object radius (px)
} target_t;

int main(int argc, char **argv) {
    double fps = 50, expo_us = 10000, sync_off_us = 0, acq_fps = -1, grow = 2, margin = 20, q = 4e9;
    int gain = 64, kmax = 5, lost_runs = 5, upd_rows = 100, ref_rows = 40, nlearn = 25, minc = 40;
    int nmax = 0, gline = 17, use_sync = 1, baud = 3000000, ctrl_port = 0, indep = 0, spot_on = 0, verbose = 0;
    const char *peer = NULL, *tty = NULL, *replay = NULL;
    det3_t D;
    det3_init(&D, W, H, S);
    D.black = 16; D.shift = 4; D.dark_shift = 8;
    int o;
    while ((o = getopt(argc, argv, "f:e:g:b:r:m:d:k:x:a:G:p:q:U:A:D:F:N:c:n:l:SO:u:t:B:C:IZvP:")) != -1) switch (o) {
        case 'f': fps = atof(optarg); break;
        case 'e': expo_us = atof(optarg); break;
        case 'g': gain = atoi(optarg); break;
        case 'b': D.black = atoi(optarg); break;
        case 'r': D.ratio = atoi(optarg); break;
        case 'm': D.nmin = atoi(optarg); break;
        case 'd': D.dark_max = atof(optarg); break;
        case 'k': kmax = atoi(optarg); kmax = kmax < 0 ? 0 : kmax > KMAX ? KMAX : kmax; break;
        case 'x': lost_runs = atoi(optarg); break;
        case 'a': acq_fps = atof(optarg); break;
        case 'G': grow = atof(optarg); break;
        case 'p': margin = atof(optarg); break;
        case 'q': q = atof(optarg); break;
        case 'U': upd_rows = atoi(optarg); break;
        case 'A': D.shift = atoi(optarg); break;
        case 'D': D.dark_shift = atoi(optarg); break;
        case 'F': ref_rows = atoi(optarg); break;
        case 'N': nlearn = atoi(optarg); break;
        case 'c': minc = atoi(optarg); break;
        case 'n': nmax = atoi(optarg); break;
        case 'l': gline = atoi(optarg); break;
        case 'S': use_sync = 0; break;
        case 'O': sync_off_us = atof(optarg); break;
        case 'u': peer = optarg; break;
        case 't': tty = optarg; break;
        case 'B': baud = atoi(optarg); break;
        case 'C': ctrl_port = atoi(optarg); break;
        case 'I': indep = 1; break;
        case 'Z': spot_on = 1; break;
        case 'v': verbose = 1; break;
        case 'P': replay = optarg; break;
        default:
            fprintf(stderr, "usage: see the comment at the top of slowcam.c\n");
            return 1;
    }
    if (acq_fps <= 0) acq_fps = fps;
    if (grow < 1.1) grow = 1.1;
    if (lost_runs < 1) lost_runs = 1;
    if (D.shift < 1 || D.dark_shift < D.shift || upd_rows < 1 || ref_rows < 1) {
        fprintf(stderr, "need 1 <= -A <= -D, -U >= 1, -F >= 1\n");
        return 1;
    }
    double period_us = 1e6 / fps, expo_s = expo_us / 1e6;
    int expo = (int)lround(expo_us / LINE_US);
    int vblank = (int)lround(period_us / LINE_US - 0.95) - H;
    int slack = use_sync && !replay ? FS_SLACK : 0;
    if (vblank < VBLANK_MIN) { fprintf(stderr, "-f %.0f: too fast for 1280x800\n", fps); return 1; }
    if (expo < 1 || expo > H + vblank - 30 - slack) {
        fprintf(stderr, "exposure must be at most %.0f us at %.0f fps\n", (H + vblank - 30 - slack) * LINE_US, fps);
        return 1;
    }
    // 10 ms (or 20, 30 ...) integrates whole periods of the 100 Hz lamp flicker
    double cyc = expo * LINE_US / 10000.0;
    int flicker_fix = fabs(cyc - lround(cyc)) > 0.02 || lround(cyc) == 0;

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
    if (replay) {
        if (!(rf = fopen(replay, "rb"))) die(replay);
        use_sync = 0;
    } else {
        if (use_sync) {
            int vb_min = expo + 30 - H < VBLANK_MIN ? VBLANK_MIN : expo + 30 - H;
            if (fs_init(&fsy, fps, 10, H, vblank, vb_min) < 0) { fprintf(stderr, "fps must be a multiple of 10 for the sync (or -S)\n"); return 1; }
            fsy.off += sync_off_us * 1e3;
            int cfd = open("/dev/gpiochip0", O_RDWR);
            struct gpio_v2_line_request req = {.num_lines = 1, .event_buffer_size = 64};
            req.offsets[0] = gline;
            snprintf(req.consumer, sizeof req.consumer, "slowcam");
            req.config.flags = GPIO_V2_LINE_FLAG_INPUT | GPIO_V2_LINE_FLAG_EDGE_RISING | GPIO_V2_LINE_FLAG_BIAS_PULL_DOWN;
            if (cfd >= 0 && ioctl(cfd, GPIO_V2_GET_LINE_IOCTL, &req) == 0) gfd = req.fd;
            else { perror("gpio line for the frame sync (running unsynced)"); use_sync = 0; }
        }
        if (mlockall(MCL_CURRENT | MCL_FUTURE) < 0) { /* needs sudo; fine without */ }
        struct sched_param spar = {.sched_priority = 50};
        sched_setscheduler(0, SCHED_FIFO, &spar);
        sd = open("/dev/v4l-subdev0", O_RDWR);
        fd = open("/dev/video0", O_RDWR | O_NONBLOCK);
        if (sd < 0 || fd < 0) die("open camera");
        struct v4l2_subdev_format sf = {.which = V4L2_SUBDEV_FORMAT_ACTIVE, .pad = 0};
        sf.format = (struct v4l2_mbus_framefmt){.width = W, .height = H, .code = MEDIA_BUS_FMT_Y8_1X8, .field = V4L2_FIELD_NONE};
        if (ioctl(sd, VIDIOC_SUBDEV_S_FMT, &sf) < 0) die("subdev format");
        struct v4l2_format f = {.type = V4L2_BUF_TYPE_VIDEO_CAPTURE};
        f.fmt.pix = (struct v4l2_pix_format){.width = W, .height = H, .pixelformat = V4L2_PIX_FMT_GREY, .field = V4L2_FIELD_NONE};
        if (ioctl(fd, VIDIOC_S_FMT, &f) < 0) die("video format");
        src_bpl = f.fmt.pix.bytesperline;
        set_ctrl(sd, V4L2_CID_HBLANK, HBLANK, "hblank");
        set_ctrl(sd, V4L2_CID_VBLANK, vblank, "vblank");
        set_ctrl(sd, V4L2_CID_EXPOSURE, expo, "exposure");
        set_ctrl(sd, V4L2_CID_ANALOGUE_GAIN, gain, "gain");
        set_ctrl(sd, V4L2_CID_HFLIP, 0, "hflip");      // as the calibration (see aimcam.c)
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
    }
    printf("# slowcam: 1280x800 @ %.2f fps (vblank %d), exposure %d lines (%.2f ms), gain %d; detector v3 x%d: dark below "
           "%d%% of background above black %d, min %d px, dark max %.2f; flicker %s\n",
           1e6 / ((H + vblank + 0.95) * LINE_US), vblank, expo, expo * LINE_US / 1000, gain, S, D.ratio, D.black,
           D.nmin * S * S, D.dark_max, flicker_fix ? "scaled per frame" : "cancels (whole 100 Hz periods)");
    printf("# search: margin %.0f px, grows x%.1f until the next frame, lost after %d misses; acquisition: full frame, "
           "at most %.0f per s%s\n", margin, grow, lost_runs, acq_fps, indep ? ", picks the darkest blob itself (-I)" : "");
    printf("# background: first %d frames, then running (%d rows per frame, rate 2^-%d, dark 2^-%d; thresholds %d rows "
           "per frame): keep the object out of view for %.1f s\n", nlearn, upd_rows, D.shift, D.dark_shift, ref_rows,
           nlearn / fps);
    printf("# frame sync: %s\n", replay ? "off (replay)" : use_sync ? "locking to the pulse" : "off (free-running)");
    if (peer) printf("# sending frame lines to %s (UDP)\n", peer);
    if (tty) printf("# sending frame lines over %s at %d baud, reading commands from it\n", tty, baud);
    if (cfd_ctrl >= 0) printf("# listening for commands on UDP port %d\n", ctrl_port);
    fflush(stdout);

    // ---- state
    target_t tg = {0};
    int cmode = 1, learning = 1, learn_n = 0, miss = 0, last_locked = -1, n = 0;
    det3_learn_reset(&D, 1);
    double pred_u = 0, pred_v = 0, pred_hu = 0, pred_hv = 0, pred_t = -1e18, t_last_acq = -1e18;
    double hint_u = -1, hint_v = -1, hint_u2 = -1, hint_v2 = -1, hint_r = 0, hint_t = -1e18;
    int hint_line = 0, uy = 0;
    char cmdbuf[256];
    int cmdlen = 0;
    int st_frames = 0, st_drop = 0, st_trk = 0, st_acq = 0, st_grow = 0, st_abandon = 0, drops_line = 0;
    double st_proc = 0, st_pmax = 0, t_last_frame = now_us();
    int64_t rts0 = (int64_t)now_us();

    while (!stop && (nmax == 0 || n < nmax)) {
        // ---- wait for a frame, edges and commands
        int have = 0;
        uint32_t seq = 0;
        int64_t ts = 0;
        fs_label_t lab = {.edge_rt_us = -1, .m = -1, .e_us = NAN};
        double since_ns = -1;
        struct v4l2_buffer cb = {0};
        char cmds[4][128];
        int ncmd = 0;
        if (replay) {
            if (fread(rbuf, W * H, 1, rf) != 1) break;
            src = rbuf; src_bpl = W;
            seq = (uint32_t)n; ts = rts0 + (int64_t)llround(n * period_us);
            have = 1;
        } else {
            struct pollfd pf[4] = {{.fd = fd, .events = POLLIN}, {.fd = gfd, .events = POLLIN},
                                   {.fd = cfd_ctrl, .events = POLLIN}, {.fd = tfd, .events = POLLIN}};
            int pr = poll(pf, 4, 1000);
            if (pr < 0 && errno == EINTR) continue;
            if (pr <= 0 || now_us() - t_last_frame > 1e6) { fprintf(stderr, "# no frame for 1 s: stream hung\n"); break; }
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
                // every waiting frame goes through the sync; only the newest is searched
                struct v4l2_buffer b = {.type = type, .memory = V4L2_MEMORY_MMAP};
                while (ioctl(fd, VIDIOC_DQBUF, &b) == 0) {
                    if (have) { if (ioctl(fd, VIDIOC_QBUF, &cb) < 0) die("qbuf"); drops_line++; st_drop++; }
                    cb = b; have = 1;
                    ts = (int64_t)b.timestamp.tv_sec * 1000000 + b.timestamp.tv_usec;
                    seq = b.sequence;
                    if (use_sync) {
                        int vb = fs_frame(&fsy, ts * 1000, seq, &lab);
                        if (vb >= 0) set_ctrl(sd, V4L2_CID_VBLANK, vb, "vblank");
                        if (!lab.ref_ok) lab.m = -1;
                        since_ns = fs_since_edge_ns(&fsy, ts * 1000);
                    }
                    b = (struct v4l2_buffer){.type = type, .memory = V4L2_MEMORY_MMAP};
                }
                if (errno != EAGAIN && errno != EINTR) die("dqbuf");
                if (have) { src = map[cb.index]; t_last_frame = now_us(); }
            }
        }
        for (int c = 0; c < ncmd; c++) {
            char *s = cmds[c];
            double u, v, a, b2, r, u2, v2;
            int k;
            if (sscanf(s, "pred %lf %lf %lf %lf", &u, &v, &a, &b2) == 4) {
                pred_u = u; pred_v = v; pred_hu = a; pred_hv = b2; pred_t = now_us();
                if (cmode == 1) { cmode = 0; tg.state = 0; miss = 0; }
            } else if (!strncmp(s, "acq", 3)) {
                cmode = 1; tg.state = 0; miss = 0;
                printf("# acquisition (command)\n");
            } else if (sscanf(s, "spot %d", &k) == 1) {
                spot_on = k != 0;
            } else if (!strncmp(s, "bg", 2)) {
                learning = 1; learn_n = 0; det3_learn_reset(&D, 1); tg.state = 0; cmode = 1;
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
        if (use_sync && lab.locked != last_locked) {
            printf("# frame sync: %s\n", lab.locked ? "LOCKED" : lab.ref_ok ? "acquiring" : "no reference pulse");
            last_locked = lab.locked;
        }
        // "the next frame has arrived": a newer buffer is waiting (replay: a frame period of CPU time)
#define NEXT_FRAME() (replay ? now_us() - t0 > period_us \
                             : poll(&(struct pollfd){.fd = fd, .events = POLLIN}, 1, 0) > 0)

        // ---- first learn: the first frames, whole
        if (learning) {
            use_lut = 0;
            ensure_rows(0, H);
            det3_learn_add(&D, img, 0, H, 0);
            if (++learn_n >= nlearn) {
                int blind = det3_learn_finish(&D);
                learning = 0;
                printf("# background from %d frames: %d px (%.1f%%) too dark; then updated continuously\n", learn_n, blind,
                       100.0 * blind / (W * H));
                printf("# seq ts_us obj_u obj_v obj_px mode spot_u spot_v spot_status proc_us locked edge_rt_us m e_us "
                       "[k u v px ...] y0 h gain trk tu tv tr flag miss since_us wx0 wy0 wx1 wy1 grow cmode drops expo_us\n");
            }
            fflush(stdout);
            goto requeue;
        }

        // ---- flicker scaling (only when the exposure isn't whole flicker periods)
        double g = 1.0;
        use_lut = 0;
        if (flicker_fix) {
            // gain from a sparse grid straight from the buffer (det3_gain's rule)
            uint32_t hist[512] = {0}, cnt = 0;
            for (int y = 4; y < H; y += 8)
                for (int x = 8; x < W; x += 16) {
                    int bgv = D.bg[y * W + x];
                    if (bgv < 24 || bgv >= D3_BRIGHT || D.near[y * W + x]) continue;
                    int r = (int)(256.0 * src[(size_t)y * src_bpl + x] / bgv + 0.5);
                    hist[r > 511 ? 511 : r]++;
                    cnt++;
                }
            if (cnt >= 50) {
                uint32_t acc = 0;
                for (int r = 0; r < 512; r++) if ((acc += hist[r]) * 2 >= cnt) { g = r / 256.0 > 0.3 ? r / 256.0 : 1.0; break; }
            }
            if (fabs(g - 1) > 0.004) {
                for (int v = 0; v < 256; v++) { int qv = (int)(v / g + 0.5); lut[v] = qv > 255 ? 255 : qv; }
                use_lut = 1;
            }
        }

        // ---- laser spot (zero, tests): whole frame
        spot_t sp = {.u = -1, .v = -1, .status = SPOT_NONE};
        D.spot_x = D.spot_y = -1;
        if (spot_on) {
            ensure_rows(0, H);
            spot_find(img, W, H, W, minc, &sp);
            if (sp.status == SPOT_OK) { D.spot_x = sp.u; D.spot_y = sp.v; }
            else if (sp.status == SPOT_TOO_BIG) { D.spot_x = sp.px; D.spot_y = sp.py; }
        }

        // ---- search
        int mode = 0, ngrow = 0, out_cmode = cmode, wx0 = 0, wy0 = 0, wx1 = 0, wy1 = 0;
        double ou = -1, ov = -1;
        uint32_t opx = 0;
        int hint_ok = t0 - hint_t < 200e3;
        if (cmode == 0) {
            double cu, cv, hu, hv;
            int fresh = t0 - pred_t < 1.5 * period_us;
            if (tg.state) {                       // the filter to this frame
                double dt = (t - tg.t) / 1e6;
                if (dt > 0) { d3kf_predict(&tg.ku, dt, q); d3kf_predict(&tg.kv, dt, q); tg.t = t; }
            }
            if (fresh) {
                cu = pred_u; cv = pred_v; hu = pred_hu; hv = pred_hv;
                pred_t = -1e18;                   // one frame
            } else if (tg.state) {
                double bu = fabs(tg.ku.x[1]) * expo_s / 2, bv = fabs(tg.kv.x[1]) * expo_s / 2;
                cu = tg.ku.x[0]; cv = tg.kv.x[0];
                hu = tg.r + 3 * sqrt(tg.ku.P[0][0]) + bu + margin;
                hv = tg.r + 3 * sqrt(tg.kv.P[0][0]) + bv + margin;
            } else {
                cu = W / 2.0; cv = H / 2.0; hu = W; hv = H;   // nothing to go on: whole frame
            }
            double hu0 = hu, hv0 = hv;
            for (;;) {
                wx0 = (int)floor(cu - hu); wx1 = (int)ceil(cu + hu) + 1;
                wy0 = (int)floor(cv - hv); wy1 = (int)ceil(cv + hv) + 1;
                wx0 = wx0 < 0 ? 0 : wx0; wy0 = wy0 < 0 ? 0 : wy0;
                wx1 = wx1 > W ? W : wx1; wy1 = wy1 > H ? H : wy1;
                ensure_rows(wy0, wy1);
                det3_detect(&D, img, wx0, wy0, wx1, wy1);
                int bi = -1, cut_near = 0;
                double best = 1e18;
                for (int i = 0; i < D.ndet; i++) {
                    double du = (D.det[i].u - cu) / hu0, dv = (D.det[i].v - cv) / hv0, d2 = du * du + dv * dv;
                    if (D.det[i].cut) { cut_near |= d2 < 1; continue; }
                    if (d2 < best) { best = d2; bi = i; }
                }
                // the nearest blob is cut by the window: look wider before taking anything
                if (bi >= 0 && !(cut_near && best >= 1)) {
                    d3det_t *d = &D.det[bi];
                    ou = d->u; ov = d->v; opx = d->n;
                    mode = d->kind == 3 ? 3 : tg.state ? 1 : 2;
                    if (tg.state) {
                        d3kf_update(&tg.ku, d->u, R_MEAS);
                        d3kf_update(&tg.kv, d->v, R_MEAS);
                        tg.r = 0.8 * tg.r + 0.2 * sqrt(d->n / M_PI);
                    } else {
                        d3kf_init(&tg.ku, d->u, R_MEAS, 3000, 4e4);
                        d3kf_init(&tg.kv, d->v, R_MEAS, 3000, 4e4);
                        tg.r = sqrt(d->n / M_PI);
                        tg.t = t;
                    }
                    tg.state = 1;
                    break;
                }
                if (wx0 == 0 && wy0 == 0 && wx1 == W && wy1 == H) break;
                if (NEXT_FRAME()) { st_abandon++; break; }
                hu *= grow; hv *= grow;
                ngrow++;
            }
            st_grow += ngrow;
            if (mode) { miss = 0; st_trk++; }
            else {
                miss++;
                if (tg.state) tg.state = 2;
                if (miss >= lost_runs) {
                    tg.state = 0; cmode = 1; miss = 0;
                    if (verbose) printf("# %d misses in a row: acquisition\n", lost_runs);
                }
            }
        } else if (t - t_last_acq >= 1e6 / acq_fps - period_us / 2) {
            t_last_acq = t;
            st_acq++;
            wx0 = 0; wy0 = 0; wx1 = W; wy1 = H;
            ensure_rows(0, H);
            det3_detect(&D, img, 0, 0, W, H);
            if (indep) {                          // standalone: start on the darkest blob (or the hinted one)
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
                    tg.state = 1;
                    ou = d->u; ov = d->v; opx = d->n; mode = 2;
                    cmode = 0; miss = 0;
                }
            }
        } else {
            out_cmode = 3;                        // acquisition, not searched this frame
            D.ndet = 0;
        }

        // ---- background: the next stripe of rows, the target left out; then thresholds
        {
            int y0 = uy, y1 = uy + upd_rows > H ? H : uy + upd_rows;
            ensure_rows(y0, y1);
            d3box_t ex[2];
            int nex = 0;
            if (tg.state) {
                double hx = 2 * (tg.r + margin) + fabs(tg.ku.x[1]) * expo_s, hy = 2 * (tg.r + margin) + fabs(tg.kv.x[1]) * expo_s;
                ex[nex++] = (d3box_t){(int)(tg.ku.x[0] - hx), (int)(tg.kv.x[0] - hy), (int)(tg.ku.x[0] + hx) + 1, (int)(tg.kv.x[0] + hy) + 1};
            }
            if (mode) ex[nex++] = (d3box_t){(int)(ou - 2 * (tg.r + margin)), (int)(ov - 2 * (tg.r + margin)),
                                            (int)(ou + 2 * (tg.r + margin)) + 1, (int)(ov + 2 * (tg.r + margin)) + 1};
            det3_update(&D, img, y0, y1, ex, nex);
            uy = y1 >= H ? 0 : y1;
            det3_refresh_next(&D, ref_rows);
        }

        // ---- frame line
        {
            char line[640];
            double proc = now_us() - t0;
            int len = snprintf(line, sizeof line, "%u %lld %.2f %.2f %u %d %.3f %.3f %d %d %d %lld %d %.2f", seq,
                               (long long)ts, ou, ov, opx, mode, sp.u, sp.v, sp.status, (int)proc, lab.locked,
                               lab.edge_rt_us, lab.m, lab.e_us);
            int k = 0, idx[KMAX];
            for (int i = 0; i < D.ndet && k < kmax; i++) if (!D.det[i].cut) idx[k++] = i;
            len += snprintf(line + len, sizeof line - len, " %d", k);
            for (int i = 0; i < k; i++)
                len += snprintf(line + len, sizeof line - len, " %.2f %.2f %u", D.det[idx[i]].u, D.det[idx[i]].v, D.det[idx[i]].n);
            len += snprintf(line + len, sizeof line - len, " 0 %d %.4f %d %.2f %.2f %.1f 0 %d %.0f %d %d %d %d %d %d %d %.0f\n", H, g,
                            tg.state, tg.state ? tg.ku.x[0] : -1.0, tg.state ? tg.kv.x[0] : -1.0, tg.state ? tg.r : 0.0,
                            miss, since_ns < 0 ? -1.0 : since_ns / 1e3, wx0, wy0, wx1, wy1, ngrow, out_cmode, drops_line,
                            expo * LINE_US);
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
            fputs(line, stdout);
            fflush(stdout);
            st_proc += proc;
            if (proc > st_pmax) st_pmax = proc;
            st_frames++;
        }
        if (st_frames >= (int)(2 * fps)) {
            printf("# 2 s: %d frames searched, %d discarded, proc %.0f us avg %.0f max, object found in %d, "
                   "window grew %d times, %d searches cut short by the next frame, %d full-frame searches\n",
                   st_frames, st_drop, st_proc / st_frames, st_pmax, st_trk, st_grow, st_abandon, st_acq);
            fflush(stdout);
            st_frames = st_drop = st_trk = st_acq = st_grow = st_abandon = 0;
            st_proc = st_pmax = 0;
        }
    requeue:
        if (!replay && ioctl(fd, VIDIOC_QBUF, &cb) < 0) die("qbuf");
    }
    if (!replay) ioctl(fd, VIDIOC_STREAMOFF, &type);
    return 0;
}
