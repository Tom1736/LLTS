// Band (row window) tests in the 640x400 skipping mode the tracker uses (aimcam), 2026-12-02.
// Streams 640x400 Y8 like aimcam (hflip = vflip = 0, 1 ms / gain 154), then writes the sensor's
// window and VTS over I2C (/dev/i2c-10, 0x60) while streaming:
//   static: for each band (y0, h) at a short VTS, average frames and compare them with the same rows
//           of averaged full frames (offset search +-8 rows): pixel-exact placement and brightness.
//   latch:  jump the band between two rows, write the registers d us after the frame was dequeued
//           (d swept over the frame period), and find the first frame that shows the new band:
//           which frame a write lands in, against the write's end time and the next frame's start.
//   height: change the band height at a fixed VTS: does the frame start (V4L2 timestamp) move?
//   vts:    change only VTS (313 -> 293 shorter or -> 340 longer) d us after a dequeue, plain or under
//           group hold: which frame interval takes it, and does a shorter VTS late in a frame stall?
//   flicker: the band's mean brightness per frame (lamp flicker at 100 Hz against the frame rate).
// usage: band_test [fps (400)] [h (128)] [jumps (300)] [group_hold 0|1] [flicker_frames (0)] [static 0|1 (1)] [vts_jumps (0)]
//   group_hold 1: write the band under the sensor's group hold (0x3208), applied at one frame boundary
// build: gcc -O2 -Wall -o band_test band_test.c -lm
#define _GNU_SOURCE
#include <fcntl.h>
#include <linux/i2c-dev.h>
#include <linux/media-bus-format.h>
#include <linux/v4l2-subdev.h>
#include <linux/videodev2.h>
#include <math.h>
#include <sched.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <time.h>
#include <unistd.h>

#define W 640
#define H 400
#define NBUF 4
#define LINE_US (1530 / 192.0)

static int vfd, i2c, bpl, use_gh;

static void wr8(int reg, int v) {
    uint8_t b[3] = {reg >> 8, reg & 0xff, v};
    if (write(i2c, b, 3) != 3) perror("i2c write");
}
static uint8_t *map[NBUF];

static double now_us(void) {
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return t.tv_sec * 1e6 + t.tv_nsec / 1e3;
}

static void ctrl(int fd, uint32_t id, int v) {
    struct v4l2_control c = {.id = id, .value = v};
    if (ioctl(fd, VIDIOC_S_CTRL, &c) < 0) { perror("ctrl"); exit(1); }
}

// Y_START .. VTS in one burst (0x3802..0x380f): the band's array window, output size, HTS, VTS.
// Output row y of the 640x400 mode is array row 8 + 2y (Y_OFF 4 output rows, y_inc 2), so a band
// of h output rows from y0 is the array window 2*y0 .. 2*y0 + 2h + 15.
static void set_band(int y0, int h, int vts) {
    int ys = 2 * y0, ye = 2 * y0 + 2 * h + 15;
    uint8_t b[16] = {0x38, 0x02, ys >> 8, ys & 0xff, 1295 >> 8, 1295 & 0xff, ye >> 8, ye & 0xff,
                     W >> 8, W & 0xff, h >> 8, h & 0xff, 765 >> 8, 765 & 0xff, vts >> 8, vts & 0xff};
    if (use_gh) wr8(0x3208, 0x00);                          // group 0: hold
    if (write(i2c, b, sizeof b) != (int)sizeof b) perror("i2c write");
    if (use_gh) { wr8(0x3208, 0x10); wr8(0x3208, 0xa0); }   // end group 0, launch it
}

typedef struct { double ts, dq; uint32_t seq; int idx; } frame_t;

static frame_t grab(void) {
    struct v4l2_buffer b = {.type = V4L2_BUF_TYPE_VIDEO_CAPTURE, .memory = V4L2_MEMORY_MMAP};
    if (ioctl(vfd, VIDIOC_DQBUF, &b) < 0) { perror("dqbuf"); exit(1); }
    frame_t f = {.ts = b.timestamp.tv_sec * 1e6 + b.timestamp.tv_usec, .dq = now_us(), .seq = b.sequence, .idx = b.index};
    return f;
}
static void give(frame_t f) {
    struct v4l2_buffer b = {.type = V4L2_BUF_TYPE_VIDEO_CAPTURE, .memory = V4L2_MEMORY_MMAP, .index = f.idx};
    ioctl(vfd, VIDIOC_QBUF, &b);
}
static void rows(frame_t f, int h, uint8_t *dst) {
    for (int y = 0; y < h; y++) memcpy(dst + y * W, map[f.idx] + y * bpl, W);
}

static double ref[W * H];

// mean |band * k - ref rows (y0 ..)| over the band, columns 8..631, with k = mean(ref) / mean(band)
// over the same pixels (the lamp flickers at 100 Hz: a band and the reference can differ in brightness)
static double sad(const double *band, int h, int y0) {
    double s = 0, sb = 0, sr = 0;
    int n = 0;
    for (int y = 0; y < h; y++) {
        int ry = y0 + y;
        if (ry < 0 || ry >= H) continue;
        for (int x = 8; x < W - 8; x++) { sb += band[y * W + x]; sr += ref[ry * W + x]; }
    }
    double k = sb > 0 ? sr / sb : 1;
    for (int y = 0; y < h; y++) {
        int ry = y0 + y;
        if (ry < 0 || ry >= H) continue;
        for (int x = 8; x < W - 8; x++) { s += fabs(band[y * W + x] * k - ref[ry * W + x]); n++; }
    }
    return n ? s / n : 1e9;
}

int main(int argc, char **argv) {
    double fps = argc > 1 ? atof(argv[1]) : 400;
    int hb = argc > 2 ? atoi(argv[2]) : 128, jumps = argc > 3 ? atoi(argv[3]) : 300;
    use_gh = argc > 4 ? atoi(argv[4]) : 0;
    int nflick = argc > 5 ? atoi(argv[5]) : 0, do_static = argc > 6 ? atoi(argv[6]) : 1;
    int nvts = argc > 7 ? atoi(argv[7]) : 0;
    int vts = (int)lround(1e6 / fps / LINE_US - 0.95);
    struct sched_param sp = {.sched_priority = 50};
    sched_setscheduler(0, SCHED_FIFO, &sp);

    int sd = open("/dev/v4l-subdev0", O_RDWR);
    vfd = open("/dev/video0", O_RDWR);
    i2c = open("/dev/i2c-10", O_RDWR);
    if (sd < 0 || vfd < 0 || i2c < 0 || ioctl(i2c, I2C_SLAVE_FORCE, 0x60) < 0) { perror("open"); return 1; }
    struct v4l2_subdev_format sf = {.which = V4L2_SUBDEV_FORMAT_ACTIVE, .pad = 0};
    sf.format = (struct v4l2_mbus_framefmt){.width = W, .height = H, .code = MEDIA_BUS_FMT_Y8_1X8, .field = V4L2_FIELD_NONE};
    if (ioctl(sd, VIDIOC_SUBDEV_S_FMT, &sf) < 0) { perror("subdev fmt"); return 1; }
    struct v4l2_format f = {.type = V4L2_BUF_TYPE_VIDEO_CAPTURE};
    f.fmt.pix = (struct v4l2_pix_format){.width = W, .height = H, .pixelformat = V4L2_PIX_FMT_GREY, .field = V4L2_FIELD_NONE};
    if (ioctl(vfd, VIDIOC_S_FMT, &f) < 0) { perror("fmt"); return 1; }
    bpl = f.fmt.pix.bytesperline;
    ctrl(sd, V4L2_CID_HBLANK, 890);
    ctrl(sd, V4L2_CID_VBLANK, 854);
    ctrl(sd, V4L2_CID_EXPOSURE, 125);
    ctrl(sd, V4L2_CID_ANALOGUE_GAIN, 154);
    ctrl(sd, V4L2_CID_HFLIP, 0);
    ctrl(sd, V4L2_CID_VFLIP, 0);
    struct v4l2_requestbuffers rb = {.count = NBUF, .type = V4L2_BUF_TYPE_VIDEO_CAPTURE, .memory = V4L2_MEMORY_MMAP};
    ioctl(vfd, VIDIOC_REQBUFS, &rb);
    for (int i = 0; i < NBUF; i++) {
        struct v4l2_buffer b = {.index = i, .type = rb.type, .memory = rb.memory};
        ioctl(vfd, VIDIOC_QUERYBUF, &b);
        map[i] = mmap(NULL, b.length, PROT_READ, MAP_SHARED, vfd, b.m.offset);
        ioctl(vfd, VIDIOC_QBUF, &b);
    }
    int type = rb.type;
    if (ioctl(vfd, VIDIOC_STREAMON, &type) < 0) { perror("streamon"); return 1; }
    static uint8_t img[W * H];
    static double acc[W * H];

    // reference: 32 full frames at 100 fps
    for (int k = 0; k < 20; k++) give(grab());
    for (int k = 0; k < 32; k++) {
        frame_t fr = grab();
        rows(fr, H, img);
        give(fr);
        for (int i = 0; i < W * H; i++) ref[i] += img[i] / 32.0;
    }
    double rm = 0;
    for (int i = 0; i < W * H; i++) rm += ref[i];
    printf("reference: 32 full frames, mean %.2f; band tests at VTS %d (%.1f fps)\n", rm / (W * H), vts,
           1e6 / ((vts + 0.95) * LINE_US));

    // static bands
    int tests[][2] = {{0, hb}, {60, hb}, {137, hb}, {200, hb}, {H - hb, hb}, {100, 64}, {150, 200}, {0, 32}};
    for (unsigned t = 0; do_static && t < sizeof tests / sizeof tests[0]; t++) {
        int y0 = tests[t][0], h = tests[t][1], v = vts < h + 56 ? h + 56 : vts;
        set_band(y0, h, v);
        double t_prev = 0, dt = 0;
        int ndt = 0;
        for (int k = 0; k < 12; k++) give(grab());
        memset(acc, 0, sizeof acc);
        for (int k = 0; k < 32; k++) {
            frame_t fr = grab();
            rows(fr, h, img);
            give(fr);
            if (t_prev) { dt += fr.ts - t_prev; ndt++; }
            t_prev = fr.ts;
            for (int i = 0; i < W * h; i++) acc[i] += img[i] / 32.0;
        }
        int best = 0;
        double bs = 1e9;
        for (int dy = -8; dy <= 8; dy++) {
            double s = sad(acc, h, y0 + dy);
            if (s < bs) { bs = s; best = dy; }
        }
        double mb = 0, mr = 0;
        for (int y = 0; y < h; y++)
            for (int x = 0; x < W; x++) { mb += acc[y * W + x]; mr += ref[(y0 + best + y) * W + x]; }
        printf("band y0 %3d h %3d vts %3d: frame %.1f us (expected %.1f), best row offset %+d (mean |diff| %.2f, at 0: %.2f), "
               "brightness %.3f of full frame\n", y0, h, v, dt / ndt, (v + 0.95) * LINE_US, best, bs, sad(acc, h, y0), mb / mr);
    }

    // vts: one VTS change per jump, written d us after the dequeue of frame k; which interval changes
    if (nvts > 0) {
        set_band(100, hb, vts);
        for (int k = 0; k < 12; k++) give(grab());
        double period = (vts + 0.95) * LINE_US;
        FILE *vf = fopen("/tmp/band_vts.csv", "w");
        fprintf(vf, "jump,new_vts,done_minus_ts_k,next_ts_minus_done,i0,i1,i2,i3\n");
        int stalls = 0;
        for (int j = 0; j < nvts; j++) {
            for (int k = 0; k < 5; k++) give(grab());
            frame_t fk = grab();
            give(fk);
            int nv = j % 2 ? 340 : 293;
            double d = fmod(j * 0.37, 1.0) * period;
            while (now_us() < fk.dq + d) {}
            set_band(100, hb, nv);
            double done = now_us();
            double tp = fk.ts, iv[4];
            for (int i = 0; i < 4; i++) { frame_t fr = grab(); give(fr); iv[i] = fr.ts - tp; tp = fr.ts; }
            frame_t f1 = {.ts = fk.ts + iv[0]};
            fprintf(vf, "%d,%d,%.0f,%.0f,%.0f,%.0f,%.0f,%.0f\n", j, nv, done - fk.ts, f1.ts - done, iv[0], iv[1], iv[2], iv[3]);
            for (int i = 0; i < 4; i++) stalls += iv[i] > 3 * period;
            set_band(100, hb, vts);                              // back, plain timing again
            for (int k = 0; k < 4; k++) give(grab());
        }
        fclose(vf);
        printf("vts%s: %d changes, %d intervals over 3 frame periods (stalls); details /tmp/band_vts.csv\n",
               use_gh ? " (group hold)" : "", nvts, stalls);
    }

    // flicker: per-frame mean of a fixed band, fitted with a 100 Hz sine
    if (nflick > 0) {
        set_band(100, hb, vts);
        for (int k = 0; k < 12; k++) give(grab());
        FILE *ff = fopen("/tmp/band_flicker.csv", "w");
        fprintf(ff, "seq,ts_us,mean\n");
        double sc = 0, ss = 0, sm = 0, t0 = 0;
        for (int k = 0; k < nflick; k++) {
            frame_t fr = grab();
            rows(fr, hb, img);
            give(fr);
            double m = 0;
            for (int i = 0; i < W * hb; i++) m += img[i];
            m /= W * hb;
            if (!k) t0 = fr.ts;
            double ph = 2 * M_PI * 100.0 * (fr.ts - t0) / 1e6;
            sc += m * cos(ph); ss += m * sin(ph); sm += m;
            fprintf(ff, "%u,%.0f,%.3f\n", fr.seq, fr.ts, m);
        }
        fclose(ff);
        sm /= nflick;
        double amp = 2 * hypot(sc, ss) / nflick;
        printf("flicker: %d frames, band mean %.2f, 100 Hz amplitude %.2f (%.1f%% of the mean); /tmp/band_flicker.csv\n",
               nflick, sm, amp, 100 * amp / sm);
    }
    if (jumps <= 0) { ioctl(vfd, VIDIOC_STREAMOFF, &type); return 0; }

    // latch: jump between yA and yB; write d us after the dequeue of frame k
    int yA = 40, yB = H - hb - 40;
    double period = (vts + 0.95) * LINE_US;
    set_band(yA, hb, vts);
    for (int k = 0; k < 12; k++) give(grab());
    int cur = yA, n_out = 0, hist[6] = {0};
    static double bandf[W * 400];
    FILE *lf = fopen("/tmp/band_latch.csv", "w");
    fprintf(lf, "jump,delay_us,write_us,done_minus_ts_k,next_ts_minus_done,first_new\n");
    for (int j = 0; j < jumps; j++) {
        for (int k = 0; k < 5; k++) give(grab());              // settle on the current band
        frame_t fk = grab();
        give(fk);
        double d = fmod(j * 0.37, 1.0) * period;                // spread over the frame period
        while (now_us() < fk.dq + d) {}
        int to = cur == yA ? yB : yA;
        double w0 = now_us();
        set_band(to, hb, vts);
        double done = now_us();
        int first = -1;
        double next_ts = 0;
        for (int i = 1; i <= 5; i++) {
            frame_t fr = grab();
            rows(fr, hb, img);
            give(fr);
            if (i == 1) next_ts = fr.ts;
            if (fr.seq != fk.seq + i && i == 1) printf("# seq gap at jump %d (done - next frame start %.0f us)\n", j, done - fr.ts);
            for (int q = 0; q < W * hb; q++) bandf[q] = img[q];
            if (first < 0 && sad(bandf, hb, to) < sad(bandf, hb, cur)) first = i;
        }
        cur = to;
        if (first >= 0 && first <= 5) hist[first]++;
        fprintf(lf, "%d,%.0f,%.0f,%.0f,%.0f,%d\n", j, d, done - w0, done - fk.ts, next_ts - done, first);
        n_out++;
    }
    fclose(lf);
    printf("latch%s: %d jumps at h %d, frame %.1f us: first frame with the new band: k+1 %d, k+2 %d, k+3 %d, later/none %d "
           "(details /tmp/band_latch.csv)\n", use_gh ? " (group hold)" : "", n_out, hb, period, hist[1], hist[2], hist[3], n_out - hist[1] - hist[2] - hist[3]);

    // height: alternate h at a fixed VTS (enough for the larger one), frame start intervals
    int vh = vts < 200 + 56 ? 200 + 56 : vts;
    set_band(100, 64, vh);
    for (int k = 0; k < 12; k++) give(grab());
    double tp = 0;
    printf("height change at VTS %d (frame %.1f us): intervals around switches 64 -> 200 -> 64 rows:\n", vh, (vh + 0.95) * LINE_US);
    for (int s = 0; s < 4; s++) {
        int h = s % 2 ? 64 : 200;
        frame_t fk = grab();
        give(fk);
        set_band(100, h, vh);
        tp = fk.ts;
        printf("  -> h %3d:", h);
        double lag = 0;
        for (int i = 1; i <= 5; i++) {
            frame_t fr = grab();
            give(fr);
            printf(" %.1f", fr.ts - tp);
            tp = fr.ts;
            lag = fr.dq - fr.ts;
        }
        printf(" us; dequeue - frame start of the last: %.0f us\n", lag);
    }
    ioctl(vfd, VIDIOC_STREAMOFF, &type);
    return 0;
}
