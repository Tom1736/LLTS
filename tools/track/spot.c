// Find the laser spot in every frame of the OV9281 (raw V4L2 capture via unicam) and print it.
// Detection: spot.h. Meant to be run over ssh by the galvo calibration, one process per camera.
//
// Output on stdout, one line per frame (lines starting with # are comments):
//   seq ts_us u v peak bg area sat status proc_us
//   ts_us   V4L2 timestamp = start of the frame, CLOCK_MONOTONIC in us
//   u v     spot centroid in pixels of the full frame (-1 -1 if none), sub-pixel
//   status  0 = ok, 1 = no spot (contrast below -c), 2 = bright thing bigger than a spot
// Summary on stderr at the end: frames found, mean and spread of u and v.
//
// Default is a short exposure (10 lines = 80 us) at minimum gain: in a normally lit room
// the scene is then almost black and only the laser stands out.
//
// usage: spot [-m 1280|640] [-e exposure_lines] [-g gain] [-f fps] [-n frames] [-c min_contrast]
//             [-s last.pgm]
//   -m 640 is the 640x400 mode (2x skipping); u, v are then in 640x400 pixels.
//   -n 0   runs until Ctrl-C.
// build: gcc -O3 -Wall -o spot spot.c -lm
#include <errno.h>
#include <fcntl.h>
#include <getopt.h>
#include <linux/media-bus-format.h>
#include <linux/v4l2-subdev.h>
#include <linux/videodev2.h>
#include <math.h>
#include <poll.h>
#include <signal.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <time.h>
#include <unistd.h>

#include "spot.h"

#define NBUF 4
#define LINE_US (1530 / 192.0)  // both modes run HTS 1530 px; the real R8 pixel clock is 192 MHz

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

int main(int argc, char **argv) {
    int W = 1280, expo = 10, gain = 16, nmax = 100, minc = 40, o;
    double fps = 60;
    const char *save = NULL;
    while ((o = getopt(argc, argv, "m:e:g:f:n:c:s:")) != -1) switch (o) {
        case 'm': W = atoi(optarg); break;
        case 'e': expo = atoi(optarg); break;
        case 'g': gain = atoi(optarg); break;
        case 'f': fps = atof(optarg); break;
        case 'n': nmax = atoi(optarg); break;
        case 'c': minc = atoi(optarg); break;
        case 's': save = optarg; break;
        default:
            fprintf(stderr, "usage: %s [-m 1280|640] [-e exposure_lines] [-g gain] [-f fps] [-n frames] "
                            "[-c min_contrast] [-s last.pgm]\n", argv[0]);
            return 1;
    }
    if (W != 1280 && W != 640) { fprintf(stderr, "-m must be 1280 or 640\n"); return 1; }
    int H = W == 1280 ? 800 : 400;
    int hblank = W == 1280 ? 250 : 890;      // both give HTS 1530
    int vb_min = W == 1280 ? 110 : 56;       // driver minimum / below 56 lines pixels go wrong
    int vblank = (int)lround(1e6 / fps / LINE_US - 0.95) - H;
    if (vblank < vb_min) vblank = vb_min;
    int vts = H + vblank;
    if (expo < 1 || expo > vts - 30) { fprintf(stderr, "exposure must be 1..%d lines at this fps\n", vts - 30); return 1; }

    int sd = open("/dev/v4l-subdev0", O_RDWR), fd = open("/dev/video0", O_RDWR);
    if (sd < 0 || fd < 0) die("open camera");
    struct v4l2_subdev_format sf = {.which = V4L2_SUBDEV_FORMAT_ACTIVE, .pad = 0};
    sf.format = (struct v4l2_mbus_framefmt){.width = W, .height = H, .code = MEDIA_BUS_FMT_Y8_1X8, .field = V4L2_FIELD_NONE};
    if (ioctl(sd, VIDIOC_SUBDEV_S_FMT, &sf) < 0) die("subdev format");
    struct v4l2_format f = {.type = V4L2_BUF_TYPE_VIDEO_CAPTURE};
    f.fmt.pix = (struct v4l2_pix_format){.width = W, .height = H, .pixelformat = V4L2_PIX_FMT_GREY, .field = V4L2_FIELD_NONE};
    if (ioctl(fd, VIDIOC_S_FMT, &f) < 0) die("video format");
    int bpl = f.fmt.pix.bytesperline;
    set_ctrl(sd, V4L2_CID_HBLANK, hblank, "hblank");
    set_ctrl(sd, V4L2_CID_VBLANK, vblank, "vblank");
    set_ctrl(sd, V4L2_CID_EXPOSURE, expo, "exposure");
    set_ctrl(sd, V4L2_CID_ANALOGUE_GAIN, gain, "gain");
    // Orientation as libcamera (rpicam-*) leaves it, as in the calibration; the driver's default
    // after a boot is flip = 1/1 (image turned 180 deg), see aimcam.c.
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
    printf("# %dx%d @ %.2f fps (vblank %d), exposure %d lines (%.0f us), gain %d, min contrast %d\n",
           W, H, 1e6 / ((vts + 0.95) * LINE_US), vblank, expo, expo * LINE_US, gain, minc);
    printf("# seq ts_us u v peak bg area sat status proc_us\n");
    fflush(stdout);

    // Copy each frame out of the uncached DMA buffer before reading it pixel by pixel.
    uint8_t *img = malloc((size_t)W * H);
    if (!img) die("malloc");
    int n = 0, found = 0, drops = 0;
    uint32_t last_seq = 0;
    double su = 0, sv = 0, suu = 0, svv = 0;
    uint64_t copy_sum = 0, proc_sum = 0;
    while (!stop && (nmax == 0 || n < nmax)) {
        struct pollfd pf = {.fd = fd, .events = POLLIN};
        int pr = poll(&pf, 1, 1000);
        if (pr < 0 && errno == EINTR) continue;
        if (pr <= 0) { fprintf(stderr, "no frame for 1 s, stream hung\n"); break; }
        struct v4l2_buffer b = {.type = rb.type, .memory = rb.memory};
        if (ioctl(fd, VIDIOC_DQBUF, &b) < 0) { if (errno == EINTR) continue; die("dqbuf"); }
        uint64_t t0 = now_us(), ts = b.timestamp.tv_sec * 1000000ull + b.timestamp.tv_usec;
        uint32_t seq = b.sequence;
        if (bpl == W) memcpy(img, map[b.index], (size_t)W * H);
        else for (int y = 0; y < H; y++) memcpy(img + y * W, map[b.index] + y * bpl, W);
        if (ioctl(fd, VIDIOC_QBUF, &b) < 0) die("qbuf");
        copy_sum += now_us() - t0;
        if (n && seq != last_seq + 1) drops += seq - last_seq - 1;
        last_seq = seq;

        spot_t s;
        spot_find(img, W, H, W, minc, &s);
        int proc = now_us() - t0;
        proc_sum += proc;
        printf("%u %llu %.3f %.3f %d %d %d %d %d %d\n", seq, (unsigned long long)ts, s.u, s.v, s.peak, s.bg,
               s.area, s.sat, s.status, proc);
        fflush(stdout);
        if (s.status == SPOT_OK) {
            found++; su += s.u; sv += s.v; suu += (double)s.u * s.u; svv += (double)s.v * s.v;
        }
        n++;
    }
    ioctl(fd, VIDIOC_STREAMOFF, &type);

    if (save) {
        FILE *p = fopen(save, "wb");
        if (!p) die(save);
        fprintf(p, "P5 %d %d 255\n", W, H);
        fwrite(img, (size_t)W * H, 1, p);
        fclose(p);
    }
    fprintf(stderr, "%d frames, %d dropped, spot found in %d", n, drops, found);
    if (found) {
        double mu = su / found, mv = sv / found;
        fprintf(stderr, ", u %.3f +- %.3f, v %.3f +- %.3f px (mean +- std)", mu, sqrt(fmax(0, suu / found - mu * mu)),
                mv, sqrt(fmax(0, svv / found - mv * mv)));
    }
    if (n) fprintf(stderr, "; processing mean %.0f us (copy %.0f, detect %.0f)", (double)proc_sum / n,
                   (double)copy_sum / n, (double)(proc_sum - copy_sum) / n);
    fprintf(stderr, "\n");
    return 0;
}
