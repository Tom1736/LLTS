// spotd: laser spot detection on a stream of 8-bit mono frames from stdin (rpicam-raw -o -).
// One output line per frame:  idx t_us u v peak bg area sat
//   t_us  CLOCK_MONOTONIC when the frame was fully read (same clock as galvod.py on the Pi 4)
//   u v   intensity-weighted centroid in pixels of the stream (-1 -1 if no spot), sub-pixel
// Algorithm (same idea as spot.py): background = median of a sparse sample, candidate = brightest
// 2x2 sum, spot = pixels in a window around it above bg + 0.5 * (peak - bg), centroid of
// (I - level). Pixels of the diffraction spikes stay below 50 % and drop out.
//
// build: gcc -O2 -Wall -o spotd spotd.c
// usage: rpicam-raw ... -o - | ./spotd <width> <height> [stride] [min_contrast] [patch_file]
//   patch_file: per frame int32 idx, int32 x0, int32 y0 and the 32x32 pixels around the spot
//   candidate (rows of 32 bytes), for re-analysis later
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <unistd.h>

#define WIN 24
#define PATCH 32

static uint64_t now_us(void) {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint64_t)ts.tv_sec * 1000000ull + ts.tv_nsec / 1000;
}

static int read_full(uint8_t *buf, size_t n) {
    size_t got = 0;
    while (got < n) {
        ssize_t r = read(0, buf + got, n - got);
        if (r <= 0) return -1;
        got += (size_t)r;
    }
    return 0;
}

int main(int argc, char **argv) {
    if (argc < 3) { fprintf(stderr, "usage: %s width height [stride] [min_contrast]\n", argv[0]); return 1; }
    int W = atoi(argv[1]), H = atoi(argv[2]);
    int S = argc > 3 ? atoi(argv[3]) : W;
    int min_contrast = argc > 4 ? atoi(argv[4]) : 60;
    size_t fsz = (size_t)S * H;
    uint8_t *f = malloc(fsz);
    FILE *pf = argc > 5 ? fopen(argv[5], "wb") : NULL;
    setvbuf(stdout, NULL, _IOLBF, 0);
    for (long idx = 0;; idx++) {
        if (read_full(f, fsz)) break;
        uint64_t t = now_us();
        // background: median of every 16th pixel of every 16th row (histogram)
        unsigned hist[256] = {0}, n = 0;
        for (int y = 0; y < H; y += 16)
            for (int x = 0; x < W; x += 16) { hist[f[(size_t)y * S + x]]++; n++; }
        unsigned acc = 0; int bg = 0;
        for (; bg < 256; bg++) { acc += hist[bg]; if (acc * 2 >= n) break; }
        // brightest 2x2 sum: coarse pass on every 2nd row and column (the spot is wider than
        // 2 px), then the full 2x2 search in +-3 px around the coarse winner
        int best = -1, bx = 0, by = 0;
        for (int y = 0; y < H - 2; y += 2) {
            const uint8_t *r0 = f + (size_t)y * S, *r1 = r0 + 2 * S;
            for (int x = 0; x < W - 2; x += 2) {
                int s = r0[x] + r0[x + 2] + r1[x] + r1[x + 2];
                if (s > best) { best = s; bx = x; by = y; }
            }
        }
        int cx = bx, cy = by;
        best = -1;
        for (int y = cy - 3; y <= cy + 3; y++) {
            if (y < 0 || y >= H - 1) continue;
            const uint8_t *r0 = f + (size_t)y * S, *r1 = r0 + S;
            for (int x = cx - 3; x <= cx + 3; x++) {
                if (x < 0 || x >= W - 1) continue;
                int s = r0[x] + r0[x + 1] + r1[x] + r1[x + 1];
                if (s > best) { best = s; bx = x; by = y; }
            }
        }
        if (pf) {
            int32_t hdr[3] = {(int32_t)idx, bx - PATCH / 2 + 1, by - PATCH / 2 + 1};
            if (hdr[1] < 0) hdr[1] = 0;
            if (hdr[1] > W - PATCH) hdr[1] = W - PATCH;
            if (hdr[2] < 0) hdr[2] = 0;
            if (hdr[2] > H - PATCH) hdr[2] = H - PATCH;
            fwrite(hdr, sizeof hdr, 1, pf);
            for (int y = 0; y < PATCH; y++) fwrite(f + (size_t)(hdr[2] + y) * S + hdr[1], 1, PATCH, pf);
        }
        int peak = 0;
        for (int y = by; y <= by + 1; y++)
            for (int x = bx; x <= bx + 1; x++) if (f[(size_t)y * S + x] > peak) peak = f[(size_t)y * S + x];
        if (peak - bg < min_contrast) { printf("%ld %llu -1 -1 %d %d 0 0\n", idx, (unsigned long long)t, peak, bg); continue; }
        double level = bg + 0.5 * (peak - bg), sw = 0, sx = 0, sy = 0;
        int area = 0, sat = 0;
        int x0 = bx - WIN < 0 ? 0 : bx - WIN, x1 = bx + WIN >= W ? W - 1 : bx + WIN;
        int y0 = by - WIN < 0 ? 0 : by - WIN, y1 = by + WIN >= H ? H - 1 : by + WIN;
        for (int y = y0; y <= y1; y++)
            for (int x = x0; x <= x1; x++) {
                int p = f[(size_t)y * S + x];
                if (p > level) { double w = p - level; sw += w; sx += w * x; sy += w * y; area++; if (p >= 254) sat++; }
            }
        printf("%ld %llu %.3f %.3f %d %d %d %d\n", idx, (unsigned long long)t, sx / sw, sy / sw, peak, bg, area, sat);
    }
    if (pf) fclose(pf);
    return 0;
}
