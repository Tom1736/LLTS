// Laser spot detection in one 8-bit mono frame. Header-only, so track.c and spot.c share it.
//
// 1. Background: median of a sparse sample (every 8th pixel of every 8th row).
// 2. Candidate: the brightest 2x2 sum in the frame, so a single hot pixel can't win.
// 3. Contrast check: peak - background must reach min_contrast, otherwise there is no spot.
// 4. Centroid: inside a window of +-SPOT_WIN px around the candidate, every pixel above
//    level = bg + (peak - bg) / 2 counts with weight (I - level). The diffraction spikes and
//    the halo stay below 50 % of the peak and drop out.
// 5. Size check: if a pixel above the level touches the window edge, the bright thing is
//    bigger than a laser spot (lamp, window, reflection) and is rejected.
// A saturated spot still gives a usable centroid (the centre of its saturated disc), but
// an exposure where the peak stays below 255 is more precise.
// A spot cut by the frame edge (within ~3 px of it) loses its outer half, and its centroid
// is pulled ~0.1 px inward.
#ifndef SPOT_H
#define SPOT_H

#include <stdint.h>
#include <string.h>

#ifndef SPOT_WIN
#define SPOT_WIN 16      // define before including to change; aimcam uses a larger one
#endif

enum { SPOT_OK = 0, SPOT_NONE = 1, SPOT_TOO_BIG = 2 };

typedef struct {
    float u, v;        // centroid in pixels of the frame, sub-pixel; -1 if not found
    int peak, bg;      // brightest pixel near the candidate, background median
    int area, sat;     // pixels above the level, pixels at 255
    int status;        // SPOT_OK, SPOT_NONE, SPOT_TOO_BIG
    int px, py;        // the candidate (top-left pixel of the brightest 2x2 sum), also when too big
} spot_t;

static inline int spot_bg(const uint8_t *p, int w, int h, int stride) {
    uint32_t hist[256] = {0}, n = 0;
    for (int y = 4; y < h; y += 8)
        for (int x = 4; x < w; x += 8) { hist[p[y * stride + x]]++; n++; }
    uint32_t acc = 0;
    for (int i = 0; i < 256; i++) if ((acc += hist[i]) * 2 >= n) return i;
    return 0;
}

static inline int spot_find(const uint8_t *p, int w, int h, int stride, int min_contrast, spot_t *s) {
    memset(s, 0, sizeof *s);
    s->u = s->v = -1;
    s->bg = spot_bg(p, w, h, stride);

    // brightest 2x2 sum; candidate = its top-left pixel. A chunk of 32 columns is skipped when
    // 4 x its brightest pixel (over both rows, plus the column after it) can't beat the best
    // sum so far; that max is one vectorised pass, and almost every chunk is background.
    int best = -1, cx = 0, cy = 0;
    for (int y = 0; y < h - 1; y++) {
        const uint8_t *r0 = p + y * stride, *r1 = r0 + stride;
        for (int xs = 0; xs < w - 1; xs += 32) {
            int xe = xs + 32 < w - 1 ? xs + 32 : w - 1;
            uint8_t m = 0;
            for (int x = xs; x <= xe; x++) { m = r0[x] > m ? r0[x] : m; m = r1[x] > m ? r1[x] : m; }
            if (4 * m <= best) continue;
            for (int x = xs; x < xe; x++) {
                int v = r0[x] + r0[x + 1] + r1[x] + r1[x + 1];
                if (v > best) { best = v; cx = x; cy = y; }
            }
        }
    }
    s->px = cx;
    s->py = cy;
    int x0 = cx - SPOT_WIN, x1 = cx + SPOT_WIN + 1, y0 = cy - SPOT_WIN, y1 = cy + SPOT_WIN + 1;
    if (x0 < 0) x0 = 0;
    if (y0 < 0) y0 = 0;
    if (x1 > w) x1 = w;
    if (y1 > h) y1 = h;
    for (int y = cy; y <= cy + 1; y++)
        for (int x = cx; x <= cx + 1; x++) if (p[y * stride + x] > s->peak) s->peak = p[y * stride + x];
    if (s->peak - s->bg < min_contrast) return s->status = SPOT_NONE;

    float level = s->bg + (s->peak - s->bg) * 0.5f, sw = 0, su = 0, sv = 0;
    int edge = 0;
    for (int y = y0; y < y1; y++) {
        const uint8_t *r = p + y * stride;
        for (int x = x0; x < x1; x++) {
            if (r[x] <= level) continue;
            float wgt = r[x] - level;
            sw += wgt; su += wgt * x; sv += wgt * y;
            s->area++;
            s->sat += r[x] == 255;
            // a window edge that isn't also the frame edge
            edge |= (x == x0 && x0 > 0) || (x == x1 - 1 && x1 < w) || (y == y0 && y0 > 0) || (y == y1 - 1 && y1 < h);
        }
    }
    if (edge) return s->status = SPOT_TOO_BIG;
    s->u = su / sw;
    s->v = sv / sw;
    return s->status = SPOT_OK;
}

#endif
