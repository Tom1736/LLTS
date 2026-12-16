// det3.h: detector v3 (aimcam_crop.c / detect_ref.py version 3) for the dual-rate pipeline
// (acam.c, fastcam.c). Header-only. Same detection rules as aimcam_crop, with three changes:
//
// 1. Any resolution: S = 1 at 640x400, 2 at 1280x800. Radii scale with S, pixel counts with S^2,
//    so a blob means the same physical size in both modes.
// 2. A search window: det3_detect() looks only inside [x0, x1) x [y0, y1). A blob that touches a
//    window edge which isn't the frame edge is flagged cut (it may continue outside the window),
//    unless it touches each such edge along at most cut_thin * S px (D3_CUT_THIN): a thin thing
//    leaving the window (the string of a hanging ball, its shadow) doesn't cut the blob it hangs
//    on. Measured on acam's snapshots of 2026-12-15 (recordings/track_20261215_211135): of the ball
//    blobs flagged cut while tracking, 25 of 63 touched the edge along 3-11 px (string), the
//    others along 15-142 px (the ball itself over the edge); a ball over an edge by one row already
//    touches it along ~2 sqrt(2 r) px (13 px at r = 20).
// 3. The background keeps learning. After the first learn (det3_learn_*), det3_update() folds
//    every frame's rows into a running average (bg16 = background x 16):
//        bg += (frame - bg) / 2^shift          where the pixel is not darker than its threshold
//        bg += (frame - bg) / 2^dark_shift     where it is (a dark thing stays visible for longer)
//    and boxes around the tracked object are left out entirely, so it never fades into the
//    background while it sits still. The thresholds (bright mask, wall fill, thr maps) are
//    rebuilt from the running background a stripe of rows at a time (det3_refresh), so the cost
//    is spread over the frames and there is no frozen background image.
//
// Thresholds, as in v3: dark if p < black + (bg - black) * ratio %; core pass at 35 %; blind where
// the background is less than D3_SIG_MIN above black; background >= D3_BRIGHT (laser, lamp) and
// D3_MASK_R * S px around it is replaced by the average of the wall within D3_FILL_R * S px.
#ifndef DET3_H
#define DET3_H

#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define D3_BRIGHT 200
#define D3_MASK_R 8
#define D3_FILL_R 20
#define D3_NMAX 3000
#define D3_SPOT_R 30
#define D3_SPOT_NMIN 150
#define D3_CORE_RATIO 35
#define D3_CORE_SPOT_NMIN 75
#define D3_MERGE_R 15
#define D3_STREAK_RATIO 80
#define D3_STREAK_NMIN 300
#define D3_STREAK_NMAX 4000
#define D3_STREAK_ELONG 2.0
#define D3_STREAK_WMIN 18
#define D3_STREAK_WMAX 40
#define D3_STREAK_LMAX 100
#define D3_STREAK_FILL_MIN 0.7
#define D3_STREAK_FILL_MAX 1.2
#define D3_STREAK_CONTRAST 6.0
#define D3_SIG_MIN 10
#define D3_CORE_NMIN 8
#define D3_NDET 256
#define D3_MAXPH 8
#define D3_CUT_THIN 6                              // px at S = 1: edge contact a blob may have and not be cut

typedef struct { double u, v; uint32_t n; int64_t dk; int kind, cut; } d3det_t;   // kind 1 normal, 2 core, 3 streak
typedef struct { int x0, y0, x1, y1; } d3box_t;

typedef struct {
    uint32_t n; uint64_t sx, sy, sp, st, sxx, syy; int64_t sxy; int x0, x1, y0, y1;
    int touch;
    int ce[4];                                     // pixels on the window's left, right, top, bottom edge (not frame edges)
} d3blob_t;

typedef struct {
    int W, H, S;
    int ratio, black, nmin, shift, dark_shift;     // nmin at S = 1
    int bright_out;                                // laser always on: much brighter pixels never enter the background
    float dark_max;
    uint16_t *bg16;                                // running background x 16
    uint8_t *bg, *thr, *thr2, *thr3, *near, *bh, *skip;
    uint16_t *vcum, *stamp, cur;                   // vcum: bh counted down each column
    int32_t *stack, *pref;
    double spot_x, spot_y;                         // laser spot (pass-1 blobs touching it may be smaller)
    d3det_t det[D3_NDET];
    int ndet;
    int wx0, wy0, wx1, wy1;                        // window of the last det3_detect
    int small_streaks;                             // acam long exposures only, including re-search
    int cut_thin;                                  // px at S = 1 (D3_CUT_THIN; 0: any contact cuts)
    const uint8_t *cthr;
    // first learn: per flicker phase, per row
    uint32_t *acc;
    uint16_t *rcnt;
    int nph;
    int ry;                                        // next stripe for det3_refresh_next
} det3_t;

static inline void *d3_alloc(size_t n) {
    void *p = calloc(1, n);
    if (!p) { perror("det3 alloc"); exit(1); }
    return p;
}

static inline void det3_init(det3_t *d, int W, int H, int S) {
    memset(d, 0, sizeof *d);
    d->W = W; d->H = H; d->S = S;
    d->cut_thin = D3_CUT_THIN;
    d->ratio = 50; d->black = 4; d->nmin = 12; d->dark_max = 0.8f; d->shift = 6; d->dark_shift = 10;
    size_t n = (size_t)W * H;
    d->bg16 = d3_alloc(n * 2); d->bg = d3_alloc(n); d->thr = d3_alloc(n); d->thr2 = d3_alloc(n);
    d->thr3 = d3_alloc(n); d->near = d3_alloc(n); d->bh = d3_alloc(n); d->skip = d3_alloc(W);
    d->vcum = d3_alloc(n * 2); d->stamp = d3_alloc(n * 2); d->stack = d3_alloc(n * 4);
    d->pref = d3_alloc((W + 1) * 4);
    d->rcnt = d3_alloc(H * 2 * D3_MAXPH);          // acc: det3_learn_reset, for its number of phases
    d->cur = 1; d->nph = 1; d->spot_x = d->spot_y = -1;
}

// ---------------------------------------------------------------- thresholds from the background
// A stripe [y0, y1) of a cycle through the frame from row 0 down, in three stages that lag each
// other, so every row is touched once per cycle (a stripe needs rows around it, and recomputing
// those every time cost ~4x):
//   1. rows [y0, y1):              bg (8 bit) from bg16, bright mask dilated horizontally (bh) and
//                                  its running count down each column (vcum)
//   2. rows [y0 - R, y1 - R):      near = bh within R rows (vertical dilation, from vcum)
//   3. rows [y0 - R - F, y1 - R - F): thresholds (the wall fill reads near up to F rows below)
// The last stripe of a cycle (y1 = H) finishes stages 2 and 3 to the bottom. Stripes must come in
// order (det3_refresh_next); det3_refresh_all does one stripe of the whole frame. Returns the
// number of blind pixels (no threshold) in the rows stage 3 did.
static inline int det3_refresh(det3_t *d, int y0, int y1) {
    const int W = d->W, H = d->H, R = D3_MASK_R * d->S, F = D3_FILL_R * d->S, st = 2 * d->S;
    if (y0 < 0) y0 = 0;
    if (y1 > H) y1 = H;
    if (y0 >= y1) return 0;
    for (int y = y0; y < y1; y++) {               // stage 1
        const uint16_t *b16 = d->bg16 + (size_t)y * W;
        uint8_t *b8 = d->bg + (size_t)y * W, *h = d->bh + (size_t)y * W;
        uint16_t *vc = d->vcum + (size_t)y * W;
        const uint16_t *vp = y > 0 ? d->vcum + (size_t)(y - 1) * W : NULL;
        d->pref[0] = 0;
        for (int x = 0; x < W; x++) {
            int v = (b16[x] + 8) >> 4;
            b8[x] = v > 255 ? 255 : v;
            d->pref[x + 1] = d->pref[x] + (b8[x] >= D3_BRIGHT);
        }
        for (int x = 0; x < W; x++) {
            int a = x - R < 0 ? 0 : x - R, e = x + R + 1 > W ? W : x + R + 1;
            h[x] = d->pref[e] - d->pref[a] > 0;
            vc[x] = (vp ? vp[x] : 0) + h[x];
        }
    }
    int na = y0 - R < 0 ? 0 : y0 - R, nb = y1 == H ? H : y1 - R;
    for (int y = na; y < nb; y++) {               // stage 2
        const uint16_t *hi = d->vcum + (size_t)(y + R < H ? y + R : H - 1) * W;
        const uint16_t *lo = y - R - 1 >= 0 ? d->vcum + (size_t)(y - R - 1) * W : NULL;
        uint8_t *nr = d->near + (size_t)y * W;
        for (int x = 0; x < W; x++) nr[x] = hi[x] - (lo ? lo[x] : 0) > 0;
    }
    int ta = y0 - R - F < 0 ? 0 : y0 - R - F, tb = y1 == H ? H : y1 - R - F;
    int blind = 0;
    for (int y = ta; y < tb; y++)                 // stage 3
        for (int x = 0; x < W; x++) {
            size_t i = (size_t)y * W + x;
            int bg = d->bg[i], off = 0;
            if (d->near[i]) {                     // under the laser or a lamp: the wall around it
                int64_t s = 0, n = 0;
                int ya = y - F < 0 ? 0 : y - F, yb = y + F >= H ? H - 1 : y + F;
                int xa = x - F < 0 ? 0 : x - F, xb = x + F >= W ? W - 1 : x + F;
                for (int yy = ya; yy <= yb; yy += st)
                    for (int xx = xa; xx <= xb; xx += st) {
                        size_t j = (size_t)yy * W + xx;
                        if (!d->near[j]) { s += d->bg[j]; n++; }
                    }
                if (n > 0) bg = (int)((s + n / 2) / n);
                else off = 1;
            }
            int sig = bg - d->black, dim = off || sig < D3_SIG_MIN;
            d->thr[i] = dim ? 0 : d->black + sig * d->ratio / 100;
            d->thr2[i] = dim ? 0 : d->black + sig * D3_CORE_RATIO / 100;
            d->thr3[i] = d->thr[i] ? bg * D3_STREAK_RATIO / 100 : 0;
            blind += !d->thr[i];
        }
    return blind;
}
static inline int det3_refresh_all(det3_t *d) { d->ry = 0; return det3_refresh(d, 0, d->H); }
// the next `rows` rows, cycling through the frame
static inline void det3_refresh_next(det3_t *d, int rows) {
    if (d->ry >= d->H) d->ry = 0;
    int y1 = d->ry + rows > d->H ? d->H : d->ry + rows;
    det3_refresh(d, d->ry, y1);
    d->ry = y1;
}

// ---------------------------------------------------------------- first learn
static inline void det3_learn_reset(det3_t *d, int nph) {
    d->nph = nph < 1 ? 1 : nph > D3_MAXPH ? D3_MAXPH : nph;
    free(d->acc);
    d->acc = d3_alloc((size_t)d->W * d->H * 4 * d->nph);
    memset(d->rcnt, 0, (size_t)d->H * 2 * D3_MAXPH);
}
static inline void det3_learn_add(det3_t *d, const uint8_t *img, int y0, int y1, int ph) {
    ph %= d->nph;
    for (int y = y0; y < y1; y++) {
        uint32_t *a = d->acc + ((size_t)ph * d->H + y) * d->W;
        const uint8_t *p = img + (size_t)y * d->W;
        for (int x = 0; x < d->W; x++) a[x] += p[x];
        d->rcnt[ph * d->H + y]++;
    }
}
static inline int det3_learn_ready(const det3_t *d, int nsamp) {
    for (int ph = 0; ph < d->nph; ph++)
        for (int y = 0; y < d->H; y++)
            if (d->rcnt[ph * d->H + y] < nsamp) return 0;
    return 1;
}
// background = mean over the phases of each phase's mean; returns the blind pixel count
static inline int det3_learn_finish(det3_t *d) {
    size_t n = (size_t)d->W * d->H;
    for (size_t i = 0; i < n; i++) {
        double s = 0;
        int y = (int)(i / d->W);
        for (int ph = 0; ph < d->nph; ph++) s += (double)d->acc[ph * n + i] / d->rcnt[ph * d->H + y];
        int v = (int)(16.0 * s / d->nph + 0.5);
        d->bg16[i] = v > 4080 ? 4080 : v;
    }
    return det3_refresh_all(d);
}

// ---------------------------------------------------------------- objects there during the learn
// A still object in view while the background is learned becomes part of it and is never found
// (and one that stays still fades into the running background). det3_fill_static takes small, round,
// dark blobs out of the learned background: the grey closing of the background (square, half size
// 12 S px) is the wall without them; a component dark against it by the detector's own rule is
// filled (with a 2 S px margin) from the closing if it has nmin..D3_NMAX px (x S^2), a bounding box
// aspect <= 1.6, fills >= 55 % of it, and the wall around it is >= 3 D3_SIG_MIN above black (the
// sofa, corners and other dim areas are left alone). Thin things (strings, cables, edges) and
// elongated ones stay in the background. Returns the number of blobs filled; their centres go to
// cu/cv (up to nmax). Call after det3_learn_finish.
// running max (mx) or min over a window of 2R+1 along one line of n values (van Herk / Gil-Werman:
// 3 comparisons per value whatever R); the window is clipped at the ends. buf: 3 (n + 4R + 2) bytes.
static inline void d3_line_ext(const uint8_t *in, int step, uint8_t *out, int ostep, int n, int R, int mx, uint8_t *buf) {
    const int w = 2 * R + 1, m = (n + 2 * R + w - 1) / w * w;
    uint8_t *p = buf, *g = buf + m, *h = buf + 2 * m, pad = mx ? 0 : 255;
    for (int i = 0; i < m; i++) p[i] = i >= R && i < R + n ? in[(size_t)(i - R) * step] : pad;
    for (int b0 = 0; b0 < m; b0 += w) {
        g[b0] = p[b0];
        for (int i = b0 + 1; i < b0 + w; i++) g[i] = mx ? (p[i] > g[i - 1] ? p[i] : g[i - 1]) : (p[i] < g[i - 1] ? p[i] : g[i - 1]);
        h[b0 + w - 1] = p[b0 + w - 1];
        for (int i = b0 + w - 2; i >= b0; i--) h[i] = mx ? (p[i] > h[i + 1] ? p[i] : h[i + 1]) : (p[i] < h[i + 1] ? p[i] : h[i + 1]);
    }
    for (int i = 0; i < n; i++) {                    // window p[i .. i + 2R]
        uint8_t x = h[i], y = g[i + w - 1];
        out[(size_t)i * ostep] = mx ? (x > y ? x : y) : (x < y ? x : y);
    }
}
static inline void d3_ext(const uint8_t *src, uint8_t *dst, uint8_t *tmp, int W, int H, int R, int mx) {
    int L = W > H ? W : H;
    uint8_t *buf = d3_alloc((size_t)3 * (L + 4 * R + 2));
    for (int y = 0; y < H; y++) d3_line_ext(src + (size_t)y * W, 1, tmp + (size_t)y * W, 1, W, R, mx, buf);
    for (int x = 0; x < W; x++) d3_line_ext(tmp + x, W, dst + x, W, H, R, mx, buf);
    free(buf);
}
static inline int det3_fill_static(det3_t *d, double *cu, double *cv, int nmax) {
    const int W = d->W, H = d->H, S = d->S, R = 12 * S, M = 2 * S;
    const size_t n = (size_t)W * H;
    uint8_t *a = d3_alloc(n), *c = d3_alloc(n), *m = d3_alloc(n);
    d3_ext(d->bg, a, m, W, H, R, 1);                 // dilate
    d3_ext(a, c, m, W, H, R, 0);                     // then erode: the closing
    for (size_t i = 0; i < n; i++) {
        int sig = c[i] - d->black;
        m[i] = sig >= 3 * D3_SIG_MIN && d->bg[i] < d->black + sig * d->ratio / 100;
    }
    int32_t *L = d->stack;                           // free between detections
    int filled = 0;
    for (size_t i0 = 0; i0 < n; i0++) {
        if (m[i0] != 1) continue;
        int len = 0, head = 0, x0 = W, x1 = -1, y0 = H, y1 = -1;
        double sx = 0, sy = 0;
        m[i0] = 2;
        L[len++] = (int32_t)i0;
        while (head < len) {
            int i = L[head++], x = i % W, y = i / W;
            if (x < x0) x0 = x;
            if (x > x1) x1 = x;
            if (y < y0) y0 = y;
            if (y > y1) y1 = y;
            sx += x; sy += y;
            const int nb[4] = {x > 0 ? i - 1 : -1, x < W - 1 ? i + 1 : -1, y > 0 ? i - W : -1, y < H - 1 ? i + W : -1};
            for (int k = 0; k < 4; k++)
                if (nb[k] >= 0 && m[nb[k]] == 1) { m[nb[k]] = 2; L[len++] = nb[k]; }
        }
        int w = x1 - x0 + 1, h = y1 - y0 + 1, lo = w < h ? w : h, hi = w < h ? h : w;
        if (len < d->nmin * S * S || len > D3_NMAX * S * S || hi > 1.6 * lo || len < 0.55 * w * h) continue;
        for (int y = y0 - M < 0 ? 0 : y0 - M; y <= (y1 + M >= H ? H - 1 : y1 + M); y++)
            for (int x = x0 - M < 0 ? 0 : x0 - M; x <= (x1 + M >= W ? W - 1 : x1 + M); x++) {
                size_t i = (size_t)y * W + x;
                if (d->bg[i] < c[i]) d->bg16[i] = (uint16_t)(c[i] << 4);
            }
        if (filled < nmax) { cu[filled] = sx / len; cv[filled] = sy / len; }
        filled++;
    }
    free(a); free(c); free(m);
    if (filled) det3_refresh_all(d);
    return filled;
}

// The laser dot (laser always on) parked in view while the background is learned: small bright blobs
// out of the learned background. The grey opening (square, half size 12 S px) is the scene without
// them; a component more than 1.5x the opening above black (det3_update's bright_out rule) whose
// bounding box fits in 2R+1 px and whose peak is >= D3_BRIGHT is filled (2 S px margin) from the opening. Lamps and long bright
// edges are wider and stay. Returns the number filled; centres to cu/cv (up to nmax).
static inline int det3_fill_bright(det3_t *d, double *cu, double *cv, int nmax) {
    const int W = d->W, H = d->H, S = d->S, R = 12 * S, M = 2 * S, bk = d->black;
    const size_t n = (size_t)W * H;
    uint8_t *a = d3_alloc(n), *o = d3_alloc(n), *m = d3_alloc(n);
    d3_ext(d->bg, a, m, W, H, R, 0);                 // erode
    d3_ext(a, o, m, W, H, R, 1);                     // then dilate: the opening
    for (size_t i = 0; i < n; i++) m[i] = 2 * (d->bg[i] - bk) > 3 * (o[i] - bk) + 2 * D3_SIG_MIN;
    int32_t *L = d->stack;
    int filled = 0;
    for (size_t i0 = 0; i0 < n; i0++) {
        if (m[i0] != 1) continue;
        int len = 0, head = 0, x0 = W, x1 = -1, y0 = H, y1 = -1, peak = 0;
        double sx = 0, sy = 0;
        m[i0] = 2;
        L[len++] = (int32_t)i0;
        while (head < len) {
            int i = L[head++], x = i % W, y = i / W;
            if (x < x0) x0 = x;
            if (x > x1) x1 = x;
            if (y < y0) y0 = y;
            if (y > y1) y1 = y;
            if (d->bg[i] > peak) peak = d->bg[i];
            sx += x; sy += y;
            const int nb[4] = {x > 0 ? i - 1 : -1, x < W - 1 ? i + 1 : -1, y > 0 ? i - W : -1, y < H - 1 ? i + W : -1};
            for (int k = 0; k < 4; k++)
                if (nb[k] >= 0 && m[nb[k]] == 1) { m[nb[k]] = 2; L[len++] = nb[k]; }
        }
        // the dot's core is bright (saturated in SLOW); dim small highlights of the scene stay
        if (peak < D3_BRIGHT || x1 - x0 + 1 > 2 * R + 1 || y1 - y0 + 1 > 2 * R + 1) continue;
        for (int y = y0 - M < 0 ? 0 : y0 - M; y <= (y1 + M >= H ? H - 1 : y1 + M); y++)
            for (int x = x0 - M < 0 ? 0 : x0 - M; x <= (x1 + M >= W ? W - 1 : x1 + M); x++) {
                size_t i = (size_t)y * W + x;
                if (d->bg[i] > o[i]) d->bg16[i] = (uint16_t)(o[i] << 4);
            }
        if (filled < nmax) { cu[filled] = sx / len; cv[filled] = sy / len; }
        filled++;
    }
    free(a); free(o); free(m);
    if (filled) det3_refresh_all(d);
    return filled;
}

// ---------------------------------------------------------------- running background
// Fold rows [y0, y1) of img into the background, except inside the boxes ex[0..nex).
static inline void det3_update(det3_t *d, const uint8_t *img, int y0, int y1, const d3box_t *ex, int nex) {
    const int W = d->W, sh = d->shift, dsh = d->dark_shift;
    const int rs = 1 << (sh - 1), rd = 1 << (dsh - 1);
    if (y0 < 0) y0 = 0;
    if (y1 > d->H) y1 = d->H;
    for (int y = y0; y < y1; y++) {
        int any = 0;
        for (int k = 0; k < nex; k++)
            if (y >= ex[k].y0 && y < ex[k].y1) {
                if (!any) memset(d->skip, 0, W);
                any = 1;
                int a = ex[k].x0 < 0 ? 0 : ex[k].x0, b = ex[k].x1 > W ? W : ex[k].x1;
                if (b > a) memset(d->skip + a, 1, b - a);
            }
        uint16_t *b = d->bg16 + (size_t)y * W;
        const uint8_t *p = img + (size_t)y * W, *t = d->thr + (size_t)y * W;
        const int bk16 = d->black << 4, nz16 = (2 * D3_SIG_MIN) << 4;
        for (int x = 0; x < W; x++) {
            if (any && d->skip[x]) continue;
            // laser always on (bright_out): a pixel more than 1.5x the background above black is the
            // laser dot (or its halo) and stays out. Learned, it would turn into a dark "ghost" blob
            // once the dot moves on (dark: < 50 % of the background above black).
            if (d->bright_out && 2 * ((p[x] << 4) - bk16) > 3 * (b[x] - bk16) + nz16) continue;
            int diff = (p[x] << 4) - b[x];
            b[x] += p[x] < t[x] ? (diff + rd) >> dsh : (diff + rs) >> sh;
        }
    }
}

// ---------------------------------------------------------------- flicker
// The frame's brightness against the background: median of p / bg on a sparse grid of rows
// [y0, y1), where the background is usable (24..199, not masked). 1.0 if too few samples.
static inline double det3_gain(const det3_t *d, const uint8_t *p, int y0, int y1) {
    uint32_t hist[512];
    memset(hist, 0, sizeof hist);
    uint32_t n = 0;
    int sx = 8 * d->S, sy = 4 * d->S;
    for (int y = y0 + sy / 2; y < y1; y += sy)
        for (int x = sx / 2; x < d->W; x += sx) {
            size_t i = (size_t)y * d->W + x;
            int b = d->bg[i];
            if (b < 24 || b >= D3_BRIGHT || d->near[i]) continue;
            int r = (int)(256.0 * p[i] / b + 0.5);
            hist[r > 511 ? 511 : r]++;
            n++;
        }
    if (n < 50) return 1.0;
    uint32_t acc = 0;
    for (int r = 0; r < 512; r++)
        if ((acc += hist[r]) * 2 >= n) return r / 256.0 > 0.3 ? r / 256.0 : 1.0;
    return 1.0;
}

// ---------------------------------------------------------------- detection
static inline void d3_new_stamp(det3_t *d) {
    if (++d->cur == 0) { memset(d->stamp, 0, (size_t)d->W * d->H * 2); d->cur = 1; }
}
static inline int64_t d3_darkness(const d3blob_t *b) { return (int64_t)b->st - (int64_t)b->sp; }

static inline d3blob_t d3_fill(det3_t *d, const uint8_t *p, int i) {
    const int W = d->W, x0w = d->wx0, x1w = d->wx1, y0w = d->wy0, y1w = d->wy1;
    const uint8_t *thr = d->cthr;
    const double sr2 = (double)D3_SPOT_R * d->S * D3_SPOT_R * d->S;
    d3blob_t b = {.x0 = W, .y0 = d->H, .x1 = -1, .y1 = -1};
    int sp = 0;
    int32_t *stack = d->stack;
    uint16_t *stamp = d->stamp, cur = d->cur;
    stack[sp++] = i; stamp[i] = cur;
    while (sp) {
        int j = stack[--sp], x = j % W, y = j / W;
        b.n++; b.sx += x; b.sy += y; b.sp += p[j]; b.st += thr[j];
        if (d->spot_x >= 0 && !b.touch) {
            double dx = x - d->spot_x, dy = y - d->spot_y;
            b.touch = dx * dx + dy * dy <= sr2;
        }
        b.sxx += (uint64_t)x * x; b.syy += (uint64_t)y * y; b.sxy += (int64_t)x * y;
        if (x < b.x0) b.x0 = x;
        if (x > b.x1) b.x1 = x;
        if (y < b.y0) b.y0 = y;
        if (y > b.y1) b.y1 = y;
        b.ce[0] += x == x0w && x0w > 0;
        b.ce[1] += x == x1w - 1 && x1w < W;
        b.ce[2] += y == y0w && y0w > 0;
        b.ce[3] += y == y1w - 1 && y1w < d->H;
#define D3_PUSH(k) if (stamp[k] != cur && p[k] < thr[k]) { stamp[k] = cur; stack[sp++] = k; }
        if (x > x0w) D3_PUSH(j - 1)
        if (x < x1w - 1) D3_PUSH(j + 1)
        if (y > y0w) D3_PUSH(j - W)
        if (y < y1w - 1) D3_PUSH(j + W)
#undef D3_PUSH
    }
    return b;
}
static inline int d3_cut(const det3_t *d, const d3blob_t *b) {
    int thin = d->cut_thin * d->S;
    return b->ce[0] > thin || b->ce[1] > thin || b->ce[2] > thin || b->ce[3] > thin;
}
static inline void d3_add(det3_t *d, double u, double v, uint32_t n, int64_t dk, int kind, int cut) {
    if (d->ndet < D3_NDET) d->det[d->ndet++] = (d3det_t){u, v, n, dk, kind, cut};
}

static inline void d3_pass(det3_t *d, const uint8_t *p, const uint8_t *map, uint32_t nmin, uint32_t spot_nmin,
                           int kind, int merge) {
    const int W = d->W, S = d->S;
    int first = d->ndet;
    d->cthr = map;
    d3_new_stamp(d);
    for (int y = d->wy0; y < d->wy1; y++) {
        const uint8_t *pr = p + (size_t)y * W, *tr = map + (size_t)y * W;
        for (int xs = d->wx0; xs < d->wx1; xs += 32) {
            int xe = xs + 32 < d->wx1 ? xs + 32 : d->wx1;
            uint8_t any = 0;
            for (int x = xs; x < xe; x++) any |= pr[x] < tr[x];
            if (!any) continue;
            for (int x = xs; x < xe; x++) {
                int i = y * W + x;
                if (p[i] >= map[i] || d->stamp[i] == d->cur) continue;
                d3blob_t b = d3_fill(d, p, i);
                uint32_t need = b.touch && spot_nmin < nmin ? spot_nmin : nmin;
                if (b.n < need || b.n > (uint32_t)D3_NMAX * S * S) continue;
                double nb = (double)b.n * d->black;       // darkness test above the black level
                if ((double)b.sp - nb >= ((double)b.st - nb) * (double)d->dark_max) continue;
                double u = (double)b.sx / b.n, v = (double)b.sy / b.n;
                if (merge) {
                    int nearby = 0;
                    double mr = (double)D3_MERGE_R * S;
                    for (int k = 0; k < first && !nearby; k++)
                        if (d->det[k].kind == 1) {
                            double du = u - d->det[k].u, dv = v - d->det[k].v;
                            nearby = du * du + dv * dv <= mr * mr;
                        }
                    if (nearby) continue;
                }
                d3_add(d, u, v, b.n, d3_darkness(&b), kind, d3_cut(d, &b));
            }
        }
    }
}
static inline void d3_streaks(det3_t *d, const uint8_t *p) {
    const int W = d->W, S = d->S;
    const int first = d->ndet;
    double sx_ = d->spot_x;
    d->spot_x = -1;
    d->cthr = d->thr3;
    d3_new_stamp(d);
    for (int y = d->wy0; y < d->wy1; y++) {
        const uint8_t *pr = p + (size_t)y * W, *tr = d->thr3 + (size_t)y * W;
        for (int xs = d->wx0; xs < d->wx1; xs += 32) {
            int xe = xs + 32 < d->wx1 ? xs + 32 : d->wx1;
            uint8_t any = 0;
            for (int x = xs; x < xe; x++) any |= pr[x] < tr[x];
            if (!any) continue;
            for (int x = xs; x < xe; x++) {
                int i = y * W + x;
                if (p[i] >= d->thr3[i] || d->stamp[i] == d->cur) continue;
                d3blob_t b = d3_fill(d, p, i);
                int small = d->small_streaks && b.n >= 160 && b.n < (uint32_t)D3_STREAK_NMIN * S * S;
                int large = !first && b.n >= (uint32_t)D3_STREAK_NMIN * S * S && b.n <= (uint32_t)D3_STREAK_NMAX * S * S;
                if (!small && !large) continue;
                double n = b.n, mx = b.sx / n, my = b.sy / n;
                double cxx = b.sxx / n - mx * mx, cyy = b.syy / n - my * my, cxy = b.sxy / n - mx * my;
                double h = sqrt((cxx - cyy) * (cxx - cyy) / 4 + cxy * cxy);
                double l1 = (cxx + cyy) / 2 + h, l2 = (cxx + cyy) / 2 - h;
                if (l2 <= 0) continue;
                double L = sqrt(12 * l1), Wd = sqrt(12 * l2), fillr = n / (L * Wd);
                double contrast = (double)d3_darkness(&b) / n;
                if (small) {
                    // 40 mm ball at ~2 m, full-frame exposure. Its dark core
                    // can disappear entirely. Use the existing 80% pass,
                    // requiring a compact, filled streak (not a shadow edge
                    // or a ring left by the laser). All dimensions in acam px.
                    if (L < 16 || L > 60 || Wd < 9 || Wd > 22 || L < 1.35 * Wd ||
                        fillr < 0.84 || fillr > 1.2 || contrast < 3) continue;
                    // Prefer an existing dark-core centroid for the same ball.
                    int duplicate = 0;
                    for (int k = 0; k < first; k++)
                        if (hypot(d->det[k].u - mx, d->det[k].v - my) < L / 2) { duplicate = 1; break; }
                    if (duplicate) continue;
                } else if (L / Wd < D3_STREAK_ELONG || Wd < D3_STREAK_WMIN * S || Wd > D3_STREAK_WMAX * S ||
                    L > D3_STREAK_LMAX * S || fillr < D3_STREAK_FILL_MIN || fillr > D3_STREAK_FILL_MAX ||
                    contrast < D3_STREAK_CONTRAST)
                    continue;
                d3_add(d, mx, my, b.n, d3_darkness(&b), 3, d3_cut(d, &b));
            }
        }
    }
    d->spot_x = sx_;
}

// Blobs inside [x0, x1) x [y0, y1) (clipped to the frame), darkest first, in d->det[0..ndet).
static inline int det3_detect(det3_t *d, const uint8_t *p, int x0, int y0, int x1, int y1) {
    d->wx0 = x0 < 0 ? 0 : x0; d->wy0 = y0 < 0 ? 0 : y0;
    d->wx1 = x1 > d->W ? d->W : x1; d->wy1 = y1 > d->H ? d->H : y1;
    d->ndet = 0;
    if (d->wx0 >= d->wx1 || d->wy0 >= d->wy1) return 0;
    int S2 = d->S * d->S;
    d3_pass(d, p, d->thr, (uint32_t)d->nmin * S2, (uint32_t)D3_SPOT_NMIN * S2, 1, 0);
    d3_pass(d, p, d->thr2, (uint32_t)D3_CORE_NMIN * S2, (uint32_t)D3_CORE_SPOT_NMIN * S2, 2, 1);
    if (!d->ndet || d->small_streaks) d3_streaks(d, p);
    for (int i = 1; i < d->ndet; i++) {
        d3det_t t = d->det[i];
        int j = i;
        while (j > 0 && d->det[j - 1].dk < t.dk) { d->det[j] = d->det[j - 1]; j--; }
        d->det[j] = t;
    }
    return d->ndet;
}

// ---------------------------------------------------------------- per-axis constant-acceleration filter
// (aimcam_crop's target filter: position, speed, acceleration; white jerk PSD q)
typedef struct { double x[3], P[3][3]; } d3kf_t;
static inline void d3kf_init(d3kf_t *k, double z, double r, double sv, double sa) {
    memset(k, 0, sizeof *k);
    k->x[0] = z;
    k->P[0][0] = r; k->P[1][1] = sv * sv; k->P[2][2] = sa * sa;
}
static inline void d3kf_predict(d3kf_t *k, double dt, double q) {
    double F[3][3] = {{1, dt, dt * dt / 2}, {0, 1, dt}, {0, 0, 1}}, FP[3][3], x[3];
    for (int i = 0; i < 3; i++) x[i] = F[i][0] * k->x[0] + F[i][1] * k->x[1] + F[i][2] * k->x[2];
    memcpy(k->x, x, sizeof x);
    for (int i = 0; i < 3; i++)
        for (int j = 0; j < 3; j++) FP[i][j] = F[i][0] * k->P[0][j] + F[i][1] * k->P[1][j] + F[i][2] * k->P[2][j];
    double d2 = dt * dt, d3 = d2 * dt, d4 = d3 * dt, d5 = d4 * dt;
    double Q[3][3] = {{d5 / 20, d4 / 8, d3 / 6}, {d4 / 8, d3 / 3, d2 / 2}, {d3 / 6, d2 / 2, dt}};
    for (int i = 0; i < 3; i++)
        for (int j = 0; j < 3; j++)
            k->P[i][j] = FP[i][0] * F[j][0] + FP[i][1] * F[j][1] + FP[i][2] * F[j][2] + q * Q[i][j];
}
static inline void d3kf_update(d3kf_t *k, double z, double r) {
    double S = k->P[0][0] + r, K[3], y = z - k->x[0];
    for (int i = 0; i < 3; i++) K[i] = k->P[i][0] / S;
    for (int i = 0; i < 3; i++) k->x[i] += K[i] * y;
    double P0[3];
    for (int j = 0; j < 3; j++) P0[j] = k->P[0][j];
    for (int i = 0; i < 3; i++)
        for (int j = 0; j < 3; j++) k->P[i][j] -= K[i] * P0[j];
}
// second-order Taylor of the state dt ahead (= the filter's prediction) and its variance
static inline double d3kf_at(const d3kf_t *k, double dt, double q, double *var) {
    d3kf_t t = *k;
    d3kf_predict(&t, dt, q);
    if (var) *var = t.P[0][0];
    return t.x[0];
}

#endif
