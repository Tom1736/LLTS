// det3.h: detector v3 (aimcam_crop.c / detect_ref.py version 3) for the dual-rate pipeline
// (slowcam.c, fastcam.c). Header-only. Same detection rules as aimcam_crop, with three changes:
//
// 1. Any resolution: S = 1 at 640x400, 2 at 1280x800. Radii scale with S, pixel counts with S^2,
//    so a blob means the same physical size in both modes.
// 2. A search window: det3_detect() looks only inside [x0, x1) x [y0, y1). A blob that touches a
//    window edge which isn't the frame edge is flagged cut (it may continue outside the window).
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

typedef struct { double u, v; uint32_t n; int64_t dk; int kind, cut; } d3det_t;   // kind 1 normal, 2 core, 3 streak
typedef struct { int x0, y0, x1, y1; } d3box_t;

typedef struct {
    uint32_t n; uint64_t sx, sy, sp, st, sxx, syy; int64_t sxy; int x0, x1, y0, y1;
    int touch;
} d3blob_t;

typedef struct {
    int W, H, S;
    int ratio, black, nmin, shift, dark_shift;     // nmin at S = 1
    float dark_max;
    uint16_t *bg16;                                // running background x 16
    uint8_t *bg, *thr, *thr2, *thr3, *near, *bh, *skip;
    uint16_t *vcum, *stamp, cur;                   // vcum: bh counted down each column
    int32_t *stack, *pref;
    double spot_x, spot_y;                         // laser spot (pass-1 blobs touching it may be smaller)
    d3det_t det[D3_NDET];
    int ndet;
    int wx0, wy0, wx1, wy1;                        // window of the last det3_detect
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
        for (int x = 0; x < W; x++) {
            if (any && d->skip[x]) continue;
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
    return (b->x0 == d->wx0 && d->wx0 > 0) || (b->x1 == d->wx1 - 1 && d->wx1 < d->W) ||
           (b->y0 == d->wy0 && d->wy0 > 0) || (b->y1 == d->wy1 - 1 && d->wy1 < d->H);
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
                if (b.n < (uint32_t)D3_STREAK_NMIN * S * S || b.n > (uint32_t)D3_STREAK_NMAX * S * S) continue;
                double n = b.n, mx = b.sx / n, my = b.sy / n;
                double cxx = b.sxx / n - mx * mx, cyy = b.syy / n - my * my, cxy = b.sxy / n - mx * my;
                double h = sqrt((cxx - cyy) * (cxx - cyy) / 4 + cxy * cxy);
                double l1 = (cxx + cyy) / 2 + h, l2 = (cxx + cyy) / 2 - h;
                if (l2 <= 0) continue;
                double L = sqrt(12 * l1), Wd = sqrt(12 * l2), fillr = n / (L * Wd);
                double contrast = (double)d3_darkness(&b) / n;
                if (L / Wd < D3_STREAK_ELONG || Wd < D3_STREAK_WMIN * S || Wd > D3_STREAK_WMAX * S ||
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
    if (!d->ndet) d3_streaks(d, p);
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
