// Frame sync for the tracking cameras: lock the OV9281's frame starts to the shared 10 Hz
// reference pulse, and give every frame a label that both Pis compute the same way.
// Header-only. Same method and constants as tools/sync/camsync.c (measured there, see
// docs/test-reports/frame-sync-2026-11-03.md); camsync stays the reference tool for tests.
//
// Reference: rising edges on a GPIO (kernel timestamps, CLOCK_MONOTONIC). The Pi 4B makes the
// pulse (tools/sync/pulse.sh) and both Pis read it on GPIO17.
// Steering: a vblank written after frame n sets the interval n+1 -> n+2. Each frame the phase
// error of frame n+1 is predicted and the vblank for n+1 -> n+2 removes FS_G of it.
// Label: frame m (0..N-1) after edge k, where N = fps / pulse_hz. The edge is given as its
// CLOCK_REALTIME in us. The Pis' realtime clocks agree to a few ms (NTP), the edges are 100 ms
// apart, so a receiver matches frames by "same m and edge times within 50 ms".
#ifndef FRAMESYNC_H
#define FRAMESYNC_H

#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <time.h>

#define FS_LINE_NS (1530 / 0.192)  // 640x400 and 1280x800: HTS 1530 px at 192 MHz
#define FS_SLACK 20                // lines the loop may shorten a frame by
#define FS_G 0.5
#define FS_EDGE_A 0.3
#define FS_EDGE_B 0.05
#define FS_EDGE_OUTLIER 300e3      // ns
#define FS_LOCK_US 50.0
#define FS_LOCK_FRAMES 10

typedef struct {
    int N, H, v0, vb_min, vb_max;
    double tp_nom, off;            // ns
    int64_t t0, real_minus_mono;   // ns
    // edge grid
    int nedge, outl;
    double e_hat, tp_hat;          // ns, relative to t0
    int64_t last_edge;
    // steering
    double L;
    int reg, reg_lag, inlock, nf;
    int64_t prev_ts;
    uint32_t prev_seq;
} fsync_t;

typedef struct {
    int ref_ok, locked;
    double e_us;                   // phase error of this frame
    long long edge_rt_us;          // realtime of the edge this frame belongs to, -1 if no reference
    int m;                         // frame number after that edge, 0..N-1
} fs_label_t;

static inline int64_t fs_now(clockid_t c) {
    struct timespec t;
    clock_gettime(c, &t);
    return t.tv_sec * 1000000000ll + t.tv_nsec;
}

// v0 = nominal vblank for fps; vb_min from the exposure (exposure + 30 - H, at least 56).
static inline int fs_init(fsync_t *s, double fps, double pulse_hz, int H, int v0, int vb_min) {
    *s = (fsync_t){0};
    s->N = (int)lround(fps / pulse_hz);
    if (s->N < 1 || fabs(s->N * pulse_hz - fps) > 1e-6 * fps) return -1;
    s->H = H; s->v0 = v0; s->vb_min = vb_min;
    s->tp_nom = 1e9 / pulse_hz;
    double T = s->tp_nom / s->N;
    s->off = 0.35 * T;
    s->vb_max = v0 + (int)lround(T / FS_LINE_NS);
    s->L = FS_LINE_NS;
    s->reg = s->reg_lag = v0;
    s->t0 = fs_now(CLOCK_MONOTONIC);
    s->real_minus_mono = fs_now(CLOCK_REALTIME) - s->t0;
    return 0;
}

static inline void fs_edge(fsync_t *s, int64_t ts_abs) {
    double ts = ts_abs - s->t0;
    s->last_edge = ts_abs;
    if (s->nedge == 0) { s->e_hat = ts; s->tp_hat = s->tp_nom; s->nedge = 1; return; }
    int64_t n = llround((ts - s->e_hat) / s->tp_hat);
    if (n < 1) n = 1;
    double pred = s->e_hat + n * s->tp_hat, r = ts - pred;
    if (s->nedge >= 4 && fabs(r) > FS_EDGE_OUTLIER) {
        if (++s->outl >= 3) { s->e_hat = ts; s->tp_hat = s->tp_nom; s->nedge = 1; s->outl = 0; }
        return;
    }
    s->outl = 0;
    if (s->nedge < 4) { s->tp_hat = (ts - s->e_hat) / n; s->e_hat = ts; }
    else { s->e_hat = pred + FS_EDGE_A * r; s->tp_hat += FS_EDGE_B * r / n; }
    s->nedge++;
}

// Call once per dequeued frame. Returns the vblank to write now, or -1 for no change.
static inline int fs_frame(fsync_t *s, int64_t ts_abs, uint32_t seq, fs_label_t *lab) {
    *lab = (fs_label_t){.edge_rt_us = -1, .e_us = NAN};
    int gap = s->nf && seq != s->prev_seq + 1;
    int v_a = s->reg_lag, v_b = s->reg;
    if (s->nf && !gap) {                        // learn the line time from undisturbed intervals
        double lo = (ts_abs - s->prev_ts) / (v_a + s->H + 0.95);
        if (fabs(lo / s->L - 1) < 3e-4) s->L += 0.02 * (lo - s->L);
    }
    int v_c = s->v0;
    lab->ref_ok = s->nedge >= 4 && ts_abs - s->last_edge < 3 * s->tp_hat;
    if (lab->ref_ok) {
        double T = s->tp_hat / s->N, d = (ts_abs - s->t0) - s->e_hat - s->off;
        int64_t m = (int64_t)floor(d / T + 0.5);
        double e = d - m * T;
        lab->e_us = e / 1e3;
        s->inlock = fabs(e) < FS_LOCK_US * 1e3 ? s->inlock + 1 : 0;
        lab->locked = s->inlock >= FS_LOCK_FRAMES;
        // canonical label: m in 0..N-1, the edge moved along with it
        int64_t k = (int64_t)floor((double)m / s->N);
        lab->m = (int)(m - k * s->N);
        lab->edge_rt_us = llround((s->e_hat + k * s->tp_hat + s->t0 + s->real_minus_mono) / 1e3);
        double e1 = e + (v_b + s->H + 0.95) * s->L - T;   // phase of frame n+1, fixed by v_b
        e1 -= T * floor(e1 / T + 0.5);
        v_c = (int)lround((T - FS_G * e1) / s->L - s->H - 0.95);
        if (v_c < s->vb_min) v_c = s->vb_min;
        if (v_c > s->vb_max) v_c = s->vb_max;
    }
    s->reg_lag = s->reg;
    s->prev_ts = ts_abs; s->prev_seq = seq; s->nf++;
    if (v_c == s->reg) return -1;
    s->reg = v_c;
    return v_c;
}

// Time from the reference edge a frame belongs to (the edge fs_frame labels it with) to the frame's
// timestamp, ns; -1 without a reference. Both Pis see the same physical edge, so a receiver puts
// another Pi's frame on its own clock as  own edge time + this  (follow3d_dual.py).
static inline double fs_since_edge_ns(const fsync_t *s, int64_t ts_abs) {
    if (!(s->nedge >= 4 && ts_abs - s->last_edge < 3 * s->tp_hat)) return -1;
    double T = s->tp_hat / s->N, d = (ts_abs - s->t0) - s->e_hat - s->off;
    int64_t m = (int64_t)floor(d / T + 0.5), k = (int64_t)floor((double)m / s->N);
    return (double)(ts_abs - s->t0) - (s->e_hat + k * s->tp_hat);
}

// For a camera that only reads the pulse and doesn't lock its frames to it (acam.c, whose frame
// period changes with its mode): ns from the latest edge at or before the frame's timestamp, and that
// edge's realtime in us (*edge_rt_us); -1 (and *edge_rt_us = -1) without a reference. Only fs_edge is
// used on such an fsync_t (fs_init with any fps that is a multiple of pulse_hz).
static inline double fs_since_last_edge_ns(const fsync_t *s, int64_t ts_abs, long long *edge_rt_us) {
    *edge_rt_us = -1;
    if (!(s->nedge >= 4 && ts_abs - s->last_edge < 3 * s->tp_hat)) return -1;
    double d = (double)(ts_abs - s->t0) - s->e_hat;
    double k = floor(d / s->tp_hat), edge = s->e_hat + k * s->tp_hat;
    *edge_rt_us = llround((edge + s->t0 + s->real_minus_mono) / 1e3);
    return d - k * s->tp_hat;
}

#endif
