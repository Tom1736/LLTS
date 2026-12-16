// det3_snap: run det3.h's detector over acam's snapshots (acam -O, follow3d_dual.py --snap) offline,
// to try detector changes on recorded pixels. Each frame is scaled by its recorded brightness (the
// frame line's gain, as acam does) and searched in its recorded window, against the latest
// background record before it (thresholds rebuilt from it: the running background between records
// isn't saved, so results differ a little from the live run's). Two detector settings side by side:
// -c N sets the edge contact a blob may have and not be cut (cut_thin, px at S = 1) of the second
// run; by default the first uses 0 (any contact cuts: the rule before 2026-12-15).
// Output, one line per frame: seq k0 k1 [u v px]*k1   (k0, k1: uncut blobs with cut_thin 0 and -c)
// -s compares the existing and small-streak detectors with identical cut_thin (-c).
// usage: det3_snap [-s] [-c 6] [-b 16] [-r 50] [-m 12] [-d 0.8] file.snap > out.txt
// build: gcc -O2 -Wall -o det3_snap det3_snap.c -lm
#include <getopt.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "det3.h"

#define W 1280
#define H 800

typedef struct {
    char magic[4];
    uint16_t kind, w, y0, h;
    uint32_t seq;
    int64_t ts;
    uint32_t line_len, reserved;
} hdr_t;

static int uncut(const det3_t *d) {
    int k = 0;
    for (int i = 0; i < d->ndet; i++) k += !d->det[i].cut;
    return k;
}

int main(int argc, char **argv) {
    int streaks = 0, cut_thin = D3_CUT_THIN, black = 16, ratio = 50, nmin = 12, o;
    double dark_max = 0.8;
    while ((o = getopt(argc, argv, "sc:b:r:m:d:")) != -1) switch (o) {
        case 's': streaks = 1; break;
        case 'c': cut_thin = atoi(optarg); break;
        case 'b': black = atoi(optarg); break;
        case 'r': ratio = atoi(optarg); break;
        case 'm': nmin = atoi(optarg); break;
        case 'd': dark_max = atof(optarg); break;
        default: fprintf(stderr, "usage: det3_snap [-s] [-c 6] [-b 16] [-r 50] [-m 12] [-d 0.8] file.snap\n"); return 1;
    }
    if (optind >= argc) { fprintf(stderr, "no file\n"); return 1; }
    FILE *f = fopen(argv[optind], "rb");
    if (!f) { perror(argv[optind]); return 1; }
    static det3_t D;
    det3_init(&D, W, H, 2);
    D.black = black; D.ratio = ratio; D.nmin = nmin; D.dark_max = (float)dark_max;
    static uint8_t img[W * H], buf[W * H];
    char line[1024];
    int have_bg = 0;
    long nfr = 0;
    hdr_t hd;
    while (fread(&hd, sizeof hd, 1, f) == 1) {
        if (memcmp(hd.magic, "ASN1", 4) || hd.w != W || hd.y0 + hd.h > H) { fprintf(stderr, "bad record\n"); break; }
        if (hd.line_len >= sizeof line) { fprintf(stderr, "bad line length\n"); return 1; }
        if (fread(line, 1, hd.line_len, f) != hd.line_len) break;
        line[hd.line_len] = 0;
        if (fread(buf, 1, (size_t)W * hd.h, f) != (size_t)W * hd.h) break;
        if (hd.kind == 1) {                       // background: thresholds from it
            det3_learn_reset(&D, 1);
            det3_learn_add(&D, buf, 0, H, 0);
            det3_learn_finish(&D);
            det3_refresh_all(&D);
            have_bg = 1;
            continue;
        }
        if (!have_bg) continue;
        // the frame line: ... k [u v px]*k y0 h gain trk tu tv tr flag miss since wx0 wy0 wx1 wy1 ...
        char *tok[256];
        int nt = 0;
        char tmp[1024];
        strcpy(tmp, line);
        for (char *s = strtok(tmp, " \n"); s && nt < 256; s = strtok(NULL, " \n")) tok[nt++] = s;
        if (nt < 15) continue;
        int k = atoi(tok[14]), e = 15 + 3 * k;
        if (nt < e + 14) continue;
        double g = atof(tok[e + 2]);
        int wx0 = atoi(tok[e + 10]), wy0 = atoi(tok[e + 11]), wx1 = atoi(tok[e + 12]), wy1 = atoi(tok[e + 13]);
        if (wx1 <= wx0 || wy1 <= wy0) { wx0 = 0; wx1 = W; wy0 = hd.y0; wy1 = hd.y0 + hd.h; }   // not searched: the band
        if (wy0 < hd.y0) wy0 = hd.y0;
        if (wy1 > hd.y0 + hd.h) wy1 = hd.y0 + hd.h;
        uint8_t lut[256];
        for (int v = 0; v < 256; v++) {
            int q = g > 0.02 ? (int)lround(black + (v - black) / g) : v;   // flagged frames too: searched here
            lut[v] = q < 0 ? 0 : q > 255 ? 255 : q;
        }
        for (int y = 0; y < hd.h; y++)
            for (int x = 0; x < W; x++) img[(hd.y0 + y) * W + x] = lut[buf[y * W + x]];
        D.spot_x = D.spot_y = -1;
        D.small_streaks = 0;
        D.cut_thin = streaks ? cut_thin : 0;
        det3_detect(&D, img, wx0, wy0, wx1, wy1);
        int k0 = uncut(&D);
        D.small_streaks = streaks && hd.h == H && nt >= e + 18 && atof(tok[e + 17]) > 2500;
        D.cut_thin = cut_thin;
        det3_detect(&D, img, wx0, wy0, wx1, wy1);
        int k1 = uncut(&D);
        printf("%u %d %d", hd.seq, k0, k1);
        for (int i = 0; i < D.ndet; i++)
            if (!D.det[i].cut) printf(" %.2f %.2f %u", D.det[i].u, D.det[i].v, D.det[i].n);
        printf("\n");
        nfr++;
    }
    fprintf(stderr, "%ld frames\n", nfr);
    return 0;
}
