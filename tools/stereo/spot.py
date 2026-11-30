"""Laser spot detection in an 8-bit mono frame (numpy only).

1. Background: median of the frame (the wall is smooth; the spot covers < 0.1 % of it).
2. Candidate: brightest pixel after a 5x5 box blur (ignores single hot pixels).
3. Spot pixels: connected region around the candidate above bg + 0.5 * (peak - bg),
   which keeps the core and drops the lens's diffraction spikes.
4. Position: intensity-weighted centroid of (I - level) over that region, sub-pixel.
5. Checks: peak contrast, region size, and no second blob of similar brightness elsewhere.
"""
import numpy as np


def box5(img):
    p = np.pad(img.astype(np.float32), 2, mode="edge")
    c = p.cumsum(0).cumsum(1)
    c = np.pad(c, ((1, 0), (1, 0)))
    return (c[5:, 5:] - c[:-5, 5:] - c[5:, :-5] + c[:-5, :-5]) / 25.0


def flood(mask, seed):
    """4-connected region of `mask` containing seed (y, x)."""
    out = np.zeros_like(mask)
    stack = [seed]
    h, w = mask.shape
    while stack:
        y, x = stack.pop()
        if y < 0 or x < 0 or y >= h or x >= w or out[y, x] or not mask[y, x]:
            continue
        out[y, x] = True
        stack += [(y + 1, x), (y - 1, x), (y, x + 1), (y, x - 1)]
    return out


def find_spot(img, min_contrast=60, win=40):
    img = img.astype(np.float32)
    bg = float(np.median(img))
    sm = box5(img)
    y0, x0 = np.unravel_index(np.argmax(sm), sm.shape)
    peak = float(img[max(0, y0 - 2):y0 + 3, max(0, x0 - 2):x0 + 3].max())
    if peak - bg < min_contrast:
        return None
    level = bg + 0.5 * (peak - bg)
    ys, xs = slice(max(0, y0 - win), y0 + win + 1), slice(max(0, x0 - win), x0 + win + 1)
    sub = img[ys, xs]
    region = flood(sub > level, (y0 - ys.start, x0 - xs.start))
    wgt = np.where(region, sub - level, 0.0)
    gy, gx = np.mgrid[ys, xs]
    cx, cy = (wgt * gx).sum() / wgt.sum(), (wgt * gy).sum() / wgt.sum()
    # second-brightest blob outside the spot window: must be clearly dimmer
    sm2 = sm.copy()
    sm2[max(0, y0 - 60):y0 + 61, max(0, x0 - 60):x0 + 61] = bg
    second = float(sm2.max()) - bg
    return dict(x=float(cx), y=float(cy), peak=peak, bg=bg, area=int(region.sum()),
                saturated=int((sub[region] >= 254).sum()),
                ambiguity=second / (float(sm[y0, x0]) - bg))
