#!/usr/bin/env python3
"""
place_recognition.py - finds where the robot is on a saved map from lidar scans (no ROS in here).

How it works:
  1. The saved map is an occupancy grid (walls / free / unknown, 5 cm cells).
  2. Score field: walls are blurred a little, so a scan point near a wall still scores (1.0 / 0.65 / 0.3).
     A point landing in the middle of KNOWN FREE floor scores negative: there is nothing there on the map,
     so that pose is probably wrong. Unknown cells score 0.
  3. Coarse-to-fine search ("branch and bound" style, like Google Cartographer):
       - first every 40 cm block of the map in 5 degree steps, scored with a field where every cell holds the
         BEST value of the 40 cm block it starts. That makes the coarse score an upper limit for every finer
         pose inside the block, so the right place is not thrown away early.
       - the best blocks are split into 20 cm, 10 cm and 5 cm blocks with finer and finer headings.
  4. Recognised if the best fit (share of scan points on walls, 0..1) is high enough AND no clearly different
     place scores almost as well (corridors, symmetric rooms).
  localize_near() checks only around a known pose (e.g. where the robot was when it was switched off): fast.
"""
import math
import os
from concurrent.futures import ThreadPoolExecutor

import numpy as np

MATCH_THRESHOLD = 0.80      # best fit must be at least this to count as recognised (0..1)
AMBIGUITY_MARGIN = 0.04     # another place this close to the best score = not sure where we are

try:                        # values from settings.yaml (group "maps") when it is there
    import settings as _settings
    _M = _settings.load()["maps"]
    MATCH_THRESHOLD = _M["match_threshold"]
    AMBIGUITY_MARGIN = _M["ambiguity_margin"]
except ImportError:
    pass

MAX_POINTS = 150            # scan points used (spread evenly)
MAX_RANGE_M = 5.5
FREE_PENALTY = -0.25        # score of a point that lands on known free floor away from walls
LEVELS = (8, 4, 2, 1)       # block size in cells per search level (5 cm cells: 40, 20, 10, 5 cm)
COARSE_ANGLE_DEG = 5.0
BEAM = (400, 250, 150, 80)  # largest number of poses kept per level
COARSE_POINTS = 60          # the 40 cm stage only needs a thinned-out scan
THREADS = max(1, min(4, os.cpu_count() or 1))   # numpy works on several cores at once in threads


def _dilate(mask):
    out = mask.copy()
    out[1:, :] |= mask[:-1, :]
    out[:-1, :] |= mask[1:, :]
    out[:, 1:] |= mask[:, :-1]
    out[:, :-1] |= mask[:, 1:]
    out[1:, 1:] |= mask[:-1, :-1]
    out[:-1, :-1] |= mask[1:, 1:]
    out[1:, :-1] |= mask[:-1, 1:]
    out[:-1, 1:] |= mask[1:, :-1]
    return out


def _window_max(a, w, fill):
    """out[r, c] = max of a[r:r+w, c:c+w] (cells past the edge count as `fill`). w = power of two."""
    out = a.copy()
    s = 1
    while s < w:
        nxt = np.full_like(out, fill)
        nxt[:-s, :] = out[s:, :]
        out = np.maximum(out, nxt)
        nxt = np.full_like(out, fill)
        nxt[:, :-s] = out[:, s:]
        out = np.maximum(out, nxt)
        s *= 2
    return out


class GridMap:
    def __init__(self, data, width, height, resolution, origin_x, origin_y):
        self.w, self.h = int(width), int(height)
        self.res = float(resolution)
        self.ox, self.oy = float(origin_x), float(origin_y)
        grid = np.asarray(data, dtype=np.int16).reshape(self.h, self.w)   # row = y, column = x
        self.grid = grid
        occ = grid >= 65
        f1 = _dilate(occ)
        f2 = _dilate(f1)
        f3 = _dilate(f2)
        field = np.zeros(grid.shape, dtype=np.float32)
        field[f2] = 0.3
        field[f1] = 0.65
        field[occ] = 1.0
        self.field = field                                 # positive part only: "fit" (old score, thresholds)
        full = field.copy()
        full[(grid >= 0) & (grid < 25) & ~f3] = FREE_PENALTY
        self.full = full                                   # with the free-floor penalty: used for searching
        free = (grid >= 0) & (grid < 25) & ~f1             # where the robot can stand
        self.free = free
        self._pyr = None

    def pyramid(self):
        """Per level: (block cells, max-field, block contains a standable cell)."""
        if self._pyr is None:
            self._pyr = {w: (_window_max(self.full, w, 0.0), _window_max(self.free, w, False))
                         for w in LEVELS}
        return self._pyr

    def _lookup(self, f, xs, ys, th, px, py):
        c, s = math.cos(th), math.sin(th)
        wx = xs[:, None] + (px * c - py * s)[None, :]
        wy = ys[:, None] + (px * s + py * c)[None, :]
        ci = np.floor((wx - self.ox) / self.res).astype(np.int32)
        ri = np.floor((wy - self.oy) / self.res).astype(np.int32)
        inside = (ci >= 0) & (ci < self.w) & (ri >= 0) & (ri < self.h)
        np.clip(ci, 0, self.w - 1, out=ci)
        np.clip(ri, 0, self.h - 1, out=ri)
        return np.where(inside, f[ri, ci], 0.0).mean(axis=1)

    def score(self, xs, ys, th, px, py):
        """Fit (0..1): mean wall value under the scan points. Same meaning as before."""
        return self._lookup(self.field, xs, ys, th, px, py)

    def score_full(self, xs, ys, th, px, py):
        return self._lookup(self.full, xs, ys, th, px, py)


def prepare_scan(points_m, max_points=MAX_POINTS):
    """points_m: [(x forward, y left), ...] in metres, robot frame. Returns two numpy arrays."""
    pts = np.asarray([p for p in points_m if math.hypot(p[0], p[1]) <= MAX_RANGE_M], dtype=np.float32)
    if len(pts) == 0:
        return np.zeros(0, np.float32), np.zeros(0, np.float32)
    if len(pts) > max_points:
        pts = pts[np.linspace(0, len(pts) - 1, max_points).astype(int)]
    return pts[:, 0], pts[:, 1]


def _refine(gmap, poses, px, py, level_index, angle_step):
    """poses: list of (score, r0, c0, th) at the previous block size -> children at LEVELS[level_index]."""
    w = LEVELS[level_index]
    fmax, fmask = gmap.pyramid()[w]
    out = []
    by_angle = {}
    for _, r0, c0, th in poses:
        for dr in (0, w):
            for dc in (0, w):
                r, c = r0 + dr, c0 + dc
                if r >= gmap.h or c >= gmap.w or not fmask[r, c]:
                    continue
                for dth in (-angle_step, 0.0, angle_step):
                    by_angle.setdefault(round(th + dth, 6), []).append((r, c))
    for th, cells in by_angle.items():
        cells = list(set(cells))
        rr = np.array([p[0] for p in cells])
        cc = np.array([p[1] for p in cells])
        xs, ys = gmap.ox + cc * gmap.res, gmap.oy + rr * gmap.res        # block corner
        sc = gmap._lookup(fmax, xs, ys, th, px, py)
        out.extend((float(sc[i]), int(rr[i]), int(cc[i]), th) for i in range(len(cells)))
    out.sort(reverse=True)
    return out[:BEAM[level_index]]


def _polish(gmap, x, y, th, px, py):
    """Last touch: +-5 cm in 2.5 cm steps and +-1.2 degrees, best fit (like the old search)."""
    offs = np.arange(-0.05, 0.0501, 0.025)
    gx, gy = np.meshgrid(offs, offs)
    xs, ys = (x + gx).ravel(), (y + gy).ravel()
    best = None
    for dth in (-1.2, -0.6, 0.0, 0.6, 1.2):
        t = th + math.radians(dth)
        sc = gmap.score(xs, ys, t, px, py)
        i = int(np.argmax(sc))
        if best is None or sc[i] > best[0]:
            best = (float(sc[i]), float(xs[i]), float(ys[i]), t)
    fit, bx, by, bt = best
    full = float(gmap.score_full(np.array([bx]), np.array([by]), bt, px, py)[0])
    return full, fit, bx, by, bt


def _distinct(a, b, dist=0.5, ang=30.0):
    far = math.hypot(a[0] - b[0], a[1] - b[1]) > dist
    turned = abs((a[2] - b[2] + math.pi) % (2 * math.pi) - math.pi) > math.radians(ang)
    return far or turned


def _finish(gmap, results):
    """results: [(full, fit, x, y, th), ...] one per searched area -> result dict."""
    if not results:
        return {"recognised": False, "score": 0.0, "second": 0.0, "ambiguous": False,
                "x": 0.0, "y": 0.0, "theta": 0.0}
    results.sort(reverse=True)
    b = results[0]
    second = -1.0
    for r in results[1:]:                                  # best clearly different place
        if _distinct(r[2:], b[2:]):
            second = r[0]
            break
    ambiguous = second >= 0 and b[0] - second < AMBIGUITY_MARGIN
    theta = (b[4] + math.pi) % (2 * math.pi) - math.pi
    return {"recognised": b[1] >= MATCH_THRESHOLD and not ambiguous, "ambiguous": ambiguous,
            "score": round(b[1], 3), "full": round(b[0], 3), "second": round(max(second, 0.0), 3),
            "x": b[2], "y": b[3], "theta": theta}


def _search_area(gmap, poses, px, py, first_level, angle_step, beams):
    """Coarse-to-fine from LEVELS[first_level - 1] down to 1 cell, then polish the best few."""
    for li in range(first_level, len(LEVELS)):
        angle_step /= 2.0
        poses = _refine(gmap, poses, px, py, li, angle_step)[:beams[li - first_level]]
    out = []
    for _, r, c, th in poses[:4]:
        x, y = gmap.ox + (c + 0.5) * gmap.res, gmap.oy + (r + 0.5) * gmap.res
        out.append(_polish(gmap, x, y, th, px, py))
    out.sort(reverse=True)
    return out[0] if out else None


SEEDS = 14                  # separate areas (1 m / 30 degrees apart) that are searched to the end
SEED_BEAMS = (60, 40, 20)   # poses kept per area at the 20 / 10 / 5 cm levels


def localize(gmap, px, py):
    """Global search over the whole map. Returns dict(x, y, theta, score, second, recognised, ambiguous)."""
    if len(px) < 30 or not gmap.free.any():
        return {"recognised": False, "score": 0.0, "second": 0.0, "ambiguous": False,
                "x": 0.0, "y": 0.0, "theta": 0.0}
    w0 = LEVELS[0]
    fmax, fmask = gmap.pyramid()[w0]
    rr, cc = np.nonzero(fmask[::w0, ::w0])
    rr, cc = rr * w0, cc * w0
    xs, ys = gmap.ox + cc * gmap.res, gmap.oy + rr * gmap.res
    sub = np.linspace(0, len(px) - 1, min(COARSE_POINTS, len(px))).astype(int)
    cpx, cpy = px[sub], py[sub]

    def angle(k):                                          # every 40 cm block at one heading
        th = math.radians(k * COARSE_ANGLE_DEG)
        sc = gmap._lookup(fmax, xs, ys, th, cpx, cpy)
        top = np.argsort(sc)[-25:]
        return [(float(sc[i]), int(rr[i]), int(cc[i]), th) for i in top]
    n_ang = int(round(360.0 / COARSE_ANGLE_DEG))
    coarse = []
    threads = THREADS if len(xs) > 3000 else 1             # small maps: starting threads costs more than it saves
    with ThreadPoolExecutor(threads) as pool:
        for part in pool.map(angle, range(n_ang)):
            coarse.extend(part)
    coarse.sort(reverse=True)

    def xy(p):
        return (gmap.ox + p[2] * gmap.res, gmap.oy + p[1] * gmap.res, p[3])
    seeds = []                                             # best separate areas
    for p in coarse:
        if all(_distinct(xy(p), xy(q), 1.0, 30.0) for q in seeds):
            seeds.append(p)
            if len(seeds) >= SEEDS:
                break
    def area(sd):
        members = [p for p in coarse if not _distinct(xy(p), xy(sd), 1.0, 30.0)][:SEED_BEAMS[0]]
        return _search_area(gmap, members, px, py, 1, math.radians(COARSE_ANGLE_DEG), SEED_BEAMS)
    with ThreadPoolExecutor(threads) as pool:
        results = [r for r in pool.map(area, seeds) if r is not None]
    return _finish(gmap, results)


def localize_near(gmap, px, py, x, y, th, radius=0.6, angle_deg=25.0):
    """Search only around a known pose (where the robot was last). Fast. Same result format as localize()."""
    if len(px) < 30:
        return {"recognised": False, "score": 0.0, "second": 0.0, "ambiguous": False,
                "x": x, "y": y, "theta": th}
    w = LEVELS[2]                                          # 10 cm blocks
    fmax, fmask = gmap.pyramid()[w]
    n = int(radius / (w * gmap.res))
    c0 = int((x - gmap.ox) / gmap.res) // w * w
    r0 = int((y - gmap.oy) / gmap.res) // w * w
    cells = [(r0 + i * w, c0 + j * w) for i in range(-n, n + 1) for j in range(-n, n + 1)
             if 0 <= r0 + i * w < gmap.h and 0 <= c0 + j * w < gmap.w and fmask[r0 + i * w, c0 + j * w]]
    if not cells:
        return {"recognised": False, "score": 0.0, "second": 0.0, "ambiguous": False,
                "x": x, "y": y, "theta": th}
    rr = np.array([p[0] for p in cells])
    cc = np.array([p[1] for p in cells])
    xs, ys = gmap.ox + cc * gmap.res, gmap.oy + rr * gmap.res
    poses = []
    for k in np.arange(-angle_deg, angle_deg + 0.01, 2.0):
        t = th + math.radians(k)
        sc = gmap._lookup(fmax, xs, ys, t, px, py)
        poses.extend((float(sc[i]), int(rr[i]), int(cc[i]), t) for i in range(len(cells)))
    poses.sort(reverse=True)
    best = _search_area(gmap, poses[:40], px, py, 3, math.radians(2.0), (20,))
    res = _finish(gmap, [best] if best else [])
    res["ambiguous"] = False                               # only one area was searched
    res["recognised"] = res["score"] >= MATCH_THRESHOLD
    return res


def check_pose(gmap, x, y, th, px, py):
    """Fit of the scan at one known pose (used to confirm that the loaded map really fits)."""
    if len(px) == 0:
        return 0.0
    return float(gmap.score(np.array([x]), np.array([y]), th, px, py)[0])


def save_npz(path, data, width, height, resolution, origin_x, origin_y):
    np.savez_compressed(path, data=np.asarray(data, dtype=np.int8), width=width, height=height,
                        resolution=resolution, origin_x=origin_x, origin_y=origin_y)


def load_npz(path):
    d = np.load(path)
    return GridMap(d["data"], int(d["width"]), int(d["height"]), float(d["resolution"]),
                   float(d["origin_x"]), float(d["origin_y"]))
