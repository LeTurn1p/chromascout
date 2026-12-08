#!/usr/bin/env python3
"""
navigation.py - path planning on the SLAM map and following the path (no ROS in here).

    plan_path()       A* from the robot to a goal, keeping away from walls; obstacles the lidar sees right now
                      are added, so the robot plans around things that are not on the map yet.
    find_frontier()   nearest reachable "edge of the known map" (free floor next to unexplored area):
                      where AUTO goes next to make the map complete.
    Navigator         follows a planned path: turns, drives, slows for corners; if something blocks the way it
                      stops, plans a new path around it, backs up a little if needed, and gives up only when there
                      is really no way.
"""
import heapq
import math
import threading
import time

import numpy as np

try:
    import settings
    ROBOT_RADIUS_M = settings.load()["robot"]["radius_m"]
except Exception:                                      # (tests / settings missing)
    ROBOT_RADIUS_M = 0.20
INFLATE_M = ROBOT_RADIUS_M  # paths keep the middle of the robot this far from walls (the robot's turning circle)
CELL_M = 0.10               # planning grid (the 5 cm SLAM map is merged 2x2)
UNKNOWN_COST = 3.0          # unexplored cells may be crossed, but they cost more than known floor
REPLAN_S = 4.0              # a fresh path is planned this often (the map keeps improving)
LOOKAHEAD_M = 0.35          # steer at the path point this far ahead
TURN_IN_PLACE_DEG = 35.0    # heading error above this: turn on the spot first
CLEAR_HALF_WIDTH_M = 0.12   # "the way ahead is free": nothing in a strip this wide (each side) ...
BLOCK_RETRY_S = 2.5         # blocked this long: back up a little and plan again
BACKUP_S = 1.2
BACKUP_SPEED = 0.06
GIVE_UP_S = 25.0            # still blocked after this long in total: give up
FRONTIER_MIN_CELLS = 3      # frontier pieces smaller than this (30 cm) are noise
SIDE_SLOW_M = 0.18          # something this close in front or at the side: steer away and slow down
SIDE_STOP_M = 0.13          # ...this close: no more driving forward, turn away on the spot


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


# ---------------------------------------------------------------------------------- grid helpers
class PlanGrid:
    """The SLAM map merged to 10 cm cells, walls grown by INFLATE_M, plus lidar obstacles."""

    def __init__(self, grid, extra=(), inflate=INFLATE_M):
        data, w, h, res, ox, oy = grid
        a = np.asarray(data, dtype=np.int16).reshape(h, w)
        occ, unk, free = a >= 50, a < 0, (a >= 0) & (a < 25)
        f = max(1, int(round(CELL_M / res)))
        if f > 1:
            h2, w2 = h // f, w // f
            occ = occ[:h2 * f, :w2 * f].reshape(h2, f, w2, f).any(axis=(1, 3))
            unk = unk[:h2 * f, :w2 * f].reshape(h2, f, w2, f).all(axis=(1, 3))
            free = free[:h2 * f, :w2 * f].reshape(h2, f, w2, f).any(axis=(1, 3)) & ~occ
            h, w, res = h2, w2, res * f
        self.h, self.w, self.res, self.ox, self.oy = h, w, res, ox, oy
        for (x, y) in extra:                                   # what the lidar sees now
            r, c = self.cell(x, y)
            if 0 <= r < h and 0 <= c < w:
                occ[r, c] = True
                unk[r, c] = False
                free[r, c] = False
        self.occ, self.unk, self.free = occ, unk, free
        rad = int(math.ceil(inflate / res))
        blocked = occ.copy()
        for dy in range(-rad, rad + 1):
            for dx in range(-rad, rad + 1):
                if dx * dx + dy * dy > rad * rad or (dx == 0 and dy == 0):
                    continue
                src = occ[max(0, -dy):h - max(0, dy), max(0, -dx):w - max(0, dx)]
                blocked[max(0, dy):h - max(0, -dy), max(0, dx):w - max(0, -dx)] |= src
        self.blocked = blocked
        self.rad = rad

    def cell(self, x, y):
        return int((y - self.oy) / self.res), int((x - self.ox) / self.res)

    def xy(self, r, c):
        return self.ox + (c + 0.5) * self.res, self.oy + (r + 0.5) * self.res

    def clear_start(self, r, c):
        """The robot may stand inside the grown-wall zone (close to a wall): let it drive out."""
        for dy in range(-self.rad, self.rad + 1):
            for dx in range(-self.rad, self.rad + 1):
                yy, xx = r + dy, c + dx
                if 0 <= yy < self.h and 0 <= xx < self.w and not self.occ[yy, xx]:
                    self.blocked[yy, xx] = False


STEPS = [(-1, 0, 1.0), (1, 0, 1.0), (0, -1, 1.0), (0, 1, 1.0),
         (-1, -1, 1.414), (-1, 1, 1.414), (1, -1, 1.414), (1, 1, 1.414)]


def _search(pg, start, is_goal, heuristic=None, max_nodes=400000):
    """A* / Dijkstra on PlanGrid. is_goal(r, c) -> True ends the search. Returns list of cells or None."""
    sr, sc = pg.cell(*start)
    if not (0 <= sr < pg.h and 0 <= sc < pg.w):
        return None
    pg.clear_start(sr, sc)
    best = {(sr, sc): 0.0}
    came = {}
    heap = [(0.0, 0.0, sr, sc)]
    n = 0
    while heap and n < max_nodes:
        _, g, r, c = heapq.heappop(heap)
        n += 1
        if g > best.get((r, c), 1e18):
            continue
        if is_goal(r, c):
            cells = [(r, c)]
            while cells[-1] in came:
                cells.append(came[cells[-1]])
            cells.reverse()
            return cells
        for dr, dc, k in STEPS:
            nr, nc = r + dr, c + dc
            if not (0 <= nr < pg.h and 0 <= nc < pg.w) or pg.blocked[nr, nc]:
                continue
            if dr and dc and (pg.blocked[r, nc] or pg.blocked[nr, c]):
                continue                                       # do not cut corners
            ng = g + k * (UNKNOWN_COST if pg.unk[nr, nc] else 1.0)
            if ng < best.get((nr, nc), 1e18):
                best[(nr, nc)] = ng
                came[(nr, nc)] = (r, c)
                hh = heuristic(nr, nc) if heuristic else 0.0
                heapq.heappush(heap, (ng + hh, ng, nr, nc))
    return None


def _cells_to_path(pg, cells):
    pts = [pg.xy(r, c) for r, c in cells]
    if len(pts) <= 2:
        return pts
    out = [pts[0]]                                             # keep corners, thin out straight parts
    for i in range(1, len(pts) - 1):
        (x0, y0), (x1, y1), (x2, y2) = out[-1], pts[i], pts[i + 1]
        turn = abs(wrap(math.atan2(y2 - y1, x2 - x1) - math.atan2(y1 - y0, x1 - x0)))
        if turn > math.radians(10) or math.hypot(x1 - x0, y1 - y0) > 0.5:
            out.append(pts[i])
    out.append(pts[-1])
    return out


def plan_path(grid, start, goal, goal_radius, extra=(), inflate=INFLATE_M):
    """Path [(x, y), ...] from start to within goal_radius of goal. [] = no way, None = no map."""
    if grid is None:
        return None
    pg = PlanGrid(grid, extra, inflate)
    gr, gc = pg.cell(*goal)
    rad = goal_radius / pg.res + 0.01                          # (0.3 / 0.1 is 2.9999... in floating point)

    def is_goal(r, c):
        return math.hypot(r - gr, c - gc) <= rad

    def h(r, c):
        return max(0.0, math.hypot(r - gr, c - gc) - rad)
    cells = _search(pg, start, is_goal, h)
    return _cells_to_path(pg, cells) if cells else []


def _frontier_cells(pg):
    """Known free cells (not in grown walls) that touch unexplored cells."""
    u = pg.unk
    touch = np.zeros_like(u)
    touch[1:, :] |= u[:-1, :]
    touch[:-1, :] |= u[1:, :]
    touch[:, 1:] |= u[:, :-1]
    touch[:, :-1] |= u[:, 1:]
    return pg.free & touch & ~pg.blocked


def find_frontier(grid, start, extra=(), avoid=(), avoid_r=0.6, inflate=INFLATE_M):
    """Nearest reachable frontier (by driving distance, not straight line).
    Returns (path, (fx, fy), size_cells) or None when there is nothing left to explore."""
    if grid is None:
        return None
    pg = PlanGrid(grid, extra, inflate)
    fr = _frontier_cells(pg)
    # piece size: frontier cells connected to each other (8-neighbours)
    size = np.zeros(fr.shape, dtype=np.int32)
    seen = np.zeros(fr.shape, dtype=bool)
    for r0, c0 in zip(*np.nonzero(fr), strict=True):
        if seen[r0, c0]:
            continue
        stack, comp = [(r0, c0)], []
        seen[r0, c0] = True
        while stack:
            r, c = stack.pop()
            comp.append((r, c))
            for dr in (-1, 0, 1):
                for dc in (-1, 0, 1):
                    nr, nc = r + dr, c + dc
                    if 0 <= nr < pg.h and 0 <= nc < pg.w and fr[nr, nc] and not seen[nr, nc]:
                        seen[nr, nc] = True
                        stack.append((nr, nc))
        for r, c in comp:
            size[r, c] = len(comp)
    good = fr & (size >= FRONTIER_MIN_CELLS)
    for (ax, ay) in avoid:                                     # frontiers we already failed to reach
        ar, ac = pg.cell(ax, ay)
        k = int(avoid_r / pg.res)
        good[max(0, ar - k):ar + k + 1, max(0, ac - k):ac + k + 1] = False
    if not good.any():
        return None
    sr, sc = pg.cell(*start)
    min_d = 0.4 / pg.res                                       # ignore frontier right under the robot

    def is_goal(r, c):
        return good[r, c] and math.hypot(r - sr, c - sc) >= min_d
    cells = _search(pg, start, is_goal)
    if not cells:
        return None
    r, c = cells[-1]
    return _cells_to_path(pg, cells), pg.xy(r, c), int(size[r, c])


def patrol_points(grid, start, spacing=1.5, inflate=INFLATE_M):
    """Viewpoints every `spacing` metres over the reachable, known floor, in a sensible visiting order.
    Used by Find object when the map has no unexplored edges left but the object has not been seen."""
    if grid is None:
        return []
    pg = PlanGrid(grid, (), inflate)
    sr, sc = pg.cell(*start)
    if not (0 <= sr < pg.h and 0 <= sc < pg.w):
        return []
    pg.clear_start(sr, sc)
    ok = pg.free & ~pg.blocked
    reach = np.zeros_like(ok)                                  # flood fill from the robot
    stack = [(sr, sc)]
    reach[sr, sc] = True
    while stack:
        r, c = stack.pop()
        for dr, dc in ((1, 0), (-1, 0), (0, 1), (0, -1)):
            nr, nc = r + dr, c + dc
            if 0 <= nr < pg.h and 0 <= nc < pg.w and ok[nr, nc] and not reach[nr, nc]:
                reach[nr, nc] = True
                stack.append((nr, nc))
    k = max(1, int(round(spacing / pg.res)))
    pts = []
    for r0 in range(0, pg.h, k):
        for c0 in range(0, pg.w, k):
            rr, cc = np.nonzero(reach[r0:r0 + k, c0:c0 + k])
            if len(rr) < k:                                    # hardly any floor in this square
                continue
            mid = (k - 1) / 2.0
            i = int(np.argmin((rr - mid) ** 2 + (cc - mid) ** 2))
            pts.append(pg.xy(r0 + rr[i], c0 + cc[i]))
    order, cur = [], tuple(start)                              # nearest first
    while pts:
        j = min(range(len(pts)), key=lambda i: math.hypot(pts[i][0] - cur[0], pts[i][1] - cur[1]))
        cur = pts.pop(j)
        order.append(cur)
    return order


def path_length(path):
    return sum(math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(path, path[1:], strict=False))


# ---------------------------------------------------------------------------------- following a path
class Navigator:
    """Drives along a planned path to a goal. Call step() 10+ times a second with the robot's lock held.
    Planning runs in a background thread; the robot keeps following the old path meanwhile."""

    def __init__(self, lock):
        self.lock = lock
        self.token = 0
        self.reset()

    def reset(self):
        self.token += 1                # a plan still running for the old goal is thrown away
        self.goal = None
        self.radius = 0.12
        self.path = None
        self.planning = False
        self.plan_t = 0.0
        self.blocked_t = None          # when the current blockage started
        self.blocked_total = 0.0
        self.backup_until = 0.0
        self.no_route = False
        self.final = False             # path done: last few cm straight to the goal
        self.result = None             # None while driving, then "arrived" / "no route" / "blocked" / "lost"

    def set_goal(self, x, y, radius=0.12):
        self.reset()
        self.goal = (float(x), float(y))
        self.radius = radius

    def _plan(self, grid, pose, extra):
        self.planning = True
        token = self.token
        goal, radius = self.goal, self.radius

        def run():
            path = None
            try:
                near = [p for p in extra if math.hypot(p[0] - pose[0], p[1] - pose[1]) < 1.5]
                for obst in (extra, near):                     # remembered obstacles far away may have moved
                    for rad in (radius, 0.3, 0.5):             # goal right next to a wall: get close instead
                        if rad < radius:
                            continue
                        path = plan_path(grid, pose[:2], goal, rad, obst)
                        if path != []:
                            break
                    if path != [] or len(near) == len(extra):
                        break
            except Exception:
                path = None
            with self.lock:
                if token != self.token:
                    return
                self.planning = False
                self.plan_t = time.time()
                if path is None:                               # no map: straight line
                    path = [pose[:2], goal]
                if path == []:
                    self.no_route = True
                else:
                    self.no_route = False
                    self.path = path
        threading.Thread(target=run, daemon=True).start()

    def step(self, pose, grid, points_map, clear_ahead, rear, s, t, now, nearest=None):
        """pose (x, y, th) in the map frame or None. points_map: lidar points in the map frame (for planning).
        clear_ahead() -> True if the strip in front of the robot is free.
        nearest: (distance, angle) of the closest lidar point in the front half (robot frame), or None.
        Returns (v, w). self.result is set when finished."""
        if self.goal is None:
            self.result = self.result or "arrived"
            return 0.0, 0.0
        if pose is None:
            self.result = "lost"
            return 0.0, 0.0
        x, y, th = pose
        gx, gy = self.goal
        if math.hypot(gx - x, gy - y) <= max(self.radius, 0.12):
            self.result = "arrived"
            return 0.0, 0.0
        if self.final:                                         # end of the path: straight to the exact point
            e = wrap(math.atan2(gy - y, gx - x) - th)
            if abs(e) > math.radians(20):
                return 0.0, math.copysign(min(t, max(0.15, abs(e))), e)
            if not clear_ahead() or (nearest is not None and nearest[0] < SIDE_STOP_M):
                self.result = "arrived"                        # something there: this is as close as it gets
                return 0.0, 0.0
            return min(s, 0.08), max(-t, min(t, 1.5 * e))
        if self.no_route and not self.planning:
            self.result = "no route"
            return 0.0, 0.0
        if not self.planning and (self.path is None or now - self.plan_t > REPLAN_S):
            self._plan(grid, pose, points_map)
        if self.path is None:
            return 0.0, 0.0                                    # first plan not ready yet
        if now < self.backup_until:                            # backing up after a blockage
            if rear is not None and rear < 0.25:
                self.backup_until = 0.0
                return 0.0, 0.0
            return -BACKUP_SPEED, 0.0

        path = self.path
        while len(path) > 1 and math.hypot(path[0][0] - x, path[0][1] - y) < 0.2:
            path.pop(0)
        if len(path) == 1 and math.hypot(path[0][0] - x, path[0][1] - y) < 0.12:
            if math.hypot(gx - x, gy - y) < 0.4:
                self.final = True                              # the last few cm straight to the point
            else:
                self.result = "arrived"                        # end of a "get close" path: as close as it gets
            return 0.0, 0.0
        tx, ty = path[0]                                       # look a little ahead along the path
        acc = math.hypot(tx - x, ty - y)
        for p in path[1:]:
            if acc >= LOOKAHEAD_M:
                break
            acc += math.hypot(p[0] - tx, p[1] - ty)
            tx, ty = p
        e = wrap(math.atan2(ty - y, tx - x) - th)
        if abs(e) > math.radians(TURN_IN_PLACE_DEG):
            self.blocked_t = None
            return 0.0, math.copysign(t, e)

        if not clear_ahead():
            if self.blocked_t is None:
                self.blocked_t = now
                if not self.planning:
                    self._plan(grid, pose, points_map)         # plan round it at once
            elif now - self.blocked_t > BLOCK_RETRY_S:
                self.blocked_total += now - self.blocked_t
                self.blocked_t = None
                if self.blocked_total > GIVE_UP_S:
                    self.result = "blocked"
                    return 0.0, 0.0
                self.backup_until = now + BACKUP_S
                self.path = None                               # new path after backing up
            return 0.0, 0.0
        self.blocked_t = None
        v = s * max(0.4, math.cos(e))                          # slower in bends
        w = 1.8 * e
        if nearest is not None and nearest[0] < SIDE_SLOW_M:   # brushing past a corner or a table leg
            d, a = nearest
            away = -1.0 if a > 0 else 1.0                      # obstacle on the left -> turn right
            if d < SIDE_STOP_M and abs(a) < math.radians(100):
                return 0.0, away * t
            k = min(1.0, (SIDE_SLOW_M - d) / (SIDE_SLOW_M - SIDE_STOP_M))
            v *= max(0.35, 1.0 - k)
            if w * away < 0:
                w = 0.0                                        # never steer towards something this close
            w += away * k * t
        return v, max(-t, min(t, w))
