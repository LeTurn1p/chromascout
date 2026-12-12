"""
A simulated flat for testing the robot's brain (web_node.Controller) without hardware.

- truth map: walls, doors, furniture on a 5 cm grid (11 x 8 m)
- lidar: 360 rays, 12 cm .. 6 m (like the YDLIDAR X4-Pro)
- "SLAM": maps what the lidar sees from the true pose
- robot body: a rectangle whose corners reach ~20 cm from the wheel axle, so it can hit things when it turns
- low obstacles: under the lidar, only the simulated distance sensor sees them
- time is simulated (FakeTime), so a 7-minute mapping run takes seconds
"""
import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "robot"))
import web_node as wn  # noqa: E402

RES = 0.05


class FakeTime:
    t = 1000.0

    def __call__(self):
        return FakeTime.t


wn.time.time = FakeTime()
wn.nav.time.time = FakeTime()


def make_flat():
    w, h = 220, 160
    occ = np.zeros((h, w), bool)

    def box(r0, r1, c0, c1):
        occ[r0:r1, c0:c1] = True

    box(0, 3, 0, w)
    box(h - 3, h, 0, w)
    box(0, h, 0, 3)
    box(0, h, w - 3, w)                                   # outer walls
    box(0, 90, 100, 103)
    occ[55:72, 100:103] = False                           # wall x = 5 m, door
    box(87, 90, 0, 100)
    occ[87:90, 40:58] = False                             # wall y = 4.4 m (left), door
    box(87, 90, 103, w)
    occ[87:90, 150:168] = False                           # wall y = 4.4 m (right), door
    box(120, 160, 150, 153)
    occ[130:146, 150:153] = False                         # small room, bottom right
    box(20, 35, 20, 45)
    box(110, 125, 60, 90)
    box(40, 48, 160, 200)                                 # furniture
    return occ


class World:
    BODY = (-0.17, 0.11, 0.10)                            # rear, front, half width (m)

    def __init__(self, occ, start, obj=None, low=None):
        self.occ = occ
        self.H, self.W = occ.shape
        self.low = np.zeros_like(occ) if low is None else low
        self.x, self.y, self.th = start
        self.map = np.full(occ.shape, -1, np.int8)
        self.obj = obj
        self.angles = np.linspace(-math.pi, math.pi, 360, endpoint=False)
        self.steps = np.arange(0.12, 6.0, 0.025)

    def scan(self):
        a = self.th + self.angles
        xs = self.x + np.cos(a)[:, None] * self.steps[None, :]
        ys = self.y + np.sin(a)[:, None] * self.steps[None, :]
        c = np.clip((xs / RES).astype(int), 0, self.W - 1)
        r = np.clip((ys / RES).astype(int), 0, self.H - 1)
        hit = self.occ[r, c]
        if self.obj is not None:
            hit |= np.hypot(xs - self.obj[0], ys - self.obj[1]) < 0.08
        first = np.where(hit.any(1), hit.argmax(1), -1)
        ranges = np.where(first > 0, self.steps[np.maximum(first, 0)], np.inf)
        ranges = np.where(first == 0, 0.0, ranges)            # inside the 12 cm minimum range: no reading, as real

        return ranges, r, c, first

    def update_map(self, r, c, first):
        for i in range(len(first)):
            k = first[i]
            rr, cc = (r[i, :], c[i, :]) if k < 0 else (r[i, :k], c[i, :k])
            self.map[rr, cc] = np.where(self.map[rr, cc] == 100, 100, 0)
            if k >= 0:
                self.map[r[i, k], c[i, k]] = 100

    def grid(self):
        return (self.map.flatten(), self.W, self.H, RES, 0.0, 0.0)

    def tof(self):
        """Simulated VL53L0X at the front: nearest wall or low obstacle in a +-12 degree cone, up to 1.2 m."""
        sx, sy = self.x + 0.10 * math.cos(self.th), self.y + 0.10 * math.sin(self.th)
        best = None
        for da in np.radians(np.linspace(-12, 12, 7)):
            a = self.th + da
            for d in np.arange(0.015, 1.2, 0.01):
                r, c = int((sy + d * math.sin(a)) / RES), int((sx + d * math.cos(a)) / RES)
                if 0 <= r < self.H and 0 <= c < self.W and (self.occ[r, c] or self.low[r, c]):
                    best = d if best is None else min(best, d)
                    break
        return best

    def hits(self, x, y, th):
        occ = self.occ | self.low
        r, c = int(y / RES), int(x / RES)
        rr, cc = np.nonzero(occ[max(0, r - 5):r + 6, max(0, c - 5):c + 6])
        if not len(rr):
            return False
        ys = (rr + max(0, r - 5) + 0.5) * RES - y
        xs = (cc + max(0, c - 5) + 0.5) * RES - x
        bx = xs * math.cos(th) + ys * math.sin(th)
        by = -xs * math.sin(th) + ys * math.cos(th)
        m = 0.02
        x0, x1, hw = self.BODY
        return bool(((bx > x0 - m) & (bx < x1 + m) & (np.abs(by) < hw + m)).any())

    def move(self, v, w, dt):
        nth = self.th + w * dt
        nx, ny = self.x + v * dt * math.cos(nth), self.y + v * dt * math.sin(nth)
        if self.hits(nx, ny, nth):
            return False
        self.x, self.y, self.th = nx, ny, math.atan2(math.sin(nth), math.cos(nth))
        return True


def coverage(world):
    return (world.map == 0).sum() / max(1, (~world.occ).sum())


def new_controller(world, mapped=False):
    """A Controller that has seen the world: map (complete if mapped), pose and two scans."""
    if mapped:
        world.map[:] = np.where(world.occ, 100, 0).astype(np.int8)
    else:
        for _ in range(3):
            world.update_map(*world.scan()[1:])
    ctl = wn.Controller()
    ctl.speed = 0.15
    ctl.grid = world.grid()
    ctl.update_pose(world.x, world.y, world.th, "map")
    feed_scan(ctl, world)
    return ctl


def feed_scan(ctl, world):
    ranges = world.scan()[0]
    ctl.on_scan(-math.pi, 2 * math.pi / len(ranges), np.where(np.isinf(ranges), 0.0, ranges), 0.12, 6.0)


def run(ctl, world, steps, dt=0.1, on_tick=None, stop_when=None, static_map=False, tof=False):
    """Drive for up to `steps` ticks of `dt`. Returns (ticks, collisions)."""
    import time
    collisions = 0
    for k in range(steps):
        FakeTime.t += dt
        ranges, r, c, first = world.scan()
        if k % 5 == 0 and not static_map:
            world.update_map(r, c, first)
            ctl.grid = world.grid()
        ctl.on_scan(-math.pi, 2 * math.pi / len(ranges), np.where(np.isinf(ranges), 0.0, ranges), 0.12, 6.0)
        ctl.update_pose(world.x, world.y, world.th, "map")
        with ctl.lock:
            ctl.odom_t = FakeTime.t
            ctl.odom = (world.x, world.y, world.th)
        if tof:
            ctl.set_low("tof", world.tof())
        if on_tick:
            on_tick(k)
        v, w = ctl.velocity()
        while ctl.nav.planning or ctl.exp_planning:          # planning runs in a thread: let it finish
            time.sleep(0.002)
        if not world.move(v, w, dt):
            collisions += 1
        if stop_when and stop_when():
            return k, collisions
    return steps, collisions
