#!/usr/bin/env python3
"""
End-to-end driving scenarios in the simulated flat (world.py). Each prints a result line and PASS / FAIL.

    python3 tests/sim/scenarios.py            all scenarios (a few minutes of CPU, ~1 hour of simulated driving)
    python3 tests/sim/scenarios.py goto find  only the groups named

Groups: goto, find, auto, low, turn
"""
import math
import sys

import numpy as np
from world import RES, FakeTime, World, coverage, make_flat, new_controller, run, wn

results = []


def report(name, ok, text):
    results.append(ok)
    print("%-4s  %-40s %s" % ("PASS" if ok else "FAIL", name, text), flush=True)


# ------------------------------------------------------------------ go-to a clicked point on a known map
def goto(name, start, goal, extra_box=None, expect="arrive"):
    occ = make_flat()
    world = World(occ.copy(), start)
    ctl = new_controller(world, mapped=True)                # map without the extra obstacle
    if extra_box:                                           # e.g. a chair moved after mapping
        r0, r1, c0, c1 = extra_box
        world.occ[r0:r1, c0:c1] = True
    err = ctl.set_goal(*goal)
    k, coll = run(ctl, world, 4000, static_map=True, stop_when=lambda: ctl.mode == "manual")
    dist = math.hypot(world.x - goal[0], world.y - goal[1])
    arrived = dist < 0.2
    refused = err is not None or ctl.mode == "manual"       # unreachable goal: refused or given up
    ok = coll == 0 and (arrived if expect == "arrive" else refused)
    report(name, ok, "%4.0f s  %.2f m from goal  collisions %d  %s" % (k * 0.1, dist, coll, err or ctl.msg[:50]))


def group_goto():
    goto("go-to: room to room through a door", (1.5, 3.0, 0.0), (7.5, 3.0))
    goto("go-to: into the top-left room", (1.5, 3.0, 0.0), (1.5, 6.5))
    goto("go-to: door blocked, uses the other door", (1.5, 2.0, 1.57), (2.4, 6.0), extra_box=(84, 93, 38, 60))
    goto("go-to: chair that is not on the map", (6.0, 2.0, 0.0), (9.5, 1.0), extra_box=(15, 30, 150, 160))
    goto("go-to: goal inside furniture (refused)", (1.5, 3.0, 0.0), (1.6, 1.3), expect="refuse")


# ------------------------------------------------------------------ find the coloured object
def camera(world, obj):
    """Simulated colour detection: the object is seen if it is within 50 degrees, 3 m and in line of sight."""
    bx, by = obj[0] - world.x, obj[1] - world.y
    d = math.hypot(bx, by)
    b = math.atan2(math.sin(math.atan2(by, bx) - world.th), math.cos(math.atan2(by, bx) - world.th))
    if abs(b) > math.radians(50) or d > 3.0:
        return {"found": False, "offset": None}
    steps = np.arange(0.05, d - 0.1, 0.025)
    xs, ys = world.x + np.cos(world.th + b) * steps, world.y + np.sin(world.th + b) * steps
    if world.occ[(ys / RES).astype(int), (xs / RES).astype(int)].any():
        return {"found": False, "offset": None}
    return {"found": True, "offset": round(-math.tan(b) / math.tan(math.radians(51)), 2),
            "area_frac": min(0.5, 0.0035 / max(d, 0.1) ** 2)}


def find(name, start, obj, mapped, waypoints):
    world = World(make_flat(), start, obj=obj)
    ctl = new_controller(world, mapped=mapped)
    ctl.objects = [list(p) + [5] for p in waypoints]
    ctl.set_mode("find")

    def tick(k):
        if k % 2 == 0:
            ctl.set_detect(camera(world, obj))
        with ctl.lock:
            ctl.odom_w = 0.0

    k, coll = run(ctl, world, 12000, on_tick=tick, stop_when=lambda: ctl.mode == "manual")
    gap = math.hypot(world.x - obj[0], world.y - obj[1]) - 0.08
    report(name, coll == 0 and gap < 0.5,
           "%4.0f s  stopped %.2f m from the object  collisions %d" % (k * 0.1, gap, coll))


def group_find():
    obj = (9.2, 1.0)
    find("find: unknown flat, no waypoint", (1.5, 3.0, 0.0), obj, False, [])
    find("find: known map, waypoint known", (1.5, 3.0, 0.0), obj, True, [obj])
    find("find: known map, waypoint wrong", (1.5, 3.0, 0.0), obj, True, [(2.4, 6.5)])


# ------------------------------------------------------------------ AUTO mapping
def auto(name, style):
    wn.AUTO_STYLE = style
    world = World(make_flat(), (1.5, 3.0, 0.3))
    ctl = new_controller(world)
    ctl.set_mode("auto")
    k, coll = run(ctl, world, 9000, stop_when=lambda: ctl.mode == "manual")
    cov, home = coverage(world), math.hypot(world.x - 1.5, world.y - 3.0)
    report(name, coll == 0 and cov > 0.95 and home < 0.3,
           "%4.0f s  mapped %3.0f %%  back %.2f m from start  collisions %d" % (k * 0.1, 100 * cov, home, coll))


def group_auto():
    auto("auto: wander (default)", "wander")
    auto("auto: frontier", "frontier")
    wn.AUTO_STYLE = wn._S["auto"]["style"]


# ------------------------------------------------------------------ low obstacles (only the distance sensor sees them)
def low_world(start, boxes, mapped=True):
    occ = make_flat()
    low = np.zeros_like(occ)
    for r0, r1, c0, c1 in boxes:
        low[r0:r1, c0:c1] = True
    world = World(occ, start, low=low)
    return world, new_controller(world, mapped=mapped)


def group_low():
    world, ctl = low_world((1.0, 2.0, 0.0), [(36, 44, 40, 44)])         # a shoe at x = 2.0 m
    k, coll = run(ctl, world, 200, tof=True, on_tick=lambda k: ctl.set_action("forward"))
    report("low: drive by hand at a shoe", coll == 0, "stopped %.2f m before it  collisions %d"
           % (2.0 - (world.x + 0.11), coll))

    goal = (3.5, 2.0)
    world, ctl = low_world((1.0, 2.0, 0.0), [(34, 46, 50, 56)])          # a box across the route
    ctl.set_goal(*goal)
    k, coll = run(ctl, world, 4000, tof=True, static_map=True, stop_when=lambda: ctl.mode == "manual")
    dist = math.hypot(world.x - goal[0], world.y - goal[1])
    report("low: go-to round a box", coll == 0 and dist < 0.2, "%4.0f s  %.2f m from goal  collisions %d"
           % (k * 0.1, dist, coll))

    world, ctl = low_world((1.5, 2.0, 0.0), [(34, 46, 50, 56), (60, 64, 150, 170), (130, 136, 30, 36),
                                             (100, 104, 120, 140)], mapped=False)
    ctl.set_mode("auto")
    k, coll = run(ctl, world, 9000, tof=True, stop_when=lambda: ctl.mode == "manual")
    report("low: AUTO with four low obstacles", coll == 0 and coverage(world) > 0.9,
           "%4.0f s  mapped %3.0f %%  collisions %d" % (k * 0.1, 100 * coverage(world), coll))


# ------------------------------------------------------------------ turning circle next to walls
def group_turn():
    for name, start, goal in (("turn: nose 4 cm from a wall", (0.30, 2.0, math.pi), (3.0, 2.0)),
                              ("turn: side 5 cm from a wall", (1.5, 0.30, 0.0), (1.5, 3.0)),
                              ("turn: nose into a corner", (0.36, 0.36, math.radians(225)), (3.0, 3.0)),
                              ("turn: backed against a wall", (2.0, 0.36, math.pi / 2), (2.0, 3.5))):
        world = World(make_flat(), start)
        ctl = new_controller(world, mapped=True)
        ctl.set_goal(*goal)
        k, coll = run(ctl, world, 1500, static_map=True, stop_when=lambda c=ctl: c.mode == "manual")
        dist = math.hypot(world.x - goal[0], world.y - goal[1])
        report(name, coll == 0 and dist < 0.2, "%4.0f s  %.2f m from goal  collisions %d" % (k * 0.1, dist, coll))


GROUPS = {"goto": group_goto, "find": group_find, "auto": group_auto, "low": group_low, "turn": group_turn}

if __name__ == "__main__":
    for g in sys.argv[1:] or list(GROUPS):
        FakeTime.t = 1000.0
        GROUPS[g]()
    print("\n%d / %d scenarios passed" % (sum(results), len(results)))
    sys.exit(0 if all(results) else 1)
