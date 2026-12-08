#!/usr/bin/env python3
"""
A simulated robot behind the real web API: the dashboard can be developed and shown without hardware.

    python3 tests/sim/demo_robot.py           # web_node API on port 5001, robot maps the simulated flat
    python3 robot/robot_hub.py                # dashboard on http://localhost:5000 (sees the robot as running)

The real web_node.Controller drives; only the lidar, the map and the motors are simulated (world.py).
"""
import array
import math
import threading
import time

import numpy as np
from world import RES, World, make_flat, wn

wn.time.time = time.time                 # real time here (world.py switches to simulated time for tests)
wn.nav.time.time = time.time
TICK_S = 0.1


def main():
    world = World(make_flat(), (1.5, 3.0, 0.3))
    ctl = wn.Controller()
    ctl.volt = 11.6
    ctl.map_info.update(status="Simulated robot (tests/sim/demo_robot.py)")
    port = int(wn._S["web"]["internal_port"])
    server = wn.WebServer(("127.0.0.1", port), wn.make_handler(ctl))
    threading.Thread(target=server.serve_forever, daemon=True).start()
    print("Simulated robot API on http://127.0.0.1:%d - start robot/robot_hub.py for the dashboard" % port)

    ver = 0
    k = 0
    started = False
    while True:
        ranges, r, c, first = world.scan()
        if k % 10 == 0:                                     # "SLAM": a new map once a second
            world.update_map(r, c, first)
            data = world.map.flatten()
            ver += 1
            png = wn.grid_png(array.array("b", data.tobytes()), world.W, world.H)
            with ctl.lock:
                ctl.map_png = png
                ctl.grid = (data, world.W, world.H, RES, 0.0, 0.0)
                ctl.map_meta = {"ver": ver, "width": world.W, "height": world.H, "res": RES, "ox": 0.0, "oy": 0.0}
        ctl.on_scan(-math.pi, 2 * math.pi / len(ranges), np.where(np.isinf(ranges), 0.0, ranges), 0.05, 6.0)
        ctl.update_pose(world.x, world.y, world.th, "map")
        with ctl.lock:
            ctl.odom_t, ctl.odom = time.time(), (world.x, world.y, world.th)
        if not started:
            ctl.set_mode("auto")                            # start mapping by itself
            started = True
        v, w = ctl.velocity()
        world.move(v, w, TICK_S)
        k += 1
        time.sleep(TICK_S)


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        pass
