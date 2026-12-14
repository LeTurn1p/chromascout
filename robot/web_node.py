#!/usr/bin/env python3
"""
web_node.py - the robot's brain and its web API. Runs inside the container (started by robot.sh).

    dashboard (robot_hub.py, port web.port)  ->  /api/...  ->  this node (port web.internal_port)
    /scan, /map, TF (slam_toolbox)            ->  live points, map picture, robot pose
    camera_stream.py /status.json             ->  where the coloured object is in the picture
    wheel speeds                              ->  /cmd_vel  ->  gopigo_node.py  ->  gopigo_udp.py

Modes (Controller):
  manual  driving with the dashboard buttons; stops if the page is silent for CMD_TIMEOUT_S.
  auto    mapping. Default "wander": drive ahead, turn at obstacles; when the map stops growing, drive to the
          nearest unmapped edge (navigation.py). Map complete -> back to the start point.
          settings auto.style: frontier = always drive from one unmapped edge to the next.
  find    drive to the object if the camera sees it, otherwise to a saved object waypoint, otherwise
          explore / patrol the map until it is seen; stop in front of it.
  goto    drive to a point clicked on the map, along an A* route that is re-planned around obstacles.
  home    back to the start point along a planned route (or the driven trail).

Safety, in every mode: no driving forward when the lidar or the low front distance sensor sees something
too close; nothing turns on the spot with an obstacle inside the turning circle (robot.radius_m), except
when driving by hand; motors stop when the robot is picked up or the lidar data is lost.
Low obstacles the lidar cannot see are remembered for path planning (OBSTACLE_MEMORY_S).

Objects: when the camera sees the object, its place on the map (camera direction + lidar distance) is
saved as a waypoint; waypoints are saved with the map.

Maps (MapManager): "Save" stores the slam_toolbox pose graph + a grid for place recognition in maps/.
At start-up the robot looks for the place in the saved maps (place_recognition.py) and loads the one that
fits when AUTO or Find is started; otherwise a new map is made.

Settings: settings.yaml (see settings.py).
"""
import json
import math
import os
import re
import sys
import threading
import time
import urllib.request
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import numpy as np

import navigation as nav
import settings

_S = settings.load()

PORT = int(_S["web"]["internal_port"])   # robot_hub.py serves the dashboard on web.port and passes data here
CMD_TIMEOUT_S = 0.4          # stop if the browser has been silent this long
FRONT_STOP_M = _S["driving"]["front_stop_m"]          # forward is blocked closer than this
FRONT_HALF_ANGLE_DEG = 30.0
DEFAULT_SPEED = _S["driving"]["default_speed"]         # m/s
MAX_SPEED = _S["driving"]["max_speed"]
TURN_PER_SPEED = _S["driving"]["turn_per_speed"]         # turning speed (rad/s) = speed * this  (0.10 m/s -> 0.6 rad/s)
MAX_TURN = _S["driving"]["max_turn"]

AUTO_MAX_SPEED = _S["auto"]["max_speed"]        # m/s, AUTO and return never drive faster than this
AUTO_MAX_TURN = _S["auto"]["max_turn"]         # rad/s, slow turns keep the map sharp
TURN_PAUSE_S = _S["auto"]["turn_pause_s"]       # AUTO / return: stand still this long before and after spinning
AUTO_AVOID_M = _S["auto"]["avoid_m"]          # AUTO turns away when something is closer than this ahead
SIDE_KEEP_M = _S["auto"]["side_keep_m"]           # AUTO steers away from a wall closer than this on one side
AUTO_STYLE = _S["auto"]["style"]                  # "wander" or "frontier"
if AUTO_STYLE not in ("wander", "frontier"):
    print("[settings] auto.style must be wander or frontier (got %r) - using wander" % AUTO_STYLE)
    AUTO_STYLE = "wander"
WANDER_STALL_S = _S["auto"]["wander_stall_s"]     # wander: map not growing this long -> drive to an unmapped edge
WANDER_GAIN_M2 = 2.0                              # "growing" = at least this much new mapped area
CRUMB_STEP_M = 0.15          # a trail point is saved every 15 cm
CRUMB_REACHED_M = 0.15
HOME_BLOCKED_ABORT_S = 5.0   # return drive gives up if the way stays blocked this long

LOAD_SPEED = 0.06            # m/s, the short straight drive after loading a map
LOAD_CLEAR_M = 0.45          # free space needed in front (or behind) for that drive
VERIFY_THRESHOLD = _S["maps"]["verify_threshold"]  # after loading, the scan must fit the map at least this well (0..1)

GOAL_REACHED_M = 0.12        # go-to: close enough to the clicked point
OBSTACLE_MEMORY_S = 60.0     # obstacles seen by the lidar are remembered this long for path planning
LOW_X = _S["low_sensors"]["x_m"]             # low front distance sensor: position on the robot
LOW_Y = _S["low_sensors"]["y_m"]
LOW_STOP_M = _S["low_sensors"]["stop_m"]     # nothing closer than this to the sensor when driving forward
LOW_EXPECTED = bool(_S["low_sensors"]["distance_sensor"]) or bool(_S["low_sensors"]["ultrasonic_port"])
LOW_DEAD_SPEED = 0.08                        # autonomous top speed while the low sensor is not answering
LOW_FRESH_S = 0.5
ROBOT_RADIUS_M = _S["robot"]["radius_m"]     # turning circle ("hitbox") round the middle of the wheel axle
ESCAPE_SPEED = 0.06
BODY_REAR, BODY_FRONT, BODY_HALF_W = -0.17, 0.11, 0.10   # robot body round the wheel axle (m)
CLOSE_MEM_M = 0.30                           # lidar points this close are remembered...
CLOSE_MEMORY_S = 20.0                        # ...for this long (they may slip under the 12 cm minimum range)
ODOM_FRESH_S = 0.6                           # autonomous modes stop when odometry is older than this
ESCAPE_PAUSE_S = 2.0                         # ...wait this long, then try again the other way first
ESCAPE_MAX_S = 8.0                           # give up making room after this long (blocked)
ESCAPE_ARC_M = 0.45                          # arc radius when moving away from a wall at the side
LOOK_DRIVE_M = 0.6           # place recognition look-around: drive this far between scans
LOOK_DRIVE_SPEED = 0.08      # m/s
LOOK_TURN_SPEED = 0.4        # rad/s
LOOK_SETTLE_S = 0.6          # stand still this long before each scan
PATROL_SPACING_M = 2.5       # Find object on a finished map: look around at spots this far apart

# ---- object finding (green object seen by camera_stream.py)
CAMERA_HFOV_DEG = _S["camera"]["hfov_deg"]      # Camera Module 3 Wide: horizontal field of view
DETECT_FRESH_S = 0.6         # a detection older than this is not used for steering
FIND_STOP_M = _S["find"]["stop_distance_m"]           # "in front of it": lidar distance straight ahead
FIND_STOP_AREA_FRAC = _S["find"]["stop_area_frac"]   # ...or the object fills this part of the picture
FIND_CENTER = _S["find"]["center"]           # |offset| below this = object is in the middle of the picture
FIND_LOST_S = _S["find"]["lost_s"]            # object out of sight this long during the approach = search again
FIND_NEAR_M = _S["find"]["near_m"]            # at a waypoint: this close, then turn around to look for it
FIND_DETOUR_S = 3.0          # something other than the object is in the way: wander this long
OBJECT_MERGE_M = _S["find"]["merge_m"]       # sightings closer than this to a waypoint update it instead of adding one
OBJECT_MAX_RANGE_M = _S["find"]["max_range_m"]     # only objects this close are placed on the map (lidar distance)
OBJECT_MAX_TURN = 0.10       # rad/s: no marking while turning faster (the picture lags behind the lidar)
OBJECT_MIN_SIGHTINGS = int(_S["find"]["min_sightings"])  # a waypoint counts (map, find, saving) after this many hits
CAMERA_URL = "http://127.0.0.1:%d" % int(_S["camera"]["port"])  # camera_stream.py (the container uses the host network)


wrap = nav.wrap               # angle -> -pi..pi


class Controller:
    """Everything that does not need ROS: command state, safety and scan -> points."""

    def __init__(self, lidar_x=0.0, lidar_y=0.0, lidar_yaw_deg=0.0):
        self.lock = threading.Lock()
        self.lx, self.ly = lidar_x, lidar_y
        self.yaw = math.radians(lidar_yaw_deg)
        self.action = "stop"
        self.action_t = 0.0
        self.speed = DEFAULT_SPEED
        self.points = []          # [[x_mm forward, y_mm left], ...] in the robot frame (for the web page)
        self.pts = np.zeros((0, 2))   # the same points as a numpy array, for the safety checks
        self.front = None         # metres, None = nothing seen ahead
        self.scan_t = 0.0
        self.scan_hz = 0.0
        self._n = 0
        self._n_t = time.time()
        self.volt = None
        self.odom = (0.0, 0.0, 0.0)
        self.odom_t = 0.0
        self.blocked = False
        self.left = None          # nearest obstacle on the left / right side (metres)
        self.right = None
        self.mode = "manual"      # manual | auto | home
        self.msg = ""
        self.pose = None          # (x, y, heading) in the map frame (or odom if SLAM gives no pose)
        self.pose_src = None
        self.pose_t = 0.0
        self.crumbs = []          # trail of (x, y); crumbs[0] is the start point
        self.start_th = 0.0
        self.turn_dir = 0
        self.blocked_since = None
        self.aligning = False
        self.last_kind = "stop"   # last motion sent in AUTO / return: stop, drive or spin
        self.pause_until = 0.0
        self.rear = None          # nearest obstacle straight behind (metres)
        self.load_dir = 0         # +1 forward / -1 backward during the drive after loading a map
        self.load_start = None
        self.load_move = 0.16
        self.load_result = None   # None while driving, then "done", "blocked" or "aborted"
        self.map_info = {"status": "", "current": None, "recognized": None, "maps": [], "busy": False}
        self.lifted = False
        self.user_gen = 0           # bumped by every user command (user_interrupt) and by being picked up
        self.map_meta = {"ver": 0}   # width, height, res, ox, oy of the SLAM map picture (/api/map.png)
        self.map_png = b""
        self.goal = None          # (x, y) in the map frame while mode == "goto"
        self.detect = None        # latest colour detection from camera_stream.py, or None
        self.detect_t = 0.0
        self.attitude = None      # (roll, pitch) degrees from the gyro
        self.attitude_t = 0.0
        self.odom_w = 0.0         # turning speed from /odom, rad/s
        self.objects = []         # waypoints of the object: [x, y, sightings] in the map frame
        self.grid = None          # latest SLAM map (data, width, height, res, ox, oy) for path planning
        self.nav = nav.Navigator(self.lock)     # follows planned paths (go-to, AUTO, find, return)
        self.obst_mem = {}        # 10 cm cell -> time the lidar last saw something there (map frame)
        self.low = {}             # low front sensors: name -> (distance m or None, time)
        self.low_mem = {}         # 5 cm cell -> time the low sensor last saw something there (map frame)
        self.close_mem = {}       # 5 cm cell -> time the lidar last saw something very close (map frame)
        self.escaping = False     # backing off / driving clear before a turn on the spot
        self.escape_t = 0.0
        self.escape_pause_until = 0.0
        self.escape_flip = False
        self._explore_reset()
        self._find_reset()

    def user_interrupt(self):
        """The user did something (STOP, a mode, a drive key, a go-to). Multi-step map actions that started
        earlier check this counter and give up instead of carrying on to AUTO / loading a map."""
        with self.lock:
            self.user_gen += 1

    def set_action(self, action):
        if action not in ("forward", "backward", "left", "right"):
            action = "stop"
        with self.lock:
            if action != "stop" and self.mode != "manual":
                if self.mode == "load":
                    self.load_result = "aborted"
                self.mode = "manual"                  # driving by hand ends AUTO / return / go-to / map loading
                self.goal = None
                self.nav.reset()
                self.msg = ""
            self.action = action
            self.action_t = time.time()

    def set_mode(self, mode, gen=None):
        """gen: only switch if no user command came in since user_gen was gen (map actions use this).
        Returns False when refused (sethome without a position, return without a trail, or a stale gen)."""
        with self.lock:
            if gen is not None and gen != self.user_gen:
                return False
            if mode == "sethome":
                if self.pose is None:
                    self.msg = "No position yet - cannot set the start point"
                    return False
                self.crumbs = [(self.pose[0], self.pose[1])]
                self.start_th = self.pose[2]
                self.msg = "Start point set here"
                return True
            if mode == "home" and (self.pose is None or not self.crumbs):
                self.msg = "No position yet - cannot return"
                return False
            if mode not in ("auto", "home", "find"):
                mode = "manual"
            if self.mode == "load":
                self.load_result = "aborted"
            self.goal = None
            self.nav.reset()
            self._explore_reset()
            self._find_reset()
            self.mode = mode
            self.msg = {"find": "Searching for the object...", "auto": "Exploring: looking for unmapped areas...",
                        "home": "Returning to the start point..."}.get(mode, "")
            self.turn_dir = 0
            self.blocked_since = None
            self.aligning = False
            self.home_trail = False
            self.last_kind = "stop"
            self.pause_until = 0.0
            self.action = "stop"
            return True

    def _find_reset(self):
        self.find_phase = "search"     # search | approach | look
        self.find_seen_t = 0.0
        self.find_off = 0.0
        self.find_area = 0.0           # part of the picture the object fills (0..1)
        self.find_target = None        # index into self.objects while driving to a waypoint
        self.find_visited = set()      # waypoints already checked without seeing the object
        self.find_turned = 0.0
        self.find_last_th = None
        self.find_detour_until = 0.0
        self.patrol = None             # viewpoints to visit when the map is complete but the object not seen
        self.patrol_i = 0
        self.patrol_turn = None        # (turned so far, last heading) while looking around at a viewpoint

    def _explore_reset(self):
        self.exp_planning = False      # looking for the next unexplored edge (background thread)
        self.exp_token = 0
        self.exp_target = None         # (x, y) of the frontier being driven to
        self.exp_avoid = []            # frontiers that could not be reached
        self.exp_done = False          # nothing left to explore
        self.exp_count = 0
        self.exp_phase = "wander" if AUTO_STYLE != "frontier" else "frontier"
        self.wd_known = None           # wander: mapped area (m2) when the map last grew, and when that was
        self.wd_t = 0.0
        self.wd_check_t = 0.0

    def set_goal(self, x, y):
        """Drive to (x, y) on the map. Returns None when started, otherwise the reason why not."""
        with self.lock:
            if self.lifted:
                return "The robot is picked up"
            if self.pose is None or self.pose_src != "map" or time.time() - self.pose_t > 1.5:
                return "No map position yet"
            if self.mode == "load":
                return "A map is being loaded - wait a moment"
            self.goal = (float(x), float(y))
            self.nav.set_goal(x, y, GOAL_REACHED_M)
            self.mode = "goto"
            self.msg = "Planning a route to %.2f, %.2f m" % self.goal
            self.turn_dir = 0
            self.blocked_since = None
            self.last_kind = "stop"
            self.pause_until = 0.0
            self.action = "stop"
            return None

    def set_detect(self, d):
        age = d.get("age_s")
        if not isinstance(age, (int, float)) or not math.isfinite(age):   # also None
            age = 0.0 if "age_s" not in d else 99.0   # older camera_stream without age_s: trust it as before
        with self.lock:
            self.detect = d
            self.detect_t = time.time() - max(0.0, float(age))   # when the camera saw it, not when we asked
            if age < DETECT_FRESH_S:                   # an old picture is not put on the map
                self._mark_object(d, time.time())

    def _bearing(self, offset):
        """camera offset (-1 left .. +1 right) -> direction in the robot frame (radians, left = +)"""
        return -math.atan(offset * math.tan(math.radians(CAMERA_HFOV_DEG) / 2.0))

    def _range_at(self, b, width_deg=3.0):
        """Nearest lidar point in direction b (robot frame, radians), metres, or None."""
        width = math.radians(width_deg)
        r = None
        for px, py in self.points:
            if abs(wrap(math.atan2(py, px) - b)) <= width:
                dist = math.hypot(px, py) / 1000.0
                if r is None or dist < r:
                    r = dist
        return r

    def _mark_object(self, d, now):
        """Camera sees the object: put it on the map (camera direction + lidar distance in that direction)."""
        if not d or not d.get("found") or d.get("offset") is None:
            return
        if self.pose is None or self.pose_src != "map" or now - self.pose_t > 0.5:
            return
        if now - self.scan_t > 0.5 or abs(self.odom_w) > OBJECT_MAX_TURN:
            return
        b = self._bearing(float(d["offset"]))
        r = self._range_at(b, 1.5)
        r_wide = self._range_at(b, 5.0)
        if r is not None and r_wide is not None and r - r_wide > 0.25:
            return                                     # an edge of something nearer is right next to it: unsure
        low = self._low_front(now)
        if r is None and low is not None and abs(float(d["offset"])) < 0.15:
            r = LOW_X + low                            # too low for the lidar, but straight ahead of the low sensor
        if r is None or r > OBJECT_MAX_RANGE_M:
            return                                     # the lidar sees nothing there (object too low?)
        x, y, th = self.pose
        ox, oy = x + r * math.cos(th + b), y + r * math.sin(th + b)
        for o in self.objects:
            if math.hypot(o[0] - ox, o[1] - oy) < OBJECT_MERGE_M:
                n = min(o[2], 20)
                o[0] = (o[0] * n + ox) / (n + 1)       # average of the sightings
                o[1] = (o[1] * n + oy) / (n + 1)
                o[2] += 1
                if o[2] == OBJECT_MIN_SIGHTINGS and self.mode == "auto":
                    self.msg = "Object marked on the map at %.2f, %.2f m - mapping continues" % (o[0], o[1])
                return
        self.objects.append([ox, oy, 1])

    def confirmed_objects(self):
        return [o for o in self.objects if o[2] >= OBJECT_MIN_SIGHTINGS]

    def set_attitude(self, roll, pitch):
        with self.lock:
            self.attitude = (roll, pitch)
            self.attitude_t = time.time()

    def update_pose(self, x, y, th, src):
        """Robot pose, 10 times a second. Saves the trail that 'return to start' follows backwards."""
        with self.lock:
            if src != self.pose_src:                  # map <-> odom: old trail and memories are in another frame
                self.crumbs = []
                self.low_mem.clear()
                self.close_mem.clear()
                self.pose_src = src
            self.pose = (x, y, th)
            self.pose_t = time.time()
            if not self.crumbs:
                self.crumbs = [(x, y)]
                self.start_th = th
                print("[pose] start point set at x=%.2f y=%.2f (%s frame)" % (x, y, src), flush=True)
                return
            if self.mode == "home":
                return
            lx, ly = self.crumbs[-1]
            if math.hypot(x - lx, y - ly) < CRUMB_STEP_M:
                return
            for j in range(len(self.crumbs) - 6):     # crossed our own trail: cut the loop out
                cx, cy = self.crumbs[j]
                if math.hypot(x - cx, y - cy) < 0.2:
                    del self.crumbs[j + 1:]
                    return
            self.crumbs.append((x, y))

    def start_load(self, direction, distance, gen=None):
        """Short straight drive used when a saved map is loaded. Refused (False) if the user acted since gen."""
        with self.lock:
            if gen is not None and gen != self.user_gen:
                self.load_result = "aborted"
                return False
            self.mode = "load"
            self.load_dir = direction
            self.load_move = distance
            self.load_start = (self.odom[0], self.odom[1])
            self.load_result = None
            self.action = "stop"

    def set_speed(self, v):
        with self.lock:
            self.speed = max(0.03, min(MAX_SPEED, float(v)))

    def on_scan(self, angle_min, angle_inc, ranges, range_min, range_max):
        """Lidar scan -> points in the robot frame and the nearest obstacle in front / left / right / behind."""
        r = np.asarray(ranges, dtype=np.float64)
        a = angle_min + angle_inc * np.arange(r.size)
        ok = (r >= max(range_min, 0.05)) & (r <= range_max)            # also drops 0, inf and nan
        r, a = r[ok], a[ok]
        lx, ly = r * np.cos(a), r * np.sin(a)
        cy, sy = math.cos(self.yaw), math.sin(self.yaw)
        x = self.lx + lx * cy - ly * sy                                 # laser frame -> robot frame
        y = self.ly + lx * sy + ly * cy
        pts = np.trunc(np.column_stack((x, y)) * 1000.0)
        ang, d = np.arctan2(y, x), np.hypot(x, y)
        half, side_max = math.radians(FRONT_HALF_ANGLE_DEG), math.radians(100.0)

        def nearest(sel):
            return float(d[sel].min()) if sel.any() else None

        front = nearest(np.abs(ang) <= half)
        rear = nearest(np.abs(ang) >= math.pi - half)
        left = nearest((ang > half) & (ang <= side_max))
        right = nearest((ang < -half) & (ang >= -side_max))
        points = pts.astype(np.int64).tolist()
        now = time.time()
        with self.lock:
            self.points, self.pts = points, pts
            self.front = front
            self.left, self.right, self.rear = left, right, rear
            self.scan_t = now
            self._n += 1
            if now - self._n_t >= 2.0:
                self.scan_hz = self._n / (now - self._n_t)
                self._n, self._n_t = 0, now

    def set_lifted(self, lifted):
        with self.lock:
            if lifted and not self.lifted:
                self.user_gen += 1                     # cancels a look-around / map load waiting to continue
                if self.mode == "load":
                    self.load_result = "aborted"
                self.mode = "manual"                  # picked up: AUTO / return / go-to / loading stop
                self.goal = None
                self.nav.reset()
                self.msg = "Robot picked up - put it down on the floor."
            elif self.lifted and not lifted:
                self.msg = ("Robot put down. Turning it by hand is fine (the gyro measured it). If you carried it "
                            "somewhere else, press Recognize place / Load, or New map.")
            self.lifted = lifted

    def set_low(self, name, dist):
        """Low front sensor reading (metres from the sensor, None = nothing in range)."""
        with self.lock:
            self.low[name] = (dist, time.time())

    def _low_front(self, now=None):
        """Nearest fresh low-sensor reading in metres from the sensor, or None."""
        now = time.time() if now is None else now
        best = None
        for d, t in self.low.values():
            if d is not None and now - t < LOW_FRESH_S and (best is None or d < best):
                best = d
        return best

    def _low_block(self, now=None):
        """The low reading that should stop the robot: like _low_front, but None when the lidar sees the same
        thing (a wall at the edge of the sensor's 25 degree cone). Then the lidar's own, closer stopping rule
        applies, and the planners - which keep to the lidar rule - are not stopped short of a free path."""
        low = self._low_front(now)
        if low is None or not len(self.pts):
            return low
        dx = self.pts[:, 0] / 1000.0 - LOW_X
        dy = self.pts[:, 1] / 1000.0 - LOW_Y
        d = np.hypot(dx, dy)
        in_cone = (dx > 0) & (np.abs(np.arctan2(dy, dx)) < math.radians(15.0)) & (np.abs(d - low) < 0.08)
        return None if in_cone.any() else low

    def _near_pts(self):
        """Lidar points + remembered low obstacles near the robot: robot frame, mm, numpy (N, 2)."""
        low = self._low_points()
        return np.vstack((self.pts, np.array(low).reshape(-1, 2))) if low else self.pts

    def _inside_hitbox(self, margin=0.0):
        """Obstacle points inside the turning circle, robot frame in metres."""
        p = self._near_pts()
        lim = (ROBOT_RADIUS_M + margin) * 1000.0
        return [tuple(q) for q in (p[(p * p).sum(axis=1) < lim * lim] / 1000.0).tolist()]

    def _sweep_clear(self, v, w, secs=1.5, step=0.1):
        """True if the robot body (rectangle BODY_REAR..BODY_FRONT x +-BODY_HALF_W, 1 cm margin) touches no
        nearby obstacle point while driving (v, w) for `secs`. Used before an escape arc."""
        p = self._near_pts() / 1000.0
        if not len(p):
            return True
        x = y = th = 0.0
        for _ in range(int(secs / step)):
            th += w * step
            x += v * math.cos(th) * step
            y += v * math.sin(th) * step
            c, sn = math.cos(th), math.sin(th)
            dx, dy = p[:, 0] - x, p[:, 1] - y
            bx, by = dx * c + dy * sn, -dx * sn + dy * c          # points in the body frame at that moment
            if np.any((bx > BODY_REAR - 0.01) & (bx < BODY_FRONT + 0.01) & (np.abs(by) < BODY_HALF_W + 0.01)):
                return False
        return True

    def _hitbox(self, v, w):
        """No turning on the spot while something is inside the turning circle: the corners would hit it.
        The robot first moves slowly out of the way (straight, or in a wide arc away from a wall at its side),
        then turns. Not in manual driving: by hand the robot does exactly what the buttons say."""
        if self.mode == "manual" or abs(w) < 0.05 or abs(v) >= 0.05:
            self.escaping = False
            return v, w
        inside = self._inside_hitbox(0.03 if self.escaping else 0.0)   # 3 cm extra once escaping (no jitter)
        if not inside:
            if self.escaping and self.msg.startswith("Too close to turn"):
                self.msg = ""
            self.escaping = False
            return v, w
        push = -sum(px / math.hypot(px, py) for px, py in inside)       # >0: obstacles behind -> go forward
        low = self._low_block()
        can_fwd = (self._clear_ahead() and (self.front is None or self.front >= FRONT_STOP_M)   # same rules as
                   and (low is None or low >= LOW_STOP_M))                                    # the final gates
        can_back = self.rear is None or self.rear > ROBOT_RADIUS_M + 0.03
        if push > 0.3:
            order = (1, -1)
        elif push < -0.3:
            order = (-1, 1)
        else:
            order = (1, -1) if (self.front or 9.0) >= (self.rear or 9.0) else (-1, 1)
        side = -sum(py / math.hypot(px, py) for px, py in inside)       # >0: obstacles on the right
        now = time.time()
        if now < self.escape_pause_until:                              # gave up a moment ago: wait, then retry
            self.blocked = True
            return 0.0, 0.0
        if not self.escaping:
            self.escape_t = now
        elif now - self.escape_t > ESCAPE_MAX_S:                       # not getting anywhere: pause, say so
            self.escaping = False
            self.escape_flip = not self.escape_flip                    # next time start with the other way
            self.escape_pause_until = now + ESCAPE_PAUSE_S
            self.msg = "Too close to turn and cannot make room - trying again"
            self.blocked = True
            return 0.0, 0.0
        if self.escape_flip:
            order = order[::-1]
        for d in order:
            if (d > 0 and can_fwd and push > -0.3) or (d < 0 and can_back and push < 0.3):
                self.escaping = True
                v = d * ESCAPE_SPEED
                if abs(side) > 0.3:          # wall at the side: a wide arc away from it (straight would not help)
                    w_arc = math.copysign(v / ESCAPE_ARC_M, v * side)
                    if self._sweep_clear(v, w_arc):   # ...but an arc swings the far end of the body sideways
                        return v, w_arc
                return v, 0.0
        self.blocked = True                                            # boxed in: wait (a plan will change)
        return 0.0, 0.0

    def velocity(self):
        """(linear m/s, angular rad/s). The low front sensor can veto driving forward in every mode,
        and nothing turns on the spot with an obstacle inside the turning circle."""
        v, w = self._velocity()
        with self.lock:
            now = time.time()
            if self.mode != "manual" and now - self.odom_t > ODOM_FRESH_S and (v or w):
                self.blocked = True                        # no wheel odometry: autonomous driving would be blind
                self.msg = "No wheel odometry from the motor bridge - waiting"
                v, w = 0.0, 0.0
            if (LOW_EXPECTED and self.mode != "manual" and v > LOW_DEAD_SPEED
                    and not any(now - t < 1.0 for _, t in self.low.values())):
                k = LOW_DEAD_SPEED / v                     # low sensor silent: slow, the lidar still covers above 12 cm
                v, w = v * k, w * k
                if not self.msg.startswith("Low sensor"):
                    self.msg = "Low sensor not answering - driving slowly"
            self._remember_low(now)                        # low obstacles into the memory in every mode
            if not self.lifted:
                v, w = self._hitbox(v, w)
        if v > 0:
            with self.lock:
                low = self._low_block()
                gated = ((low is not None and low < LOW_STOP_M)
                         or (self.front is not None and self.front < FRONT_STOP_M))   # last rules for every mode
                if gated:
                    self.blocked = True
                    v = 0.0
                    # what is left is a turn on the spot: not with something inside the turning circle
                    if w and self.mode != "manual" and self._inside_hitbox():
                        w = 0.0
        return v, w

    def _velocity(self):
        """(linear m/s, angular rad/s) to send right now."""
        now = time.time()
        with self.lock:
            if self.lifted:
                return 0.0, 0.0
            lidar_alive = now - self.scan_t < 1.0
            front = self.front if lidar_alive else None
            low = self._low_block(now)
            if low is not None:                       # something low that the lidar may not see
                lf = LOW_X + low                      # (distance from the middle of the robot, like front)
                if low < LOW_STOP_M:                  # the final gate stops forward here: tell the modes so
                    lf = min(lf, FRONT_STOP_M - 0.01)
                front = lf if front is None else min(front, lf)
            s = self.speed
            self.blocked = False

            if self.mode == "load":
                return self._load(lidar_alive)
            if self.mode == "look360":
                return self._look360(now, lidar_alive)

            if self.mode != "manual":
                if not lidar_alive:
                    self.mode, self.msg = "manual", "Stopped: no lidar data"
                    return 0.0, 0.0
                sa = min(s, AUTO_MAX_SPEED)
                ta = min(AUTO_MAX_TURN, sa * TURN_PER_SPEED)
                if self.mode == "auto":
                    v, w = self._explore(front, sa, ta, now)
                    if self.exp_done:
                        self._explore_finished()
                elif self.mode == "goto":
                    v, w = self._goto(front, sa, ta, now)
                elif self.mode == "find":
                    v, w, smooth = self._find(front, sa, ta, now)
                    if smooth:                        # steering at the object: no stops between turns
                        self.last_kind = "stop" if (v == 0.0 and w == 0.0) else ("spin" if v == 0.0 else "drive")
                        return v, w
                else:
                    v, w = self._home(front, sa, ta, now)
                return self._pause_at_turns(v, w, now)

            action = self.action if now - self.action_t < CMD_TIMEOUT_S else "stop"
            if action == "forward":
                if not lidar_alive or (front is not None and front < FRONT_STOP_M):
                    self.blocked = True               # obstacle ahead, or no lidar data = no forward
                    return 0.0, 0.0
                return s, 0.0
            if action == "backward":
                return -s, 0.0
            t = min(MAX_TURN, s * TURN_PER_SPEED)
            if action == "left":
                return 0.0, t
            if action == "right":
                return 0.0, -t
            return 0.0, 0.0

    def start_look360(self, gen=None):
        """Short look-around for place recognition: scan here, drive ~60 cm towards the most open direction,
        scan, turn 90 degrees to the roomier side, drive ~60 cm, scan. Moving shows the room from several
        spots (behind furniture, other corners). Frames end up in self.look_frames, look_done = True.
        Refused (False) if the user acted since gen."""
        with self.lock:
            if gen is not None and gen != self.user_gen:
                self.look_done = True
                return False
            self.mode = "look360"
            self.action = "stop"
            self.look_frames = []
            self.look_steps = ["capture", "turn_open", "drive", "capture", "turn_side", "drive", "capture"]
            self.look_step_t = time.time()
            self.look_ref = None
            self.look_t0 = time.time()
            self.look_done = False
            self.msg = "Looking around to recognise the place..."

    def _open_direction(self):
        """Robot-frame angle with the most free room (30 degree sectors, nearest point in each)."""
        best = (0.0, 0.0)
        for k in range(12):
            a0 = -math.pi + k * math.pi / 6
            near = None
            for px, py in self.points:
                a = math.atan2(py, px)
                if abs(wrap(a - (a0 + math.pi / 12))) <= math.pi / 12:
                    d = math.hypot(px, py) / 1000.0
                    near = d if near is None else min(near, d)
            if near is not None and near > best[1]:
                best = (wrap(a0 + math.pi / 12), near)
        return best[0]

    def _look360(self, now, lidar_alive):
        if not lidar_alive or now - self.look_t0 > 60.0 or not self.look_steps:
            self.mode, self.look_done, self.msg = "manual", True, ""
            return 0.0, 0.0
        step = self.look_steps[0]
        ox, oy, oth = self.odom

        def next_step():
            self.look_steps.pop(0)
            self.look_step_t = now
            self.look_ref = None
            return 0.0, 0.0
        if step == "capture":
            if now - self.look_step_t < LOOK_SETTLE_S or self.scan_t < self.look_step_t + LOOK_SETTLE_S:
                return 0.0, 0.0                                # stand still, wait for a fresh scan
            self.look_frames.append((ox, oy, oth, list(self.points)))
            return next_step()
        if step in ("turn_open", "turn_side"):
            if self.look_ref is None:
                if step == "turn_open":
                    want = self._open_direction()
                else:
                    left = 99.0 if self.left is None else self.left
                    right = 99.0 if self.right is None else self.right
                    want = math.pi / 2 if left >= right else -math.pi / 2
                self.look_ref = (oth, want)
            start, want = self.look_ref
            done = wrap(oth - start)
            if abs(want - done) < math.radians(4) or now - self.look_step_t > 15.0:
                return next_step()
            return 0.0, math.copysign(LOOK_TURN_SPEED, want - done)
        if step == "drive":
            if self.look_ref is None:
                self.look_ref = (ox, oy)
            moved = math.hypot(ox - self.look_ref[0], oy - self.look_ref[1])
            if moved >= LOOK_DRIVE_M or not self._clear_ahead() or now - self.look_step_t > 15.0:
                return next_step()
            return LOOK_DRIVE_SPEED, 0.0
        return next_step()

    def _load(self, lidar_alive):
        """Drive load_move metres straight (direction load_dir), measured with the wheel odometry."""
        done = math.hypot(self.odom[0] - self.load_start[0], self.odom[1] - self.load_start[1])
        if done >= self.load_move:
            self.mode, self.load_result = "manual", "done"
            return 0.0, 0.0
        clear = self.front if self.load_dir > 0 else self.rear
        if not lidar_alive or (clear is not None and clear < FRONT_STOP_M):
            self.mode, self.load_result = "manual", "blocked"
            self.blocked = True
            return 0.0, 0.0
        return self.load_dir * LOAD_SPEED, 0.0

    def _pause_at_turns(self, v, w, now):
        """Stand still TURN_PAUSE_S between driving and turning on the spot (both ways).
        The robot is then motionless while the lidar sees the corner, so SLAM can match the scans
        before and after the turn instead of guessing from slipping wheels."""
        if v == 0.0 and w == 0.0:
            kind = "stop"
        elif v == 0.0:
            kind = "spin"
        else:
            kind = "drive"
        if now < self.pause_until:
            return 0.0, 0.0
        if kind != "stop" and self.last_kind != "stop" and kind != self.last_kind:
            self.pause_until = now + TURN_PAUSE_S     # drive -> spin or spin -> drive: stop first
            self.last_kind = "stop"
            return 0.0, 0.0
        self.last_kind = kind
        return v, w

    def _auto(self, front, s, t):
        """Wander: drive forward, turn towards the more open side when something is ahead.
        Low obstacles the lidar cannot see (remembered from the low front sensor) count too."""
        far = 99.0
        f = far if front is None else front
        lt = far if self.left is None else self.left
        rt = far if self.right is None else self.right
        half = math.radians(FRONT_HALF_ANGLE_DEG)
        for px, py in self._low_points(1.0):
            d, a = math.hypot(px, py) / 1000.0, math.atan2(py, px)
            if abs(a) <= half:
                f = min(f, d)
            elif half < a <= math.radians(100.0):
                lt = min(lt, d)
            elif -math.radians(100.0) <= a < -half:
                rt = min(rt, d)
        if f < AUTO_AVOID_M or (self.turn_dir and f < AUTO_AVOID_M + 0.15):
            if not self.turn_dir:
                self.turn_dir = 1 if lt >= rt else -1   # keep turning the same way until the front is clear
            return 0.0, self.turn_dir * t
        self.turn_dir = 0
        w = 0.0
        if lt < SIDE_KEEP_M and lt <= rt:
            w = -0.6 * t
        elif rt < SIDE_KEEP_M:
            w = 0.6 * t
        return s, w

    # ---------- helpers for path following
    def _map_pose(self, now):
        if self.pose is None or self.pose_src != "map" or now - self.pose_t > 1.0:
            return None
        return self.pose

    def _clear_ahead(self):
        """Nothing in a strip as wide as the robot, up to the stopping distance, straight ahead."""
        low = self._low_block()
        if low is not None and (low < LOW_STOP_M or LOW_X + low < FRONT_STOP_M + 0.05):
            return False
        p = self._near_pts()
        lim_x = (FRONT_STOP_M + 0.05) * 1000.0
        lim_y = nav.CLEAR_HALF_WIDTH_M * 1000.0
        return not ((p[:, 0] > 0.0) & (p[:, 0] < lim_x) & (np.abs(p[:, 1]) < lim_y)).any()

    def _points_map(self):
        """Obstacles for planning, map frame: what the lidar sees within 2 m now, plus what it has seen in the
        last OBSTACLE_MEMORY_S (a chair in a doorway is remembered when the robot turns away to go round)."""
        if self.pose is None:
            return []
        x, y, th = self.pose
        c, sn = math.cos(th), math.sin(th)
        now = time.time()
        mem = self.obst_mem
        p = self.pts[(self.pts * self.pts).sum(axis=1) < 4.0e6] / 1000.0          # within 2 m
        mx = x + p[:, 0] * c - p[:, 1] * sn
        my = y + p[:, 0] * sn + p[:, 1] * c
        for cell in np.unique(np.floor(np.column_stack((mx, my)) * 10.0).astype(np.int64), axis=0).tolist():
            mem[tuple(cell)] = now
        for k in [k for k, t in mem.items() if now - t > OBSTACLE_MEMORY_S]:
            del mem[k]
        self._remember_low(now)                        # also updates the close lidar memory
        pts = [((k[0] + 0.5) / 10.0, (k[1] + 0.5) / 10.0) for k in mem]
        pts += [((k[0] + 0.5) / 20.0, (k[1] + 0.5) / 20.0) for k in self.low_mem]
        return pts

    def _remember_low(self, now):
        """Put what the low sensor sees on the map memory. Only its front face is measured, so the object is
        assumed to be 30 cm deep (otherwise a route could cut behind the box, which the lidar cannot see)."""
        mem = self.low_mem
        low = self._low_front(now)
        if self.pose is not None and low is not None and low < 0.8 and self._low_block(now) is None:
            low = None                                 # the lidar sees it too (a wall, a door frame): nothing new
        if self.pose is not None and low is not None and low < 0.8:
            x, y, th = self.pose
            c, sn = math.cos(th), math.sin(th)
            half = min(0.06, low * 0.2)                # the beam is ~25 degrees wide
            for depth in (0.0, 0.1, 0.2, 0.3):
                for side in (-1.0, 0.0, 1.0):
                    px, py = LOW_X + low + depth, LOW_Y + side * half
                    mx, my = x + px * c - py * sn, y + px * sn + py * c
                    mem[(int(math.floor(mx * 20)), int(math.floor(my * 20)))] = now
        for k in [k for k, t in mem.items() if now - t > OBSTACLE_MEMORY_S]:
            del mem[k]
        self._remember_close(now)

    def _remember_close(self, now):
        """The lidar sees nothing closer than its minimum range (12 cm): remember what it saw close by, so a
        table leg that slides into the blind zone is still known when the robot turns."""
        cm = self.close_mem
        if self.pose is not None and len(self.pts):
            near = self.pts[(self.pts * self.pts).sum(axis=1) < (CLOSE_MEM_M * 1000.0) ** 2] / 1000.0
            if len(near):
                x, y, th = self.pose
                c, sn = math.cos(th), math.sin(th)
                for px, py in near.tolist():
                    cm[(int(math.floor((x + px * c - py * sn) * 20)), int(math.floor((y + px * sn + py * c) * 20)))] = now
        for k in [k for k, t in cm.items() if now - t > CLOSE_MEMORY_S]:
            del cm[k]

    def _low_points(self, reach=0.6):
        """Remembered low obstacles and recently seen very close lidar points near the robot,
        robot frame in mm like self.points (the lidar cannot see them right now)."""
        if self.pose is None or not (self.low_mem or self.close_mem):
            return []
        x, y, th = self.pose
        c, sn = math.cos(th), math.sin(th)
        out = []
        for k in list(self.low_mem) + list(self.close_mem):
            dx, dy = (k[0] + 0.5) / 20.0 - x, (k[1] + 0.5) / 20.0 - y
            if dx * dx + dy * dy < reach * reach:
                out.append(((dx * c + dy * sn) * 1000.0, (-dx * sn + dy * c) * 1000.0))
        return out

    def _nearest_front(self):
        """(distance m, angle rad) of the closest lidar point in the front half of the robot, or None."""
        p = self._near_pts()
        p = p[p[:, 0] > -50.0]
        if not len(p):
            return None
        px, py = p[int(np.argmin((p * p).sum(axis=1)))]
        return math.hypot(px, py) / 1000.0, math.atan2(py, px)

    def _nav_step(self, s, t, now):
        v, w = self.nav.step(self._map_pose(now), self.grid, self._points_map(), self._clear_ahead,
                             self.rear, s, t, now, self._nearest_front())
        self.blocked = self.nav.blocked_t is not None
        return v, w

    # ---------- AUTO: explore until the map has no open edges left
    def _explore(self, front, s, t, now):
        pose = self._map_pose(now)
        if self.grid is None or pose is None:
            if not self.msg.startswith("Exploring (no map"):
                self.msg = "Exploring (no map yet) - wandering until SLAM has a map"
            return self._auto(front, s, t)
        if self.exp_phase == "wander":
            if now - self.wd_check_t > 2.0:
                self.wd_check_t = now
                known = self._known_area()
                if self.wd_known is None or known > self.wd_known + WANDER_GAIN_M2:
                    self.wd_known, self.wd_t = known, now
                elif now - self.wd_t > WANDER_STALL_S:
                    self.exp_phase = "frontier"           # nothing new here: go where the map ends
                    self.nav.reset()
            if self.exp_phase == "wander":
                self.msg = "Exploring: driving ahead, turning at obstacles (%.0f m2 mapped)" % (self.wd_known or 0.0)
                return self._auto(front, s, t)
        if self.exp_planning:
            return 0.0, 0.0
        if self.nav.goal is None:
            self._find_frontier(pose)
            return 0.0, 0.0
        v, w = self._nav_step(s, t, now)
        res = self.nav.result
        if res == "arrived":
            self.exp_count += 1
            self.exp_avoid.append(self.exp_target)             # if it is still "unknown" from here, it never will be
            self.nav.reset()                                   # pick the next edge
            self._back_to_wander()
        elif res in ("no route", "blocked"):
            self.exp_avoid.append(self.exp_target)
            self.msg = "Could not reach that unmapped edge - trying another one"
            self.nav.reset()
        elif res == "lost":
            self.nav.reset()
        return v, w

    def _back_to_wander(self):
        if AUTO_STYLE != "frontier":
            self.exp_phase = "wander"
            self.wd_known, self.wd_check_t = None, 0.0

    def _known_area(self):
        """Mapped floor and walls in m2 (cells that are not 'unknown')."""
        data, res = self.grid[0], self.grid[3]
        a = np.asarray(data, dtype=np.int8)
        return float(np.count_nonzero(a >= 0)) * res * res

    def _find_frontier(self, pose):
        self.exp_planning = True
        self.exp_token += 1
        token, grid, extra, avoid = self.exp_token, self.grid, self._points_map(), list(self.exp_avoid)

        def run():
            try:
                found = nav.find_frontier(grid, pose[:2], extra, avoid)
            except Exception:
                found = None
            with self.lock:
                if token != self.exp_token:
                    return
                self.exp_planning = False
                if found is None:
                    self.exp_done = True
                    return
                path, (fx, fy), size = found
                self.exp_target = (fx, fy)
                self.nav.set_goal(fx, fy, 0.3)
                self.nav.path, self.nav.plan_t = path, time.time()
                self.msg = "Exploring: driving to an unmapped edge %.1f m away (%d done)" % (
                    nav.path_length(path), self.exp_count)
        threading.Thread(target=run, daemon=True).start()

    def _explore_finished(self):
        self.exp_done = False
        self.nav.reset()
        if self.crumbs and self.pose is not None:
            self.mode = "home"
            self.msg = "Map complete - everything reachable is mapped. Returning to the start point."
        else:
            self.mode = "manual"
            self.msg = "Map complete - everything reachable is mapped."

    # ---------- return to the start point
    def _home(self, front, s, t, now):
        """Planned path to the start point (falls back to the saved trail), then turn to the start heading."""
        if self.pose is None or now - self.pose_t > 1.0:
            self.mode, self.msg = "manual", "Return stopped: position lost"
            return 0.0, 0.0
        x, y, th = self.pose
        sx, sy = self.crumbs[0]
        if self.aligning or math.hypot(sx - x, sy - y) < CRUMB_REACHED_M:
            self.aligning = True                      # at the start point: turn to the start heading
            self.nav.reset()
            e = wrap(self.start_th - th)
            if abs(e) < math.radians(6):
                self.mode, self.msg, self.aligning = "manual", "Back at the start point", False
                return 0.0, 0.0
            return 0.0, math.copysign(min(t, max(0.15, abs(e))), e)
        if self.grid is not None and self.pose_src == "map" and not getattr(self, "home_trail", False):
            if self.nav.goal is None:
                self.nav.set_goal(sx, sy, CRUMB_REACHED_M)
            v, w = self._nav_step(s, t, now)
            if self.nav.result == "arrived":
                self.aligning = True
            elif self.nav.result in ("no route", "blocked", "lost"):
                self.nav.reset()
                self.home_trail = True                         # use the old way: the trail backwards
                self.msg = "No planned route home - following the driven trail back"
            return v, w
        return self._home_trail(front, s, t, now)

    def _home_trail(self, front, s, t, now):
        x, y, th = self.pose
        while len(self.crumbs) > 1 and math.hypot(x - self.crumbs[-1][0], y - self.crumbs[-1][1]) < CRUMB_REACHED_M:
            self.crumbs.pop()
        tx, ty = self.crumbs[-1]
        e = wrap(math.atan2(ty - y, tx - x) - th)
        if abs(e) > math.radians(25):
            self.blocked_since = None
            return 0.0, math.copysign(t, e)           # turn towards the next trail point first
        if front is not None and front < FRONT_STOP_M:
            self.blocked = True
            if self.blocked_since is None:
                self.blocked_since = now
            elif now - self.blocked_since > HOME_BLOCKED_ABORT_S:
                self.mode, self.msg = "manual", "Return stopped: the way is blocked"
            return 0.0, 0.0
        self.blocked_since = None
        return s, max(-t, min(t, 1.5 * e))

    # ---------- go to a point clicked on the map
    def _goto(self, front, s, t, now):
        if self.goal is None or self.nav.goal is None:
            self.mode = "manual"
            return 0.0, 0.0
        v, w = self._nav_step(s, t, now)
        res = self.nav.result
        gx, gy = self.goal
        if res is None:
            if self.nav.path is not None and not self.msg.startswith("Driving"):
                self.msg = "Driving to %.2f, %.2f m along a planned route" % (gx, gy)
            elif self.blocked:
                self.msg = "Something is in the way - planning a way round it"
            return v, w
        text = {"arrived": "Arrived at %.2f, %.2f m" % (gx, gy),
                "no route": "No route to %.2f, %.2f m on the map (walls in the way, or a gap too narrow)" % (gx, gy),
                "blocked": "Go-to stopped: the way stayed blocked",
                "lost": "Go-to stopped: position lost"}[res]
        self.mode, self.msg, self.goal = "manual", text, None
        self.nav.reset()
        return 0.0, 0.0

    def _find(self, front, s, t, now):
        """Mode "find": (v, w, smooth). Steer at the object when the camera sees it, otherwise go to a known
        waypoint and look around there, otherwise explore like AUTO."""
        d = self.detect if now - self.detect_t < DETECT_FRESH_S else None
        seen = bool(d and d.get("found") and d.get("offset") is not None)
        if seen:
            self.find_seen_t = now
            self.find_off = float(d["offset"])
            frac = d.get("area_frac")
            if frac is None:                     # older camera_stream.py: work it out from the pixels
                w, h = _S["camera"]["size"]
                frac = float(d.get("area") or 0) / float(w * h)
            self.find_area = float(frac)
            if self.find_phase != "approach":
                self.find_phase = "approach"
                self.nav.reset()
                self._explore_reset()
                self.msg = "Object in sight - driving to it"
        elif self.find_phase == "approach" and now - self.find_seen_t > FIND_LOST_S:
            self.find_phase = "search"
            self.msg = "Lost sight of the object - searching again"

        if self.find_phase == "approach" and now < self.find_detour_until:
            return self._auto(front, s, t) + (False,)                # going round something in the way
        if self.find_phase == "approach":
            off = self.find_off
            obj_r = self._range_at(self._bearing(off), 4.0)          # lidar distance towards the object
            low = self._low_front(now)
            if low is not None and abs(off) < 0.3:                   # object straight ahead and low
                obj_r = LOW_X + low if obj_r is None else min(obj_r, LOW_X + low)
            close = (obj_r is not None and obj_r < FIND_STOP_M) or self.find_area > FIND_STOP_AREA_FRAC
            if close:
                if abs(off) < FIND_CENTER or not seen:
                    where = ""
                    if self.pose is not None:
                        where = " at %.2f, %.2f m" % (self.pose[0], self.pose[1])
                    self.mode = "manual"
                    self.msg = "Object found! Stopped in front of it%s." % where
                    self._find_reset()
                    return 0.0, 0.0, True
                return 0.0, -math.copysign(0.6 * t, off), True       # close: just turn to face it
            if not seen:
                return 0.0, 0.0, True                                # wait a moment for it to show again
            if abs(off) > 0.35:
                return 0.0, -math.copysign(0.7 * t, off), True       # turn towards it first
            if front is not None and front < FRONT_STOP_M + 0.05:
                self.blocked = True                                  # something else is in the way
                self.find_detour_until = now + FIND_DETOUR_S
                self.turn_dir = 0
                return 0.0, 0.0, True
            return 0.8 * s, max(-t, min(t, -1.5 * off * t)), True

        # ---- not in sight: go to a known waypoint, or explore
        pose_ok = self.pose is not None and self.pose_src == "map" and now - self.pose_t < 1.0
        if pose_ok and self.find_target is None:
            x, y = self.pose[0], self.pose[1]
            best = None
            for i, o in enumerate(self.objects):
                if id(o) in self.find_visited or o[2] < OBJECT_MIN_SIGHTINGS:
                    continue
                dist = math.hypot(o[0] - x, o[1] - y)
                if best is None or dist < best[1]:
                    best = (i, dist)
            if best is not None:
                self.find_target = best[0]
                self.find_phase = "search"
                self.nav.reset()
                self._explore_reset()
                self.msg = "Driving to the object's waypoint (%.1f m away)" % best[1]
        if not pose_ok or self.find_target is None or self.find_target >= len(self.objects):
            self.find_target = None
            if self.patrol is None and not self.msg.startswith("Exploring"):
                self.msg = ("Exploring - looking for the object" if not self.confirmed_objects() else
                            "Exploring - the object was not at its waypoints")
            if self.patrol is not None:
                return self._patrol(s, t, now) + (False,)
            v, w = self._explore(front, s, t, now)
            if self.exp_done:                                  # map complete: look round the mapped area
                self.exp_done = False
                self.nav.reset()
                self.patrol = nav.patrol_points(self.grid, self.pose[:2], PATROL_SPACING_M) if self.pose else []
                self.patrol_i, self.patrol_turn = 0, None
            return v, w, False

        x, y, th = self.pose
        ox, oy = self.objects[self.find_target][0], self.objects[self.find_target][1]
        dist = math.hypot(ox - x, oy - y)
        if self.find_phase == "look" or dist < FIND_NEAR_M:
            if self.find_phase != "look":
                self.nav.reset()
                self.find_phase, self.find_turned, self.find_last_th = "look", 0.0, th
                self.msg = "At the waypoint - looking around"
            self.find_turned += abs(wrap(th - self.find_last_th))
            self.find_last_th = th
            if self.find_turned > 2 * math.pi:                       # full turn, nothing seen: wrong waypoint
                del self.objects[self.find_target]
                self.find_target = None
                self._give_up_target("Object not seen at its waypoint - waypoint removed, trying elsewhere")
                return 0.0, 0.0, False
            e = wrap(math.atan2(oy - y, ox - x) - th)                # first face the waypoint, then go round
            if self.find_turned < 0.05 and abs(e) > math.radians(10):
                self.find_last_th = th
                return 0.0, math.copysign(0.7 * t, e), False
            return 0.0, 0.7 * t, False

        # drive along a planned path to the waypoint
        if self.nav.goal is None:
            self.nav.set_goal(ox, oy, FIND_NEAR_M - 0.15)
        v, w = self._nav_step(s, t, now)
        if self.nav.result in ("no route", "blocked", "lost"):
            self._give_up_target({"no route": "No route to the waypoint on the map - exploring instead",
                                  "blocked": "The way to the waypoint stays blocked - exploring instead",
                                  "lost": "Position lost - exploring instead"}[self.nav.result])
            return 0.0, 0.0, False
        return v, w, False

    def _patrol(self, s, t, now):
        """Visit the viewpoints one by one and turn round at each, so the camera sees the whole map."""
        n = len(self.patrol)
        if self.patrol_i >= n:
            self.mode = "manual"
            self.msg = "Searched the whole map (%d spots) - the object was not found." % n
            self.nav.reset()
            self.patrol = None
            return 0.0, 0.0
        th = self.pose[2]
        if self.patrol_turn is not None:                       # looking around at this spot
            turned, last = self.patrol_turn
            turned += abs(wrap(th - last))
            if turned > 2 * math.pi:
                self.patrol_i, self.patrol_turn = self.patrol_i + 1, None
                return 0.0, 0.0
            self.patrol_turn = (turned, th)
            return 0.0, t
        px, py = self.patrol[self.patrol_i]
        if self.nav.goal is None:
            self.nav.set_goal(px, py, 0.3)
            self.msg = "Map complete, object not seen yet - checking spot %d/%d" % (self.patrol_i + 1, n)
        v, w = self._nav_step(s, t, now)
        if self.nav.result == "arrived":
            self.nav.reset()
            self.patrol_turn = (0.0, th)
        elif self.nav.result in ("no route", "blocked", "lost"):
            self.nav.reset()
            self.patrol_i += 1
        return v, w

    def _give_up_target(self, text):
        if self.find_target is not None and self.find_target < len(self.objects):
            self.find_visited.add(id(self.objects[self.find_target]))
        self.find_target, self.find_phase = None, "search"
        self.nav.reset()
        self.msg = text

    def _detect_text(self, d):
        if not d or not d.get("found"):
            return ""
        off = d.get("offset")
        if off is None:
            return "Target colour in view"
        side = "straight ahead" if abs(off) < 0.15 else ("to the right" if off > 0 else "to the left")
        return "Target colour in view, %s (offset %+.2f)" % (side, off)

    def state(self):
        now = time.time()
        with self.lock:
            home_dist, mx, my = None, None, None
            if self.pose is not None and self.crumbs:
                x, y = self.pose[0], self.pose[1]
                mx, my = round(x, 2), round(y, 2)
                home_dist = round(math.hypot(self.crumbs[0][0] - x, self.crumbs[0][1] - y), 2)
            pose = list(self.pose) if (self.pose is not None and self.pose_src == "map"
                                       and now - self.pose_t < 1.5) else None
            detect = self.detect if now - self.detect_t < 2.0 else None
            msg = self.msg or self._detect_text(detect)
            home = None
            if self.crumbs and self.pose_src == "map":
                home = [round(self.crumbs[0][0], 3), round(self.crumbs[0][1], 3)]
            att = None
            if self.attitude is not None and now - self.attitude_t < 2.0:
                att = {"roll": self.attitude[0], "pitch": self.attitude[1]}
            return {
                "goal": list(self.goal) if self.goal else (list(self.nav.goal) if self.nav.goal else None),
                "home": home,
                "path": [[round(p[0], 3), round(p[1], 3)] for p in (self.nav.path or [])],
                "objects": [[round(o[0], 3), round(o[1], 3)] for o in self.confirmed_objects()],
                "attitude": att, "detect": detect,
                "pose": pose, "lifted": self.lifted,
                "trail_map": [[round(cx, 3), round(cy, 3)] for cx, cy in self.crumbs],
                "map_meta": dict(self.map_meta),
                "mode": self.mode, "msg": msg, "pausing": now < self.pause_until, "home_dist": home_dist,
                "map_x": mx, "map_y": my, "pose_src": self.pose_src,
                "pts": self.points,
                "front": self.front,
                "low_front": self._low_front(now),
                "inside_turn_circle": [[round(px, 2), round(py, 2)] for px, py in self._inside_hitbox()],
                "lidar_ok": now - self.scan_t < 1.0,
                "scan_hz": round(self.scan_hz, 1),
                "odom_ok": now - self.odom_t < 1.0,
                "x": round(self.odom[0], 3), "y": round(self.odom[1], 3),
                "heading": round(math.degrees(self.odom[2]), 1),
                "volt": self.volt,
                "action": self.action if now - self.action_t < CMD_TIMEOUT_S else "stop",
                "blocked": self.blocked,
                "speed": self.speed,
                "map": dict(self.map_info),
            }


def grid_png(data, width, height):
    """OccupancyGrid -> palette PNG (row 0 = bottom of the map, as in the message). Needs numpy."""
    import struct
    import zlib

    import numpy as np
    g = np.asarray(data, dtype=np.int8).reshape(height, width)
    idx = np.zeros((height, width), dtype=np.uint8)            # 0 = unknown
    idx[(g >= 0) & (g < 25)] = 1                               # free
    idx[(g >= 25) & (g < 65)] = 3                              # uncertain
    idx[g >= 65] = 2                                           # wall
    raw = np.hstack([np.zeros((height, 1), np.uint8), idx]).tobytes()   # filter byte 0 per row

    def chunk(tag, body):
        return struct.pack(">I", len(body)) + tag + body + struct.pack(">I", zlib.crc32(tag + body) & 0xffffffff)
    # dark theme: unknown = transparent (page background), free = dark grey, wall = green, uncertain = dim green
    palette = bytes([0, 0, 0, 24, 29, 38, 60, 255, 120, 34, 110, 62])
    alpha = bytes([0, 255, 255, 255])
    return (b"\x89PNG\r\n\x1a\n" + chunk(b"IHDR", struct.pack(">IIBBBBB", width, height, 8, 3, 0, 0, 0))
            + chunk(b"PLTE", palette) + chunk(b"tRNS", alpha) + chunk(b"IDAT", zlib.compress(raw, 6))
            + chunk(b"IEND", b""))


class MapManager:
    """Saving, recognising and loading maps. Talks to slam_toolbox through the `ros` object:
        ros.save_posegraph(base) / ros.save_image(base) / ros.load_posegraph(base, x, y, th) / ros.reset()
        ros.latest_map() -> (data, width, height, resolution, origin_x, origin_y) or None
        ros.map_pose() -> (x, y, heading) of the robot in the map frame, or None
        ros.min_travel -> minimum_travel_distance from slam.yaml
    Every action runs in its own thread, one at a time."""

    def __init__(self, ctl, maps_dir, ros, pr):
        self.ctl, self.dir, self.ros, self.pr = ctl, maps_dir, ros, pr
        self.busy = False
        self.busy_lock = threading.Lock()
        self.gen = None
        self.cache = {}
        os.makedirs(self.dir, exist_ok=True)
        self._refresh_list()

    # ---------- helpers
    def _set(self, **kw):
        with self.ctl.lock:
            changed = "status" in kw and kw["status"] != self.ctl.map_info.get("status")
            self.ctl.map_info.update(kw)
        if changed:                                    # map events into ros.log (frame changes are found by these)
            print("[maps] %s" % kw["status"], flush=True)

    def _names(self):
        try:
            files = os.listdir(self.dir)
        except OSError:
            return []
        return sorted(f[:-4] for f in files
                      if f.endswith(".npz") and f[:-4] + ".posegraph" in files)

    def _refresh_list(self):
        self._set(maps=self._names(), busy=self.busy)

    def _grid(self, name):
        path = os.path.join(self.dir, name + ".npz")
        mtime = os.path.getmtime(path)
        if name not in self.cache or self.cache[name][0] != mtime:
            self.cache[name] = (mtime, self.pr.load_npz(path))
        return self.cache[name][1]

    def _scan(self):
        with self.ctl.lock:
            pts = list(self.ctl.points)
            fresh = time.time() - self.ctl.scan_t < 1.0
        if not fresh:
            return [], []
        return self.pr.prepare_scan([(x / 1000.0, y / 1000.0) for x, y in pts])

    def _clear_trail(self):
        with self.ctl.lock:
            self.ctl.crumbs = []                       # the start point is set again from the new pose

    def _set_objects(self, objs):
        with self.ctl.lock:
            self.ctl.objects = [list(o) for o in objs]

    def _load_objects(self, name):
        """Object waypoints saved with the map (maps/<name>.objects.json)."""
        try:
            with open(os.path.join(self.dir, name + ".objects.json")) as f:
                data = json.load(f)
            return [[float(o[0]), float(o[1]), int(o[2]) if len(o) > 2 else 1] for o in data]
        except Exception:
            return []

    def _thread(self, fn, *args):
        with self.busy_lock:                           # two HTTP threads must not both start a map action
            if self.busy:
                return False
            self.busy = True
            with self.ctl.lock:
                self.gen = self.ctl.user_gen           # any user command after this cancels the driving steps
        self._set(busy=True)

        def run():
            try:
                fn(*args)
            except Exception as e:
                self._set(status="Map error: %s" % e)
            finally:
                self.busy = False
                self._refresh_list()
        threading.Thread(target=run, daemon=True).start()
        return True

    # ---------- requests from the web page
    def request(self, action, name):
        if action == "save":
            self._thread(self._save, name)
        elif action == "load":
            self._thread(self._load, name)
        elif action == "recognize":
            self._thread(self._recognize, None, True)
        elif action == "new":
            self._thread(self._new)

    def request_auto(self, mode="auto"):
        with self.ctl.lock:
            rec, cur = self.ctl.map_info["recognized"], self.ctl.map_info["current"]
        near_miss = getattr(self, "last_fail", None)

        def cancelled():                               # STOP, another mode, driving or a pick-up since we started
            with self.ctl.lock:
                return self.ctl.user_gen != self.gen or self.ctl.load_result == "aborted"

        if not rec and not cur and not self.busy and near_miss and (
                near_miss.get("ambiguous") or near_miss.get("score", 0) >= 0.65):
            def look_then(m):                          # the place looked familiar: turn round and try again
                r = self._recognize(None, True)
                if r and not cancelled():
                    self._load(r["name"], r)
                if not cancelled():
                    self.ctl.set_mode(m, self.gen)     # checked again under the lock: a STOP just now wins
            self._thread(look_then, mode)
            return
        if rec and not cur and not self.busy:
            def load_then_auto(name):
                self._load(name)
                if not cancelled():
                    self.ctl.set_mode(mode, self.gen)
            self._thread(load_then_auto, rec["name"])
        elif not self.busy:
            self.ctl.set_mode(mode)

    # ---------- where the robot was last on each map (so a restart in the same place is found at once)
    def _lastpose_path(self, name):
        return os.path.join(self.dir, name + ".lastpose.json")

    def _last_pose(self, name):
        try:
            with open(self._lastpose_path(name)) as f:
                d = json.load(f)
            return float(d["x"]), float(d["y"]), float(d["theta"])
        except Exception:
            return None

    def _remember_loop(self):
        last = None
        while True:
            time.sleep(5.0)
            with self.ctl.lock:
                name = self.ctl.map_info.get("current")
                pose = self.ctl.pose if (self.ctl.pose_src == "map" and time.time() - self.ctl.pose_t < 1.5) else None
                moving_mode = self.ctl.mode == "load"
            if not name or pose is None or moving_mode or self.busy:
                continue
            if last and last[0] == name and math.hypot(pose[0] - last[1], pose[1] - last[2]) < 0.1 \
                    and abs(wrap(pose[2] - last[3])) < math.radians(10):
                continue                                # not moved: do not wear the SD card
            try:
                tmp = self._lastpose_path(name) + ".tmp"
                with open(tmp, "w") as f:
                    json.dump({"x": round(pose[0], 3), "y": round(pose[1], 3), "theta": round(pose[2], 4),
                               "t": time.strftime("%Y-%m-%d %H:%M:%S")}, f)
                os.replace(tmp, self._lastpose_path(name))
                last = (name, pose[0], pose[1], pose[2])
            except OSError:
                pass

    def startup(self):
        threading.Thread(target=self._remember_loop, daemon=True).start()

        def run():
            t0 = time.time()
            while time.time() - t0 < 60:              # wait for the lidar
                with self.ctl.lock:
                    ok = time.time() - self.ctl.scan_t < 1.0 and len(self.ctl.points) > 50
                if ok:
                    break
                time.sleep(0.5)
            time.sleep(1.0)
            if not self._names():
                self._set(status="No saved maps yet - making a new map.")
                return
            self._thread(self._recognize)
        threading.Thread(target=run, daemon=True).start()

    # ---------- actions
    def _search(self, names, px, py, use_last):
        """(best recognised result or None, closest result). Checks last positions first, then everything."""
        best = None
        if use_last:
            for name in names:
                lp = self._last_pose(name)
                if lp is None:
                    continue
                try:
                    r = self.pr.localize_near(self._grid(name), px, py, *lp)
                except Exception:
                    continue
                if r["recognised"] and (best is None or r["score"] > best["score"]):
                    r["name"], r["how"] = name, "near its last position"
                    best = r
            if best:
                return best, best
        top = None
        for name in names:
            try:
                r = self.pr.localize(self._grid(name), px, py)
            except Exception:
                continue
            r["name"] = name
            if top is None or r["score"] > top["score"]:
                top = r
            if r["recognised"] and (best is None or r["score"] > best["score"]):
                best = r
        return best, top

    def _look_around(self):
        """Turn round on the spot, scanning at every stop. Returns (px, py, to_now) where px/py are all scans
        combined in the robot frame of the first stop, and to_now(x, y, th) moves a pose found for that first
        stop to where the robot is now. None if it did not work."""
        if self.ctl.start_look360(self.gen) is False:
            return None
        t0 = time.time()
        while time.time() - t0 < 70:
            with self.ctl.lock:
                done, mode = self.ctl.look_done, self.ctl.mode
            if done or mode != "look360":
                break
            time.sleep(0.1)
        with self.ctl.lock:
            frames = list(getattr(self.ctl, "look_frames", []))
            now_odom = self.ctl.odom
        if len(frames) < 3:
            return None
        x0, y0, t0_, _ = frames[0]
        c0, s0 = math.cos(-t0_), math.sin(-t0_)
        pts = []
        for ox, oy, oth, fpts in frames:
            dx, dy = ox - x0, oy - y0
            dx, dy = dx * c0 - dy * s0, dx * s0 + dy * c0          # odometry move, in the first stop's frame
            dth = wrap(oth - t0_)
            c, sn = math.cos(dth), math.sin(dth)
            for px, py in fpts:
                px, py = px / 1000.0, py / 1000.0
                pts.append((dx + px * c - py * sn, dy + px * sn + py * c))
        px, py = self.pr.prepare_scan(pts, max_points=3 * self.pr.MAX_POINTS)
        nx, ny = now_odom[0] - x0, now_odom[1] - y0
        nx, ny = nx * c0 - ny * s0, nx * s0 + ny * c0
        ndth = wrap(now_odom[2] - t0_)

        def to_now(x, y, th):
            c, sn = math.cos(th), math.sin(th)
            return x + nx * c - ny * sn, y + nx * sn + ny * c, wrap(th + ndth)
        return px, py, to_now

    def _recognize(self, only=None, turn=False):
        t_start = time.time()
        self._set(status="Recognising the place...")
        self.ctl.set_mode("manual")
        time.sleep(0.6)                                # stand still for a clean scan
        px, py = self._scan()
        if len(px) < 30:
            self._set(status="No lidar data - cannot recognise the place.", recognized=None)
            return None
        names = [only] if only else self._names()
        if not only:
            self._set(status="Searching the saved map%s..." % ("s" if len(names) > 1 else ""))
        best, top = self._search(names, px, py, use_last=True)
        how = best.get("how", "") if best else ""
        if not best and turn and not self.ctl.lifted:
            self._set(status="Not sure yet - driving a little to see the room from other spots (about 30 s)...")
            look = self._look_around()
            if look is not None:
                lpx, lpy, to_now = look
                self._set(status="Searching with the combined scans...")
                b2, t2 = self._search(names, lpx, lpy, use_last=False)
                if b2:
                    b2["x"], b2["y"], b2["theta"] = to_now(b2["x"], b2["y"], b2["theta"])
                    best, how = b2, "after looking around"
                elif t2 is not None and (top is None or t2["score"] > top["score"]):
                    top = t2
        took = time.time() - t_start
        self.last_fail = None if best else top
        if best:
            if not only:
                extra = ", " + how if how else ""
                self._set(recognized={"name": best["name"], "score": best["score"]},
                          status="Recognised place: %s (fit %d %%%s, %.1f s). Press AUTO or Load to continue this map."
                          % (best["name"], round(best["score"] * 100), extra, took))
            return best
        if top is None:
            text = "Place not recognised - making a new map."
        elif top["ambiguous"] and top["score"] >= self.pr.MATCH_THRESHOLD:
            text = ("Not sure where on '%s' the robot is (the room looks the same from several places)%s. "
                    "Making a new map." % (top["name"], "" if turn else " - press Recognise to look around"))
        else:
            text = "Place not recognised (closest: %s, fit %d %%) - making a new map." % (
                top["name"], round(top["score"] * 100))
        if not only:
            self._set(recognized=None, status=text + " (%.1f s)" % took)
        return None

    def _load(self, name, known=None):
        if name not in self._names():
            self._set(status="No saved map called '%s'." % name)
            return False
        r = known or self._recognize(only=name, turn=True)   # where exactly are we on that map right now?
        if not r:
            self._set(recognized=None, status="'%s' does not match this place - continuing with a new map." % name)
            return False
        with self.ctl.lock:
            front, rear = self.ctl.front, self.ctl.rear
        if front is None or front > LOAD_CLEAR_M:
            direction = 1
        elif rear is None or rear > LOAD_CLEAR_M:
            direction = -1
        else:
            self._set(status="No room for the 15 cm drive needed to load the map. Move the robot and try again.")
            return False
        # slam_toolbox uses the first scan taken after the robot has moved sqrt(0.8) * minimum_travel_distance,
        # so the start pose given to it is moved forward by that much.
        adv = math.sqrt(0.8) * self.ros.min_travel + 0.003
        x = r["x"] + direction * adv * math.cos(r["theta"])
        y = r["y"] + direction * adv * math.sin(r["theta"])
        self._set(status="Loading map '%s'..." % name)
        if not self.ros.load_posegraph(os.path.join(self.dir, name), x, y, r["theta"]):
            self._set(status="Loading failed: slam_toolbox did not answer.")
            return False
        time.sleep(0.8)
        self.ctl.start_load(direction, adv + 0.03, self.gen)
        t0 = time.time()
        while True:
            with self.ctl.lock:
                result = self.ctl.load_result
            if result is not None:
                break
            if time.time() - t0 > 15:
                self.ctl.set_mode("manual")
                result = "timeout"
                break
            time.sleep(0.05)
        if result != "done":
            self.ros.reset()
            self._clear_trail()
            self._set_objects([])
            self._set(current=None, recognized=None,
                      status="Loading interrupted (%s) - started a new map." % result)
            return False
        time.sleep(2.5)                                # let slam_toolbox lock on and publish the transform
        pose = self.ros.map_pose()
        px, py = self._scan()
        score = self.pr.check_pose(self._grid(name), pose[0], pose[1], pose[2], px, py) if pose else 0.0
        self._clear_trail()
        if score >= VERIFY_THRESHOLD:
            objs = self._load_objects(name)
            self._set_objects(objs)
            self._set(current=name, recognized=None,
                      status="Map '%s' loaded (fit %d %%, %d object waypoint%s). SLAM continues on the old map."
                      % (name, round(score * 100), len(objs), "" if len(objs) == 1 else "s"))
            return True
        self.ros.reset()
        self._set_objects([])
        self._set(current=None, recognized=None,
                  status="Map '%s' did not fit after loading (%d %%) - started a new map." % (name, round(score * 100)))
        return False

    def _save(self, name):
        name = re.sub(r"_+", "_", re.sub(r"[^A-Za-z0-9_-]", "_", name.strip())).strip("_")[:40]
        if not name:
            self._set(status="Give the map a name first.")
            return
        grid = self.ros.latest_map()
        if grid is None:
            self._set(status="No map from slam_toolbox yet - drive a little first.")
            return
        base = os.path.join(self.dir, name)
        self._set(status="Saving map '%s'..." % name)
        if not self.ros.save_posegraph(base):
            self._set(status="Saving failed: slam_toolbox did not save the pose graph.")
            return
        self.pr.save_npz(base + ".npz", *grid)
        with self.ctl.lock:
            objs = [[round(o[0], 3), round(o[1], 3), o[2]] for o in self.ctl.confirmed_objects()]
        with open(base + ".objects.json", "w") as f:
            json.dump(objs, f)
        self.cache.pop(name, None)
        image = self.ros.save_image(base)
        self._set(current=name, recognized=None,
                  status="Saved map '%s' (files maps/%s.*)%s" % (name, name, "" if image else ", picture file failed"))

    def _new(self):
        self.ctl.set_mode("manual")
        ok = self.ros.reset()
        self._clear_trail()
        self._set_objects([])
        self._set(current=None, recognized=None,
                  status="New map started." if ok else "Reset failed: slam_toolbox did not answer.")


def camera_get(path, timeout=1.0):
    """GET from camera_stream.py. Returns bytes or None."""
    try:
        with urllib.request.urlopen(CAMERA_URL + path, timeout=timeout) as r:
            return r.read()
    except Exception:
        return None


def detect_poller(ctl, stop):
    """Reads the colour detection of camera_stream.py 5 times a second (if it has one)."""
    while not stop.is_set():
        body = camera_get("/status.json", timeout=0.5)
        if body:
            try:
                ctl.set_detect(json.loads(body.decode()))
            except Exception:
                pass
        stop.wait(0.2 if body else 2.0)


class WebServer(ThreadingHTTPServer):
    """HTTP server for the API. A browser closing a kept-open connection is normal: not logged as an error."""
    daemon_threads = True

    def handle_error(self, request, client_address):
        if not isinstance(sys.exc_info()[1], (ConnectionResetError, BrokenPipeError, TimeoutError)):
            super().handle_error(request, client_address)


def make_handler(ctl, maps=None):
    class Handler(BaseHTTPRequestHandler):
        protocol_version = "HTTP/1.1"
        disable_nagle_algorithm = True     # headers and body go out at once: no 40 ms delayed-ACK stall

        def log_message(self, *args):
            pass

        def _send(self, body, ctype="application/json", code=200, cache=False):
            if isinstance(body, str):
                body = body.encode()
            self.send_response(code)
            self.send_header("Content-Type", ctype)
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "max-age=3600" if cache else "no-store")
            self.send_header("Access-Control-Allow-Origin", "*")     # the dashboard may be opened from elsewhere
            self.end_headers()
            self.wfile.write(body)

        def _json(self, obj, code=200):
            self._send(json.dumps(obj, separators=(",", ":")), code=code)

        def do_OPTIONS(self):
            self.send_response(204)
            self.send_header("Access-Control-Allow-Origin", "*")
            self.send_header("Access-Control-Allow-Methods", "GET, POST, OPTIONS")
            self.send_header("Access-Control-Allow-Headers", "Content-Type")
            self.send_header("Content-Length", "0")
            self.end_headers()

        def do_GET(self):
            path = self.path.split("?")[0]
            if path == "/api/state":
                self._json(ctl.state())
            elif path == "/api/map.png":
                with ctl.lock:
                    png = ctl.map_png
                if png:
                    self._send(png, "image/png")
                else:
                    self._send("{}", code=404)
            elif path == "/api/snapshot.jpg":
                jpg = camera_get("/snapshot.jpg", timeout=3.0)
                if jpg:
                    self._send(jpg, "image/jpeg")
                else:
                    self._json({"error": "camera not running"}, 503)
            elif path == "/api/detect":
                with ctl.lock:
                    d = ctl.detect
                self._json(d or {"found": False, "error": "no detection data"})
            else:
                self._send("{}", code=404)

        def do_POST(self):
            try:
                n = int(self.headers.get("Content-Length", "0"))
                if not 0 <= n <= 65536:                # the API only takes small JSON objects
                    raise ValueError("bad body size")
                data = json.loads(self.rfile.read(n) or b"{}")
            except Exception:
                data = {}
            if not isinstance(data, dict):
                data = {}
            path = self.path.split("?")[0]
            if path == "/api/cmd":
                ctl.user_interrupt()
                ctl.set_action(str(data.get("action", "stop")))
            elif path == "/api/mode":
                mode = str(data.get("mode", "manual"))
                ctl.user_interrupt()
                if maps is not None and mode in ("auto", "find"):
                    maps.request_auto(mode)       # loads a recognised map first (with its waypoints), then starts
                    ok = True
                else:
                    ok = ctl.set_mode(mode)
                    with ctl.lock:
                        reason = ctl.msg
                time.sleep(0.05)
                with ctl.lock:
                    msg, now_mode = ctl.msg, ctl.mode
                if not ok:
                    return self._json({"ok": False, "error": reason or "Not possible right now"})
                if mode in ("home", "manual") and now_mode != mode:
                    return self._json({"ok": False, "error": msg or "Not possible right now"})
                return self._json({"ok": True, "msg": msg or "Mode: %s" % now_mode})
            elif path == "/api/map":
                ctl.user_interrupt()
                if maps is None:
                    return self._json({"ok": False, "error": "Map saving is not available"})
                if maps.busy:
                    return self._json({"ok": False, "error": "Busy with an earlier map action"})
                maps.request(str(data.get("action", "")), str(data.get("name", "")))
                return self._json({"ok": True, "msg": "Started - see the status line"})
            elif path == "/api/speed":
                try:
                    ctl.set_speed(data.get("speed", DEFAULT_SPEED))
                except Exception:
                    pass
            elif path == "/api/goal":
                ctl.user_interrupt()
                if data.get("cancel"):
                    ctl.set_mode("manual")
                    return self._json({"ok": True, "msg": "Go-to cancelled"})
                try:
                    x, y = float(data["x"]), float(data["y"])
                    if not (math.isfinite(x) and math.isfinite(y)):
                        raise ValueError("not a finite number")
                except Exception:
                    return self._json({"error": "x and y needed"}, 400)
                err = ctl.set_goal(x, y)
                if err:
                    return self._json({"error": err}, 409)
                return self._json({"ok": True, "msg": "Driving to %.2f, %.2f m" % (x, y)})
            else:
                return self._json({"error": "unknown address"}, 404)
            self._json({"ok": True})

    return Handler


def main():
    import rclpy
    from geometry_msgs.msg import Pose2D, Twist, Vector3
    from nav_msgs.msg import OccupancyGrid, Odometry
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
    from sensor_msgs.msg import LaserScan, Range
    from std_msgs.msg import Bool, Float32, String
    from tf2_ros import Buffer, TransformListener
    try:
        from slam_toolbox.srv import DeserializePoseGraph, Reset, SaveMap, SerializePoseGraph
    except ImportError:
        DeserializePoseGraph = None
    try:
        import place_recognition
    except ImportError as e:                       # numpy missing: everything else still works
        place_recognition = None
        print("Map recognition disabled:", e)

    class WebNode(Node):
        def __init__(self):
            super().__init__("web_node")
            p = self.declare_parameter
            self.ctl = Controller(lidar_x=p("lidar_x", 0.0).value, lidar_y=p("lidar_y", 0.0).value,
                                  lidar_yaw_deg=p("lidar_yaw_deg", 0.0).value)
            self.port = p("port", PORT).value
            self.pub = self.create_publisher(Twist, "cmd_vel", 10)
            self.create_subscription(LaserScan, "scan", self.on_scan, qos_profile_sensor_data)
            self.create_subscription(Odometry, "odom", self.on_odom, 20)
            self.create_subscription(Float32, "battery_voltage", self.on_volt, 5)
            self.create_subscription(Bool, "lifted", lambda m: self.ctl.set_lifted(bool(m.data)), 5)
            self.create_subscription(Vector3, "attitude", lambda m: self.ctl.set_attitude(m.x, m.y), 5)
            for topic, key in (("range/ultrasonic", "us"), ("range/distance", "tof")):
                self.create_subscription(
                    Range, topic,
                    lambda m, k=key: self.ctl.set_low(k, None if not math.isfinite(m.range) else float(m.range)), 5)
            self.was_moving = False
            self.tf_buf = Buffer()
            self.tf_listener = TransformListener(self.tf_buf, self)
            self.create_timer(0.1, self.tick)

            self.map_msg = None
            latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                                 reliability=ReliabilityPolicy.RELIABLE)
            self.create_subscription(OccupancyGrid, "map", self.on_map, latched)
            if DeserializePoseGraph is not None:
                self.cl_ser = self.create_client(SerializePoseGraph, "slam_toolbox/serialize_map")
                self.cl_des = self.create_client(DeserializePoseGraph, "slam_toolbox/deserialize_map")
                self.cl_save = self.create_client(SaveMap, "slam_toolbox/save_map")
                self.cl_reset = self.create_client(Reset, "slam_toolbox/reset")
            self.min_travel = 0.15
            try:
                import yaml
                with open(os.path.join(os.path.dirname(os.path.abspath(__file__)), "slam.yaml")) as f:
                    cfg = yaml.safe_load(f)
                self.min_travel = float(cfg["slam_toolbox"]["ros__parameters"].get("minimum_travel_distance", 0.15))
            except Exception:
                pass

        # ----- the `ros` interface used by MapManager
        def _call(self, client, req, timeout=15.0):
            if not client.wait_for_service(timeout_sec=3.0):
                return None
            done = threading.Event()
            fut = client.call_async(req)
            fut.add_done_callback(lambda f: done.set())
            if not done.wait(timeout):
                return None
            return fut.result()

        def save_posegraph(self, base):
            req = SerializePoseGraph.Request()
            req.filename = base
            res = self._call(self.cl_ser, req)
            return res is not None and res.result == 0 and os.path.exists(base + ".posegraph")

        def save_image(self, base):
            req = SaveMap.Request()
            req.name = String(data=base)
            res = self._call(self.cl_save, req, timeout=20.0)
            return res is not None and res.result == 0

        def load_posegraph(self, base, x, y, th):
            req = DeserializePoseGraph.Request()
            req.filename = base
            req.match_type = 2                         # START_AT_GIVEN_POSE
            req.initial_pose = Pose2D(x=float(x), y=float(y), theta=float(th))
            return self._call(self.cl_des, req) is not None

        def reset(self):
            return self._call(self.cl_reset, Reset.Request()) is not None

        def latest_map(self):
            m = self.map_msg
            if m is None:
                return None
            i = m.info
            return (m.data, i.width, i.height, i.resolution, i.origin.position.x, i.origin.position.y)

        def map_pose(self):
            try:
                tr = self.tf_buf.lookup_transform("map", "base_link", rclpy.time.Time())
                q = tr.transform.rotation
                return (tr.transform.translation.x, tr.transform.translation.y, 2.0 * math.atan2(q.z, q.w))
            except Exception:
                return None

        def on_map(self, m):
            self.map_msg = m
            i = m.info
            try:
                png = grid_png(m.data, i.width, i.height)
            except Exception as e:
                self.get_logger().warn("map picture failed: %s" % e)
                return
            with self.ctl.lock:
                self.ctl.map_png = png
                self.ctl.grid = (m.data, i.width, i.height, i.resolution, i.origin.position.x, i.origin.position.y)
                self.ctl.map_meta = {"ver": self.ctl.map_meta.get("ver", 0) + 1, "width": i.width,
                                     "height": i.height, "res": i.resolution,
                                     "ox": i.origin.position.x, "oy": i.origin.position.y}

        def _log_map_jump(self):
            """map -> odom changes only when SLAM corrects the pose or the map frame changes (reset, load).
            Log every jump so a moved start point can be traced to its cause."""
            try:
                tr = self.tf_buf.lookup_transform("map", "odom", rclpy.time.Time())
            except Exception:
                return
            t, q = tr.transform.translation, tr.transform.rotation
            cur = (t.x, t.y, 2.0 * math.atan2(q.z, q.w))
            prev = getattr(self, "_m2o", None)
            self._m2o = cur
            if prev is None:
                return
            dth = math.degrees((cur[2] - prev[2] + math.pi) % (2 * math.pi) - math.pi)
            dist = math.hypot(cur[0] - prev[0], cur[1] - prev[1])
            if dist > 0.2 or abs(dth) > 5.0:
                with self.ctl.lock:
                    pose, start = self.ctl.pose, (self.ctl.crumbs[0] if self.ctl.crumbs else None)
                print("[pose] map->odom jumped %.2f m, %.1f deg (now x=%.2f y=%.2f th=%.1f deg); robot %s; start %s"
                      % (dist, dth, cur[0], cur[1], math.degrees(cur[2]),
                         "-" if pose is None else "%.2f,%.2f" % pose[:2],
                         "-" if start is None else "%.2f,%.2f" % start), flush=True)

        def read_pose(self):
            """Robot pose in the SLAM map (map -> base_link). Falls back to wheel odometry."""
            self._log_map_jump()
            try:
                tr = self.tf_buf.lookup_transform("map", "base_link", rclpy.time.Time())
                age = (self.get_clock().now() - rclpy.time.Time.from_msg(tr.header.stamp)).nanoseconds * 1e-9
                if age < 1.5:
                    q = tr.transform.rotation
                    self.ctl.update_pose(tr.transform.translation.x, tr.transform.translation.y,
                                         2.0 * math.atan2(q.z, q.w), "map")
                    return
            except Exception:
                pass
            with self.ctl.lock:
                odom, fresh = self.ctl.odom, time.time() - self.ctl.odom_t < 1.0
                had_map = self.ctl.pose_src == "map"
            if fresh and not had_map:                  # never mix frames once the map pose has been used
                self.ctl.update_pose(odom[0], odom[1], odom[2], "odom")

        def on_scan(self, m):
            self.ctl.on_scan(m.angle_min, m.angle_increment, m.ranges, m.range_min, m.range_max)

        def on_odom(self, m):
            q = m.pose.pose.orientation
            th = 2.0 * math.atan2(q.z, q.w)
            with self.ctl.lock:
                self.ctl.odom = (m.pose.pose.position.x, m.pose.pose.position.y, th)
                self.ctl.odom_t = time.time()
                self.ctl.odom_w = float(m.twist.twist.angular.z)

        def on_volt(self, m):
            with self.ctl.lock:
                self.ctl.volt = round(float(m.data), 2)

        def tick(self):
            try:
                self.read_pose()
                v, w = self.ctl.velocity()
            except Exception as e:                     # a bug must not kill the brain mid-mission: stop, manual
                self.get_logger().error("Control step failed: %r - stopping" % e)
                try:
                    self.ctl.set_mode("manual")
                except Exception:
                    pass
                v, w = 0.0, 0.0
            moving = (v != 0.0 or w != 0.0)
            if moving or self.was_moving:              # one zero message when stopping, then silence
                t = Twist()
                t.linear.x = float(v)
                t.angular.z = float(w)
                self.pub.publish(t)
            self.was_moving = moving

    rclpy.init()
    node = WebNode()
    maps = None
    if place_recognition is not None and DeserializePoseGraph is not None:
        maps_dir = os.path.join(os.path.dirname(os.path.abspath(__file__)), "maps")
        maps = MapManager(node.ctl, maps_dir, node, place_recognition)
        maps.startup()
    else:
        node.ctl.map_info["status"] = "Map saving and recognition are not available (see the log)."
    server = WebServer(("0.0.0.0", int(node.port)), make_handler(node.ctl, maps))
    threading.Thread(target=server.serve_forever, daemon=True).start()
    stop = threading.Event()
    threading.Thread(target=detect_poller, args=(node.ctl, stop), daemon=True).start()
    node.get_logger().info("Robot API on port %d (the dashboard is served by robot_hub.py)" % int(node.port))
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            node.pub.publish(Twist())
        except Exception:
            pass
        stop.set()
        server.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
