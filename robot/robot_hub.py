#!/usr/bin/env python3
"""
robot_hub.py - always-on front door of the robot. Starts when the Pi starts (robot-hub.service).

    http://ROBOT-IP:5000        the ChromaScout dashboard, always reachable

- The dashboard's START / STOP button (under its left menu) starts and stops the robot
  (robot.sh: motor bridge, camera, lidar, SLAM, web node) through /hub/start and /hub/stop.
- While the robot runs, everything under /api/ is passed on to web_node.py (settings web.internal_port)
  over one kept-open connection per browser connection.
- While the robot is off, the dashboard still opens. In Maps, "Load" shows a saved map (with its object
  waypoints) without starting anything. Driving, saving etc. answer "the robot is stopped".

Extra addresses:  GET /hub/status   POST /hub/start   POST /hub/stop   GET /hub/log  (robot.sh output)
Text answers (page, scripts, state JSON) are gzip-compressed for the browser: less Wi-Fi traffic.

Run by hand:  /usr/bin/python3 robot_hub.py        Install as a service:  bash install_hub.sh
Needs: python3-yaml, python3-numpy (both normally there on Raspberry Pi OS). No ROS.
"""
import gzip
import http.client
import json
import os
import signal
import subprocess
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

import settings  # noqa: E402

S = settings.load()
PORT = int(S["web"]["port"])
INTERNAL_PORT = int(S["web"]["internal_port"])
MAPS_DIR = os.path.join(HERE, "maps")
LOG_DIR = os.path.join(HERE, "logs")
ROBOT_LOG = os.path.join(LOG_DIR, "hub-robot.log")
START_TIMEOUT_S = 120          # robot.sh + container should answer within this

# web_node.py gives the map picture and the shape of the state; importing it does not start ROS.
import web_node as wn  # noqa: E402

# ------------------------------------------------------------------ the dashboard's files (dashboard/)
DASH_DIR = os.path.join(HERE, "dashboard")
STATIC_TYPES = {".html": "text/html; charset=utf-8", ".js": "text/javascript; charset=utf-8",
                ".css": "text/css; charset=utf-8", ".svg": "image/svg+xml", ".ico": "image/x-icon",
                ".png": "image/png", ".jpg": "image/jpeg", ".webp": "image/webp", ".txt": "text/plain",
                ".json": "application/json", ".woff2": "font/woff2", ".woff": "font/woff"}
COMPRESSIBLE = ("text/", "application/json", "image/svg+xml", "image/x-icon")
GZIP_MIN_BYTES = 1024


def compressible(ctype):
    return ctype.startswith(COMPRESSIBLE)


class StaticFiles:
    """Files of dashboard/ (never outside it), kept in memory with a gzip copy. A rebuilt file is
    noticed by its modification time."""

    def __init__(self, root):
        self.root = os.path.realpath(root)
        self.lock = threading.Lock()
        self.cache = {}              # full path -> (mtime, body, gzip body or None, content type)

    def get(self, path):
        """(body, gzip body or None, content type), or None if there is no such file."""
        full = os.path.realpath(os.path.join(self.root, path.lstrip("/")))
        if not full.startswith(self.root + os.sep):
            return None
        try:
            mtime = os.path.getmtime(full)
        except OSError:
            return None
        with self.lock:
            hit = self.cache.get(full)
            if hit is not None and hit[0] == mtime:
                return hit[1:]
        with open(full, "rb") as f:
            body = f.read()
        ctype = STATIC_TYPES.get(os.path.splitext(full)[1].lower(), "application/octet-stream")
        zipped = gzip.compress(body, 9) if compressible(ctype) and len(body) >= GZIP_MIN_BYTES else None
        with self.lock:
            self.cache[full] = (mtime, body, zipped, ctype)
        return body, zipped, ctype


static = StaticFiles(DASH_DIR)


# ------------------------------------------------------------------ starting / stopping robot.sh
def web_alive():
    try:
        conn = http.client.HTTPConnection("127.0.0.1", INTERNAL_PORT, timeout=0.7)
        conn.request("GET", "/api/state")
        ok = conn.getresponse().status == 200
        conn.close()
        return ok
    except (OSError, http.client.HTTPException):
        return False


class Robot:
    def __init__(self):
        self.lock = threading.Lock()
        self.proc = None
        self.started_t = 0.0
        self.stopping = False
        self.error = ""
        self.web_ok = False
        threading.Thread(target=self._watch, daemon=True).start()

    def _watch(self):
        while True:
            ok = web_alive()
            with self.lock:
                self.web_ok = ok
                if self.proc is not None and self.proc.poll() is not None:     # robot.sh ended
                    code = self.proc.returncode
                    if not self.stopping and code not in (0, None):
                        self.error = "robot.sh stopped (code %s) - see /hub/log" % code
                    self.proc = None
                    self.stopping = False
                if self.proc is not None and not ok and not self.stopping and \
                        time.time() - self.started_t > START_TIMEOUT_S:
                    self.error = "the robot did not start in %d s - see /hub/log" % START_TIMEOUT_S
            time.sleep(1.0)

    def status(self):
        with self.lock:
            own = self.proc is not None
            if self.stopping:
                state = "stopping"
            elif self.web_ok:
                state = "running"
            elif own:
                state = "starting"
            else:
                state = "stopped"
            msg = {"running": "Robot running", "starting": "Starting lidar, SLAM and camera ...",
                   "stopping": "Stopping ...", "stopped": "Robot stopped"}[state]
            return {"state": state, "message": self.error or msg, "error": bool(self.error),
                    "started_by_hub": own, "uptime_s": int(time.time() - self.started_t) if own else 0}

    def start(self):
        with self.lock:
            if self.proc is not None or self.web_ok:
                return "already running"
            os.makedirs(LOG_DIR, exist_ok=True)
            log = open(ROBOT_LOG, "a")  # noqa: SIM115 - handed to robot.sh, closed below
            log.write("\n===== %s start from the dashboard\n" % time.strftime("%Y-%m-%d %H:%M:%S"))
            log.flush()
            self.proc = subprocess.Popen(["bash", os.path.join(HERE, "robot.sh")], cwd=HERE,
                                         stdin=subprocess.DEVNULL, stdout=log, stderr=subprocess.STDOUT,
                                         start_new_session=True)       # own process group: easy to stop all
            log.close()
            self.started_t = time.time()
            self.error = ""
            return None

    def stop(self, wait=False):
        with self.lock:
            proc = self.proc
            if proc is None and not self.web_ok:
                return "not running"
            self.stopping = True
        t = threading.Thread(target=self._stop, args=(proc,), daemon=True)
        t.start()
        if wait:
            t.join()
        return None

    def _stop(self, proc):
        if proc is not None:
            try:
                os.killpg(proc.pid, signal.SIGTERM)       # robot.sh stops the container, motors, camera, logs
                proc.wait(timeout=40)
            except subprocess.TimeoutExpired:
                os.killpg(proc.pid, signal.SIGKILL)
                subprocess.run(["docker", "stop", "-t", "5", "slam"], capture_output=True)
            except ProcessLookupError:
                pass
        else:                                            # started by hand over SSH: stop its parts
            subprocess.run(["docker", "stop", "-t", "5", "slam"], capture_output=True)
            for name in ("gopigo_udp.py", "camera_stream.py", "health_log.py"):
                subprocess.run(["pkill", "-TERM", "-f", name], capture_output=True)
        alive = True
        for _ in range(30):
            alive = web_alive()
            if not alive:
                break
            time.sleep(1.0)
        with self.lock:
            self.web_ok = alive              # do not show "running" from an old check
            self.stopping = False


# ------------------------------------------------------------------ saved maps while the robot is off
class OfflineView:
    """Pretends to be web_node with the robot switched off: shows a saved map, nothing else."""

    def __init__(self):
        self.ctl = wn.Controller()
        self.ctl.mode = "offline"
        self.ver = 0
        self.lock = threading.Lock()

    def names(self):
        try:
            files = os.listdir(MAPS_DIR)
        except OSError:
            return []
        return sorted(f[:-4] for f in files if f.endswith(".npz") and f[:-4] + ".posegraph" in files)

    def show(self, name):
        import numpy as np
        if name not in self.names():                    # also keeps the name inside maps/
            return "No saved map called '%s'" % name
        path = os.path.join(MAPS_DIR, name + ".npz")
        d = np.load(path)
        w, h = int(d["width"]), int(d["height"])
        png = wn.grid_png(d["data"], w, h)
        objs = []
        try:
            with open(os.path.join(MAPS_DIR, name + ".objects.json")) as f:
                saved = json.load(f)
            for o in saved:
                n = int(o[2]) if len(o) > 2 else wn.OBJECT_MIN_SIGHTINGS
                objs.append([float(o[0]), float(o[1]), n])
        except Exception:
            pass
        with self.lock:
            self.ver += 1
            with self.ctl.lock:
                self.ctl.map_png = png
                self.ctl.map_meta = {"ver": 100000 + self.ver, "width": w, "height": h,
                                     "res": float(d["resolution"]), "ox": float(d["origin_x"]),
                                     "oy": float(d["origin_y"])}
                self.ctl.objects = objs
                self.ctl.map_info.update(current=name)
        return None

    def state(self):
        with self.ctl.lock:
            names = self.names()
            self.ctl.map_info.update(maps=names, busy=False, recognized=None,
                                     status="Robot stopped. Saved maps: %s. Type a name and press Load to view it; "
                                            "START (left, under the menu) starts the robot."
                                            % (", ".join(names) if names else "none"))
            cur = self.ctl.map_info.get("current")
            self.ctl.msg = ("Robot stopped - showing saved map '%s'" % cur) if cur else \
                "Robot stopped - press START (left, under the menu)"
        st = self.ctl.state()
        st["mode"] = "offline"
        st["lidar_ok"] = st["odom_ok"] = False
        return st

    def map_png(self):
        with self.ctl.lock:
            return self.ctl.map_png


robot = Robot()
offline = OfflineView()


# ------------------------------------------------------------------ web server
_conn = threading.local()        # one kept-open connection to web_node per browser connection (thread)


def proxy(method, path, body, timeout):
    """Pass the request on to web_node. Returns (status, content_type, body) or None if it is not there."""
    headers = {"Content-Type": "application/json"} if method == "POST" else {}
    for attempt in (0, 1):                       # a kept-open connection may have been closed: retry once
        conn = getattr(_conn, "c", None)
        if conn is None:
            conn = _conn.c = http.client.HTTPConnection("127.0.0.1", INTERNAL_PORT, timeout=timeout)
        conn.timeout = timeout
        try:
            if conn.sock is not None:
                conn.sock.settimeout(timeout)
            conn.request(method, path, body=body if method == "POST" else None, headers=headers)
            r = conn.getresponse()
            data = r.read()
            if r.will_close:
                conn.close()
                _conn.c = None
            return r.status, r.getheader("Content-Type", "application/octet-stream"), data
        except (OSError, http.client.HTTPException):
            conn.close()
            _conn.c = None
            if attempt:
                return None
    return None


class Handler(BaseHTTPRequestHandler):
    protocol_version = "HTTP/1.1"
    disable_nagle_algorithm = True     # headers and body go out at once: no 40 ms delayed-ACK stall

    def log_message(self, *args):
        pass

    def _gzip_ok(self):
        return "gzip" in self.headers.get("Accept-Encoding", "")

    def _send(self, code, ctype, body, cache="no-store", zipped=None):
        if isinstance(body, str):
            body = body.encode()
        if zipped is None and len(body) >= GZIP_MIN_BYTES and compressible(ctype) and self._gzip_ok():
            zipped = gzip.compress(body, 5)
        use_zip = zipped is not None and self._gzip_ok()
        out = zipped if use_zip else body
        self.send_response(code)
        self.send_header("Content-Type", ctype)
        self.send_header("Content-Length", str(len(out)))
        self.send_header("Cache-Control", cache)
        self.send_header("Access-Control-Allow-Origin", "*")
        if use_zip:
            self.send_header("Content-Encoding", "gzip")
        if compressible(ctype):
            self.send_header("Vary", "Accept-Encoding")
        self.end_headers()
        self.wfile.write(out)

    def _json(self, obj, code=200):
        self._send(code, "application/json", json.dumps(obj, separators=(",", ":")))

    def do_OPTIONS(self):
        self.send_response(204)
        self.send_header("Access-Control-Allow-Origin", "*")
        self.send_header("Access-Control-Allow-Methods", "GET, POST, OPTIONS")
        self.send_header("Access-Control-Allow-Headers", "Content-Type")
        self.send_header("Content-Length", "0")
        self.end_headers()

    def do_GET(self):
        path = self.path.split("?")[0]
        if path == "/":
            path = "/index.html"
        if path == "/index.html" and static.get(path) is None:
            return self._send(200, "text/html; charset=utf-8",
                              "<p>Dashboard not built: run <code>npm run build</code> in dashboard/</p>")
        if path == "/hub/status":
            return self._json(robot.status())
        if path == "/hub/log":
            try:
                with open(ROBOT_LOG, "rb") as f:
                    f.seek(0, 2)
                    f.seek(max(0, f.tell() - 20000))
                    return self._send(200, "text/plain; charset=utf-8", f.read())
            except OSError:
                return self._send(200, "text/plain; charset=utf-8", "(no log yet)")
        if path.startswith("/api/"):
            res = proxy("GET", self.path, None, timeout=5.0)
            if res is not None:
                return self._send(*res)
            if path == "/api/state":
                return self._json(offline.state())
            if path == "/api/map.png":
                png = offline.map_png()
                return self._send(200, "image/png", png) if png else self._send(404, "application/json", "{}")
            return self._json({"error": "The robot is stopped - press START"}, 503)
        f = static.get(path)
        if f is not None:
            body, zipped, ctype = f
            # file names under assets/ change with their content: cache them for good
            cache = "public, max-age=31536000, immutable" if path.startswith("/assets/") else "no-cache"
            return self._send(200, ctype, body, cache=cache, zipped=zipped)
        self._send(404, "application/json", "{}")

    def do_POST(self):
        path = self.path.split("?")[0]
        try:
            n = int(self.headers.get("Content-Length", "0"))
            if not 0 <= n <= 65536:                    # the API only takes small JSON objects
                raise ValueError("bad body size")
            raw = self.rfile.read(n) if n else b""
        except Exception:
            raw = b""
        if path == "/hub/start":
            err = robot.start()
            return self._json({"ok": err is None, "msg": err or "Starting the robot"})
        if path == "/hub/stop":
            err = robot.stop()
            return self._json({"ok": err is None, "msg": err or "Stopping the robot"})
        if path.startswith("/api/"):
            res = proxy("POST", self.path, raw, timeout=20.0 if path == "/api/map" else 5.0)
            if res is not None:
                return self._send(*res)
            if path == "/api/map":                       # robot off: Load = just show the saved map
                try:
                    data = json.loads(raw or b"{}")
                except Exception:
                    data = {}
                if not isinstance(data, dict):
                    data = {}
                if data.get("action") == "load":
                    err = offline.show(str(data.get("name", "")))
                    if err:
                        return self._json({"ok": False, "error": err})
                    return self._json({"ok": True, "msg": "Showing saved map '%s' (robot stopped)" % data["name"]})
                return self._json({"ok": False, "error": "Start the robot first (START, left under the menu)"})
            return self._json({"error": "The robot is stopped - press START (left, under the menu)"}, 409)
        self._json({"error": "unknown address"}, 404)


def main():
    server = wn.WebServer(("0.0.0.0", PORT), Handler)

    def on_term(*_):
        raise KeyboardInterrupt
    signal.signal(signal.SIGTERM, on_term)
    print("[hub] Dashboard on http://ROBOT-IP:%d  (robot web node on port %d)" % (PORT, INTERNAL_PORT), flush=True)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        if robot.status()["started_by_hub"]:
            print("[hub] Stopping the robot ...", flush=True)
            robot.stop(wait=True)
        server.server_close()
        print("[hub] Stopped.", flush=True)


if __name__ == "__main__":
    main()
