#!/usr/bin/env python3
"""
camera_stream.py - Raspberry Pi Camera Module 3 -> MJPEG stream + green object detection.

    http://ROBOT-IP:8080/stream.mjpg     live video, a box is drawn around the detected object
    http://ROBOT-IP:8080/snapshot.jpg    one picture
    http://ROBOT-IP:8080/mask.jpg        what the color filter sees (for tuning)
    http://ROBOT-IP:8080/status.json     {"found": true, "cx": 321, "cy": 190, "area": 5400, "area_frac": 0.006,
                                          "offset": 0.0, "w": 1280, "h": 720}

Settings (size, fps, colour, ...) come from settings.yaml (group "camera").
Needs:  sudo apt install -y python3-picamera2 python3-opencv python3-yaml
Run with /usr/bin/python3 (system Python, where picamera2 lives).
"""
import io
import json
import os
import re
import signal
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import cv2
import numpy as np

# ---------------- settings (from settings.yaml) ----------------
import settings

_C = settings.load()["camera"]
PORT = int(_C["port"])
SIZE = (int(_C["size"][0]), int(_C["size"][1]))
FPS = int(_C["fps"])
JPEG_QUALITY = int(_C["jpeg_quality"])
ROTATE_180 = bool(_C["rotate_180"])
AUTOFOCUS = bool(_C["autofocus"])
FULL_VIEW = bool(_C["full_view"])     # force the binned full-view sensor mode (otherwise 1280x720 gets a crop)
FULL_VIEW_SENSOR = (2304, 1296)       # IMX708 2x2 binned, whole sensor area, up to ~56 fps

# detection
HSV_LOWER = np.array(_C["hsv_low"])
HSV_UPPER = np.array(_C["hsv_high"])
HSV_LOWER2 = np.array(_C["hsv_low2"])
HSV_UPPER2 = np.array(_C["hsv_high2"])
TWO_RANGES = bool(HSV_UPPER2.any())   # all zeros in settings = not used
MIN_AREA_FRAC = float(_C["min_area_frac"])
CONFIRM_FRAMES = max(1, int(round(_C["confirm_s"] * FPS)))         # frames in a row before found/lost changes
DETECT_WIDTH = 320                    # colour detection runs on a picture this wide (16x fewer pixels at 1280)
TEACH_BOX = (float(_C["teach_box"][0]), float(_C["teach_box"][1]))
BACKPROJ_THRESHOLD = int(_C["backproj_threshold"])
MATCH_MIN = float(_C["match_min"])
MATCH_MIN_PX = int(_C["match_min_px"])
TARGET_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), "targets")
HIST_BINS = [30, 32]                  # hue, saturation (brightness left out: less sensitive to light)
HIST_RANGES = [0, 180, 0, 256]
JOIN_KERNEL = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (9, 9))
GREY_BINS = 60 * HIST_BINS[1] // 256  # saturation below ~60 = grey/white/black: same as walls, not searched for
KEY_BINS = [12, 4]                    # coarse colours for the check "does it have ALL the object's colours?"
KEY_SHARE = 0.05                      # a colour is one of the object's key colours if it covers 5 % of it
VIEWER_TIMEOUT_S = 1.0                # JPEGs are made only while someone has asked for one this recently
# ------------------------------------------


# ---------------- taught targets ----------------
def colour_hist(hsv_roi):
    """Hue-saturation histogram of a picture area, scaled to 0-255."""
    hist = cv2.calcHist([hsv_roi], [0, 1], None, HIST_BINS, HIST_RANGES)
    cv2.normalize(hist, hist, 0, 255, cv2.NORM_MINMAX)
    return hist


def key_colours(hsv_roi):
    """Share of each coarse colour among the clearly coloured pixels (grey, white and black left out)."""
    m = cv2.inRange(hsv_roi, (0, 60, 50), (179, 255, 255))
    hist = cv2.calcHist([hsv_roi], [0, 1], m, KEY_BINS, HIST_RANGES)
    total = float(hist.sum())
    return hist / total if total > 0 else hist


def colour_match(taught, cand):
    """0..1: how well the candidate has every key colour of the taught object (1 = all of them, enough of each).
    A hand of the same pink as a can has the pink but not the can's other colours -> low score.
    Neighbouring hues count too, so a small change of light does not matter."""
    score = 1.0
    n = KEY_BINS[0]
    for hi, si in np.argwhere(taught >= KEY_SHARE):
        near = sum(cand[(hi + d) % n, si] for d in (-1, 0, 1))
        score = min(score, near / taught[hi, si])
    return min(1.0, float(score))


def teach_rect(w, h):
    """(x, y, w, h) of the teaching box in the middle of a w x h picture."""
    bw, bh = int(w * TEACH_BOX[0]), int(h * TEACH_BOX[1])
    return (w - bw) // 2, (h - bh) // 2, bw, bh


def small_hsv(frame):
    """(small HSV copy of the picture, scale): detection and teaching both look at the same small picture."""
    h, w = frame.shape[:2]
    scale = w / float(DETECT_WIDTH)
    small = cv2.resize(frame, (DETECT_WIDTH, max(1, int(round(h / scale)))), interpolation=cv2.INTER_AREA)
    return cv2.cvtColor(small, cv2.COLOR_BGR2HSV), scale


def teach_target(frame):
    """(search histogram, key colours) of whatever fills the teaching box."""
    hsv, _ = small_hsv(frame)
    x, y, bw, bh = teach_rect(hsv.shape[1], hsv.shape[0])
    roi = hsv[y:y + bh, x:x + bw]
    return colour_hist(roi), key_colours(roi)


def clean_name(name):
    """Safe file name: letters, digits and _ only (no way out of the targets folder)."""
    return re.sub(r"[^A-Za-z0-9_]", "_", str(name or "").strip())[:40]


class Targets:
    """Taught objects (targets/<name>.json) and which one is searched for. Shared by the threads."""

    def __init__(self, folder=TARGET_DIR):
        self.folder = folder
        self.lock = threading.Lock()
        self.hists = {}
        self.active_name = None
        self.teach_mode = False
        self.teach_request = None
        self.last_taught = None      # name stored by the last teach, None if it failed
        os.makedirs(folder, exist_ok=True)
        for fn in sorted(os.listdir(folder)):
            if fn.endswith(".json"):
                try:
                    with open(os.path.join(folder, fn)) as f:
                        d = json.load(f)
                    self.hists[d["name"]] = (np.array(d["hist"], np.float32).reshape(HIST_BINS),
                                             np.array(d["keys"], np.float32).reshape(KEY_BINS))
                except (OSError, ValueError, KeyError) as e:
                    print("[camera] Skipping target %s: %s" % (fn, e))
        try:
            with open(os.path.join(folder, "active.txt")) as f:
                name = f.read().strip()
            self.active_name = name if name in self.hists else None
        except OSError:
            pass

    def add(self, name, target):
        hist, keys = target
        with self.lock:
            self.hists[name] = target
            with open(os.path.join(self.folder, name + ".json"), "w") as f:
                json.dump({"name": name, "hist": hist.flatten().round(2).tolist(),
                           "keys": keys.flatten().round(4).tolist()}, f)
        if int((keys >= KEY_SHARE).sum()) < 2:
            print("[camera] Note: %r has only one clear colour - anything of that colour will match" % name)
        self.select(name)

    def select(self, name):
        with self.lock:
            self.active_name = name if name in self.hists else None
            with open(os.path.join(self.folder, "active.txt"), "w") as f:
                f.write(self.active_name or "")

    def delete(self, name):
        with self.lock:
            if name in self.hists:
                del self.hists[name]
                try:
                    os.remove(os.path.join(self.folder, name + ".json"))
                except OSError:
                    pass
            gone = self.active_name not in self.hists
        if gone:
            self.select(None)

    def active(self):
        """(histogram, key colours) of the target searched for, or None (= use the HSV range from settings)."""
        with self.lock:
            return self.hists.get(self.active_name)

    def info(self):
        with self.lock:
            return {"targets": sorted(self.hists), "active": self.active_name, "teach_mode": self.teach_mode}


class FrameBuffer(io.BufferedIOBase):
    """Holds the latest JPEG; web clients wait for the next one.
    JPEG encoding is the most expensive step, so frames are encoded only while somebody is watching."""

    def __init__(self):
        self.frame = None
        self.count = 0
        self.cond = threading.Condition()
        self.wanted_t = 0.0

    def want(self):
        """A client wants pictures (called by the stream / snapshot handlers)."""
        self.wanted_t = time.monotonic()

    def wanted(self):
        return time.monotonic() - self.wanted_t < VIEWER_TIMEOUT_S

    def write(self, buf):
        with self.cond:
            self.frame = bytes(buf)
            self.count += 1
            self.cond.notify_all()
        return len(buf)

    def wait(self, last_count, timeout=2.0):
        with self.cond:
            if self.count == last_count:
                self.cond.wait(timeout)
            return self.frame, self.count


class State:
    """Latest detection result, shared with the web handler."""

    def __init__(self):
        self.lock = threading.Lock()
        self.data = {"found": False, "cx": None, "cy": None, "area": 0, "area_frac": 0.0, "offset": None,
                     "w": SIZE[0], "h": SIZE[1]}
        self.t = 0.0                 # when the detection thread last wrote a result

    def set(self, **kw):
        with self.lock:
            self.data.update(kw)
            self.t = time.time()

    def get(self):
        """Latest result plus age_s: if the detection thread has stopped, the age keeps growing."""
        with self.lock:
            d = dict(self.data)
            d["age_s"] = round(time.time() - self.t, 2) if self.t else None
            return d


def start_camera():
    from picamera2 import Picamera2

    cams = Picamera2.global_camera_info()
    if not cams:
        raise RuntimeError("no camera found - check the ribbon cable (Pi 5 needs the narrow 22-pin end) "
                           "and run: rpicam-hello --list-cameras")
    print("[camera] Found:", cams[0].get("Model", cams[0]))

    cam = Picamera2()
    kwargs = {"main": {"size": SIZE, "format": "RGB888"},   # RGB888 = BGR byte order, what OpenCV wants
              "controls": {"FrameDurationLimits": (int(1e6 / FPS), int(1e6 / FPS))}}
    if ROTATE_180:
        from libcamera import Transform
        kwargs["transform"] = Transform(hflip=1, vflip=1)
    config = None
    if FULL_VIEW:
        try:
            config = cam.create_video_configuration(sensor={"output_size": FULL_VIEW_SENSOR, "bit_depth": 10},
                                                    **kwargs)
            cam.configure(config)
        except Exception as e:
            print("[camera] Full-view sensor mode not available (%s) - the camera picks the mode" % e)
            config = None
    if config is None:
        cam.configure(cam.create_video_configuration(**kwargs))
    try:
        print("[camera] Sensor mode:", cam.camera_configuration()["sensor"])
    except Exception:
        pass
    if AUTOFOCUS:
        try:
            from libcamera import controls
            cam.set_controls({"AfMode": controls.AfModeEnum.Continuous})
        except Exception as e:
            print("[camera] Autofocus not set:", e)
    cam.start()
    return cam


def find_object(frame, kernel, target=None, rejects=None):
    """Biggest blob of the object: (x, y, w, h, area) in full-size pixels, or None.
    target = taught (histogram, key colours), or None to use the HSV range from settings.
    rejects (a list) collects (x, y, w, h, score) of candidates the colour check turned down.
    Works on a small copy of the picture: same result for a robot-sized object, a fraction of the work."""
    h, w = frame.shape[:2]
    hsv, scale = small_hsv(frame)
    if target is None:
        mask = cv2.inRange(hsv, HSV_LOWER, HSV_UPPER)
        if TWO_RANGES:
            mask = cv2.bitwise_or(mask, cv2.inRange(hsv, HSV_LOWER2, HSV_UPPER2))
    else:
        search = target[0].copy()
        search[:, :GREY_BINS] = 0                  # find the object by its real colours only
        back = cv2.calcBackProject([hsv], [0, 1], search, HIST_RANGES, 1)
        back = cv2.GaussianBlur(back, (5, 5), 0)
        _, mask = cv2.threshold(back, BACKPROJ_THRESHOLD, 255, cv2.THRESH_BINARY)
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, JOIN_KERNEL)   # text and logos split the object: join it
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    min_area = MIN_AREA_FRAC * w * h
    best = None
    for c in sorted(contours, key=cv2.contourArea, reverse=True):
        area = cv2.contourArea(c) * scale * scale
        if area <= min_area:
            break                                   # sorted: the rest are smaller still
        x, y, bw, bh = cv2.boundingRect(c)
        if target is not None and bw * bh >= MATCH_MIN_PX:
            d = colour_match(target[1], key_colours(hsv[y:y + bh, x:x + bw]))
            if d < MATCH_MIN:
                if rejects is not None:
                    rejects.append((int(x * scale), int(y * scale), int(bw * scale), int(bh * scale), round(d, 2)))
                continue
        best = (int(x * scale), int(y * scale), int(bw * scale), int(bh * scale), area)
        break
    return best, mask


def detect_loop(cam, out, mask_out, state, targets, stop):
    kernel = np.ones((3, 3), np.uint8)
    enc = [cv2.IMWRITE_JPEG_QUALITY, JPEG_QUALITY]
    found = False
    streak = 0

    while not stop.is_set():
        try:
            found, streak = detect_once(cam, out, mask_out, state, targets, kernel, enc, found, streak)
        except Exception as e:                       # keep detecting; web_node sees the age of the last result
            print("[detect] Error, carrying on: %r" % e, flush=True)
            time.sleep(0.2)


def detect_once(cam, out, mask_out, state, targets, kernel, enc, found, streak):
    """One camera frame: detect, debounce, publish, draw. Returns the new (found, streak)."""
    frame = cam.capture_array("main")          # blocks until the next frame
    h, w = frame.shape[:2]
    if targets.teach_request:
        teach_now(frame, targets)
    rejects = []
    blob, mask = find_object(frame, kernel, targets.active(), rejects)
    detected = blob is not None

    # debounce: only flip state after CONFIRM_FRAMES consistent frames
    if detected == found:
        streak = 0
    else:
        streak += 1
        if streak >= CONFIRM_FRAMES:
            found = detected
            streak = 0
            print("[detect] Object FOUND" if found else "[detect] Object lost", flush=True)

    show = out.wanted()
    if found and detected:
        x, y, bw, bh, area = blob
        cx, cy = x + bw // 2, y + bh // 2
        offset = round((cx - w / 2) / (w / 2), 2)      # -1 = far left, +1 = far right
        if show:
            cv2.rectangle(frame, (x, y), (x + bw, y + bh), (0, 255, 0), 2)
            cv2.circle(frame, (cx, cy), 5, (0, 0, 255), -1)
        state.set(found=True, cx=cx, cy=cy, area=int(area), area_frac=round(area / float(w * h), 4),
                  offset=offset, w=w, h=h)
    else:
        state.set(found=found, cx=None, cy=None, area=0, area_frac=0.0, offset=None, w=w, h=h)

    if show:
        for rx, ry, rw, rh, d in rejects:                       # turned down by the colour check
            cv2.rectangle(frame, (rx, ry), (rx + rw, ry + rh), (0, 0, 255), 2)
            cv2.putText(frame, "%.2f" % d, (rx, max(15, ry - 5)), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 255), 2)
        if targets.teach_mode:
            tx, ty, tw, th = teach_rect(w, h)
            cv2.rectangle(frame, (tx, ty), (tx + tw, ty + th), (255, 255, 0), 3)
            cv2.putText(frame, "fill the box with the object", (tx - 60, ty - 12),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.8, (255, 255, 0), 2)
        ok, jpg = cv2.imencode(".jpg", frame, enc)
        if ok:
            out.write(jpg.tobytes())
    if mask_out.wanted():
        ok, mjpg = cv2.imencode(".jpg", mask, enc)
        if ok:
            mask_out.write(mjpg.tobytes())
    return found, streak


def teach_now(frame, targets):
    """Store the colours inside the teaching box as target targets.teach_request (detection thread only)."""
    with targets.lock:
        name = targets.teach_request
    if not name:                                   # cancelled just now
        return
    try:
        targets.add(name, teach_target(frame))
        ok = True
        print("[camera] Taught target %r" % name, flush=True)
    except Exception as e:
        ok = False
        print("[camera] Teaching %r failed: %r" % (name, e), flush=True)
    with targets.lock:
        if targets.teach_request == name:         # a newer save may have come in meanwhile: leave that one
            targets.teach_request = None
            targets.teach_mode = False
            targets.last_taught = name if ok else None


def make_handler(out, mask_out, state, targets):
    class Handler(BaseHTTPRequestHandler):
        disable_nagle_algorithm = True     # send each picture at once

        def log_message(self, *args):
            pass

        def _headers(self, ctype, length=None):
            self.send_response(200)
            self.send_header("Content-Type", ctype)
            self.send_header("Cache-Control", "no-store")
            self.send_header("Access-Control-Allow-Origin", "*")
            self.send_header("Access-Control-Allow-Methods", "GET, POST, OPTIONS")
            self.send_header("Access-Control-Allow-Headers", "Content-Type")
            if length is not None:
                self.send_header("Content-Length", str(length))
            self.end_headers()

        def _stream(self, buf):
            self._headers("multipart/x-mixed-replace; boundary=frame")
            count = -1
            try:
                while True:
                    buf.want()
                    frame, count = buf.wait(count)
                    if frame is None:
                        continue
                    self.wfile.write(b"--frame\r\nContent-Type: image/jpeg\r\nContent-Length: "
                                     + str(len(frame)).encode() + b"\r\n\r\n" + frame + b"\r\n")
            except (BrokenPipeError, ConnectionResetError):
                pass

        def _snapshot(self, buf):
            buf.want()
            frame, _ = buf.wait(buf.count)                 # the next fresh picture (or the last one)
            if frame is None:
                self.send_error(503, "no picture yet")
                return
            self._headers("image/jpeg", len(frame))
            self.wfile.write(frame)

        def do_GET(self):
            path = self.path.split("?")[0]
            if path == "/stream.mjpg":
                self._stream(out)
            elif path == "/snapshot.jpg":
                self._snapshot(out)
            elif path == "/mask.jpg":
                self._snapshot(mask_out)
            elif path == "/status.json":
                self._json(state.get())
            elif path == "/targets":
                self._json(targets.info())
            else:
                self.send_error(404)

        def _json(self, obj):
            body = json.dumps(obj).encode()
            self._headers("application/json", len(body))
            self.wfile.write(body)

        def do_OPTIONS(self):                       # browser asks before a JSON POST from the dashboard
            self._headers("text/plain", 0)

        def do_POST(self):
            path = self.path.split("?")[0]
            try:
                n = int(self.headers.get("Content-Length") or 0)
                if not 0 <= n <= 4096:
                    raise ValueError("body too large")
                body = json.loads(self.rfile.read(n) or b"{}") if n else {}
                if not isinstance(body, dict):
                    raise ValueError("JSON object expected")
            except ValueError:
                self.send_error(400, "bad JSON")
                return
            name = clean_name(body.get("name"))
            extra = {}
            if path == "/teach/start":
                with targets.lock:
                    targets.teach_mode = True
            elif path == "/teach/cancel":
                with targets.lock:
                    targets.teach_mode = False
                    targets.teach_request = None
            elif path == "/teach/save":
                if not name:
                    self.send_error(400, "name missing")
                    return
                with targets.lock:
                    targets.teach_mode = True
                    targets.last_taught = None
                    targets.teach_request = name       # the detection thread stores it on the next picture
                done = False
                for _ in range(40):                    # up to 2 s
                    with targets.lock:
                        done = targets.teach_request != name
                    if done:
                        break
                    time.sleep(0.05)
                with targets.lock:
                    taught = targets.last_taught if done else None
                    if not done:
                        targets.teach_request = None   # no picture came: do not save it later by surprise
                extra = {"taught": taught}             # the saved name, or None = nothing was saved
            elif path == "/target/select":
                targets.select(name or None)
            elif path == "/target/delete":
                targets.delete(name)
            else:
                self.send_error(404)
                return
            self._json(dict(targets.info(), **extra))

    return Handler


def main():
    out = FrameBuffer()
    mask_out = FrameBuffer()
    state = State()
    targets = Targets()
    stop = threading.Event()

    try:
        cam = start_camera()
    except Exception as e:
        print("[camera] Camera not available:", e)
        print("[camera] Install: sudo apt install -y python3-picamera2 python3-opencv")
        print("[camera] Test:    rpicam-hello --list-cameras")
        sys.exit(1)

    threading.Thread(target=detect_loop, args=(cam, out, mask_out, state, targets, stop), daemon=True).start()

    server = ThreadingHTTPServer(("0.0.0.0", PORT), make_handler(out, mask_out, state, targets))
    server.daemon_threads = True

    def on_term(*_):
        raise KeyboardInterrupt
    signal.signal(signal.SIGTERM, on_term)
    print("[camera] Streaming %dx%d @ %d fps on http://ROBOT-IP:%d/stream.mjpg" % (SIZE[0], SIZE[1], FPS, PORT))
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        stop.set()
        time.sleep(0.2)
        try:
            cam.stop()
        except Exception:
            pass
        server.server_close()
        print("[camera] Stopped.")


if __name__ == "__main__":
    main()
