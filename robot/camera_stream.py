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
MIN_AREA_FRAC = float(_C["min_area_frac"])
CONFIRM_FRAMES = max(1, int(round(_C["confirm_s"] * FPS)))         # frames in a row before found/lost changes
DETECT_WIDTH = 320                    # colour detection runs on a picture this wide (16x fewer pixels at 1280)
VIEWER_TIMEOUT_S = 1.0                # JPEGs are made only while someone has asked for one this recently
# ------------------------------------------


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

    def set(self, **kw):
        with self.lock:
            self.data.update(kw)

    def get(self):
        with self.lock:
            return dict(self.data)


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


def find_object(frame, kernel):
    """Biggest blob of the object colour: (x, y, w, h, area) in full-size pixels, or None.
    Works on a small copy of the picture: same result for a robot-sized object, a fraction of the work."""
    h, w = frame.shape[:2]
    scale = w / float(DETECT_WIDTH)
    small = cv2.resize(frame, (DETECT_WIDTH, max(1, int(round(h / scale)))), interpolation=cv2.INTER_AREA)
    hsv = cv2.cvtColor(small, cv2.COLOR_BGR2HSV)
    mask = cv2.inRange(hsv, HSV_LOWER, HSV_UPPER)
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    if not contours:
        return None, mask
    best = max(contours, key=cv2.contourArea)
    area = cv2.contourArea(best) * scale * scale
    if area <= MIN_AREA_FRAC * w * h:
        return None, mask
    x, y, bw, bh = cv2.boundingRect(best)
    return (int(x * scale), int(y * scale), int(bw * scale), int(bh * scale), area), mask


def detect_loop(cam, out, mask_out, state, stop):
    kernel = np.ones((3, 3), np.uint8)
    enc = [cv2.IMWRITE_JPEG_QUALITY, JPEG_QUALITY]
    found = False
    streak = 0

    while not stop.is_set():
        frame = cam.capture_array("main")          # blocks until the next frame
        h, w = frame.shape[:2]
        blob, mask = find_object(frame, kernel)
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
            ok, jpg = cv2.imencode(".jpg", frame, enc)
            if ok:
                out.write(jpg.tobytes())
        if mask_out.wanted():
            ok, mjpg = cv2.imencode(".jpg", mask, enc)
            if ok:
                mask_out.write(mjpg.tobytes())


def make_handler(out, mask_out, state):
    class Handler(BaseHTTPRequestHandler):
        disable_nagle_algorithm = True     # send each picture at once

        def log_message(self, *args):
            pass

        def _headers(self, ctype, length=None):
            self.send_response(200)
            self.send_header("Content-Type", ctype)
            self.send_header("Cache-Control", "no-store")
            self.send_header("Access-Control-Allow-Origin", "*")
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
                body = json.dumps(state.get()).encode()
                self._headers("application/json", len(body))
                self.wfile.write(body)
            else:
                self.send_error(404)

    return Handler


def main():
    out = FrameBuffer()
    mask_out = FrameBuffer()
    state = State()
    stop = threading.Event()

    try:
        cam = start_camera()
    except Exception as e:
        print("[camera] Camera not available:", e)
        print("[camera] Install: sudo apt install -y python3-picamera2 python3-opencv")
        print("[camera] Test:    rpicam-hello --list-cameras")
        sys.exit(1)

    threading.Thread(target=detect_loop, args=(cam, out, mask_out, state, stop), daemon=True).start()

    server = ThreadingHTTPServer(("0.0.0.0", PORT), make_handler(out, mask_out, state))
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
