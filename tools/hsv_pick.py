#!/usr/bin/env python3
"""Find the HSV range of an object by clicking on it.

Usage (on a PC with a screen, needs opencv-python and numpy):
    python3 tools/hsv_pick.py snapshot.jpg
    python3 tools/hsv_pick.py http://ROBOT-IP:8080/snapshot.jpg

Left click  = sample the object (a 5x5 patch around the click)
Right click = sample the background (things that must NOT match)
m = toggle mask preview      u = undo last sample      r = reset
s = print settings.yaml lines   q / Esc = quit (also prints them)

The suggested range covers every object sample plus a small margin.
The window title shows how many background samples would still match:
that number should be 0.
"""
import sys
import urllib.request

import cv2
import numpy as np

PATCH = 2            # sample a (2*PATCH+1)^2 patch, median, to ignore sensor noise
H_MARGIN = 5         # hue margin (OpenCV hue is 0-179)
SV_MARGIN = 25       # saturation / value margin below the darkest, palest sample
MAX_SHOW_W = 1280    # shrink big pictures to fit the screen


def load(src):
    if src.startswith("http://") or src.startswith("https://"):
        data = urllib.request.urlopen(src, timeout=5).read()
        img = cv2.imdecode(np.frombuffer(data, np.uint8), cv2.IMREAD_COLOR)
    else:
        img = cv2.imread(src)
    if img is None:
        sys.exit("could not read picture: %s" % src)
    if img.shape[1] > MAX_SHOW_W:
        s = MAX_SHOW_W / img.shape[1]
        img = cv2.resize(img, None, fx=s, fy=s, interpolation=cv2.INTER_AREA)
    return img


def sample(hsv, x, y):
    h, w = hsv.shape[:2]
    patch = hsv[max(0, y - PATCH):min(h, y + PATCH + 1), max(0, x - PATCH):min(w, x + PATCH + 1)].reshape(-1, 3)
    hue = patch[:, 0].astype(int)
    if hue.max() - hue.min() > 90:                    # patch sits on the red wrap: unwrap before the median
        hue = np.where(hue < 90, hue + 180, hue)
    return (int(np.median(hue)) % 180, int(np.median(patch[:, 1])), int(np.median(patch[:, 2])))


def suggest(samples):
    """One or two (low, high) ranges that cover all samples. Two when the hue wraps past red (179 -> 0)."""
    if not samples:
        return []
    hs = np.array([s[0] for s in samples])
    ss = np.array([s[1] for s in samples])
    vs = np.array([s[2] for s in samples])
    s_lo = max(0, int(ss.min()) - SV_MARGIN)
    v_lo = max(0, int(vs.min()) - SV_MARGIN)
    # does the hue span wrap? compare the plain span with the span after shifting low hues up by 180
    plain = hs.max() - hs.min()
    shifted = np.where(hs < 90, hs + 180, hs)
    wrapped = shifted.max() - shifted.min()
    if wrapped < plain:
        lo, hi = int(shifted.min()) - H_MARGIN, int(shifted.max()) + H_MARGIN
        if hi >= 180:                                 # really crosses red: split into two ranges
            return [([lo, s_lo, v_lo], [179, 255, 255]), ([0, s_lo, v_lo], [hi - 180, 255, 255])]
        return [([max(0, lo), s_lo, v_lo], [min(179, hi), 255, 255])]
    lo, hi = max(0, int(hs.min()) - H_MARGIN), min(179, int(hs.max()) + H_MARGIN)
    return [([lo, s_lo, v_lo], [hi, 255, 255])]


def mask_for(hsv, ranges):
    mask = np.zeros(hsv.shape[:2], np.uint8)
    for lo, hi in ranges:
        mask |= cv2.inRange(hsv, np.array(lo), np.array(hi))
    return mask


def matches(px, ranges):
    return any(all(lo[i] <= px[i] <= hi[i] for i in range(3)) for lo, hi in ranges)


def yaml_lines(ranges):
    if not ranges:
        return "(no object samples yet)"
    out = ["  hsv_low:  %s" % ranges[0][0], "  hsv_high: %s" % ranges[0][1]]
    if len(ranges) == 2:
        out += ["  # hue wraps past red: the second range needs hsv_low2 / hsv_high2 support in camera_stream.py",
                "  hsv_low2:  %s" % ranges[1][0], "  hsv_high2: %s" % ranges[1][1]]
    return "\n".join(out)


def main():
    if len(sys.argv) != 2:
        sys.exit(__doc__)
    img = load(sys.argv[1])
    hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)
    obj, bg, history = [], [], []
    state = {"mask": False}
    win = "hsv_pick"

    def on_mouse(event, x, y, flags, _):
        if event in (cv2.EVENT_LBUTTONDOWN, cv2.EVENT_RBUTTONDOWN):
            px = sample(hsv, x, y)
            target = obj if event == cv2.EVENT_LBUTTONDOWN else bg
            target.append(px)
            history.append((target, (x, y)))
            print("%s  H=%3d S=%3d V=%3d" % ("object    " if target is obj else "background", *px))

    cv2.namedWindow(win, cv2.WINDOW_AUTOSIZE)
    cv2.setMouseCallback(win, on_mouse)
    print(__doc__)
    while True:
        ranges = suggest(obj)
        if state["mask"] and ranges:
            m = mask_for(hsv, ranges)
            view = cv2.cvtColor(m, cv2.COLOR_GRAY2BGR)
        else:
            view = img.copy()
        for target, (x, y) in history:
            cv2.circle(view, (x, y), 5, (0, 255, 0) if target is obj else (0, 0, 255), 2)
        bad = sum(matches(px, ranges) for px in bg) if ranges else 0
        cv2.setWindowTitle(win, "objects %d | background %d, still matching %d | %s"
                           % (len(obj), len(bg), bad, ranges if ranges else "click the object"))
        cv2.imshow(win, view)
        key = cv2.waitKey(30) & 0xFF
        if key in (ord("q"), 27):
            break
        if key == ord("m"):
            state["mask"] = not state["mask"]
        elif key == ord("u") and history:
            target, _ = history.pop()
            target.pop()
        elif key == ord("r"):
            obj.clear(); bg.clear(); history.clear()
        elif key == ord("s"):
            print(yaml_lines(ranges))
    cv2.destroyAllWindows()
    print("\nPaste into settings.yaml under camera:\n" + yaml_lines(suggest(obj)))


if __name__ == "__main__":
    main()
