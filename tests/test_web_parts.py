"""Map picture (web_node.grid_png), the hub's file server and the camera's colour detection."""
import json
import struct
import time
import zlib

import numpy as np
import pytest

import web_node as wn


def test_map_png_palette_indices():
    data = np.array([[-1, 0], [50, 100]], dtype=np.int8)      # unknown, free / uncertain, wall
    png = wn.grid_png(data.flatten(), 2, 2)
    assert png.startswith(b"\x89PNG\r\n\x1a\n")
    pos = png.index(b"IDAT")
    length = struct.unpack(">I", png[pos - 4:pos])[0]
    raw = zlib.decompress(png[pos + 4:pos + 4 + length])
    rows = [raw[i * 3 + 1:i * 3 + 3] for i in range(2)]       # each row: filter byte + 2 pixels
    assert list(rows[0]) == [0, 1] and list(rows[1]) == [3, 2]


def test_hub_static_files(tmp_path, monkeypatch):
    import robot_hub
    (tmp_path / "index.html").write_text("<html>" + "x" * 2000 + "</html>")
    files = robot_hub.StaticFiles(str(tmp_path))
    body, zipped, ctype = files.get("/index.html")
    assert ctype.startswith("text/html") and zlib.decompress(zipped, 31) == body
    assert files.get("/../settings.yaml") is None               # never outside the folder
    assert files.get("/missing.js") is None


def test_camera_finds_the_object():
    cv2 = pytest.importorskip("cv2")
    import camera_stream as cs
    w, h = cs.SIZE
    frame = np.full((h, w, 3), 40, np.uint8)
    cv2.rectangle(frame, (700, 300), (820, 420), (40, 200, 40), -1)   # green square (BGR)
    blob, _mask = cs.find_object(frame, np.ones((3, 3), np.uint8))
    assert blob is not None
    x, y, bw, bh, area = blob
    assert abs((x + bw / 2) - 760) < 8 and abs((y + bh / 2) - 360) < 8
    assert area == pytest.approx(121 * 121, rel=0.1)


def test_camera_ignores_other_colours():
    cv2 = pytest.importorskip("cv2")
    import camera_stream as cs
    w, h = cs.SIZE
    frame = np.full((h, w, 3), 40, np.uint8)
    cv2.rectangle(frame, (700, 300), (820, 420), (40, 40, 200), -1)   # red square
    assert cs.find_object(frame, np.ones((3, 3), np.uint8))[0] is None


def _can(frame, x, y, w=60, h=150):
    """Pink 'can' with an orange band and white text stripes (BGR)."""
    cv2 = pytest.importorskip("cv2")
    cv2.rectangle(frame, (x, y), (x + w, y + h), (180, 60, 230), -1)
    cv2.rectangle(frame, (x, y + h // 2), (x + w, y + h // 2 + h // 6), (30, 140, 250), -1)
    for k in range(3):
        y0 = y + h // 10 + k * h // 8
        cv2.rectangle(frame, (x + w // 6, y0), (x + w - w // 6, y0 + max(2, h // 25)), (245, 245, 245), -1)


def test_taught_target_is_found_and_plain_colour_is_not(tmp_path):
    cv2 = pytest.importorskip("cv2")
    import camera_stream as cs
    w, h = cs.SIZE
    k = np.ones((3, 3), np.uint8)
    # teach: the can fills the teaching box
    tx, ty, tw, th = cs.teach_rect(w, h)
    teach = np.full((h, w, 3), 90, np.uint8)
    _can(teach, tx, ty, tw, th)
    targets = cs.Targets(str(tmp_path))
    targets.add("monster", cs.teach_target(teach))
    assert targets.info()["active"] == "monster"
    hist = targets.active()
    # same can somewhere else, smaller
    frame = np.full((h, w, 3), 90, np.uint8)
    _can(frame, 200, 250, 70, 175)
    blob, _ = cs.find_object(frame, k, hist)
    assert blob is not None and abs(blob[0] + blob[2] / 2 - 235) < 20
    # a plain patch of the same pink (a "hand") is turned down: it lacks the orange band
    frame = np.full((h, w, 3), 90, np.uint8)
    cv2.rectangle(frame, (600, 250), (700, 420), (180, 60, 230), -1)
    rejects = []
    assert cs.find_object(frame, k, hist, rejects)[0] is None
    assert rejects and rejects[0][4] < cs.MATCH_MIN
    # saved to disk, remembered after a restart, deletable
    again = cs.Targets(str(tmp_path))
    assert again.info() == {"targets": ["monster"], "active": "monster", "teach_mode": False}
    again.delete("monster")
    assert cs.Targets(str(tmp_path)).info()["targets"] == []


def test_target_names_cannot_leave_the_folder():
    import camera_stream as cs
    assert cs.clean_name("../../etc/passwd") == "______etc_passwd"
    assert cs.clean_name("Monster pinkki") == "Monster_pinkki"


def _camera_server(targets, state=None):
    import threading
    from http.server import ThreadingHTTPServer
    import camera_stream as cs
    srv = ThreadingHTTPServer(("127.0.0.1", 0), cs.make_handler(cs.FrameBuffer(), cs.FrameBuffer(),
                                                                state or cs.State(), targets))
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    return srv, "http://127.0.0.1:%d" % srv.server_port


def _post(url, body):
    import urllib.request
    req = urllib.request.Request(url, data=json.dumps(body).encode(), method="POST")
    return json.load(urllib.request.urlopen(req, timeout=5))


def test_teach_save_reports_what_was_really_saved(tmp_path):
    import threading
    import camera_stream as cs
    w, h = cs.SIZE
    frame = np.full((h, w, 3), 90, np.uint8)
    tx, ty, tw, th = cs.teach_rect(w, h)
    _can(frame, tx, ty, tw, th)
    targets = cs.Targets(str(tmp_path))
    stop = threading.Event()

    def detection():                                  # stands in for detect_loop
        while not stop.is_set():
            if targets.teach_request:
                cs.teach_now(frame, targets)
            time.sleep(0.02)
    threading.Thread(target=detection, daemon=True).start()
    srv, base = _camera_server(targets)
    try:
        res = _post(base + "/teach/save", {"name": "pink can"})
        assert res["taught"] == "pink_can" and "pink_can" in res["targets"] and not res["teach_mode"]
        stop.set()                                    # no more pictures: nothing can be saved
        time.sleep(0.05)
        res = _post(base + "/teach/save", {"name": "other"})
        assert res["taught"] is None and "other" not in res["targets"]
    finally:
        stop.set()
        srv.shutdown()


def test_camera_rejects_bad_post_bodies(tmp_path):
    import urllib.error
    import camera_stream as cs
    srv, base = _camera_server(cs.Targets(str(tmp_path)))
    try:
        for body in ([1, 2], "x" * 5000):
            with pytest.raises(urllib.error.HTTPError) as e:
                _post(base + "/target/select", body)
            assert e.value.code == 400
    finally:
        srv.shutdown()


def test_camera_status_age_grows_when_detection_stops():
    import camera_stream as cs
    st = cs.State()
    assert st.get()["age_s"] is None
    st.set(found=False)
    st.t -= 3.0
    assert st.get()["age_s"] >= 3.0
