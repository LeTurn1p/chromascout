"""Map picture (web_node.grid_png), the hub's file server and the camera's colour detection."""
import struct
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
