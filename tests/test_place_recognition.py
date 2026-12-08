"""The robot finds its place on a saved map from one lidar scan."""
import math

import numpy as np
import pytest
from world import RES, World, make_flat

import place_recognition as pr


@pytest.fixture(scope="module")
def flat_map():
    occ = make_flat()
    data = np.where(occ, 100, 0).astype(np.int8).flatten()
    return pr.GridMap(data, occ.shape[1], occ.shape[0], RES, 0.0, 0.0), occ


def scan_points(occ, pose):
    world = World(occ, pose)
    ranges = world.scan()[0]
    ok = np.isfinite(ranges)
    a = world.angles[ok]
    pts = np.column_stack((ranges[ok] * np.cos(a), ranges[ok] * np.sin(a)))
    return pr.prepare_scan(pts.tolist())


@pytest.mark.parametrize("pose", [(2.0, 2.5, 0.3), (7.5, 2.0, -1.2), (3.0, 6.0, 2.5)])
def test_global_recognition(flat_map, pose):
    gmap, occ = flat_map
    px, py = scan_points(occ, pose)
    r = pr.localize(gmap, px, py)
    assert r["recognised"]
    assert math.hypot(r["x"] - pose[0], r["y"] - pose[1]) < 0.15
    assert abs(math.remainder(r["theta"] - pose[2], 2 * math.pi)) < math.radians(4)


def test_recognition_near_the_last_pose(flat_map):
    gmap, occ = flat_map
    pose = (7.0, 6.0, 1.0)
    px, py = scan_points(occ, pose)
    r = pr.localize_near(gmap, px, py, pose[0] + 0.3, pose[1] - 0.2, pose[2] + 0.2)
    assert math.hypot(r["x"] - pose[0], r["y"] - pose[1]) < 0.15
