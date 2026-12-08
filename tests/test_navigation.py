import math

import numpy as np

import navigation as nav

RES = 0.1


def grid(occ, unknown=None):
    data = np.where(occ, 100, 0).astype(np.int8)
    if unknown is not None:
        data[unknown] = -1
    h, w = occ.shape
    return (data.flatten(), w, h, RES, 0.0, 0.0)


def room_with_wall():
    occ = np.zeros((40, 60), bool)                          # 6 x 4 m
    occ[0, :] = occ[-1, :] = occ[:, 0] = occ[:, -1] = True
    occ[:30, 30] = True                                     # wall from the bottom, gap at the top
    return occ


def test_path_goes_round_the_wall():
    path = nav.plan_path(grid(room_with_wall()), (1.0, 1.0), (5.0, 1.0), 0.12)
    assert path, "no path found"
    assert max(p[1] for p in path) > 3.0                    # had to go through the gap at the top
    end = path[-1]
    assert math.hypot(end[0] - 5.0, end[1] - 1.0) < 0.2


def test_path_keeps_away_from_walls():
    path = nav.plan_path(grid(room_with_wall()), (1.0, 1.0), (5.0, 1.0), 0.12)
    for x, y in path:
        c, r = int(x / RES), int(y / RES)
        assert not room_with_wall()[max(0, r - 1):r + 2, max(0, c - 1):c + 2].any()


def test_no_path_into_a_closed_box():
    occ = room_with_wall()
    occ[:, 30] = True                                       # close the gap
    assert nav.plan_path(grid(occ), (1.0, 1.0), (5.0, 1.0), 0.12) == []


def test_frontier_is_found_where_the_map_ends():
    occ = room_with_wall()
    unknown = np.zeros_like(occ)
    unknown[:, 45:] = True                                  # right part not mapped yet
    found = nav.find_frontier(grid(occ, unknown), (1.0, 1.0))
    assert found is not None
    _path, (fx, _fy), _size = found
    assert 4.0 < fx < 4.6


def test_no_frontier_on_a_finished_map():
    assert nav.find_frontier(grid(room_with_wall()), (1.0, 1.0)) is None


def test_wrap_keeps_angles_between_minus_and_plus_pi():
    for a in (-7.0, -math.pi / 2, 0.0, 3.0, 3 * math.pi, 10.0):
        w = nav.wrap(a)
        assert -math.pi <= w <= math.pi
        assert math.isclose(math.cos(w), math.cos(a), abs_tol=1e-9)
        assert math.isclose(math.sin(w), math.sin(a), abs_tol=1e-9)
