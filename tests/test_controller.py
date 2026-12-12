"""Safety rules of the robot's brain (web_node.Controller), without ROS or hardware."""
import math
import time

import numpy as np
import pytest
from world import FakeTime

import web_node as wn


def controller(points_m=(), pose=(0.0, 0.0, 0.0)):
    """A Controller whose last lidar scan saw the given points (robot frame, metres)."""
    ctl = wn.Controller()
    ranges = np.zeros(360)
    for x, y in points_m:                                   # put each point on its lidar ray
        k = int(round((math.atan2(y, x) + math.pi) / (2 * math.pi) * 360)) % 360
        ranges[k] = math.hypot(x, y)
    ctl.on_scan(-math.pi, 2 * math.pi / 360, ranges, 0.05, 8.0)
    ctl.update_pose(*pose, "map")
    return ctl


def drive(ctl, action):
    ctl.set_action(action)
    return ctl.velocity()


def test_forward_with_a_clear_way():
    v, w = drive(controller([(2.0, 0.0)]), "forward")
    assert v == pytest.approx(wn.DEFAULT_SPEED) and w == 0.0


def test_forward_blocked_by_the_lidar():
    ctl = controller([(wn.FRONT_STOP_M - 0.05, 0.0)])
    assert drive(ctl, "forward") == (0.0, 0.0)
    assert ctl.blocked


def test_backward_and_turning_are_allowed_when_forward_is_blocked():
    ctl = controller([(0.2, 0.0)])
    assert drive(ctl, "backward")[0] < 0
    assert drive(ctl, "left")[1] > 0


def test_low_distance_sensor_stops_forward():
    ctl = controller([(2.0, 0.0)])
    ctl.set_low("tof", wn.LOW_STOP_M - 0.05)
    assert drive(ctl, "forward")[0] == 0.0
    assert ctl.blocked


def test_no_lidar_no_forward():
    ctl = wn.Controller()
    assert drive(ctl, "forward") == (0.0, 0.0)


def test_command_times_out():
    ctl = controller([(2.0, 0.0)])
    ctl.set_action("forward")
    ctl.action_t -= wn.CMD_TIMEOUT_S + 0.1                 # the page went silent
    assert ctl.velocity() == (0.0, 0.0)


def test_picked_up_robot_does_not_move():
    ctl = controller([(2.0, 0.0)])
    ctl.set_lifted(True)
    assert drive(ctl, "forward") == (0.0, 0.0)


def test_manual_turn_is_not_changed_by_the_turning_circle():
    ctl = controller([(0.0, -0.15)])                        # wall 15 cm on the right
    assert drive(ctl, "left") == (0.0, pytest.approx(min(wn.MAX_TURN, wn.DEFAULT_SPEED * wn.TURN_PER_SPEED)))


def test_autonomous_spin_next_to_a_wall_makes_room_first():
    ctl = controller([(0.0, -0.15), (0.05, -0.15), (-0.05, -0.15)])   # wall 15 cm on the right
    ctl.mode = "goto"
    v, w = ctl._hitbox(0.0, 0.3)
    assert v != 0.0                                          # moves out of the way instead of spinning
    assert ctl.escaping


def test_autonomous_spin_in_the_open_is_unchanged():
    ctl = controller([(1.0, 0.0)])
    ctl.mode = "goto"
    assert ctl._hitbox(0.0, 0.3) == (0.0, 0.3)


def test_nearest_obstacles_from_a_scan():
    ctl = controller([(1.0, 0.0), (0.0, 0.6), (0.0, -0.8), (-0.5, 0.0)])
    assert ctl.front == pytest.approx(1.0, abs=0.02)
    assert ctl.left == pytest.approx(0.6, abs=0.02)
    assert ctl.right == pytest.approx(0.8, abs=0.02)
    assert ctl.rear == pytest.approx(0.5, abs=0.02)


def test_state_is_json_ready():
    import json
    FakeTime.t += 1
    ctl = controller([(1.0, 0.0)])
    st = json.loads(json.dumps(ctl.state()))
    assert st["mode"] == "manual" and len(st["pts"]) == 1


def _waiting_maps(tmp_path, on_recognize):
    """MapManager whose last attempt 'nearly' recognised the place, so AUTO first looks around."""
    ctl = wn.Controller()
    maps = wn.MapManager(ctl, str(tmp_path), ros=None, pr=None)
    maps.last_fail = {"score": 0.7, "ambiguous": False}
    loads = []
    maps._recognize = lambda only=None, turn=False: on_recognize(ctl)
    maps._load = lambda name, known=None: loads.append(name)
    return ctl, maps, loads


def _wait_idle(maps):
    for _ in range(200):
        if not maps.busy:
            return
        time.sleep(0.01)
    raise AssertionError("map thread did not finish")


def test_stop_during_look_around_does_not_start_auto(tmp_path):
    def user_presses_stop(ctl):            # STOP arrives while the robot looks around
        ctl.user_interrupt()
        ctl.set_mode("manual")
        return {"name": "room", "score": 0.9}
    ctl, maps, loads = _waiting_maps(tmp_path, user_presses_stop)
    maps.request_auto("auto")
    _wait_idle(maps)
    assert ctl.mode == "manual" and loads == []
    assert "error" not in str(ctl.map_info.get("status", "")).lower()


def test_picked_up_during_look_around_does_not_start_auto(tmp_path):
    def picked_up(ctl):
        ctl.set_lifted(True)
        ctl.set_lifted(False)
        return None
    ctl, maps, _ = _waiting_maps(tmp_path, picked_up)
    maps.request_auto("auto")
    _wait_idle(maps)
    assert ctl.mode == "manual"


def test_look_around_without_interruption_starts_auto(tmp_path):
    ctl, maps, loads = _waiting_maps(tmp_path, lambda ctl: {"name": "room", "score": 0.9})
    maps.request_auto("auto")
    _wait_idle(maps)
    assert ctl.mode == "auto" and loads == ["room"]


def test_close_point_is_remembered_when_it_slips_under_the_lidar_minimum_range():
    ctl = controller([(0.0, 0.15)])            # a table leg beside the robot
    ctl.velocity()                             # one control step stores what is close
    ctl.on_scan(-math.pi, 2 * math.pi / 360, np.zeros(360), 0.12, 8.0)   # now it is too close: no reading
    assert ctl._inside_hitbox()


def test_map_steps_are_refused_after_a_user_command():
    ctl = wn.Controller()
    gen = ctl.user_gen
    ctl.user_interrupt()                       # e.g. STOP while a map action was getting ready
    assert ctl.start_look360(gen) is False and ctl.mode == "manual"
    assert ctl.start_load(1, 0.2, gen) is False and ctl.mode == "manual"
    assert ctl.set_mode("auto", gen) is False and ctl.mode == "manual"
    assert ctl.set_mode("auto", ctl.user_gen) is True and ctl.mode == "auto"


def test_no_turn_on_the_spot_when_the_forward_escape_is_gated():
    # something inside the turning circle at the rear-right, something ahead in the lidar cone
    ctl = controller([(-0.12, -0.14), (0.24, 0.125)])
    ctl.set_mode("auto")
    ctl.odom_t = time.time()
    ctl._velocity = lambda: (0.0, 0.5)         # the mode wants to turn on the spot
    v, w = ctl.velocity()
    assert not (v == 0.0 and w != 0.0)


def test_set_home_without_a_position_is_refused():
    ctl = wn.Controller()
    assert ctl.set_mode("sethome") is False
