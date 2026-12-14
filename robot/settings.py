#!/usr/bin/env python3
"""
settings.py - reads settings.yaml (next to this file) for every part of the robot.

    import settings
    speed = settings.get("driving.default_speed")

Every setting has a default here, so settings.yaml only needs the values you want to change.
A typo in settings.yaml (unknown name, wrong kind of value) stops the program with a clear message
instead of being silently ignored.

Check the file without starting the robot:   python3 settings.py
Needs PyYAML:  venv: pip install pyyaml   system Python: sudo apt install python3-yaml   (the container has it)
"""
import copy
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
PATH = os.environ.get("ROBOT_SETTINGS", os.path.join(HERE, "settings.yaml"))

# The complete list of settings and their defaults. settings.yaml overrides these.
DEFAULTS = {
    "robot": {
        "wheel_diameter_m": 0.0665,
        "track_width_m": 0.115,
        "dist_scale": 0.923,
        "turn_scale": 0.9715,
        "left_wheel_scale": 1.0,
        "right_wheel_scale": 1.0,
        "max_wheel_dps": 300.0,
        "radius_m": 0.20,
    },
    "motors": {
        "accel_dps_s": 600.0,
        "decel_dps_s": 1200.0,
        "watchdog_s": 0.4,
        "float_after_s": 1.5,
    },
    "gyro": {
        "enabled": True,
        "sign": -1.0,
        "scale": 1.0,
        "i2c_bus": 1,
        "bias_start_s": 2.0,
        "lift_tilt_deg": 10.0,
        "lift_jolt_g": 0.30,
        "lift_clear_s": 1.5,
    },
    "lidar": {
        "port": "/dev/serial/by-id/usb-Silicon_Labs_CP2102_USB_to_UART_Bridge_Controller_0001-if00-port0",
        "x_m": 0.02,
        "y_m": 0.01,
        "z_m": 0.12,
        "yaw_deg": 0.0,
    },
    "camera": {
        "port": 8080,
        "size": [1280, 720],
        "fps": 30,
        "jpeg_quality": 70,
        "rotate_180": False,
        "autofocus": True,
        "full_view": True,
        "hfov_deg": 102.0,
        "hsv_low": [35, 80, 60],
        "hsv_high": [85, 255, 255],
        "hsv_low2": [0, 0, 0],
        "hsv_high2": [0, 0, 0],      # all zeros = second range off
        "min_area_frac": 0.002,
        "confirm_s": 0.2,
        "teach_box": [0.12, 0.40],
        "backproj_threshold": 50,
        "match_min": 0.4,
        "match_min_px": 150,
    },
    "web": {
        "port": 5000,
        "internal_port": 5001,
        "foxglove": False,
    },
    "record": {
        "enabled": True,
        "scans": True,
    },
    "driving": {
        "default_speed": 0.10,
        "max_speed": 0.25,
        "turn_per_speed": 6.0,
        "max_turn": 1.5,
        "front_stop_m": 0.30,
    },
    "auto": {
        "max_speed": 0.15,
        "max_turn": 0.35,
        "turn_pause_s": 1.0,
        "avoid_m": 0.45,
        "side_keep_m": 0.25,
        "style": "wander",
        "wander_stall_s": 20.0,
    },
    "find": {
        "stop_distance_m": 0.35,
        "stop_area_frac": 0.17,
        "center": 0.25,
        "lost_s": 1.5,
        "near_m": 0.7,
        "min_sightings": 3,
        "merge_m": 0.5,
        "max_range_m": 4.0,
    },
    "low_sensors": {
        "ultrasonic_port": "",
        "distance_sensor": True,
        "x_m": 0.08,
        "y_m": -0.015,
        "stop_m": 0.35,
        "max_range_m": 0.5,
    },
    "maps": {
        "match_threshold": 0.80,
        "ambiguity_margin": 0.04,
        "verify_threshold": 0.65,
    },
}

_cache = None


class SettingsError(Exception):
    pass


def _merge(base, new, where, errors):
    for key, val in new.items():
        name = "%s.%s" % (where, key) if where else str(key)
        if key not in base:
            errors.append("unknown setting: %s" % name)
            continue
        ref = base[key]
        if isinstance(ref, dict):
            if isinstance(val, dict):
                _merge(ref, val, name, errors)
            else:
                errors.append("%s must be a group of settings" % name)
        elif isinstance(ref, bool):
            if isinstance(val, bool):
                base[key] = val
            else:
                errors.append("%s must be true or false (got %r)" % (name, val))
        elif isinstance(ref, (int, float)):
            if isinstance(val, (int, float)) and not isinstance(val, bool):
                base[key] = float(val) if isinstance(ref, float) else val
            else:
                errors.append("%s must be a number (got %r)" % (name, val))
        elif isinstance(ref, list):
            if isinstance(val, list) and len(val) == len(ref) and all(
                    isinstance(v, (int, float)) and not isinstance(v, bool) for v in val):
                base[key] = val
            else:
                errors.append("%s must be a list of %d numbers (got %r)" % (name, len(ref), val))
        elif isinstance(ref, str):
            if isinstance(val, str):
                base[key] = val
            else:
                errors.append("%s must be text (got %r)" % (name, val))


def load(path=None):
    """All settings as nested dicts. Raises SettingsError if settings.yaml has mistakes."""
    global _cache
    if _cache is not None and path is None:
        return _cache
    path = path or PATH
    cfg = copy.deepcopy(DEFAULTS)
    if os.path.isfile(path):
        try:
            import yaml
        except ImportError:
            raise SettingsError("PyYAML is missing: pip install pyyaml (venv) "
                                "or sudo apt install python3-yaml") from None
        try:
            with open(path) as f:
                data = yaml.safe_load(f) or {}
        except yaml.YAMLError as e:
            raise SettingsError("%s is not valid YAML: %s" % (path, e)) from e
        if not isinstance(data, dict):
            raise SettingsError("%s must contain groups like 'camera:' and 'robot:'" % path)
        errors = []
        _merge(cfg, data, "", errors)
        if errors:
            raise SettingsError("%s:\n  " % path + "\n  ".join(errors))
    else:
        print("[settings] %s not found - using the defaults" % path, file=sys.stderr)
    if path == PATH:
        _cache = cfg
    return cfg


def get(key):
    """One setting by its dotted name, e.g. get('camera.fps')."""
    node = load()
    for part in key.split("."):
        node = node[part]
    return node


if __name__ == "__main__":
    try:
        cfg = load()
    except SettingsError as e:
        print("[settings] ERROR in", e)
        sys.exit(1)
    print("[settings] %s is OK" % PATH)
    if "-v" in sys.argv:
        for group, vals in cfg.items():
            for k, v in vals.items():
                print("  %s.%s = %r" % (group, k, v))
