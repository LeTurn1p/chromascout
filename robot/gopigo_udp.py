#!/usr/bin/env python3
"""
gopigo_udp.py - runs on the Raspberry Pi itself (NOT in the container), in the venv where easygopigo3 works.

It is the only program that talks to the GoPiGo3 board. The ROS 2 container talks to it over UDP:
    sends    127.0.0.1:5005   {"l": left encoder deg, "r": right encoder deg, "volt": battery}   50 times/s
    receives 127.0.0.1:5006   {"l": left wheel dps, "r": right wheel dps}   or   {"stop": 1}
Safety: motors stop if no command arrives for 0.5 s.
Gyro (Grove 6-Axis, LSM6DS3, in a Grove I2C port): heading is sent with the encoders as "yaw" (radians).
If the gyro is missing, everything works as before with the encoders only.
Picked up (gyro's accelerometer): motors are stopped and drive commands ignored until it is put down.
Soft start: wheel speeds change gradually (motors.accel_dps_s / decel_dps_s) to avoid current spikes.
Low front sensors (ultrasonic in AD1/AD2, laser distance sensor in I2C): sent as "us" / "tof" in mm.
Settings come from settings.yaml (groups "robot", "motors", "gyro", "low_sensors").

Run:  python3 gopigo_udp.py
"""
import json
import math
import os
import signal
import socket
import time

import easygopigo3 as gpg3

try:
    from gyro import Gyro
except Exception as e:                       # smbus2 missing etc.
    Gyro = None
    GYRO_IMPORT_ERROR = e

import settings
from low_sensors import LowSensors

_S = settings.load()
STATE_ADDR = ("127.0.0.1", 5005)
CMD_ADDR = ("127.0.0.1", 5006)
LOOP_DT = 0.02
VOLT_EVERY_S = 2.0
WATCHDOG_S = _S["motors"]["watchdog_s"]
FLOAT_AFTER_S = _S["motors"]["float_after_s"]
MAX_DPS = _S["robot"]["max_wheel_dps"]

# Soft start: wheel speed changes at most this fast. A jump from 0 to full speed makes the motors
# draw a big current spike, and the battery voltage (and the Pi's 5 V) dips. 0 = no ramp.
ACCEL_DPS_S = _S["motors"]["accel_dps_s"]
DECEL_DPS_S = _S["motors"]["decel_dps_s"]

USE_GYRO = _S["gyro"]["enabled"]
GYRO_SIGN = _S["gyro"]["sign"]


def clamp(v):
    try:
        v = float(v)
    except Exception:
        return 0.0
    if not math.isfinite(v):                   # NaN would slip through min/max as full speed
        return 0.0
    return max(-MAX_DPS, min(MAX_DPS, v))


def ramp(cur, target, dt):
    """One soft-start step from cur towards target (deg/s). A change of direction goes through 0."""
    if cur == target:
        return cur
    slowing = (target == 0.0 or (cur > 0) != (target > 0) or abs(target) < abs(cur)) and cur != 0.0
    rate = DECEL_DPS_S if slowing else ACCEL_DPS_S
    if rate <= 0:
        return target
    reversing = cur != 0.0 and target != 0.0 and (cur > 0) != (target > 0)
    target_now = 0.0 if reversing else target   # reverse: first slow down to standstill
    step = rate * dt
    if abs(target_now - cur) <= step:
        return target_now
    return cur + step if target_now > cur else cur - step


def on_term(signum, frame):
    raise SystemExit(0)


def main():
    gpg = gpg3.EasyGoPiGo3()
    signal.signal(signal.SIGTERM, on_term)

    def set_dps(left, right):
        gpg.set_motor_dps(gpg.MOTOR_LEFT, left)
        gpg.set_motor_dps(gpg.MOTOR_RIGHT, right)

    def float_motors():
        gpg.set_motor_power(gpg.MOTOR_LEFT + gpg.MOTOR_RIGHT, gpg.MOTOR_FLOAT)

    gyro = None
    if USE_GYRO:
        if Gyro is None:
            print("[gopigo_udp] Gyro disabled: %s  (pip install smbus2)" % GYRO_IMPORT_ERROR)
        else:
            try:
                print("[gopigo_udp] Gyro: measuring zero level, keep the robot still for 2 s ...")
                gyro = Gyro(sign=GYRO_SIGN)
                print("[gopigo_udp] Gyro ok at address 0x%02X (bias %.2f deg/s)" % (gyro.addr, gyro.bias))
            except Exception as e:
                print("[gopigo_udp] Gyro not available (%s) - using the wheel encoders only" % e)

    low_cfg = _S["low_sensors"]
    low = LowSensors(gpg, low_cfg["ultrasonic_port"], low_cfg["distance_sensor"], low_cfg["max_range_m"],
                     log=lambda m: print("[gopigo_udp] " + m, flush=True))
    us_every = 5                       # ultrasonic: every 5th loop = 10 times a second
    loop_n = 0

    try:
        gpg.set_speed(MAX_DPS)
    except Exception as e:
        print("[gopigo_udp] set_speed failed:", e)
    set_dps(0, 0)

    rx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    rx.bind(CMD_ADDR)
    rx.setblocking(False)
    tx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)

    rec = None                         # gyro.csv: gyro + wheel encoders of this run, 50 rows a second
    run_dir = os.environ.get("ROBOT_RUN_DIR")
    if _S["record"]["enabled"] and run_dir:
        try:
            rec = open(os.path.join(run_dir, "gyro.csv"), "w", buffering=1 << 16)
            rec.write("t,enc_l_deg,enc_r_deg,cmd_l_dps,cmd_r_dps,moving,still,lifted,"
                      "gyro_ok,yaw_deg,rate_dps,bias_dps,volt\n")
            print("[gopigo_udp] Recording gyro and encoders to %s/gyro.csv" % run_dir)
        except OSError as e:
            print("[gopigo_udp] Cannot record gyro.csv: %s" % e)
    rec_flush_t = time.time()

    print("[gopigo_udp] Ready. Battery %.2f V" % gpg.volt())
    moving = False
    cur_left = cur_right = 0.0        # what the motors are told now (after the soft start)
    tgt_left = tgt_right = 0.0        # what was asked
    last_loop_t = time.time()
    floated = False
    last_cmd_t = time.time()
    volt = None
    last_volt_t = 0.0
    gerr_n, gerr_t = 0, time.time()
    last_err_t = 0.0
    last_enc = None
    enc_change_t = time.time()
    lifted = False

    try:
        while True:
            t0 = time.time()

            # 1. commands (use only the newest one)
            cmd = None
            while True:
                try:
                    data, _ = rx.recvfrom(1024)
                    cmd = json.loads(data.decode())
                except BlockingIOError:
                    break
                except Exception:
                    continue
            if gyro is not None:
                now_lifted = gyro.is_lifted()
                if now_lifted != lifted:
                    lifted = now_lifted
                    print("[gopigo_udp] Robot %s" % ("picked up - motors stopped" if lifted else "put down"))
                    if lifted:
                        set_dps(0, 0)                    # picked up: stop at once, no ramp
                        moving = False
                        cur_left = cur_right = tgt_left = tgt_right = 0.0
            if cmd is not None and lifted:
                cmd = None                               # no driving while the robot is in the air
            if cmd is not None:
                try:
                    if cmd.get("stop"):
                        tgt_left = tgt_right = 0.0
                    else:
                        tgt_left, tgt_right = clamp(cmd.get("l", 0)), clamp(cmd.get("r", 0))
                        if tgt_left != 0 or tgt_right != 0:
                            floated = False
                    last_cmd_t = time.time()
                except Exception as e:
                    print("[gopigo_udp] Command error:", e)

            # 2. watchdog + resting the motors
            now = time.time()
            try:
                if (tgt_left != 0 or tgt_right != 0) and now - last_cmd_t > WATCHDOG_S:
                    tgt_left = tgt_right = 0.0
                    print("[gopigo_udp] Watchdog: no commands, motors stopped.")
                dt = min(0.1, now - last_loop_t)
                new_left, new_right = ramp(cur_left, tgt_left, dt), ramp(cur_right, tgt_right, dt)
                if (new_left, new_right) != (cur_left, cur_right):
                    set_dps(new_left, new_right)
                    cur_left, cur_right = new_left, new_right
                moving = (cur_left != 0 or cur_right != 0 or tgt_left != 0 or tgt_right != 0)
                if not moving and not floated and now - last_cmd_t > FLOAT_AFTER_S:
                    float_motors()
                    floated = True
            except Exception as e:
                print("[gopigo_udp] Stop error:", e)

            last_loop_t = now

            # 3. encoders + battery -> ROS node
            if now - last_volt_t > VOLT_EVERY_S:
                last_volt_t = now
                try:
                    volt = round(float(gpg.volt()), 2)
                except Exception:
                    volt = None
            try:
                left_deg, right_deg = gpg.read_encoders()
                msg = {"l": left_deg, "r": right_deg, "volt": volt, "moving": moving}
                loop_n += 1
                if loop_n % us_every == 0:
                    low.read_ultrasonic()
                lv, alive = low.snapshot()
                for k in ("us", "tof"):            # a working sensor is always sent (None = nothing in range),
                    if alive[k]:                   # a dead one is left out, so web_node can tell the two apart
                        msg[k] = lv[k]
                if (left_deg, right_deg) != last_enc:
                    last_enc, enc_change_t = (left_deg, right_deg), now
                if gyro is not None:
                    # standing still = no motor command and the wheels have not turned for 0.3 s
                    gyro.set_still(not moving and now - enc_change_t > 0.3)
                    yaw, rate, ok = gyro.read()
                    if now - gerr_t > 10.0:                  # report failed gyro reads (heading accuracy)
                        print("[gopigo_udp] Gyro diag: still=%s moving=%s tgt=(%.1f,%.1f) cur=(%.1f,%.1f) "
                              "enc=(%s,%s) enc_age=%.1fs bias=%.3f heading=%.1f deg"
                              % (gyro.still, moving, tgt_left, tgt_right, cur_left, cur_right,
                                 left_deg, right_deg, now - enc_change_t, gyro.bias, math.degrees(yaw)),
                              flush=True)
                        if gyro.err_total > gerr_n:
                            print("[gopigo_udp] Gyro: %d failed reads in %.0f s (I2C bus)"
                                  % (gyro.err_total - gerr_n, now - gerr_t))
                        gerr_n, gerr_t = gyro.err_total, now
                    if ok:
                        msg["yaw"] = yaw
                    msg["lifted"] = lifted
                    roll, pitch = gyro.attitude()
                    msg["roll"], msg["pitch"] = round(roll, 1), round(pitch, 1)
                tx.sendto(json.dumps(msg).encode(), STATE_ADDR)
                if rec is not None:
                    if gyro is not None:
                        g = "%d,%d,%d,%.3f,%.3f,%.4f" % (gyro.still, lifted, ok, math.degrees(yaw),
                                                         math.degrees(rate), gyro.bias)
                    else:
                        g = ",,,,,"
                    rec.write("%.3f,%d,%d,%.1f,%.1f,%d,%s,%s\n" % (now, left_deg, right_deg, cur_left, cur_right,
                                                                    moving, g, "" if volt is None else volt))
                    if now - rec_flush_t > 1.0:          # at most 1 s of data lost if the power goes
                        rec.flush()
                        rec_flush_t = now
            except Exception as e:
                if now - last_err_t > 5.0:
                    print("[gopigo_udp] Encoder error:", e)
                    last_err_t = now

            dt = time.time() - t0
            if dt < LOOP_DT:
                time.sleep(LOOP_DT - dt)
    except (KeyboardInterrupt, SystemExit):
        pass
    finally:
        try:
            set_dps(0, 0)
            float_motors()
        except Exception:
            pass
        if rec is not None:
            rec.close()
        if gyro is not None:
            gyro.close()
        low.close()
        print("[gopigo_udp] Stopped.")


if __name__ == "__main__":
    main()
