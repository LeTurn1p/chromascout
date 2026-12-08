#!/usr/bin/env python3
"""
gyro.py - Seeed Grove 6-Axis Accelerometer & Gyroscope (LSM6DS3) on the Raspberry Pi I2C bus.

Used by gopigo_udp.py (runs on the Pi, in the venv). Needs:  pip install smbus2

The robot only needs the turning speed around the vertical axis (gyro Z).
A background thread reads it 200 times a second and adds it up to a heading (radians,
counter-clockwise positive, never wrapped). The gyro's zero error ("bias") is measured at start
and kept up to date whenever the robot stands still.

Turning the robot by hand is measured too (the gyro feels any rotation, wheels or not).
The accelerometer notices when the robot is picked up (tilted or jolted): `lifted` is then True
until the robot has stood level and still for LIFT_CLEAR_S.

Run on its own to test:   python3 gyro.py
Turn the robot by hand 90 degrees to the LEFT: the heading should go to about +90.
"""
import math
import threading
import time

ADDRESSES = (0x6A, 0x6B)       # Seeed board default 0x6A, the other one with the address pad changed
BUS = 1                        # /dev/i2c-1 = the Raspberry Pi's I2C bus on the GoPiGo3 Grove I2C ports

WHO_AM_I = 0x0F                # 0x69 = LSM6DS3, 0x6A = LSM6DS3TR-C (both work)
CTRL1_XL = 0x10
CTRL2_G = 0x11
CTRL3_C = 0x12
OUTZ_L_G = 0x26
OUTX_L_XL = 0x28
SENS_XL_2G = 0.000061          # g per bit at +-2 g
G_208HZ_245DPS = 0x50          # gyro 208 Hz, +-245 deg/s (robot turns well under 100 deg/s)
SENS_245 = 0.00875             # deg/s per bit at +-245 deg/s

RATE_HZ = 200
# One I2C bus for the gyro and the low distance sensor (low_sensors.py): they take turns with this lock.
I2C_LOCK = threading.Lock()
BIAS_START_S = 2.0             # the robot must stand still this long when the program starts
BIAS_ALPHA = 0.0002            # how fast the bias follows while standing still (time constant ~25 s)
BIAS_MAX_DPS = 1.0             # only readings this close to the bias are treated as "not turning"
LIFT_TILT_DEG = 10.0           # tilted more than this from the start position = picked up
LIFT_JOLT_G = 0.30             # acceleration this far from 1 g = picked up / bumped
LIFT_CONFIRM = 3               # that many accelerometer readings in a row (60 ms)
LIFT_CLEAR_S = 1.5             # level and still this long = put down again
SIGN = 1.0                     # settings.yaml gyro.sign (used by the test below)

try:                           # values from settings.yaml (group "gyro") when it is there
    import settings as _settings
    _G = _settings.load()["gyro"]
    BUS = int(_G["i2c_bus"])
    BIAS_START_S = _G["bias_start_s"]
    LIFT_TILT_DEG = _G["lift_tilt_deg"]
    LIFT_JOLT_G = _G["lift_jolt_g"]
    LIFT_CLEAR_S = _G["lift_clear_s"]
    SIGN = _G["sign"]
except ImportError:
    pass


class Gyro:
    def __init__(self, bus=BUS, sign=1.0):
        from smbus2 import SMBus
        self.bus = SMBus(bus)
        self.addr = None
        for a in ADDRESSES:
            try:
                who = self.bus.read_byte_data(a, WHO_AM_I)
            except OSError:
                continue
            if who in (0x69, 0x6A):
                self.addr, self.chip = a, who
                break
        if self.addr is None:
            raise RuntimeError("LSM6DS3 not found on I2C bus %d (addresses 0x6A / 0x6B)" % bus)
        self.bus.write_byte_data(self.addr, CTRL3_C, 0x44)            # block data update + address auto-increment
        self.bus.write_byte_data(self.addr, CTRL2_G, G_208HZ_245DPS)
        self.bus.write_byte_data(self.addr, CTRL1_XL, 0x40)           # accelerometer 104 Hz, +-2 g
        time.sleep(0.1)
        self.sign = sign
        self.lock = threading.Lock()
        self.yaw = 0.0               # radians, counter-clockwise positive
        self.rate = 0.0              # rad/s, bias removed
        self.bias = 0.0              # deg/s
        self.still = False           # set by the caller: True while the robot is not moving
        self.lifted = False          # True while the robot seems to be picked up
        self.g0 = None               # gravity direction measured at start
        self.tilt = 0.0
        self.roll = 0.0              # degrees, compared with the start position (for the dashboard)
        self.pitch = 0.0
        self._suspect = 0
        self._calm_since = None
        self.ok = False
        self.errors = 0
        self.err_total = 0           # failed reads since start (gopigo_udp.py reports them)
        self.running = True
        self._calibrate()
        threading.Thread(target=self._loop, daemon=True).start()

    def raw_dps(self):
        with I2C_LOCK:
            lo, hi = self.bus.read_i2c_block_data(self.addr, OUTZ_L_G, 2)
        v = (hi << 8) | lo
        if v >= 0x8000:
            v -= 0x10000
        return v * SENS_245

    def raw_acc(self):
        with I2C_LOCK:
            b = self.bus.read_i2c_block_data(self.addr, OUTX_L_XL, 6)
        out = []
        for i in (0, 2, 4):
            v = (b[i + 1] << 8) | b[i]
            if v >= 0x8000:
                v -= 0x10000
            out.append(v * SENS_XL_2G)
        return out

    def _calibrate(self):
        vals, accs = [], []
        t_end = time.time() + BIAS_START_S
        while time.time() < t_end:
            try:
                vals.append(self.raw_dps())
                accs.append(self.raw_acc())
            except OSError:
                pass
            time.sleep(1.0 / RATE_HZ)
        if len(vals) < 50:
            raise RuntimeError("gyro gives no data")
        vals.sort()
        self.bias = vals[len(vals) // 2]                               # median: ignores a bump or two
        self.g0 = [sum(a[i] for a in accs) / len(accs) for i in range(3)]
        self.ok = True

    def _check_lift(self, now):
        """Picked up = tilted or jolted for LIFT_CONFIRM readings in a row."""
        try:
            a = self.raw_acc()
        except OSError:
            return
        n = math.sqrt(sum(v * v for v in a))
        n0 = math.sqrt(sum(v * v for v in self.g0))
        if n < 0.05 or n0 < 0.05:
            return
        cosang = sum(a[i] * self.g0[i] for i in range(3)) / (n * n0)
        roll = math.degrees(math.atan2(a[1], a[2]) - math.atan2(self.g0[1], self.g0[2]))
        pitch = math.degrees(math.atan2(-a[0], math.hypot(a[1], a[2]))
                             - math.atan2(-self.g0[0], math.hypot(self.g0[1], self.g0[2])))
        roll = (roll + 180.0) % 360.0 - 180.0
        tilt = math.degrees(math.acos(max(-1.0, min(1.0, cosang))))
        suspect = tilt > LIFT_TILT_DEG or abs(n - n0) > LIFT_JOLT_G
        calm = tilt < LIFT_TILT_DEG / 2 and abs(n - n0) < 0.08
        with self.lock:
            self.tilt = tilt
            self.roll, self.pitch = roll, pitch
            self._suspect = self._suspect + 1 if suspect else 0
            if self._suspect >= LIFT_CONFIRM:
                self.lifted = True
            if not calm:
                self._calm_since = None
            elif self._calm_since is None:
                self._calm_since = now
            if self.lifted and self._calm_since is not None and now - self._calm_since > LIFT_CLEAR_S:
                self.lifted = False

    def _loop(self):
        last = time.time()
        k = 0
        while self.running:
            time.sleep(1.0 / RATE_HZ)
            try:
                d = self.raw_dps()
            except OSError:
                self.errors += 1
                self.err_total += 1
                if self.errors > 20:
                    self.ok = False
                continue                       # "last" stays: the next good reading covers this time too
            now = time.time()
            dt, last = min(now - last, 0.2), now
            self.errors = 0
            k += 1
            if k % 4 == 0:                                             # accelerometer 50 times a second
                self._check_lift(now)
            with self.lock:
                if self.still and not self.lifted and abs(d - self.bias) < BIAS_MAX_DPS:   # learn the bias
                    self.bias += BIAS_ALPHA * (d - self.bias)
                    rate = 0.0                                         # and do not let the heading creep
                else:
                    rate = math.radians(d - self.bias) * self.sign
                self.rate = rate
                self.yaw += rate * dt
                self.ok = True

    def read(self):
        """(heading in radians, turning speed in rad/s, ok)"""
        with self.lock:
            return self.yaw, self.rate, self.ok

    def attitude(self):
        """(roll, pitch) in degrees compared with how the robot stood at start-up"""
        with self.lock:
            return self.roll, self.pitch

    def is_lifted(self):
        with self.lock:
            return self.lifted

    def set_still(self, still):
        with self.lock:
            self.still = still

    def close(self):
        self.running = False


if __name__ == "__main__":
    g = Gyro(sign=SIGN)
    print("Found chip 0x%02X at address 0x%02X, bias %.3f deg/s, sign %+.0f (settings.yaml gyro.sign). Ctrl+C to stop."
          % (g.chip, g.addr, g.bias, SIGN))
    print("Turn the robot by hand: LEFT (counter-clockwise) must make the heading grow.")
    try:
        while True:
            yaw, rate, ok = g.read()
            print("\rheading %8.1f deg   turning %7.1f deg/s   tilt %5.1f deg   %s   %s   " % (
                math.degrees(yaw), math.degrees(rate), g.tilt, "LIFTED" if g.is_lifted() else "on floor",
                "ok" if ok else "ERROR"), end="", flush=True)
            time.sleep(0.1)
    except KeyboardInterrupt:
        print()
