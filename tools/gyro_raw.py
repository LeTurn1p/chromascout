#!/usr/bin/env python3
"""
gyro_raw.py - shows everything the Grove 6-Axis (LSM6DS3) measures, straight from its registers.
No lidar, no ROS, no robot.sh needed.   Run:  python3 tools/gyro_raw.py   (Ctrl+C stops)

Gyro  = turning speed around each axis, degrees per second (0 when still, plus a small zero error)
Accel = acceleration on each axis in g (lying flat: about 0, 0, 1 = gravity)
"""
import math
import time

from smbus2 import SMBus

BUS, ADDR = 1, 0x6A                # /dev/i2c-1, address 0x6A (0x6B if the address pad was changed)

bus = SMBus(BUS)
who = bus.read_byte_data(ADDR, 0x0F)
print("I2C bus %d, address 0x%02X, WHO_AM_I = 0x%02X (%s)" % (
    BUS, ADDR, who, {0x69: "LSM6DS3", 0x6A: "LSM6DS3TR-C"}.get(who, "unknown chip")))
bus.write_byte_data(ADDR, 0x12, 0x44)    # CTRL3_C: block data update + register auto-increment
bus.write_byte_data(ADDR, 0x11, 0x50)    # CTRL2_G: gyro 208 Hz, +-245 deg/s  -> 0.00875 deg/s per bit
bus.write_byte_data(ADDR, 0x10, 0x40)    # CTRL1_XL: accelerometer 104 Hz, +-2 g -> 0.000061 g per bit
time.sleep(0.2)


def words(reg):
    """Three signed 16-bit values (x, y, z) starting at register `reg`, low byte first."""
    b = bus.read_i2c_block_data(ADDR, reg, 6)
    out = []
    for i in (0, 2, 4):
        v = (b[i + 1] << 8) | b[i]
        out.append(v - 0x10000 if v >= 0x8000 else v)
    return out


print("Registers: gyro 0x22-0x27 (OUTX/Y/Z_G), accel 0x28-0x2D (OUTX/Y/Z_XL), temperature 0x20-0x21")
print("%28s | %28s | %6s | %s" % ("gyro x, y, z  [deg/s]", "accel x, y, z  [g]", "temp", "tilt from level"))
try:
    while True:
        gx, gy, gz = [v * 0.00875 for v in words(0x22)]
        ax, ay, az = [v * 0.000061 for v in words(0x28)]
        lo, hi = bus.read_i2c_block_data(ADDR, 0x20, 2)
        t = (hi << 8) | lo
        temp = 25.0 + (t - 0x10000 if t >= 0x8000 else t) / 16.0
        n = math.sqrt(ax * ax + ay * ay + az * az) or 1.0
        tilt = math.degrees(math.acos(max(-1.0, min(1.0, abs(az) / n))))
        print("\r%8.2f %8.2f %8.2f    | %8.3f %8.3f %8.3f    | %5.1fC | %5.1f deg   " % (
            gx, gy, gz, ax, ay, az, temp, tilt), end="", flush=True)
        time.sleep(0.1)
except KeyboardInterrupt:
    print()
