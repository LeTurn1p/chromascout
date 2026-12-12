#!/usr/bin/env python3
"""
low_sensors.py - the low front sensors (below the lidar), read by gopigo_udp.py.

    Dexter Grove Ultrasonic Sensor  -> GoPiGo3 port AD1 or AD2 (the GoPiGo3 board measures it itself)
    Dexter Distance Sensor (VL53L0X laser time-of-flight) -> a Grove I2C port (next to the gyro, address 0x29)

Settings: settings.yaml group "low_sensors" (ultrasonic_port: AD1 / AD2 / "", distance_sensor: true / false).
The distance sensor needs (in the venv):  pip install adafruit-circuitpython-vl53l0x adafruit-extended-bus

Test alone (robot.sh NOT running):   python3 low_sensors.py
"""
import threading
import time

try:
    from gyro import I2C_LOCK  # the gyro is on the same I2C bus: take turns
except Exception:
    I2C_LOCK = threading.Lock()

MIN_MM = 15                 # anything closer is a bad reading
TOF_OUT_OF_RANGE_MM = 8000  # the VL53L0X answers ~8190 when it sees nothing


class LowSensors:
    def __init__(self, gpg, ultrasonic_port="", distance_sensor=False, max_range_m=1.2, log=print):
        self.gpg = gpg
        self.max_mm = int(max_range_m * 1000)
        self.us = None          # (mm or None, time)
        self.tof = None
        self.us_port = None
        self._stop = threading.Event()
        if ultrasonic_port:
            port = {"AD1": gpg.GROVE_1, "AD2": gpg.GROVE_2}.get(str(ultrasonic_port).upper())
            if port is None:
                log("[low] Unknown ultrasonic port %r (use AD1 or AD2)" % ultrasonic_port)
            else:
                try:
                    gpg.set_grove_type(port, gpg.GROVE_TYPE.US)
                    self.us_port = port
                    log("[low] Ultrasonic sensor on %s" % ultrasonic_port)
                except Exception as e:
                    log("[low] Ultrasonic sensor not available: %s" % e)
        if distance_sensor:
            threading.Thread(target=self._tof_loop, args=(log,), daemon=True).start()

    # ---- ultrasonic: one quick SPI read, call it from the main loop (~10 times a second)
    def read_ultrasonic(self):
        if self.us_port is None:
            return
        try:
            mm = int(self.gpg.get_grove_value(self.us_port))
        except Exception:
            return                                      # no echo yet / timeout: keep the last value
        self.us = (mm if MIN_MM <= mm <= self.max_mm else None, time.time())

    # ---- laser distance sensor: own thread, continuous mode (~30 readings a second)
    def _tof_loop(self, log):
        try:
            import adafruit_vl53l0x
            from adafruit_extended_bus import ExtendedI2C
            with I2C_LOCK:
                sensor = adafruit_vl53l0x.VL53L0X(ExtendedI2C(1))
                sensor.measurement_timing_budget = 33000
                sensor.start_continuous()
            log("[low] Distance sensor (VL53L0X) ok")
        except ImportError:
            log("[low] Distance sensor disabled: pip install adafruit-circuitpython-vl53l0x adafruit-extended-bus")
            return
        except Exception as e:
            log("[low] Distance sensor not available: %s" % e)
            return
        errors = 0
        while not self._stop.is_set():
            try:
                with I2C_LOCK:
                    mm = int(sensor.range)
                errors = 0
            except Exception as e:
                errors += 1
                if errors == 20:
                    log("[low] Distance sensor keeps failing: %s" % e)
                time.sleep(0.05)
                continue
            ok = MIN_MM <= mm < min(TOF_OUT_OF_RANGE_MM, self.max_mm)
            self.tof = (mm if ok else None, time.time())
            time.sleep(0.06)                            # ~15 readings a second: leaves the bus to the gyro

    def values(self, max_age=0.5):
        """{"us": mm or None, "tof": mm or None} - None also when the reading is old or the sensor is missing."""
        now = time.time()
        out = {}
        for name, v in (("us", self.us), ("tof", self.tof)):
            out[name] = v[0] if (v is not None and now - v[1] < max_age) else None
        return out

    def snapshot(self, max_age=0.5):
        """({"us": mm or None, "tof": mm or None}, {"us": alive, "tof": alive}) from one read of each sensor."""
        now = time.time()
        vals, alive = {}, {}
        for name, v in (("us", self.us), ("tof", self.tof)):
            alive[name] = v is not None and now - v[1] < max_age
            vals[name] = v[0] if alive[name] else None
        return vals, alive

    def alive(self, max_age=0.5):
        """{"us": bool, "tof": bool}: the sensor answered lately (also when it saw nothing in range)."""
        now = time.time()
        return {name: v is not None and now - v[1] < max_age for name, v in (("us", self.us), ("tof", self.tof))}

    def close(self):
        self._stop.set()


if __name__ == "__main__":
    import easygopigo3 as gpg3

    import settings
    cfg = settings.load()["low_sensors"]
    g = gpg3.EasyGoPiGo3()
    low = LowSensors(g, cfg["ultrasonic_port"], cfg["distance_sensor"], cfg["max_range_m"])
    print("Readings in mm (- = nothing in range). Ctrl+C stops.")
    try:
        while True:
            low.read_ultrasonic()
            v = low.values()
            us, tof = v["us"] or "-", v["tof"] or "-"
            print("\rultrasonic %6s   distance sensor %6s   " % (us, tof), end="", flush=True)
            time.sleep(0.1)
    except KeyboardInterrupt:
        print()
        low.close()
