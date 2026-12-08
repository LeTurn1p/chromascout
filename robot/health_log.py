#!/usr/bin/env python3
"""
health_log.py - writes one line every few seconds about the state of the Pi and the robot, so that
after a crash or a sudden power loss the last lines show what was happening.

    14:05:31  throttled=0x0  temp=58.2C  load=1.85  mem_free=5120MB  battery=11.84V  mode=auto
    14:05:36  throttled=0x50005 UNDERVOLTAGE-NOW  ...

Every line is forced onto the SD card at once (fsync), so it survives a power cut.
The last line is "STOPPED NORMALLY" when robot.sh was stopped properly; if it is missing,
the run ended in a crash or a power loss.

Started by robot.sh:   python3 health_log.py LOGFILE
"""
import json
import os
import signal
import subprocess
import sys
import time
import urllib.request

EVERY_S = 1.0

# vcgencmd get_throttled bits
BITS = {0: "UNDERVOLTAGE-NOW", 1: "FREQ-CAPPED-NOW", 2: "THROTTLED-NOW", 3: "TEMP-LIMIT-NOW",
        16: "undervoltage-since-boot", 18: "throttled-since-boot"}


def run(cmd):
    try:
        return subprocess.run(cmd, capture_output=True, text=True, timeout=2).stdout.strip()
    except Exception:
        return ""


def throttled():
    out = run(["vcgencmd", "get_throttled"])            # "throttled=0x50000"
    try:
        val = int(out.split("=")[1], 16)
    except Exception:
        return "throttled=?"
    flags = [name for bit, name in BITS.items() if val & (1 << bit)]
    return "throttled=0x%X%s" % (val, (" " + ",".join(flags)) if flags else "")


def temp():
    try:
        return "temp=%.1fC" % (int(open("/sys/class/thermal/thermal_zone0/temp").read()) / 1000.0)
    except Exception:
        return "temp=?"


def pmic_temp():
    out = run(["vcgencmd", "measure_temp", "pmic"])         # "temp=52.3'C"
    try:
        return "pmic=%.1fC" % float(out.split("=")[1].split("'")[0])
    except Exception:
        return "pmic=?"


def ext5v():
    out = run(["vcgencmd", "pmic_read_adc", "EXT5V_V"])     # "EXT5V_V volt(24)=5.10840000V"
    try:
        return "5V=%.3fV" % float(out.split("=")[1].strip().rstrip("V"))
    except Exception:
        return "5V=?"


def load_mem():
    try:
        with open("/proc/loadavg") as f:
            load = f.read().split()[0]
    except Exception:
        load = "?"
    free = "?"
    try:
        with open("/proc/meminfo") as f:
            for line in f:
                if line.startswith("MemAvailable:"):
                    free = "%d" % (int(line.split()[1]) // 1024)
    except Exception:
        pass
    return "load=%s  mem_free=%sMB" % (load, free)


def robot(port):
    """Battery and mode from the dashboard's own state (only while the container is running)."""
    try:
        with urllib.request.urlopen("http://127.0.0.1:%d/api/state" % port, timeout=1.0) as r:
            st = json.loads(r.read().decode())
        volt = st.get("volt")
        return "battery=%s  mode=%s%s" % ("%.2fV" % volt if isinstance(volt, (int, float)) else "?",
                                          st.get("mode", "?"), "  LIFTED" if st.get("lifted") else "")
    except Exception:
        return "battery=?  mode=(web page not running)"


def main():
    path = sys.argv[1] if len(sys.argv) > 1 else "health.log"
    try:
        import settings
        port = int(settings.get("web.internal_port"))
    except Exception:
        port = 5000
    f = open(path, "a")  # noqa: SIM115 - stays open for the whole run, closed in stop()

    def write(line):
        f.write(time.strftime("%H:%M:%S") + "  " + line + "\n")
        f.flush()
        os.fsync(f.fileno())                             # onto the SD card now, not "sometime later"

    def stop(*_):
        write("STOPPED NORMALLY")
        f.close()
        sys.exit(0)

    signal.signal(signal.SIGTERM, stop)
    signal.signal(signal.SIGINT, stop)
    write("START %s" % time.strftime("%Y-%m-%d"))
    while True:
        write("  ".join([throttled(), ext5v(), temp(), pmic_temp(), load_mem(), robot(port)]))
        time.sleep(EVERY_S)


if __name__ == "__main__":
    main()
