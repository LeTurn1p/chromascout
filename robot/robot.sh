#!/bin/bash
# robot.sh - starts the whole robot from ONE terminal:
#   1. motor bridge (gopigo_udp.py) in the background, with the venv Python
#   2. camera stream (camera_stream.py) in the background, with the system Python (picamera2)
#   3. ROS 2 container in the foreground: lidar + odometry + SLAM + web node (+ Foxglove bridge if enabled)
# Ctrl+C stops everything (also when the SSH connection closes).
#
# Logs: every run gets its own folder logs/YYYY-MM-DD_HH-MM-SS/ (the 10 newest are kept, logs/latest
# points to the newest):  ros.log (container: lidar, SLAM, web page), gopigo.log, camera.log,
# health.log (every 5 s: undervoltage, temperature, load, battery, mode - written straight to the SD card).
# If a run ended in a crash or a power loss, the next start says so and shows its last health lines.
#
# Normally started from the dashboard (robot_hub.py). By hand on the Pi:  ~/chromascout/robot/robot.sh

DIR="$(cd "$(dirname "$0")" && pwd)"
cd "$DIR" || exit 1
mkdir -p maps logs
KEEP_RUNS=10

# Python that has easygopigo3: the venv at the top of the repository (venv/), or VENV_PY=... to override
PY="${VENV_PY:-$DIR/../venv/bin/python3}"
[ -x "$PY" ] || PY="$(command -v python3)"

# Python that has picamera2: the system Python of Raspberry Pi OS, or CAM_PY=... to override
CAM_PY="${CAM_PY:-/usr/bin/python3}"

# settings.yaml must be readable by both Pythons before anything starts
for P in "$PY" "$CAM_PY"; do
    if ! "$P" "$DIR/settings.py"; then
        echo "[robot] Fix settings.yaml (or install PyYAML: venv 'pip install pyyaml', system 'sudo apt install python3-yaml')."
        exit 1
    fi
done
WEB_PORT="$("$PY" -c 'import settings; print(settings.get("web.port"))')"
WEB_INT_PORT="$("$PY" -c 'import settings; print(settings.get("web.internal_port"))')"
CAM_PORT="$("$PY" -c 'import settings; print(settings.get("camera.port"))')"
FOXGLOVE="$("$PY" -c 'import settings; print(settings.get("web.foxglove"))')"

# ---- logs: report how the previous run ended, then make a folder for this run
# shellcheck disable=SC2012  # run folders are named by date and time only
LAST="$(ls -1d logs/20*/ 2>/dev/null | tail -n 1)"
if [ -n "$LAST" ] && [ -f "$LAST/health.log" ] && ! grep -q "STOPPED NORMALLY" "$LAST/health.log"; then
    echo "[robot] NOTE: the previous run (${LAST%/}) did not stop normally - crash or power loss."
    echo "[robot] Its last health lines:"
    tail -n 4 "$LAST/health.log" | sed 's/^/    /'
    grep -h -i -E "error|exception|traceback|died|killed" "$LAST"/*.log 2>/dev/null | tail -n 5 | sed 's/^/    /'
    echo
fi
RUN="logs/$(date +%Y-%m-%d_%H-%M-%S)"
mkdir -p "$RUN"
ln -sfn "$(basename "$RUN")" logs/latest
export ROBOT_RUN_DIR="$DIR/$RUN"
# shellcheck disable=SC2012
ls -1d logs/20*/ 2>/dev/null | head -n -"$KEEP_RUNS" | xargs -r rm -rf       # keep the newest runs only

stamp() {      # adds the time in front of every line (bash built-in, no extra programs)
    while IFS= read -r line; do printf '%(%H:%M:%S)T %s\n' -1 "$line"; done
}

BRIDGE_PID=""
CAM_PID=""
HEALTH_PID=""
CLEANED=0
cleanup() {
    [ "$CLEANED" = 1 ] && return
    CLEANED=1
    echo
    echo "[robot] Stopping..."
    docker stop -t 5 slam >/dev/null 2>&1
    if [ -n "$CAM_PID" ] && kill -0 "$CAM_PID" 2>/dev/null; then
        kill "$CAM_PID" 2>/dev/null
        wait "$CAM_PID" 2>/dev/null
    fi
    if [ -n "$BRIDGE_PID" ] && kill -0 "$BRIDGE_PID" 2>/dev/null; then
        kill "$BRIDGE_PID" 2>/dev/null          # SIGTERM: the bridge stops the motors before it exits
        wait "$BRIDGE_PID" 2>/dev/null
    fi
    if [ -n "$HEALTH_PID" ] && kill -0 "$HEALTH_PID" 2>/dev/null; then
        kill "$HEALTH_PID" 2>/dev/null          # writes "STOPPED NORMALLY" = this run did not crash
        wait "$HEALTH_PID" 2>/dev/null
    fi
    sync
    echo "[robot] Everything stopped. Logs: $DIR/$RUN"
}
trap cleanup EXIT
trap 'exit 0' INT TERM HUP

# leftovers from an earlier run (they would keep the lidar, the motors or the ports busy)
pkill -f gopigo_udp.py 2>/dev/null
pkill -f camera_stream.py 2>/dev/null
pkill -f health_log.py 2>/dev/null
docker rm -f slam >/dev/null 2>&1
sleep 0.5

"$PY" -u "$DIR/health_log.py" "$RUN/health.log" > /dev/null 2>&1 &
HEALTH_PID=$!

echo "[robot] Starting the motor bridge ($PY)"
"$PY" -u "$DIR/gopigo_udp.py" > >(stamp > "$RUN/gopigo.log") 2>&1 &
BRIDGE_PID=$!
for i in $(seq 1 40); do                      # wait (max 20 s) until the gyro is calibrated and the bridge is ready:
    grep -q "Ready" "$RUN/gopigo.log" 2>/dev/null && break   # the lidar must not start spinning during it
    kill -0 "$BRIDGE_PID" 2>/dev/null || break
    sleep 0.5
done
if kill -0 "$BRIDGE_PID" 2>/dev/null; then
    grep "Ready" "$RUN/gopigo.log" || echo "[robot] Motor bridge is running (log: $RUN/gopigo.log)"
else
    echo "[robot] WARNING: the motor bridge did not start - the robot will not drive. Its log:"
    sed 's/^/    /' "$RUN/gopigo.log"
    BRIDGE_PID=""
fi

echo "[robot] Starting the camera ($CAM_PY)"
"$CAM_PY" -u "$DIR/camera_stream.py" > >(stamp > "$RUN/camera.log") 2>&1 &
CAM_PID=$!
sleep 2
if kill -0 "$CAM_PID" 2>/dev/null; then
    grep "Streaming" "$RUN/camera.log" || echo "[robot] Camera is starting (log: $RUN/camera.log)"
else
    echo "[robot] WARNING: the camera did not start (the robot works without it). Its log:"
    sed 's/^/    /' "$RUN/camera.log"
    CAM_PID=""
fi

IP="$(hostname -I 2>/dev/null | awk '{print $1}')"
if pgrep -f robot_hub.py >/dev/null; then
    echo "[robot] Dashboard:   http://${IP:-ROBOT-IP}:${WEB_PORT}"
else
    echo "[robot] Dashboard:   http://${IP:-ROBOT-IP}:${WEB_INT_PORT}   (robot_hub.py is not running)"
fi
[ "$FOXGLOVE" = "True" ] && echo "[robot] Foxglove:    ws://${IP:-ROBOT-IP}:8765"
echo "[robot] Camera:      http://${IP:-ROBOT-IP}:${CAM_PORT}/stream.mjpg"
echo "[robot] Logs:        $DIR/$RUN   (also: logs/latest)"
echo "[robot] Ctrl+C stops everything."
echo

TTY=""
[ -t 0 ] && [ -t 1 ] && TTY="-it"
# the container's output goes to the screen AND to ros.log (tee -i: Ctrl+C does not cut the log short)
docker run $TTY --rm --name slam --network host --ipc host --privileged \
    -e PYTHONDONTWRITEBYTECODE=1 -e ROBOT_RUN_DIR="/robot/$RUN" -v /dev:/dev -v "$DIR":/robot robot-slam 2>&1 | tee -i "$RUN/ros.log"
echo "[robot] Container exited (code ${PIPESTATUS[0]})" | tee -a "$RUN/ros.log"
