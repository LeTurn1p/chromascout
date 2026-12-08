<p align="center"><img src="docs/logo.png" alt="ChromaScout – Autonomous Rover" width="420"></p>

**ChromaScout** is an autonomous rover built on a GoPiGo3 and a Raspberry Pi 5. It explores a room with a
lidar, builds a SLAM map, finds a coloured object with its camera and stops in front of it. Saved maps are
recognised from a single lidar scan, so the robot knows where it is when it is switched on again.
Everything runs on the Pi: no laptop or cloud service is needed, just a browser on the same network.

![Dashboard](docs/dashboard.jpg)
<sub>The dashboard with the simulated robot (`tests/sim/demo_robot.py`) mapping the test flat.</sub>

## What it does

- **Autonomous mapping (AUTO).** Drives ahead and turns at obstacles; when the map stops growing it plans a
  route to the nearest unmapped edge. When nothing is left to explore it drives back to where it started.
- **Find object.** Colour detection on the camera; sightings are placed on the map with the lidar distance and
  kept as waypoints. The robot drives to the object, or to its waypoint, or explores / patrols until it sees it.
- **Go to a point** clicked on the map, along an A\* route that is re-planned around new obstacles.
- **Place recognition.** At start-up the robot finds its pose on the saved maps (coarse-to-fine search,
  branch-and-bound style) and continues the old map instead of starting a new one.
- **Safety in every mode.** No driving forward into anything the lidar or the low front distance sensor sees,
  no spinning on the spot with an obstacle inside the turning circle, motors stop when the robot is picked up,
  when the lidar data stops or when the browser goes silent.
- **Dashboard.** Live map, lidar, camera views and HUDs, mission modes, map save / load / recognise, robot
  START / STOP. Works on a phone. Saved maps can be viewed while the robot is off.

## Hardware

| Part | Function |
|---|---|
| Base | Dexter Industries GoPiGo3 (motors, encoders, battery voltage over SPI) |
| Computer | Raspberry Pi 5, 8 GB |
| Lidar | YDLIDAR X4-Pro, 360°, 8 scans/s (own power supply: it draws up to 1 A when it starts) |
| Camera | Raspberry Pi Camera Module 3 Wide NoIR (1280×720 @ 30 fps, full 102° view) |
| Gyro | Grove 6-axis IMU, LSM6DS3 (heading; turning is measured, not guessed from wheel slip) |
| Low front sensor | Dexter Distance Sensor, VL53L0X laser time-of-flight (obstacles under the lidar) |
| Battery | 3S Li-ion, 11.1 V, 3 Ah |

## How it fits together

```mermaid
flowchart LR
    subgraph Browser
        D[Dashboard<br/>React + TypeScript]
    end
    subgraph Pi["Raspberry Pi 5"]
        H[robot_hub.py<br/>always on, port 5000]
        C[camera_stream.py<br/>video + colour detection]
        B[gopigo_udp.py<br/>motors, encoders, gyro,<br/>distance sensor]
        subgraph Docker["Docker: ROS 2 Jazzy"]
            L[YDLIDAR driver] -->|/scan| S[slam_toolbox]
            G[gopigo_node.py<br/>odometry] -->|/odom, TF| S
            W[web_node.py<br/>the robot's brain + API]
            L -->|/scan| W
            S -->|/map, pose| W
            W -->|/cmd_vel| G
        end
    end
    D <-->|HTTP| H
    H <-->|/api| W
    H -->|start / stop| Docker
    G <-->|UDP| B
    C -->|object in the picture| W
    C -->|MJPEG video| D
```

- **`robot_hub.py`** starts with the Pi (systemd). It serves the dashboard, starts and stops the robot and
  passes `/api` calls to `web_node.py` over kept-open connections, gzip-compressed for the Wi-Fi.
- **`web_node.py`** is the robot's brain: driving modes, safety rules, path following, object waypoints, map
  saving and recognition. The `Controller` class has no ROS in it, so it is tested without the robot.
- **`gopigo_udp.py`** is the only program that touches the GoPiGo3 board. It runs outside the container
  (the board's library needs the Pi's own Python) and talks to `gopigo_node.py` over local UDP; a watchdog
  stops the motors if commands stop coming.

## Repository

| Folder | Content |
|---|---|
| `robot/` | Everything that runs on the robot (copy or clone this repository to the Pi) |
| `robot/settings.yaml` | All adjustable values in one place, checked at start-up (`python3 robot/settings.py`) |
| `robot/dashboard/` | The built dashboard (made from `dashboard/` with `npm run build`) |
| `dashboard/` | Dashboard source: React, TypeScript, Tailwind, Vite |
| `tests/` | Unit tests (pytest) and driving scenarios in a simulated flat (`tests/sim/`) |
| `tools/` | Small hardware check tools |
| `docs/` | Logo and screenshots |

| `robot/` File | Runs | Does |
|---|---|---|
| `robot_hub.py` | Pi, system Python, service `robot-hub` | Dashboard, robot START / STOP, saved maps while off |
| `robot.sh` | Pi | Starts the parts below and the container; one log folder per run |
| `gopigo_udp.py` | Pi, venv | Motors (soft start), encoders, battery, gyro, low sensors |
| `gyro.py`, `low_sensors.py` | Pi, venv | Gyro driver; distance / ultrasonic sensor reader |
| `camera_stream.py` | Pi, system Python | MJPEG stream (port 8080), colour detection |
| `health_log.py` | Pi | Voltage, temperature and throttling log, survives a power cut |
| `robot.launch.py` | container | Lidar driver, odometry, slam_toolbox, web node (and Foxglove if enabled) |
| `gopigo_node.py` | container | Wheel odometry with the gyro heading, `/cmd_vel` to the motors |
| `web_node.py` | container | Modes, safety, maps, object waypoints, web API (port 5001) |
| `navigation.py` | container | A\* path planning, unmapped edges, path following |
| `place_recognition.py` | container | Finds the robot on a saved map from one scan |
| `Dockerfile`, `slam.yaml`, `ydlidar.yaml` | container | Image, SLAM and lidar settings |

## Setting up the robot

On Raspberry Pi OS (64-bit) with Docker installed, the GoPiGo3 library working and the lidar on USB:

```sh
git clone <this repository> ~/chromascout && cd ~/chromascout
python3 -m venv venv && venv/bin/pip install -r requirements-pi.txt      # motor bridge
sudo apt install -y python3-picamera2 python3-opencv python3-yaml python3-numpy
docker build -t robot-slam robot/                                          # ROS 2 image (once)
nano robot/settings.yaml                                                   # sensor positions, lidar port, ...
python3 robot/settings.py                                                  # checks the file
bash robot/install_hub.sh                                                  # dashboard starts with the Pi
```

Then open `http://ROBOT-IP:5000` and press **START**. On the Pi 5 the GoPiGo3 board also needs GPIO 23 held
high (our `gopigo3-keepalive` service does that).

Saved maps go to `robot/maps/` and run logs to `robot/logs/` (`logs/latest` is the newest run).

## Tests

```sh
pip install -r requirements-dev.txt
pytest                                  # 34 unit tests: settings, safety rules, planning, recognition, web parts
python3 tests/sim/scenarios.py          # 17 driving scenarios in the simulated flat
cd dashboard && npm install && npm test # dashboard unit tests
```

The scenarios drive the real `Controller` in a simulated flat with a 360-ray lidar, a simple SLAM, low
obstacles that only the distance sensor sees and a rectangular robot body that can hit corners when it turns.
Each checks for zero collisions and the result: arriving at the goal, mapping the whole flat and driving back
home, stopping in front of the object. With simulated time, 35 minutes of driving run in under a minute.

| Scenario group | Checks |
|---|---|
| go-to | room to room, blocked door (uses the other one), chair not on the map, unreachable goal |
| find | unknown flat, known waypoint, wrong waypoint |
| auto | both exploration styles map 100 % and return to the start |
| low | stopping at a shoe, routing round a box, AUTO with four low obstacles |
| turn | starting with the nose, side or back against a wall, in a corner |

To run the dashboard without hardware: `python3 tests/sim/demo_robot.py` and `python3 robot/robot_hub.py`,
then open `http://localhost:5000`.

## Performance work

The Pi runs the lidar driver, SLAM, the camera and the web servers at the same time, so the Python side is
kept light. Measured on a development PC (the Pi 5 is slower, the ratios are what matter):

| | Before | After | How |
|---|---|---|---|
| Dashboard request through the hub | 44 ms | 0.7 ms | Nagle's algorithm off: headers and body no longer wait for a delayed ACK |
| Colour detection, 1280×720 frame | 6.8 ms | 1.5 ms | Detection on a 320-px copy; JPEGs made only while someone watches |
| One 720-point lidar scan | 0.37 ms | 0.08 ms | numpy instead of a Python loop; safety checks ~10× faster too |
| Place recognition, 60×40 m map | 51 s | 0.8 s | Coarse-to-fine search with upper bounds, parallel threads |
| Dashboard scripts + styles | 542 kB | 140 kB | Unused components removed, gzip (fonts are now bundled too, so it works offline) |
| State message (~9 times a second) | 22 kB | 4.7 kB | Unused fields removed, compact JSON, gzip |

## Settings

Everything adjustable is in `robot/settings.yaml`, with a comment on each value: robot size and calibration,
motor soft start, gyro, lidar and sensor positions, camera and object colour, speeds, AUTO and Find behaviour,
map recognition thresholds. A typo or a wrong kind of value stops the start with a clear message instead of
being ignored. SLAM's own tuning is in `robot/slam.yaml`.
