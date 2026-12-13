# DRISHTI Rover

DRISHTI is a Raspberry Pi rover perception and assisted-teleoperation project.
The Pi collects LiDAR, camera, and ESP32 telemetry, performs perception locally,
and serves a live dashboard and compact telemetry over HTTP/WebSocket. AWARE
Link provides bandwidth measurement and control profiles for the constrained
teleoperation link.

## Architecture

- **Pi API and perception:** FastAPI application in `src/drishti/` integrates
  the drivers and services in `pi/`. It supports YDLIDAR X2 scans, USB camera
  capture, MobileNet SSD object detection, occupancy mapping, sensor fusion,
  and navigation assistance.
- **Dashboard:** `dashboard/index.html` is served by the API at `/dashboard`.
  The active dashboard includes the AWARE Link live network panel and profile
  controls.
- **AWARE Link:** `pi/network/` implements bandwidth accounting, live link
  monitoring, traffic profiles, predictive video adaptation, degradation
  reporting, and experiment recording. Its API routes are in
  `pi/api/perception_api.py`; the architecture and limits are documented in
  `docs/AWARE_LINK_ARCHITECTURE.md`.
- **ESP32 firmware:** `firmware/` contains Arduino/PlatformIO firmware for
  motor control, IMU/GNSS telemetry, watchdog, and emergency-stop handling.
- **ROS 2 (optional):** `ros2_ws/src/` contains calibration, fusion, mapping,
  and SLAM packages.
- **YDLIDAR SDK:** `third_party/YDLidar-SDK` is an upstream Git submodule.

The demo bandwidth profiles are internal test values, not verified competition
limits. The official bandwidth cap and measurement policy must be configured
before making any compliance claim. Sensor fusion is not calibrated until the
physical calibration procedure has been completed.

## Hardware and software

The primary target is a Raspberry Pi 5 running Linux, with a YDLIDAR X2, USB
camera, and ESP32 rover controller. Python 3.11 or newer is recommended. LiDAR
hardware, camera access, and ESP32 serial access are needed for hardware tests;
the unit tests do not require rover hardware.

## Setup on the Raspberry Pi

The launch scripts expect this checkout at `$HOME/DRISHTI`.

```bash
git clone --recurse-submodules \
  https://github.com/bhargavshantharaju/DRISHTHI.git "$HOME/DRISHTI"
cd "$HOME/DRISHTI"

# Build prerequisites for the YDLIDAR Python bindings
sudo apt install build-essential cmake swig python3-dev

python3 -m venv .venv
source .venv/bin/activate
python -m pip install --upgrade pip
python -m pip install -r requirements.txt
python -m pip install -e ./third_party/YDLidar-SDK

# Optional local settings; never commit the resulting .env file.
cp pi/.env.example .env
```

Before starting the rover, review `.env` and `config/*.yaml` for the local
serial-device paths, camera, network interface, and bandwidth cap. The example
uses `/dev/ttyUSB0` as a generic LiDAR fallback; stable `/dev/serial/by-id/`
paths can be configured on each robot. The hostapd template contains a
deliberate placeholder password that must be replaced before use.

Start the API and perception services on the rover:

```bash
./run-api.sh
```

The API listens on port `8000`; open `http://<rover-address>:8000/dashboard`.
`run-api.sh` enables perception auto-start and keeps rover motion software-
locked by default. Keep the motion lock in place until the hardware and safety
interlocks have been reviewed.

## Firmware and ROS 2

To build the ESP32 firmware, install PlatformIO and run `pio run` from
`firmware/`. Flashing firmware is a separate hardware operation; do not flash
the rover without reviewing the safety configuration.

ROS 2 is optional and requires a compatible ROS 2 distribution and its package
dependencies. Source `ros2-shell.sh` in a ROS-enabled shell before building
`ros2_ws/`.

## Tests

Run the software unit tests from the project root:

```bash
python -m pytest tests/unit
```

Tests in `tests/hardware/` require connected sensors and are not part of the
hardware-independent unit-test run.

## Model and third-party licensing

The MobileNet SSD model and network definition in `models/vision/` are about
23.3 MB and are distributed from the upstream
[MobileNet-SSD project](https://github.com/chuanqi305/MobileNet-SSD). Its
upstream repository provides an MIT license, reproduced in
`models/vision/MODEL_LICENSE.txt`; see `models/vision/READ_ME.md` for
provenance, limitations, and checksums. The YDLIDAR SDK remains a separate
submodule with its upstream license.

## Generated and private files

Local `.env` files, backups, logs, LiDAR captures, generated maps/experiments,
Python environments, firmware build output, and caches are excluded by
`.gitignore`. Keep credentials and machine-specific runtime data out of Git.
