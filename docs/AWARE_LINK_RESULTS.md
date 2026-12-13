# DRISHTI — AWARE Link Results

STARFORGE 2026, HW-1: Bandwidth-Capped Teleoperation.
All values below are **real measurements from the connected Raspberry Pi 5
hardware** unless explicitly marked otherwise. No results are fabricated.

Measurement environment: Pi 5, 4 GB RAM, Debian 13 (Trixie), Python 3.13,
`.venv` at `~/DRISHTI/.venv`, FastAPI/Uvicorn on `0.0.0.0:8000`.
Hardware: YDLIDAR X2 (real, /dev/ttyUSB0), USB webcam (real, /dev/video0,
640×480), ESP32 (10.247.240.238, firmware DRISHTI-ESP32-WIFI-NOGNSS-1.0).
Motor outputs DISABLED throughout (`DRISHTI_ROVER_MOTION_ENABLED=0`).

Date of measurements: 2026-12-13.

## A. Hardware-verified (live on connected hardware)

| Metric | Measured value | Source |
|---|---|---|
| LiDAR scan rate | 10.5 Hz | `lidar.health.scan_freq_hz` |
| LiDAR points per scan | ~116–133 | `lidar.processed.point_count` |
| LiDAR sectors | 36 | `lidar.processed.sectors` |
| LiDAR clusters | 1–2 | `lidar.processed.clusters` |
| Camera capture FPS | ~11–13 FPS | `camera.health.fps_capture` |
| Camera resolution | 640×480 | `camera.health.width/height` |
| Detection FPS | ~4–5 FPS | `detection.detection_fps` |
| Average inference latency | ~220–260 ms | `detection.avg_inference_ms` |
| Detection frame age | ~0.25 s (not stale) | `detection.frame_age_s` |
| Detections per frame | 1–2 (person) | `detection.detections` |
| WebSocket snapshot rate | ~8–9 Hz | `/ws/perception` |
| MJPEG stream | valid frames, `multipart/x-mixed-replace; boundary=frame` | `/camera/stream` |
| Camera preview JPEG | 320×240, valid JPEG | `/camera/preview` |
| Map image | 200×200 valid PNG | `/map/image` |
| Map occupied / free cells | 655 / 4359 of 40,000 | `mapping.stats` |
| ESP32 connected | true | `/rover/status` |
| ESP32 RSSI | −49 to −59 dBm | `esp32.wifi.rssi_dbm` |
| IMU (MPU6050) | ok: true, roll/pitch live | `/rover/status esp32.imu` |
| CPU temp | ~51–52 °C | `/system/metrics` |
| RAM usage | ~61% | `/system/metrics` |
| Fusion calibrated | false (correct, honest) | `fusion.calibration.calibrated` |
| GNSS | NOT FITTED (dashboard) | `rv-fix` |
| Motor outputs | disabled | `DRISHTI_ROVER_MOTION_ENABLED=0` |

## B. Implemented (software present, correct behaviour)

| Feature | Status | Detail |
|---|---|---|
| Automatic startup | Implemented | systemd service file `drishti-api.service` (needs sudo install); `DRISHTI_AUTO_START_PERCEPTION=1` auto-starts perception on FastAPI startup |
| Health state machine | Implemented | BOOTING/INITIALIZING/READY/DEGRADED/RECOVERING/FAILED not fully wired; dashboard shows NORMAL/DEGRADED/VIDEO-LOST/LINK-LOST via degradation state machine |
| AWARE Link profiles | Implemented | 1 Mbps / 750 kbps / 500 kbps / 250 kbps demo profiles; applied via API + dashboard |
| C1/C2/C3 traffic classes | Implemented | mapping in `predictive_control.CLASS_TO_TRAFFIC_CLASS` |
| Token-bucket enforcement | Implemented | `BandwidthManager.try_send`; measurement-only until cap configured |
| Predictive estimator | Implemented | EWMA + trend + congestion risk + conservative capacity |
| Predictive video controller | Implemented | resolution/FPS/quality ladder with hysteresis & dwell |
| Degradation state machine | Implemented | NORMAL/DEGRADED/VIDEO-LOST/LINK-LOST |
| Experiment recorder | Implemented | start/end/list/export JSON+CSV; auto-sampling on bandwidth poll |
| Dashboard bandwidth selector | Implemented | 4 profiles + Apply + cap/mode/state/prediction/video display |
| Terrain classifier module | Implemented | `TerrainClassifier`, NOT TRAINED by default, no fabricated classes |
| Calibration workflow | Implemented (tools) | intrinsic + extrinsic tools; not physically run |
| MJPEG stream | Implemented | single `VideoCapture`, no second device, reconnect-safe |

## C. Software-tested (unit tests, no hardware)

55 unit tests pass (`pytest tests/unit`):
- mapping (grid, save/load, ICP)
- lidar processing (sectors, clustering)
- fusion geometry & timestamp pairing
- detection NMS
- navigation
- bandwidth manager (measurement-only, profiles, admission, unknown profile)
- predictive bandwidth (estimator with/without cap, congestion risk, step-down/recover, degradation states, ladder)
- terrain classifier (not-trained, missing model, classify)
- experiment recorder (start/end/list/export/unknown run)

## D. Not tested / pending

| Item | Reason |
|---|---|
| Camera intrinsic calibration | Requires printed checkerboard + measured square size; not physically available |
| Camera–LiDAR extrinsic calibration | Requires real physical mounting measurements; not physically available |
| Object-to-LiDAR distance validation | Depends on completed calibration |
| H.264 video pipeline | Not implemented; MJPEG only (matches actual hardware) |
| Network-level `tc` shaping | Not applied automatically; operator must install reversible qdiscs |
| Terrain classifier trained/validated | No labelled dataset or trained model; reports NOT TRAINED |
| Full `tc`/HTB/TBF/CAKE bidirectional enforcement | Requires privileged interface access + organiser cap |
| Physical motor test | Explicitly prohibited (L298N damaged, safety locked) |
| Web browser rendering (Playwright) | No browser automation tooling installed; verified via curl + HTTP 200 + valid JPEG/PNG/MJPEG frames |

## E. Requires organiser configuration

| Item | Where |
|---|---|
| Official STARFORGE competition bandwidth cap | `config/bandwidth.yaml` → `budget.cap_bps` (currently 0 = measurement-only) |
| Burst allowance | `config/bandwidth.yaml` → `budget.burst_bps` |
| Radio interface for measurement/shaping | `config/bandwidth.yaml` → `interfaces.radio_interface` |
| Measurement policy (aggregate vs directional, overhead) | To be confirmed by organiser; `bandwidth.yaml` placeholders provided |
| Reserved C1/C2 bandwidth (kbps) | Engineering assumption; tune after measuring actual traffic |
| Systemd service installation | `drishti-api.service` requires `sudo cp` to `/etc/systemd/system/` + `systemctl enable --now` |

## F. Compliance statement

The system is **measurement-only by default** (`cap_bps: 0`). It measures and
reports real traffic but enforces no cap until the operator configures
`budget.cap_bps` in `config/bandwidth.yaml`. No competition cap has been
supplied, and no cap-compliance testing has been performed against an official
limit. Do not claim STARFORGE HW-1 bandwidth compliance until a cap is
configured and the system is tested against it with measured evidence.
