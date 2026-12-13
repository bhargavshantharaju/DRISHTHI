# DRISHTI — Problem Statement Traceability (STARFORGE 2026 HW-1)

Date: 2026-12-12
Status: Problem statement document NOT found in repository.

## Summary of findings

A search of the repository (`docs/`, markdown, PDF, text, YAML, Python) found **no STARFORGE 2026 HW-1 problem statement document** and **no STARFORGE/competition/bandwidth-cap specification**. The only bandwidth-related references in the project are general design notes ("send semantics, not pixels", bandwidth-bounded JPEG preview) with no numerical cap.

Therefore every numerical requirement below (bandwidth cap, packet-loss tolerance, latency budget, required frame rate, etc.) is marked:

> **NOT FOUND — USER INPUT REQUIRED**

Do not claim compliance with any competition limit until the official limit is provided and the system has been tested against it.

The system is deliberately designed around a **configurable bandwidth budget** so the official cap can be inserted later without code changes.

---

## Requirement traceability

| # | Requirement (quoted / paraphrased) | Interpretation | Implementation module | Acceptance test | Status |
|---|---|---|---|---|---|
| R1 | Human operator teleoperates the rover. | Ground station sends drive commands; rover acts on them. Human retains control. | Ground station dashboard + ESP32 motor firmware + command watchdog | Operator issues drive command; motors respond; stop when released. | NOT TESTED |
| R2 | System is Level 2 assisted teleoperation, NOT autonomous navigation. | No autonomous motor movement; perception is advisory only. | All perception modules + navigation panel | No motor commands originate from perception. | NOT TESTED |
| R3 | Send semantics, not pixels. Bandwidth-capped link. | Onboard processing; transmit compact telemetry (36-sector LiDAR, detections, IMU, GNSS), not raw scans/full video. | `pi/network/bandwidth_manager.py`, `pi/network/network_monitor.py`, perception manager | Measured uplink/downlink below configured cap. | NOT TESTED |
| R4 | Full-resolution camera frames remain onboard by default. | Raw video not streamed unless explicitly requested as diagnostic. | Camera service + MJPEG stream endpoint (opt-in) | No continuous full-res video on constrained link. | NOT TESTED |
| R5 | 36-sector LiDAR telemetry. | Compact sector summary (min distance, validity, count, state) transmitted. | LiDAR processor + bandwidth manager | 36-sector array received by ground station. | NOT TESTED |
| R6 | Obstacle cluster summaries transmitted. | Compact cluster list (id, centre, min distance, extent, point count). | LiDAR clustering + bandwidth manager | Clusters received; match onboard processing. | NOT TESTED |
| R7 | Object detection telemetry (class, track ID, confidence, position, distance if calibrated). | MobileNet SSD runs onboard; only semantic detection info transmitted. | Object detection + fusion + bandwidth manager | Detections received; no raw video. | NOT TESTED |
| R8 | IMU telemetry (accel, gyro, tilt, yaw rate). | MPU6050 read locally; compact summary transmitted. | ESP32 firmware + bandwidth manager | IMU values received; no claim of drift-free heading. | NOT TESTED |
| R9 | GNSS telemetry (lat, lon, speed, course, fix quality, timestamp). | NEO-6M parsed locally; compact position record transmitted. | ESP32 firmware + bandwidth manager | Position record received; not raw NMEA stream. | NOT TESTED |
| R10 | Compact drive commands (seq, timestamp, linear, angular, deadman, E-stop, validity). | Ground station → ESP32 over serial; watchdog + E-stop. | Command protocol + ESP32 firmware | Commands executed; stale commands rejected; E-stop overrides. | NOT TESTED |
| R11 | E-stop overrides all drive commands. | Hardware/software E-stop takes precedence. | ESP32 firmware | E-stop active → motors stop regardless of commands. | NOT TESTED |
| R12 | Command watchdog stops motors if no command within timeout. | Prevents runaway on link loss. | ESP32 firmware | Motors stop after watchdog expiry. | NOT TESTED |
| R13 | Default state: motors disabled. | No autonomous movement at boot. | ESP32 firmware | Motors off at power-on until valid command + deadman. | NOT TESTED |
| R14 | Bandwidth manager with priority classes + token-bucket rate control. | Safety/critical traffic prioritised; video suppressed first under load. | `pi/network/bandwidth_manager.py` | Critical messages delivered under load; video deferred. | NOT TESTED |
| R15 | Bandwidth utilisation measured (uplink/downlink, payload vs total, rates, budget %). | Actual instrumentation, not estimates. | `pi/network/network_monitor.py` | Dashboard shows real-time utilisation vs cap. | NOT TESTED |
| R16 | Camera preview configurable (size, quality, FPS, duration) and counted in budget. | Preview is opt-in diagnostic; bytes counted. | Camera service + bandwidth manager | Preview traffic measured and subject to cap. | NOT TESTED |
| R17 | Internal USB serial traffic NOT counted as radio-link traffic. | Separate accounting for Pi↔ESP32 vs Pi↔ground station. | `pi/network/network_monitor.py` | Separate counters for serial vs network. | NOT TESTED |
| R18 | Graceful degradation under bandwidth constraint. | Suppress video → reduce telemetry rate → preserve drive/safety. | bandwidth manager + perception manager | System degrades, does not drop safety traffic. | NOT TESTED |
| R19 | Network-degradation testing (cap, below cap, latency, loss, loss recovery). | Reproducible experiments with controlled shaping. | Test scripts + `tc` (if available) | Controllable at cap; fails safely when lost. | NOT TESTED |
| R20 | Calibration state honest (`calibrated = false` until physically validated). | No fabricated calibration values. | Fusion + calibration tools | `fusion_calibrated` false until real calibration. | PASS (current state) |

---

## Bandwidth cap status

| Item | Value |
|---|---|
| Official competition bandwidth cap | **NOT FOUND — USER INPUT REQUIRED** |
| Packet-loss tolerance | NOT FOUND — USER INPUT REQUIRED |
| Latency budget | NOT FOUND — USER INPUT REQUIRED |
| Required frame/command rate | NOT FOUND — USER INPUT REQUIRED |
| Communication directions | Ground station ↔ Pi (Wi-Fi/Ethernet); Pi ↔ ESP32 (USB serial) |

---

## Configurable bandwidth budget

A `config/bandwidth.yaml` file is provided (created in this session) so the official cap can be inserted without code changes. The bandwidth manager reads this at startup. Until the user provides the official cap, the system runs in **measurement-only mode** and reports utilisation but does not claim compliance.

**Do not mark any bandwidth compliance test as PASSED until the official cap is supplied and the system is tested against it.**

---

## Related existing documentation (preserved, secondary priority)

- `docs/PERCEPTION_HARDWARE_DISCOVERY.md` — detected hardware (YDLIDAR X2, Lenovo webcam).
- `docs/LIDAR_MAPPING_AND_SLAM.md` — local ICP mapping (advisory, not global SLAM).
- `docs/CAMERA_AND_OBJECT_DETECTION.md` — MobileNet SSD onboard detection.
- `docs/SENSOR_FUSION.md` — camera–LiDAR fusion (uncalibrated).
- `docs/TIMESTAMP_SYNCHRONISATION.md` — timestamp pairing.
- `docs/CALIBRATION_PROCEDURE.md` / `docs/CALIBRATION_RESULTS.md` — calibration (secondary).
- `docs/TEST_RESULTS.md` — prior perception test results.

These are preserved and remain available; calibration/mapping/fusion are **not** the primary objective of this session.
