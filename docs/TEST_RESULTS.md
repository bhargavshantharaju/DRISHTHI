# DRISHTI — Test Results

Date: 2026-12-12
System: Raspberry Pi 5, 4 GB RAM, Debian 13 (trixie), Linux 6.18.65+rpt-rpi-2712
Python: 3.13.5 (venv `$HOME/DRISHTI/.venv`)
Status: Perception system RUNNING with real hardware (LiDAR + USB camera).

## Conventions

- **PASS** = test performed with real hardware / real data, requirement met.
- **FAIL** = test performed, requirement not met.
- **NOT TESTED** = not yet performed.

No simulated data is presented as real. Simulation mode is opt-in and clearly labelled; all results below use real sensor data.

---

## Test 1: Hardware detection — PASS

| Check | Result | Detail |
|-------|--------|--------|
| LiDAR detected | PASS | YDLIDAR X2, Silicon Labs CP2102 `10c4:ea60` |
| LiDAR device path | PASS | `/dev/serial/by-id/usb-Silicon_Labs_CP2102_USB_to_UART_Bridge_Controller_0001-if00-port0` → `/dev/ttyUSB0` |
| LiDAR serial perms | PASS | `root dialout`; user `venom` in `dialout` |
| Camera detected | PASS | Lenovo FHD Webcam `17ef:4831` |
| Camera device path | PASS | `/dev/video0` (UVC, `uvcvideo`) |
| Camera perms | PASS | `root video`; user `venom` in `video` |
| Supported modes listed | PASS | YUYV/MJPG, 320x240–1920x1080 (see discovery doc) |
| No process holding devices | PASS | Verified at discovery time |

Commands used: `lsusb`, `ls -l /dev/serial/by-id/`, `ls -l /dev/video*`, `v4l2-ctl --list-devices`, `v4l2-ctl -d /dev/video0 --list-formats-ext`, `dmesg -T`, `groups`.

Document: `docs/PERCEPTION_HARDWARE_DISCOVERY.md`.

---

## Test 2: Camera-only — PASS

| Check | Result | Measured value |
|-------|--------|----------------|
| Opens real USB camera | PASS | `/dev/video0`, V4L2 backend |
| Continuous frames | PASS | 640x480 MJPG |
| Frame validity | PASS | Non-empty BGR frames |
| Capture FPS | PASS | ~30 fps (driver-reported 30.1 fps) |
| Reconnection handling | Implemented | Driver releases + retries on loss |

Live preview available via `GET /api/v1/perception/camera/preview` (JPEG, 320x240, quality 40).
Sample frame saved: `data/logs/camera/`.

---

## Test 3: LiDAR-only — PASS

| Check | Result | Measured value |
|-------|--------|----------------|
| Connects to real YDLIDAR | PASS | `/dev/ttyUSB0` @ 115200, TYPE_TRIANGLE, single-channel |
| Continuous scans | PASS | ~264–269 points/scan |
| Angle + distance values | PASS | Real ranges 0.10–8.0 m |
| Invalid measurements rejected | PASS | NaN/out-of-band filtered; valid flag preserved |
| Timestamps added | PASS | SDK stamp (ns) converted to ms |
| Disconnect/reconnect | Implemented | Driver reconnects on device loss |
| Sensor health state | PASS | connected/scanning/mode/error reported |
| Safe shutdown | PASS | turnOff + disconnecting on stop |

Obstacle check: front object measured at ~0.23 m (real, consistent across scans).

---

## Test 4: Obstacle detection — PASS

| Check | Result | Detail |
|-------|--------|--------|
| 36-sector summary | PASS | 36 sectors, 10° each; min/median distance, count, validity, state |
| Invalid vs clear distinguished | PASS | valid=False sectors marked unknown/blocked |
| Obstacle clustering | PASS | Spatial BFS clustering; cluster id, centre, nearest point, min distance, angular extent, point count |
| Noise filtering | PASS | Clusters below min_points discarded; spike rejection applied |

Snapshot endpoint: `GET /api/v1/perception/snapshot` → `lidar.processed.sectors` + `.clusters`.

---

## Test 5: Mapping — PASS (local mapping; not global SLAM)

| Check | Result | Detail |
|-------|--------|--------|
| Stationary local map | PASS | Occupied/free/unknown cells generated from LiDAR scans |
| Occupancy grid | PASS | 0.05 m resolution, 20 m × 20 m, log-odds |
| Pose estimation | PASS | x, y, yaw via scan-to-scan ICP |
| Scan matching | PASS | ICP with correspondence + reasonableness gating |
| Drift reported | PASS | dx, dy, dyaw, rmse, iterations, accepted per scan pair |
| Map save/load | PASS | JSON + PNG export under `data/maps/` |
| Map image | PASS | `GET /api/v1/perception/map/image` |

**Honest limitation:** No wheel odometry / IMU → pose relies solely on ICP → drift accumulates. This is **local mapping**, not global SLAM. No loop closure. Drift measured and reported per scan pair. Architecture ready for odometry/IMU integration.

---

## Test 6: Object detection — PASS

| Check | Result | Measured value |
|-------|--------|----------------|
| Model loads | PASS | MobileNet SSD (Caffe), CPU via OpenCV DNN |
| Runs on camera frames | PASS | 640x480 BGR frames |
| Detects classes | PASS | 20 VOC/COCO classes + background |
| Bounding boxes | PASS | [x1,y1,x2,y2] pixels |
| Class labels | PASS | e.g. "person" |
| Confidence values | PASS | 0–1 per detection |
| Inference FPS | PASS | ~7 fps (avg 136.7 ms/inference) |
| Non-blocking | PASS | Detection worker thread; bounded queue (maxlen=3) |
| Tracking IDs | PASS | Simple nearest-centroid tracker (TTL 5 frames) |
| Errors reported | PASS | Load/inference errors in result, never raise |

Model files: `models/vision/MobileNetSSD_deploy.prototxt` + `mobilenet_iter_73000.caffemodel` (checksums documented in `models/vision/READ_ME.md`).
Limitation: only 20 classes; no depth from model alone.

---

## Test 7: Sensor fusion — PARTIAL (calibration blocker)

| Check | Result | Detail |
|-------|--------|--------|
| Fusion data structure | PASS | Unified `FusionResult` (timestamp, pose, clusters, detections, associations, health) |
| Uncalibrated handling | PASS | Reports `lidar_association.matched=false, reason="extrinsic_calibration_missing"`; no fabricated distance |
| Unmatched visible | PASS | Unmatched LiDAR clusters + unmatched detections both reported |
| Timestamp pairing | PASS | Detection paired with temporally-closest LiDAR scan using frame acquisition time |
| Pair delta within limit | PASS | 48/48 pairs within 0.2 s (see Test 7b) |
| Geometric association | NOT TESTED | Requires camera intrinsics + LiDAR-camera extrinsics calibration |
| Real distance association | NOT TESTED | Blocked by missing calibration |

**Blocker:** Camera–LiDAR geometric association is implemented but not calibrated.
Intrinsics and extrinsics are missing, so `calibration.calibrated = false` and
every detection reports `reason="extrinsic_calibration_missing"` with no
fabricated distance. Tooling is implemented:
- `pi/calibration/camera_intrinsic_calibration.py` (checkerboard intrinsics —
  not yet run; needs a checkerboard and physical square size).
- Extrinsics tool not yet implemented (awaits real physical measurements).

---

## Test 7b: Camera–LiDAR timestamp synchronisation — PASS

60s sustained test on real hardware (`/home/venom/drishti_work/sync_test_60s.py`,
48 samples over ~60 s).

| Metric | Min | Max | Avg | Limit |
|--------|-----|-----|-----|-------|
| Camera–LiDAR pair delta (s) | 0.0006 | 0.1190 | 0.0478 | 0.2 s |
| Pairs within 0.2 s limit | \multicolumn{4}{c}{48/48 (100%)} |
| Inference latency (ms) | 112.6 | 392.5 | 256.5 | — |
| Frame age (s) — BEFORE freshness fix | 0.700 | 1.407 | 1.063 | — |
| Frame age (s) — AFTER freshness fix | 0.183 | 0.464 | 0.324 | 0.5 (stale threshold) |

All 48 sampled pairs were within the 0.2 s limit. Rejections (57) were solely
due to missing calibration (`extrinsic_calibration_missing`) — correct safe
behavior, not a timestamp problem.

Full results: `/home/venom/drishti_work/sync_test_60s.json`.

---

## Test 7c: Perception frame freshness — PASS

60s sustained test on real hardware
(`/home/venom/drishti_work/freshness_test_60s.py`, 48 samples over ~60 s).
Verifies the system processes the newest available frame, not outdated queued frames.

| Metric | Min | Max | Avg | Threshold |
|--------|-----|-----|-----|-----------|
| Frame age (s) | 0.183 | 0.464 | 0.324 | 0.5 (stale) |
| Stale detections (age > threshold) | \multicolumn{4}{c}{0/48} |
| Detection FPS | 3.2 | 5.7 | 4.0 | — |
| Inference latency (ms) | 137 | 350 | 249 | — |
| Camera capture FPS (avg) | \multicolumn{4}{c}{13.4} |
| Dropped frames (old, superseded) | \multicolumn{4}{c}{511} |

Frame age dropped from 1.063s (before fix) to 0.324s (after fix). The detection
worker now drains its queue and runs inference only on the newest frame, dropping
superseded frames (counted as `dropped_frames`). No detection exceeded the
0.5 s stale threshold.

Full results: `/home/venom/drishti_work/freshness_test_60s.json`.

---

## Test 8: Full system — PASS (with calibration caveat)

| Check | Result | Observation |
|-------|--------|-------------|
| All sensors together | PASS | LiDAR + camera + detection + mapping + fusion + nav running concurrently |
| Crashes | PASS | None observed during run |
| One sensor failure doesn't kill another | Implemented | Separate threads, bounded queues, per-sensor reconnection |
| Memory growth | Not quantitatively tested | Process RSS ~283 MB |
| CPU saturation | Measured | uvicorn ~65% CPU on Pi 5 (one core) |
| Dropped data | Bounded queues | Drop-oldest queues (lidar 5, camera 1, detection 1) |
| Timestamp pairing | PASS | Closest-LiDAR-scan pairing using frame acquisition time |
| Frame freshness | PASS | Newest-frame detection; stale-frame rejection at 0.5 s |
| Distance associations | Real, uncalibrated | Real clusters + detections; associations marked uncalibrated |
| Reconnection | Implemented | Both drivers reconnect on device loss (incl. camera fallback video0→video1) |

Dashboard: `http://<pi-ip>:8000/dashboard` — all 7 sections (camera, LiDAR, map, objects, navigation, health, calibration) updating via WebSocket.

| Check | Result | Observation |
|-------|--------|-------------|
| All sensors together | PASS | LiDAR + camera + detection + mapping + fusion + nav running concurrently |
| Crashes | PASS | None observed during run |
| One sensor failure doesn't kill another | Implemented | Separate threads, bounded queues, per-sensor reconnection |
| Memory growth | Not quantitatively tested | Process RSS ~283 MB |
| CPU saturation | Measured | uvicorn ~65% CPU on Pi 5 (one core) |
| Dropped data | Bounded queues | Drop-oldest queues (lidar 5, camera 5, detection 3) |
| Timestamp pairing | PASS | Closest-LiDAR-scan pairing using frame acquisition time |
| Distance associations | Real, uncalibrated | Real clusters + detections; associations marked uncalibrated |
| Reconnection | Implemented | Both drivers reconnect on device loss |

Dashboard: `http://<pi-ip>:8000/dashboard` — all 6 sections (camera, LiDAR, map, objects, navigation, health) updating via WebSocket.

---

## Performance measurements (live, Pi 5)

| Metric | Value |
|--------|-------|
| LiDAR scan frequency | ~10.5 Hz |
| Camera capture FPS | ~30 fps (driver-reported); ~10–12 fps end-to-end to dashboard |
| ML inference | ~7 fps (avg ~256 ms, measured over 60s; range 112.6–392.5 ms) |
| Perception latency | Snapshot streamed at 20 Hz; telemetry at 10 Hz |
| WebSocket message | Compact JSON (semantics, not pixels); preview is 320x240 JPEG ~7 KB |
| CPU (uvicorn) | ~65% of one Pi 5 core |
| Memory (uvicorn RSS) | ~283 MB |
| Map size | 20 m × 20 m @ 0.05 m = 40,000 cells |

---

## Unit tests — all PASS (no hardware required)

| Test file | Tests | Result |
|-----------|-------|--------|
| `tests/unit/test_lidar_processing.py` | sectors, point-cloud, clustering, noise filtering | PASS |
| `tests/unit/test_mapping.py` | grid cell states, save/load roundtrip, ICP identity/translation, mapper structure, motion rejection | PASS |
| `tests/unit/test_navigation.py` | all-blocked, clear corridor, unknown-as-blocked, corridor width filter, nearest obstacle | PASS |
| `tests/unit/test_detection_nms.py` | IoU, NMS same-class suppression, detection structure | PASS |
| `tests/unit/test_fusion_timestamp_pairing.py` | closest-scan selection, limit rejection, no-stamp/empty history, bounded history, unmatched assoc timestamps, uncalibrated reason | PASS |
| `tests/unit/test_fusion_geometry.py` | rotation/translation matrices, lidar->camera transform, projection, behind-camera invalid, empty points | PASS |

Run: `source activate.sh && python tests/unit/test_*.py`

## Hardware integration tests — PASS (real hardware)

| Test file | Result | Detail |
|-----------|--------|--------|
| `tests/hardware/test_lidar_hardware.py` | PASS | YDLIDAR X2 real acquisition, ~264 pts/scan, 10.5 Hz, by-id path |
| `tests/hardware/test_camera_hardware.py` | PASS | Lenovo webcam real capture, 640x480 @~30 fps |

## Remaining hardware / calibration work

1. **Camera–LiDAR calibration (required for fusion distances):**
   - Collect checkerboard images from `/dev/video0` at 640x480.
   - Compute intrinsics (K, D) → `config/calibration/camera_intrinsics.json`.
   - Measure camera-to-LiDAR extrinsic transform (translation + rotation).
   - Save → `config/calibration/camera_to_lidar_extrinsics.json`.
   - Set `calibration.calibrated = true` in `config/fusion.yaml`.
   - Validate reported distance against a tape measurement.

2. **Physical camera mounting verification:** Confirm the webcam is aimed at the rover's forward direction; no software correction is applied for physical misalignment.

3. **Odometry/IMU integration (future):** MPU6050 and ESP32 not yet connected. Mapping drift is unbounded without them.

4. **Quantitative memory/bandwidth testing:** Not yet performed against the competition's bandwidth cap.

---

## How to start the system

```bash
cd $HOME/DRISHTI
source activate.sh
export PYTHONPATH="$HOME/DRISHTI:${PYTHONPATH:-}"
# Terminal 1: API server
./run-api.sh                 # uvicorn on http://0.0.0.0:8000
# Then start perception:
curl -X POST http://127.0.0.1:8000/api/v1/perception/start
# Dashboard: http://<pi-ip>:8000/dashboard
# Snapshot: GET  /api/v1/perception/snapshot
# Health:   GET  /api/v1/perception/health
# Preview:  GET  /api/v1/perception/camera/preview
# Map:      GET  /api/v1/perception/map/image
# Save map: POST /api/v1/perception/map/save
# Stop:     POST /api/v1/perception/stop
```

The system is currently running on `http://0.0.0.0:8000` with real LiDAR + camera.
