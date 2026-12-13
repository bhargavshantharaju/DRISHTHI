# DRISHTI — Camera–LiDAR Sensor Fusion

Date: 2026-12-12
Applies to: `pi/perception/sensor_fusion.py`, `pi/perception/object_detection.py`,
`pi/services/perception_manager.py`, `pi/calibration/`, `config/fusion.yaml`, `config/calibration/`

## 1. Status: calibration blocker

Camera–LiDAR geometric association is **implemented but not calibrated**.

- Intrinsics (`config/calibration/camera_intrinsics.json`) — **missing**
- Extrinsics (`config/calibration/camera_to_lidar_extrinsics.json`) — **missing**
- `fusion.calibration.calibrated` = **false**

Until a real checkerboard-based camera-intrinsics calibration and a measured camera-to-LiDAR extrinsic transform are completed, sensor fusion is **marked unavailable**. Every camera detection is reported with:

```json
"lidar_association": {
  "matched": false,
  "distance_m": null,
  "cluster_id": null,
  "association_confidence": 0.0,
  "reason": "extrinsic_calibration_missing"
}
```

No LiDAR distance is assigned to any bounding box, and no object distance is fabricated. This is the correct, safe behavior.

## 2. Timestamp synchronisation (fixed)

A discrepancy was found between the configured `max_time_delta_s = 0.2` s and the
observed camera–LiDAR pair delta (~0.5 s). Root cause: the fusion engine was
pairing detections with LiDAR scans using **inference-completion time** rather
than **camera frame acquisition time**. Since MobileNet SSD inference takes
~100–250 ms on the Pi 5, this systematically inflated the sensor-pair delta.

### Fix (verified by a 60s sustained test)

- `pi/sensors/usb_camera.py`: each `CameraFrame` is stamped at actual capture
  time (`time.time() * 1000.0` in the acquisition loop).
- `pi/perception/object_detection.py`: `ObjectDetector.detect(frame,
  source_frame_stamp_ms=...)` preserves the camera frame's acquisition
  timestamp as `DetectionResult.source_frame_stamp_ms`. Inference start /
  completion / latency are tracked separately and never substituted for the
  acquisition timestamp.
- `pi/services/perception_manager.py`: the detection worker passes
  `frame.timestamp_ms` (acquisition time) into `detect()` and passes
  `source_frame_stamp_ms` into `fusion.update_camera()` — not `time.time()`.
- `pi/perception/sensor_fusion.py`: each detection is paired with the
  **temporally closest LiDAR scan** from a bounded timestamped history
  (default 20 entries), not merely the latest scan. Pairs exceeding
  `max_time_delta_s` are rejected; the detection is still emitted as unmatched.

### Measured results (60s sustained test, real hardware)

| Metric | Min | Max | Avg | Limit |
|--------|-----|-----|-----|-------|
| Camera–LiDAR pair delta (s) | 0.0006 | 0.1190 | 0.0478 | 0.2 s |
| All pairs within 0.2 s limit | \multicolumn{4}{c}{48/48} |
| Inference latency (ms) | 112.6 | 392.5 | 256.5 | — |
| Frame age (s) | 0.700 | 1.407 | 1.063 | — |

All 48 sampled pairs were within the 0.2 s limit. Rejections were solely due to
missing calibration (correct safe behavior), not timestamp mismatch.

See `docs/TIMESTAMP_SYNCHRONISATION.md` for full details.

## 3. Calibration tooling

### Camera intrinsics

Tool: `pi/calibration/camera_intrinsic_calibration.py`

Runs a checkerboard-based OpenCV `calibrateCamera` workflow on the real USB
webcam at 640×480 MJPG:

1. Open `/dev/video0`, display live frames (headless-safe: saves images when no
   display).
2. Detect checkerboard corners (`findChessboardCorners` + `cornerSubPix`).
3. Capture samples on operator request (`c` key) or auto-capture in headless
   mode.
4. Require samples from varied board positions/orientations; reject unsuitable
   samples.
5. Compute camera matrix `K`, distortion `D`, reprojection RMS.
6. Write `config/calibration/camera_intrinsics.json` + a human-readable report.

Usage:

```bash
source activate.sh
python pi/calibration/camera_intrinsic_calibration.py \
    --checkerboard-cols 9 --checkerboard-rows 6 \
    --square-size-m 0.025 --min-samples 12
```

`--square-size-m` is REQUIRED and must be a physical measurement (never
invented). Calibration is considered valid only when reprojection RMS < 1.0 px
and enough samples were collected; even then the operator must validate before
trusting it.

See `docs/CALIBRATION_PROCEDURE.md`.

### Camera–LiDAR extrinsics

Tool: `pi/calibration/extrinsic_calibration.py` (implemented). Based on
**real physical measurements** of:
- LiDAR translation `[x, y, z]` and yaw relative to rover centre
- Camera translation `[x, y, z]`, yaw, pitch, roll relative to rover centre
- LiDAR scan-plane height

Computes `T_camera_from_lidar = T_camera_from_rover * inverse(T_lidar_from_rover)`,
validates rotation-matrix orthogonality and determinant, and saves to
`config/calibration/camera_to_lidar_extrinsics.json` with
`physically_validated: false`.

The provisional mounting values in `config/lidar.yaml` and `config/fusion.yaml`
are **not confirmed physical measurements** and must not be treated as such.

See `docs/CALIBRATION_PROCEDURE.md`.

## 4. Geometric association (implemented, gated on calibration)

Once `K`, `D`, and `T_camera_from_lidar` are loaded, `SensorFusion.fuse()`:

1. Takes camera detections stamped with their source frame acquisition time.
2. Retrieves the temporally closest LiDAR scan from the bounded history.
3. Rejects pairs whose timestamp delta exceeds `max_time_delta_s` (0.2 s).
4. Transforms LiDAR points from rover frame to camera frame using calibrated
   extrinsics + mounting transforms (`lidar_rover_to_camera`).
5. Projects camera-frame points into image pixels using intrinsics `K` and
   distortion `D` (`project_to_image`).
6. For each detection bounding box, counts projected LiDAR points falling
   inside the box.
7. If `>= min_points_in_box` (3) points project inside, computes the
   representative depth (median of in-box projected point depths) and matches
   the nearest LiDAR cluster by measured distance, reporting:
   - `matched: true`
   - `distance_m`: LiDAR cluster minimum distance (m)
   - `cluster_id`
   - `association_confidence` (0–1)
   - `supporting_points`: number of projected LiDAR points inside the box
   - `projected_pixel`
   - source frame / LiDAR scan timestamps and sensor-pair delta
8. Detections with too few in-box points, timestamp mismatch, or no calibration
   are reported `matched: false` with a reason
   (`insufficient_points_in_box(...)`, `timestamp_mismatch_delta=...`,
   `no_lidar_points`, `intrinsics_missing`, `extrinsic_calibration_missing`).
9. **Unmatched LiDAR clusters remain visible** (returned separately as
   `unmatched_clusters`) — an obstacle seen by LiDAR but not by the camera is
   still reported.

## 5. Conservative association rules (never violated)

- Do **not** assign a LiDAR distance to every bounding box.
- Do **not** use bounding-box size as an exact distance measurement.
- Do **not** associate objects solely because they appear near the image centre.
- Do **not** report an exact object distance when the geometric association is ambiguous.
- Keep unmatched detections and unmatched LiDAR clusters visible.

Note: a 2D LiDAR measures only its own scan plane. It may hit the lower part
of an object, miss an object above/below the scan plane, or see a different
surface from the camera. Association is therefore conservative.

## 6. Unified perception output (`FusionResult`)

| Field | Contents |
|-------|----------|
| `stamp_ms` | fusion timestamp (host wall-clock ms) |
| `rover_pose` | `{x_m, y_m, yaw_deg}` from mapper (None; ready for odometry/IMU) |
| `lidar_clusters` | list of obstacle clusters |
| `camera_detections` | list of `FusedObject` (track_id, class, confidence, bbox, centroid, lidar_association) |
| `unmatched_clusters` | LiDAR clusters not associated with any camera detection |
| `calibration` | `{calibrated, intrinsics, extrinsics, error}` |
| `sensor_health` | lidar/camera stamps, pair delta, frame age, inference latency, accepted/rejected counts, calibrated flag |

### `lidar_association` fields (per detection)

| Field | Meaning |
|-------|---------|
| `matched` | whether a LiDAR cluster was associated |
| `distance_m` | measured LiDAR cluster distance (m), or null |
| `cluster_id` | associated cluster id, or null |
| `association_confidence` | 0–1 confidence from geometric evidence |
| `reason` | acceptance/rejection reason string |
| `supporting_points` | projected LiDAR points inside the bbox |
| `source_frame_stamp_ms` | camera frame acquisition timestamp |
| `lidar_scan_stamp_ms` | paired LiDAR scan timestamp |
| `sensor_pair_delta_s` | |camera–LiDAR timestamp difference (s) |

This structure is consumed by the FastAPI/WebSocket dashboard.

## 7. Configuration (`config/fusion.yaml`)

| Parameter | Value | Meaning |
|-----------|-------|---------|
| `calibration.dir` | config/calibration | calibration file directory |
| `calibration.calibrated` | false | set true only after real calibration |
| `association.max_association_distance_m` | 0.5 | max distance for association |
| `association.min_points_in_box` | 3 | min LiDAR points inside bbox to associate |
| `association.min_confidence` | 0.5 | confidence floor |
| `association.max_time_delta_s` | 0.2 | max frame/scan timestamp delta (s) |
| `association.lidar_history_max_entries` | 20 | bounded LiDAR timestamped history size |
| `coordinate.camera_translation_m` | [0.15, 0.0, 0.10] | camera mount (m) — **provisional** |
| `coordinate.camera_yaw_deg` | 0.0 | camera yaw (deg) — **provisional** |
| `coordinate.lidar_translation_m` | [0.0, 0.0, 0.12] | LiDAR mount (m) — **provisional** |
| `coordinate.lidar_yaw_deg` | 0.0 | LiDAR yaw (deg) — **provisional** |

## 8. Remaining work

1. Perform camera-intrinsics calibration (checkerboard) using the calibration tool.
2. Measure and input camera-to-LiDAR extrinsics from real physical measurements.
3. Set `calibration.calibrated = true` only after validation.
4. Validate reported distances against a physical tape measurement (Test 7).
