# DRISHTI — Timestamp Synchronisation

Date: 2026-12-12
Applies to: `pi/sensors/usb_camera.py`, `pi/perception/object_detection.py`,
`pi/perception/sensor_fusion.py`, `pi/services/perception_manager.py`

## Problem

The fusion config sets `max_time_delta_s = 0.2` s, but observed camera–LiDAR
pair deltas were ~0.5 s, causing valid detections to be rejected as
`timestamp_mismatch_delta=...`.

## Root cause

The pairing used inference-completion / fusion-call time instead of the
camera frame's actual acquisition time:

1. `object_detection.py` stamped `DetectionResult` with `time.time()` at
   inference start, discarding `CameraFrame.timestamp_ms` (acquisition time).
2. `perception_manager.py` called `fusion.update_camera(dets, time.time())`
   with the fusion-call time (after ~100–250 ms of inference), not the frame
   acquisition time.
3. `sensor_fusion.py` paired with only the *latest* LiDAR scan, not the
   temporally closest scan from a bounded history.

Since MobileNet SSD inference on the Pi 5 takes ~100–250 ms, the sensor-pair
delta was systematically inflated by roughly the inference latency.

## Fix

1. **Camera acquisition** (`usb_camera.py`): each `CameraFrame` stamped at
   capture time (`now = time.time(); ... timestamp_ms=now*1000.0`).
2. **Object detection** (`object_detection.py`): `detect(frame,
   source_frame_stamp_ms=...)` preserves the acquisition timestamp as
   `source_frame_stamp_ms`. Inference start/completion/latency tracked
   separately, never substituted for acquisition time.
3. **Perception manager** (`perception_manager.py`): detection worker passes
   `frame.timestamp_ms` into `detect()` and `source_frame_stamp_ms` into
   `fusion.update_camera()`.
4. **Fusion** (`sensor_fusion.py`):
   - Maintains a bounded history (default 20 entries) of timestamped LiDAR
     scans (`update_lidar` appends to a `deque`).
   - `fuse()` pairs each detection with the temporally closest LiDAR scan
     (`_find_closest_lidar_scan`), not the latest.
   - Rejects pairs where `pair_delta_s > max_time_delta_s`; detection still
     emitted as unmatched with reason.
   - Reports `frame_age_s`, `time_delta_s`, `inference_latency_ms`,
     `accepted_associations`, `rejected_associations` in `sensor_health`.

## Measured results (60s sustained test, real hardware)

Test: `/home/venom/drishti_work/sync_test_60s.py`, 48 samples over ~60 seconds
on the live system (YDLIDAR X2 + Lenovo webcam, Pi 5).

| Metric | Min | Max | Avg | Limit |
|--------|-----|-----|-----|-------|
| Camera–LiDAR pair delta (s) | 0.0006 | 0.1190 | 0.0478 | 0.2 s |
| Pairs within 0.2 s limit | \multicolumn{4}{c}{48/48 (100%)} |
| Inference latency (ms) | 112.6 | 392.5 | 256.5 | — |
| Frame age (s) — before freshness fix | 0.700 | 1.407 | 1.063 | — |
| Frame age (s) — after freshness fix | 0.183 | 0.464 | 0.324 | 0.5 (stale) |

All 48 sampled pairs were within the 0.2 s limit. Rejections (57) were solely
due to missing calibration (`extrinsic_calibration_missing`), which is the
correct safe behavior — not a timestamp problem.

## Frame freshness (Task 1)

The ~1 s frame age was caused by the detection worker processing the **oldest**
queued frame (`popleft()` on a FIFO queue) while the camera produced frames
faster than inference could consume them (~13 fps capture vs ~4 fps inference).

Fix:
- Detection worker now **drains the queue and processes only the newest frame**,
  dropping superseded frames (counted as `dropped_frames`).
- Camera and detection queues reduced to maxlen=1 (newest-frame-only).
- Added `stale_frame_threshold_s` (configurable, default 0.5 s); detections
  older than the threshold are flagged `stale: true`.
- Dashboard reports detection FPS, queue depth, dropped frames, frame age, and
  stale state.

Measured after fix (60s test):
| Metric | Min | Max | Avg |
|--------|-----|-----|-----|
| Frame age (s) | 0.183 | 0.464 | 0.324 |
| Stale detections | \multicolumn{3}{c}{0/48} |
| Detection FPS | 3.2 | 5.7 | 4.0 |
| Dropped frames (superseded) | \multicolumn{3}{c}{511} |

Full results: `/home/venom/drishti_work/freshness_test_60s.json`.

## Time domains

All timestamps use host wall-clock time (`time.time() * 1000.0`, ms):

- **Camera frame acquisition**: when `cap.read()` returns a valid frame.
- **LiDAR scan**: YDLIDAR SDK `scan.stamp` (nanoseconds) converted to ms
  (`raw_stamp / 1e6` when `> 1e14`) in `lidar_driver._convert_scan`.
- **Detection source frame**: copied from the camera frame's acquisition stamp.
- **Inference start/completion**: wall-clock ms around the DNN forward pass.
- **Fusion call**: wall-clock ms at fusion evaluation.

The YDLIDAR SDK stamp is **not** assumed equivalent to Python wall-clock time;
it is converted from nanoseconds to milliseconds before pairing.

## Dashboard / API diagnostics

The fusion `sensor_health` now exposes:

- `lidar_stamp_ms`, `camera_stamp_ms` — source timestamps
- `time_delta_s` — camera–LiDAR pair delta (seconds)
- `max_time_delta_s` — configured limit (seconds)
- `frame_age_s` — age of the source camera frame (seconds)
- `inference_latency_ms` — detection inference time (ms)
- `accepted_associations`, `rejected_associations` — per-fusion counts
- `lidar_history_entries` — bounded history size

Per-detection `lidar_association` includes `source_frame_stamp_ms`,
`lidar_scan_stamp_ms`, and `sensor_pair_delta_s`.
