# DRISHTI — Calibration Procedure

Date: 2026-12-12
Applies to: `pi/calibration/`, `config/calibration/`, `config/fusion.yaml`, `config/lidar.yaml`

## Overview

Camera–LiDAR fusion requires two calibrations, both based on **real
measurements** (never invented):

1. **Camera intrinsics** — checkerboard-based OpenCV calibration
   (`config/calibration/camera_intrinsics.json`).
2. **Camera–LiDAR extrinsics** — measured physical mounting transform
   (`config/calibration/camera_to_lidar_extrinsics.json`).

Only after both are complete and validated may
`calibration.calibrated = true` be set in `config/fusion.yaml`. Until then,
fusion reports `extrinsic_calibration_missing` and fabricates no distances.

## Coordinate convention (project-wide, documented)

- **X = forward**, **Y = left**, **Z = up**
- Positive yaw = counter-clockwise (CCW)
- Origin = LiDAR position unless transformed into the rover frame
- YDLIDAR X2 measures a single 2D scan plane (not a full 3D point cloud)

## Phase A — Camera intrinsic calibration

Tool: `pi/calibration/camera_intrinsic_calibration.py`

### What you need

- A printed checkerboard with known dimensions.
- The **physical square size in metres** (measure with calipers/tape; e.g.
  `0.025` for 25 mm squares). This is REQUIRED and must not be invented.
- The checkerboard's inner-corner grid size (columns × rows, e.g. `9x6`).

### Procedure

1. From the DRISHTI project root, activate the environment:
   ```bash
   source activate.sh
   ```
2. Run the calibration tool:
   ```bash
   python pi/calibration/camera_intrinsic_calibration.py \
       --checkerboard-cols 9 --checkerboard-rows 6 \
       --square-size-m 0.025 --min-samples 12 \
       --camera-device /dev/video0 --width 640 --height 480
   ```
   Adjust `--checkerboard-cols/--rows` and `--square-size-m` to your physical
   board.
3. Show the checkerboard to the camera at **different positions, distances and
   orientations** across the field of view (centre, edges, tilted, angled).
   Do not photograph the same view repeatedly.
4. When corners are detected (drawn on the preview), press `c` to capture the
   sample. Collect at least `--min-samples` good samples.
5. Press `q` to finish and run `calibrateCamera`.

### Output

- `config/calibration/camera_intrinsics.json` — camera matrix `K`, distortion
  `D`, resolution, reprojection RMS, sample count, calibration timestamp,
  camera device identity.
- `<output>.txt` — human-readable report.
- `data/logs/camera/calibration/` — captured calibration images.

### Acceptance

- Reprojection RMS < 1.0 px (good) / < 0.5 px (excellent).
- At least `--min-samples` valid images from varied views.
- The tool reports `valid: true` only when RMS < 1.0 px and enough samples.
- **Even when valid, the operator must visually verify** before trusting it.
- Do **not** set `calibration.calibrated = true` based on intrinsics alone.

## Phase B — Camera–LiDAR extrinsic calibration

Tool: `pi/calibration/extrinsic_calibration.py` (implemented).

Computes `T_camera_from_lidar = T_camera_from_rover * inverse(T_lidar_from_rover)`
from operator-provided physical mounting measurements. Validates rotation-matrix
orthogonality and determinant (+1). Never inserts provisional values as measured
values.

### What to measure

**LiDAR mounting** (relative to rover centre, X=forward, Y=left, Z=up):
- Translation `[x, y, z]` (m): LiDAR position relative to rover centre.
- Yaw (deg, CCW positive): LiDAR scan-plane rotation relative to rover forward.
- Scan-plane height `z` (m) — same as LiDAR Z position.

**Camera mounting** (relative to rover centre):
- Translation `[x, y, z]` (m).
- Yaw, pitch, roll (deg) relative to rover frame.

### Procedure

1. Measure the LiDAR mounting: position `[x, y, z]` and yaw relative to rover centre.
2. Measure the camera mounting: position `[x, y, z]` and yaw/pitch/roll relative to rover centre.
3. Run the tool:
   ```bash
   source activate.sh
   python pi/calibration/extrinsic_calibration.py \
       --lidar-x 0.0 --lidar-y 0.0 --lidar-z 0.12 --lidar-yaw 0.0 \
       --camera-x 0.15 --camera-y 0.0 --camera-z 0.10 \
       --camera-yaw 0.0 --camera-pitch 0.0 --camera-roll 0.0
   ```
   Replace the example values with your **real measured values** (the tool
   accepts but does not assume any particular numbers).
4. Review the plain-language summary and the printed rotation matrix.
5. Output is saved to `config/calibration/camera_to_lidar_extrinsics.json` with
   `physically_validated: false`.

### Transform computed

```
T_camera_from_lidar = T_camera_from_rover * inverse(T_lidar_from_rover)
```

Each mounting transform is built from its translation and yaw (and pitch/roll
for the camera), using the project coordinate convention:
- X = forward, Y = left, Z = up
- Positive yaw = counter-clockwise (viewed from +Z looking down)

### Important

The provisional mounting values in `config/lidar.yaml` (`mounting`) and
`config/fusion.yaml` (`coordinate`) are **placeholders**. They are NOT confirmed
physical measurements. Do not treat them as measured extrinsics, and do not copy
them into the extrinsic calibration tool as if measured.

## Phase C — Validation & enabling fusion

1. Place objects visible to both the camera and intersecting the LiDAR scan
   plane at known tape-measured distances.
2. Verify the camera image shows geometrically plausible projected LiDAR points
   (use the dashboard "G. Camera–LiDAR Calibration View").
3. Compare reported LiDAR distances against tape measurements (see Phase D below).
4. Only then set `calibration.calibrated = true` in `config/fusion.yaml`.

## Phase D — Calibration validation workflow (repeatable physical test)

After calibration, validate with physical objects at known tape-measured
distances. For each test object, record:

| Field | Description |
|-------|-------------|
| Object used | e.g. chair, box, person |
| Tape-measured distance | ground truth (m) |
| Camera detection class + confidence | from MobileNet SSD |
| Associated LiDAR cluster | cluster id + min distance |
| Measured LiDAR distance | reported `distance_m` (m) |
| Absolute distance error | \|reported − tape\| (m) |
| Relative distance error | error / tape |
| Association correct? | yes/no |
| Detection matched or unmatched | matched / unmatched |

### Test scenarios

1. **Object inside LiDAR scan plane** — at multiple distances (e.g. 1, 2, 3 m)
   and angles (centre, left, right of FoV). Expect matched association with
   small distance error.
2. **Object outside LiDAR scan plane** — e.g. a tall object whose top is above
   the scan plane, or a low object below it. Camera may detect it but LiDAR may
   miss it or measure only the lower portion. Expect unmatched or partial
   association — **this is expected, not a bug**.
3. **Obstacle detected by LiDAR but not recognised by camera** — e.g. a
   featureless wall. Expect unmatched LiDAR cluster, no camera detection.
4. **Multiple objects at different distances** — verify each associates with its
   own cluster and correct distance.
5. **Partially occluded objects** — verify association degrades gracefully
   (fewer supporting points, lower confidence).
6. **Camera / LiDAR disconnection** — verify the other sensor keeps working and
   the dashboard shows the disconnected state.

### Acceptance

- Reported LiDAR distance should be within a few centimetres of tape measurement
  for well-associated objects (exact tolerance depends on mounting measurement
  accuracy).
- Unmatched detections/clusters must remain visible (never hidden).
- Set `physically_validated: true` in the extrinsics JSON only after these
  tests pass, then set `calibration.calibrated = true`.

## Files

| File | Purpose |
|------|---------|
| `pi/calibration/camera_intrinsic_calibration.py` | Checkerboard intrinsic calibration tool |
| `pi/calibration/extrinsic_calibration.py` | Operator-measured extrinsic transform tool |
| `config/calibration/camera_intrinsics.json` | Intrinsics output (to be produced) |
| `config/calibration/camera_to_lidar_extrinsics.json` | Extrinsics output (to be produced) |
| `config/fusion.yaml` | `calibration.calibrated` flag + association thresholds |
| `config/lidar.yaml` | LiDAR mounting (provisional) |
| `config/fusion.yaml` | Camera mounting (provisional) |

## Status

- Intrinsics tool: **implemented, not yet run** (needs a checkerboard and physical square size).
- Extrinsics tool: **implemented, not yet run** (needs real physical mounting measurements).
- `calibration.calibrated`: **false** (correct; not yet calibrated).
