# DRISHTI — Calibration Results

Date: 2026-12-12
Status: **NOT TESTED** — no physical calibration has been performed yet.

## Summary

| Calibration | Status | Detail |
|-------------|--------|--------|
| Camera intrinsics | NOT TESTED | Tool implemented (`pi/calibration/camera_intrinsic_calibration.py`), not yet run. Requires a printed checkerboard and physical square size measurement. |
| Camera–LiDAR extrinsics | NOT TESTED | Tool implemented (`pi/calibration/extrinsic_calibration.py`), not yet run. Requires real physical mounting measurements. |
| `calibration.calibrated` | false | Correctly false; not set until both calibrations complete and physically validate. |

## What is needed to proceed

### Camera intrinsics (operator action required)
1. Print a checkerboard (e.g. 9×6 inner corners).
2. Measure the physical square size in metres (calipers/tape).
3. Run:
   ```bash
   source activate.sh
   python pi/calibration/camera_intrinsic_calibration.py \
       --checkerboard-cols 9 --checkerboard-rows 6 \
       --square-size-m <measured> --min-samples 12
   ```
4. Collect samples from varied board positions/orientations across the FoV.
5. Verify reprojection RMS < 1.0 px, then review the report before trusting.

Output: `config/calibration/camera_intrinsics.json`.

### Camera–LiDAR extrinsics (operator action required)
1. Measure LiDAR mounting: translation `[x,y,z]` (m) and yaw (deg) relative to rover centre; scan-plane height.
2. Measure camera mounting: translation `[x,y,z]` (m), yaw/pitch/roll (deg) relative to rover centre.
3. Run:
   ```bash
   source activate.sh
   python pi/calibration/extrinsic_calibration.py \
       --lidar-x <x> --lidar-y <y> --lidar-z <z> --lidar-yaw <deg> \
       --camera-x <x> --camera-y <y> --camera-z <z> \
       --camera-yaw <deg> --camera-pitch <deg> --camera-roll <deg>
   ```
4. Review the plain-language summary and rotation matrix.
5. Output saved to `config/calibration/camera_to_lidar_extrinsics.json`.
6. Set `calibration.calibrated = true` only after physical validation.

### Validation (operator action required)
See Phase D in `docs/CALIBRATION_PROCEDURE.md`. Place objects visible to both
sensors at known tape-measured distances; compare reported LiDAR distances
against tape measurements. Test objects outside the scan plane, partially
occluded objects, multiple objects, and sensor disconnection.

## Provisional values (NOT measurements)

The following values in the config are **placeholders**, not confirmed physical measurements:
- `config/lidar.yaml` → `mounting.translation_m = [0.0, 0.0, 0.12]`, `mounting.yaw_deg = 0.0`
- `config/fusion.yaml` → `coordinate.camera_translation_m = [0.15, 0.0, 0.10]`, `camera_yaw_deg = 0.0`

Do not treat these as measured extrinsics.

## Test results (NOT TESTED)

The following physical validation tests have NOT been performed:
- Tape-measured distance vs reported LiDAR distance at multiple ranges/angles
- Object visible to camera but outside LiDAR scan plane
- Obstacle detected by LiDAR but not recognised by camera
- Multiple objects at different distances
- Partially occluded objects
- Camera / LiDAR disconnection during fusion

These will be marked PASS/FAIL/NOT TESTED once physical calibration and validation are completed.
