# DRISHTI — LiDAR Mapping and Local SLAM

Date: 2026-12-12
Applies to: `pi/perception/mapping.py`, `config/mapping.yaml`, `pi/navigation/corridor_detection.py`

## 1. Overview

DRISHTI builds a **progressive 2D occupancy-grid map** from YDLIDAR X2 scans. Because the rover has no wheel odometry and no IMU yet, pose estimation relies solely on **scan-to-scan ICP (Iterative Closest Point) matching** between consecutive LiDAR scans. This is **local mapping**, not global SLAM: drift accumulates over time and there is no loop closure or global correction.

The architecture is ready for later integration of wheel odometry and IMU information (pose inputs can be fused into the `Mapper` without changing the grid).

## 2. Coordinate convention (project-wide, documented)

- **X = forward**, **Y = left**, **Z = up**
- Positive angle = counter-clockwise (CCW)
- Origin = LiDAR position (rover frame), unless transformed into the world/map frame
- Yaw = CCW positive degrees, 0 = rover forward

The LiDAR mounting translation (`[0.0, 0.0, 0.12]` m) and yaw (`0.0` deg) are stored in `config/lidar.yaml` under `mounting` and applied in the driver (`lidar_driver.py _convert_scan`), so all processed points are already in the rover frame before mapping.

## 3. Pipeline

```
LiDAR scan (polar) -> LidarDriver (mounting transform + filtering)
    -> LidarProcessor (Cartesian point cloud, 36 sectors, clusters)
        -> Mapper.update():
            * ICP match vs previous scan -> relative motion (dx, dy, dyaw)
            * Integrate relative motion into rover pose (world frame)
            * Ray-cast scan into occupancy grid at current pose (free along ray, occupied at endpoint)
```

### 3.1 Occupancy grid

A log-odds grid (`OccupancyGrid`):
- **Free cells**: log-odds below `-free_threshold`
- **Occupied cells**: log-odds above `occupied_threshold`
- **Unknown cells**: between the two thresholds (prior = 0)

Each scan casts rays from the rover cell to each valid point's cell:
- Endpoint cell: `+hit_odds` (occupied)
- Cells along the ray: `-miss_odds` (free)
- Log-odds clamped to `[-max_odds, +max_odds]`

### 3.2 Pose estimation via ICP

`ICPMatcher.match(ref_points, cur_points, initial_guess)` performs point-to-point ICP:
- Nearest-neighbour correspondence within `max_correspondence_distance_m`
- Umeyama/SVD incremental transform
- Returns `(dx, dy, dyaw_deg, rmse, iterations)`

The relative motion is rotated from rover frame into world frame by the current yaw before being added to the pose. A motion is **accepted** only if `|dx|, |dy| <= max_reasonable_motion_m` and `|dyaw| <= max_reasonable_rotation_deg`; otherwise it is rejected as likely drift/failure and the pose is not updated.

## 4. Configuration (`config/mapping.yaml`)

| Parameter | Value | Meaning |
|-----------|-------|---------|
| `grid.resolution_m` | 0.05 | ~5 cm cells |
| `grid.width_m` / `height_m` | 10.0 / 10.0 | 20 m x 20 m map (centre = rover start) |
| `grid.occupied_threshold` | 0.65 | log-odds above = occupied |
| `grid.free_threshold` | 0.35 | log-odds below = free |
| `grid.hit_odds` | 0.6 | log-odds increment per hit |
| `grid.miss_odds` | 0.3 | log-odds decrement per miss |
| `grid.max_odds` | 5.0 | log-odds clamp |
| `scan_matching.method` | icp | `icp` or `none` |
| `scan_matching.max_correspondence_distance_m` | 0.3 | ICP correspondence radius |
| `scan_matching.max_iterations` | 50 | ICP max iterations |
| `scan_matching.convergence_tolerance_m` | 0.005 | ICP convergence |
| `scan_matching.max_reasonable_motion_m` | 0.5 | reject motion above this |
| `scan_matching.max_reasonable_rotation_deg` | 20.0 | reject rotation above this |
| `pose.initial_pose` | [0, 0, 0] | starting rover pose |
| `map.dir` | data/maps | saved-map directory |
| `map.auto_save_interval_s` | 30 | auto-save period (0 = off) |
| `map.export_format` | both | png, json, or both |

## 5. Drift measurement and reporting

Drift is measured per scan pair and reported in the `drift` field of each mapping result:
- `dx_m`, `dy_m`, `dyaw_deg`: relative motion estimated by ICP
- `rmse`: ICP root-mean-square error (m)
- `iterations`: ICP iterations used
- `accepted`: whether the motion passed the reasonableness check

A rolling `drift_report` (last 200 entries) is kept in the `Mapper`. The dashboard displays the latest drift. Operators should treat accumulated position as **approximate** — drift is unbounded without odometry/IMU/loop closure.

## 6. Limitations (honest, not exaggerated)

1. **No wheel odometry.** Relative motion comes only from ICP scan matching. On featureless walls, repetitive corridors, or when stationary with noisy scans, ICP can diverge or fail.
2. **No IMU.** Yaw drift is uncorrected.
3. **No loop closure / global correction.** The map is locally consistent but can drift globally over time.
4. **Stationary rover = correct local map.** When the rover is still, successive scans overlap well, ICP converges, and the local obstacle map is accurate (verified in Test 5).
5. **ICP cost.** Point-to-point ICP is O(n·m) per iteration; with ~200 points/scan and 50 iterations it runs comfortably on the Pi 5 CPU, but is not suitable for very high-density scans without a KD-tree.

## 7. Map saving / loading

`Mapper.save_map(name)` writes:
- `<name>.json` — full grid (odds, resolution, origin, pose, stats, dimensions), machine-readable
- `<name>.png` — visualisation: unknown=grey, free=white, occupied=black, rover=red dot + red heading arrow

`Mapper.load_map(path_prefix)` restores grid and pose.

API: `POST /api/v1/perception/map/save`, `GET /api/v1/perception/map/image` (live PNG).

## 8. Test procedure

1. **Stationary local map (Test 5a):** Place rover in a fixed location with obstacles at known positions. Run the system. Verify occupied cells appear at the obstacle locations and free cells elsewhere. Map should stabilise (occupied/free cell counts stop growing rapidly).
2. **Controlled movement (Test 5b):** Move the rover a known short distance in a clear area. Compare the ICP-estimated pose change against a tape-measure measurement. Record drift per scan pair.
3. **Drift report:** Check that `drift.accepted` is true for most scans when moving slowly; rejected scans indicate motion too fast or scan mismatch.

## 9. Navigation assistance (separate module)

`pi/navigation/corridor_detection.py` (`CorridorDetector`) consumes the 36-sector summary and produces:
- Blocked/caution/clear sector classification
- Contiguous free corridors (width + clearance)
- Suggested direction (forward-biased)
- Nearest obstacle distance and direction
- Warning state: `none` / `caution` / `blocked`

**Output only — no motor commands.** The rover remains under human teleoperation.

Unknown/invalid sectors are treated as blocked by default (safety).
