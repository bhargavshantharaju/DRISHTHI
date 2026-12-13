"""Unit tests for occupancy-grid mapping (no hardware required)."""

import math
import sys

sys.path.insert(0, "/home/venom/DRISHTI")

from pi.perception.mapping import (
    Pose, OccupancyGrid, ICPMatcher, Mapper,
)


def test_grid_cell_states():
    grid = OccupancyGrid(resolution_m=0.05, width_m=4.0, height_m=4.0,
                         occupied_threshold=0.65, free_threshold=0.35,
                         hit_odds=0.6, miss_odds=0.3, max_odds=5.0)
    cx, cy = grid.world_to_cell(0.0, 0.0)
    assert grid.in_bounds(cx, cy)
    # Unknown prior.
    assert grid.cell_state(cx, cy) == "unknown"
    # Hit (occupied).
    grid.odds[cy, cx] = 1.0
    assert grid.cell_state(cx, cy) == "occupied"
    # Miss (free).
    grid.odds[cy, cx] = -1.0
    assert grid.cell_state(cx, cy) == "free"


def test_grid_save_load_roundtrip(tmp_prefix="/home/venom/drishti_work/testmap"):
    grid = OccupancyGrid(resolution_m=0.05, width_m=4.0, height_m=4.0)
    # Put a known occupied cell.
    cx, cy = grid.world_to_cell(0.5, 0.5)
    grid.odds[cy, cx] = 10.0
    pose = Pose(x_m=0.5, y_m=0.5, yaw_deg=10.0)
    saved = grid.save(tmp_prefix, pose)
    assert "json" in saved
    # Load back.
    g2, pose2, payload = OccupancyGrid.load(tmp_prefix)
    assert g2.cols == grid.cols and g2.rows == grid.rows
    assert abs(g2.odds[cy, cx] - 10.0) < 1e-6
    assert abs(pose2.x_m - 0.5) < 1e-6
    assert abs(pose2.yaw_deg - 10.0) < 1e-6


def test_icp_identity():
    icp = ICPMatcher()
    pts = [(1.0, 0.0), (0.0, 1.0), (-1.0, 0.0), (0.0, -1.0),
           (0.5, 0.5), (-0.5, 0.5), (-0.5, -0.5), (0.5, -0.5),
           (2.0, 0.0), (0.0, 2.0)]
    dx, dy, dyaw, rmse, iters = icp.match(pts, pts, (0.0, 0.0, 0.0))
    assert abs(dx) < 0.01 and abs(dy) < 0.01 and abs(dyaw) < 0.5
    # Already converged: rmse should be ~0 (iters may be 0 if first pass meets tolerance).
    assert rmse < 0.01


def test_icp_translation():
    icp = ICPMatcher(max_correspondence_distance_m=0.5)
    ref = [(1.0, 0.0), (0.0, 1.0), (-1.0, 0.0), (0.0, -1.0),
           (0.5, 0.5), (-0.5, 0.5), (-0.5, -0.5), (0.5, -0.5),
           (2.0, 0.0), (0.0, 2.0)]
    # Current points are ref shifted by (+0.2, -0.15) — within correspondence radius.
    cur = [(x + 0.2, y - 0.15) for x, y in ref]
    dx, dy, dyaw, rmse, iters = icp.match(ref, cur, (0.0, 0.0, 0.0))
    # match returns transform mapping cur->ref, so dx ≈ -0.2, dy ≈ +0.15
    assert abs(dx - (-0.2)) < 0.08, f"dx={dx}"
    assert abs(dy - 0.15) < 0.08, f"dy={dy}"
    assert abs(dyaw) < 2.0


def test_mapper_update_structure():
    mapper = Mapper(resolution_m=0.05, width_m=4.0, height_m=4.0,
                    icp_enabled=False)
    pts_x = [1.0, 1.0, 2.0]
    pts_y = [0.0, 0.5, 0.0]
    res = mapper.update(1000.0, pts_x, pts_y, max_range_m=8.0)
    assert "pose" in res and "drift" in res and "stats" in res
    assert res["points_used"] == 3
    assert res["drift"]["accepted"] is False  # no previous scan to match


def test_mapper_icp_reasonable_rejection():
    mapper = Mapper(resolution_m=0.05, width_m=4.0, height_m=4.0,
                    icp_enabled=True, max_reasonable_motion_m=0.5,
                    max_reasonable_rotation_deg=20.0)
    # First scan
    mapper.update(1000.0, [1.0, 1.1], [0.0, 0.1])
    # Second scan with huge motion -> should be rejected
    res = mapper.update(2000.0, [10.0, 10.1], [0.0, 0.1])
    assert res["drift"]["accepted"] is False


if __name__ == "__main__":
    test_grid_cell_states()
    test_grid_save_load_roundtrip()
    test_icp_identity()
    test_icp_translation()
    test_mapper_update_structure()
    test_mapper_icp_reasonable_rejection()
    print("ALL mapping unit tests PASSED")
