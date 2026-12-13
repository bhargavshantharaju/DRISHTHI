"""Unit tests for sensor fusion timestamp pairing (no hardware required)."""

import sys
import time

sys.path.insert(0, "/home/venom/DRISHTI")

from pi.perception.sensor_fusion import SensorFusion, Calibration


def _make_fusion(max_time_delta_s=0.2):
    cal = Calibration(config_dir="/home/venom/DRISHTI/config/calibration")
    # Calibration dir is empty -> not calibrated -> fusion disabled.
    return SensorFusion(calibration=cal, max_time_delta_s=max_time_delta_s)


def _lidar_entry(stamp_ms, clusters=None, points=None):
    return {"stamp_ms": stamp_ms, "clusters": clusters or [], "points_xy": points}


def test_closest_lidar_scan_selection():
    """Detection paired with temporally-closest LiDAR scan, not just latest."""
    f = _make_fusion()
    # Add scans at t=0, t=500, t=1000 ms.
    f.update_lidar([], 0.0)
    f.update_lidar([], 500.0)
    f.update_lidar([], 1000.0)
    # Camera frame at t=600 -> closest is t=500 (delta 100ms), not t=1000 (delta 400ms).
    entry, delta_s = f._find_closest_lidar_scan(600.0)
    assert entry is not None
    assert abs(entry["stamp_ms"] - 500.0) < 1e-6
    assert abs(delta_s - 0.1) < 1e-6


def test_pair_delta_exceeds_limit_rejected():
    """Pair beyond max_time_delta_s returns None entry / large delta."""
    f = _make_fusion(max_time_delta_s=0.2)
    f.update_lidar([], 0.0)
    # Camera at t=1000 -> delta 1.0s > 0.2s limit.
    entry, delta_s = f._find_closest_lidar_scan(1000.0)
    assert entry is not None
    assert abs(delta_s - 1.0) < 1e-6
    assert delta_s > f.max_time_delta_s


def test_no_camera_stamp_returns_none():
    f = _make_fusion()
    f.update_lidar([], 500.0)
    entry, delta_s = f._find_closest_lidar_scan(None)
    assert entry is None
    assert delta_s is None


def test_empty_lidar_history_returns_none():
    f = _make_fusion()
    entry, delta_s = f._find_closest_lidar_scan(500.0)
    assert entry is None
    assert delta_s is None


def test_bounded_history_drops_oldest():
    cal = Calibration(config_dir="/home/venom/DRISHTI/config/calibration")
    f = SensorFusion(calibration=cal, config={"lidar_history_max_entries": 3})
    for t in [100.0, 200.0, 300.0, 400.0]:
        f.update_lidar([], t)
    assert len(f._lidar_history) == 3
    stamps = [e["stamp_ms"] for e in f._lidar_history]
    assert stamps == [200.0, 300.0, 400.0], stamps


def test_unmatched_assoc_preserves_timestamps():
    f = _make_fusion()
    f.update_lidar([{"cluster_id": 1, "min_distance_m": 1.5}], 1000.0)
    assoc = f._make_unmatched_assoc(950.0, 1000.0, 0.05, "timestamp_mismatch_delta=0.05s")
    assert assoc.matched is False
    assert assoc.distance_m is None
    assert assoc.source_frame_stamp_ms == 950.0
    assert assoc.lidar_scan_stamp_ms == 1000.0
    assert abs(assoc.sensor_pair_delta_s - 0.05) < 1e-6


def test_fusion_reports_uncalibrated_reason():
    f = _make_fusion()
    f.update_camera([], None)
    result = f.fuse()
    assert result.calibration["calibrated"] is False
    # No detections -> empty, but calibration status reported.
    assert result.sensor_health["calibrated"] is False


if __name__ == "__main__":
    test_closest_lidar_scan_selection()
    test_pair_delta_exceeds_limit_rejected()
    test_no_camera_stamp_returns_none()
    test_empty_lidar_history_returns_none()
    test_bounded_history_drops_oldest()
    test_unmatched_assoc_preserves_timestamps()
    test_fusion_reports_uncalibrated_reason()
    print("ALL fusion timestamp pairing unit tests PASSED")
