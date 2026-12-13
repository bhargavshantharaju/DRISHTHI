"""Unit tests for LiDAR processing (no hardware required)."""

import math
import sys

sys.path.insert(0, "/home/venom/DRISHTI")

from pi.perception.lidar_processing import (
    LidarProcessor, SectorInfo, ObstacleCluster, ProcessedScan,
)


def _make_scan(points, stamp_ms=1000.0, freq=6.0, device="test", healthy=True):
    """points: list of (angle_deg, distance_m, valid)"""
    class P:
        def __init__(self, a, d, v):
            self.angle_deg = a
            self.distance_m = d
            self.valid = v
            self.timestamp_ms = stamp_ms
            self.intensity = 100.0 if v else 0.0
    class S:
        def __init__(self, pts):
            self.points = [P(*p) for p in pts]
            self.stamp_ms = stamp_ms
            self.scan_freq_hz = freq
            self.device = device
            self.healthy = healthy
    return S(points)


def test_sectors_blocked_clear_unknown():
    proc = LidarProcessor(sector_count=36, blocked_distance_m=1.0, caution_distance_m=2.0,
                          treat_unknown_as_blocked=True)
    # Points at angle 0 (forward) and 10 deg. With 36 sectors centred in
    # [-180, 180), angle 0 lands in the sector centred near 5 deg (index 18).
    pts = [
        (0.0, 0.5, True),    # forward, close -> blocked
        (10.0, 5.0, True),   # far -> clear
    ]
    scan = _make_scan(pts)
    out = proc.process(scan)
    assert len(out.sectors) == 36
    # Sectors with valid returns near forward (angle 0) should be blocked.
    near_fwd = [s for s in out.sectors if s.valid and abs(s.centre_angle_deg) <= 10]
    assert near_fwd, "expected at least one valid sector near forward"
    blocked = [s for s in near_fwd if s.state == "blocked"]
    states = ", ".join(f"{s.index}:{s.state}" for s in near_fwd)
    assert blocked, f"expected a blocked sector near forward, states: {states}"
    assert blocked[0].min_distance_m == 0.5
    # A sector with no returns is unknown (treated as blocked).
    empty = [s for s in out.sectors if s.point_count == 0]
    assert len(empty) > 0
    for s in empty:
        assert s.valid is False
        assert s.state == "blocked"  # treat_unknown_as_blocked=True


def test_point_cloud_conversion():
    proc = LidarProcessor()
    # Point at angle 0 (forward), distance 2 -> x=2, y=0
    # Point at angle 90 (left), distance 2 -> x=0, y=2
    scan = _make_scan([(0.0, 2.0, True), (90.0, 2.0, True)])
    out = proc.process(scan)
    xs, ys = out.point_cloud_x, out.point_cloud_y
    assert len(xs) == 2 and len(ys) == 2
    # forward point
    assert abs(xs[0] - 2.0) < 1e-6 and abs(ys[0]) < 1e-6
    # left point
    assert abs(xs[1]) < 1e-6 and abs(ys[1] - 2.0) < 1e-6


def test_invalid_points_excluded_from_cloud():
    proc = LidarProcessor()
    scan = _make_scan([(0.0, 0.5, False), (10.0, 2.0, True)])
    out = proc.process(scan)
    # Only one valid point -> cloud has 1 point
    assert len(out.point_cloud_x) == 1
    assert abs(out.point_cloud_x[0] - 2.0 * math.cos(math.radians(10.0))) < 1e-6


def test_clustering_groups_neighbours():
    proc = LidarProcessor(cluster_min_points=3, cluster_max_distance_m=0.35,
                          cluster_min_distance_m=0.10, cluster_max_distance_m_cap=6.0)
    # A tight cluster of points around (1.0, 0.0)
    pts = []
    for i in range(10):
        ang = math.degrees(math.atan2(0.05 * (i - 5), 1.0))
        dist = math.hypot(1.0, 0.05 * (i - 5))
        pts.append((ang, dist, True))
    scan = _make_scan(pts)
    out = proc.process(scan)
    assert len(out.clusters) >= 1, f"expected at least 1 cluster, got {len(out.clusters)}"
    c = out.clusters[0]
    assert c.point_count >= 3
    assert c.min_distance_m > 0
    assert 0.9 < c.centre_x < 1.1


def test_isolated_noise_discarded():
    proc = LidarProcessor(cluster_min_points=5)
    # Single isolated point
    scan = _make_scan([(0.0, 2.0, True)])
    out = proc.process(scan)
    assert len(out.clusters) == 0, "isolated noise should be discarded"


def test_processed_scan_structure():
    proc = LidarProcessor()
    scan = _make_scan([(0.0, 1.0, True)])
    out = proc.process(scan)
    assert out.stamp_ms == 1000.0
    assert out.scan_freq_hz == 6.0
    assert out.device == "test"
    assert out.healthy is True
    assert isinstance(out.sectors, list) and len(out.sectors) == 36
    assert isinstance(out.clusters, list)


if __name__ == "__main__":
    test_sectors_blocked_clear_unknown()
    test_point_cloud_conversion()
    test_invalid_points_excluded_from_cloud()
    test_clustering_groups_neighbours()
    test_isolated_noise_discarded()
    test_processed_scan_structure()
    print("ALL lidar_processing unit tests PASSED")
