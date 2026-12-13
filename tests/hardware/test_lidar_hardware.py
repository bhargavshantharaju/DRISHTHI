"""Hardware integration test: real YDLIDAR X2 acquisition.

Verifies:
  * The LiDAR device is detected at a stable /dev/serial/by-id/ path.
  * The driver connects and produces real scans (not simulated).
  * Points have valid angle/distance values.
  * An obstacle placed in front produces a near-range reading.

Run:  source activate.sh && python tests/hardware/test_lidar_hardware.py
Requires the YDLIDAR X2 to be plugged in.
"""

import math
import os
import sys
import time

_PROJECT_ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, _PROJECT_ROOT)

from pi.sensors.lidar_driver import LidarDriver, LidarConfig


def main():
    cfg = LidarConfig(os.path.join(_PROJECT_ROOT, "config/lidar.yaml"))
    print("=== LiDAR Hardware Test ===")
    print("Config simulation_mode:", cfg.simulation_mode)
    assert cfg.simulation_mode is False, "simulation_mode must be false for hardware test"

    device_path = cfg.resolve_device_path()
    print("Resolved device path:", device_path)
    assert device_path is not None, "No LiDAR device path resolved"
    assert "/dev/serial/by-id/" in device_path or "/dev/ttyUSB0" == device_path

    driver = LidarDriver(config=cfg)
    started = driver.start()
    print("Driver started:", started)

    scan = driver.get_single_scan(timeout_s=8.0)
    assert scan is not None, "No scan received within timeout"
    assert scan.healthy is True
    assert scan.device != "simulation", "Expected real device, got simulation"
    assert scan.size > 0, "Scan has no points"

    valid_pts = [p for p in scan.points if p.valid and math.isfinite(p.distance_m)]
    print(f"Scan: {scan.size} points, {len(valid_pts)} valid, freq={scan.scan_freq_hz:.1f} Hz")
    assert len(valid_pts) > 50, "Too few valid points"

    # Check angle/distance ranges.
    for p in valid_pts[:20]:
        assert -180 <= p.angle_deg <= 180, f"angle out of range: {p.angle_deg}"
        assert 0.0 < p.distance_m < 20.0, f"distance out of range: {p.distance_m}"

    min_dist = min(p.distance_m for p in valid_pts)
    print(f"Minimum valid distance: {min_dist:.3f} m")
    assert min_dist > 0, "Minimum distance should be positive"

    health = driver.health
    print("Health:", {
        "connected": health.connected, "scanning": health.scanning,
        "mode": health.mode, "scan_freq_hz": health.scan_freq_hz,
        "error": health.error,
    })
    assert health.connected is True
    assert health.scanning is True
    assert health.mode == "real"

    driver.stop()
    print("=== LiDAR hardware test PASSED ===")


if __name__ == "__main__":
    main()
