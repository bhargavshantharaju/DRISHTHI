"""DRISHTI LiDAR Encoder.

Converts raw LiDAR scans into 36-sector obstacle summaries.
All measurements in metres, angles in degrees.
Coordinate convention: X=forward, Y=left, positive angle=CCW.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import List, Optional


@dataclass
class SectorInfo:
    """Single sector obstacle summary."""

    index: int
    start_angle_deg: float
    end_angle_deg: float
    centre_angle_deg: float
    min_distance_m: Optional[float]
    median_distance_m: Optional[float]
    point_count: int
    valid: bool
    state: str  # "blocked" | "caution" | "clear" | "unknown"


@dataclass
class LidarSectorSummary:
    """Complete 36-sector LiDAR summary."""

    sectors: List[SectorInfo]
    stamp_ms: float
    scan_freq_hz: float
    device: str

    @property
    def nearest_distance_m(self) -> Optional[float]:
        """Minimum valid distance across all sectors."""
        valid = [
            s.min_distance_m
            for s in self.sectors
            if s.valid and s.min_distance_m is not None
        ]
        return min(valid) if valid else None

    @property
    def nearest_direction_deg(self) -> Optional[float]:
        """Direction of nearest valid sector."""
        valid = [
            s for s in self.sectors
            if s.valid and s.min_distance_m is not None
        ]
        if not valid:
            return None
        nearest = min(valid, key=lambda s: s.min_distance_m)
        return nearest.centre_angle_deg

    @property
    def blocked_count(self) -> int:
        return sum(1 for s in self.sectors if s.state == "blocked")

    @property
    def caution_count(self) -> int:
        return sum(1 for s in self.sectors if s.state == "caution")

    @property
    def clear_count(self) -> int:
        return sum(1 for s in self.sectors if s.state == "clear")

    @property
    def unknown_count(self) -> int:
        return sum(1 for s in self.sectors if s.state == "unknown")


class LidarEncoder:
    """Encodes raw LiDAR scans into 36-sector summaries.

    Invalid/no-return measurements are kept distinguishable from
    genuinely clear space (valid=False).
    """

    def __init__(
        self,
        sector_count: int = 36,
        min_range_m: float = 0.10,
        max_range_m: float = 8.0,
        blocked_distance_m: float = 1.0,
        caution_distance_m: float = 2.0,
        treat_unknown_as_blocked: bool = True,
    ):
        self.sector_count = sector_count
        self.sector_width_deg = 360.0 / sector_count
        self.min_range_m = min_range_m
        self.max_range_m = max_range_m
        self.blocked_distance_m = blocked_distance_m
        self.caution_distance_m = caution_distance_m
        self.treat_unknown_as_blocked = treat_unknown_as_blocked

    def encode(
        self,
        points: list,
        stamp_ms: float,
        scan_freq_hz: float,
        device: str = "",
    ) -> LidarSectorSummary:
        """Convert raw polar scan points into 36-sector summary.

        Args:
            points: List of dicts with keys: angle_deg, distance_m, valid
            stamp_ms: Scan timestamp in milliseconds
            scan_freq_hz: Scan frequency in Hz
            device: Device identifier string

        Returns:
            LidarSectorSummary with 36 sectors
        """
        # Bucket valid points by sector
        buckets: list = [[] for _ in range(self.sector_count)]

        for p in points:
            if not p.get("valid", False):
                continue
            angle = p.get("angle_deg", 0.0)
            distance = p.get("distance_m", 0.0)
            idx = self._angle_to_sector(angle)
            buckets[idx].append(distance)

        sectors = []
        for i in range(self.sector_count):
            start = i * self.sector_width_deg - 180.0
            end = start + self.sector_width_deg
            centre = (start + end) / 2.0
            # Normalise centre to [-180, 180]
            while centre > 180.0:
                centre -= 360.0
            while centre < -180.0:
                centre += 360.0

            dists = buckets[i]
            if dists:
                dmin = min(dists)
                dmed = sorted(dists)[len(dists) // 2]
                valid = True
                if dmin < self.blocked_distance_m:
                    state = "blocked"
                elif dmin < self.caution_distance_m:
                    state = "caution"
                else:
                    state = "clear"
            else:
                dmin = None
                dmed = None
                valid = False
                state = "unknown" if not self.treat_unknown_as_blocked else "blocked"

            sectors.append(
                SectorInfo(
                    index=i,
                    start_angle_deg=start,
                    end_angle_deg=end,
                    centre_angle_deg=centre,
                    min_distance_m=dmin,
                    median_distance_m=dmed,
                    point_count=len(dists),
                    valid=valid,
                    state=state,
                )
            )

        return LidarSectorSummary(
            sectors=sectors,
            stamp_ms=stamp_ms,
            scan_freq_hz=scan_freq_hz,
            device=device,
        )

    def _angle_to_sector(self, angle_deg: float) -> int:
        """Map angle to sector index."""
        a = angle_deg % 360.0
        if a >= 180.0:
            a -= 360.0
        return int((a + 180.0) / self.sector_width_deg) % self.sector_count

    def encode_points(
        self,
        points_x: list,
        points_y: list,
        stamp_ms: float,
        scan_freq_hz: float,
        device: str = "",
    ) -> LidarSectorSummary:
        """Encode from Cartesian point lists.

        Convenience wrapper that converts points to polar form first.
        """
        points = []
        for x, y in zip(points_x, points_y):
            angle = math.degrees(math.atan2(y, x))
            distance = math.hypot(x, y)
            valid = math.isfinite(x) and math.isfinite(y) and distance > 0
            points.append({
                "angle_deg": angle,
                "distance_m": distance,
                "valid": valid,
            })
        return self.encode(points, stamp_ms, scan_freq_hz, device)


__all__ = ["SectorInfo", "LidarSectorSummary", "LidarEncoder"]