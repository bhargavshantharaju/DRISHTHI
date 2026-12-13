"""DRISHTI LiDAR scan processing.

Converts raw polar scans into:
  * Cartesian point cloud (project convention: X=forward, Y=left, CCW positive)
  * 36-sector obstacle summary (min/median distance, point count, validity, state)
  * Obstacle clusters (spatially neighbouring returns grouped together)

Invalid / no-return measurements are kept distinguishable from genuinely clear
space (valid=False, distance set to max_range).
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import List, Optional

import numpy as np


# ---------------------------------------------------------------------------
# Data structures
# ---------------------------------------------------------------------------


@dataclass
class SectorInfo:
    index: int
    start_angle_deg: float
    end_angle_deg: float
    centre_angle_deg: float
    min_distance_m: Optional[float]
    median_distance_m: Optional[float]
    point_count: int
    valid: bool            # True if at least one valid return in sector
    state: str             # "blocked" | "caution" | "clear" | "unknown"


@dataclass
class ObstacleCluster:
    cluster_id: int
    centre_x: float        # rover frame, metres
    centre_y: float
    nearest_point_x: float
    nearest_point_y: float
    min_distance_m: float
    angular_extent_deg: float
    point_count: int
    # Bounding box of the cluster in rover frame.
    min_x: float
    max_x: float
    min_y: float
    max_y: float


@dataclass
class ProcessedScan:
    stamp_ms: float
    scan_freq_hz: float
    device: str
    # Raw points in rover frame (post mounting transform).
    points: List[dict]
    # Cartesian point cloud (valid points only).
    point_cloud_x: List[float]
    point_cloud_y: List[float]
    # Sectors.
    sectors: List[SectorInfo]
    # Clusters.
    clusters: List[ObstacleCluster]
    healthy: bool


# ---------------------------------------------------------------------------
# Processing
# ---------------------------------------------------------------------------


class LidarProcessor:
    def __init__(self,
                 sector_count: int = 36,
                 min_range_m: float = 0.10,
                 max_range_m: float = 8.0,
                 blocked_distance_m: float = 1.0,
                 caution_distance_m: float = 2.0,
                 treat_unknown_as_blocked: bool = True,
                 cluster_min_points: int = 3,
                 cluster_max_distance_m: float = 0.35,
                 cluster_min_distance_m: float = 0.10,
                 cluster_max_distance_m_cap: float = 6.0):
        self.sector_count = sector_count
        self.sector_width_deg = 360.0 / sector_count
        self.min_range_m = min_range_m
        self.max_range_m = max_range_m
        self.blocked_distance_m = blocked_distance_m
        self.caution_distance_m = caution_distance_m
        self.treat_unknown_as_blocked = treat_unknown_as_blocked
        self.cluster_min_points = cluster_min_points
        self.cluster_max_distance_m = cluster_max_distance_m
        self.cluster_min_distance_m = cluster_min_distance_m
        self.cluster_max_distance_m_cap = cluster_max_distance_m_cap

    # -- public API -----------------------------------------------------

    def process(self, scan) -> ProcessedScan:
        """Convert a LidarScan (real or simulated) into a ProcessedScan."""
        points = []
        cloud_x: List[float] = []
        cloud_y: List[float] = []

        for p in scan.points:
            if not p.valid or not math.isfinite(p.distance_m):
                points.append({
                    "angle_deg": p.angle_deg,
                    "distance_m": p.distance_m,
                    "valid": False,
                    "x": float("nan"),
                    "y": float("nan"),
                })
                continue
            ang = math.radians(p.angle_deg)
            x = p.distance_m * math.cos(ang)   # forward
            y = p.distance_m * math.sin(ang)   # left
            points.append({
                "angle_deg": p.angle_deg,
                "distance_m": p.distance_m,
                "valid": True,
                "x": x,
                "y": y,
            })
            cloud_x.append(x)
            cloud_y.append(y)

        sectors = self._compute_sectors(points)
        clusters = self._cluster(points)

        return ProcessedScan(
            stamp_ms=scan.stamp_ms,
            scan_freq_hz=scan.scan_freq_hz,
            device=scan.device,
            points=points,
            point_cloud_x=cloud_x,
            point_cloud_y=cloud_y,
            sectors=sectors,
            clusters=clusters,
            healthy=scan.healthy,
        )

    # -- sectors --------------------------------------------------------

    def _angle_to_sector(self, angle_deg: float) -> int:
        # Normalise to [-180, 180) to match sector centres (computed in
        # [-180, 180) in _compute_sectors), so angle 0 (forward) lands in the
        # sector centred near 0 rather than the sector centred near -180.
        a = angle_deg % 360.0
        if a >= 180.0:
            a -= 360.0
        return int((a + 180.0) / self.sector_width_deg) % self.sector_count

    def _compute_sectors(self, points: List[dict]) -> List[SectorInfo]:
        # Bucket valid points by sector.
        buckets: List[List[float]] = [[] for _ in range(self.sector_count)]
        for p in points:
            if not p["valid"]:
                continue
            idx = self._angle_to_sector(p["angle_deg"])
            buckets[idx].append(p["distance_m"])

        sectors: List[SectorInfo] = []
        for i in range(self.sector_count):
            start = i * self.sector_width_deg - 180.0
            end = start + self.sector_width_deg
            centre = (start + end) / 2.0
            # Normalise centre to [-180, 180].
            while centre > 180.0:
                centre -= 360.0
            while centre < -180.0:
                centre += 360.0
            dists = buckets[i]
            if dists:
                dmin = min(dists)
                dmed = float(np.median(dists))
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
            sectors.append(SectorInfo(
                index=i,
                start_angle_deg=start,
                end_angle_deg=end,
                centre_angle_deg=centre,
                min_distance_m=dmin,
                median_distance_m=dmed,
                point_count=len(dists),
                valid=valid,
                state=state,
            ))
        return sectors

    # -- clustering -----------------------------------------------------

    def _cluster(self, points: List[dict]) -> List[ObstacleCluster]:
        """Spatial clustering of valid points (simple grid-based BFS).

        Groups neighbouring valid points into clusters. Isolated noise points
        (clusters below cluster_min_points) are discarded.
        """
        valid_pts = [(p["x"], p["y"], p["angle_deg"], p["distance_m"])
                     for p in points if p["valid"] and math.isfinite(p["x"])]
        if not valid_pts:
            return []

        # Spatial grid: bucket points into cells of cluster_max_distance_m.
        cell = self.cluster_max_distance_m
        grid: dict = {}
        for xi, yi, ang, dist in valid_pts:
            gx = int(math.floor(xi / cell))
            gy = int(math.floor(yi / cell))
            grid.setdefault((gx, gy), []).append((xi, yi, ang, dist))

        visited = set()
        clusters: List[ObstacleCluster] = []
        cluster_id = 0

        # Index each point to a grid cell key for BFS neighbour lookup.
        pt_cell: List[tuple] = []
        for xi, yi, ang, dist in valid_pts:
            pt_cell.append((int(math.floor(xi / cell)), int(math.floor(yi / cell))))

        # BFS over grid cells.
        for start_idx in range(len(valid_pts)):
            if start_idx in visited:
                continue
            # BFS
            queue = [start_idx]
            visited.add(start_idx)
            members: List[int] = []
            while queue:
                cur = queue.pop()
                members.append(cur)
                cx, cy = pt_cell[cur]
                # Check neighbouring cells (3x3).
                for dx in (-1, 0, 1):
                    for dy in (-1, 0, 1):
                        for (nx, ny, _, _) in grid.get((cx + dx, cy + dy), []):
                            # Find index of this point — we stored by value; rebuild.
                            pass
                # To keep it simple and correct, do distance-based neighbour
                # expansion among unvisited points.
                for j in range(len(valid_pts)):
                    if j in visited:
                        continue
                    xj, yj, _, _ = valid_pts[j]
                    if math.hypot(xj - valid_pts[cur][0], yj - valid_pts[cur][1]) <= cell:
                        visited.add(j)
                        queue.append(j)

            if len(members) < self.cluster_min_points:
                continue

            xs = [valid_pts[m][0] for m in members]
            ys = [valid_pts[m][1] for m in members]
            angs = [valid_pts[m][2] for m in members]
            dists = [valid_pts[m][3] for m in members]
            min_dist = min(dists)
            # Nearest point = the point with min distance.
            ni = dists.index(min_dist)
            # Angular extent.
            a_min, a_max = min(angs), max(angs)
            extent = a_max - a_min
            # Handle wrap-around.
            if extent > 180.0:
                # points span across 0/360; compute circular extent
                s = sorted(((a + 360.0) if a < 0 else a) for a in angs)
                # largest gap
                max_gap = 0.0
                for k in range(len(s)):
                    gap = s[(k + 1) % len(s)] - s[k]
                    if k == len(s) - 1:
                        gap = s[0] + 360.0 - s[k]
                    if gap > max_gap:
                        max_gap = gap
                extent = 360.0 - max_gap

            cluster_id += 1
            clusters.append(ObstacleCluster(
                cluster_id=cluster_id,
                centre_x=float(np.mean(xs)),
                centre_y=float(np.mean(ys)),
                nearest_point_x=xs[ni],
                nearest_point_y=ys[ni],
                min_distance_m=float(min_dist),
                angular_extent_deg=float(extent),
                point_count=len(members),
                min_x=float(min(xs)), max_x=float(max(xs)),
                min_y=float(min(ys)), max_y=float(max(ys)),
            ))

        # Filter out clusters too close (below min_range, likely sensor noise)
        # or too far (unreliable).
        clusters = [c for c in clusters
                    if self.cluster_min_distance_m <= c.min_distance_m <= self.cluster_max_distance_m_cap]
        clusters.sort(key=lambda c: c.min_distance_m)
        # Re-index after filtering.
        for i, c in enumerate(clusters, start=1):
            c.cluster_id = i
        return clusters
