"""DRISHTI_MAPPING_REPAIR_V1
DRISHTI 2D occupancy-grid mapping / local SLAM.

Builds a progressive 2D occupancy map from LiDAR scans:
  * Occupancy grid: free / occupied / unknown cells.
  * Rover pose estimate (x, y, yaw) via scan-to-scan ICP matching.
  * Map visualisation data + saving/loading.

IMPORTANT LIMITATION (documented): with no wheel odometry and no IMU, pose
estimation relies solely on scan-to-scan ICP. This is LOCAL mapping, not global
SLAM. Drift accumulates over time; the system reports scan-matching drift per
scan pair and is ready for later odometry/IMU integration.

Coordinate convention: X = forward, Y = left, yaw = CCW positive degrees.
"""

from __future__ import annotations

import json
import math
import os
import threading
import time
from dataclasses import dataclass, field
from typing import List, Optional, Tuple

import numpy as np


@dataclass
class Pose:
    x_m: float = 0.0
    y_m: float = 0.0
    yaw_deg: float = 0.0

    def copy(self) -> "Pose":
        return Pose(self.x_m, self.y_m, self.yaw_deg)


@dataclass
class MapMeta:
    resolution_m: float = 0.05
    width_m: float = 10.0
    height_m: float = 10.0
    occupied_threshold: float = 0.65
    free_threshold: float = 0.35


@dataclass
class MapStats:
    free_cells: int = 0
    occupied_cells: int = 0
    unknown_cells: int = 0
    total_cells: int = 0
    last_update_ms: float = 0.0
    updates: int = 0


class OccupancyGrid:
    """Log-odds occupancy grid."""

    def __init__(self, resolution_m: float = 0.05,
                 width_m: float = 10.0, height_m: float = 10.0,
                 occupied_threshold: float = 0.65,
                 free_threshold: float = 0.35,
                 hit_odds: float = 0.6, miss_odds: float = 0.3,
                 max_odds: float = 5.0):
        self.resolution = resolution_m
        self.width_m = width_m
        self.height_m = height_m
        # Rolling local-map origin in world coordinates (lower-left corner).
        self.origin_x_m = -width_m / 2.0
        self.origin_y_m = -height_m / 2.0
        self.occupied_threshold = occupied_threshold
        self.free_threshold = free_threshold
        self.hit_odds = hit_odds
        self.miss_odds = miss_odds
        self.max_odds = max_odds

        self.cols = int(width_m / resolution_m)
        self.rows = int(height_m / resolution_m)
        # Log-odds, 0 = unknown prior.
        self.odds = np.zeros((self.rows, self.cols), dtype=np.float32)
        self.stats = MapStats()
        self.stats.total_cells = self.cols * self.rows
        self._lock = threading.Lock()

    # -- coordinate transforms ------------------------------------------

    def world_to_cell(self, x_m: float, y_m: float) -> Tuple[int, int]:
        # floor is required: int() truncates negative values toward zero.
        cx = math.floor((x_m - self.origin_x_m) / self.resolution)
        cy = math.floor((y_m - self.origin_y_m) / self.resolution)
        return int(cx), int(cy)

    def cell_to_world(self, cx: int, cy: int) -> Tuple[float, float]:
        x_m = self.origin_x_m + (cx + 0.5) * self.resolution
        y_m = self.origin_y_m + (cy + 0.5) * self.resolution
        return x_m, y_m

    def in_bounds(self, cx: int, cy: int) -> bool:
        return 0 <= cx < self.cols and 0 <= cy < self.rows

    def recenter_around(self, x_m: float, y_m: float, margin_m: float = 1.0) -> bool:
        """Keep the robot inside a rolling local map, preserving overlap."""
        with self._lock:
            cx, cy = self.world_to_cell(x_m, y_m)
            margin = max(1, int(margin_m / self.resolution))
            if margin <= cx < self.cols - margin and margin <= cy < self.rows - margin:
                return False
            target_x = x_m - self.width_m / 2.0
            target_y = y_m - self.height_m / 2.0
            shift_x = int(round((target_x - self.origin_x_m) / self.resolution))
            shift_y = int(round((target_y - self.origin_y_m) / self.resolution))
            if shift_x == 0 and shift_y == 0:
                return False
            shifted = np.zeros_like(self.odds)  # newly exposed cells are unknown
            old_x0, old_x1 = max(0, shift_x), min(self.cols, self.cols + shift_x)
            old_y0, old_y1 = max(0, shift_y), min(self.rows, self.rows + shift_y)
            new_x0, new_x1 = max(0, -shift_x), min(self.cols, self.cols - shift_x)
            new_y0, new_y1 = max(0, -shift_y), min(self.rows, self.rows - shift_y)
            if old_x1 > old_x0 and old_y1 > old_y0:
                shifted[new_y0:new_y1, new_x0:new_x1] = self.odds[old_y0:old_y1, old_x0:old_x1]
            self.odds = shifted
            self.origin_x_m += shift_x * self.resolution
            self.origin_y_m += shift_y * self.resolution
            self.stats.occupied_cells = int(np.sum(self.odds > self.occupied_threshold))
            self.stats.free_cells = int(np.sum(self.odds < -self.free_threshold))
            self.stats.unknown_cells = self.stats.total_cells - self.stats.occupied_cells - self.stats.free_cells
            return True

    # -- update ---------------------------------------------------------

    def update(self, pose: Pose,
               point_cloud_x: List[float], point_cloud_y: List[float],
               max_range_m: float = 8.0) -> None:
        """Integrate one scan into the grid from the given rover pose.

        Casts rays from the rover to each valid point: free along the ray,
        occupied at the endpoint. Robot pose is in world frame; points are
        in rover frame, so they are rotated/translated into world first.
        """
        yaw = math.radians(pose.yaw_deg)
        ca, sa = math.cos(yaw), math.sin(yaw)
        ox, oy = pose.x_m, pose.y_m

        # Origin cell.
        ocx, ocy = self.world_to_cell(ox, oy)

        with self._lock:
            hits = 0
            misses = 0
            for x_r, y_r in zip(point_cloud_x, point_cloud_y):
                if not math.isfinite(x_r) or not math.isfinite(y_r):
                    continue
                # Transform rover-frame point to world frame.
                x_w = ca * x_r - sa * y_r + ox
                y_w = sa * x_r + ca * y_r + oy
                dist = math.hypot(x_w - ox, y_w - oy)
                if dist < 0.05:
                    continue
                if dist > max_range_m:
                    continue

                ecx, ecy = self.world_to_cell(x_w, y_w)
                if not self.in_bounds(ecx, ecy):
                    continue

                # Ray trace from origin cell to endpoint cell: free cells.
                for cx, cy in self._bresenham(ocx, ocy, ecx, ecy):
                    if not self.in_bounds(cx, cy):
                        continue
                    # Endpoint = occupied; everything before = free.
                    if cx == ecx and cy == ecy:
                        self.odds[cy, cx] = min(self.max_odds,
                                                self.odds[cy, cx] + self.hit_odds)
                        hits += 1
                    else:
                        self.odds[cy, cx] = max(-self.max_odds,
                                                self.odds[cy, cx] - self.miss_odds)
                        misses += 1

            self.stats.occupied_cells = int(np.sum(self.odds > self.occupied_threshold))
            self.stats.free_cells = int(np.sum(self.odds < -self.free_threshold))
            self.stats.unknown_cells = self.stats.total_cells - \
                self.stats.occupied_cells - self.stats.free_cells
            self.stats.last_update_ms = time.time() * 1000.0
            self.stats.updates += 1

    def cell_state(self, cx: int, cy: int) -> str:
        if not self.in_bounds(cx, cy):
            return "unknown"
        v = self.odds[cy, cx]
        if v > self.occupied_threshold:
            return "occupied"
        if v < -self.free_threshold:
            return "free"
        return "unknown"

    def occupancy_array(self) -> np.ndarray:
        with self._lock:
            return self.odds.copy()

    # -- static helpers -------------------------------------------------

    @staticmethod
    def _bresenham(x0: int, y0: int, x1: int, y1: int):
        dx = abs(x1 - x0)
        dy = abs(y1 - y0)
        sx = 1 if x0 < x1 else -1
        sy = 1 if y0 < y1 else -1
        err = dx - dy
        x, y = x0, y0
        while True:
            yield x, y
            if x == x1 and y == y1:
                break
            e2 = 2 * err
            if e2 > -dy:
                err -= dy
                x += sx
            if e2 < dx:
                err += dx
                y += sy

    # -- save / load ----------------------------------------------------

    def save(self, path_prefix: str, pose: Pose, meta: Optional[MapMeta] = None) -> dict:
        os.makedirs(os.path.dirname(path_prefix) if os.path.dirname(path_prefix) else ".",
                    exist_ok=True)
        meta = meta or MapMeta(resolution_m=self.resolution,
                               width_m=self.width_m, height_m=self.height_m,
                               occupied_threshold=self.occupied_threshold,
                               free_threshold=self.free_threshold)
        payload = {
            "resolution_m": meta.resolution_m,
            "width_m": meta.width_m,
            "height_m": meta.height_m,
            "origin_x_m": self.origin_x_m,
            "origin_y_m": self.origin_y_m,
            "occupied_threshold": meta.occupied_threshold,
            "free_threshold": meta.free_threshold,
            "pose": {"x_m": pose.x_m, "y_m": pose.y_m, "yaw_deg": pose.yaw_deg},
            "stats": {
                "free_cells": self.stats.free_cells,
                "occupied_cells": self.stats.occupied_cells,
                "unknown_cells": self.stats.unknown_cells,
                "total_cells": self.stats.total_cells,
                "updates": self.stats.updates,
            },
            "cols": self.cols,
            "rows": self.rows,
            "odds": self.odds.tolist(),
        }
        json_path = path_prefix + ".json"
        with open(json_path, "w") as f:
            json.dump(payload, f)
        return {"json": json_path, "cols": self.cols, "rows": self.rows}

    @staticmethod
    def load(path_prefix: str) -> Tuple["OccupancyGrid", Pose, dict]:
        json_path = path_prefix + ".json"
        with open(json_path) as f:
            payload = json.load(f)
        grid = OccupancyGrid(
            resolution_m=payload["resolution_m"],
            width_m=payload["width_m"],
            height_m=payload["height_m"],
            occupied_threshold=payload["occupied_threshold"],
            free_threshold=payload["free_threshold"],
        )
        grid.origin_x_m = float(payload.get("origin_x_m", -grid.width_m / 2.0))
        grid.origin_y_m = float(payload.get("origin_y_m", -grid.height_m / 2.0))
        grid.cols = payload["cols"]
        grid.rows = payload["rows"]
        grid.odds = np.array(payload["odds"], dtype=np.float32)
        pose = Pose(x_m=payload["pose"]["x_m"],
                    y_m=payload["pose"]["y_m"],
                    yaw_deg=payload["pose"]["yaw_deg"])
        return grid, pose, payload


# ---------------------------------------------------------------------------
# ICP scan matching
# ---------------------------------------------------------------------------


class ICPMatcher:
    """Point-to-point ICP for aligning two scans (in rover/LiDAR frame).

    Returns relative transform (dx, dy, dyaw) from scan A (reference) to
    scan B (current). Lightweight, CPU-friendly.
    """

    def __init__(self, max_correspondence_distance_m: float = 0.3,
                 max_iterations: int = 50,
                 convergence_tolerance_m: float = 0.005):
        self.max_correspondence_distance = max_correspondence_distance_m
        self.max_iterations = max_iterations
        self.convergence_tolerance = convergence_tolerance_m

    def match(self, ref_points: List[Tuple[float, float]],
              cur_points: List[Tuple[float, float]],
              initial_guess: Tuple[float, float, float] = (0.0, 0.0, 0.0)
              ) -> Tuple[float, float, float, float, int]:
        """Align cur to ref.

        Returns (dx, dy, dyaw_deg, rmse, iterations).
        dx/dy in metres, dyaw in degrees. Transform maps cur-frame -> ref-frame:
            p_ref ≈ R(dyaw) * p_cur + (dx, dy)
        """
        ref = np.array(ref_points, dtype=np.float64)
        cur = np.array(cur_points, dtype=np.float64)
        if ref.shape[0] < 10 or cur.shape[0] < 10:
            return 0.0, 0.0, 0.0, float("inf"), 0

        dx, dy, dyaw = initial_guess
        prev_rmse = float("inf")
        iterations = 0

        for it in range(self.max_iterations):
            # Transform current points into ref frame.
            ca, sa = math.cos(dyaw), math.sin(dyaw)
            rot = np.array([[ca, -sa], [sa, ca]])
            tcur = cur @ rot.T + np.array([dx, dy])

            # Nearest-neighbour correspondence.
            # Simple O(n*m) is fine for hundreds of points; use KD-tree if needed.
            correspondences = []
            rmse = 0.0
            n_corr = 0
            for pt in tcur:
                d = ref - pt
                dists = np.sqrt(np.sum(d * d, axis=1))
                j = int(np.argmin(dists))
                if dists[j] < self.max_correspondence_distance:
                    correspondences.append((pt, ref[j]))
                    rmse += dists[j] ** 2
                    n_corr += 1

            if n_corr < 10:
                break

            rmse = math.sqrt(rmse / n_corr)
            iterations = it + 1
            if abs(prev_rmse - rmse) < self.convergence_tolerance:
                break
            prev_rmse = rmse

            # Solve for incremental transform (SVD, Umeyama).
            P = np.array([c[0] for c in correspondences])  # cur side
            Q = np.array([c[1] for c in correspondences])  # ref side
            pm = P.mean(axis=0)
            qm = Q.mean(axis=0)
            Pc = P - pm
            Qc = Q - qm
            H = Pc.T @ Qc
            U, S, Vt = np.linalg.svd(H)
            R = Vt.T @ U.T
            if np.linalg.det(R) < 0:
                Vt[-1, :] *= -1
                R = Vt.T @ U.T
            t = qm - R @ pm

            # Compose incremental with current estimate.
            # new: p_ref = R_inc * (R_cur * p + t_cur) + t_inc
            #      = (R_inc R_cur) p + (R_inc t_cur + t_inc)
            R_cur = np.array([[ca, -sa], [sa, ca]])
            R_new = R @ R_cur
            t_new = R @ np.array([dx, dy]) + t
            dx, dy = float(t_new[0]), float(t_new[1])
            dyaw = math.degrees(math.atan2(R_new[1, 0], R_new[0, 0]))

        return dx, dy, dyaw, rmse, iterations


# ---------------------------------------------------------------------------
# Mapper: ties pose + grid + ICP together
# ---------------------------------------------------------------------------


class Mapper:
    def __init__(self, resolution_m: float = 0.05,
                 width_m: float = 10.0, height_m: float = 10.0,
                 icp_enabled: bool = True,
                 max_correspondence_distance_m: float = 0.3,
                 icp_max_iterations: int = 50,
                 icp_tolerance_m: float = 0.005,
                 max_reasonable_motion_m: float = 0.5,
                 max_reasonable_rotation_deg: float = 20.0,
                 max_icp_rmse_m: float = 0.15,
                 initial_pose: Optional[Tuple[float, float, float]] = None,
                 map_dir: str = "data/maps"):
        self.grid = OccupancyGrid(resolution_m=resolution_m,
                                  width_m=width_m, height_m=height_m)
        self.pose = Pose()
        if initial_pose:
            self.pose.x_m, self.pose.y_m, self.pose.yaw_deg = initial_pose
        self.initial_pose = self.pose.copy()
        self.icp = ICPMatcher(max_correspondence_distance_m=max_correspondence_distance_m,
                              max_iterations=icp_max_iterations,
                              convergence_tolerance_m=icp_tolerance_m) if icp_enabled else None
        self.icp_enabled = icp_enabled
        self.max_reasonable_motion_m = max_reasonable_motion_m
        self.max_reasonable_rotation_deg = max_reasonable_rotation_deg
        self.max_icp_rmse_m = max_icp_rmse_m
        self.map_dir = map_dir
        self._lock = threading.Lock()
        self._prev_points: Optional[List[Tuple[float, float]]] = None
        self._prev_stamp_ms: Optional[float] = None
        self.drift_report: List[dict] = []
        os.makedirs(self.map_dir, exist_ok=True)

    @property
    def pose_readonly(self) -> Pose:
        with self._lock:
            return self.pose.copy()

    def update(self, stamp_ms: float,
               point_cloud_x: List[float], point_cloud_y: List[float],
               max_range_m: float = 8.0) -> dict:
        """Integrate a scan only when it is sufficiently populated and aligned.

        Rejected ICP scans do not alter the occupancy grid and do not replace
        the last accepted reference scan. This prevents a failed match from
        being fed back into subsequent matches or painted into the map.
        """
        pts_rover = [(x, y) for x, y in zip(point_cloud_x, point_cloud_y)
                     if math.isfinite(x) and math.isfinite(y)]
        result = {
            "stamp_ms": stamp_ms,
            "pose": {"x_m": self.pose.x_m, "y_m": self.pose.y_m, "yaw_deg": self.pose.yaw_deg},
            "drift": {"dx_m": 0.0, "dy_m": 0.0, "dyaw_deg": 0.0,
                      "rmse": 0.0, "iterations": 0, "accepted": False},
            "points_used": len(pts_rover),
            "scan_integrated": False,
        }

        with self._lock:
            should_integrate = len(pts_rover) >= 10
            match_accepted = should_integrate
            first_reference = self._prev_points is None

            if not should_integrate:
                result["drift"] = {
                    "dx_m": 0.0, "dy_m": 0.0, "dyaw_deg": 0.0,
                    "rmse": float("inf"), "iterations": 0, "accepted": False,
                    "reason": "too few valid points",
                }
                match_accepted = False
            elif self.icp_enabled and not first_reference:
                dx, dy, dyaw, rmse, iters = self.icp.match(
                    self._prev_points, pts_rover, (0.0, 0.0, 0.0))
                quality_ok = (iters > 0 and math.isfinite(rmse) and
                              rmse <= self.max_icp_rmse_m)
                motion_ok = (abs(dx) <= self.max_reasonable_motion_m and
                             abs(dy) <= self.max_reasonable_motion_m and
                             abs(dyaw) <= self.max_reasonable_rotation_deg)
                match_accepted = quality_ok and motion_ok
                reason = None
                if not quality_ok:
                    reason = (f"ICP quality rejected: iterations={iters}, "
                              f"rmse={rmse:.4f} m, limit={self.max_icp_rmse_m:.3f} m")
                elif not motion_ok:
                    reason = "ICP motion exceeds configured per-scan limit"

                result["drift"] = {
                    "dx_m": dx, "dy_m": dy, "dyaw_deg": dyaw,
                    "rmse": rmse, "iterations": iters,
                    "accepted": match_accepted,
                }
                if reason:
                    result["drift"]["reason"] = reason

                self.drift_report.append({
                    "stamp_ms": stamp_ms, "dx_m": dx, "dy_m": dy,
                    "dyaw_deg": dyaw, "rmse": rmse,
                    "iterations": iters, "accepted": match_accepted,
                    **({"reason": reason} if reason else {}),
                })
                if len(self.drift_report) > 200:
                    self.drift_report.pop(0)

                if match_accepted:
                    ca = math.cos(math.radians(self.pose.yaw_deg))
                    sa = math.sin(math.radians(self.pose.yaw_deg))
                    wx = ca * dx - sa * dy
                    wy = sa * dx + ca * dy
                    self.pose.x_m += wx
                    self.pose.y_m += wy
                    self.pose.yaw_deg += dyaw
                    while self.pose.yaw_deg > 180.0:
                        self.pose.yaw_deg -= 360.0
                    while self.pose.yaw_deg < -180.0:
                        self.pose.yaw_deg += 360.0

            elif should_integrate and first_reference:
                # The first valid scan establishes the local-map reference.
                result["drift"]["accepted"] = True
                result["drift"]["reason"] = "initial reference scan"

            if match_accepted:
                # Keep a rolling 10 m x 10 m local window around the rover.
                self.grid.recenter_around(self.pose.x_m, self.pose.y_m)
                self.grid.update(self.pose, point_cloud_x, point_cloud_y,
                                 max_range_m=max_range_m)
                self._prev_points = pts_rover
                self._prev_stamp_ms = stamp_ms
                result["scan_integrated"] = True

            result["pose"] = {
                "x_m": self.pose.x_m, "y_m": self.pose.y_m,
                "yaw_deg": self.pose.yaw_deg,
            }
            result["stats"] = {
                "free_cells": self.grid.stats.free_cells,
                "occupied_cells": self.grid.stats.occupied_cells,
                "unknown_cells": self.grid.stats.unknown_cells,
                "total_cells": self.grid.stats.total_cells,
                "updates": self.grid.stats.updates,
            }
        return result

    def reset(self, pose: Optional[Pose] = None) -> None:
        with self._lock:
            self.pose = pose.copy() if pose else Pose()
            self.initial_pose = self.pose.copy()
            self._prev_points = None
            self._prev_stamp_ms = None
            self.grid = OccupancyGrid(
                resolution_m=self.grid.resolution,
                width_m=self.grid.width_m, height_m=self.grid.height_m,
                occupied_threshold=self.grid.occupied_threshold,
                free_threshold=self.grid.free_threshold)

    def save_map(self, name: Optional[str] = None) -> dict:
        ts = time.strftime("%Y%m%d-%H%M%S")
        name = name or f"map-{ts}"
        prefix = os.path.join(self.map_dir, name)
        meta_payload = self.grid.save(prefix, self.pose)
        # Also save a PNG visualisation.
        png_path = prefix + ".png"
        self._save_png(png_path)
        return {"json": prefix + ".json", "png": png_path, "name": name,
                "pose": {"x_m": self.pose.x_m, "y_m": self.pose.y_m,
                         "yaw_deg": self.pose.yaw_deg}}

    def load_map(self, path_prefix: str) -> dict:
        self.grid, self.pose, payload = OccupancyGrid.load(path_prefix)
        self._prev_points = None
        self._prev_stamp_ms = None
        return {"pose": {"x_m": self.pose.x_m, "y_m": self.pose.y_m,
                         "yaw_deg": self.pose.yaw_deg},
                "stats": payload.get("stats", {})}

    def _save_png(self, path: str) -> None:
        odds = self.grid.occupancy_array()
        h, w = odds.shape
        img = np.zeros((h, w, 3), dtype=np.uint8)
        # unknown = grey (128), free = white (255), occupied = black (0)
        img[:] = 128
        img[odds < -self.grid.free_threshold] = 255
        img[odds > self.grid.occupied_threshold] = 0
        # Rover pose marker.
        ocx, ocy = self.grid.world_to_cell(self.pose.x_m, self.pose.y_m)
        if self.grid.in_bounds(ocx, ocy):
            cv2_import = None
            import cv2  # local import
            cv2.circle(img, (ocx, ocy), max(2, int(0.2 / self.grid.resolution)),
                       (0, 0, 255), -1)
        os.makedirs(os.path.dirname(path) or ".", exist_ok=True)
        cv2.imwrite(path, img)

    def occupancy_image(self) -> np.ndarray:
        odds = self.grid.occupancy_array()
        h, w = odds.shape
        img = np.full((h, w, 3), 128, dtype=np.uint8)
        img[odds < -self.grid.free_threshold] = 255
        img[odds > self.grid.occupied_threshold] = 0
        ocx, ocy = self.grid.world_to_cell(self.pose.x_m, self.pose.y_m)
        if self.grid.in_bounds(ocx, ocy):
            import cv2
            cv2.circle(img, (ocx, ocy), max(2, int(0.2 / self.grid.resolution)),
                       (0, 0, 255), -1)
            # heading arrow
            length = int(0.5 / self.grid.resolution)
            ax = int(ocx + length * math.cos(math.radians(self.pose.yaw_deg)))
            ay = int(ocy - length * math.sin(math.radians(self.pose.yaw_deg)))
            if self.grid.in_bounds(ax, ay):
                cv2.arrowedLine(img, (ocx, ocy), (ax, ay), (0, 0, 255), 2)
        return img


__all__ = ["Pose", "OccupancyGrid", "ICPMatcher", "Mapper", "MapMeta"]
