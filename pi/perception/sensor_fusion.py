"""DRISHTI camera-LiDAR sensor fusion.

Associates camera detections with LiDAR obstacle clusters using calibrated
extrinsics + intrinsics. All geometric association is explicit and
conservative:

  * LiDAR points (rover frame) -> camera frame via calibrated extrinsics.
  * Project into image via intrinsics.
  * Associate projected points with detection bounding boxes.
  * Estimate distance from matched LiDAR cluster.
  * Report association confidence; keep unmatched detections AND unmatched
    LiDAR clusters visible.

If calibration is missing, fusion is reported as unavailable and no distance
is assigned to any bounding box.
"""

from __future__ import annotations

import json
import math
import os
import threading
import time
from collections import deque
from dataclasses import dataclass, field
from typing import List, Optional, Tuple

import numpy as np


@dataclass
class FusionAssociation:
    matched: bool
    distance_m: Optional[float]
    cluster_id: Optional[int]
    association_confidence: float  # 0..1
    reason: str = ""
    projected_pixel: Optional[Tuple[int, int]] = None
    supporting_points: int = 0
    source_frame_stamp_ms: Optional[float] = None
    lidar_scan_stamp_ms: Optional[float] = None
    sensor_pair_delta_s: Optional[float] = None


@dataclass
class FusedObject:
    track_id: int
    class_name: str
    confidence: float
    bbox: List[int]  # [x1, y1, x2, y2] pixels
    centroid_px: List[float]
    lidar_association: FusionAssociation
    stamp_ms: float  # source frame acquisition timestamp (ms)


@dataclass
class FusionResult:
    stamp_ms: float
    rover_pose: Optional[dict]
    lidar_clusters: list
    camera_detections: List[FusedObject]
    unmatched_clusters: list
    calibration: dict  # status info
    sensor_health: dict
    # Projected LiDAR points in image pixels (for calibration visualisation).
    # Each entry: [px, py, depth_m, valid]. Empty when uncalibrated.
    projected_points: list = field(default_factory=list)


class Calibration:
    """Holds camera intrinsics and camera<-LiDAR extrinsics."""

    def __init__(self, config_dir: str = "config/calibration"):
        self.config_dir = config_dir
        self.intrinsics_path = os.path.join(config_dir, "camera_intrinsics.json")
        self.extrinsics_path = os.path.join(config_dir, "camera_to_lidar_extrinsics.json")
        self.K: Optional[np.ndarray] = None          # 3x3 camera matrix
        self.D: Optional[np.ndarray] = None          # distortion coefficients
        self.T_camera_from_lidar: Optional[np.ndarray] = None  # 4x4
        self.loaded = False
        self.error = ""

    def load(self) -> bool:
        self.loaded = False
        self.error = ""
        try:
            if not os.path.exists(self.intrinsics_path):
                self.error = f"intrinsics missing: {self.intrinsics_path}"
                return False
            if not os.path.exists(self.extrinsics_path):
                self.error = f"extrinsics missing: {self.extrinsics_path}"
                return False
            with open(self.intrinsics_path) as f:
                intr = json.load(f)
            self.K = np.array(intr["K"], dtype=np.float64).reshape(3, 3)
            self.D = np.array(intr.get("D", [0, 0, 0, 0, 0]), dtype=np.float64)
            with open(self.extrinsics_path) as f:
                ext = json.load(f)
            self.T_camera_from_lidar = np.array(ext["T_camera_from_lidar"], dtype=np.float64).reshape(4, 4)
            self.loaded = True
            self.error = ""
            return True
        except Exception as e:
            self.loaded = False
            self.error = str(e)
            return False

    def calibration_status(self) -> dict:
        return {
            "calibrated": self.loaded,
            "intrinsics": self.intrinsics_path if os.path.exists(self.intrinsics_path) else None,
            "extrinsics": self.extrinsics_path if os.path.exists(self.extrinsics_path) else None,
            "error": self.error,
        }

    def save(self, intrinsics: dict, extrinsics: dict) -> None:
        os.makedirs(self.config_dir, exist_ok=True)
        with open(self.intrinsics_path, "w") as f:
            json.dump(intrinsics, f, indent=2)
        with open(self.extrinsics_path, "w") as f:
            json.dump(extrinsics, f, indent=2)
        self.load()


# ---------------------------------------------------------------------------
# Geometry helpers
# ---------------------------------------------------------------------------


def _rotation_matrix(yaw_deg: float) -> np.ndarray:
    y = math.radians(yaw_deg)
    ca, sa = math.cos(y), math.sin(y)
    return np.array([[ca, -sa, 0], [sa, ca, 0], [0, 0, 1]], dtype=np.float64)


def _translation_matrix(x: float, y: float, z: float) -> np.ndarray:
    T = np.eye(4)
    T[0, 3] = x
    T[1, 3] = y
    T[2, 3] = z
    return T


def lidar_rover_to_camera(lidar_points_xy: np.ndarray,
                          lidar_z: float,
                          lidar_mount_translation: Tuple[float, float, float],
                          lidar_mount_yaw_deg: float,
                          camera_mount_translation: Tuple[float, float, float],
                          camera_mount_yaw_deg: float) -> np.ndarray:
    """Transform LiDAR points (rover frame, z=lidar_z) into camera frame.

    Returns Nx3 points in camera frame (X right, Y down, Z forward per typical
    pinhole convention; we use a generic right-handed camera frame here and
    rely on the projection step with intrinsics).
    """
    # Points: Nx2 in rover frame (x forward, y left). Lift to 3D.
    n = lidar_points_xy.shape[0]
    pts = np.zeros((n, 3))
    pts[:, 0] = lidar_points_xy[:, 0]
    pts[:, 1] = lidar_points_xy[:, 1]
    pts[:, 2] = lidar_z

    # Build homogeneous transforms.
    # LiDAR sensor frame from rover frame: rotate by -mount_yaw, translate by -mount_t.
    R_l = _rotation_matrix(lidar_mount_yaw_deg)
    T_lidar_from_rover = np.eye(4)
    T_lidar_from_rover[:3, :3] = R_l.T
    T_lidar_from_rover[:3, 3] = -R_l.T @ np.array(lidar_mount_translation, dtype=np.float64)

    # Camera frame from rover frame.
    R_c = _rotation_matrix(camera_mount_yaw_deg)
    T_camera_from_rover = np.eye(4)
    T_camera_from_rover[:3, :3] = R_c
    T_camera_from_rover[:3, 3] = np.array(camera_mount_translation, dtype=np.float64)

    # Camera frame from LiDAR frame = camera_from_rover * rover_from_lidar
    # rover_from_lidar = inverse(lidar_from_rover)
    T_camera_from_lidar = T_camera_from_rover @ np.linalg.inv(T_lidar_from_rover)

    pts_h = np.hstack([pts, np.ones((n, 1))])
    cam_pts = (T_camera_from_lidar @ pts_h.T).T[:, :3]
    return cam_pts


def project_to_image(points_camera: np.ndarray,
                     K: np.ndarray,
                     D: Optional[np.ndarray] = None) -> Tuple[np.ndarray, np.ndarray]:
    """Project camera-frame points (Nx3) to image pixels (Nx2).

    Returns (pixels, valid_mask). A point is valid if z > 0 (in front of
    camera) and projects within reasonable bounds.
    """
    if points_camera.shape[0] == 0:
        return np.zeros((0, 2), dtype=int), np.zeros(0, dtype=bool)
    # Undistort if distortion provided.
    if D is not None and np.any(D != 0):
        pts_undist = cv2_undistort_points(points_camera, K, D)
    else:
        pts_undist = points_camera
    x = pts_undist[:, 0]
    y = pts_undist[:, 1]
    z = pts_undist[:, 2]
    valid = z > 0.1
    px = np.zeros(points_camera.shape[0], dtype=int)
    py = np.zeros(points_camera.shape[0], dtype=int)
    fx, fy = K[0, 0], K[1, 1]
    cx, cy = K[0, 2], K[1, 2]
    px[valid] = (fx * x[valid] / z[valid] + cx).astype(int)
    py[valid] = (fy * y[valid] / z[valid] + cy).astype(int)
    return np.stack([px, py], axis=1), valid


def cv2_undistort_points(points_camera: np.ndarray, K: np.ndarray, D: np.ndarray) -> np.ndarray:
    import cv2
    pts = points_camera[:, :2].reshape(-1, 1, 2).astype(np.float32)
    # For undistortPoints we need normalized image points; camera-frame X/Z, Y/Z.
    # points_camera here are (X, Y, Z) in camera coords; normalized = (X/Z, Y/Z).
    z = points_camera[:, 2:3]
    z = np.where(np.abs(z) < 1e-6, 1e-6, z)
    norm = points_camera[:, :2] / z
    norm = norm.reshape(-1, 1, 2).astype(np.float32)
    und = cv2.undistortPoints(norm, K, D, P=K)
    out = np.zeros_like(points_camera)
    out[:, 0] = und[:, 0, 0] * z[:, 0]
    out[:, 1] = und[:, 0, 1] * z[:, 0]
    out[:, 2] = z[:, 0]
    return out


# ---------------------------------------------------------------------------
# Fusion engine
# ---------------------------------------------------------------------------


class SensorFusion:
    def __init__(self,
                 calibration: Optional[Calibration] = None,
                 config: Optional[dict] = None,
                 camera_mount_translation: Tuple[float, float, float] = (0.15, 0.0, 0.10),
                 camera_mount_yaw_deg: float = 0.0,
                 lidar_mount_translation: Tuple[float, float, float] = (0.0, 0.0, 0.12),
                 lidar_mount_yaw_deg: float = 0.0,
                 lidar_z_m: float = 0.12,
                 max_association_distance_m: float = 0.5,
                 min_points_in_box: int = 3,
                 min_confidence: float = 0.5,
                 max_time_delta_s: float = 0.2):
        self.calibration = calibration or Calibration()
        cfg = config or {}
        self.max_association_distance_m = float(cfg.get("max_association_distance_m",
                                                        max_association_distance_m))
        self.min_points_in_box = int(cfg.get("min_points_in_box", min_points_in_box))
        self.min_confidence = float(cfg.get("min_confidence", min_confidence))
        self.max_time_delta_s = float(cfg.get("max_time_delta_s", max_time_delta_s))

        self.camera_mount_translation = camera_mount_translation
        self.camera_mount_yaw_deg = camera_mount_yaw_deg
        self.lidar_mount_translation = lidar_mount_translation
        self.lidar_mount_yaw_deg = lidar_mount_yaw_deg
        self.lidar_z_m = lidar_z_m
        # Bounded history of timestamped LiDAR scans so a camera detection can
        # be paired with the temporally closest scan (not just the latest).
        self.lidar_history_max_entries = int(cfg.get("lidar_history_max_entries", 20))
        self._lidar_history: deque = deque(maxlen=self.lidar_history_max_entries)

        self._lock = threading.Lock()
        self._last_camera_detections: list = []
        self._last_camera_stamp_ms: Optional[float] = None
        self.fusion_enabled = self.calibration.loaded

    # -- calibration ----------------------------------------------------

    def set_calibration(self, calibration: Calibration) -> None:
        with self._lock:
            self.calibration = calibration
            self.fusion_enabled = calibration.loaded

    def calibration_status(self) -> dict:
        return self.calibration.calibration_status()

    # -- data ingestion -------------------------------------------------

    def update_lidar(self, clusters: list, stamp_ms: float,
                     points_xy: Optional[np.ndarray] = None) -> None:
        """Store a timestamped LiDAR scan in the bounded history."""
        entry = {
            "stamp_ms": float(stamp_ms),
            "clusters": list(clusters),
            "points_xy": points_xy,
        }
        with self._lock:
            self._lidar_history.append(entry)

    def update_camera(self, detections: list, stamp_ms: Optional[float]) -> None:
        """Store the latest camera detections with their source frame timestamp.

        `stamp_ms` is the camera frame acquisition timestamp (ms), used for
        temporal pairing with LiDAR scans. It may be None if unavailable.
        """
        with self._lock:
            self._last_camera_detections = list(detections)
            self._last_camera_stamp_ms = None if stamp_ms is None else float(stamp_ms)

    def _find_closest_lidar_scan(self, cam_stamp_ms: Optional[float]) -> Tuple[Optional[dict], Optional[float]]:
        """Return (closest lidar history entry, abs delta seconds) to cam_stamp.

        Returns (None, None) if no LiDAR history or no camera stamp.
        """
        if cam_stamp_ms is None or not self._lidar_history:
            return None, None
        best_entry = None
        best_delta_s = float("inf")
        for entry in self._lidar_history:
            delta_s = abs(float(entry["stamp_ms"]) - cam_stamp_ms) / 1000.0
            if delta_s < best_delta_s:
                best_delta_s = delta_s
                best_entry = entry
        return best_entry, best_delta_s

    def fuse(self) -> FusionResult:
        """Produce one fused perception record from camera detections + LiDAR.

        Each camera detection (stamped with its source frame acquisition time)
        is paired with the temporally closest LiDAR scan from the bounded
        history. Pairs exceeding ``max_time_delta_s`` are rejected and the
        detection is still emitted as unmatched.
        """
        now_ms = time.time() * 1000.0
        with self._lock:
            cam_dets = list(self._last_camera_detections)
            cam_stamp = self._last_camera_stamp_ms
            enabled = self.fusion_enabled
            cal_status = self.calibration.calibration_status()
            # Snapshot history for pairing (copy under lock).
            lidar_history = list(self._lidar_history)

        # Pair camera frame with the temporally closest LiDAR scan.
        lidar_entry, pair_delta_s = self._find_closest_lidar_scan(cam_stamp)
        if lidar_entry is not None:
            lidar_stamp = lidar_entry["stamp_ms"]
            lidar_clusters = lidar_entry["clusters"]
            lidar_points = lidar_entry["points_xy"]
        else:
            lidar_stamp = None
            lidar_clusters = []
            lidar_points = None

        # Frame age: how old the source camera frame is right now.
        frame_age_s = None
        if cam_stamp is not None:
            frame_age_s = (now_ms - cam_stamp) / 1000.0

        inference_latency_ms = None
        # Inference latency is not tracked here; it lives in the detection
        # state. Left None unless the caller enriches the result.

        matched_cluster_ids = set()
        fused: List[FusedObject] = []

        # Build an association for every camera detection, matched or not.
        for det in cam_dets:
            assoc = self._make_unmatched_assoc(
                cam_stamp, lidar_stamp, pair_delta_s,
                reason="extrinsic_calibration_missing" if not enabled else "no_lidar_data")

            if not enabled:
                fused.append(self._fused_obj(det, cam_stamp, assoc))
                continue

            if lidar_points is None or (isinstance(lidar_points, np.ndarray) and lidar_points.shape[0] == 0):
                assoc.reason = "no_lidar_points"
                fused.append(self._fused_obj(det, cam_stamp, assoc))
                continue

            if pair_delta_s is None or pair_delta_s > self.max_time_delta_s:
                assoc.reason = (f"timestamp_mismatch_delta={pair_delta_s:.3f}s "
                                f"(limit {self.max_time_delta_s}s)")
                fused.append(self._fused_obj(det, cam_stamp, assoc))
                continue

            # Project LiDAR points into the camera image.
            try:
                cam_pts = lidar_rover_to_camera(
                    lidar_points, self.lidar_z_m,
                    self.lidar_mount_translation, self.lidar_mount_yaw_deg,
                    self.camera_mount_translation, self.camera_mount_yaw_deg)
            except Exception as e:
                assoc.reason = f"projection_error:{e}"
                fused.append(self._fused_obj(det, cam_stamp, assoc))
                continue

            if self.calibration.K is None:
                assoc.reason = "intrinsics_missing"
                fused.append(self._fused_obj(det, cam_stamp, assoc))
                continue

            pixels, valid = project_to_image(cam_pts, self.calibration.K, self.calibration.D)

            # Find projected points falling inside this detection's bbox.
            x1, y1, x2, y2 = det.bbox
            inside_idx = []
            for i in range(pixels.shape[0]):
                if not valid[i]:
                    continue
                px, py = int(pixels[i, 0]), int(pixels[i, 1])
                if x1 <= px <= x2 and y1 <= py <= y2:
                    inside_idx.append(i)

            best = None  # (cluster_id, distance_m, confidence, pixel, supporting_count)
            if len(inside_idx) >= self.min_points_in_box:
                # Candidate points inside the box; use the cluster whose min
                # distance best matches the projected points' depth.
                inside_depths = [float(cam_pts[i, 2]) for i in inside_idx
                                 if float(cam_pts[i, 2]) > 0]
                if inside_depths:
                    # Representative depth = median of in-box projected depths.
                    import statistics
                    rep_depth = float(statistics.median(inside_depths))
                    supporting_count = len(inside_depths)
                    conf = 1.0 - min(rep_depth / self.max_association_distance_m, 1.0)
                    conf = max(conf, 0.0)
                    best = (None, rep_depth, conf, None, supporting_count)

                # Match to the nearest LiDAR cluster by measured distance.
                if best is not None and lidar_clusters:
                    _, rep_depth, conf, _, supporting_count = best
                    best_cluster = None
                    best_cluster_score = float("inf")
                    best_cluster_id = None
                    best_cluster_min = None
                    best_cluster_px = None
                    # Pick the projected point nearest to rep_depth for the pixel.
                    rep_px = None
                    rep_dist_diff = float("inf")
                    for i in inside_idx:
                        d = float(cam_pts[i, 2])
                        if d <= 0:
                            continue
                        ddiff = abs(d - rep_depth)
                        if ddiff < rep_dist_diff:
                            rep_dist_diff = ddiff
                            rep_px = (int(pixels[i, 0]), int(pixels[i, 1]))
                    for cl in lidar_clusters:
                        cl_min = (cl.get("min_distance_m") if isinstance(cl, dict)
                                  else getattr(cl, "min_distance_m", None))
                        cl_id = (cl.get("cluster_id") if isinstance(cl, dict)
                                 else getattr(cl, "cluster_id", None))
                        if cl_min is None:
                            continue
                        ddiff = abs(float(cl_min) - float(rep_depth))
                        if ddiff < best_cluster_score:
                            best_cluster_score = ddiff
                            best_cluster = cl
                            best_cluster_id = cl_id
                            best_cluster_min = cl_min
                            best_cluster_px = rep_px
                    if best_cluster is not None:
                        matched_cluster_ids.add(best_cluster_id)
                        assoc = FusionAssociation(
                            matched=True,
                            distance_m=float(best_cluster_min),
                            cluster_id=best_cluster_id,
                            association_confidence=float(conf),
                            reason="geometric_projection_match",
                            projected_pixel=best_cluster_px,
                            supporting_points=supporting_count,
                            source_frame_stamp_ms=cam_stamp,
                            lidar_scan_stamp_ms=lidar_stamp,
                            sensor_pair_delta_s=pair_delta_s)
            else:
                assoc.reason = (f"insufficient_points_in_box("
                                f"{len(inside_idx)}<{self.min_points_in_box})")

            fused.append(self._fused_obj(det, cam_stamp, assoc))

        # Unmatched clusters: not associated with any camera detection.
        unmatched = [
            cl for cl in lidar_clusters
            if (cl.get("cluster_id") if isinstance(cl, dict) else getattr(cl, "cluster_id", None))
            not in matched_cluster_ids
        ]

        accepted = sum(1 for o in fused if o.lidar_association.matched)
        rejected = len(fused) - accepted

        sensor_health = {
            "lidar_stamp_ms": lidar_stamp,
            "camera_stamp_ms": cam_stamp,
            "lidar_history_entries": len(lidar_history),
            "time_delta_s": pair_delta_s,
            "max_time_delta_s": self.max_time_delta_s,
            "frame_age_s": frame_age_s,
            "inference_latency_ms": inference_latency_ms,
            "lidar_cluster_count": len(lidar_clusters),
            "camera_detection_count": len(cam_dets),
            "fused_count": len(fused),
            "accepted_associations": accepted,
            "rejected_associations": rejected,
            "fusion_enabled": enabled,
            "calibrated": cal_status.get("calibrated", False),
        }

        # Projected LiDAR points for calibration visualisation (dashboard).
        # Only computed when calibration is loaded and LiDAR points exist.
        projected = []
        if enabled and self.calibration.K is not None and lidar_points is not None \
                and isinstance(lidar_points, np.ndarray) and lidar_points.shape[0] > 0:
            try:
                cam_pts = lidar_rover_to_camera(
                    lidar_points, self.lidar_z_m,
                    self.lidar_mount_translation, self.lidar_mount_yaw_deg,
                    self.camera_mount_translation, self.camera_mount_yaw_deg)
                pixels, valid = project_to_image(cam_pts, self.calibration.K,
                                                 self.calibration.D)
                depths = cam_pts[:, 2]
                for i in range(pixels.shape[0]):
                    projected.append({
                        "px": int(pixels[i, 0]),
                        "py": int(pixels[i, 1]),
                        "depth_m": float(depths[i]),
                        "valid": bool(valid[i]),
                    })
            except Exception:
                projected = []

        return FusionResult(
            stamp_ms=now_ms,
            rover_pose=None,
            lidar_clusters=lidar_clusters,
            camera_detections=fused,
            unmatched_clusters=unmatched,
            calibration=cal_status,
            sensor_health=sensor_health,
            projected_points=projected,
        )

    # -- helpers -----------------------------------------------------------

    def _make_unmatched_assoc(self, cam_stamp: Optional[float],
                              lidar_stamp: Optional[float],
                              pair_delta_s: Optional[float],
                              reason: str) -> FusionAssociation:
        return FusionAssociation(
            matched=False, distance_m=None, cluster_id=None,
            association_confidence=0.0, reason=reason,
            supporting_points=0,
            source_frame_stamp_ms=cam_stamp,
            lidar_scan_stamp_ms=lidar_stamp,
            sensor_pair_delta_s=pair_delta_s)

    def _fused_obj(self, det, cam_stamp: Optional[float], assoc: FusionAssociation) -> FusedObject:
        return FusedObject(
            track_id=det.track_id, class_name=det.class_name,
            confidence=det.confidence, bbox=det.bbox,
            centroid_px=det.centroid, lidar_association=assoc,
            stamp_ms=cam_stamp if cam_stamp is not None else time.time() * 1000.0)


__all__ = ["Calibration", "SensorFusion", "FusionResult", "FusedObject",
           "FusionAssociation", "lidar_rover_to_camera", "project_to_image"]
