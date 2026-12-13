"""DRISHTI perception manager.

Orchestrates:
  * LiDAR acquisition (pi/sensors/lidar_driver.py)
  * USB camera acquisition (pi/sensors/usb_camera.py)
  * LiDAR processing (sectors, clustering)
  * Occupancy-grid mapping
  * Object detection (OpenCV DNN MobileNet SSD)
  * Camera-LiDAR fusion
  * Navigation assistance

Acquisition and processing run in separate threads. Bounded queues, graceful
shutdown, per-sensor reconnection. A failure in one sensor never kills another.

Provides a thread-safe snapshot of the full perception state for the FastAPI
WebSocket dashboard.
"""

from __future__ import annotations

import copy
import math
import os
import threading
import time
from collections import deque
from typing import Deque, Dict, List, Optional

import numpy as np
import yaml

from pi.sensors.lidar_driver import LidarDriver, LidarConfig, LidarScan
from pi.sensors.usb_camera import UsbCamera, CameraConfig, CameraFrame
from pi.perception.lidar_processing import LidarProcessor
from pi.perception.mapping import Mapper
from pi.perception.object_detection import ObjectDetector
from pi.perception.sensor_fusion import SensorFusion, Calibration
from pi.navigation.corridor_detection import CorridorDetector
from pi.perception.terrain_classifier import TerrainClassifier


class PerceptionManager:
    def __init__(self, project_dir: str = None):
        self.project_dir = project_dir or os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
        self._load_configs()
        self._lock = threading.RLock()

        # ---- sensors ----
        self.lidar = LidarDriver(config=self.lidar_cfg,
                                 scan_callback=self._on_lidar_scan)
        self.camera = UsbCamera(config=self.camera_cfg,
                                frame_callback=self._on_camera_frame)

        # ---- perception ----
        self.lidar_processor = LidarProcessor(
            sector_count=self.nav_cfg["sectors"]["count"],
            min_range_m=self.lidar_cfg.filter_min_valid_range_m,
            max_range_m=self.lidar_cfg.filter_max_valid_range_m,
            blocked_distance_m=self.nav_cfg["sectors"]["blocked_distance_m"],
            caution_distance_m=self.nav_cfg["sectors"]["caution_distance_m"],
            treat_unknown_as_blocked=self.nav_cfg["sectors"]["treat_unknown_as_blocked"],
            cluster_min_points=3,
            cluster_max_distance_m=0.35,
        )
        self.mapper = Mapper(
            resolution_m=self.map_cfg["grid"]["resolution_m"],
            width_m=self.map_cfg["grid"]["width_m"],
            height_m=self.map_cfg["grid"]["height_m"],
            icp_enabled=self.map_cfg["scan_matching"]["method"] == "icp",
            max_correspondence_distance_m=self.map_cfg["scan_matching"][
                "max_correspondence_distance_m"],
            icp_max_iterations=self.map_cfg["scan_matching"]["max_iterations"],
            max_reasonable_motion_m=self.map_cfg["scan_matching"][
                "max_reasonable_motion_m"],
            max_reasonable_rotation_deg=self.map_cfg["scan_matching"][
                "max_reasonable_rotation_deg"],
            initial_pose=tuple(self.map_cfg["pose"]["initial_pose"]),
            map_dir=os.path.join(self.project_dir, self.map_cfg["map"]["dir"]),
        )

        self.detector = ObjectDetector(
            model_dir=os.path.join(self.project_dir, "models/vision"),
            confidence_threshold=0.45,
            input_size=300,
        )

        # Terrain / texture classification (separate from object detection).
        # NOT TRAINED by default: no validated model ships with the repo.
        self.terrain = TerrainClassifier()
        self._last_terrain_ms = 0.0
        self._terrain_interval_s = 1.0

        cal_dir = os.path.join(self.project_dir, self.fusion_cfg["calibration"]["dir"])
        self.calibration = Calibration(config_dir=cal_dir)
        self.fusion = SensorFusion(
            calibration=self.calibration,
            max_association_distance_m=self.fusion_cfg["association"][
                "max_association_distance_m"],
            min_points_in_box=self.fusion_cfg["association"]["min_points_in_box"],
            min_confidence=self.fusion_cfg["association"]["min_confidence"],
            max_time_delta_s=self.fusion_cfg["association"]["max_time_delta_s"],
            camera_mount_translation=tuple(self.fusion_cfg["coordinate"][
                "camera_translation_m"]),
            camera_mount_yaw_deg=self.fusion_cfg["coordinate"]["camera_yaw_deg"],
            lidar_mount_translation=tuple(self.lidar_cfg.mount_translation_m),
            lidar_mount_yaw_deg=self.lidar_cfg.mount_yaw_deg,
            lidar_z_m=self.lidar_cfg.mount_translation_m[2],
        )

        self.nav = CorridorDetector(
            sector_count=self.nav_cfg["sectors"]["count"],
            blocked_distance_m=self.nav_cfg["sectors"]["blocked_distance_m"],
            caution_distance_m=self.nav_cfg["sectors"]["caution_distance_m"],
            treat_unknown_as_blocked=self.nav_cfg["sectors"]["treat_unknown_as_blocked"],
            min_corridor_width_deg=self.nav_cfg["corridor"]["min_width_deg"],
            min_clearance_m=self.nav_cfg["corridor"]["min_clearance_m"],
            forward_cone_half_angle_deg=self.nav_cfg["corridor"][
                "forward_cone_half_angle_deg"],
            max_display_distance_m=self.nav_cfg["object"]["max_display_distance_m"],
        )

        # ---- state snapshot ----
        self.state: Dict = {
            "stamp_ms": 0.0,
            "running": False,
            "lidar": {"healthy": False, "health": {}, "processed": None},
            "camera": {"healthy": False, "health": {}, "latest_frame": None,
                       "preview_jpeg": None},
            "detection": {"healthy": False, "loaded": False, "detections": [],
                          "inference_ms": 0.0, "detection_fps": 0.0,
                          "queue_depth": 0, "dropped_frames": 0,
                          "stale": False, "stale_threshold_s": 0.5},
            "fusion": None,
            "navigation": None,
            "terrain": {"trained": False, "class": "—", "confidence": 0.0,
                        "source": "not-trained", "inference_ms": 0.0,
                        "error": "terrain classifier not trained: no validated model loaded"},
            "mapping": {"pose": {}, "stats": {}, "drift": []},
            "errors": [],
        }
        # Override default stale threshold with configured value.
        self.state["detection"]["stale_threshold_s"] = self._stale_threshold_s

        # ---- bounded queues (drop-oldest, newest-frame priority) ----
        # _camera_queue is no longer used for processing; frames flow directly
        # to the detection queue via _on_camera_frame. Kept only for backwards
        # compatibility with any external consumers.
        self._lidar_queue: Deque = deque(maxlen=5)
        self._camera_queue: Deque = deque(maxlen=1)
        # Detection queue holds only the newest frame; older frames are dropped
        # so inference always runs on the most recent image.
        self._detection_queue: Deque = deque(maxlen=1)

        self._running = False
        self._threads: List[threading.Thread] = []
        self._stop_event = threading.Event()
        self._last_detection_time = 0.0
        # Freshness metrics.
        self._detection_count = 0
        self._detection_fps_t0 = time.time()
        self._frames_dropped = 0
        self._stale_threshold_s = 0.5

        # Start detection worker thread.
        self._det_thread: Optional[threading.Thread] = None

    # ------------------------------------------------------------------ #
    # Config loading
    # ------------------------------------------------------------------ #
    def _load_configs(self):
        pd = self.project_dir

        def load(name):
            p = os.path.join(pd, "config", name)
            with open(p) as f:
                return yaml.safe_load(f)

        self.lidar_raw = load("lidar.yaml")
        self.camera_raw = load("camera.yaml")
        self.fusion_raw = load("fusion.yaml")
        self.nav_raw = load("navigation.yaml")
        self.map_raw = load("mapping.yaml")

        self.lidar_cfg = LidarConfig(os.path.join(pd, "config/lidar.yaml"))
        self.camera_cfg = CameraConfig(os.path.join(pd, "config/camera.yaml"))

        self.lidar_cfg2 = self.lidar_raw
        self.camera_cfg2 = self.camera_raw
        self.fusion_cfg = self.fusion_raw
        self.nav_cfg = self.nav_raw
        self.map_cfg = self.map_raw

        # Frame freshness settings from camera config.
        fresh = self.camera_raw.get("freshness", {}) or {}
        self._stale_threshold_s = float(
            fresh.get("stale_frame_threshold_s", 0.5))
        self._detection_q_maxlen = int(
            fresh.get("detection_queue_maxlen", 1))
        self._camera_q_maxlen = int(
            fresh.get("camera_queue_maxlen", 1))
        # Recreate queues with configured maxlen.
        self._detection_queue = deque(maxlen=max(self._detection_q_maxlen, 1))
        self._camera_queue = deque(maxlen=max(self._camera_q_maxlen, 1))

    # ------------------------------------------------------------------ #
    # Lifecycle
    # ------------------------------------------------------------------ #
    def start(self) -> Dict:
        """Start all acquisition + processing threads. Returns status."""
        if self._running:
            return {"status": "already_running"}

        self._running = True
        self._stop_event.clear()

        # Load detection model in background thread (non-blocking start).
        self._det_thread = threading.Thread(target=self._detection_worker,
                                            name="detection-worker", daemon=True)
        self._det_thread.start()

        # Start sensors.
        self.lidar.start()
        self.camera.start()

        # Main perception spin thread.
        spin = threading.Thread(target=self._spin, name="perception-spin", daemon=True)
        self._threads = [spin]
        spin.start()

        return {
            "status": "started",
            "lidar_mode": self.lidar.health.mode,
            "camera_mode": self.camera.health.mode,
            "detection_loaded": self.detector.is_loaded,
            "fusion_calibrated": self.fusion.calibration_status().get("calibrated", False),
        }

    def stop(self) -> None:
        self._running = False
        self._stop_event.set()
        self.lidar.stop()
        self.camera.stop()
        for t in self._threads:
            if t is not threading.current_thread():
                t.join(timeout=5.0)
        if self._det_thread:
            self._det_thread.join(timeout=5.0)
        self.detector.unload()
        self.state["running"] = False

    # ------------------------------------------------------------------ #
    # Callbacks (sensor threads)
    # ------------------------------------------------------------------ #
    def _on_lidar_scan(self, scan: LidarScan) -> None:
        self._lidar_queue.append(scan)

    def _on_camera_frame(self, frame: CameraFrame) -> None:
        # Camera frame queue (kept minimal; not used for processing downstream).
        self._camera_queue.append(frame)
        # Feed detection queue with the NEWEST frame only. If the queue is
        # full (detection busy), drop the oldest frame so inference always runs
        # on the most recent image. Count dropped frames as a freshness metric.
        if len(self._detection_queue) >= self._detection_queue.maxlen:
            # Drop the stale frame that's waiting.
            try:
                self._detection_queue.popleft()
                self._frames_dropped += 1
            except IndexError:
                pass
        self._detection_queue.append(frame)

    # ------------------------------------------------------------------ #
    # Workers
    # ------------------------------------------------------------------ #
    def _detection_worker(self) -> None:
        """Consume frames, run inference, publish detections. Runs independently.

        Always processes the NEWEST available frame: if multiple frames are
        queued, older ones are dropped (counted as dropped frames) so inference
        runs on the most recent image. Keeps the source frame acquisition
        timestamp attached to every detection.
        """
        # Ensure model loaded.
        self.detector.load()
        while self._running and not self._stop_event.is_set():
            # Drain the queue, keeping only the newest frame.
            frame = None
            while self._detection_queue:
                frame = self._detection_queue.popleft()
            if frame is None:
                self._stop_event.wait(0.01)
                continue
            try:
                result = self.detector.detect(
                    frame.frame, source_frame_stamp_ms=frame.timestamp_ms)
                now_ms = time.time() * 1000.0
                frame_age_s = (now_ms - result.source_frame_stamp_ms) / 1000.0
                stale = frame_age_s > self._stale_threshold_s
                # Detection FPS over a rolling window.
                self._detection_count += 1
                dt = now_ms / 1000.0 - self._detection_fps_t0
                detection_fps = (self._detection_count / dt) if dt > 0 else 0.0
                if dt >= 5.0:
                    self._detection_count = 0
                    self._detection_fps_t0 = now_ms / 1000.0
                with self._lock:
                    self.state["detection"] = {
                        "healthy": result.healthy,
                        "loaded": self.detector.is_loaded,
                        "load_error": self.detector.load_error,
                        # Frame acquisition timestamp (ms, host wall-clock) — the
                        # timestamp to use for LiDAR pairing, NOT inference time.
                        "source_frame_stamp_ms": result.source_frame_stamp_ms,
                        "inference_start_ms": result.inference_start_ms,
                        "inference_completion_ms": result.inference_completion_ms,
                        "inference_ms": result.inference_ms,
                        "avg_inference_ms": self.detector.average_inference_ms(),
                        "detection_fps": round(detection_fps, 2),
                        "queue_depth": len(self._detection_queue),
                        "dropped_frames": self._frames_dropped,
                        "frame_age_s": round(frame_age_s, 4),
                        "stale": stale,
                        "stale_threshold_s": self._stale_threshold_s,
                        "detections": [
                            {
                                "track_id": d.track_id,
                                "class_id": d.class_id,
                                "class_name": d.class_name,
                                "confidence": d.confidence,
                                "bbox": d.bbox,
                                "centroid": d.centroid,
                                "lidar_association": {},
                            }
                            for d in result.detections
                        ],
                        "error": result.error,
                    }
                    self.state["detection"]["healthy"] = result.healthy
            except Exception as e:
                self._record_error(f"detection: {e}")

    def _spin(self) -> None:
        """Main perception spin: process lidar, map, fuse, navigate."""
        while self._running and not self._stop_event.is_set():
            # Process one lidar scan if available.
            scan = None
            if self._lidar_queue:
                scan = self._lidar_queue.popleft()
            if scan is not None:
                self._process_lidar_scan(scan)

            # If detection ready and camera frame available, fuse.
            # (detection runs on latest camera frame in worker; we combine
            #  latest detection + latest lidar in fusion.)
            self._run_fusion_and_nav()
            self._classify_terrain()
            self._stop_event.wait(0.01)

    def _process_lidar_scan(self, scan: LidarScan) -> None:
        try:
            processed = self.lidar_processor.process(scan)
            # Map update.
            map_result = self.mapper.update(
                scan.stamp_ms,
                processed.point_cloud_x,
                processed.point_cloud_y,
                max_range_m=self.lidar_cfg.filter_max_valid_range_m,
            )
            # Feed fusion with clusters.
            clusters_serial = [
                {
                    "cluster_id": c.cluster_id,
                    "centre_x": c.centre_x,
                    "centre_y": c.centre_y,
                    "nearest_point_x": c.nearest_point_x,
                    "nearest_point_y": c.nearest_point_y,
                    "min_distance_m": c.min_distance_m,
                    "angular_extent_deg": c.angular_extent_deg,
                    "point_count": c.point_count,
                    "min_x": c.min_x, "max_x": c.max_x,
                    "min_y": c.min_y, "max_y": c.max_y,
                }
                for c in processed.clusters
            ]
            # Points for projection (Nx2).
            pts_xy = np_pts = None
            try:
                import numpy as np
                valid_pts = [(p["x"], p["y"]) for p in processed.points
                             if p["valid"] and math.isfinite(p["x"])]
                pts_xy = np.array(valid_pts, dtype=np.float64) if valid_pts else None
            except Exception:
                pts_xy = None
            self.fusion.update_lidar(clusters_serial, scan.stamp_ms, pts_xy)

            with self._lock:
                self.state["lidar"] = {
                    "healthy": scan.healthy,
                    "health": {
                        "connected": self.lidar.health.connected,
                        "scanning": self.lidar.health.scanning,
                        "mode": self.lidar.health.mode,
                        "scan_freq_hz": self.lidar.health.scan_freq_hz,
                        "last_scan_ms": self.lidar.health.last_scan_ms,
                        "error": self.lidar.health.error,
                        "init_failures": self.lidar.health.init_failures,
                        "reconnect_attempts": self.lidar.health.reconnect_attempts,
                    },
                    "processed": {
                        "stamp_ms": processed.stamp_ms,
                        "scan_freq_hz": processed.scan_freq_hz,
                        "device": processed.device,
                        "point_count": len(processed.point_cloud_x),
                        "point_cloud_x": processed.point_cloud_x,
                        "point_cloud_y": processed.point_cloud_y,
                        "sectors": [
                            {
                                "index": s.index,
                                "centre_angle_deg": s.centre_angle_deg,
                                "min_distance_m": s.min_distance_m,
                                "median_distance_m": s.median_distance_m,
                                "point_count": s.point_count,
                                "valid": s.valid,
                                "state": s.state,
                            }
                            for s in processed.sectors
                        ],
                        "clusters": clusters_serial,
                    },
                    "mapping": map_result,
                }
                self.state["mapping"] = {
                    "pose": map_result["pose"],
                    "stats": map_result["stats"],
                    "drift": map_result["drift"],
                }
        except Exception as e:
            self._record_error(f"lidar_processing: {e}")

    def _run_fusion_and_nav(self) -> None:
        with self._lock:
            detections = list(self.state["detection"]["detections"])
            lidar_state = self.state["lidar"]["processed"]
            mapping = self.state["mapping"]

        if not detections and not lidar_state:
            return

        # Build fused objects: attach latest lidar cluster associations.
        # SensorFusion.fuse() expects camera detections; we already have detection
        # list with empty lidar_association. Run fusion using stored lidar data.
        # Convert detection dicts -> Detection-like objects.
        # SensorFusion.fuse uses its internal camera/lidar buffers. We'll call
        # update_camera then fuse.
        cam_dets = []
        for d in detections:
            cam_dets.append(type("D", (), {
                "track_id": d["track_id"], "class_name": d["class_name"],
                "confidence": d["confidence"], "bbox": d["bbox"],
                "centroid": d["centroid"],
            })())
        # Pair detections with LiDAR using the source FRAME ACQUISITION
        # timestamp, not the inference-completion or fusion-call time.
        # Using inference time here inflated the sensor-pair delta (the
        # detector runs ~100-150 ms after capture), causing valid pairs to be
        # rejected against the 0.2 s max_time_delta_s threshold.
        cam_stamp_ms = self.state["detection"].get("source_frame_stamp_ms")
        try:
            self.fusion.update_camera(cam_dets, cam_stamp_ms)
            result = self.fusion.fuse()
            # Attach inference latency (separate from acquisition/pairing time).
            if result is not None:
                inf_ms = self.state["detection"].get("inference_ms")
                if inf_ms is not None:
                    result.sensor_health["inference_latency_ms"] = float(inf_ms)
        except Exception as e:
            self._record_error(f"fusion: {e}")
            result = None

        # Navigation advice from sectors.
        sectors = []
        if lidar_state:
            for s in lidar_state["sectors"]:
                sectors.append(type("S", (), {
                    "index": s["index"], "centre_angle_deg": s["centre_angle_deg"],
                    "min_distance_m": s["min_distance_m"], "point_count": s["point_count"],
                    "valid": s["valid"], "state": s["state"],
                })())
            nav_advice = self.nav.assess(sectors, time.time() * 1000.0,
                                         associated_objects=result.camera_detections if result else [])
        else:
            nav_advice = None

        with self._lock:
            if result:
                self.state["fusion"] = {
                    "stamp_ms": result.stamp_ms,
                    "calibration": result.calibration,
                    "sensor_health": result.sensor_health,
                    "detections": [
                        {
                            "track_id": o.track_id,
                            "class_name": o.class_name,
                            "confidence": o.confidence,
                            "bbox": o.bbox,
                            "centroid_px": o.centroid_px,
                            "lidar_association": {
                                "matched": o.lidar_association.matched,
                                "distance_m": o.lidar_association.distance_m,
                                "cluster_id": o.lidar_association.cluster_id,
                                "association_confidence": o.lidar_association.association_confidence,
                                "reason": o.lidar_association.reason,
                                "supporting_points": o.lidar_association.supporting_points,
                                "source_frame_stamp_ms": o.lidar_association.source_frame_stamp_ms,
                                "lidar_scan_stamp_ms": o.lidar_association.lidar_scan_stamp_ms,
                                "sensor_pair_delta_s": o.lidar_association.sensor_pair_delta_s,
                            },
                        }
                        for o in result.camera_detections
                    ],
                    "unmatched_cluster_count": len(result.unmatched_clusters),
                    # Timing diagnostics (host wall-clock ms / seconds).
                    "source_frame_stamp_ms": result.camera_detections[0].stamp_ms if result.camera_detections else None,
                    "frame_age_s": result.sensor_health.get("frame_age_s"),
                    "sensor_pair_delta_s": result.sensor_health.get("time_delta_s"),
                    "inference_latency_ms": result.sensor_health.get("inference_latency_ms"),
                    "accepted_associations": result.sensor_health.get("accepted_associations"),
                    "rejected_associations": result.sensor_health.get("rejected_associations"),
                    "projected_points": result.projected_points,
                }
            if nav_advice:
                self.state["navigation"] = {
                    "stamp_ms": nav_advice.stamp_ms,
                    "suggested_direction_deg": nav_advice.suggested_direction_deg,
                    "suggested_corridor": (
                        {
                            "centre_angle_deg": nav_advice.suggested_corridor.centre_angle_deg,
                            "width_deg": nav_advice.suggested_corridor.width_deg,
                            "min_clearance_m": nav_advice.suggested_corridor.min_clearance_m,
                            "score": nav_advice.suggested_corridor.score,
                        } if nav_advice.suggested_corridor else None),
                    "nearest_obstacle_distance_m": nav_advice.nearest_obstacle_distance_m,
                    "nearest_obstacle_direction_deg": nav_advice.nearest_obstacle_direction_deg,
                    "clearance_m": nav_advice.clearance_m,
                    "blocked_sectors": [
                        {
                            "index": s.index, "centre_angle_deg": s.centre_angle_deg,
                            "min_distance_m": s.min_distance_m, "state": s.state,
                            "blocked": s.blocked,
                        } for s in nav_advice.blocked_sectors
                    ],
                    "corridors": [
                        {
                            "centre_angle_deg": c.centre_angle_deg,
                            "width_deg": c.width_deg,
                            "min_clearance_m": c.min_clearance_m,
                            "score": c.score,
                        } for c in nav_advice.corridors
                    ],
                    "warning_state": nav_advice.warning_state,
                    "reason": nav_advice.reason,
                    "associated_objects": nav_advice.associated_objects,
                }
            self.state["stamp_ms"] = time.time() * 1000.0

    def _classify_terrain(self) -> None:
        """Classify terrain texture at a bounded rate (~1 Hz).

        Runs only when a frame is available. With no trained model loaded it
        reports NOT TRAINED without running inference.
        """
        now_ms = time.time() * 1000.0
        if now_ms - self._last_terrain_ms < self._terrain_interval_s * 1000.0:
            return
        self._last_terrain_ms = now_ms
        try:
            frame = self.camera.get_latest_frame()
        except Exception:
            frame = None
        if frame is None:
            return
        result = self.terrain.classify(frame.frame)
        with self._lock:
            self.state["terrain"] = {
                "trained": self.terrain.is_trained,
                "class": result.class_name or "—",
                "confidence": round(result.confidence, 3),
                "source": result.source,
                "inference_ms": round(result.inference_ms, 1),
                "error": result.error or "",
            }


    def _record_error(self, msg: str) -> None:
        with self._lock:
            errs = self.state.setdefault("errors", [])
            errs.append({"t": time.time() * 1000.0, "msg": msg})
            if len(errs) > 100:
                errs.pop(0)

    # ------------------------------------------------------------------ #
    # Snapshot for dashboard
    # ------------------------------------------------------------------ #
    def snapshot(self) -> Dict:
        with self._lock:
            snap = copy.deepcopy(self.state)
        snap["running"] = self._running
        # Camera health + preview.
        ch = self.camera.health
        snap["camera"]["healthy"] = self.camera.is_healthy
        snap["camera"]["health"] = {
            "connected": ch.connected, "capturing": ch.capturing,
            "device": ch.device,
            "width": ch.width, "height": ch.height,
            "fps": ch.fps, "fps_capture": ch.fps_capture,
            "mode": ch.mode, "error": ch.error,
        }
        # NOTE: preview_jpeg is intentionally NOT included in the WebSocket
        # snapshot. The dashboard consumes the MJPEG stream endpoint instead;
        # embedding a base64 JPEG in every 20 Hz snapshot would be an
        # unaccounted, multi-megabit uplink payload. Preview JPEG encoding is
        # cached in the MJPEG stream and the /camera/preview endpoint.
        return snap

    # ------------------------------------------------------------------ #
    # Map save
    # ------------------------------------------------------------------ #
    def save_map(self, name: Optional[str] = None) -> Dict:
        return self.mapper.save_map(name)

    # health
    def health_summary(self) -> Dict:
        return {
            "lidar_connected": self.lidar.health.connected,
            "lidar_scanning": self.lidar.health.scanning,
            "lidar_mode": self.lidar.health.mode,
            "camera_connected": self.camera.health.connected,
            "camera_capturing": self.camera.health.capturing,
            "camera_mode": self.camera.health.mode,
            "detection_loaded": self.detector.is_loaded,
            "fusion_calibrated": self.fusion.calibration_status().get("calibrated", False),
            "running": self._running,
        }


__all__ = ["PerceptionManager"]
