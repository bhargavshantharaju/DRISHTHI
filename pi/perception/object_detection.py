"""DRISHTI on-device object detection.

Runs a lightweight pretrained MobileNet SSD (Caffe) model through OpenCV DNN
on the Raspberry Pi 5 CPU. No GPU, no cloud, no training.

Model: MobileNet SSD trained on COCO (VOC classes). 20 object classes +
background. Chosen because:
  * Single caffemodel + prototxt (~23 MB) — small download, no framework install
    beyond OpenCV (already present).
  * Runs on CPU via OpenCV DNN_BACKEND_DEFAULT / DNN_TARGET_CPU.
  * Reasonable speed/accuracy trade-off for Pi 5 at 300x300 input.

Limitations (documented, not exaggerated):
  * Detects only the 20 VOC/COCO classes below — not "every real-world object".
  * No depth from the model alone; distance comes only from LiDAR fusion.
  * Small/distant/occluded objects are missed; confidence reflects classifier
    certainty, not measurement precision.

Classes (MobileNet SSD / VOC):
background, aeroplane, bicycle, bird, boat, bottle, bus, car, cat, chair,
cow, diningtable, dog, horse, motorbike, person, pottedplant, sheep, sofa,
train, tvmonitor
"""

from __future__ import annotations

import hashlib
import json
import math
import os
import threading
import time
from dataclasses import dataclass, field
from typing import Callable, List, Optional

import cv2
import numpy as np


# VOC / MobileNet SSD class labels (index == class id - 1, 0 = background).
CLASS_LABELS = [
    "background", "aeroplane", "bicycle", "bird", "boat", "bottle", "bus",
    "car", "cat", "chair", "cow", "diningtable", "dog", "horse", "motorbike",
    "person", "pottedplant", "sheep", "sofa", "train", "tvmonitor",
]


@dataclass
class Detection:
    track_id: int
    class_id: int
    class_name: str
    confidence: float
    bbox: List[int]  # [x1, y1, x2, y2] in pixels
    centroid: List[float]  # [cx, cy] in pixels
    lidar_association: dict = field(default_factory=dict)


@dataclass
class DetectionResult:
    # Time the source camera frame was acquired (ms, host wall-clock). This is
    # the timestamp that must be used for temporal pairing with LiDAR scans, NOT
    # the inference completion time.
    source_frame_stamp_ms: float
    # Inference timing (ms, host wall-clock), kept separate from the frame
    # acquisition timestamp so they are never confused.
    inference_start_ms: float = 0.0
    inference_completion_ms: float = 0.0
    inference_ms: float = 0.0
    detections: List[Detection] = field(default_factory=list)
    frame_width: int = 0
    frame_height: int = 0
    model: str = ""
    healthy: bool = False
    error: str = ""


class ObjectDetector:
    def __init__(self,
                 model_dir: str = "models/vision",
                 prototxt: Optional[str] = None,
                 caffemodel: Optional[str] = None,
                 confidence_threshold: float = 0.45,
                 input_size: int = 300,
                 max_detections: int = 20,
                 nms_threshold: float = 0.45):
        self.model_dir = model_dir
        self.prototxt = prototxt or os.path.join(model_dir, "MobileNetSSD_deploy.prototxt")
        self.caffemodel = caffemodel or os.path.join(model_dir, "mobilenet_iter_73000.caffemodel")
        self.confidence_threshold = confidence_threshold
        self.input_size = input_size
        self.max_detections = max_detections
        self.nms_threshold = nms_threshold

        self._net: Optional[cv2.dnn.Net] = None
        self._lock = threading.Lock()
        self._loaded = False
        self._load_error = ""
        self._inference_times: List[float] = []
        self._next_track_id = 1
        # Simple tracker: map track_id -> last centroid + class + ttl.
        self._tracks: dict = {}

    # -- lifecycle ------------------------------------------------------

    def load(self) -> bool:
        """Load the model. Returns True on success."""
        if self._loaded:
            return True
        if not os.path.exists(self.prototxt):
            self._load_error = f"prototxt not found: {self.prototxt}"
            return False
        if not os.path.exists(self.caffemodel):
            self._load_error = f"caffemodel not found: {self.caffemodel}"
            return False
        try:
            self._net = cv2.dnn.readNetFromCaffe(self.prototxt, self.caffemodel)
            # Prefer CPU (Pi 5 has no CUDA in this env).
            self._net.setPreferableBackend(cv2.dnn.DNN_BACKEND_DEFAULT)
            self._net.setPreferableTarget(cv2.dnn.DNN_TARGET_CPU)
            self._loaded = True
            self._load_error = ""
            return True
        except Exception as e:
            self._load_error = str(e)
            self._net = None
            return False

    @property
    def is_loaded(self) -> bool:
        return self._loaded

    @property
    def load_error(self) -> str:
        return self._load_error

    def unload(self) -> None:
        with self._lock:
            self._net = None
            self._loaded = False

    # -- inference ------------------------------------------------------

    def detect(self, frame: np.ndarray,
               source_frame_stamp_ms: Optional[float] = None) -> DetectionResult:
        """Run inference on a BGR frame. Never raises; reports errors in result.

        `source_frame_stamp_ms` is the host wall-clock time (ms) at which the
        source camera frame was acquired. If provided it is preserved as
        ``source_frame_stamp_ms`` on the result and must be used for temporal
        pairing with LiDAR scans. If not provided, the result is stamped with
        the current wall-clock time (inference start) and pairing accuracy
        degrades.
        """
        inference_start_ms = time.time() * 1000.0
        # Preserve the camera frame's acquisition timestamp for pairing.
        if source_frame_stamp_ms is not None:
            stamp_ms = float(source_frame_stamp_ms)
        else:
            stamp_ms = inference_start_ms
        result = DetectionResult(
            source_frame_stamp_ms=stamp_ms,
            inference_start_ms=inference_start_ms,
            inference_completion_ms=0.0,
            inference_ms=0.0,
            detections=[],
            frame_width=int(frame.shape[1]),
            frame_height=int(frame.shape[0]),
            model=os.path.basename(self.caffemodel),
            healthy=False,
        )
        if not self._loaded or self._net is None:
            result.error = self._load_error or "model not loaded"
            result.healthy = False
            return result

        try:
            blob = cv2.dnn.blobFromImage(
                frame, 0.007843, (self.input_size, self.input_size), 127.5, swapRB=True, crop=False)
            t0 = time.time()
            with self._lock:
                self._net.setInput(blob)
                det = self._net.forward()
            inference_end_ms = time.time() * 1000.0
            # Both start and end are in ms; duration in ms.
            inference_ms = inference_end_ms - inference_start_ms
            result.inference_start_ms = inference_start_ms
            result.inference_completion_ms = inference_end_ms
            result.inference_ms = inference_ms
            self._inference_times.append(inference_ms)
            if len(self._inference_times) > 100:
                self._inference_times.pop(0)
        except Exception as e:
            result.error = f"inference error: {e}"
            result.healthy = False
            return result

        h, w = frame.shape[:2]
        raw: List[Detection] = []
        for i in range(det.shape[2]):
            confidence = float(det[0, 0, i, 2])
            if confidence < self.confidence_threshold:
                continue
            class_id = int(det[0, 0, i, 1])
            if class_id < 0 or class_id >= len(CLASS_LABELS):
                continue
            x1 = int(det[0, 0, i, 3] * w)
            y1 = int(det[0, 0, i, 4] * h)
            x2 = int(det[0, 0, i, 5] * w)
            y2 = int(det[0, 0, i, 6] * h)
            # Clamp.
            x1 = max(0, min(w - 1, x1)); y1 = max(0, min(h - 1, y1))
            x2 = max(0, min(w - 1, x2)); y2 = max(0, min(h - 1, y2))
            if x2 <= x1 or y2 <= y1:
                continue
            cx = (x1 + x2) / 2.0
            cy = (y1 + y2) / 2.0
            raw.append(Detection(
                track_id=-1,  # assigned by tracker
                class_id=class_id,
                class_name=CLASS_LABELS[class_id],
                confidence=confidence,
                bbox=[x1, y1, x2, y2],
                centroid=[cx, cy],
            ))

        # NMS by class (suppress overlapping same-class boxes).
        raw = self._non_max_suppression(raw)
        raw = raw[:self.max_detections]

        # Simple centroid tracker for consistent IDs across frames.
        tracked = self._track(raw)

        result.detections = tracked
        result.inference_ms = inference_ms
        result.healthy = True
        return result

    def average_inference_ms(self) -> float:
        if not self._inference_times:
            return 0.0
        return sum(self._inference_times) / len(self._inference_times)

    # -- internals ------------------------------------------------------

    def _non_max_suppression(self, dets: List[Detection]) -> List[Detection]:
        if not dets:
            return []
        # Group by class, apply NMS per class.
        by_class: dict = {}
        for d in dets:
            by_class.setdefault(d.class_id, []).append(d)
        out: List[Detection] = []
        for cid, group in by_class.items():
            group.sort(key=lambda d: d.confidence, reverse=True)
            keep: List[Detection] = []
            for d in group:
                overlap = False
                for k in keep:
                    if self._iou(d.bbox, k.bbox) > self.nms_threshold:
                        overlap = True
                        break
                if not overlap:
                    keep.append(d)
            out.extend(keep)
        out.sort(key=lambda d: d.confidence, reverse=True)
        return out

    @staticmethod
    def _iou(a: List[int], b: List[int]) -> float:
        x1 = max(a[0], b[0]); y1 = max(a[1], b[1])
        x2 = min(a[2], b[2]); y2 = min(a[3], b[3])
        if x2 <= x1 or y2 <= y1:
            return 0.0
        inter = (x2 - x1) * (y2 - y1)
        aa = (a[2] - a[0]) * (a[3] - a[1])
        bb = (b[2] - b[0]) * (b[3] - b[1])
        return inter / (aa + bb - inter + 1e-6)

    def _track(self, dets: List[Detection]) -> List[Detection]:
        """Simple nearest-centroid tracker with TTL. Assigns stable track IDs."""
        new_tracks: dict = {}
        max_dist_px = 60.0
        ttl = 5  # frames

        # Decrement TTL on existing tracks.
        to_remove = []
        for tid, tr in self._tracks.items():
            tr["ttl"] -= 1
            if tr["ttl"] <= 0:
                to_remove.append(tid)
        for tid in to_remove:
            del self._tracks[tid]

        for d in dets:
            best_tid = -1
            best_dist = max_dist_px
            for tid, tr in self._tracks.items():
                if tr["class_id"] != d.class_id:
                    continue
                dist = math.hypot(d.centroid[0] - tr["centroid"][0],
                                  d.centroid[1] - tr["centroid"][1])
                if dist < best_dist:
                    best_dist = dist
                    best_tid = tid
            if best_tid >= 0:
                d.track_id = best_tid
                self._tracks[best_tid] = {
                    "centroid": d.centroid,
                    "class_id": d.class_id,
                    "ttl": ttl,
                }
            else:
                d.track_id = self._next_track_id
                self._next_track_id += 1
                self._tracks[d.track_id] = {
                    "centroid": d.centroid,
                    "class_id": d.class_id,
                    "ttl": ttl,
                }
            new_tracks[d.track_id] = True
        return dets

    def draw(self, frame: np.ndarray, detections: List[Detection]) -> np.ndarray:
        """Draw bounding boxes + labels on a copy of the frame."""
        out = frame.copy()
        for d in detections:
            x1, y1, x2, y2 = d.bbox
            color = (0, 255, 0)
            label = f"{d.class_name} {d.confidence:.2f} id{d.track_id}"
            # LiDAR distance tag if associated.
            la = d.lidar_association
            if la.get("matched") and la.get("distance_m") is not None:
                label += f" | {la['distance_m']:.2f}m"
                color = (0, 200, 255)
            cv2.rectangle(out, (x1, y1), (x2, y2), color, 2)
            (tw, th), _ = cv2.getTextSize(label, cv2.FONT_HERSHEY_SIMPLEX, 0.5, 1)
            cv2.rectangle(out, (x1, y1 - th - 6), (x1 + tw, y1), color, -1)
            cv2.putText(out, label, (x1, y1 - 4), cv2.FONT_HERSHEY_SIMPLEX,
                        0.5, (0, 0, 0), 1)
        return out


__all__ = ["ObjectDetector", "Detection", "DetectionResult", "CLASS_LABELS"]
