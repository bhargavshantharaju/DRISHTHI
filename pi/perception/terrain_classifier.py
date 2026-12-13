"""DRISHTI terrain / texture classification module interface.

Provides a clean, minimal interface for webcam-based surface/terrain texture
recognition (e.g. gravel, sand, grass, rock, concrete, mud). This is a SEPARATE
task from MobileNet SSD object detection.

STATUS: NOT TRAINED / NOT VALIDATED.

No labelled training dataset exists in this repository and no model has been
trained. The classifier therefore reports ``NOT TRAINED`` and never fabricates
a terrain class or confidence. This satisfies the requirement to clearly
distinguish "no validated terrain model" from a real classification.

To bring terrain classification online, an operator must:
  1. Collect labelled camera frames per terrain class (capture/labelling
     workflow below).
  2. Train a lightweight classifier (e.g. OpenCV SVM on color/texture
     histograms, or a tiny Torch/ONNX model) and save it to
     models/terrain/terrain_model.onnx (or .xml/.yml for OpenCV).
  3. Point TerrainClassifier at the model via load() and validate precision /
     recall on held-out frames.
  4. Only then set is_trained = True and report real classes.

Coordinate convention: none required (image-space classifier).
"""

from __future__ import annotations

import os
import threading
import time
from dataclasses import dataclass, field
from typing import List, Optional

import cv2
import numpy as np

# Target terrain classes (candidate labels only — not validated).
TERRAIN_CLASSES: List[str] = [
    "gravel", "sand", "grass", "rock", "concrete", "mud",
]

DEFAULT_MODEL_PATH = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))),
                                  "models", "terrain", "terrain_model.onnx")


@dataclass
class TerrainResult:
    class_name: str
    confidence: float
    valid: bool            # True only when a trained model produced the class
    source: str            # "not-trained" | "model" | "error"
    inference_ms: float = 0.0
    frame_shape: Optional[List[int]] = None
    error: str = ""
    probabilities: dict = field(default_factory=dict)


class TerrainClassifier:
    """Lightweight terrain/texture classifier.

    Until a trained model is loaded and validated, classify() returns a
    clearly-labelled NOT TRAINED result. No arbitrary image statistics are
    ever presented as a validated terrain class.
    """

    def __init__(self, model_path: Optional[str] = None):
        self.model_path = model_path or DEFAULT_MODEL_PATH
        self._net = None
        self._lock = threading.RLock()
        self._trained = False
        self._load_error = ""
        self._classes: List[str] = list(TERRAIN_CLASSES)
        self._inference_times: List[float] = []

    # -- lifecycle ---------------------------------------------------------

    @property
    def is_trained(self) -> bool:
        return self._trained

    @property
    def load_error(self) -> str:
        return self._load_error

    @property
    def classes(self) -> List[str]:
        return list(self._classes)

    def load(self, model_path: Optional[str] = None) -> bool:
        """Load a trained terrain model.

        Supports OpenCV DNN (ONNX) models. Returns True only when the model
        loads successfully AND is marked trained. A missing file leaves the
        classifier in NOT TRAINED state.
        """
        path = model_path or self.model_path
        with self._lock:
            self._net = None
            self._trained = False
            self._load_error = ""
            if not os.path.exists(path):
                self._load_error = f"terrain model not found: {path}"
                return False
            try:
                self._net = cv2.dnn.readNetFromONNX(path)
                self._net.setPreferableBackend(cv2.dnn.DNN_BACKEND_DEFAULT)
                self._net.setPreferableTarget(cv2.dnn.DNN_TARGET_CPU)
                self._trained = True
                self._load_error = ""
                return True
            except Exception as e:
                self._net = None
                self._trained = False
                self._load_error = str(e)
                return False

    def unload(self) -> None:
        with self._lock:
            self._net = None
            self._trained = False

    # -- classification ----------------------------------------------------

    def classify(self, frame: np.ndarray) -> TerrainResult:
        """Classify the terrain texture in a BGR frame.

        Returns a NOT TRAINED result until a model is loaded via load().
        Never fabricates a class or confidence.
        """
        inference_start_ms = time.time() * 1000.0
        result = TerrainResult(
            class_name="",
            confidence=0.0,
            valid=False,
            source="not-trained",
            inference_ms=0.0,
            frame_shape=[int(frame.shape[0]), int(frame.shape[1]), int(frame.shape[2])],
            error="",
        )
        if not self._trained or self._net is None:
            result.error = "terrain classifier not trained: no validated model loaded"
            result.source = "not-trained"
            result.inference_ms = time.time() * 1000.0 - inference_start_ms
            return result
        try:
            blob = cv2.dnn.blobFromImage(frame, 1.0 / 255.0, (224, 224),
                                         (0, 0, 0), swapRB=True, crop=False)
            with self._lock:
                self._net.setInput(blob)
                out = self._net.forward()
            probs = out.flatten()
            probs = np.exp(probs - np.max(probs))
            probs = probs / probs.sum()
            top = int(np.argmax(probs))
            conf = float(probs[top])
            label = self._classes[top] if top < len(self._classes) else "unknown"
            inference_ms = time.time() * 1000.0 - inference_start_ms
            self._inference_times.append(inference_ms)
            if len(self._inference_times) > 100:
                self._inference_times.pop(0)
            return TerrainResult(
                class_name=label,
                confidence=conf,
                valid=True,
                source="model",
                inference_ms=inference_ms,
                probabilities={self._classes[i]: float(p)
                               for i, p in enumerate(probs)
                               if i < len(self._classes)},
            )
        except Exception as e:
            return TerrainResult(
                class_name="", confidence=0.0, valid=False, source="error",
                inference_ms=time.time() * 1000.0 - inference_start_ms,
                error=f"terrain inference error: {e}",
            )

    def average_inference_ms(self) -> float:
        if not self._inference_times:
            return 0.0
        return sum(self._inference_times) / len(self._inference_times)

    # -- capture / labelling workflow (operator-facing) -------------------

    @staticmethod
    def capture_labelled_frame(frame: np.ndarray, out_dir: str,
                               terrain_class: str, sequence: int) -> str:
        """Save a labelled frame for terrain training dataset collection.

        Organises frames as out_dir/<terrain_class>/<sequence>.jpg so an
        operator can build a labelled dataset per terrain class.
        """
        if terrain_class not in TERRAIN_CLASSES:
            raise ValueError(f"unknown terrain class: {terrain_class}")
        class_dir = os.path.join(out_dir, terrain_class)
        os.makedirs(class_dir, exist_ok=True)
        path = os.path.join(class_dir, f"{sequence:05d}.jpg")
        cv2.imwrite(path, frame, [int(cv2.IMWRITE_JPEG_QUALITY), 90])
        return path


__all__ = ["TerrainClassifier", "TerrainResult", "TERRAIN_CLASSES",
           "DEFAULT_MODEL_PATH"]
