"""DRISHTI Mock Camera.

Generates synthetic frames for testing without hardware.
"""

from __future__ import annotations

import math
import time
from typing import Optional

import numpy as np


class MockCamera:
    """Generates synthetic camera frames for testing.

    Produces a gradient pattern with a moving circle to simulate
    a changing scene. Clearly marked as simulated.
    """

    def __init__(self, width: int = 640, height: int = 480, fps: int = 30):
        self.width = width
        self.height = height
        self.fps = fps
        self._seq = 0
        self._connected = True

    def connect(self) -> bool:
        self._connected = True
        return True

    def disconnect(self) -> None:
        self._connected = False

    def is_connected(self) -> bool:
        return self._connected

    def get_frame(self) -> Optional[dict]:
        """Generate a synthetic frame.

        Returns a dict with keys: frame (np.ndarray BGR), timestamp_ms,
        width, height, device, sequence, healthy.
        """
        if not self._connected:
            return None

        self._seq += 1
        now_ms = time.time() * 1000.0

        h, w = self.height, self.width
        img = np.zeros((h, w, 3), dtype=np.uint8)

        # Gradient background
        img[:, :, 0] = np.linspace(0, 255, w, dtype=np.uint8).reshape(1, w)
        img[:, :, 1] = np.linspace(0, 255, h, dtype=np.uint8).reshape(h, 1)
        img[:, :, 2] = 128

        # Moving circle
        cx = int((w / 2) + (w / 3) * math.sin(time.time() * 2))
        cy = h // 2
        import cv2
        cv2.circle(img, (cx, cy), 60, (0, 255, 0), -1)
        cv2.putText(
            img,
            "SIMULATED - no real camera",
            (20, 40),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.8,
            (0, 0, 255),
            2,
        )

        return {
            "frame": img,
            "timestamp_ms": now_ms,
            "width": w,
            "height": h,
            "device": "simulation",
            "sequence": self._seq,
            "healthy": True,
        }

    def get_preview(self, width: int = 320, height: int = 240, quality: int = 40) -> Optional[bytes]:
        """Get JPEG-encoded preview frame."""
        import cv2

        frame = self.get_frame()
        if frame is None:
            return None

        small = cv2.resize(frame["frame"], (width, height), interpolation=cv2.INTER_AREA)
        ok, buf = cv2.imencode(".jpg", small, [int(cv2.IMWRITE_JPEG_QUALITY), quality])
        if ok:
            return buf.tobytes()
        return None


__all__ = ["MockCamera"]