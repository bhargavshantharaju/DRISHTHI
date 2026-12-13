"""DRISHTI USB Webcam Module.

Wraps the existing pi.sensors.usb_camera.UsbCamera driver with a
clean interface for the DRISHTI application.
"""

from __future__ import annotations

import sys
import time
from typing import Optional

import cv2
import numpy as np

# Ensure pi package is importable
import os
import sys as _sys

_PROJECT_ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))
if _PROJECT_ROOT not in _sys.path:
    _sys.path.insert(0, _PROJECT_ROOT)

from pi.sensors.usb_camera import UsbCamera as _UsbCamera


class UsbCamera:
    """USB webcam acquisition wrapper.

    Wraps the existing pi.sensors.usb_camera.UsbCamera driver with a
    simplified interface for the DRISHTI application.
    """

    def __init__(
        self,
        device: str = "/dev/video0",
        width: int = 640,
        height: int = 480,
        fps: int = 30,
        mock: bool = False,
    ):
        from pi.sensors.usb_camera import CameraConfig

        self._device = device
        self._width = width
        self._height = height
        self._fps = fps
        self._mock = mock
        self._connected = False
        self._cap: Optional[_UsbCamera] = None

        if mock:
            from .mock_camera import MockCamera
            self._mock_camera = MockCamera(width=width, height=height, fps=fps)
            self._connected = self._mock_camera.connect()
        else:
            self._mock_camera = None

    def connect(self) -> bool:
        """Open the camera device."""
        if self._mock:
            self._connected = self._mock_camera.connect()
            return self._connected

        try:
            self._cap = _UsbCamera()
            # The UsbCamera driver starts acquisition in its constructor
            # via start() - we need to call start explicitly
            self._cap.start()
            self._connected = self._cap.is_connected()
            return self._connected
        except Exception as e:
            self._last_error = str(e)
            self._connected = False
            return False

    def disconnect(self) -> None:
        """Close the camera device."""
        if self._mock:
            self._mock_camera.disconnect()
        elif self._cap is not None:
            self._cap.stop()
            self._cap = None
        self._connected = False

    def is_connected(self) -> bool:
        if self._mock:
            return self._mock_camera.is_connected()
        return self._connected and self._cap is not None and self._cap.is_healthy

    def get_frame(self) -> Optional[dict]:
        """Capture a single frame.

        Returns dict with keys: frame, timestamp_ms, width, height,
        device, sequence, healthy. Returns None on failure.
        """
        if self._mock:
            return self._mock_camera.get_frame()

        if self._cap is None or not self._cap.is_connected():
            return None

        # The UsbCamera driver uses a callback-based model; we need to
        # get the latest frame. Since get_single_frame blocks, we use it
        # with a short timeout.
        try:
            frame = self._cap.get_single_frame(timeout_s=0.5)
            if frame is None:
                return None
            return {
                "frame": frame.frame,
                "timestamp_ms": frame.timestamp_ms,
                "width": frame.width,
                "height": frame.height,
                "device": frame.device,
                "sequence": frame.sequence,
                "healthy": frame.healthy,
            }
        except Exception:
            return None

    def get_preview(
        self,
        width: int = 320,
        height: int = 240,
        quality: int = 40,
    ) -> Optional[bytes]:
        """Get JPEG-encoded preview frame."""
        import cv2

        frame = self.get_frame()
        if frame is None:
            return None

        small = cv2.resize(frame["frame"], (width, height), interpolation=cv2.INTER_AREA)
        ok, buf = cv2.imencode(
            ".jpg", small, [int(cv2.IMWRITE_JPEG_QUALITY), quality]
        )
        if ok:
            return buf.tobytes()
        return None

    @property
    def last_error(self) -> Optional[str]:
        return getattr(self, "_last_error", None)


__all__ = ["UsbCamera"]