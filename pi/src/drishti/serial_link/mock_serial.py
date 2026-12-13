"""DRISHTI Mock Serial Link.

Simulates ESP32 serial communication for testing without hardware.
Echoes back drive commands and generates simulated telemetry.
"""

from __future__ import annotations

import threading
import time
from typing import Optional

from ..control.schemas import DriveCommand
from .base import SerialLinkBase


class MockSerialLink(SerialLinkBase):
    """Mock serial connection for testing without hardware.

    Simulates ESP32 behavior:
    - Echoes back drive commands with status flags
    - Generates simulated telemetry on receive
    - Never actually connects to hardware
    """

    def __init__(self, device: str = "/dev/ttyUSB0", baud: int = 115200):
        super().__init__()
        self.device = device
        self.baud = baud
        self._sent_frames: list = []
        self._receive_queue: list = []

    def connect(self) -> bool:
        """Simulate connecting to serial device."""
        self._connected = True
        self._last_error = None
        return True

    def disconnect(self) -> None:
        """Simulate disconnecting from serial device."""
        self._connected = False
        self._sent_frames.clear()
        self._receive_queue.clear()

    def send(self, data: bytes) -> bool:
        """Simulate sending bytes to ESP32.

        Stores the frame and generates a simulated telemetry response
        that can be retrieved with receive().
        """
        if not self._connected:
            self._last_error = "not connected"
            return False

        self._sent_frames.append(data)
        self._last_error = None

        # Simulate ESP32 telemetry response
        self._receive_queue.append(b"\x43\x54\x01\x00\x00\x00\x00\x00" + data[:8] + b"\x00")

        return True

    def receive(self, timeout: float = 0.1) -> Optional[bytes]:
        """Simulate receiving bytes from ESP32.

        Returns the next simulated telemetry frame, or None if queue empty.
        """
        if not self._connected:
            return None

        if self._receive_queue:
            return self._receive_queue.pop(0)
        return None

    def is_connected(self) -> bool:
        return self._connected

    @property
    def last_error(self) -> Optional[str]:
        return self._last_error

    @property
    def sent_frames(self) -> list:
        """Return all frames sent through this mock link (for testing)."""
        return list(self._sent_frames)

    def inject_telemetry(self, data: bytes) -> None:
        """Inject a telemetry frame into the receive queue (for testing)."""
        self._receive_queue.append(data)


__all__ = ["MockSerialLink"]