"""DRISHTI Serial Link Base Class.

Base class for serial communication with ESP32.
Defines the interface that both real and mock implementations must follow.
"""

from __future__ import annotations

from typing import Optional


class SerialLinkBase:
    """Base class for serial link implementations.

    Provides common interface for sending/receiving bytes over serial.
    Subclasses must implement connect(), disconnect(), send(), receive(),
    and is_connected().
    """

    def __init__(self):
        self._connected = False
        self._last_error: Optional[str] = None

    def connect(self) -> bool:
        """Open serial connection. Returns True on success."""
        raise NotImplementedError

    def disconnect(self) -> None:
        """Close serial connection."""
        raise NotImplementedError

    def send(self, data: bytes) -> bool:
        """Send raw bytes. Returns True on success."""
        raise NotImplementedError

    def receive(self, timeout: float = 0.1) -> Optional[bytes]:
        """Receive raw bytes. Returns None if no data available."""
        raise NotImplementedError

    def is_connected(self) -> bool:
        """Return True if serial connection is open."""
        raise NotImplementedError

    @property
    def last_error(self) -> Optional[str]:
        """Return last error message, if any."""
        raise NotImplementedError


__all__ = ["SerialLinkBase"]