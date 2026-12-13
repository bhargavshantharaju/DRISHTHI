"""DRISHTI Real Serial Link.

Real serial communication with ESP32 over USB.
Sends drive commands and receives telemetry from the ESP32.
"""

from __future__ import annotations

import json
import threading
import time
from typing import Callable, Optional

import serial

from ..control.schemas import DriveCommand, EstopCommand, HeartbeatCommand
from .base import SerialLinkBase


class RealSerialLink(SerialLinkBase):
    """Real serial connection to ESP32.

    Sends drive commands and receives telemetry over USB serial.
    Thread-safe - can be called from multiple threads.
    """

    def __init__(
        self,
        device: str = "/dev/serial/by-id/usb-Espressif_ESP32_XXXXXXXX",
        baud: int = 115200,
        timeout: float = 0.1,
    ):
        super().__init__()
        self.device = device
        self.baud = baud
        self.timeout = timeout
        self._serial: Optional[serial.Serial] = None
        self._lock = threading.RLock()

    def connect(self) -> bool:
        """Open serial connection to ESP32."""
        try:
            self._serial = serial.Serial(
                port=self.device,
                baudrate=self.baud,
                timeout=self.timeout,
            )
            self._connected = True
            return True
        except Exception as e:
            self._last_error = str(e)
            self._connected = False
            return False

    def disconnect(self) -> None:
        """Close serial connection."""
        with self._lock:
            if self._serial is not None:
                try:
                    self._serial.close()
                except Exception:
                    pass
                self._serial = None
            self._connected = False

    def send(self, data: bytes) -> bool:
        """Send raw bytes to ESP32."""
        with self._lock:
            if self._serial is None or not self._serial.is_open:
                return False
            try:
                self._serial.write(data)
                self._serial.flush()
                return True
            except Exception as e:
                self._last_error = str(e)
                return False

    def receive(self, timeout: float = 0.1) -> Optional[bytes]:
        """Receive bytes from ESP32."""
        with self._lock:
            if self._serial is None or not self._serial.is_open:
                return None
            try:
                if self._serial.in_waiting > 0:
                    return self._serial.read(self._serial.in_waiting)
                return None
            except Exception as e:
                self._last_error = str(e)
                return None

    def is_connected(self) -> bool:
        with self._lock:
            return self._connected and self._serial is not None and self._serial.is_open

    @property
    def last_error(self) -> Optional[str]:
        with self._lock:
            return self._last_error


class DriveCommandSender:
    """Sends drive commands to ESP32 over serial.

    Encodes DriveCommand objects into the binary frame format
    and sends them over the serial link.
    """

    def __init__(self, serial_link: RealSerialLink):
        self.serial_link = serial_link
        self._seq_counter = 0
        self._lock = threading.RLock()

    def send_drive_command(
        self,
        linear_m_s: float,
        angular_rad_s: float,
        deadman_active: bool,
        e_stop_active: bool,
        command_valid: bool,
        ttl_s: int = 0,
    ) -> bool:
        """Encode and send a drive command.

        Returns True if the frame was written to serial successfully.
        """
        from ..control.schemas import encode_drive_command

        with self._lock:
            self._seq_counter = (self._seq_counter + 1) & 0xFF
            frame = encode_drive_command(
                linear_m_s=linear_m_s,
                angular_rad_s=angular_rad_s,
                seq=self._seq_counter,
                timestamp_ms=int(time.time() * 1000),
                deadman_active=deadman_active,
                e_stop_active=e_stop_active,
                command_valid=command_valid,
                ttl_s=ttl_s,
            )
            return self.serial_link.send(frame)

    def send_estop(self, active: bool) -> bool:
        """Send E-stop command."""
        from ..control.schemas import encode_e_stop

        with self._lock:
            self._seq_counter = (self._seq_counter + 1) & 0xFF
            frame = encode_e_stop(
                seq=self._seq_counter,
                timestamp_ms=int(time.time() * 1000),
                active=active,
            )
            return self.serial_link.send(frame)

    def send_heartbeat(self) -> bool:
        """Send heartbeat command."""
        from ..control.schemas import encode_heartbeat

        with self._lock:
            self._seq_counter = (self._seq_counter + 1) & 0xFF
            frame = encode_heartbeat(
                seq=self._seq_counter,
                timestamp_ms=int(time.time() * 1000),
            )
            return self.serial_link.send(frame)


__all__ = ["RealSerialLink", "DriveCommandSender"]