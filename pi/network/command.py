"""DRISHTI drive command protocol.

Compact command messages sent from the ground station to the rover (Pi ->
ESP32 over USB serial, then ESP32 -> motor controllers).

All multi-byte integers little-endian. Velocities in m/s (linear) and
rad/s (angular). Timestamps in milliseconds (host wall-clock).

Command frame:
  uint8  magic        = 0x43, 0x4D ('C','M')
  uint8  msg_type     = 0x01 (drive_command)
  uint8  seq
  uint32 timestamp_ms
  int16  linear_mm_s     (millimetres per second, signed)
  int16  angular_mrad_s  (millirad per second, signed)
  uint8  flags           bit0=deadman_active, bit1=e_stop_active,
                         bit2=command_valid
  uint8  ttl_s           (command time-to-live seconds)
  uint8  checksum        (XOR of all preceding bytes)

ESP32 behaviour:
  - Commands older than ttl_s are rejected (stale-command protection).
  - If deadman_active == 0, motors are commanded to zero.
  - If e_stop_active == 1, all motors stop immediately and remain stopped
    until e_stop clears AND a fresh valid command arrives.
  - Watchdog: if no valid command received within watchdog_timeout_s,
    both motor channels are commanded to zero.
  - Default state at boot: motors disabled.

Message types:
  0x01 DRIVE_COMMAND
  0x02 E_STOP
  0x03 HEARTBEAT / PING
"""

from __future__ import annotations

import struct
from typing import Dict, Optional

MAGIC = b"CM"

MSG_DRIVE_COMMAND = 0x01
MSG_E_STOP = 0x02
MSG_HEARTBEAT = 0x03

MSG_TYPE_NAMES = {
    MSG_DRIVE_COMMAND: "drive_command",
    MSG_E_STOP: "e_stop",
    MSG_HEARTBEAT: "heartbeat",
}

# Flag bits.
FLAG_DEADMAN_ACTIVE = 0x01
FLAG_E_STOP_ACTIVE = 0x02
FLAG_COMMAND_VALID = 0x04


def clamp_i16(v: int) -> int:
    """Clamp an int to signed 16-bit range."""
    v = int(v)
    if v > 32767:
        return 32767
    if v < -32768:
        return -32768
    return v


def _checksum(data: bytes) -> int:
    """XOR checksum of all bytes."""
    c = 0
    for b in data:
        c ^= b
    return c & 0xFF


def encode_drive_command(linear_m_s: float, angular_rad_s: float,
                         seq: int, timestamp_ms: int,
                         deadman_active: bool, e_stop_active: bool,
                         command_valid: bool, ttl_s: int) -> bytes:
    """Encode a drive command frame."""
    flags = 0
    if deadman_active:
        flags |= FLAG_DEADMAN_ACTIVE
    if e_stop_active:
        flags |= FLAG_E_STOP_ACTIVE
    if command_valid:
        flags |= FLAG_COMMAND_VALID

    linear_mm_s = int(round(linear_m_s * 1000)) & 0xFFFF
    angular_mrad_s = int(round(angular_rad_s * 1000)) & 0xFFFF

    header = bytearray()
    header += MAGIC
    header.append(MSG_DRIVE_COMMAND)
    header.append(seq & 0xFF)
    # 8-byte timestamp to avoid 2^32 ms overflow (~49 days from epoch)
    header += struct.pack("<Q", int(timestamp_ms) & 0xFFFFFFFFFFFFFFFF)
    # signed int16
    header += struct.pack("<h", clamp_i16(linear_mm_s))
    header += struct.pack("<h", clamp_i16(angular_mrad_s))
    header.append(flags)
    header.append(ttl_s & 0xFF)
    header.append(_checksum(header))
    return bytes(header)


def decode_drive_command(buf: bytes) -> Optional[Dict]:
    """Decode a drive command frame. Returns None if invalid."""
    if len(buf) < 2 + 1 + 1 + 8 + 2 + 2 + 1 + 1 + 1:
        return None
    if buf[0:2] != MAGIC:
        return None
    msg_type = buf[2]
    if msg_type != MSG_DRIVE_COMMAND:
        return None
    seq = buf[3]
    timestamp_ms = struct.unpack_from("<Q", buf, 4)[0]
    linear_mm_s = struct.unpack_from("<h", buf, 12)[0]
    angular_mrad_s = struct.unpack_from("<h", buf, 14)[0]
    flags = buf[16]
    ttl_s = buf[17]
    checksum = buf[18]
    if _checksum(buf[:18]) != checksum:
        return None
    return {
        "msg_type": msg_type,
        "seq": seq,
        "timestamp_ms": timestamp_ms,
        "linear_m_s": linear_mm_s / 1000.0,
        "angular_rad_s": angular_mrad_s / 1000.0,
        "deadman_active": bool(flags & FLAG_DEADMAN_ACTIVE),
        "e_stop_active": bool(flags & FLAG_E_STOP_ACTIVE),
        "command_valid": bool(flags & FLAG_COMMAND_VALID),
        "ttl_s": ttl_s,
    }


def encode_e_stop(seq: int, timestamp_ms: int, active: bool) -> bytes:
    """Encode an E-stop frame."""
    header = bytearray()
    header += MAGIC
    header.append(MSG_E_STOP)
    header.append(seq & 0xFF)
    header += struct.pack("<Q", int(timestamp_ms) & 0xFFFFFFFFFFFFFFFF)
    header.append(1 if active else 0)
    header.append(_checksum(header))
    return bytes(header)


def encode_heartbeat(seq: int, timestamp_ms: int) -> bytes:
    """Encode a heartbeat/ping frame."""
    header = bytearray()
    header += MAGIC
    header.append(MSG_HEARTBEAT)
    header.append(seq & 0xFF)
    header += struct.pack("<Q", int(timestamp_ms) & 0xFFFFFFFFFFFFFFFF)
    header.append(_checksum(header))
    return bytes(header)


class CommandValidator:
    """Validates incoming drive commands against watchdog/TTL/staleness rules.

    Call is_stale() before acting on a command. Returns True if the command
    should be treated as invalid (motors must stop).
    """

    def __init__(self, watchdog_timeout_s: float = 1.0, ttl_s: float = 0.5):
        self.watchdog_timeout_s = watchdog_timeout_s
        self.ttl_s = ttl_s
        self._last_valid_seq: Optional[int] = None
        self._last_valid_time_ms: Optional[float] = None
        self._lock = __import__("threading").Lock()

    def evaluate(self, cmd: Dict, now_ms: Optional[float] = None) -> Dict:
        """Evaluate a command. Returns a dict with 'valid' and reason."""
        if now_ms is None:
            now_ms = time.time() * 1000.0
        with self._lock:
            result = {
                "valid": False,
                "reason": "",
                "cmd": cmd,
            }
            if cmd is None:
                result["reason"] = "no_command"
                return result
            if not cmd.get("command_valid", False):
                result["reason"] = "command_invalid"
                return result
            if cmd.get("e_stop_active", False):
                result["valid"] = True  # E-stop is itself a valid command
                result["reason"] = "e_stop_active"
                self._last_valid_seq = cmd.get("seq")
                self._last_valid_time_ms = now_ms
                return result
            # TTL check: command age must be within ttl_s.
            age_s = (now_ms - cmd.get("timestamp_ms", 0)) / 1000.0
            if age_s > self.ttl_s:
                result["reason"] = f"command_stale_age_{age_s:.2f}s"
                return result
            # Watchdog: time since last valid command.
            if self._last_valid_time_ms is not None:
                since_last_s = (now_ms - self._last_valid_time_ms) / 1000.0
                if since_last_s > self.watchdog_timeout_s:
                    result["reason"] = f"watchdog_expired_{since_last_s:.2f}s"
                    return result
            result["valid"] = True
            result["reason"] = "ok"
            self._last_valid_seq = cmd.get("seq")
            self._last_valid_time_ms = now_ms
            return result

    def is_command_expired(self, now_ms: Optional[float] = None) -> bool:
        """True if the watchdog has expired (no valid command recently)."""
        if now_ms is None:
            now_ms = time.time() * 1000.0
        with self._lock:
            if self._last_valid_time_ms is None:
                return True  # never received a valid command
            return (now_ms - self._last_valid_time_ms) / 1000.0 > self.watchdog_timeout_s


__all__ = ["encode_drive_command", "decode_drive_command", "encode_e_stop",
           "encode_heartbeat", "CommandValidator", "MAGIC",
           "MSG_DRIVE_COMMAND", "MSG_E_STOP", "MSG_HEARTBEAT",
           "FLAG_DEADMAN_ACTIVE", "FLAG_E_STOP_ACTIVE", "FLAG_COMMAND_VALID"]