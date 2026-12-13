"""DRISHTI Control Schemas.

Data structures for drive commands, E-stop, heartbeat, and validation.
All multi-byte integers are little-endian. Timestamps in milliseconds
(host wall-clock).
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Optional

MAGIC = b"CM"

MSG_DRIVE_COMMAND = 0x01
MSG_E_STOP = 0x02
MSG_HEARTBEAT = 0x03

MSG_TYPE_NAMES = {
    MSG_DRIVE_COMMAND: "drive_command",
    MSG_E_STOP: "e_stop",
    MSG_HEARTBEAT: "heartbeat",
}

# Flag bits
FLAG_DEADMAN_ACTIVE = 0x01
FLAG_E_STOP_ACTIVE = 0x02
FLAG_COMMAND_VALID = 0x04


@dataclass
class DriveCommand:
    """Drive command from ground station to ESP32.

    Coordinate convention:
      - linear_m_s: forward positive (m/s)
      - angular_rad_s: counter-clockwise positive (rad/s)
    """

    seq: int
    timestamp_ms: int
    linear_m_s: float
    angular_rad_s: float
    deadman_active: bool
    e_stop_active: bool
    command_valid: bool
    ttl_s: int

    @property
    def is_valid(self) -> bool:
        return self.command_valid and self.ttl_s > 0

    @property
    def is_emergency_stop(self) -> bool:
        return self.e_stop_active


@dataclass
class EstopCommand:
    """Emergency stop command."""

    seq: int
    timestamp_ms: int
    active: bool


@dataclass
class HeartbeatCommand:
    """Heartbeat/ping command."""

    seq: int
    timestamp_ms: int


@dataclass
class CommandValidationResult:
    """Result of command validation."""

    valid: bool
    reason: str
    command: Optional[DriveCommand] = None


class CommandValidator:
    """Validates drive commands against watchdog/TTL/staleness rules.

    Call evaluate() before acting on a command. Returns valid=False if
    the command should be treated as invalid (motors must stop).
    """

    def __init__(self, watchdog_timeout_s: float = 1.0, ttl_s: float = 0.5):
        self.watchdog_timeout_s = watchdog_timeout_s
        self.ttl_s = ttl_s
        self._last_valid_seq: Optional[int] = None
        self._last_valid_time_ms: Optional[float] = None

    def evaluate(self, cmd: DriveCommand, now_ms: Optional[float] = None) -> CommandValidationResult:
        """Evaluate a drive command.

        Returns a CommandValidationResult with valid=True only if the
        command passes all safety checks.
        """
        import time

        if now_ms is None:
            now_ms = time.time() * 1000.0

        if cmd is None:
            return CommandValidationResult(valid=False, reason="no_command")

        if not cmd.command_valid:
            return CommandValidationResult(valid=False, reason="command_invalid")

        if cmd.e_stop_active:
            return CommandValidationResult(
                valid=True,
                reason="e_stop_active",
                command=cmd,
            )

        # TTL check: command age must be within ttl_s
        age_s = (now_ms - cmd.timestamp_ms) / 1000.0
        if age_s > self.ttl_s:
            return CommandValidationResult(
                valid=False,
                reason=f"command_stale_age_{age_s:.2f}s",
            )

        # Watchdog: time since last valid command
        if self._last_valid_time_ms is not None:
            since_last_s = (now_ms - self._last_valid_time_ms) / 1000.0
            if since_last_s > self.watchdog_timeout_s:
                return CommandValidationResult(
                    valid=False,
                    reason=f"watchdog_expired_{since_last_s:.2f}s",
                )

        result = CommandValidationResult(valid=True, reason="ok", command=cmd)
        self._last_valid_seq = cmd.seq
        self._last_valid_time_ms = now_ms
        return result

    def is_command_expired(self, now_ms: Optional[float] = None) -> bool:
        """True if the watchdog has expired (no valid command recently)."""
        import time

        if now_ms is None:
            now_ms = time.time() * 1000.0
        if self._last_valid_time_ms is None:
            return True  # never received a valid command
        return (now_ms - self._last_valid_time_ms) / 1000.0 > self.watchdog_timeout_s


__all__ = [
    "DriveCommand",
    "EstopCommand",
    "HeartbeatCommand",
    "CommandValidationResult",
    "CommandValidator",
    "MAGIC",
    "MSG_DRIVE_COMMAND",
    "MSG_E_STOP",
    "MSG_HEARTBEAT",
    "FLAG_DEADMAN_ACTIVE",
    "FLAG_E_STOP_ACTIVE",
    "FLAG_COMMAND_VALID",
]