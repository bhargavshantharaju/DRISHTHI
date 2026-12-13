"""DRISHTI Safety Supervisor.

Manages safety-critical state for the rover:

- E-stop state (hardware + software)
- Deadman switch state
- Command watchdog
- Motor enable/disable

No motor commands are emitted unless:
  1. E-stop is NOT active
  2. Deadman is active
  3. Command is valid and within TTL
  4. Watchdog has not expired

This is OUTPUT-ONLY - the supervisor never initiates movement.
"""

from __future__ import annotations

import threading
import time
from dataclasses import dataclass, field
from typing import Optional

from .schemas import CommandValidator, DriveCommand, EstopCommand, HeartbeatCommand


@dataclass
class SafetyState:
    """Current safety state of the rover."""

    estop_active: bool = True          # E-stop engaged (safe default)
    deadman_active: bool = False       # Deadman not pressed
    command_valid: bool = False        # No valid command
    watchdog_expired: bool = True      # No valid command received yet
    motors_enabled: bool = False       # Motors disabled by default
    last_command_time_ms: Optional[float] = None
    last_e_stop_change_ms: Optional[float] = None

    @property
    def motors_can_move(self) -> bool:
        """True only if all safety conditions are met."""
        return (
            not self.estop_active
            and self.deadman_active
            and self.command_valid
            and not self.watchdog_expired
        )

    @property
    def summary(self) -> dict:
        return {
            "estop_active": self.estop_active,
            "deadman_active": self.deadman_active,
            "command_valid": self.command_valid,
            "watchdog_expired": self.watchdog_expired,
            "motors_enabled": self.motors_enabled,
            "last_command_time_ms": self.last_command_time_ms,
            "last_e_stop_change_ms": self.last_e_stop_change_ms,
        }


class SafetySupervisor:
    """Thread-safe safety supervisor for motor control.

    All motor commands must pass through this supervisor. It enforces:

    1. E-stop (hardware or software) overrides all commands
    2. Deadman must be active for any movement
    3. Commands must be valid and within TTL
    4. Watchdog expires if no valid command within timeout
    """

    def __init__(
        self,
        watchdog_timeout_s: float = 1.0,
        ttl_s: float = 0.5,
    ):
        self.validator = CommandValidator(
            watchdog_timeout_s=watchdog_timeout_s,
            ttl_s=ttl_s,
        )
        self.state = SafetyState()
        self._lock = threading.RLock()

    # ------------------------------------------------------------------ #
    # E-stop control
    # ------------------------------------------------------------------ #

    def set_estop(self, active: bool, source: str = "operator") -> None:
        """Set E-stop state.

        E-stop can only be cleared by operator action - it never
        auto-clears. This is a safety-critical requirement.
        """
        with self._lock:
            was_active = self.state.estop_active
            self.state.estop_active = active
            self.state.last_e_stop_change_ms = time.time() * 1000.0

            if active and not was_active:
                self.state.motors_enabled = False
                self.state.deadman_active = False
                self.state.command_valid = False

    def is_estop_active(self) -> bool:
        with self._lock:
            return self.state.estop_active

    # ------------------------------------------------------------------ #
    # Deadman control
    # ------------------------------------------------------------------ #

    def set_deadman(self, active: bool) -> None:
        """Set deadman switch state.

        Deadman must be held for any motor movement. Releasing deadman
        immediately stops motors.
        """
        with self._lock:
            self.state.deadman_active = active
            if not active:
                self.state.motors_enabled = False
                self.state.command_valid = False

    def is_deadman_active(self) -> bool:
        with self._lock:
            return self.state.deadman_active

    # ------------------------------------------------------------------ #
    # Command processing
    # ------------------------------------------------------------------ #

    def process_command(self, cmd: DriveCommand, now_ms: Optional[float] = None) -> bool:
        """Process a drive command through safety validation.

        Returns True if the command is valid and motors should move.
        Returns False if the command is rejected (motors stop).
        """
        if now_ms is None:
            now_ms = time.time() * 1000.0

        with self._lock:
            result = self.validator.evaluate(cmd, now_ms=now_ms)

            if not result.valid:
                self.state.command_valid = False
                self.state.motors_enabled = False
                return False

            self.state.command_valid = True
            self.state.last_command_time_ms = now_ms

            # Apply command if all safety conditions are met
            self._apply_command_locked(cmd)
            return True

    def _apply_command_locked(self, cmd: DriveCommand) -> None:
        """Apply a validated command (caller must hold lock)."""
        if self.state.estop_active:
            self.state.motors_enabled = False
            return

        if not self.state.deadman_active:
            self.state.motors_enabled = False
            return

        if not self.state.command_valid:
            self.state.motors_enabled = False
            return

        self.state.motors_enabled = True

    # ------------------------------------------------------------------ #
    # Watchdog check
    # ------------------------------------------------------------------ #

    def check_watchdog(self, now_ms: Optional[float] = None) -> bool:
        """Check if watchdog has expired.

        Returns True if watchdog expired (motors should stop).
        Call this regularly (e.g., each control loop iteration).
        """
        if now_ms is None:
            now_ms = time.time() * 1000.0

        with self._lock:
            expired = self.validator.is_command_expired(now_ms)
            if expired and self.state.motors_enabled:
                self.state.motors_enabled = False
                self.state.command_valid = False
            return expired

    # ------------------------------------------------------------------ #
    # State access
    # ------------------------------------------------------------------ #

    def get_state(self) -> SafetyState:
        """Get thread-safe copy of safety state."""
        with self._lock:
            return SafetyState(
                estop_active=self.state.estop_active,
                deadman_active=self.state.deadman_active,
                command_valid=self.state.command_valid,
                watchdog_expired=self.validator.is_command_expired(),
                motors_enabled=self.state.motors_enabled,
                last_command_time_ms=self.state.last_command_time_ms,
                last_e_stop_change_ms=self.state.last_e_stop_change_ms,
            )

    def is_motors_enabled(self) -> bool:
        with self._lock:
            return self.state.motors_enabled


__all__ = ["SafetyState", "SafetySupervisor"]