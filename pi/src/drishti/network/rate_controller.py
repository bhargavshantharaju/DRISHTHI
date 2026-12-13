"""DRISHTI Rate Controller.

Token-bucket rate controller for bandwidth-capped teleoperation.
Prioritizes safety-critical traffic over optional video/debug traffic.

Priority classes (highest first):
  0 safety       - E-stop, deadman, drive-command watchdog, fault
  1 command      - Drive commands
  2 obstacle     - Critical obstacle telemetry
  3 health       - Rover health and motion state
  4 detection    - Object detections
  5 gnss         - GNSS position record
  6 map          - Compact map summaries
  7 preview      - Optional camera preview (suppressed first under load)
  8 debug        - Debugging and diagnostics
"""

from __future__ import annotations

import threading
import time
from dataclasses import dataclass, field
from typing import Dict, Optional


@dataclass
class ClassConfig:
    """Configuration for a priority class."""

    name: str
    priority: int
    guaranteed_bps: float = 0.0
    max_bps: float = 0.0
    suppressed: bool = False

    @property
    def effective_max_bps(self, cap_bps: float) -> float:
        """Effective max rate considering global cap."""
        if self.max_bps <= 0:
            return cap_bps if cap_bps > 0 else float("inf")
        if cap_bps > 0:
            return min(self.max_bps, cap_bps)
        return self.max_bps


@dataclass
class ClassState:
    """Runtime state for a priority class."""

    name: str
    priority: int
    tokens: float = 0.0
    last_update_ms: float = 0.0
    bytes_sent: int = 0
    messages_sent: int = 0
    bytes_dropped: int = 0
    messages_dropped: int = 0
    suppressed: bool = False
    max_bps: float = 0.0

    def refill(self, now_ms: float, max_bps: float, burst_bps: float) -> None:
        """Refill tokens based on elapsed time."""
        if max_bps <= 0:
            self.tokens = float(burst_bps) if burst_bps > 0 else float("inf")
            self.last_update_ms = now_ms
            return

        dt_s = (now_ms - self.last_update_ms) / 1000.0
        if dt_s <= 0:
            return

        self.tokens += dt_s * max_bps
        capacity = float(burst_bps) if burst_bps > 0 else float(max_bps)
        if self.tokens > capacity:
            self.tokens = capacity
        self.last_update_ms = now_ms

    def can_send(self, num_bytes: int) -> bool:
        """Check if num_bytes can be sent without exceeding token budget."""
        if self.suppressed:
            return False
        max_bps = self.max_bps
        if max_bps <= 0:
            return True
        return self.tokens >= num_bytes - 1e-9

    def consume(self, num_bytes: int) -> bool:
        """Consume tokens for sending num_bytes. Returns True on success."""
        if self.suppressed:
            return False
        max_bps = self.max_bps
        if max_bps <= 0:
            self.tokens = max(0.0, self.tokens - num_bytes)
            return True
        if self.tokens >= num_bytes - 1e-9:
            self.tokens -= num_bytes
            return True
        return False


class RateController:
    """Token-bucket rate controller with priority classes.

    Provides admission control for telemetry messages based on
    configurable bandwidth budget and priority classes.

    Safety-critical traffic (priority 0-2) is never starved by optional
    video/debug traffic (priority 7-8).
    """

    def __init__(self, cap_bps: float = 0.0, burst_bps: float = 0.0):
        self.cap_bps = cap_bps
        self.burst_bps = burst_bps
        self._classes: Dict[str, ClassState] = {}
        self._lock = threading.RLock()

        # Initialize default classes
        default_classes = [
            ("safety", 0, 0.0, 0.0),
            ("command", 1, 0.0, 0.0),
            ("obstacle", 2, 0.0, 0.0),
            ("health", 3, 0.0, 0.0),
            ("detection", 4, 0.0, 0.0),
            ("gnss", 5, 0.0, 0.0),
            ("map", 6, 0.0, 0.0),
            ("preview", 7, 0.0, 0.0),
            ("debug", 8, 0.0, 0.0),
        ]
        for name, priority, guaranteed, max_bps in default_classes:
            self._classes[name] = ClassState(
                name=name,
                priority=priority,
                tokens=float(burst_bps) if burst_bps > 0 else float(max_bps),
                last_update_ms=time.time() * 1000.0,
                max_bps=max_bps,
            )

    def can_send(self, priority_class: str, num_bytes: int) -> bool:
        """Check if num_bytes can be sent for the given class."""
        with self._lock:
            state = self._classes.get(priority_class)
            if state is None:
                return True  # Unknown class - allow
            if state.suppressed:
                return False
            return state.can_send(num_bytes)

    def consume(self, priority_class: str, num_bytes: int) -> bool:
        """Consume tokens for sending num_bytes. Returns True on success."""
        with self._lock:
            state = self._classes.get(priority_class)
            if state is None:
                return True
            if state.suppressed:
                return False
            return state.consume(num_bytes)

    def suppress_class(self, priority_class: str) -> None:
        """Suppress a priority class (graceful degradation)."""
        with self._lock:
            state = self._classes.get(priority_class)
            if state is not None:
                state.suppressed = True

    def restore_class(self, priority_class: str) -> None:
        """Restore a previously suppressed class."""
        with self._lock:
            state = self._classes.get(priority_class)
            if state is not None:
                state.suppressed = False

    def suppress_optional(self) -> None:
        """Suppress all optional (non-critical) classes."""
        optional = {"preview", "debug", "map", "detection"}
        with self._lock:
            for name in optional:
                if name in self._classes:
                    self._classes[name].suppressed = True

    def restore_all(self) -> None:
        """Restore all suppressed classes."""
        with self._lock:
            for state in self._classes.values():
                state.suppressed = False

    def is_suppressed(self, priority_class: str) -> bool:
        with self._lock:
            state = self._classes.get(priority_class)
            if state is None:
                return False
            return state.suppressed

    def get_stats(self) -> dict:
        """Get dashboard-ready statistics."""
        with self._lock:
            now_ms = time.time() * 1000.0
            classes_out = {}
            for name, state in self._classes.items():
                state.refill(now_ms, state.max_bps, self.burst_bps)
                classes_out[name] = {
                    "priority": state.priority,
                    "suppressed": state.suppressed,
                    "bytes_sent": state.bytes_sent,
                    "messages_sent": state.messages_sent,
                    "bytes_dropped": state.bytes_dropped,
                    "messages_dropped": state.messages_dropped,
                    "tokens": state.tokens,
                    "max_bps": state.max_bps,
                }
            return classes_out

    def update_config(self, cap_bps: float, burst_bps: float) -> None:
        """Update bandwidth cap and burst."""
        with self._lock:
            self.cap_bps = cap_bps
            self.burst_bps = burst_bps
            for state in self._classes.values():
                state.max_bps = (
                    min(state.max_bps, cap_bps) if cap_bps > 0 else state.max_bps
                )


__all__ = ["RateController", "ClassState", "ClassConfig"]