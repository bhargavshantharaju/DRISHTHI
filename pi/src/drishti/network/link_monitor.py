"""DRISHTI Link Monitor.

Monitors network interface statistics for the constrained teleoperation
link. Tracks bytes sent/received, packet counts, and estimated bandwidth
utilization.

Reads from /proc/net/dev on Linux systems.
"""

from __future__ import annotations

import time
from dataclasses import dataclass, field
from typing import Optional


@dataclass
class LinkStats:
    """Snapshot of link statistics at a point in time."""

    timestamp_ms: float
    bytes_sent: int
    bytes_recv: int
    packets_sent: int
    packets_recv: int
    errors_in: int
    errors_out: int
    drops_in: int
    drops_out: int

    @property
    def bytes_per_second(self) -> float:
        """Bytes per second over the measurement window (set externally)."""
        return 0.0


class LinkMonitor:
    """Monitors network interface statistics.

    Reads /proc/net/dev on Linux to track bytes and packets for a
    specific interface. Computes rates between readings.
    """

    def __init__(self, interface: str = ""):
        self.interface = interface
        self._last_stats: Optional[LinkStats] = None
        self._last_time_ms: Optional[float] = None

    def read_stats(self) -> Optional[LinkStats]:
        """Read current link statistics from /proc/net/dev.

        Returns None if the interface cannot be found or read.
        """
        try:
            with open("/proc/net/dev", "r") as f:
                lines = f.readlines()
        except Exception:
            return None

        for line in lines:
            parts = line.strip().split(":")
            if len(parts) < 2:
                continue
            iface = parts[0].strip()
            if iface == self.interface or (not self.interface and iface in ("wlan0", "eth0", "eth1", "enp0s", "enp1s")):
                values = parts[1].split()
                if len(values) < 16:
                    continue
                now_ms = time.time() * 1000.0
                stats = LinkStats(
                    timestamp_ms=now_ms,
                    bytes_sent=int(values[0]),
                    bytes_recv=int(values[1]),
                    packets_sent=int(values[2]),
                    packets_recv=int(values[10]),
                    errors_in=int(values[3]),
                    errors_out=int(values[7]),
                    drops_in=int(values[4]),
                    drops_out=int(values[8]),
                )
                self._last_stats = stats
                self._last_time_ms = now_ms
                return stats

        return None

    def get_rate_bps(self) -> Optional[float]:
        """Get current upload rate in bits per second.

        Computed from the difference between the last two readings.
        Returns None if insufficient data.
        """
        stats = self.read_stats()
        if stats is None or self._last_stats is None:
            return None

        now_ms = stats.timestamp_ms
        prev_ms = self._last_stats.timestamp_ms
        dt_s = (now_ms - prev_ms) / 1000.0
        if dt_s <= 0:
            return None

        bytes_delta = stats.bytes_sent - self._last_stats.bytes_sent
        return (bytes_delta * 8.0) / dt_s

    def get_rate_bps_bidirectional(self) -> Optional[float]:
        """Get combined upload+download rate in bits per second."""
        stats = self.read_stats()
        if stats is None or self._last_stats is None:
            return None

        now_ms = stats.timestamp_ms
        prev_ms = self._last_stats.timestamp_ms
        dt_s = (now_ms - prev_ms) / 1000.0
        if dt_s <= 0:
            return None

        bytes_delta = (
            (stats.bytes_sent + stats.bytes_recv)
            - (self._last_stats.bytes_sent + self._last_stats.bytes_recv)
        )
        return (bytes_delta * 8.0) / dt_s

    @property
    def last_stats(self) -> Optional[LinkStats]:
        return self._last_stats


__all__ = ["LinkMonitor", "LinkStats"]