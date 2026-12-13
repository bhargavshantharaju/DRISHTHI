"""DRISHTI LiDAR Publisher.

Publishes LiDAR sector summaries over the network/bus using the
compact telemetry protocol.
"""

from __future__ import annotations

from typing import Optional

from pi.network.telemetry import (
    encode_lidar_sectors,
    MSG_LIDAR_SECTORS,
)
from .encoder import LidarSectorSummary


class LidarPublisher:
    """Publishes LiDAR sector summaries via a send callback.

    Encodes scans into the compact binary telemetry format and
    sends them through a provided send callback.
    """

    def __init__(self, send_callback, seq_start: int = 0):
        """Initialize publisher.

        Args:
            send_callback: Callable(bytes) -> None called with encoded frame
            seq_start: Starting sequence number
        """
        self._send = send_callback
        self._seq = seq_start
        self._published = 0
        self._dropped = 0

    def publish(self, scan: LidarSectorSummary) -> bool:
        """Encode and publish a LiDAR scan.

        Returns True if the frame was sent successfully.
        """
        from pi.network.telemetry import MSG_LIDAR_SECTORS

        # Build sector payload
        sector_data = []
        for s in scan.sectors:
            sector_data.append({
                "index": s.index,
                "centre_angle_deg": s.centre_angle_deg,
                "min_distance_m": s.min_distance_m,
                "median_distance_m": s.median_distance_m,
                "point_count": s.point_count,
                "valid": s.valid,
                "state": s.state,
            })

        frame = encode_lidar_sectors(
            sectors=sector_data,
            seq=self._seq,
            timestamp_ms=int(scan.stamp_ms),
        )

        self._seq = (self._seq + 1) & 0xFF
        self._published += 1

        try:
            self._send(frame)
            return True
        except Exception:
            self._dropped += 1
            return False

    @property
    def published_count(self) -> int:
        return self._published

    @property
    def dropped_count(self) -> int:
        return self._dropped


__all__ = ["LidarPublisher"]