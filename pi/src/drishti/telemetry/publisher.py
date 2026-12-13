"""DRISHTI Telemetry Publisher.

Publishes compact sensor data over the network/bus using the binary
telemetry protocol defined in pi/network/telemetry.py.

Supports publishing:
- LiDAR sector summaries
- Object detections
- IMU data
- GNSS position
- Health metrics
- Map summaries
- Camera-LiDAR fusion results
"""

from __future__ import annotations

import time
from typing import Callable, Optional

from ..network.telemetry import (
    encode_fusion,
    encode_gnss,
    encode_health,
    encode_imu,
    encode_lidar_sectors,
    encode_map_summary,
    encode_object_detections,
    MSG_FUSION,
    MSG_GNSS,
    MSG_HEALTH,
    MSG_IMU,
    MSG_LIDAR_SECTORS,
    MSG_MAP_SUMMARY,
    MSG_OBJECT_DETECTIONS,
)


class TelemetryPublisher:
    """Publishes sensor telemetry via a send callback.

    Each publish method encodes data into the compact binary telemetry
    format and sends it through the provided callback.
    """

    def __init__(self, send_callback, seq_start: int = 0):
        self._send = send_callback
        self._seq = seq_start
        self._published = 0
        self._dropped = 0

    def _next_seq(self) -> int:
        self._seq = (self._seq + 1) & 0xFF
        return self._seq

    def publish_lidar_sectors(
        self,
        sectors: list,
        stamp_ms: Optional[float] = None,
        scan_freq_hz: float = 0.0,
        device: str = "",
    ) -> bool:
        """Publish 36-sector LiDAR summary."""
        stamp = stamp_ms if stamp_ms is not None else time.time() * 1000.0
        frame = encode_lidar_sectors(
            sectors=sectors,
            seq=self._next_seq(),
            timestamp_ms=int(stamp),
        )
        return self._send_frame(frame, "lidar_sectors")

    def publish_object_detections(
        self,
        detections: list,
        stamp_ms: Optional[float] = None,
        frame_w: int = 640,
        frame_h: int = 480,
    ) -> bool:
        """Publish object detections with optional LiDAR associations."""
        stamp = stamp_ms if stamp_ms is not None else time.time() * 1000.0
        frame = encode_object_detections(
            detections=detections,
            seq=self._next_seq(),
            timestamp_ms=int(stamp),
            frame_w=frame_w,
            frame_h=frame_h,
        )
        return self._send_frame(frame, "object_detections")

    def publish_imu(
        self,
        accel_mg: tuple,
        gyro_mdps: tuple,
        orient_cdeg: tuple,
        temp_c: float,
        stamp_ms: Optional[float] = None,
    ) -> bool:
        """Publish IMU data."""
        stamp = stamp_ms if stamp_ms is not None else time.time() * 1000.0
        frame = encode_imu(
            accel_mg=accel_mg,
            gyro_mdps=gyro_mdps,
            orient_cdeg=orient_cdeg,
            temp_c=temp_c,
            seq=self._next_seq(),
            timestamp_ms=int(stamp),
        )
        return self._send_frame(frame, "imu")

    def publish_gnss(
        self,
        lat_deg: float,
        lon_deg: float,
        speed_cm_s: int,
        course_deg: float,
        fix_quality: int,
        satellites: int,
        gnss_timestamp_ms: int,
        stamp_ms: Optional[float] = None,
    ) -> bool:
        """Publish GNSS position record."""
        stamp = stamp_ms if stamp_ms is not None else time.time() * 1000.0
        frame = encode_gnss(
            lat_deg=lat_deg,
            lon_deg=lon_deg,
            speed_cm_s=speed_cm_s,
            course_deg=course_deg,
            fix_quality=fix_quality,
            satellites=satellites,
            gnss_timestamp_ms=gnss_timestamp_ms,
            seq=self._next_seq(),
            timestamp_ms=int(stamp),
        )
        return self._send_frame(frame, "gnss")

    def publish_health(
        self,
        cpu_percent: float,
        memory_percent: float,
        temperature_c: float,
        uptime_ms: int,
        stamp_ms: Optional[float] = None,
    ) -> bool:
        """Publish system health metrics."""
        stamp = stamp_ms if stamp_ms is not None else time.time() * 1000.0
        frame = encode_health(
            cpu_percent=cpu_percent,
            memory_percent=memory_percent,
            temperature_c=temperature_c,
            uptime_ms=int(uptime_ms),
            seq=self._next_seq(),
            timestamp_ms=int(stamp),
        )
        return self._send_frame(frame, "health")

    def publish_map_summary(
        self,
        occupied: int,
        free: int,
        unknown: int,
        pose_x_cm: int,
        pose_y_cm: int,
        pose_yaw_deg: int,
        stamp_ms: Optional[float] = None,
    ) -> bool:
        """Publish occupancy grid summary."""
        stamp = stamp_ms if stamp_ms is not None else time.time() * 1000.0
        frame = encode_map_summary(
            occupied=occupied,
            free=free,
            unknown=unknown,
            pose_x_cm=pose_x_cm,
            pose_y_cm=pose_y_cm,
            pose_yaw_deg=pose_yaw_deg,
            seq=self._next_seq(),
            timestamp_ms=int(stamp),
        )
        return self._send_frame(frame, "map_summary")

    def publish_fusion(
        self,
        detections: list,
        calibrated: bool,
        pair_delta_ms: int,
        stamp_ms: Optional[float] = None,
    ) -> bool:
        """Publish camera-LiDAR fusion results."""
        stamp = stamp_ms if stamp_ms is not None else time.time() * 1000.0
        frame = encode_fusion(
            detections=detections,
            calibrated=calibrated,
            pair_delta_ms=int(pair_delta_ms),
            seq=self._next_seq(),
            timestamp_ms=int(stamp),
        )
        return self._send_frame(frame, "fusion")

    def _send_frame(self, frame: bytes, msg_type_name: str) -> bool:
        """Send a frame through the callback, tracking stats."""
        try:
            self._send(frame)
            self._published += 1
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


__all__ = ["TelemetryPublisher"]