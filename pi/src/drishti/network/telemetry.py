"""DRISHTI Camera-LiDAR Sensor Fusion Telemetry Protocol.

Encodes/decodes camera-LiDAR sensor fusion data into compact binary frames
for transmission over the bandwidth-capped link.

All multi-byte integers are little-endian. All distances are in metres,
angles in degrees, timestamps in milliseconds (host wall-clock).

Coordinate convention (project-wide, documented):
  X = forward, Y = left, Z = up
  Positive yaw = counter-clockwise (CCW), viewed from +Z looking down.
  LiDAR measures a single 2D scan plane (not a full 3D point cloud).

Message envelope (prefixed to every telemetry message):
  uint8  magic        = 0x44, 0x52 ('D', 'R')
  uint8  msg_type
  uint8  seq
  uint32 timestamp_ms
  uint16 payload_len
  uint8  payload[payload_len]

Message types:
  0x01 LIDAR_SECTORS   -- 36-sector obstacle summary
  0x02 OBSTACLE_CLUSTERS -- compact cluster list
  0x03 OBJECT_DETECTIONS -- camera detections with optional LiDAR distance
  0x04 IMU             -- MPU6050 accel/gyro/tilt
  0x05 GNSS            -- NEO-6M position record
  0x06 HEALTH          -- rover health (CPU, memory, temperature)
  0x07 MAP_SUMMARY     -- occupancy grid delta / summary
  0x08 FUSION          -- camera-LiDAR associations (uncalibrated-safe)

Encoding notes:
  - Distances use uint16 millimetres (0..65.535 m) or uint8 decimetres
    (0..25.5 m) for short ranges. Sentinel 0xFFFF = invalid/no-return.
  - Angles use int16 centidegrees (-18000..18000) or uint8 for 0..255 deg.
  - Booleans pack into bitfields to save bytes.
  - NaN/None distances are sent as sentinel, never as 0.0 (avoids confusing
    \"no return\" with \"obstacle at 0 m\").

These encodings produce far fewer bytes than JSON while remaining simple to
parse. Exact byte sizes are measured by the bandwidth manager.
"""

from pi.network.telemetry import (
    MAGIC,
    MSG_LIDAR_SECTORS,
    MSG_OBSTACLE_CLUSTERS,
    MSG_OBJECT_DETECTIONS,
    MSG_IMU,
    MSG_GNSS,
    MSG_HEALTH,
    MSG_MAP_SUMMARY,
    MSG_FUSION,
    MSG_TYPE_NAMES,
    encode_lidar_sectors,
    encode_obstacle_clusters,
    encode_object_detections,
    encode_imu,
    encode_gnss,
    encode_health,
    encode_map_summary,
    encode_fusion,
    DIST_INVALID_MM,
    DIST_INVALID_DM,
)

__all__ = [
    "MAGIC",
    "MSG_LIDAR_SECTORS",
    "MSG_OBSTACLE_CLUSTERS",
    "MSG_OBJECT_DETECTIONS",
    "MSG_IMU",
    "MSG_GNSS",
    "MSG_HEALTH",
    "MSG_MAP_SUMMARY",
    "MSG_FUSION",
    "MSG_TYPE_NAMES",
    "encode_lidar_sectors",
    "encode_obstacle_clusters",
    "encode_object_detections",
    "encode_imu",
    "encode_gnss",
    "encode_health",
    "encode_map_summary",
    "encode_fusion",
    "DIST_INVALID_MM",
    "DIST_INVALID_DM",
]