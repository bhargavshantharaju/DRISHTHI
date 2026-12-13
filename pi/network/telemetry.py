"""DRISHTI compact telemetry protocol.

Encodes/decode the semantic telemetry sent from the Raspberry Pi to the
ground station over the bandwidth-capped link. All multi-byte integers are
little-endian. All distances are in metres, angles in degrees, timestamps in
milliseconds (host wall-clock).

Message envelope (prefixed to every telemetry message):
  uint8  magic        = 0xDR ('D','R')  -- actually 0x44, 0x52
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
    "no return" with "obstacle at 0 m").

These encodings produce far fewer bytes than JSON while remaining simple to
parse. Exact byte sizes are measured by the bandwidth manager.
"""

from __future__ import annotations

import struct
from typing import Dict, List, Optional, Tuple

MAGIC = b"DR"

# Message types.
MSG_LIDAR_SECTORS = 0x01
MSG_OBSTACLE_CLUSTERS = 0x02
MSG_OBJECT_DETECTIONS = 0x03
MSG_IMU = 0x04
MSG_GNSS = 0x05
MSG_HEALTH = 0x06
MSG_MAP_SUMMARY = 0x07
MSG_FUSION = 0x08

MSG_TYPE_NAMES = {
    MSG_LIDAR_SECTORS: "lidar_sectors",
    MSG_OBSTACLE_CLUSTERS: "obstacle_clusters",
    MSG_OBJECT_DETECTIONS: "object_detections",
    MSG_IMU: "imu",
    MSG_GNSS: "gnss",
    MSG_HEALTH: "health",
    MSG_MAP_SUMMARY: "map_summary",
    MSG_FUSION: "fusion",
}

# Sentinels.
DIST_INVALID_MM = 0xFFFF   # invalid / no-return / unknown
DIST_INVALID_DM = 0xFF     # invalid decimetre


# --------------------------------------------------------------------------- #
# Envelope
# --------------------------------------------------------------------------- #


def encode_envelope(msg_type: int, seq: int, timestamp_ms: int,
                    payload: bytes) -> bytes:
    """Encode a telemetry message envelope + payload."""
    return (b"".join([
        MAGIC,
        struct.pack("<B", msg_type & 0xFF),
        struct.pack("<B", seq & 0xFF),
        struct.pack("<Q", int(timestamp_ms) & 0xFFFFFFFFFFFFFFFF),
        struct.pack("<H", len(payload) & 0xFFFF),
        payload,
    ]))


def decode_envelope(buf: bytes) -> Optional[Dict]:
    """Decode a telemetry message. Returns None if incomplete/invalid."""
    if len(buf) < 2 + 1 + 1 + 8 + 2:
        return None
    if buf[0:2] != MAGIC:
        return None
    msg_type = buf[2]
    seq = buf[3]
    timestamp_ms = struct.unpack_from("<Q", buf, 4)[0]
    payload_len = struct.unpack_from("<H", buf, 12)[0]
    if len(buf) < 14 + payload_len:
        return None
    payload = buf[14:14 + payload_len]
    return {
        "msg_type": msg_type,
        "seq": seq,
        "timestamp_ms": timestamp_ms,
        "payload": payload,
    }


# --------------------------------------------------------------------------- #
# LIDAR_SECTORS (0x01)
#
# Payload:
#   uint8  sector_count          (e.g. 36)
#   for each sector:
#     uint8  index
#     int8   centre_angle_deg    (-128..127 deg; -180..180 mapped via offset)
#     uint8  state               0=unknown,1=blocked,2=caution,3=clear,4=invalid
#     uint8  point_count
#     uint16 min_distance_mm     0xFFFF=invalid
#     uint16 median_distance_mm  0xFFFF=invalid
# --------------------------------------------------------------------------- #


def encode_lidar_sectors(sectors: List[Dict], seq: int,
                         timestamp_ms: int) -> bytes:
    """Encode 36-sector LiDAR summary.

    `sectors`: list of dicts with keys:
      index, centre_angle_deg, min_distance_m, median_distance_m,
      point_count, valid, state
    """
    # centre_angle_deg in [-180,180] -> offset to [0,360] stored as int8
    # (lossy but sufficient for sector labelling; full precision in JSON).
    out = bytearray()
    out.append(len(sectors) & 0xFF)
    for s in sectors:
        ang = int(round(float(s.get("centre_angle_deg", 0.0))))
        ang = max(-180, min(180, ang))
        ang_byte = (ang + 180) & 0xFF  # 0..360 -> 0..255 via +180 (lossy >180)
        state = _sector_state_byte(s)
        pc = int(s.get("point_count", 0)) & 0xFF
        dmin = _dist_mm(s.get("min_distance_m"))
        dmed = _dist_mm(s.get("median_distance_m"))
        out += struct.pack("<BBBBHH", s.get("index", 0) & 0xFF, ang_byte,
                           state, pc, dmin, dmed)
    return encode_envelope(MSG_LIDAR_SECTORS, seq, timestamp_ms, bytes(out))


def _sector_state_byte(s: Dict) -> int:
    state = s.get("state", "unknown")
    valid = s.get("valid", False)
    if not valid:
        return 4  # invalid
    mapping = {"unknown": 0, "blocked": 1, "caution": 2, "clear": 3}
    return mapping.get(state, 0)


def _dist_mm(m) -> int:
    if m is None:
        return DIST_INVALID_MM
    try:
        v = float(m)
    except (TypeError, ValueError):
        return DIST_INVALID_MM
    if v != v or v < 0:  # NaN or negative
        return DIST_INVALID_MM
    return int(round(v * 1000)) & 0xFFFF


# --------------------------------------------------------------------------- #
# OBSTACLE_CLUSTERS (0x02)
#
# Payload:
#   uint8  cluster_count
#   for each cluster:
#     uint8  cluster_id
#     int16  centre_x_mm
#     int16  centre_y_mm
#     uint16 min_distance_mm
#     uint8  angular_extent_deg
#     uint8  point_count
# --------------------------------------------------------------------------- #


def encode_obstacle_clusters(clusters: List[Dict], seq: int,
                             timestamp_ms: int) -> bytes:
    out = bytearray()
    out.append(len(clusters) & 0xFF)
    for c in clusters:
        cx = int(round(float(c.get("centre_x", 0.0)) * 1000)) & 0xFFFF
        cy = int(round(float(c.get("centre_y", 0.0)) * 1000)) & 0xFFFF
        dm = _dist_mm(c.get("min_distance_m"))
        ae = int(c.get("angular_extent_deg", 0)) & 0xFF
        pc = int(c.get("point_count", 0)) & 0xFF
        out += struct.pack("<BhhHHBB", c.get("cluster_id", 0) & 0xFF,
                           _s16(cx), _s16(cy), dm, ae, pc)
    return encode_envelope(MSG_OBSTACLE_CLUSTERS, seq, timestamp_ms, bytes(out))


def _s16(v: int) -> int:
    v = int(v)
    return ((v + 32768) % 65536) - 32768


# --------------------------------------------------------------------------- #
# OBJECT_DETECTIONS (0x03)
#
# Payload:
#   uint8  detection_count
#   for each detection:
#     uint8  track_id
#     uint8  class_id
#     uint8  confidence_pct   (0..100)
#     uint8  bbox_x1, y1, x2, y2   (normalised 0..255 of 640x480)
#     uint16 lidar_distance_mm  0xFFFF=unassociated/uncalibrated
#     uint8  association        0=none,1=matched,2=uncalibrated
# --------------------------------------------------------------------------- #


def encode_object_detections(detections: List[Dict], seq: int,
                             timestamp_ms: int,
                             frame_w: int = 640, frame_h: int = 480) -> bytes:
    out = bytearray()
    out.append(len(detections) & 0xFF)
    for d in detections:
        tid = int(d.get("track_id", 0)) & 0xFF
        cid = int(d.get("class_id", 0)) & 0xFF
        conf = int(round(float(d.get("confidence", 0.0)) * 100)) & 0xFF
        bbox = d.get("bbox", [0, 0, 0, 0])
        bx1 = int(round(float(bbox[0]) / frame_w * 255)) & 0xFF
        by1 = int(round(float(bbox[1]) / frame_h * 255)) & 0xFF
        bx2 = int(round(float(bbox[2]) / frame_w * 255)) & 0xFF
        by2 = int(round(float(bbox[3]) / frame_h * 255)) & 0xFF
        ldm = _dist_mm(d.get("lidar_distance_m"))
        assoc = 1 if d.get("lidar_association", {}).get("matched", False) else 0
        if d.get("lidar_association", {}).get("reason") == "extrinsic_calibration_missing":
            assoc = 2
        out += struct.pack("<BBBBBBBBHBB", tid, cid, conf, bx1, by1, bx2, by2,
                           ldm, assoc, 0)
    return encode_envelope(MSG_OBJECT_DETECTIONS, seq, timestamp_ms, bytes(out))


# --------------------------------------------------------------------------- #
# IMU (0x04)
#
# Payload:
#   int16  accel_x_mg, accel_y_mg, accel_z_mg   (milli-g)
#   int16  gyro_x_mdps, gyro_y_mdps, gyro_z_mdps (milli-deg/sec)
#   int16  roll_deg, pitch_deg, yaw_deg         (centidegrees)
#   uint8  temperature_c
# --------------------------------------------------------------------------- #


def encode_imu(accel_mg: Tuple[float, float, float],
               gyro_mdps: Tuple[float, float, float],
               orient_cdeg: Tuple[int, int, int],
               temp_c: float, seq: int, timestamp_ms: int) -> bytes:
    out = bytearray()
    out += struct.pack("<hhh", *[int(round(v)) & 0xFFFF for v in accel_mg])
    out += struct.pack("<hhh", *[int(round(v)) & 0xFFFF for v in gyro_mdps])
    out += struct.pack("<hhh", *[int(v) & 0xFFFF for v in orient_cdeg])
    out.append(int(round(temp_c)) & 0xFF)
    return encode_envelope(MSG_IMU, seq, timestamp_ms, bytes(out))


# --------------------------------------------------------------------------- #
# GNSS (0x05)
#
# Payload:
#   int32  lat_mdeg, lon_mdeg     (micro-degrees * 100 -> centidegrees)
#   uint16 speed_cm_s
#   uint16 course_cdeg
#   uint8  fix_quality            0=no fix,1=GPS,2=DGPS
#   uint8  satellites
#   uint32 timestamp_ms_gnss
# --------------------------------------------------------------------------- #


def encode_gnss(lat_deg: float, lon_deg: float, speed_cm_s: int,
                course_deg: float, fix_quality: int, satellites: int,
                gnss_timestamp_ms: int, seq: int, timestamp_ms: int) -> bytes:
    out = bytearray()
    out += struct.pack("<ii", int(round(lat_deg * 100)), int(round(lon_deg * 100)))
    out += struct.pack("<HH", int(speed_cm_s) & 0xFFFF,
                       int(round(course_deg)) & 0xFFFF)
    out.append(fix_quality & 0xFF)
    out.append(satellites & 0xFF)
    out += struct.pack("<I", gnss_timestamp_ms & 0xFFFFFFFF)
    return encode_envelope(MSG_GNSS, seq, timestamp_ms, bytes(out))


# --------------------------------------------------------------------------- #
# HEALTH (0x06)
#
# Payload:
#   uint8  cpu_percent
#   uint8  memory_percent
#   int16  temperature_c
#   uint32 uptime_ms
# --------------------------------------------------------------------------- #


def encode_health(cpu_percent: float, memory_percent: float,
                  temperature_c: float, uptime_ms: int,
                  seq: int, timestamp_ms: int) -> bytes:
    out = bytearray()
    out.append(int(round(cpu_percent)) & 0xFF)
    out.append(int(round(memory_percent)) & 0xFF)
    out += struct.pack("<h", int(round(temperature_c)))
    out += struct.pack("<I", int(uptime_ms) & 0xFFFFFFFF)
    return encode_envelope(MSG_HEALTH, seq, timestamp_ms, bytes(out))


# --------------------------------------------------------------------------- #
# MAP_SUMMARY (0x07)
#
# Payload:
#   uint8  occupied_cells_hi, occupied_cells_lo   (uint16)
#   uint8  free_cells_hi, free_cells_lo
#   uint8  unknown_cells_hi, unknown_cells_lo
#   int16  pose_x_cm, pose_y_cm
#   int8   pose_yaw_deg
# --------------------------------------------------------------------------- #


def encode_map_summary(occupied: int, free: int, unknown: int,
                       pose_x_cm: int, pose_y_cm: int, pose_yaw_deg: int,
                       seq: int, timestamp_ms: int) -> bytes:
    out = bytearray()
    out += struct.pack("<HHH", occupied & 0xFFFF, free & 0xFFFF,
                       unknown & 0xFFFF)
    out += struct.pack("<hhb", pose_x_cm, pose_y_cm, pose_yaw_deg & 0xFF)
    return encode_envelope(MSG_MAP_SUMMARY, seq, timestamp_ms, bytes(out))


# --------------------------------------------------------------------------- #
# FUSION (0x08)
#
# Payload:
#   uint8  calibrated
#   uint16 pair_delta_ms
#   uint8  detection_count
#   for each detection:
#     uint8  track_id
#     uint8  matched
#     uint16 lidar_distance_mm
# --------------------------------------------------------------------------- #


def encode_fusion(detections: List[Dict], calibrated: bool,
                  pair_delta_ms: int, seq: int, timestamp_ms: int) -> bytes:
    out = bytearray()
    out.append(1 if calibrated else 0)
    out.append(int(round(pair_delta_ms)) & 0xFF)
    out.append(len(detections) & 0xFF)
    for d in detections:
        tid = int(d.get("track_id", 0)) & 0xFF
        matched = 1 if d.get("lidar_association", {}).get("matched", False) else 0
        ldm = _dist_mm(d.get("lidar_association", {}).get("distance_m"))
        out += struct.pack("<BBH", tid, matched, ldm)
    return encode_envelope(MSG_FUSION, seq, timestamp_ms, bytes(out))


__all__ = ["encode_envelope", "decode_envelope", "MAGIC",
           "MSG_LIDAR_SECTORS", "MSG_OBSTACLE_CLUSTERS",
           "MSG_OBJECT_DETECTIONS", "MSG_IMU", "MSG_GNSS", "MSG_HEALTH",
           "MSG_MAP_SUMMARY", "MSG_FUSION", "MSG_TYPE_NAMES",
           "encode_lidar_sectors", "encode_obstacle_clusters",
           "encode_object_detections", "encode_imu", "encode_gnss",
           "encode_health", "encode_map_summary", "encode_fusion",
           "DIST_INVALID_MM", "DIST_INVALID_DM"]