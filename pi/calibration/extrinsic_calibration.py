"""Camera–LiDAR extrinsic calibration tool.

Computes the homogeneous transform T_camera_from_lidar from operator-provided
physical mounting measurements. Never inserts provisional values as measured
values.

Coordinate convention (project-wide, documented):
    X = forward, Y = left, Z = up
    Positive yaw = counter-clockwise (CCW), viewed from +Z looking down.
    LiDAR measures a single 2D scan plane (not a full 3D point cloud).

Transforms:
    T_camera_from_rover:  rover-frame point -> camera-frame point
    T_lidar_from_rover:   rover-frame point -> LiDAR-frame point
    T_camera_from_lidar = T_camera_from_rover * inverse(T_lidar_from_rover)

Usage (from DRISHTI project root, venv activated):

    python pi/calibration/extrinsic_calibration.py \
        --lidar-x 0.0 --lidar-y 0.0 --lidar-z 0.12 --lidar-yaw 0.0 \
        --camera-x 0.15 --camera-y 0.0 --camera-z 0.10 \
        --camera-yaw 0.0 --camera-pitch 0.0 --camera-roll 0.0

All positional values in metres; all angles in degrees.

Outputs:
    - Prints T_camera_from_lidar and a plain-language explanation.
    - Saves measured values + transform to
      config/calibration/camera_to_lidar_extrinsics.json.

This tool only RECORDS measurements and computes the transform. It does not
validate that the measurements are physically correct — the operator must
measure carefully. Set calibration.calibrated=true only after physical
validation (see docs/CALIBRATION_PROCEDURE.md).
"""

from __future__ import annotations

import argparse
import json
import math
import os
import sys
from datetime import datetime, timezone
from typing import Tuple

import numpy as np

PROJECT_ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
if PROJECT_ROOT not in sys.path:
    sys.path.insert(0, PROJECT_ROOT)

DEFAULT_EXTRINSICS_PATH = os.path.join(
    PROJECT_ROOT, "config", "calibration", "camera_to_lidar_extrinsics.json")


def _rotation_x(deg: float) -> np.ndarray:
    r = math.radians(deg)
    c, s = math.cos(r), math.sin(r)
    return np.array([[1.0, 0.0, 0.0],
                     [0.0, c, -s],
                     [0.0, s, c]], dtype=np.float64)


def _rotation_y(deg: float) -> np.ndarray:
    r = math.radians(deg)
    c, s = math.cos(r), math.sin(r)
    return np.array([[c, 0.0, s],
                     [0.0, 1.0, 0.0],
                     [-s, 0.0, c]], dtype=np.float64)


def _rotation_z(deg: float) -> np.ndarray:
    r = math.radians(deg)
    c, s = math.cos(r), math.sin(r)
    return np.array([[c, -s, 0.0],
                     [s, c, 0.0],
                     [0.0, 0.0, 1.0]], dtype=np.float64)


def _euler_rotation(yaw_deg: float, pitch_deg: float, roll_deg: float) -> np.ndarray:
    """Combined rotation R = R_z(yaw) @ R_y(pitch) @ R_x(roll) (extrinsic/fixed frame)."""
    return _rotation_z(yaw_deg) @ _rotation_y(pitch_deg) @ _rotation_x(roll_deg)


def _transform_matrix(translation: Tuple[float, float, float],
                      yaw_deg: float,
                      pitch_deg: float = 0.0,
                      roll_deg: float = 0.0) -> np.ndarray:
    """Build 4x4 homogeneous transform: parent-frame point -> sensor-frame point.

    Given a sensor at `translation` relative to parent, with orientation
    (yaw, pitch, roll) relative to parent frame, returns the matrix that
    expresses a parent-frame point in the sensor frame:
        p_sensor = R^T @ (p_parent - t)
    """
    R = _euler_rotation(yaw_deg, pitch_deg, roll_deg)
    t = np.array(translation, dtype=np.float64).reshape(3, 1)
    Rt = R.T
    T = np.eye(4, dtype=np.float64)
    T[:3, :3] = Rt
    T[:3, 3] = (Rt @ (-t)).reshape(3)
    return T


def _validate_rotation(R: np.ndarray, label: str) -> None:
    """Validate that R is a proper rotation (orthogonal, det=+1)."""
    if R.shape != (3, 3):
        raise ValueError(f"{label}: rotation matrix must be 3x3, got {R.shape}")
    # Orthogonality: R @ R^T ≈ I
    identity_check = R @ R.T
    if not np.allclose(identity_check, np.eye(3), atol=1e-6):
        raise ValueError(
            f"{label}: rotation matrix is not orthogonal (R*R^T != I). "
            f"Max deviation: {np.max(np.abs(identity_check - np.eye(3))):.2e}")
    # Determinant = +1 (proper rotation, no reflection)
    det = float(np.linalg.det(R))
    if not abs(det - 1.0) < 1e-6:
        raise ValueError(
            f"{label}: rotation determinant is {det:.6f}, expected +1.0 "
            f"(invalid Euler angle combination or reflection).")


def _validate_finite(value, label: str) -> float:
    f = float(value)
    if not math.isfinite(f):
        raise ValueError(f"{label}: must be a finite number, got {value}")
    return f


def compute_extrinsics(
    lidar_x: float, lidar_y: float, lidar_z: float, lidar_yaw: float,
    camera_x: float, camera_y: float, camera_z: float,
    camera_yaw: float, camera_pitch: float, camera_roll: float,
) -> dict:
    """Compute T_camera_from_lidar from mounting measurements.

    Returns a dict with the transform, measured values, and validation info.
    """
    # Validate all inputs are finite.
    lidar_x = _validate_finite(lidar_x, "lidar-x")
    lidar_y = _validate_finite(lidar_y, "lidar-y")
    lidar_z = _validate_finite(lidar_z, "lidar-z")
    lidar_yaw = _validate_finite(lidar_yaw, "lidar-yaw")
    camera_x = _validate_finite(camera_x, "camera-x")
    camera_y = _validate_finite(camera_y, "camera-y")
    camera_z = _validate_finite(camera_z, "camera-z")
    camera_yaw = _validate_finite(camera_yaw, "camera-yaw")
    camera_pitch = _validate_finite(camera_pitch, "camera-pitch")
    camera_roll = _validate_finite(camera_roll, "camera-roll")

    # Build transforms: parent(rover) -> sensor frame.
    T_lidar_from_rover = _transform_matrix(
        (lidar_x, lidar_y, lidar_z), lidar_yaw, 0.0, 0.0)
    T_camera_from_rover = _transform_matrix(
        (camera_x, camera_y, camera_z), camera_yaw, camera_pitch, camera_roll)

    # Validate rotation sub-matrices.
    _validate_rotation(T_lidar_from_rover[:3, :3], "LiDAR rotation")
    _validate_rotation(T_camera_from_rover[:3, :3], "Camera rotation")

    # T_camera_from_lidar = T_camera_from_rover * inverse(T_lidar_from_rover)
    T_camera_from_lidar = T_camera_from_rover @ np.linalg.inv(T_lidar_from_rover)

    # Validate the resulting rotation is still proper.
    _validate_rotation(T_camera_from_lidar[:3, :3],
                       "T_camera_from_lidar rotation")

    translation = T_camera_from_lidar[:3, 3]
    rotation = T_camera_from_lidar[:3, :3]

    # Extract yaw (about Z) from the combined rotation for plain-language summary.
    combined_yaw_deg = math.degrees(math.atan2(rotation[1, 0], rotation[0, 0]))

    result = {
        "calibration_date_utc": datetime.now(timezone.utc).isoformat(),
        "method": "operator-measured mounting transform (homogeneous)",
        "coordinate_convention": {
            "x": "forward",
            "y": "left",
            "z": "up",
            "positive_yaw": "counter-clockwise (viewed from +Z looking down)",
        },
        "measured_lidar": {
            "translation_m": [lidar_x, lidar_y, lidar_z],
            "yaw_deg": lidar_yaw,
            "scan_plane_height_m": lidar_z,
        },
        "measured_camera": {
            "translation_m": [camera_x, camera_y, camera_z],
            "yaw_deg": camera_yaw,
            "pitch_deg": camera_pitch,
            "roll_deg": camera_roll,
        },
        "intermediate_transforms": {
            "T_lidar_from_rover": T_lidar_from_rover.tolist(),
            "T_camera_from_rover": T_camera_from_rover.tolist(),
        },
        "T_camera_from_lidar": T_camera_from_lidar.tolist(),
        "translation_m": [float(translation[0]), float(translation[1]), float(translation[2])],
        "rotation_matrix": rotation.tolist(),
        "combined_yaw_deg": float(combined_yaw_deg),
        "rotation_valid": True,
        "determinant": float(np.linalg.det(rotation)),
        "physically_validated": False,
        "notes": (
            "Transform computed from operator-provided measurements. "
            "These values have NOT been physically validated. "
            "Set calibration.calibrated=true only after physical validation "
            "(see docs/CALIBRATION_PROCEDURE.md)."
        ),
    }
    return result


def _plain_language_summary(res: dict) -> str:
    tl = res["measured_lidar"]["translation_m"]
    tc = res["measured_camera"]["translation_m"]
    t = res["translation_m"]
    cy = res["combined_yaw_deg"]
    lines = []
    lines.append("Camera–LiDAR extrinsic calibration result")
    lines.append("=" * 45)
    lines.append("")
    lines.append("Coordinate convention: X=forward, Y=left, Z=up, positive yaw=CCW.")
    lines.append("")
    lines.append("Measured LiDAR mounting (relative to rover centre):")
    lines.append(f"  position = [{tl[0]:.3f}, {tl[1]:.3f}, {tl[2]:.3f}] m")
    lines.append(f"  yaw      = {res['measured_lidar']['yaw_deg']:.1f} deg")
    lines.append(f"  scan-plane height = {tl[2]:.3f} m")
    lines.append("")
    lines.append("Measured Camera mounting (relative to rover centre):")
    lines.append(f"  position = [{tc[0]:.3f}, {tc[1]:.3f}, {tc[2]:.3f}] m")
    lines.append(f"  yaw      = {res['measured_camera']['yaw_deg']:.1f} deg")
    lines.append(f"  pitch    = {res['measured_camera']['pitch_deg']:.1f} deg")
    lines.append(f"  roll     = {res['measured_camera']['roll_deg']:.1f} deg")
    lines.append("")
    lines.append("Resulting transform T_camera_from_lidar (LiDAR frame -> camera frame):")
    lines.append(f"  translation = [{t[0]:.3f}, {t[1]:.3f}, {t[2]:.3f}] m")
    lines.append(f"  combined yaw = {cy:.1f} deg")
    lines.append(f"  rotation determinant = {res['determinant']:.6f} (must be +1.0)")
    lines.append("")
    lines.append("Plain-language interpretation:")
    lines.append(f"  The camera is {math.hypot(t[0], t[1]):.3f} m horizontally from the LiDAR,")
    lines.append(f"  and {abs(t[2]):.3f} m {'above' if t[2] > 0 else 'below'} the LiDAR scan plane.")
    lines.append(f"  The camera's optical axis is rotated {abs(cy):.1f} deg relative to the LiDAR scan plane.")
    lines.append("")
    lines.append("WARNING: These are operator-provided measurements, not physically validated.")
    lines.append("  Do NOT set calibration.calibrated=true until validated against real targets.")
    lines.append("")
    return "\n".join(lines)


def save_extrinsics(res: dict, output_path: str) -> None:
    os.makedirs(os.path.dirname(output_path), exist_ok=True)
    with open(output_path, "w") as f:
        json.dump(res, f, indent=2)


def main() -> int:
    parser = argparse.ArgumentParser(
        description="DRISHTI camera–LiDAR extrinsic calibration from operator measurements.")
    parser.add_argument("--lidar-x", type=float, required=True,
                        help="LiDAR X position relative to rover centre (m).")
    parser.add_argument("--lidar-y", type=float, required=True,
                        help="LiDAR Y position relative to rover centre (m).")
    parser.add_argument("--lidar-z", type=float, required=True,
                        help="LiDAR Z position / scan-plane height (m).")
    parser.add_argument("--lidar-yaw", type=float, required=True,
                        help="LiDAR yaw relative to rover forward (deg, CCW positive).")
    parser.add_argument("--camera-x", type=float, required=True,
                        help="Camera X position relative to rover centre (m).")
    parser.add_argument("--camera-y", type=float, required=True,
                        help="Camera Y position relative to rover centre (m).")
    parser.add_argument("--camera-z", type=float, required=True,
                        help="Camera Z position relative to rover centre (m).")
    parser.add_argument("--camera-yaw", type=float, required=True,
                        help="Camera yaw relative to rover forward (deg, CCW positive).")
    parser.add_argument("--camera-pitch", type=float, default=0.0,
                        help="Camera pitch (deg).")
    parser.add_argument("--camera-roll", type=float, default=0.0,
                        help="Camera roll (deg).")
    parser.add_argument("--output", default=DEFAULT_EXTRINSICS_PATH,
                        help="Output extrinsics JSON path.")
    args = parser.parse_args()

    try:
        res = compute_extrinsics(
            lidar_x=args.lidar_x, lidar_y=args.lidar_y, lidar_z=args.lidar_z,
            lidar_yaw=args.lidar_yaw,
            camera_x=args.camera_x, camera_y=args.camera_y, camera_z=args.camera_z,
            camera_yaw=args.camera_yaw,
            camera_pitch=args.camera_pitch, camera_roll=args.camera_roll,
        )
    except ValueError as e:
        print(f"error: {e}", file=sys.stderr)
        return 1

    print(_plain_language_summary(res))
    print("Rotation matrix T_camera_from_lidar:")
    print(np.array(res["rotation_matrix"]))
    save_extrinsics(res, args.output)
    print(f"\nSaved to {args.output}")
    print("physically_validated = False (set true only after physical validation).")
    return 0


if __name__ == "__main__":
    sys.exit(main())
