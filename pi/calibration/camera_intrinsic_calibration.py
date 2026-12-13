"""Camera intrinsic calibration tool (checkerboard, OpenCV).

Collects checkerboard images from the real USB webcam at the operating
resolution (640x480 MJPG), detects/refines corners, runs OpenCV
calibrateCamera, and writes:

  config/calibration/camera_intrinsics.json

with the camera matrix, distortion coefficients, reprojection RMS, and
calibration metadata. A human-readable report is written next to it.

Usage (on the Pi, from the DRISHTI project root):

    source activate.sh
    python pi/calibration/camera_intrinsic_calibration.py \
        --checkerboard-cols 9 --checkerboard-rows 6 \
        --square-size-m 0.025 --min-samples 12

Operator workflow:
  1. Show the checkerboard to the camera at different positions, angles and
     distances (whole field of view, tilted boards).
  2. When corners are detected (drawn on the preview), press 'c' to capture
     that sample.
  3. Collect at least --min-samples good samples from varied views.
  4. Press 'q' to finish and run the calibration.

A display is used when available; on a headless Pi frames are saved to
data/logs/camera/calibration/ and the tool runs without a window.
"""

from __future__ import annotations

import argparse
import json
import math
import os
import sys
import time
from datetime import datetime, timezone
from typing import List, Optional, Tuple

import cv2
import numpy as np

PROJECT_ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
if PROJECT_ROOT not in sys.path:
    sys.path.insert(0, PROJECT_ROOT)

DEFAULT_INTRINSICS_PATH = os.path.join(
    PROJECT_ROOT, "config", "calibration", "camera_intrinsics.json")
DEFAULT_CALIB_IMG_DIR = os.path.join(
    PROJECT_ROOT, "data", "logs", "camera", "calibration")


def _has_display() -> bool:
    return bool(os.environ.get("DISPLAY") or os.environ.get("WAYLAND_DISPLAY"))


def _object_points(checkerboard_cols: int, checkerboard_rows: int,
                   square_size_m: float) -> np.ndarray:
    """3D points of the checkerboard corners in the board's own frame (m)."""
    objp = np.zeros((checkerboard_rows * checkerboard_cols, 3), np.float32)
    objp[:, :2] = np.mgrid[0:checkerboard_cols, 0:checkerboard_rows].T.reshape(-1, 2)
    objp *= square_size_m
    return objp


def _detect_corners(gray: np.ndarray, cols: int, rows: int) -> Optional[np.ndarray]:
    """Find and refine checkerboard corners. Returns refined corners (N,1,2) or None."""
    found, corners = cv2.findChessboardCorners(gray, (cols, rows),
                                               cv2.CALIB_CB_ADAPTIVE_THRESH +
                                               cv2.CALIB_CB_NORMALIZE_IMAGE)
    if not found:
        return None
    criteria = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 0.001)
    corners_refined = cv2.cornerSubPix(gray, corners, (11, 11), (-1, -1), criteria)
    return corners_refined


def run_calibration(checkerboard_cols: int, checkerboard_rows: int,
                    square_size_m: float, camera_device: str,
                    width: int, height: int, min_samples: int,
                    output_path: str, cal_img_dir: str) -> dict:
    """Run the interactive intrinsic calibration. Returns a result summary dict."""
    os.makedirs(cal_img_dir, exist_ok=True)
    os.makedirs(os.path.dirname(output_path), exist_ok=True)

    objp = _object_points(checkerboard_cols, checkerboard_rows, square_size_m)

    obj_points: List[np.ndarray] = []  # 3d points in real world space
    img_points: List[np.ndarray] = []  # 2d points in image plane
    captured: List[dict] = []

    backend = cv2.CAP_V4L2
    cap = cv2.VideoCapture(camera_device, backend)
    if not cap.isOpened():
        raise RuntimeError(f"cannot open camera {camera_device}")
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, width)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, height)
    cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
    actual_w = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH))
    actual_h = int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
    actual_fps = cap.get(cv2.CAP_PROP_FPS)
    print(f"Camera opened: {actual_w}x{actual_h} @ {actual_fps:.1f} fps")
    print(f"Checkerboard: {checkerboard_cols}x{checkerboard_rows}, square {square_size_m} m")
    print(f"Minimum samples: {min_samples}")
    if _has_display():
        print("Display available: preview window shown. 'c'=capture, 'q'=finish.")
    else:
        print("No display: running headless. Press Ctrl+C to finish capturing.")

    try:
        while True:
            ret, frame = cap.read()
            if not ret or frame is None or frame.size == 0:
                print("failed to grab frame", flush=True)
                time.sleep(0.05)
                continue

            gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
            corners = _detect_corners(gray, checkerboard_cols, checkerboard_rows)
            detected = corners is not None

            display = frame.copy()
            if detected:
                cv2.drawChessboardCorners(display, (checkerboard_cols, checkerboard_rows),
                                          corners, True)
                cv2.putText(display, "BOARD DETECTED - press 'c' to capture", (10, 30),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 0), 2)
            else:
                cv2.putText(display, "No checkerboard detected", (10, 30),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 0, 255), 2)
            cv2.putText(display, f"samples: {len(obj_points)}/{min_samples}", (10, 60),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 255), 2)

            if _has_display():
                cv2.imshow("DRISHTI intrinsic calibration", display)
                key = cv2.waitKey(1) & 0xFF
                if key == ord('q'):
                    break
                elif key == ord('c'):
                    if detected:
                        ts = time.strftime("%Y%m%d-%H%M%S")
                        img_path = os.path.join(cal_img_dir, f"calib-{ts}-{len(obj_points)}.jpg")
                        cv2.imwrite(img_path, frame)
                        obj_points.append(objp)
                        img_points.append(corners)
                        captured.append({
                            "image": img_path,
                            "stamp_ms": time.time() * 1000.0,
                            "corners": corners.reshape(-1, 2).tolist(),
                        })
                        print(f"captured sample {len(obj_points)} -> {img_path}", flush=True)
                    else:
                        print("no board detected, cannot capture", flush=True)
            else:
                # Headless: auto-capture detected boards at a limited rate.
                time.sleep(0.05)
                if detected and len(obj_points) < min_samples:
                    ts = time.strftime("%Y%m%d-%H%M%S")
                    img_path = os.path.join(cal_img_dir, f"calib-{ts}-{len(obj_points)}.jpg")
                    cv2.imwrite(img_path, frame)
                    obj_points.append(objp)
                    img_points.append(corners)
                    captured.append({
                        "image": img_path,
                        "stamp_ms": time.time() * 1000.0,
                        "corners": corners.reshape(-1, 2).tolist(),
                    })
                    print(f"captured sample {len(obj_points)} -> {img_path}", flush=True)
                    if len(obj_points) >= min_samples:
                        print("minimum samples reached; finishing capture", flush=True)
                        break
    finally:
        cap.release()
        if _has_display():
            cv2.destroyAllWindows()

    if len(obj_points) < min(3, min_samples):
        return {"ok": False, "error": f"too few samples: {len(obj_points)}",
                "samples": len(obj_points)}

    # Calibrate.
    rms, K, D, rvecs, tvecs, reprojection_errors = _calibrate(
        obj_points, img_points, (actual_w, actual_h))

    # Build intrinsics payload.
    intrinsics = {
        "camera_matrix": K.tolist(),
        "distortion_coefficients": D.tolist(),
        "resolution": [actual_w, actual_h],
        "calibration_date_utc": datetime.now(timezone.utc).isoformat(),
        "camera_device": camera_device,
        "checkerboard_cols": checkerboard_cols,
        "checkerboard_rows": checkerboard_rows,
        "square_size_m": square_size_m,
        "num_calibration_images": len(obj_points),
        "reprojection_rms": float(rms),
        "reprojection_errors_per_image": [float(e) for e in reprojection_errors],
        "method": "cv2.calibrateCamera (checkerboard)",
    }
    with open(output_path, "w") as f:
        json.dump(intrinsics, f, indent=2)

    # Human-readable report.
    report_path = output_path.replace(".json", ".txt")
    with open(report_path, "w") as f:
        f.write("DRISHTI Camera Intrinsic Calibration Report\n")
        f.write("=" * 50 + "\n\n")
        f.write(f"Date (UTC): {intrinsics['calibration_date_utc']}\n")
        f.write(f"Camera device: {camera_device}\n")
        f.write(f"Resolution: {actual_w}x{actual_h}\n")
        f.write(f"Checkerboard: {checkerboard_cols}x{checkerboard_rows}\n")
        f.write(f"Square size: {square_size_m} m\n")
        f.write(f"Number of calibration images: {len(obj_points)}\n")
        f.write(f"Reprojection RMS: {rms:.4f} px\n")
        f.write(f"Reprojection errors per image (px): "
                f"{[round(float(e), 4) for e in reprojection_errors]}\n")
        f.write("\nCamera matrix K:\n")
        f.write(np.array2string(K, precision=6, suppress_small=True) + "\n")
        f.write("\nDistortion coefficients D (k1, k2, p1, p2, k3):\n")
        f.write(np.array2string(D.reshape(-1), precision=6, suppress_small=True) + "\n")
        f.write("\nCalibration images saved to: " + cal_img_dir + "\n")

    # Validity check: reprojection RMS should be reasonably low (< 1.0 px is
    # good, < 0.5 px is excellent). Flag but do not silently reject; the
    # operator decides whether to trust it.
    valid = rms < 1.0 and len(obj_points) >= min_samples

    return {
        "ok": True,
        "valid": valid,
        "rms": float(rms),
        "samples": len(obj_points),
        "output_path": output_path,
        "report_path": report_path,
        "camera_matrix": K.tolist(),
        "distortion_coefficients": D.tolist(),
        "reprojection_errors": [float(e) for e in reprojection_errors],
        "error": "" if valid else "high reprojection RMS; calibration may be poorly constrained",
    }


def _calibrate(obj_points: List[np.ndarray], img_points: List[np.ndarray],
               image_size: Tuple[int, int]):
    """Run cv2.calibrateCamera and return RMS, K, D, rvecs, tvecs, per-image errors."""
    rms, K, D, rvecs, tvecs = cv2.calibrateCamera(
        obj_points, img_points, image_size, None, None)
    # Per-image reprojection error.
    errors = []
    for i in range(len(obj_points)):
        proj, _ = cv2.projectPoints(obj_points[i], rvecs[i], tvecs[i], K, D)
        err = cv2.norm(img_points[i], proj, cv2.NORM_L2) / len(proj)
        errors.append(float(err))
    return rms, K, D, rvecs, tvecs, errors


def main() -> int:
    parser = argparse.ArgumentParser(
        description="DRISHTI camera intrinsic calibration (checkerboard).")
    parser.add_argument("--checkerboard-cols", type=int, default=9,
                        help="Number of inner checkerboard corners (columns).")
    parser.add_argument("--checkerboard-rows", type=int, default=6,
                        help="Number of inner checkerboard corners (rows).")
    parser.add_argument("--square-size-m", type=float, required=True,
                        help="Physical checkerboard square size in metres (REQUIRED).")
    parser.add_argument("--camera-device", default="/dev/video0",
                        help="V4L2 camera device path.")
    parser.add_argument("--width", type=int, default=640, help="Capture width.")
    parser.add_argument("--height", type=int, default=480, help="Capture height.")
    parser.add_argument("--min-samples", type=int, default=10,
                        help="Minimum calibration samples to collect.")
    parser.add_argument("--output", default=DEFAULT_INTRINSICS_PATH,
                        help="Output intrinsics JSON path.")
    parser.add_argument("--cal-img-dir", default=DEFAULT_CALIB_IMG_DIR,
                        help="Directory for saved calibration images.")
    args = parser.parse_args()

    if not args.square_size_m or args.square_size_m <= 0:
        parser.error("--square-size-m must be a positive number (physical measurement).")

    try:
        result = run_calibration(
            checkerboard_cols=args.checkerboard_cols,
            checkerboard_rows=args.checkerboard_rows,
            square_size_m=args.square_size_m,
            camera_device=args.camera_device,
            width=args.width,
            height=args.height,
            min_samples=args.min_samples,
            output_path=args.output,
            cal_img_dir=args.cal_img_dir,
        )
    except Exception as e:
        print(f"calibration failed: {e}", file=sys.stderr)
        return 1

    print("\n=== Calibration result ===")
    print(f"ok: {result.get('ok')}")
    print(f"valid: {result.get('valid')}")
    if not result.get("ok"):
        print(f"error: {result.get('error')}")
        return 1
    print(f"samples: {result['samples']}")
    print(f"reprojection_rms: {result['rms']:.4f} px")
    print(f"output: {result['output_path']}")
    print(f"report: {result['report_path']}")
    print(f"K:\n{np.array(result['camera_matrix'])}")
    print(f"D: {np.array(result['distortion_coefficients']).reshape(-1)}")
    if not result.get("valid"):
        print("WARNING: calibration may be poorly constrained (high RMS or too few samples).")
        print("Do not set calibration.calibrated=true until validated.")
    return 0 if result.get("valid") else 2


if __name__ == "__main__":
    sys.exit(main())
