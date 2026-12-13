"""Unit tests for fusion coordinate transforms and projection (no hardware required)."""

import math
import sys

sys.path.insert(0, "/home/venom/DRISHTI")

import numpy as np

from pi.perception.sensor_fusion import (
    lidar_rover_to_camera, project_to_image, _rotation_matrix, _translation_matrix,
)


def test_rotation_matrix():
    R = _rotation_matrix(0.0)
    assert np.allclose(R, np.eye(3))
    R90 = _rotation_matrix(90.0)
    # CCW 90 deg: x->y, y->-x in the 2D sub-block.
    assert np.allclose(R90[:2, :2], [[0, -1], [1, 0]], atol=1e-6)


def test_translation_matrix():
    T = _translation_matrix(1.0, 2.0, 3.0)
    assert np.allclose(T[0, 3], 1.0)
    assert np.allclose(T[1, 3], 2.0)
    assert np.allclose(T[2, 3], 3.0)
    assert np.allclose(T[:3, :3], np.eye(3))


def test_lidar_rover_to_camera_identity():
    # LiDAR and camera co-located, same orientation: points unchanged.
    pts = np.array([[1.0, 0.0], [0.0, 1.0], [2.0, 3.0]], dtype=np.float64)
    out = lidar_rover_to_camera(
        pts, lidar_z=0.0,
        lidar_mount_translation=(0.0, 0.0, 0.0), lidar_mount_yaw_deg=0.0,
        camera_mount_translation=(0.0, 0.0, 0.0), camera_mount_yaw_deg=0.0)
    assert np.allclose(out[:, 0], pts[:, 0])
    assert np.allclose(out[:, 1], pts[:, 1])
    assert np.allclose(out[:, 2], 0.0)


def test_lidar_rover_to_camera_translation():
    # Camera 1 m forward of LiDAR: a point 1 m in front of LiDAR is at camera Z=0?
    # Use rover->camera: camera at (1,0,0) means LiDAR points shift by -1 in X.
    pts = np.array([[1.0, 0.0]], dtype=np.float64)  # 1 m forward of rover
    out = lidar_rover_to_camera(
        pts, lidar_z=0.0,
        lidar_mount_translation=(0.0, 0.0, 0.0), lidar_mount_yaw_deg=0.0,
        camera_mount_translation=(1.0, 0.0, 0.0), camera_mount_yaw_deg=0.0)
    # Point at rover X=1; camera at rover X=1 -> point at camera Z=0.
    assert abs(out[0, 2] - 0.0) < 1e-6, out


def test_project_to_image_identity():
    # Point on optical axis at Z=1 projects to principal point.
    K = np.array([[500.0, 0.0, 320.0],
                  [0.0, 500.0, 240.0],
                  [0.0, 0.0, 1.0]], dtype=np.float64)
    pts = np.array([[0.0, 0.0, 1.0]], dtype=np.float64)  # on axis, 1 m away
    px, valid = project_to_image(pts, K, D=None)
    assert valid[0]
    assert abs(px[0, 0] - 320) < 1
    assert abs(px[0, 1] - 240) < 1


def test_project_to_image_behind_camera_invalid():
    K = np.eye(3, dtype=np.float64)
    pts = np.array([[0.0, 0.0, -1.0]], dtype=np.float64)  # behind camera
    px, valid = project_to_image(pts, K, D=None)
    assert not valid[0]


def test_project_to_image_empty():
    pts = np.zeros((0, 3), dtype=np.float64)
    K = np.eye(3, dtype=np.float64)
    px, valid = project_to_image(pts, K, D=None)
    assert px.shape == (0, 2)
    assert valid.shape == (0,)


if __name__ == "__main__":
    test_rotation_matrix()
    test_translation_matrix()
    test_lidar_rover_to_camera_identity()
    test_lidar_rover_to_camera_translation()
    test_project_to_image_identity()
    test_project_to_image_behind_camera_invalid()
    test_project_to_image_empty()
    print("ALL fusion geometry unit tests PASSED")
