"""Hardware integration test: real USB webcam acquisition.

Verifies:
  * The camera device (/dev/video0) opens with the V4L2 backend.
  * Frames are captured continuously at the configured resolution.
  * Actual image data is returned (not simulated).
  * FPS is measured.

Run:  source activate.sh && python tests/hardware/test_camera_hardware.py
Requires the USB webcam to be plugged in.
"""

import os
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

import cv2  # noqa: E402  (path inserted above)

PROJECT_ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from pi.sensors.usb_camera import UsbCamera, CameraConfig  # noqa: E402


def main():
    cfg = CameraConfig(os.path.join(PROJECT_ROOT, "config/camera.yaml"))
    print("=== Camera Hardware Test ===")
    print("Config simulation_mode:", cfg.simulation_mode)
    assert cfg.simulation_mode is False, "simulation_mode must be false for hardware test"
    device_path = cfg.resolve_device_path()
    assert device_path is not None, "No camera device path resolved (tried primary + fallbacks)"
    print("Resolved camera device path:", device_path)

    driver = UsbCamera(config=cfg)
    started = driver.start()
    print("Driver started:", started)

    frame = driver.get_single_frame(timeout_s=8.0)
    assert frame is not None, "No frame received within timeout"
    assert frame.device != "simulation", "Expected real device, got simulation"
    assert frame.frame is not None and frame.frame.size > 0
    h, w = frame.frame.shape[:2]
    print(f"Frame: {w}x{h}, device={frame.device}, seq={frame.sequence}")
    assert (w, h) == (cfg.width, cfg.height), f"resolution mismatch {(w,h)}"

    # Let the driver run for a couple of seconds so capture FPS is measured.
    time.sleep(2.0)
    health = driver.health
    print("Health:", {
        "connected": health.connected, "capturing": health.capturing,
        "width": health.width, "height": health.height,
        "fps_capture": round(health.fps_capture, 1), "mode": health.mode,
        "error": health.error,
    })
    assert health.connected is True
    assert health.capturing is True
    assert health.mode == "real"
    # fps_capture is updated internally every 10 frames.
    print(f"Measured capture fps: {health.fps_capture:.1f}")
    assert health.fps_capture > 5.0, f"Capture FPS too low: {health.fps_capture}"

    driver.stop()
    print("=== Camera hardware test PASSED ===")


if __name__ == "__main__":
    main()
