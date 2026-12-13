"""DRISHTI USB webcam acquisition driver.

Uses OpenCV with the V4L2 backend to capture real frames from the USB webcam.
Real hardware is required. When no camera device is present, a clearly-labelled
SIMULATION mode can be opted into via config (camera.simulation_mode) for
offline software testing ONLY. Simulation is NEVER activated silently.
"""

from __future__ import annotations

import os
import threading
import time
from dataclasses import dataclass, field
from typing import Callable, List, Optional

import math

import cv2
import numpy as np

try:
    import yaml
except Exception:  # pragma: no cover
    yaml = None


@dataclass
class CameraFrame:
    """A single captured frame."""
    frame: np.ndarray                  # BGR uint8 (H, W, 3)
    timestamp_ms: float
    width: int
    height: int
    device: str
    sequence: int = 0
    healthy: bool = True


@dataclass
class CameraHealth:
    connected: bool = False
    capturing: bool = False
    device: str = ""
    width: int = 0
    height: int = 0
    fps: float = 0.0
    fps_capture: float = 0.0
    last_frame_ms: float = 0.0
    error: str = ""
    frame_failures: int = 0
    reconnect_attempts: int = 0
    mode: str = "unknown"  # "real" | "simulation"


class CameraConfig:
    def __init__(self, path: str = "config/camera.yaml"):
        self.path = path
        data = {}
        if yaml and os.path.exists(path):
            with open(path) as f:
                data = yaml.safe_load(f) or {}
        dev = data.get("device", {})
        vid = data.get("video", {})
        ctrl = data.get("controls", {})
        recon = data.get("reconnection", {})
        dat = data.get("data", {})
        prev = data.get("preview", {})

        self.path: str = dev.get("path", "/dev/video0")
        self.fallback_paths: List[str] = list(dev.get("fallback_paths", []))
        self.simulation_mode: bool = bool(dev.get("simulation_mode", False))

        self.width: int = int(vid.get("width", 640))
        self.height: int = int(vid.get("height", 480))
        self.fps: int = int(vid.get("fps", 30))
        self.fourcc: str = str(vid.get("fourcc", "MJPG"))
        self.backend: str = str(vid.get("backend", "V4L2"))

        self.exposure_auto: int = int(ctrl.get("exposure_auto", 1))
        self.exposure_absolute: int = int(ctrl.get("exposure_absolute", 150))
        self.brightness: int = int(ctrl.get("brightness", 128))
        self.contrast: int = int(ctrl.get("contrast", 128))
        self.saturation: int = int(ctrl.get("saturation", 128))
        self.gain: int = int(ctrl.get("gain", 0))

        self.reconnect_interval_s: float = float(recon.get("reconnect_interval_s", 3.0))
        self.max_frame_failures: int = int(recon.get("max_frame_failures", 10))
        self.cooldown_s: float = float(recon.get("cooldown_s", 1.0))

        self.log_dir: str = dat.get("log_dir", "data/logs/camera")
        self.save_every_n: int = int(dat.get("save_every_n", 0))
        self.log_enabled: bool = bool(dat.get("enabled", False))

        self.preview_width: int = int(prev.get("width", 320))
        self.preview_height: int = int(prev.get("height", 240))
        self.preview_jpeg_quality: int = int(prev.get("jpeg_quality", 40))
        self.preview_max_fps: float = float(prev.get("max_fps", 10.0))

        # Frame freshness settings.
        fresh = data.get("freshness", {})
        self.stale_frame_threshold_s: float = float(
            fresh.get("stale_frame_threshold_s", 0.5))
        self.detection_queue_maxlen: int = int(
            fresh.get("detection_queue_maxlen", 1))
        self.camera_queue_maxlen: int = int(
            fresh.get("camera_queue_maxlen", 1))

    def resolve_device_path(self) -> Optional[str]:
        """Pick the best available camera device path.

        Tries the configured path first, then each fallback path. Returns None
        if no candidate exists (caller decides simulation/offline).
        """
        candidates = [self.path] + [p for p in self.fallback_paths if p != self.path]
        for p in candidates:
            if p and os.path.exists(p):
                return p
        return None


# ---------------------------------------------------------------------------
# Simulation (offline testing only)
# ---------------------------------------------------------------------------


class _SimulatedCamera:
    """Generates synthetic frames. NEVER used when real hardware is present."""

    def __init__(self, config: CameraConfig):
        self.config = config
        self._seq = 0

    def frame(self) -> CameraFrame:
        self._seq += 1
        h, w = self.config.height, self.config.width
        # Gradient + moving bar so it's obviously synthetic and changing.
        img = np.zeros((h, w, 3), dtype=np.uint8)
        img[:, :, 0] = np.linspace(0, 255, w, dtype=np.uint8).reshape(1, w)
        img[:, :, 1] = np.linspace(0, 255, h, dtype=np.uint8).reshape(h, 1)
        cx = int((w / 2) + (w / 3) * math.sin(time.time() * 2))
        cv2.circle(img, (cx, h // 2), 60, (0, 255, 0), -1)
        cv2.putText(img, "SIMULATED - no real camera", (20, 40),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 0, 255), 2)
        return CameraFrame(
            frame=img,
            timestamp_ms=time.time() * 1000.0,
            width=w,
            height=h,
            device="simulation",
            sequence=self._seq,
            healthy=True,
        )


# ---------------------------------------------------------------------------
# Real driver
# ---------------------------------------------------------------------------


class UsbCamera:
    """Acquires USB webcam frames, applies controls, logs, publishes callbacks."""

    def __init__(self, config: Optional[CameraConfig] = None,
                 frame_callback: Optional[Callable[[CameraFrame], None]] = None):
        self.config = config or CameraConfig()
        self._callback = frame_callback
        self._lock = threading.Lock()
        self._health = CameraHealth(mode="simulation" if self.config.simulation_mode else "unknown")
        self._running = False
        self._thread: Optional[threading.Thread] = None
        self._stop_event = threading.Event()
        self._cap: Optional[cv2.VideoCapture] = None
        self._sim = _SimulatedCamera(self.config) if self.config.simulation_mode else None
        self._seq = 0
        self._log_file = None
        self._last_frame_ms = 0.0
        self._frame_times: List[float] = []
        self._reconnect_attempts = 0
        # Thread-safe latest-frame buffer for the dashboard and MJPEG stream.
        self._latest_frame: Optional[CameraFrame] = None
        self._latest_frame_lock = threading.Lock()
        # Resolved capture device - selected once, retained until genuine failure.
        self._resolved_device: Optional[str] = None

        if self.config.log_enabled:
            os.makedirs(self.config.log_dir, exist_ok=True)
            ts = time.strftime("%Y%m%d-%H%M%S")
            self._log_file = open(os.path.join(self.config.log_dir, f"cap-{ts}.jsonl"), "a")

    # -- lifecycle -------------------------------------------------------

    @property
    def health(self) -> CameraHealth:
        with self._lock:
            h = self._health
            return CameraHealth(
                connected=h.connected,
                capturing=h.capturing,
                device=h.device,
                width=h.width,
                height=h.height,
                fps=h.fps,
                fps_capture=h.fps_capture,
                last_frame_ms=h.last_frame_ms,
                error=h.error,
                frame_failures=h.frame_failures,
                reconnect_attempts=h.reconnect_attempts,
                mode=h.mode,
            )

    @property
    def is_healthy(self) -> bool:
        return self.health.connected and self.health.capturing

    def start(self) -> bool:
        if self._running:
            return True
        self._running = True
        self._stop_event.clear()
        self._thread = threading.Thread(target=self._run_loop, name="usb-camera", daemon=True)
        self._thread.start()
        return True

    def stop(self) -> None:
        self._running = False
        self._stop_event.set()
        if self._thread and self._thread is not threading.current_thread():
            self._thread.join(timeout=5.0)
        self._release_device()
        if self._log_file:
            self._log_file.close()
            self._log_file = None

    # -- main loop -------------------------------------------------------

    def _run_loop(self) -> None:
        self._health.mode = ("real"
                             if (not self.config.simulation_mode
                                 and self.config.resolve_device_path() is not None)
                             else "simulation")

        # Resolve the capture device once and retain it until genuine failure.
        # Avoids flapping between /dev/video0 and /dev/video1 on transient errors.
        self._resolved_device = None

        while self._running and not self._stop_event.is_set():
            if not self.config.simulation_mode:
                # Re-resolve only if we don't already have a device.
                if self._resolved_device is None:
                    self._resolved_device = self.config.resolve_device_path()
                    if self._resolved_device is None:
                        # No camera device available right now: reconnect with backoff.
                        with self._lock:
                            self._health.connected = False
                            self._health.capturing = False
                            self._health.error = "no camera device available"
                            self._reconnect_attempts += 1
                            self._health.reconnect_attempts = self._reconnect_attempts
                        self._release_device()
                        self._stop_event.wait(self.config.reconnect_interval_s)
                        continue
                ok = self._acquire_real_once(self._resolved_device)
                if not ok:
                    # Device lost: clear resolved device so we re-resolve next time.
                    # This allows recovery if the camera reappears on a different node.
                    with self._lock:
                        self._health.connected = False
                        self._health.capturing = False
                        self._health.error = "camera not available or lost"
                        self._reconnect_attempts += 1
                        self._health.reconnect_attempts = self._reconnect_attempts
                    self._release_device()
                    self._resolved_device = None
                    self._stop_event.wait(self.config.reconnect_interval_s)
                    continue
            else:
                try:
                    self._publish(self._sim.frame())
                except Exception as e:
                    with self._lock:
                        self._health.error = f"simulation error: {e}"
                target = max(self.config.fps, 1.0)
                self._stop_event.wait(1.0 / target)

    def _acquire_real_once(self, device_path: str) -> bool:
        """Open, configure, and stream until device is lost. Returns False when lost."""
        backend = cv2.CAP_V4L2 if self.config.backend == "V4L2" else cv2.CAP_ANY
        cap = cv2.VideoCapture(device_path, backend)
        if not cap.isOpened():
            with self._lock:
                self._health.error = f"cannot open {device_path}"
            cap.release()
            return False

        try:
            cap.set(cv2.CAP_PROP_FRAME_WIDTH, self.config.width)
            cap.set(cv2.CAP_PROP_FRAME_HEIGHT, self.config.height)
            cap.set(cv2.CAP_PROP_FPS, self.config.fps)
            fourcc = cv2.VideoWriter_fourcc(*self.config.fourcc)
            cap.set(cv2.CAP_PROP_FOURCC, fourcc)

            # Apply controls "where supported" — ignore failures.
            self._apply_controls(cap)

            actual_w = cap.get(cv2.CAP_PROP_FRAME_WIDTH)
            actual_h = cap.get(cv2.CAP_PROP_FRAME_HEIGHT)
            actual_fps = cap.get(cv2.CAP_PROP_FPS)
            with self._lock:
                self._health.connected = True
                self._health.capturing = True
                self._health.width = int(actual_w)
                self._health.height = int(actual_h)
                self._health.fps = float(actual_fps)
                self._health.error = ""
                self._health.device = device_path
                self._cap = cap
        except Exception as e:
            with self._lock:
                self._health.error = f"configure error: {e}"
            cap.release()
            return False

        fail_count = 0
        t0 = time.time()
        n = 0
        while self._running and not self._stop_event.is_set():
            ret, frame = cap.read()
            if not ret or frame is None or frame.size == 0:
                fail_count += 1
                with self._lock:
                    self._health.frame_failures = fail_count
                    self._health.error = "failed to read frame"
                if fail_count >= self.config.max_frame_failures:
                    break
                self._stop_event.wait(0.01)
                continue

            fail_count = 0
            n += 1
            now = time.time()
            if n % 10 == 0:
                dt = now - t0
                if dt > 0:
                    with self._lock:
                        self._health.fps_capture = n / dt
                t0 = now
                n = 0

            self._publish(CameraFrame(
                frame=frame.copy(),
                timestamp_ms=now * 1000.0,
                width=int(actual_w),
                height=int(actual_h),
                device=self.config.path,
                sequence=self._seq,
                healthy=True,
            ))
            self._seq += 1

        # Stream ended.
        with self._lock:
            self._health.connected = False
            self._health.capturing = False
        cap.release()
        with self._lock:
            self._cap = None
        return False  # signal reconnect

    def _apply_controls(self, cap: cv2.VideoCapture) -> None:
        """Best-effort V4L2 controls; silently ignored if unsupported."""
        controls = [
            (cv2.CAP_PROP_EXPOSURE, self.config.exposure_absolute),
        ]
        # Note: exposure_auto/brightness/etc. require V4L2 backend-specific ids;
        # OpenCV exposes only a subset portably. We set what we can and ignore errors.
        for prop, val in controls:
            try:
                cap.set(prop, val)
            except Exception:
                pass

    def _publish(self, frame: CameraFrame) -> None:
        with self._lock:
            self._health.last_frame_ms = frame.timestamp_ms
            self._health.connected = True
            self._health.capturing = True
            self._health.error = ""

        # Store latest valid frame in thread-safe buffer for dashboard / MJPEG stream.
        with self._latest_frame_lock:
            self._latest_frame = frame

        if self.config.log_enabled and self._log_file:
            try:
                self._log_file.write(json.dumps({
                    "timestamp_ms": frame.timestamp_ms,
                    "sequence": frame.sequence,
                    "width": frame.width,
                    "height": frame.height,
                    "device": frame.device,
                }) + "\n")
                self._log_file.flush()
            except Exception:
                pass

        # Save sample frames periodically.
        if (self.config.save_every_n > 0 and
                self._seq % self.config.save_every_n == 0 and
                self.config.log_enabled):
            try:
                os.makedirs(self.config.log_dir, exist_ok=True)
                name = os.path.join(self.config.log_dir,
                                    f"frame-{frame.sequence}.jpg")
                cv2.imwrite(name, frame.frame,
                            [int(cv2.IMWRITE_JPEG_QUALITY), 80])
            except Exception:
                pass

        if self._callback:
            try:
                self._callback(frame)
            except Exception:
                # Never let a callback kill acquisition.
                pass

    def _release_device(self) -> None:
        cap = self._cap
        self._cap = None
        if cap is not None:
            try:
                cap.release()
            except Exception:
                pass

    # -- preview encoding for dashboard ---------------------------------

    def encode_preview(self, frame: np.ndarray,
                       width: Optional[int] = None,
                       height: Optional[int] = None,
                       jpeg_quality: Optional[int] = None) -> Optional[bytes]:
        """Encode a BGR frame as a JPEG preview (bounded size for bandwidth).

        Optional width/height/jpeg_quality overrides allow the adaptive video
        controller to throttle resolution and quality without reconfiguring the
        capture device. Local capture and object detection keep running at full
        quality; only the network preview is adapted.
        """
        try:
            out_w = width if width is not None else self.config.preview_width
            out_h = height if height is not None else self.config.preview_height
            quality = jpeg_quality if jpeg_quality is not None else self.config.preview_jpeg_quality
            small = cv2.resize(frame, (out_w, out_h),
                               interpolation=cv2.INTER_AREA)
            ok, buf = cv2.imencode(".jpg", small,
                                   [int(cv2.IMWRITE_JPEG_QUALITY),
                                    int(quality)])
            if ok:
                return buf.tobytes()
        except Exception:
            pass
        return None

    def get_single_frame(self, timeout_s: float = 5.0) -> Optional[CameraFrame]:
        """Blocking: return one frame. Used by tests/health checks."""
        result: List[Optional[CameraFrame]] = []

        def cb(frame: CameraFrame) -> None:
            result.append(frame)

        prev_cb = self._callback
        self._callback = cb
        if not self._running:
            self.start()
        deadline = time.time() + timeout_s
        while time.time() < deadline and not result:
            time.sleep(0.01)
        self._callback = prev_cb
        return result[0] if result else None

    def get_latest_frame(self) -> Optional[CameraFrame]:
        """Return the most recent valid camera frame without blocking.

        Never modifies the callback or waits for a new frame. Returns None if
        no frame has been captured yet. Safe to call from the dashboard snapshot
        and MJPEG stream endpoints at any rate.
        """
        with self._latest_frame_lock:
            if self._latest_frame is None:
                return None
            return CameraFrame(
                frame=self._latest_frame.frame.copy(),
                timestamp_ms=self._latest_frame.timestamp_ms,
                width=self._latest_frame.width,
                height=self._latest_frame.height,
                device=self._latest_frame.device,
                sequence=self._latest_frame.sequence,
                healthy=self._latest_frame.healthy,
            )


__all__ = ["UsbCamera", "CameraConfig", "CameraFrame", "CameraHealth"]
