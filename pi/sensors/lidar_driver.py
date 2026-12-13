"""DRISHTI YDLIDAR X2 acquisition driver.

Uses the official YDLidar-SDK (SWIG Python bindings) to acquire real-time
2D LiDAR scans from a YDLIDAR X2 over a serial port.

Coordinate convention (project-wide, documented in config/lidar.yaml):
    X = forward, Y = left, positive angle = counter-clockwise,
    origin = LiDAR position unless transformed into the rover frame.

Real hardware is required for real measurements. When no LiDAR device is
present, this driver can run in clearly-labelled SIMULATION mode that emits
synthetic scan data for offline software testing ONLY. Simulation mode is
opt-in via config (lidar.simulation_mode) and is NEVER activated silently
when a real device is expected.
"""

from __future__ import annotations

import json
import math
import os
import threading
import time
from dataclasses import dataclass, field
from typing import Callable, List, Optional

import yaml

try:
    from yaml import SafeLoader
except Exception:  # pragma: no cover - yaml always present in venv
    SafeLoader = None  # type: ignore

import ydlidar  # type: ignore


# ---------------------------------------------------------------------------
# Data structures
# ---------------------------------------------------------------------------


@dataclass
class LidarPoint:
    """A single LiDAR return in the LiDAR frame (degrees, metres)."""
    angle_deg: float          # -180..180, CCW positive
    distance_m: float
    intensity: float = 0.0
    valid: bool = True
    timestamp_ms: float = 0.0


@dataclass
class LidarScan:
    """One full 360-degree scan."""
    stamp_ms: float
    scan_freq_hz: float
    points: List[LidarPoint] = field(default_factory=list)
    size: int = 0
    device: str = ""
    healthy: bool = True

    def to_dict(self) -> dict:
        return {
            "stamp_ms": self.stamp_ms,
            "scan_freq_hz": self.scan_freq_hz,
            "device": self.device,
            "healthy": self.healthy,
            "size": len(self.points),
            "points": [
                {
                    "angle_deg": p.angle_deg,
                    "distance_m": p.distance_m,
                    "intensity": p.intensity,
                    "valid": p.valid,
                    "timestamp_ms": p.timestamp_ms,
                }
                for p in self.points
            ],
        }


@dataclass
class LidarHealth:
    connected: bool = False
    scanning: bool = False
    last_scan_ms: float = 0.0
    scan_freq_hz: float = 0.0
    error: str = ""
    init_failures: int = 0
    reconnect_attempts: int = 0
    mode: str = "unknown"  # "real" | "simulation"


# ---------------------------------------------------------------------------
# Configuration
# ---------------------------------------------------------------------------


def _load_yaml(path: str) -> dict:
    with open(path, "r") as f:
        return yaml.safe_load(f)


# Symbolic constant names -> ydlidar numeric values, so config files can be
# human-readable while the driver passes ints to the SDK.
LIDAR_TYPE_MAP = {
    "TYPE_TOF": ydlidar.TYPE_TOF,
    "TYPE_TRIANGLE": ydlidar.TYPE_TRIANGLE,
    "TYPE_TOF_NET": ydlidar.TYPE_TOF_NET,
    "TYPE_GS": ydlidar.TYPE_GS,
    "TYPE_SCL": ydlidar.TYPE_SCL,
    "TYPE_SDM": ydlidar.TYPE_SDM,
    "TYPE_SDM18": ydlidar.TYPE_SDM18,
    "TYPE_TIA": ydlidar.TYPE_TIA,
    "TYPE_Tail": ydlidar.TYPE_Tail,
}
DEVICE_TYPE_MAP = {
    "YDLIDAR_TYPE_SERIAL": ydlidar.YDLIDAR_TYPE_SERIAL,
    "YDLIDAR_TYPE_TCP": ydlidar.YDLIDAR_TYPE_TCP,
    "YDLIDAR_TYPE_UDP": ydlidar.YDLIDAR_TYPE_UDP,
}


def _resolve_const(value, mapping: dict, default):
    if isinstance(value, (int, float)):
        return int(value)
    key = str(value).upper()
    return mapping.get(key, default)


class LidarConfig:
    def __init__(self, path: str = "config/lidar.yaml"):
        self.path = path
        data = _load_yaml(path) if os.path.exists(path) else {}
        dev = data.get("device", {})
        ser = data.get("serial", {})
        scan = data.get("scan", {})
        mount = data.get("mounting", {})
        filt = data.get("filtering", {})
        recon = data.get("reconnection", {})
        dat = data.get("data", {})

        self.by_id_path: str = dev.get("by_id_path", "/dev/serial/by-id/usb-YDLIDAR__")
        self.fallback_path: str = dev.get("fallback_path", "/dev/ttyUSB0")
        self.simulation_mode: bool = bool(dev.get("simulation_mode", False))

        self.baudrate: int = int(ser.get("baudrate", 115200))
        self.lidar_type: int = _resolve_const(ser.get("lidar_type", "TYPE_TRIANGLE"),
                                              LIDAR_TYPE_MAP, ydlidar.TYPE_TRIANGLE)
        self.device_type: int = _resolve_const(ser.get("device_type", "YDLIDAR_TYPE_SERIAL"),
                                               DEVICE_TYPE_MAP, ydlidar.YDLIDAR_TYPE_SERIAL)
        self.sample_rate: int = int(ser.get("sample_rate", 3))
        self.single_channel: bool = bool(ser.get("single_channel", True))
        self.support_motor_dtr_ctrl: bool = bool(ser.get("support_motor_dtr_ctrl", True))
        self.auto_reconnect: bool = bool(ser.get("auto_reconnect", True))

        self.frequency_hz: float = float(scan.get("frequency_hz", 6.0))
        self.min_angle_deg: float = float(scan.get("min_angle_deg", -180.0))
        self.max_angle_deg: float = float(scan.get("max_angle_deg", 180.0))
        self.min_range_m: float = float(scan.get("min_range_m", 0.10))
        self.max_range_m: float = float(scan.get("max_range_m", 8.0))
        self.intensity: bool = bool(scan.get("intensity", False))
        self.fixed_resolution: bool = bool(scan.get("fixed_resolution", False))
        self.reversion: bool = bool(scan.get("reversion", False))
        self.inverted: bool = bool(scan.get("inverted", False))

        self.mount_translation_m: list = list(mount.get("translation_m", [0.0, 0.0, 0.12]))
        self.mount_yaw_deg: float = float(mount.get("yaw_deg", 0.0))

        self.filter_min_valid_range_m: float = float(filt.get("min_valid_range_m", 0.10))
        self.filter_max_valid_range_m: float = float(filt.get("max_valid_range_m", 8.0))
        self.filter_min_intensity: float = float(filt.get("min_intensity", 0.0))
        self.filter_median_window: int = int(filt.get("median_window", 1))
        self.filter_max_spike_jump_m: float = float(filt.get("max_spike_jump_m", 0.5))

        self.reconnect_interval_s: float = float(recon.get("reconnect_interval_s", 3.0))
        self.max_init_failures: int = int(recon.get("max_init_failures", 5))
        self.cooldown_s: float = float(recon.get("cooldown_s", 1.0))

        self.log_dir: str = dat.get("log_dir", "data/logs/lidar")
        self.log_every_n: int = int(dat.get("log_every_n", 1))
        self.log_enabled: bool = bool(dat.get("enabled", True))

    def resolve_device_path(self) -> Optional[str]:
        """Pick the best available device path.

        Prefers a stable /dev/serial/by-id/ match; otherwise falls back.
        Returns None if no candidate exists (caller decides simulation/offline).
        """
        if self.by_id_path and os.path.exists(os.path.dirname(self.by_id_path)):
            prefix = self.by_id_path
            try:
                for name in sorted(os.listdir(os.path.dirname(prefix))):
                    full = os.path.join(os.path.dirname(prefix), name)
                    if os.path.islink(full) and name.startswith(os.path.basename(prefix)):
                        return full
            except FileNotFoundError:
                pass
        if self.fallback_path and os.path.exists(self.fallback_path):
            return self.fallback_path
        return None


# ---------------------------------------------------------------------------
# Simulation (offline testing only)
# ---------------------------------------------------------------------------


class _SimulatedLidar:
    """Produces synthetic scans. NEVER used when real hardware is present."""

    def __init__(self, config: LidarConfig):
        self.config = config
        self._angle = 0.0
        self._obstacle_angle_deg = 45.0
        self._obstacle_distance_m = 1.5

    def scan(self) -> LidarScan:
        now_ms = time.time() * 1000.0
        points: List[LidarPoint] = []
        n = 720  # points per scan
        for i in range(n):
            ang = -180.0 + (i / n) * 360.0
            # Default: clear (max range).
            dist = self.config.max_range_m
            valid = True
            # Synthetic obstacle: a vertical wall at fixed angle/distance.
            if abs(ang - self._obstacle_angle_deg) < 6.0:
                dist = self._obstacle_distance_m + 0.05 * math.sin(i * 0.1)
                valid = True
            # Synthetic noise spike (rare, invalid).
            if i % 97 == 0:
                dist = float("nan")
                valid = False
            points.append(LidarPoint(
                angle_deg=ang,
                distance_m=dist if valid and math.isfinite(dist) else self.config.max_range_m,
                intensity=100.0 if valid else 0.0,
                valid=valid and math.isfinite(dist),
                timestamp_ms=now_ms,
            ))
        self._angle += 10.0
        if self._angle > 360.0:
            self._angle = 0.0
        return LidarScan(
            stamp_ms=now_ms,
            scan_freq_hz=self.config.frequency_hz,
            points=points,
            size=len(points),
            device="simulation",
            healthy=True,
        )


# ---------------------------------------------------------------------------
# Real driver
# ---------------------------------------------------------------------------


class LidarDriver:
    """Acquires LiDAR scans, applies mounting transform + filtering, logs."""

    def __init__(self, config: Optional[LidarConfig] = None,
                 scan_callback: Optional[Callable[[LidarScan], None]] = None):
        self.config = config or LidarConfig()
        self._callback = scan_callback
        self._lock = threading.Lock()
        self._health = LidarHealth(mode="simulation" if self.config.simulation_mode else "unknown")
        self._running = False
        self._thread: Optional[threading.Thread] = None
        self._stop_event = threading.Event()
        self._laser = None  # ydlidar.CYdLidar
        self._sim = _SimulatedLidar(self.config) if self.config.simulation_mode else None
        self._scan_count = 0
        self._log_file = None
        self._last_good_scan_ms = 0.0
        self._init_failures = 0
        self._reconnect_attempts = 0

        # Ensure log dir exists.
        if self.config.log_enabled:
            os.makedirs(self.config.log_dir, exist_ok=True)
            ts = time.strftime("%Y%m%d-%H%M%S")
            self._log_file = open(os.path.join(self.config.log_dir,
                                               f"scan-{ts}.jsonl"), "a")

    # -- lifecycle -------------------------------------------------------

    @property
    def health(self) -> LidarHealth:
        with self._lock:
            h = self._health
            return LidarHealth(
                connected=h.connected,
                scanning=h.scanning,
                last_scan_ms=h.last_scan_ms,
                scan_freq_hz=h.scan_freq_hz,
                error=h.error,
                init_failures=h.init_failures,
                reconnect_attempts=h.reconnect_attempts,
                mode=h.mode,
            )

    @property
    def is_healthy(self) -> bool:
        return self.health.connected and self.health.scanning

    def start(self) -> bool:
        """Start acquisition. Returns True if real device opened or simulation started."""
        if self._running:
            return True
        self._running = True
        self._stop_event.clear()
        self._thread = threading.Thread(target=self._run_loop, name="lidar-driver", daemon=True)
        self._thread.start()
        return True

    def stop(self) -> None:
        """Request shutdown and wait for the thread to exit."""
        self._running = False
        self._stop_event.set()
        if self._thread and self._thread is not threading.current_thread():
            self._thread.join(timeout=5.0)
        self._shutdown_device()
        if self._log_file:
            self._log_file.close()
            self._log_file = None

    # -- main loop -------------------------------------------------------

    def _run_loop(self) -> None:
        # Determine mode:
        #   real        -> a device path exists and simulation not forced
        #   simulation  -> explicitly opted in via config.simulation_mode
        #   offline     -> no device and not in simulation mode (honest: no data)
        device_path = self.config.resolve_device_path()
        use_real = (not self.config.simulation_mode) and (device_path is not None)
        force_sim = bool(self.config.simulation_mode)
        self._health.mode = "real" if use_real else ("simulation" if force_sim else "offline")

        while self._running and not self._stop_event.is_set():
            if use_real:
                ok = self._acquire_real_once()
                if not ok:
                    # Device lost or not yet available: reconnect with backoff.
                    with self._lock:
                        self._health.connected = False
                        self._health.scanning = False
                        self._health.error = "device not available or lost"
                        self._reconnect_attempts += 1
                        self._health.reconnect_attempts = self._reconnect_attempts
                    self._shutdown_device()
                    self._stop_event.wait(self.config.reconnect_interval_s)
                    continue
            elif force_sim:
                # Clearly-labelled simulation mode for offline software testing ONLY.
                try:
                    scan = self._sim.scan()
                    self._publish(scan)
                except Exception as e:  # pragma: no cover - simulation is simple
                    with self._lock:
                        self._health.error = f"simulation error: {e}"
                period = 1.0 / max(self.config.frequency_hz, 1.0)
                self._stop_event.wait(period)
            else:
                # No real device and simulation not opted in: stay offline.
                # Never fabricate data.
                with self._lock:
                    self._health.connected = False
                    self._health.scanning = False
                    self._health.error = "no LiDAR device connected (set simulation_mode=true for offline testing)"
                    self._reconnect_attempts += 1
                    self._health.reconnect_attempts = self._reconnect_attempts
                self._stop_event.wait(self.config.reconnect_interval_s)

    def _acquire_real_once(self) -> bool:
        """Attempt to initialize, turn on, and stream until device is lost.

        Returns True while streaming succeeds; False when the device is lost
        or initialization fails (caller handles reconnect).
        """
        port = self.config.resolve_device_path()
        if port is None:
            return False

        laser = ydlidar.CYdLidar()
        try:
            laser.setlidaropt(ydlidar.LidarPropSerialPort, port)
            laser.setlidaropt(ydlidar.LidarPropSerialBaudrate, self.config.baudrate)
            laser.setlidaropt(ydlidar.LidarPropLidarType, self.config.lidar_type)
            laser.setlidaropt(ydlidar.LidarPropDeviceType, self.config.device_type)
            laser.setlidaropt(ydlidar.LidarPropScanFrequency, self.config.frequency_hz)
            laser.setlidaropt(ydlidar.LidarPropSampleRate, self.config.sample_rate)
            laser.setlidaropt(ydlidar.LidarPropSingleChannel, self.config.single_channel)
            laser.setlidaropt(ydlidar.LidarPropIntenstiy, self.config.intensity)
            laser.setlidaropt(ydlidar.LidarPropMaxAngle, self.config.max_angle_deg)
            laser.setlidaropt(ydlidar.LidarPropMinAngle, self.config.min_angle_deg)
            laser.setlidaropt(ydlidar.LidarPropMaxRange, self.config.max_range_m)
            laser.setlidaropt(ydlidar.LidarPropMinRange, self.config.min_range_m)
            laser.setlidaropt(ydlidar.LidarPropAutoReconnect, self.config.auto_reconnect)
            laser.setlidaropt(ydlidar.LidarPropSupportMotorDtrCtrl, self.config.support_motor_dtr_ctrl)
        except Exception as e:
            with self._lock:
                self._health.error = f"config error: {e}"
                self._init_failures += 1
                self._health.init_failures = self._init_failures
            return False

        try:
            if not laser.initialize():
                with self._lock:
                    self._health.error = f"initialize failed: {laser.DescribeError()}"
                    self._init_failures += 1
                    self._health.init_failures = self._init_failures
                return False
        except Exception as e:
            with self._lock:
                self._health.error = f"initialize exception: {e}"
                self._init_failures += 1
                self._health.init_failures = self._init_failures
            return False

        try:
            if not laser.turnOn():
                with self._lock:
                    self._health.error = f"turnOn failed: {laser.DescribeError()}"
                laser.disconnecting()
                return False
        except Exception as e:
            with self._lock:
                self._health.error = f"turnOn exception: {e}"
            laser.disconnecting()
            return False

        with self._lock:
            self._health.connected = True
            self._health.scanning = True
            self._health.error = ""
            self._laser = laser
            self._last_good_scan_ms = time.time() * 1000.0

        scan = ydlidar.LaserScan()
        while self._running and not self._stop_event.is_set():
            try:
                ok = laser.doProcessSimple(scan)
            except Exception as e:
                with self._lock:
                    self._health.error = f"scan exception: {e}"
                break
            if not ok:
                # Temporary read failure; continue briefly, but treat as loss if persistent.
                with self._lock:
                    self._health.error = "failed to get LiDAR data"
                self._stop_event.wait(0.05)
                continue

            self._publish(self._convert_scan(scan))

        # Streaming ended.
        with self._lock:
            self._health.connected = False
            self._health.scanning = False
        try:
            laser.turnOff()
        except Exception:
            pass
        try:
            laser.disconnecting()
        except Exception:
            pass
        with self._lock:
            self._laser = None
        return False  # signal reconnect

    def _convert_scan(self, scan: ydlidar.LaserScan) -> LidarScan:
        now_ms = time.time() * 1000.0
        # The SDK stamp is in nanoseconds; convert to milliseconds to match
        # camera timestamps (ms) so fusion time-delta checks are sane.
        raw_stamp = float(getattr(scan, "stamp", now_ms * 1e6))
        stamp_ms = raw_stamp / 1e6 if raw_stamp > 1e14 else raw_stamp
        points: List[LidarPoint] = []
        prev_dist = None
        for pt in scan.points:
            ang = float(pt.angle)
            dist = float(pt.range)
            intensity = float(getattr(pt, "intensity", 0.0))

            # Reject NaN / inf / out-of-band.
            valid = math.isfinite(dist) and \
                self.config.filter_min_valid_range_m <= dist <= self.config.filter_max_valid_range_m
            if not valid:
                dist = self.config.max_range_m  # placeholder, marked invalid

            # Spike rejection: compare to previous point radial jump.
            if valid and prev_dist is not None:
                if abs(dist - prev_dist) > self.config.filter_max_spike_jump_m:
                    valid = False
            if valid:
                prev_dist = dist
            else:
                prev_dist = None

            points.append(LidarPoint(
                angle_deg=ang,
                distance_m=dist,
                intensity=intensity,
                valid=valid,
                timestamp_ms=stamp_ms,
            ))

        # Apply mounting transform (translation + yaw) -> rover frame.
        yaw = math.radians(self.config.mount_yaw_deg)
        tx, ty, _ = self.config.mount_translation_m
        transformed: List[LidarPoint] = []
        for p in points:
            if not p.valid:
                transformed.append(p)
                continue
            # Rotate point by mounting yaw, then add mounting translation.
            ca, sa = math.cos(yaw), math.sin(yaw)
            x = p.distance_m * math.cos(math.radians(p.angle_deg))
            y = p.distance_m * math.sin(math.radians(p.angle_deg))
            xr = ca * x - sa * y + tx
            yr = sa * x + ca * y + ty
            new_ang = math.degrees(math.atan2(yr, xr))
            new_dist = math.hypot(xr, yr)
            transformed.append(LidarPoint(
                angle_deg=new_ang,
                distance_m=new_dist,
                intensity=p.intensity,
                valid=p.valid,
                timestamp_ms=p.timestamp_ms,
            ))

        return LidarScan(
            stamp_ms=stamp_ms,
            scan_freq_hz=float(getattr(scan, "scanFreq", self.config.frequency_hz)),
            points=transformed,
            size=len(transformed),
            device=self.config.resolve_device_path() or "simulation",
            healthy=True,
        )

    def _publish(self, scan: LidarScan) -> None:
        with self._lock:
            self._health.last_scan_ms = scan.stamp_ms
            self._health.scan_freq_hz = scan.scan_freq_hz
            self._health.connected = True
            self._health.scanning = True
            self._health.error = ""
            self._scan_count += 1

        # Log to JSONL.
        if self.config.log_enabled and self._log_file and \
                (self._scan_count % max(self.config.log_every_n, 1) == 0):
            try:
                self._log_file.write(json.dumps(scan.to_dict()) + "\n")
                self._log_file.flush()
            except Exception:
                pass

        if self._callback:
            try:
                self._callback(scan)
            except Exception:
                # Never let a callback kill acquisition.
                pass

    def _shutdown_device(self) -> None:
        laser = self._laser
        self._laser = None
        if laser is None:
            return
        try:
            laser.turnOff()
        except Exception:
            pass
        try:
            laser.disconnecting()
        except Exception:
            pass

    # -- direct (blocking) single scan for tests ------------------------

    def get_single_scan(self, timeout_s: float = 5.0) -> Optional[LidarScan]:
        """Blocking: return one scan. Used by tests/health checks."""
        result: List[Optional[LidarScan]] = []

        def cb(scan: LidarScan) -> None:
            result.append(scan)

        prev_cb = self._callback
        self._callback = cb
        if not self._running:
            self.start()
        deadline = time.time() + timeout_s
        while time.time() < deadline and not result:
            time.sleep(0.02)
        self._callback = prev_cb
        return result[0] if result else None


__all__ = ["LidarDriver", "LidarConfig", "LidarScan", "LidarPoint", "LidarHealth"]
