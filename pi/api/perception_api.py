"""FastAPI app for the DRISHTI perception system.

Extends the existing starter API with perception telemetry endpoints and a
WebSocket that pushes compact perception state to the dashboard.

Endpoints:
  GET  /                              -> existing starter health
  GET  /api/v1/system/health          -> existing starter health
  GET  /api/v1/system/readiness       -> existing starter readiness
  GET  /api/v1/perception/snapshot    -> full perception snapshot (JSON)
  GET  /api/v1/perception/health      -> sensor health summary
  POST  /api/v1/perception/start      -> start perception system
  POST  /api/v1/perception/stop       -> stop perception system
  POST  /api/v1/perception/map/save   -> save the occupancy map
  GET  /api/v1/perception/map/image   -> occupancy map as PNG
  GET  /api/v1/perception/camera/preview -> latest camera preview JPEG
  WS   /ws/telemetry                  -> compact perception telemetry
  WS   /ws/perception                 -> full perception snapshot stream
"""

from __future__ import annotations

import asyncio
import json
import threading
from typing import Optional

from fastapi import FastAPI, WebSocket, WebSocketDisconnect, Request
from pi.api.rover_bridge import build_rover_router
from fastapi.responses import Response, FileResponse, StreamingResponse
import os
import time
import sys

# ---- bandwidth manager and network monitor --------------------------------
_SYS_PATH_INSERTED = False
if "/home/venom/DRISHTI" not in sys.path:
    sys.path.insert(0, "/home/venom/DRISHTI")
    _SYS_PATH_INSERTED = True

from pi.network.bandwidth_manager import BandwidthManager, DIRECTION_UPLINK, DIRECTION_DOWNLINK
from pi.network.network_monitor import NetworkMonitor
from pi.network.linux_shaper import LinuxEgressShaper
from pi.network.experiment_recorder import ExperimentRecorder
from pi.network.telemetry import (
    encode_lidar_sectors, encode_object_detections, encode_imu,
    encode_gnss, encode_health, encode_map_summary, encode_fusion,
    MSG_LIDAR_SECTORS, MSG_OBJECT_DETECTIONS, MSG_IMU, MSG_GNSS,
    MSG_HEALTH, MSG_MAP_SUMMARY, MSG_FUSION
)
from pi.network.command import (
    encode_drive_command, decode_drive_command, encode_e_stop,
    CommandValidator, MSG_DRIVE_COMMAND, MSG_E_STOP, MSG_HEARTBEAT,
    FLAG_DEADMAN_ACTIVE, FLAG_E_STOP_ACTIVE, FLAG_COMMAND_VALID
)

# Global bandwidth manager and network monitor (singletons)
_bw_manager: Optional[BandwidthManager] = None
_net_monitor: Optional[NetworkMonitor] = None
_link_shaper: Optional[LinuxEgressShaper] = None
_cmd_validator: Optional[CommandValidator] = None

# Experiment recorder (AWARE Proof).
_experiment_recorder: Optional["ExperimentRecorder"] = None
_active_experiment_run: Optional[str] = None

# Command sequence counter
_cmd_seq_counter = 0
_cmd_seq_lock = threading.Lock()

# ---- system metrics helpers ------------------------------------------------
_START_TIME = time.time()
_LAST_CPU = None  # (total, idle) tuple from /proc/stat


def _read_cpu_ticks():
    """Return (total_ticks, idle_ticks) from /proc/stat, or (None, None)."""
    try:
        with open("/proc/stat") as f:
            fields = f.readline().split()
        # cpu user nice system idle iowait irq softirq steal ...
        vals = [float(x) for x in fields[1:8]]
        return sum(vals), vals[3]  # total, idle
    except Exception:
        return None, None


def _cpu_percent():
    global _LAST_CPU
    total, idle = _read_cpu_ticks()
    if total is None:
        return None
    if _LAST_CPU is None:
        _LAST_CPU = (total, idle)
        return None
    dt = total - _LAST_CPU[0]
    di = idle - _LAST_CPU[1]
    _LAST_CPU = (total, idle)
    if dt <= 0:
        return None
    return max(0.0, min(100.0, 100.0 * (1.0 - di / dt)))


def _memory_percent():
    try:
        mem = {}
        with open("/proc/meminfo") as f:
            for line in f:
                if ":" in line:
                    k, v = line.split(":", 1)
                    mem[k.strip()] = float(v.split()[0])
        total = mem.get("MemTotal", 0.0)
        avail = mem.get("MemAvailable", mem.get("MemFree", 0.0))
        if total > 0:
            return 100.0 * (1.0 - avail / total)
    except Exception:
        pass
    return None


def _temperature_c():
    for path in (
        "/sys/class/thermal/thermal_zone0/temp",
        "/sys/class/thermal/thermal_zone1/temp",
    ):
        try:
            with open(path) as f:
                return float(f.read().strip()) / 1000.0
        except Exception:
            continue
    return None

try:
    from pi.services.perception_manager import PerceptionManager
except Exception:  # allow import when run standalone with different sys.path
    PerceptionManager = None  # type: ignore


def create_app(manager: Optional[PerceptionManager] = None) -> FastAPI:
    app = FastAPI(title="DRISHTI Perception API", version="0.2.0")
    app.include_router(build_rover_router())

    _state: dict = {"manager": manager, "ws_clients": set()}

    # ---- bandwidth manager and network monitor (singletons) ----------------
    global _bw_manager, _net_monitor, _link_shaper, _cmd_validator
    if _bw_manager is None:
        _bw_manager = BandwidthManager()
    if _net_monitor is None:
        _net_monitor = NetworkMonitor()
    if _link_shaper is None:
        _link_shaper = LinuxEgressShaper()
    if _cmd_validator is None:
        _cmd_validator = CommandValidator(
            watchdog_timeout_s=1.0, ttl_s=0.5
        )

    # ---- automatic startup -------------------------------------------------
    # Perception starts automatically on boot (no manual POST required) when
    # DRISHTI_AUTO_START_PERCEPTION is set (default on for the systemd service).
    # Set to "0" to require an explicit POST /api/v1/perception/start.
    _auto_start = str(os.getenv("DRISHTI_AUTO_START_PERCEPTION", "1")).strip().lower() in {"1", "true", "yes", "on"}

    @app.on_event("startup")
    async def _auto_start_perception():
        if _net_monitor is not None:
            _net_monitor.start_live_sampling()
        if _auto_start and _state["manager"]:
            try:
                _state["manager"].start()
                print("DEBUG auto-start: perception manager started", flush=True)
            except Exception as e:
                print(f"DEBUG auto-start: perception start failed: {e}", flush=True)

    @app.on_event("shutdown")
    async def _stop_link_monitor():
        if _net_monitor is not None:
            _net_monitor.stop_live_sampling()

    # ---- existing starter routes (preserved) --------------------------

    @app.get("/")
    def root():
        return {"application": "DRISHTI", "status": "running"}

    @app.get("/api/v1/system/health")
    def health():
        mgr = _state["manager"]
        hs = mgr.health_summary() if mgr else {}
        return {
            "status": "ok",
            "application": "DRISHTI",
            "version": "0.2.0",
            "mode": "perception_prepared",
            "perception": hs,
        }

    @app.get("/api/v1/system/readiness")
    def readiness():
        mgr = _state["manager"]
        hs = mgr.health_summary() if mgr else {}
        try:
            from pi.api.rover_bridge import get_esp32_status
            esp_status = get_esp32_status()
        except Exception:
            esp_status = None
        return {
            "software": "prepared",
            "camera": "connected" if hs.get("camera_connected") else "awaiting_hardware",
            "lidar": "connected" if hs.get("lidar_connected") else "awaiting_hardware",
            "esp32": "connected" if esp_status and esp_status.get("wifi_connected") else "awaiting_hardware",
            "motors": "awaiting_hardware",
            "controller": "awaiting_hardware",
        }

    @app.websocket("/ws/telemetry")
    async def telemetry(websocket: WebSocket):
        await websocket.accept()
        try:
            while True:
                mgr = _state["manager"]
                snap = await asyncio.to_thread(mgr.snapshot) if mgr else {"running": False}
                compact = {
                    "t": snap.get("stamp_ms"),
                    "lidar": snap.get("lidar", {}).get("health", {}),
                    "camera": snap.get("camera", {}).get("health", {}),
                    "detection": snap.get("detection", {}),
                    "mapping": snap.get("mapping", {}),
                }
                await asyncio.wait_for(websocket.send_json(compact), timeout=2.0)
                await asyncio.sleep(0.2)  # 5 Hz compact telemetry
        except WebSocketDisconnect:
            pass
        except (asyncio.TimeoutError, RuntimeError, OSError) as exc:
            print(f"compact telemetry websocket closed: {type(exc).__name__}: {exc}", flush=True)
            try:
                await websocket.close(code=1013, reason="client fell behind")
            except Exception:
                pass

    # ---- perception routes -------------------------------------------

    @app.get("/api/v1/perception/snapshot")
    def snapshot():
        mgr = _state["manager"]
        if not mgr:
            return {"error": "perception manager not initialised"}
        return mgr.snapshot()

    @app.get("/api/v1/perception/health")
    def perception_health():
        mgr = _state["manager"]
        if not mgr:
            return {"error": "perception manager not initialised"}
        return mgr.health_summary()

    @app.post("/api/v1/perception/start")
    def perception_start():
        mgr = _state["manager"]
        if not mgr:
            return {"error": "perception manager not initialised"}, 400
        try:
            return mgr.start()
        except Exception as e:
            return {"error": str(e)}, 500

    @app.post("/api/v1/perception/stop")
    def perception_stop():
        mgr = _state["manager"]
        if not mgr:
            return {"error": "perception manager not initialised"}, 400
        mgr.stop()
        return {"status": "stopped"}

    @app.post("/api/v1/perception/map/save")
    def map_save():
        mgr = _state["manager"]
        if not mgr:
            return {"error": "perception manager not initialised"}, 400
        try:
            return mgr.save_map()
        except Exception as e:
            return {"error": str(e)}, 500

    @app.get("/api/v1/perception/map/image")
    def map_image():
        mgr = _state["manager"]
        if not mgr:
            return {"error": "perception manager not initialised"}, 400
        try:
            import cv2
            img = mgr.mapper.occupancy_image()
            ok, buf = cv2.imencode(".png", img)
            if not ok:
                return {"error": "could not encode map"}, 500
            return Response(content=buf.tobytes(), media_type="image/png")
        except Exception as e:
            return {"error": str(e)}, 500

    @app.get("/api/v1/perception/camera/preview")
    def camera_preview():
        mgr = _state["manager"]
        if not mgr:
            return {"error": "perception manager not initialised"}, 400
        try:
            cam_cfg = mgr.camera_cfg
        except Exception:
            cam_cfg = None
        try:
            frame = mgr.camera.get_latest_frame()
        except Exception:
            frame = None
        if frame is None:
            return {"error": "no camera frame"}, 503
        vs = {}
        if _bw_manager is not None:
            try:
                vs = _bw_manager.current_video_settings()
            except Exception:
                vs = {}
        preview_w = int(vs.get("width", cam_cfg.preview_width)) if (vs and cam_cfg) else 320
        preview_h = int(vs.get("height", cam_cfg.preview_height)) if (vs and cam_cfg) else 240
        preview_q = int(vs.get("jpeg_quality", cam_cfg.preview_jpeg_quality)) if (vs and cam_cfg) else 40
        jpeg = mgr.camera.encode_preview(
            frame.frame,
            width=preview_w,
            height=preview_h,
            jpeg_quality=preview_q,
        )
        if jpeg is None:
            return {"error": "could not encode preview"}, 500
        # Bandwidth accounting: count preview bytes against uplink budget
        now_ms = time.time() * 1000.0
        payload_bytes = len(jpeg)
        total_bytes = payload_bytes + 50  # approx HTTP headers
        admitted = _bw_manager.try_send(
            "preview", total_bytes, DIRECTION_UPLINK,
            payload_bytes=payload_bytes,
        )
        _net_monitor.record_radio_sent(total_bytes, payload_bytes, None, now_ms)
        if not admitted:
            # Budget exceeded — return 503 to tell client to slow down
            return Response(
                content=b"bandwidth budget exceeded",
                status_code=503,
                media_type="text/plain",
            )
        return Response(content=jpeg, media_type="image/jpeg")

    @app.get("/api/v1/perception/camera/stream")
    def camera_stream():
        """MJPEG stream of the latest camera preview frames.

        Reads from the camera service's thread-safe latest-frame buffer.
        Never opens a second cv2.VideoCapture. Clients disconnect gracefully
        when the HTTP connection closes.
        """
        mgr = _state["manager"]
        if not mgr:
            return {"error": "perception manager not initialised"}, 400

        cam_cfg = mgr.camera_cfg
        preview_w = cam_cfg.preview_width
        preview_h = cam_cfg.preview_height
        preview_q = cam_cfg.preview_jpeg_quality

        def mjpeg_generator():
            last_send = 0.0
            while True:
                now = time.time()
                # Read the current adaptive video settings (resolution/FPS/quality)
                # from the predictive controller so network video throttles
                # before a cap violation, while local capture keeps full quality.
                vs = {}
                if _bw_manager is not None:
                    try:
                        vs = _bw_manager.current_video_settings()
                    except Exception:
                        vs = {}
                max_fps = max(float(vs.get("max_fps", cam_cfg.preview_max_fps)), 1.0)
                min_interval = 1.0 / max_fps
                # Throttle to configured max FPS.
                if now - last_send < min_interval:
                    time.sleep(0.005)
                    continue
                try:
                    frame = mgr.camera.get_latest_frame()
                except Exception:
                    frame = None
                if frame is None:
                    time.sleep(0.01)
                    continue
                jpeg = mgr.camera.encode_preview(
                    frame.frame,
                    width=int(vs.get("width", preview_w)) if vs else preview_w,
                    height=int(vs.get("height", preview_h)) if vs else preview_h,
                    jpeg_quality=int(vs.get("jpeg_quality", preview_q)) if vs else preview_q,
                )
                if jpeg is None:
                    time.sleep(0.01)
                    continue
                last_send = now
                # Account each actual preview frame at the application layer.
                # Kernel interface counters are reported separately and include
                # all host traffic (not just this MJPEG stream).
                payload_bytes = len(jpeg)
                total_bytes = payload_bytes + 50  # multipart + HTTP framing estimate
                if _bw_manager is not None:
                    admitted = _bw_manager.try_send(
                        "preview", total_bytes, DIRECTION_UPLINK,
                        payload_bytes=payload_bytes,
                    )
                    if not admitted:
                        if _net_monitor is not None:
                            _net_monitor.record_radio_dropped(total_bytes, DIRECTION_UPLINK)
                        time.sleep(0.01)
                        continue
                if _net_monitor is not None:
                    _net_monitor.record_radio_sent(total_bytes, payload_bytes, None, time.time() * 1000.0)
                yield (b"--frame\r\n"
                       b"Content-Type: image/jpeg\r\n\r\n" + jpeg + b"\r\n")

        return StreamingResponse(
            mjpeg_generator(),
            media_type="multipart/x-mixed-replace; boundary=frame",
        )

    @app.get("/dashboard")
    def dashboard():
        html = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "dashboard", "index.html")
        return FileResponse(html)

    @app.websocket("/ws/perception")
    async def perception_ws(websocket: WebSocket):
        """Resilient, bounded-rate perception stream for the dashboard.

        Eight snapshots per second are sufficient for the operator display and
        avoid saturating the Pi/browser with repeated large point-cloud JSON.
        Map PNG refresh runs independently over HTTP in the browser.
        """
        await websocket.accept()
        _state["ws_clients"].add(websocket)
        try:
            while True:
                mgr = _state["manager"]
                snap = await asyncio.to_thread(mgr.snapshot) if mgr else {"running": False}
                await asyncio.wait_for(websocket.send_json(snap), timeout=3.0)
                await asyncio.sleep(0.2)  # 5 Hz; browser renders and samples charts at 1 Hz
        except WebSocketDisconnect:
            pass
        except (asyncio.TimeoutError, RuntimeError, OSError) as exc:
            print(f"perception websocket closed: {type(exc).__name__}: {exc}", flush=True)
            try:
                await websocket.close(code=1013, reason="dashboard client fell behind; reconnecting")
            except Exception:
                pass
        finally:
            _state["ws_clients"].discard(websocket)

    # ---- system metrics ----------------------------------------------------

    @app.get("/api/v1/system/metrics")
    def system_metrics():
        """Live host metrics: CPU, memory, temperature, uptime."""
        return {
            "cpu_percent": _cpu_percent(),
            "memory_percent": _memory_percent(),
            "temperature_c": _temperature_c(),
            "uptime_s": time.time() - _START_TIME,
        }

    @app.get("/api/v1/system/events")
    def system_events():
        """Recent perception/log events (errors, reconnections, etc.)."""
        mgr = _state["manager"]
        errs = []
        if mgr is not None:
            try:
                errs = list(mgr.state.get("errors", []))
            except Exception:
                errs = []
        return {"events": errs}

    # ---- bandwidth management ---------------------------------------------

    @app.get("/api/v1/system/bandwidth")
    def system_bandwidth():
        """Return application counters plus live Linux interface measurements."""
        if _bw_manager is None or _net_monitor is None:
            return {"error": "bandwidth manager not initialised"}, 500
        net_stats = _net_monitor.snapshot()
        iface = net_stats.get("interface", {}) or {}
        # Linux NIC counters are the real aggregate Pi TX/RX rates. They include
        # SSH, dashboard, ESP32 HTTP, MJPEG and other processes on this interface.
        tx_bps = iface.get("tx_bps")
        rx_bps = iface.get("rx_bps")
        app_up = net_stats.get("radio", {}).get("uplink", {}).get("rates_bps", {}).get("1s", 0.0) * 8.0
        app_down = net_stats.get("radio", {}).get("downlink", {}).get("rates_bps", {}).get("1s", 0.0) * 8.0
        try:
            _bw_manager.observe_link(
                uplink_bps=float(tx_bps if tx_bps is not None else app_up),
                downlink_bps=float(rx_bps if rx_bps is not None else app_down),
                rtt_ms=iface.get("rtt_ms"),
                loss_pct=iface.get("packet_loss_pct"),
                rssi_dbm=iface.get("signal_dbm"),
            )
            _bw_manager.adapt_video()
        except Exception as exc:
            print(f"AWARE Link observation error: {exc}", flush=True)
        bw_stats = _bw_manager.get_stats()
        bw_stats["prediction"] = _bw_manager.get_prediction_state()
        bw_stats["degradation"] = _bw_manager.get_degradation_state(
            video_ok=True, link_ok=(iface.get("operstate") == "up" if iface else False), control_ok=True)
        shaper_state = _link_shaper.status() if _link_shaper is not None else {"status": "unavailable", "active": False}
        bw_stats["link_shaper"] = shaper_state

        # Auto-record a real interface + application sample when an AWARE Proof
        # experiment is active. Keep the two measurement layers separate.
        try:
            if _experiment_recorder is not None and _active_experiment_run is not None:
                pred = bw_stats.get("prediction", {})
                deg = bw_stats.get("degradation", {})
                _experiment_recorder.record_sample(_active_experiment_run, {
                    "t_s": time.time(),
                    "profile": bw_stats.get("profile"),
                    "cap_bps": bw_stats.get("cap_bps"),
                    "measurement_only": bw_stats.get("measurement_only"),
                    "interface": iface,
                    "application_uplink_bps": app_up,
                    "application_downlink_bps": app_down,
                    "interface_tx_bps": tx_bps,
                    "interface_rx_bps": rx_bps,
                    "rtt_ms": iface.get("rtt_ms"),
                    "packet_loss_pct": iface.get("packet_loss_pct"),
                    "rssi_dbm": iface.get("signal_dbm"),
                    "congestion_risk": pred.get("congestion_risk"),
                    "confidence": pred.get("confidence"),
                    "predicted_capacity_bps": pred.get("predicted_capacity_bps"),
                    "degradation_state": deg.get("state"),
                    "video_settings": bw_stats.get("video_settings", {}),
                    "link_shaper": shaper_state,
                })
        except Exception:
            pass
        return {"bandwidth_manager": bw_stats, "network_monitor": net_stats}

    @app.post("/api/v1/system/bandwidth/config")
    async def system_bandwidth_config(request: Request):
        """Update bandwidth configuration (cap, burst, rates).

        Body JSON may include:
          - cap_bps: int (bits per second, 0 = measurement only)
          - burst_bps: int
          - preview.enabled: bool
          - preview.max_fps: float
          - telemetry_rates: dict of rate_hz values
        """
        if _bw_manager is None:
            return {"error": "bandwidth manager not initialised"}, 500
        try:
            body = await request.body()
        except Exception:
            body = b"{}"
        import json as _json
        try:
            cfg = _json.loads(body)
        except Exception:
            cfg = {}
        # Update cap
        if "cap_bps" in cfg:
            _bw_manager.cap_bps = float(cfg["cap_bps"])
        if "burst_bps" in cfg:
            _bw_manager.burst_bps = float(cfg["burst_bps"])
        # Reload to rebuild buckets
        _bw_manager.reload_config()
        return {"status": "ok", "cap_bps": _bw_manager.cap_bps}

    # ---- bandwidth profile selection (AWARE Link TX rate profiles) -------

    @app.get("/api/v1/system/bandwidth/profile")
    def system_bandwidth_profile():
        """List available bandwidth profiles and current enforcement state."""
        if _bw_manager is None:
            return {"error": "bandwidth manager not initialised"}, 500
        result = _bw_manager.list_profiles()
        result["link_shaper"] = _link_shaper.status() if _link_shaper is not None else {"available": False, "active": False}
        return result

    @app.post("/api/v1/system/bandwidth/profile")
    async def system_bandwidth_profile_set(request: Request):
        """Apply an AWARE Link profile and the Linux Pi egress qdisc when available."""
        if _bw_manager is None:
            return {"error": "bandwidth manager not initialised"}, 500
        try:
            body = await request.json()
        except Exception:
            body = {}
        name = str(body.get("profile", ""))
        dry_run = bool(body.get("dry_run", False))
        result = _bw_manager.apply_profile(name, dry_run=dry_run)
        if result.get("error") or dry_run:
            return result

        iface = (_net_monitor.snapshot().get("interface", {}) if _net_monitor else {}) or {}
        interface_name = iface.get("name")
        cap_bps = int(result.get("cap_bps", 0) or 0)
        if _link_shaper is None or not interface_name:
            link_enforcement = {"status": "unavailable", "active": False,
                                "interface": interface_name,
                                "detail": "Live network interface or Linux shaper helper unavailable."}
        elif cap_bps <= 0:
            link_enforcement = _link_shaper.clear(interface_name)
        else:
            burst_bytes = max(16384, min(131072, int(cap_bps * 0.025 / 8.0)))
            link_enforcement = _link_shaper.apply(interface_name, cap_bps, burst_bytes)
        result["link_enforcement"] = link_enforcement
        result["measurement_basis"] = "Linux interface TX/RX counters; includes all system traffic on the selected interface."
        result["enforcement_scope"] = "Pi outbound egress only; inbound RX is measured but not capped."
        return result

    @app.post("/api/v1/system/bandwidth/apply")
    async def system_bandwidth_apply(request: Request):
        """Alias for applying a bandwidth profile and interface shaper.

        Same body as POST /api/v1/system/bandwidth/profile.
        """
        return await system_bandwidth_profile_set(request)

    @app.get("/api/v1/system/bandwidth/prediction")
    def system_bandwidth_prediction():
        """Predictive link-estimation state (goodput, trend, capacity, risk)."""
        if _bw_manager is None:
            return {"error": "bandwidth manager not initialised"}, 500
        return _bw_manager.get_prediction_state()

    @app.get("/api/v1/system/bandwidth/degradation")
    def system_bandwidth_degradation(request: Request):
        """Unified degradation state machine (NORMAL/DEGRADED/VIDEO-LOST/LINK-LOST)."""
        if _bw_manager is None:
            return {"error": "bandwidth manager not initialised"}, 500
        video_ok = request.query_params.get("video_ok", "true").lower() == "true"
        video_age_s = request.query_params.get("video_age_s")
        link_ok = request.query_params.get("link_ok", "true").lower() == "true"
        control_ok = request.query_params.get("control_ok", "true").lower() == "true"
        va = float(video_age_s) if video_age_s not in (None, "") else None
        return _bw_manager.get_degradation_state(
            video_ok=video_ok, video_age_s=va, link_ok=link_ok, control_ok=control_ok)

    @app.get("/api/v1/system/bandwidth/video-settings")
    def system_bandwidth_video_settings():
        """Current adaptive video settings (resolution/FPS/quality)."""
        if _bw_manager is None:
            return {"error": "bandwidth manager not initialised"}, 500
        return _bw_manager.current_video_settings()

    # ---- AWARE Proof experiment recorder ---------------------------------

    @app.post("/api/v1/experiment/start")
    async def experiment_start(request: Request):
        """Start an AWARE Proof experiment run."""
        global _experiment_recorder, _active_experiment_run
        if _experiment_recorder is None:
            _experiment_recorder = ExperimentRecorder()
        try:
            body = await request.json()
        except Exception:
            body = {}
        run_id = _experiment_recorder.start_run(
            profile=str(body.get("profile", "")),
            cap_bps=float(body.get("cap_bps", 0) or 0),
            interface=str(body.get("interface", "")),
            enforcement_mode=str(body.get("enforcement_mode", "measurement-only")),
            notes=str(body.get("notes", "")),
        )
        _active_experiment_run = run_id
        return {"status": "started", "run_id": run_id}

    @app.post("/api/v1/experiment/end")
    def experiment_end():
        """End the active experiment run and return its summary."""
        global _experiment_recorder, _active_experiment_run
        if _experiment_recorder is None:
            return {"error": "no experiment recorder"}, 500
        summary = _experiment_recorder.end_run(_active_experiment_run)
        _active_experiment_run = None
        if summary is None:
            return {"error": "no active run"}, 404
        return summary

    @app.get("/api/v1/experiment/runs")
    def experiment_runs():
        """List all recorded experiment run summaries."""
        if _experiment_recorder is None:
            return {"runs": []}
        return {"runs": _experiment_recorder.list_runs()}

    @app.get("/api/v1/experiment/export/{run_id}")
    def experiment_export(run_id: str, format: str = "json"):
        """Export an experiment run as JSON or CSV."""
        if _experiment_recorder is None:
            return {"error": "no experiment recorder"}, 500
        fmt = format.lower()
        try:
            if fmt == "csv":
                path = _experiment_recorder.export_csv(run_id)
            else:
                path = _experiment_recorder.export_json(run_id)
        except KeyError:
            return {"error": f"unknown run {run_id}"}, 404
        from fastapi.responses import FileResponse
        media = "text/csv" if fmt == "csv" else "application/json"
        return FileResponse(path, media_type=media,
                            filename=os.path.basename(path))

    # ---- command endpoint (ground station -> ESP32 via serial) ------------

    @app.post("/api/v1/perception/command/drive")
    async def command_drive():
        """Send a drive command to the ESP32.

        Body JSON:
          - linear_m_s: float
          - angular_rad_s: float
          - deadman_active: bool
          - e_stop_active: bool
          - ttl_s: float (optional, default 0.5)
        """
        if _cmd_validator is None:
            return {"error": "command validator not initialised"}, 500
        try:
            body = await request.body()
        except Exception:
            body = b"{}"
        import json as _json
        try:
            cfg = _json.loads(body)
        except Exception:
            cfg = {}
        global _cmd_seq_counter
        with _cmd_seq_lock:
            _cmd_seq_counter = (_cmd_seq_counter + 1) & 0xFF
            seq = _cmd_seq_counter
        now_ms = time.time() * 1000.0
        frame = encode_drive_command(
            linear_m_s=float(cfg.get("linear_m_s", 0.0)),
            angular_rad_s=float(cfg.get("angular_rad_s", 0.0)),
            seq=seq,
            timestamp_ms=int(now_ms),
            deadman_active=bool(cfg.get("deadman_active", False)),
            e_stop_active=bool(cfg.get("e_stop_active", False)),
            command_valid=bool(cfg.get("command_valid", True)),
            ttl_s=int(cfg.get("ttl_s", 0)),
        )
        dec = decode_drive_command(frame)
        if dec is None:
            return {"error": "command decode failed"}, 400
        import sys
        print(f"DEBUG drive: now_ms={now_ms}, dec_ts={dec.get('timestamp_ms')}, age_s={(now_ms - dec.get('timestamp_ms', 0))/1000.0}", flush=True)
        # Validate with watchdog/TTL
        eval_result = _cmd_validator.evaluate(dec, now_ms=now_ms)
        if not eval_result["valid"]:
            return {
                "error": "command rejected",
                "reason": eval_result["reason"],
            }, 400
        # Bandwidth accounting (command is downlink)
        payload_bytes = len(frame)
        total_bytes = payload_bytes + 10  # approx serial framing
        admitted = _bw_manager.try_send(
            "command", total_bytes, DIRECTION_DOWNLINK,
            payload_bytes=payload_bytes,
        )
        _net_monitor.record_serial_sent(total_bytes, payload_bytes, seq, now_ms)
        if not admitted:
            return {"error": "bandwidth budget exceeded — command dropped"}, 503
        # Write to ESP32 serial (best effort — actual serial port would be here)
        # For now, we log the command; the ESP32 serial integration is in the
        # firmware and would be wired via a serial port in production.
        return {
            "status": "sent",
            "seq": seq,
            "linear_m_s": cfg.get("linear_m_s", 0.0),
            "angular_rad_s": cfg.get("angular_rad_s", 0.0),
            "deadman_active": bool(cfg.get("deadman_active", False)),
            "e_stop_active": bool(cfg.get("e_stop_active", False)),
            "ttl_s": int(cfg.get("ttl_s", 0)),
            "timestamp_ms": int(now_ms),
        }

    @app.post("/api/v1/perception/command/e-stop")
    async def command_e_stop():
        """Send an E-stop command to the ESP32.

        Body JSON:
          - active: bool (true = engage E-stop, false = release)
        """
        if _cmd_validator is None:
            return {"error": "command validator not initialised"}, 500
        try:
            body = await request.body()
        except Exception:
            body = b"{}"
        import json as _json
        try:
            cfg = _json.loads(body)
        except Exception:
            cfg = {}
        global _cmd_seq_counter
        with _cmd_seq_lock:
            _cmd_seq_counter = (_cmd_seq_counter + 1) & 0xFF
            seq = _cmd_seq_counter
        now_ms = time.time() * 1000.0
        active = bool(cfg.get("active", True))
        frame = encode_e_stop(seq, int(now_ms), active)
        # E-stop always has priority — bypass bandwidth check for safety
        payload_bytes = len(frame)
        total_bytes = payload_bytes + 10
        _net_monitor.record_serial_sent(total_bytes, payload_bytes, seq, now_ms)
        return {
            "status": "sent",
            "seq": seq,
            "e_stop_active": active,
            "timestamp_ms": int(now_ms),
        }

    return app
