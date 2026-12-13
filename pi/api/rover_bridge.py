"""Pi -> ESP32 HTTP bridge for DRISHTI's current bench firmware.

STOP and DISARM remain available regardless of the motion-enable state. The
bench-control route is an explicit operator acknowledgement, is available only
when the ESP32 identifies itself as bench firmware, and is PWM-limited by the
Pi bridge. It is not a floor-driving or hardware-safety certification.
"""
from __future__ import annotations

import json
import os
import threading
import time
from pathlib import Path
from typing import Any
from urllib.error import HTTPError, URLError
from urllib.parse import urlsplit
from urllib.request import Request, urlopen

from fastapi import APIRouter, HTTPException, Request as FastAPIRequest

_DEFAULT_ESP32_URL = "http://10.247.240.238"
_RUNTIME_BASE_URL: str | None = None
_RUNTIME_BENCH_ENABLED = False
_LAST_STATUS: dict[str, Any] | None = None
_LAST_STATUS_AT = 0.0
_STATE_LOCK = threading.RLock()
BENCH_PWM_LIMIT = 45
PRODUCTION_PWM_LIMIT = 90


def _truthy(value: str | None) -> bool:
    return str(value or "").strip().lower() in {"1", "true", "yes", "on"}


def _validate_base_url(value: str) -> str:
    value = value.strip().rstrip("/")
    parsed = urlsplit(value)
    if parsed.scheme not in {"http", "https"} or not parsed.netloc:
        raise HTTPException(status_code=422, detail="ESP32 URL must start with http:// or https://")
    if parsed.path not in {"", "/"} or parsed.query or parsed.fragment or parsed.username or parsed.password:
        raise HTTPException(status_code=422, detail="ESP32 URL must contain only scheme and host; no path or credentials")
    return value


def _base_url() -> str:
    with _STATE_LOCK:
        runtime = _RUNTIME_BASE_URL
    value = runtime or os.getenv("DRISHTI_ESP32_URL", _DEFAULT_ESP32_URL)
    return _validate_base_url(value)


def _motion_enabled() -> bool:
    with _STATE_LOCK:
        bench_enabled = _RUNTIME_BENCH_ENABLED
    return _truthy(os.getenv("DRISHTI_ROVER_MOTION_ENABLED", "0")) or bench_enabled


def _bench_enabled() -> bool:
    with _STATE_LOCK:
        return _RUNTIME_BENCH_ENABLED


def _timeout_s() -> float:
    try:
        return max(0.15, min(2.0, float(os.getenv("DRISHTI_ESP32_TIMEOUT_S", "0.45"))))
    except (TypeError, ValueError):
        return 0.45


def _read_payload(data: bytes) -> Any:
    text = data.decode("utf-8", errors="replace")
    try:
        return json.loads(text)
    except json.JSONDecodeError:
        return {"raw": text[:2000]}


def _esp_get(path: str) -> tuple[int, Any]:
    url = _base_url() + path
    req = Request(url, headers={"Accept": "application/json", "Cache-Control": "no-cache"}, method="GET")
    try:
        with urlopen(req, timeout=_timeout_s()) as response:
            return int(response.status), _read_payload(response.read(65536))
    except HTTPError as exc:
        return int(exc.code), _read_payload(exc.read(65536))
    except (URLError, TimeoutError, OSError) as exc:
        reason = getattr(exc, "reason", exc)
        raise HTTPException(status_code=502, detail=f"ESP32 is unreachable: {reason}") from exc


def _proxy_control(path: str) -> Any:
    status, payload = _esp_get(path)
    if status < 200 or status >= 300:
        detail = payload.get("error") if isinstance(payload, dict) else payload
        raise HTTPException(status_code=status, detail=detail or payload)
    return payload


def _remember_status(payload: dict[str, Any] | None) -> None:
    global _LAST_STATUS, _LAST_STATUS_AT
    with _STATE_LOCK:
        _LAST_STATUS = payload if isinstance(payload, dict) else None
        _LAST_STATUS_AT = time.monotonic()


def _cached_status(max_age_s: float = 2.5) -> dict[str, Any] | None:
    with _STATE_LOCK:
        if _LAST_STATUS is None or time.monotonic() - _LAST_STATUS_AT > max_age_s:
            return None
        return dict(_LAST_STATUS)


def get_esp32_status() -> dict[str, Any] | None:
    try:
        status, payload = _esp_get("/api/status")
        if 200 <= status < 300 and isinstance(payload, dict):
            _remember_status(payload)
            return payload
    except HTTPException:
        _remember_status(None)
    return None


def build_rover_router() -> APIRouter:
    router = APIRouter(tags=["rover-bridge"])

    @router.get("/api/v1/rover/status")
    def rover_status():
        try:
            status, payload = _esp_get("/api/status")
            if status < 200 or status >= 300 or not isinstance(payload, dict):
                _remember_status(None)
                return {
                    "connected": False,
                    "motion_enabled": _motion_enabled(),
                    "control_mode": "bench" if _bench_enabled() else "locked",
                    "bench_control_enabled": _bench_enabled(),
                    "bench_pwm_limit": BENCH_PWM_LIMIT,
                    "esp32_url": _base_url(),
                    "observed_at_s": time.time(),
                    "error": f"ESP32 returned HTTP {status}",
                    "esp32": payload,
                }
            _remember_status(payload)
            return {
                "connected": True,
                "motion_enabled": _motion_enabled(),
                "control_mode": "bench" if _bench_enabled() else ("enabled" if _motion_enabled() else "locked"),
                "bench_control_enabled": _bench_enabled(),
                "bench_pwm_limit": BENCH_PWM_LIMIT,
                "esp32_url": _base_url(),
                "observed_at_s": time.time(),
                "esp32": payload,
            }
        except HTTPException as exc:
            _remember_status(None)
            return {
                "connected": False,
                "motion_enabled": _motion_enabled(),
                "control_mode": "bench" if _bench_enabled() else "locked",
                "bench_control_enabled": _bench_enabled(),
                "bench_pwm_limit": BENCH_PWM_LIMIT,
                "esp32_url": os.getenv("DRISHTI_ESP32_URL", _DEFAULT_ESP32_URL),
                "observed_at_s": time.time(),
                "error": str(exc.detail),
                "esp32": None,
            }

    @router.post("/api/v1/rover/config")
    async def rover_config(request: FastAPIRequest):
        global _RUNTIME_BASE_URL
        try:
            body = await request.json()
        except Exception as exc:
            raise HTTPException(status_code=400, detail="JSON body required") from exc
        value = _validate_base_url(str(body.get("esp32_url", "")))
        with _STATE_LOCK:
            _RUNTIME_BASE_URL = value
        # Verify reachability before returning success.
        status, payload = _esp_get("/api/status")
        if status < 200 or status >= 300 or not isinstance(payload, dict):
            raise HTTPException(status_code=502, detail=f"ESP32 endpoint returned HTTP {status}")
        _remember_status(payload)
        return {"status": "connected", "esp32_url": value, "esp32": payload}

    @router.post("/api/v1/rover/bench-mode")
    async def rover_bench_mode(request: FastAPIRequest):
        """Explicitly enable/disable low-PWM, wheels-raised bench control."""
        global _RUNTIME_BENCH_ENABLED
        try:
            body = await request.json()
        except Exception as exc:
            raise HTTPException(status_code=400, detail="JSON body required") from exc
        enable = bool(body.get("enable", False))
        if not enable:
            # Stop/disarm before dropping the Pi-side permission.
            stop_result = _proxy_control("/api/stop")
            try:
                disarm_result = _proxy_control("/api/disarm")
            except HTTPException:
                disarm_result = {"status": "not-confirmed"}
            with _STATE_LOCK:
                _RUNTIME_BENCH_ENABLED = False
            return {"status": "disabled", "stop": stop_result, "disarm": disarm_result}

        if body.get("wheels_raised") is not True:
            raise HTTPException(status_code=422, detail="Confirm wheels_raised=true for bench-only operation")
        esp = get_esp32_status()
        if not esp:
            raise HTTPException(status_code=502, detail="ESP32 is unreachable; bench control was not enabled")
        if esp.get("bench_mode") is not True:
            raise HTTPException(status_code=423, detail="Connected ESP32 does not identify as bench-mode firmware")
        if esp.get("motor_outputs_enabled") is not True:
            raise HTTPException(status_code=423, detail="ESP32 motor outputs are disabled in firmware")
        if esp.get("wifi_connected") is not True or not (esp.get("imu") or {}).get("ok"):
            raise HTTPException(status_code=423, detail="ESP32 Wi-Fi and live IMU must both be ready")
        if esp.get("armed") is True or int(esp.get("left_pwm", 0) or 0) != 0 or int(esp.get("right_pwm", 0) or 0) != 0:
            raise HTTPException(status_code=423, detail="Disarm and stop the ESP32 before enabling bench mode")
        with _STATE_LOCK:
            _RUNTIME_BENCH_ENABLED = True
        return {
            "status": "bench-enabled",
            "control_mode": "wheels-raised bench only",
            "max_pwm": BENCH_PWM_LIMIT,
            "esp32_firmware": esp.get("firmware"),
            "note": "Low-PWM wheels-raised bench operation only. Not enabled for floor driving.",
        }

    @router.post("/api/v1/rover/stop")
    def rover_stop():
        return _proxy_control("/api/stop")

    @router.post("/api/v1/rover/disarm")
    def rover_disarm():
        return _proxy_control("/api/disarm")

    @router.post("/api/v1/rover/reset")
    def rover_reset():
        return _proxy_control("/api/reset")

    @router.post("/api/v1/rover/arm")
    def rover_arm():
        if not _motion_enabled():
            raise HTTPException(status_code=423, detail="Enable wheels-raised bench control first")
        esp = get_esp32_status()
        if not esp or esp.get("wifi_connected") is not True or not (esp.get("imu") or {}).get("ok"):
            raise HTTPException(status_code=423, detail="ESP32 must be connected with live IMU telemetry before ARM")
        if _bench_enabled() and esp.get("bench_mode") is not True:
            raise HTTPException(status_code=423, detail="Bench control requires bench-mode ESP32 firmware")
        return _proxy_control("/api/arm")

    @router.post("/api/v1/rover/drive")
    async def rover_drive(request: FastAPIRequest):
        if not _motion_enabled():
            raise HTTPException(status_code=423, detail="Enable wheels-raised bench control first")
        try:
            body = await request.json()
        except Exception as exc:
            raise HTTPException(status_code=400, detail="Request body must be JSON with integer left and right PWM") from exc
        if not isinstance(body, dict):
            raise HTTPException(status_code=400, detail="Request body must be a JSON object")
        limit = BENCH_PWM_LIMIT if _bench_enabled() else PRODUCTION_PWM_LIMIT
        values: dict[str, int] = {}
        for key in ("left", "right"):
            value = body.get(key)
            if isinstance(value, bool) or not isinstance(value, int):
                raise HTTPException(status_code=422, detail=f"{key} must be an integer from -{limit} to {limit}")
            if value < -limit or value > limit:
                raise HTTPException(status_code=422, detail=f"{key} must be between -{limit} and {limit}")
            values[key] = value
        if _bench_enabled():
            cached = _cached_status()
            if (not cached or cached.get("bench_mode") is not True or cached.get("wifi_connected") is not True
                    or not (cached.get("imu") or {}).get("ok") or cached.get("armed") is not True):
                raise HTTPException(status_code=423, detail="Fresh ESP32 bench status, live IMU and ARM state are required")
        try:
            return _proxy_control(f"/api/drive?left={values['left']}&right={values['right']}")
        except HTTPException as exc:
            if exc.status_code == 502:
                try:
                    _esp_get("/api/stop")
                except HTTPException:
                    pass
            raise

    return router
