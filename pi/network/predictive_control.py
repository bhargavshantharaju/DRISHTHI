"""DRISHTI predictive bandwidth estimation and adaptive video control.

Implements the AWARE Link predictive adaptation layer for HW-1 bandwidth-capped
teleoperation. All components are lightweight, deterministic and CPU/MEM friendly
so they can run continuously on the Raspberry Pi 5.

Architecture (three traffic classes, mapped from the existing detailed classes):
  C1 CONTROL AND SAFETY   - E-stop, drive commands, watchdog, safety status.
                            Reserved first. Never suppressed by telemetry/video.
  C2 ESSENTIAL TELEMETRY  - 36-sector LiDAR, rover state, IMU, health, map sum.
                            Reserved after C1.
  C3 VIDEO                - Live webcam video (MJPEG preview), snapshots.
                            Receives the remaining budget and adapts dynamically.

The estimator never treats measured current traffic as maximum link capacity.
It produces a conservative lower-bound estimate of near-term available capacity
and the controller adapts video *before* a cap violation occurs.

Design goals:
  * No deep-learning model (kept modular for a later trained model).
  * No abrupt FPS jumps; downward faster than upward; hysteresis; min dwell.
  * Confidence-aware: low confidence -> conservative reactive control.
  * Every adaptation logged with reason.
  * Safety (C1) and essential telemetry (C2) always preserved.

The official STARFORGE competition cap is unknown; four internal demo profiles
(1 Mbps / 750 kbps / 500 kbps / 250 kbps) are provided for stress testing.
"""

from __future__ import annotations

import collections
import math
import threading
import time
from dataclasses import dataclass, field
from typing import Deque, Dict, List, Optional

# Traffic class priority mapping (C1 highest).
CLASS_C1 = "c1_control_safety"     # safety + command
CLASS_C2 = "c2_essential_telemetry"  # lidar/sectors, imu, health, map
CLASS_C3 = "c3_video"              # preview video, snapshots
CLASS_DEBUG = "debug"              # shed first

# Existing detailed classes -> traffic class mapping.
CLASS_TO_TRAFFIC_CLASS: Dict[str, str] = {
    "safety": CLASS_C1,
    "command": CLASS_C1,
    "obstacle": CLASS_C2,
    "health": CLASS_C2,
    "detection": CLASS_C2,
    "gnss": CLASS_C2,
    "map": CLASS_C2,
    "preview": CLASS_C3,
    "debug": CLASS_DEBUG,
}

# Internal demo bandwidth profiles (bits per second). These are stress-test
# values, NOT official STARFORGE limits. The real competition cap must be
# configured separately (see config/bandwidth.yaml budget.cap_bps).
DEMO_PROFILES: Dict[str, Dict] = {
    "normal": {
        "label": "1 Mbps",
        "cap_bps": 1_000_000,
        "burst_bps": 1_200_000,
        "description": "Local outbound TX target: 1 Mbps.",
    },
    "balanced": {
        "label": "750 kbps",
        "cap_bps": 750_000,
        "burst_bps": 900_000,
        "description": "Local outbound TX target: 750 kbps.",
    },
    "degraded": {
        "label": "500 kbps",
        "cap_bps": 500_000,
        "burst_bps": 600_000,
        "description": "Local outbound TX target: 500 kbps.",
    },
    "emergency": {
        "label": "250 kbps",
        "cap_bps": 250_000,
        "burst_bps": 300_000,
        "description": "Local outbound TX target: 250 kbps.",
    },
}

DEFAULT_PROFILE = "normal"

# Video adaptation ladders (resolution, max FPS, JPEG quality).
# Ordered from highest quality to lowest.
VIDEO_LADDER: List[Dict] = [
    {"name": "high", "width": 640, "height": 480, "max_fps": 10.0, "jpeg_quality": 45},
    {"name": "medium", "width": 480, "height": 360, "max_fps": 7.0, "jpeg_quality": 40},
    {"name": "low", "width": 320, "height": 240, "max_fps": 5.0, "jpeg_quality": 35},
    {"name": "emergency", "width": 320, "height": 240, "max_fps": 2.0, "jpeg_quality": 25},
    {"name": "snapshot", "width": 320, "height": 240, "max_fps": 0.5, "jpeg_quality": 30},
]

# Degradation states.
STATE_NORMAL = "NORMAL"
STATE_DEGRADED = "DEGRADED"
STATE_VIDEO_LOST = "VIDEO-LOST"
STATE_LINK_LOST = "LINK-LOST"


@dataclass
class LinkSample:
    t_ms: float
    uplink_bps: float
    downlink_bps: float
    rtt_ms: Optional[float] = None
    loss_pct: Optional[float] = None
    rssi_dbm: Optional[float] = None
    queue_bytes: Optional[float] = None


class LinkEstimator:
    """Lightweight online link-capacity estimator.

    Rolling-window measurements + EWMA smoothing + short-term throughput trend.
    Congestion risk derived from RTT growth, loss, queue growth and RSSI.
    Outputs a conservative lower-bound estimate of near-term available capacity.

    Never equates measured throughput with maximum available capacity.
    """

    def __init__(self,
                 cap_bps: float = 0.0,
                 window_s: float = 10.0,
                 ewma_alpha: float = 0.3,
                 forecast_horizon_s: float = 2.0,
                 min_samples: int = 3):
        self.cap_bps = float(cap_bps)
        self.window_s = float(window_s)
        self.ewma_alpha = float(ewma_alpha)
        self.forecast_horizon_s = float(forecast_horizon_s)
        self.min_samples = int(min_samples)
        self._lock = threading.RLock()
        self._samples: Deque[LinkSample] = collections.deque()
        self._ewma_uplink_bps: Optional[float] = None
        self._ewma_downlink_bps: Optional[float] = None
        self._ewma_rtt_ms: Optional[float] = None
        self._last_sample_t_ms: Optional[float] = None

    # -- ingestion ---------------------------------------------------------

    def observe(self, uplink_bps: float, downlink_bps: float,
                rtt_ms: Optional[float] = None,
                loss_pct: Optional[float] = None,
                rssi_dbm: Optional[float] = None,
                queue_bytes: Optional[float] = None,
                now_ms: Optional[float] = None) -> None:
        if now_ms is None:
            now_ms = time.time() * 1000.0
        sample = LinkSample(now_ms, uplink_bps, downlink_bps,
                            rtt_ms, loss_pct, rssi_dbm, queue_bytes)
        with self._lock:
            self._samples.append(sample)
            cutoff = now_ms - self.window_s * 1000.0
            while self._samples and self._samples[0].t_ms < cutoff:
                self._samples.popleft()
            # EWMA smoothing.
            a = self.ewma_alpha
            self._ewma_uplink_bps = (sample.uplink_bps
                                     if self._ewma_uplink_bps is None
                                     else (1 - a) * self._ewma_uplink_bps + a * sample.uplink_bps)
            self._ewma_downlink_bps = (sample.downlink_bps
                                       if self._ewma_downlink_bps is None
                                       else (1 - a) * self._ewma_downlink_bps + a * sample.downlink_bps)
            if sample.rtt_ms is not None:
                self._ewma_rtt_ms = (sample.rtt_ms
                                     if self._ewma_rtt_ms is None
                                     else (1 - a) * self._ewma_rtt_ms + a * sample.rtt_ms)
            self._last_sample_t_ms = now_ms

    def _recent(self, now_ms: float) -> List[LinkSample]:
        cutoff = now_ms - self.window_s * 1000.0
        with self._lock:
            return [s for s in self._samples if s.t_ms >= cutoff]

    def _trend_bps_per_s(self, samples: List[LinkSample], now_ms: float) -> float:
        """Short-term uplink throughput trend (bits/sec per second)."""
        if len(samples) < self.min_samples:
            return 0.0
        t0 = samples[0].t_ms
        # Use seconds relative to t0 for numeric stability.
        xs = [(s.t_ms - t0) / 1000.0 for s in samples]
        ys = [s.uplink_bps for s in samples]
        n = len(xs)
        mx = sum(xs) / n
        my = sum(ys) / n
        sxx = sum((x - mx) ** 2 for x in xs)
        if sxx <= 1e-9:
            return 0.0
        sxy = sum((x - mx) * (y - my) for x, y in zip(xs, ys))
        slope = sxy / sxx  # bps per second
        return slope

    def _congestion_risk(self, samples: List[LinkSample]) -> float:
        """0..1 congestion risk from RTT/loss/queue/RSSI signals."""
        risk = 0.0
        if not samples:
            return 0.0
        latest = samples[-1]
        # RTT growth: compare latest to window median.
        rtts = [s.rtt_ms for s in samples if s.rtt_ms is not None]
        if rtts and latest.rtt_ms is not None:
            med = sorted(rtts)[len(rtts) // 2]
            if med > 0:
                rtt_ratio = latest.rtt_ms / med
                if rtt_ratio > 1.5:
                    risk += 0.3
                elif rtt_ratio > 1.2:
                    risk += 0.15
        # Packet loss.
        losses = [s.loss_pct for s in samples if s.loss_pct is not None]
        if losses and latest.loss_pct is not None:
            if latest.loss_pct > 5.0:
                risk += 0.3
            elif latest.loss_pct > 1.0:
                risk += 0.15
        # Queue growth.
        queues = [s.queue_bytes for s in samples if s.queue_bytes is not None]
        if queues and latest.queue_bytes is not None:
            med_q = sorted(queues)[len(queues) // 2]
            if med_q > 0 and latest.queue_bytes > med_q * 1.5:
                risk += 0.2
        # Weak RSSI.
        if latest.rssi_dbm is not None and latest.rssi_dbm < -70:
            risk += 0.1
        return min(1.0, risk)

    # -- outputs -----------------------------------------------------------

    def state(self, now_ms: Optional[float] = None) -> Dict:
        if now_ms is None:
            now_ms = time.time() * 1000.0
        samples = self._recent(now_ms)
        with self._lock:
            ewma_up = self._ewma_uplink_bps
            ewma_down = self._ewma_downlink_bps
            ewma_rtt = self._ewma_rtt_ms
            last_t = self._last_sample_t_ms

        measured_goodput_bps = ewma_up if ewma_up is not None else 0.0
        trend = self._trend_bps_per_s(samples, now_ms)
        risk = self._congestion_risk(samples)

        # Available capacity estimate.
        if self.cap_bps > 0:
            # Conservative: cap minus measured usage, but never below a small
            # floor, and degraded by congestion risk.
            headroom = self.cap_bps - measured_goodput_bps
            risk_penalty = risk * 0.4 * self.cap_bps  # up to 40% of cap
            available = headroom - risk_penalty
            available = max(0.0, min(available, self.cap_bps))
        else:
            # Measurement-only: estimate from recent peak + headroom assumption.
            if samples:
                peak = max(s.uplink_bps for s in samples)
                available = max(peak * 1.5 - measured_goodput_bps, 0.0)
            else:
                available = 0.0

        # Short-horizon prediction (linear extrapolation).
        predicted = available + trend * self.forecast_horizon_s
        predicted = max(0.0, predicted)

        # Confidence: more samples + lower risk + stable trend = higher.
        n = len(samples)
        conf_n = min(1.0, n / max(1.0, float(self.min_samples * 3)))
        confidence = max(0.0, min(1.0, conf_n * (1.0 - 0.5 * risk)))

        # Predicted utilisation against cap.
        if self.cap_bps > 0:
            predicted_util = (measured_goodput_bps / self.cap_bps) * 100.0
        else:
            predicted_util = 0.0

        stale = (last_t is None) or ((now_ms - last_t) > 5000.0)

        parts = []
        if n < self.min_samples:
            parts.append("insufficient samples")
        if stale:
            parts.append("stale measurements")
        if risk > 0.5:
            parts.append("high congestion risk")
        elif risk > 0.2:
            parts.append("elevated congestion risk")
        if trend < -500:
            parts.append("falling throughput")
        elif trend > 500:
            parts.append("rising throughput")
        if not parts:
            parts.append("stable")
        explanation = "; ".join(parts)

        return {
            "measured_goodput_bps": measured_goodput_bps,
            "measured_downlink_bps": ewma_down if ewma_down is not None else 0.0,
            "trend_bps_per_s": trend,
            "available_capacity_bps": available,
            "predicted_capacity_bps": predicted,
            "cap_bps": self.cap_bps,
            "predicted_utilisation_percent": predicted_util,
            "congestion_risk": risk,
            "confidence": confidence,
            "forecast_horizon_s": self.forecast_horizon_s,
            "samples": n,
            "stale": stale,
            "explanation": explanation,
            "measurement_only": self.cap_bps <= 0,
        }


@dataclass
class VideoSettings:
    width: int
    height: int
    max_fps: float
    jpeg_quality: int

    def as_dict(self) -> Dict:
        return {
            "width": self.width,
            "height": self.height,
            "max_fps": self.max_fps,
            "jpeg_quality": self.jpeg_quality,
        }


class PredictiveVideoController:
    """Adapts video transmission parameters before a cap violation occurs.

    Dimensions: output resolution, network-stream FPS, JPEG encoding quality.
    Local camera capture and object detection keep running at full quality;
    only the *network* video stream is adapted.

    Control logic:
      * Evaluate predicted utilisation against warning/critical thresholds.
      * Above critical -> step down one ladder rung (gradual).
      * Between warning and critical -> hold (hysteresis).
      * Below warning for a stable dwell period -> step up one rung.
      * Downward changes are immediate; upward recovery is rate-limited.
      * Low confidence -> conservative (stay on current/lower rung).
      * Every transition logged with reason.
    """

    def __init__(self,
                 ladder: Optional[List[Dict]] = None,
                 warning_threshold_percent: float = 70.0,
                 critical_threshold_percent: float = 85.0,
                 recover_dwell_s: float = 8.0,
                 min_fps: float = 0.5):
        self.ladder = ladder or list(VIDEO_LADDER)
        self.warning_threshold_percent = float(warning_threshold_percent)
        self.critical_threshold_percent = float(critical_threshold_percent)
        self.recover_dwell_s = float(recover_dwell_s)
        self.min_fps = float(min_fps)
        self._lock = threading.RLock()
        self._rung_index = 1  # start at 'medium' for safety margin
        self._last_change_t_ms: Optional[float] = None
        self._below_warning_since: Optional[float] = None
        self.events: List[Dict] = []
        self.current_settings = self._settings_from_rung(self._rung_index, self.ladder)

    def _rung(self, index: int) -> Dict:
        index = max(0, min(index, len(self.ladder) - 1))
        return self.ladder[index]

    @staticmethod
    def _settings_from_rung(index: int, ladder: Optional[List[Dict]] = None) -> VideoSettings:
        rung = (ladder or VIDEO_LADDER)[max(0, min(index, len((ladder or VIDEO_LADDER)) - 1))]
        return VideoSettings(width=int(rung["width"]), height=int(rung["height"]),
                             max_fps=float(rung["max_fps"]),
                             jpeg_quality=int(rung["jpeg_quality"]))

    def current(self) -> VideoSettings:
        with self._lock:
            return VideoSettings(self.current_settings.width,
                                 self.current_settings.height,
                                 self.current_settings.max_fps,
                                 self.current_settings.jpeg_quality)

    def _log_event(self, reason: str, from_rung: int, to_rung: int,
                   settings: VideoSettings, now_ms: float) -> None:
        self.events.append({
            "t_ms": now_ms,
            "reason": reason,
            "from_rung": self.ladder[from_rung]["name"],
            "to_rung": self.ladder[to_rung]["name"],
            "settings": settings.as_dict(),
        })
        if len(self.events) > 200:
            self.events.pop(0)

    def evaluate(self, prediction: Dict, now_ms: Optional[float] = None) -> Dict:
        """Return an adaptation decision dict.

        Fields: changed (bool), settings, reason, rung, predicted_util_percent,
        congestion_risk, confidence.
        """
        if now_ms is None:
            now_ms = time.time() * 1000.0
        util = float(prediction.get("predicted_utilisation_percent", 0.0))
        risk = float(prediction.get("congestion_risk", 0.0))
        confidence = float(prediction.get("confidence", 0.0))
        stale = bool(prediction.get("stale", True))
        measurement_only = bool(prediction.get("measurement_only", True))

        with self._lock:
            cur = self._rung_index
            new_index = cur
            reason = "hold"

            if stale or confidence < 0.35 or measurement_only:
                # Conservative: do not step up on weak evidence.
                reason = "conservative-hold (low confidence / stale / measurement-only)"
                if util >= self.critical_threshold_percent and new_index < len(self.ladder) - 1:
                    new_index += 1
                    reason = "step-down (congestion risk despite low confidence)"
            else:
                if util >= self.critical_threshold_percent:
                    # Step down immediately (may skip multiple rungs under severe load).
                    target = cur + 1
                    while (target < len(self.ladder) - 1 and
                           util >= self.critical_threshold_percent):
                        target += 1
                    new_index = min(target, len(self.ladder) - 1)
                    reason = "step-down (predicted cap violation imminent)"
                elif util >= self.warning_threshold_percent:
                    reason = "hold (above warning, below critical)"
                else:
                    # Below warning: consider recovery after dwell.
                    if self._below_warning_since is None:
                        self._below_warning_since = now_ms
                    dwell_s = (now_ms - self._below_warning_since) / 1000.0
                    if dwell_s >= self.recover_dwell_s and new_index > 0:
                        # Only step up one rung at a time; require low risk.
                        if risk < 0.25:
                            new_index = cur - 1
                            reason = "step-up (stable recovery)"
                        else:
                            reason = "hold (recovery dwell met but risk elevated)"
                    else:
                        reason = "hold (below warning, in recovery dwell)"

            changed = new_index != cur
            if changed:
                # Enforce min dwell between upward changes; downward always allowed.
                if new_index < cur or self._last_change_t_ms is None \
                        or (now_ms - self._last_change_t_ms) / 1000.0 >= self.recover_dwell_s / 2.0:
                    self._rung_index = new_index
                    self.current_settings = self._settings_from_rung(new_index, self.ladder)
                    self._last_change_t_ms = now_ms
                    if new_index < cur:
                        self._below_warning_since = None
                    else:
                        self._below_warning_since = None
                    self._log_event(reason, cur, new_index, self.current_settings, now_ms)
            else:
                # Track dwell even when not changing.
                if util < self.warning_threshold_percent and self._below_warning_since is None:
                    self._below_warning_since = now_ms

            settings = VideoSettings(self.current_settings.width,
                                     self.current_settings.height,
                                     self.current_settings.max_fps,
                                     self.current_settings.jpeg_quality)
            return {
                "changed": changed,
                "settings": settings.as_dict(),
                "reason": reason,
                "rung": self.ladder[new_index]["name"],
                "rung_index": new_index,
                "predicted_util_percent": util,
                "congestion_risk": risk,
                "confidence": confidence,
                "events": list(self.events[-5:]),
            }

    def force_rung(self, name: str) -> bool:
        with self._lock:
            for i, rung in enumerate(self.ladder):
                if rung["name"] == name:
                    self._rung_index = i
                    self.current_settings = self._settings_from_rung(i, self.ladder)
                    self._last_change_t_ms = time.time() * 1000.0
                    self._log_event(f"forced-rung:{name}", i, i,
                                    self.current_settings,
                                    self._last_change_t_ms)
                    return True
            return False

    def event_history(self) -> List[Dict]:
        with self._lock:
            return list(self.events)


class DegradationStateMachine:
    """Unified link/degradation state machine.

    States:
      NORMAL        - Healthy link, sensors OK, bandwidth below warning.
      DEGRADED      - Predicted capacity falling or link quality deteriorating.
      VIDEO-LOST    - Video unavailable/stale; control & LiDAR may remain.
      LINK-LOST     - Control/safety heartbeat unavailable. STOP requested,
                      ESP32 watchdog enforces safe stopping. No auto-resume.
    """

    def __init__(self):
        self._lock = threading.RLock()
        self.state = STATE_NORMAL
        self._entered_t_ms = time.time() * 1000.0
        self.history: List[Dict] = []
        self.video_stale_s: Optional[float] = None
        self.link_lost_s: Optional[float] = None

    def _transition(self, new_state: str, reason: str, now_ms: float) -> None:
        if new_state == self.state:
            return
        old = self.state
        self.state = new_state
        self._entered_t_ms = now_ms
        self.history.append({
            "t_ms": now_ms,
            "from": old,
            "to": new_state,
            "reason": reason,
        })
        if len(self.history) > 100:
            self.history.pop(0)

    def evaluate(self,
                 prediction: Dict,
                 video_ok: bool,
                 video_age_s: Optional[float],
                 link_ok: bool,
                 control_ok: bool,
                 now_ms: Optional[float] = None) -> Dict:
        if now_ms is None:
            now_ms = time.time() * 1000.0
        util = float(prediction.get("predicted_utilisation_percent", 0.0))
        risk = float(prediction.get("congestion_risk", 0.0))
        stale = bool(prediction.get("stale", True))

        with self._lock:
            if not link_ok or not control_ok:
                if self.link_lost_s is None:
                    self.link_lost_s = now_ms
                self._transition(STATE_LINK_LOST,
                                 "control/safety link lost; STOP requested; ESP32 watchdog authoritative",
                                 now_ms)
                return self._snapshot(now_ms)

            self.link_lost_s = None

            if not video_ok or (video_age_s is not None and video_age_s > 5.0):
                self.video_stale_s = now_ms if self.video_stale_s is None else self.video_stale_s
                self._transition(STATE_VIDEO_LOST,
                                 "video unavailable or stale; radar/telemetry preserved",
                                 now_ms)
                return self._snapshot(now_ms)

            self.video_stale_s = None

            if risk >= 0.6 or util >= 85.0:
                self._transition(STATE_DEGRADED,
                                 "high congestion risk / predicted cap violation",
                                 now_ms)
            elif risk >= 0.3 or util >= 70.0:
                self._transition(STATE_DEGRADED,
                                 "elevated congestion risk",
                                 now_ms)
            else:
                self._transition(STATE_NORMAL,
                                 "link healthy, bandwidth below warning threshold",
                                 now_ms)

            return self._snapshot(now_ms)

    def _snapshot(self, now_ms: float) -> Dict:
        with self._lock:
            return {
                "state": self.state,
                "entered_ms": self._entered_t_ms,
                "elapsed_s": (now_ms - self._entered_t_ms) / 1000.0,
                "video_stale_s": self.video_stale_s,
                "link_lost_s": self.link_lost_s,
                "history": list(self.history[-10:]),
            }

    def state_name(self) -> str:
        with self._lock:
            return self.state


__all__ = [
    "CLASS_C1", "CLASS_C2", "CLASS_C3", "CLASS_DEBUG",
    "CLASS_TO_TRAFFIC_CLASS", "DEMO_PROFILES", "DEFAULT_PROFILE",
    "VIDEO_LADDER", "STATE_NORMAL", "STATE_DEGRADED",
    "STATE_VIDEO_LOST", "STATE_LINK_LOST",
    "LinkSample", "LinkEstimator", "VideoSettings",
    "PredictiveVideoController", "DegradationStateMachine",
]
