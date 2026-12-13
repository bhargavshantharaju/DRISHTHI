"""DRISHTI bandwidth manager.

Implements bandwidth-capped assisted teleoperation using a token-bucket
rate limiter with priority classes. Safety-critical traffic (E-stop, drive
commands, obstacle telemetry) is never starved by optional video/debug
traffic.

The official STARFORGE 2026 HW-1 bandwidth cap is not documented in this
repository. All numerical limits in config/bandwidth.yaml are placeholders
intended to be replaced by the operator. The system runs in measurement-only
mode (cap disabled) until the official cap is supplied.

See docs/PROBLEM_STATEMENT_TRACEABILITY.md.

Priority classes (highest first):
  0 safety       - E-stop, deadman, drive-command watchdog, fault.
  1 command      - Drive commands (linear/angular, seq, timestamp, validity).
  2 obstacle     - Critical obstacle telemetry (36-sector distances).
  3 health       - Rover health and motion state (IMU, CPU, memory, temp).
  4 detection    - Compact object detections.
  5 gnss         - GNSS position record.
  6 map          - Compact map summaries / occupancy deltas.
  7 preview      - Optional camera preview (suppressed first under load).
  8 debug        - Debugging and diagnostics (suppressed under load).

Direction accounting:
  uplink   - Pi -> ground station (telemetry).
  downlink - ground station -> Pi (drive commands).

Internal Pi<->ESP32 USB serial traffic is accounted separately via the
NetworkMonitor and is not mixed with radio-link traffic.
"""

from __future__ import annotations

import math
import os
import threading
import time
from dataclasses import dataclass, field
from typing import Deque, Dict, List, Optional

import yaml

try:
    from pi.network.predictive_control import (
        DEMO_PROFILES, DEFAULT_PROFILE, CLASS_C1, CLASS_C2, CLASS_C3, CLASS_DEBUG,
        CLASS_TO_TRAFFIC_CLASS, LinkEstimator, PredictiveVideoController,
        DegradationStateMachine, STATE_NORMAL, STATE_DEGRADED,
        STATE_VIDEO_LOST, STATE_LINK_LOST,
    )
except Exception:  # allow import when module order differs
    DEMO_PROFILES = {}
    DEFAULT_PROFILE = "normal"
    CLASS_C1 = "c1_control_safety"
    CLASS_C2 = "c2_essential_telemetry"
    CLASS_C3 = "c3_video"
    CLASS_DEBUG = "debug"
    CLASS_TO_TRAFFIC_CLASS = {}
    LinkEstimator = None  # type: ignore
    PredictiveVideoController = None  # type: ignore
    DegradationStateMachine = None  # type: ignore
    STATE_NORMAL = "NORMAL"
    STATE_DEGRADED = "DEGRADED"
    STATE_VIDEO_LOST = "VIDEO-LOST"
    STATE_LINK_LOST = "LINK-LOST"


PROJECT_ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
if PROJECT_ROOT not in __import__("sys").path:
    __import__("sys").path.insert(0, PROJECT_ROOT)

DEFAULT_CONFIG_PATH = os.path.join(PROJECT_ROOT, "config", "bandwidth.yaml")

# Priority class definitions (name -> priority rank, lower = higher priority).
PRIORITY_CLASSES: Dict[str, int] = {
    "safety": 0,
    "command": 1,
    "obstacle": 2,
    "health": 3,
    "detection": 4,
    "gnss": 5,
    "map": 6,
    "preview": 7,
    "debug": 8,
}

# Direction names.
DIRECTION_UPLINK = "uplink"      # Pi -> ground station
DIRECTION_DOWNLINK = "downlink"  # ground station -> Pi


@dataclass
class ClassStats:
    """Per-priority-class accounting."""
    name: str
    priority: int
    bytes_sent: int = 0
    messages_sent: int = 0
    bytes_dropped: int = 0
    messages_dropped: int = 0
    bytes_deferred: int = 0
    messages_deferred: int = 0
    last_sent_ms: Optional[float] = None


@dataclass
class DirectionStats:
    """Per-direction accounting (payload vs total observed bytes)."""
    direction: str
    payload_bytes: int = 0   # application payload bytes
    total_bytes: int = 0     # payload + framing/headers where measurable
    messages: int = 0
    last_msg_ms: Optional[float] = None


class TokenBucket:
    """Token bucket rate limiter for a single priority class.

    Tokens accumulate up to `burst_bps` worth of credit. Sending `n` bytes
    consumes `n` tokens. If insufficient tokens are available, the send is
    deferred/dropped.
    """

    def __init__(self, name: str, max_bps: float, burst_bps: float):
        self.name = name
        self.max_bps = max(max_bps, 0.0)
        self.burst_bps = max(burst_bps, 0.0)
        # Token capacity = burst_bps worth of bytes per second.
        self.capacity = max(self.burst_bps, 1.0)
        self.tokens = float(self.capacity)
        self.last_update_ms = time.time() * 1000.0
        self._lock = threading.Lock()

    def _refill(self, now_ms: float) -> None:
        if self.max_bps <= 0:
            # Unlimited: keep bucket full.
            self.tokens = float(self.capacity)
            self.last_update_ms = now_ms
            return
        dt_s = (now_ms - self.last_update_ms) / 1000.0
        if dt_s <= 0:
            return
        self.tokens += dt_s * self.max_bps
        if self.tokens > self.capacity:
            self.tokens = self.capacity
        self.last_update_ms = now_ms

    def can_send(self, num_bytes: int, now_ms: Optional[float] = None) -> bool:
        """Return True if `num_bytes` bytes can be sent now."""
        if num_bytes < 0:
            return False
        if self.max_bps <= 0:
            return True
        with self._lock:
            t = now_ms if now_ms is not None else time.time() * 1000.0
            self._refill(t)
            return self.tokens >= num_bytes - 1e-9

    def consume(self, num_bytes: int, now_ms: Optional[float] = None) -> bool:
        """Attempt to consume `num_bytes` tokens. Returns True on success."""
        if num_bytes < 0:
            return False
        if self.max_bps <= 0:
            return True
        with self._lock:
            t = now_ms if now_ms is not None else time.time() * 1000.0
            self._refill(t)
            if self.tokens >= num_bytes - 1e-9:
                self.tokens -= num_bytes
                return True
            return False


class BandwidthManager:
    """Manages bandwidth-capped teleoperation.

    Provides:
      - can_send(priority_class, num_bytes) -> bool  (admission control)
      - record_sent(priority_class, num_bytes, direction)  (accounting)
      - get_stats() -> dict  (dashboard-ready telemetry)
      - suppress_class(priority_class) / restore_class(...)  (graceful degradation)
    """

    def __init__(self, config_path: Optional[str] = None):
        self.config_path = config_path or DEFAULT_CONFIG_PATH
        self.config: Dict = {}
        self.cap_bps: float = 0.0
        self.burst_bps: float = 0.0
        self.tracked_directions: List[str] = [DIRECTION_UPLINK, DIRECTION_DOWNLINK]

        # Per-class token buckets and stats.
        self.buckets: Dict[str, TokenBucket] = {}
        self.stats: Dict[str, ClassStats] = {}

        # Direction stats.
        self.direction_stats: Dict[str, DirectionStats] = {
            DIRECTION_UPLINK: DirectionStats(DIRECTION_UPLINK),
            DIRECTION_DOWNLINK: DirectionStats(DIRECTION_DOWNLINK),
        }

        # Suppressed classes (graceful degradation). Set by manager when budget
        # is exhausted, or externally via suppress_class().
        self.suppressed: set = set()

        # Global counters.
        self.total_payload_bytes: int = 0
        self.total_overhead_bytes: int = 0
        self.total_messages: int = 0
        self.start_time_ms: float = time.time() * 1000.0

        # ---- AWARE Link profile + predictive adaptation state --------------
        self.current_profile: str = "uncapped"
        self.profile_applied_ms: Optional[float] = None
        # Do not mark the default measurement-only state as a selected profile.
        # The UI/API active flag becomes true only after a profile is explicitly
        # selected, or when a non-zero configured cap is applied from YAML.
        self._profile_selected: bool = False
        self.profile_dry_run: bool = False
        self.adaptation_events: List[Dict] = []
        self._link_observations: List[Dict] = []

        self._estimator: Optional[LinkEstimator] = None
        self._controller: Optional[PredictiveVideoController] = None
        self._degradation: Optional[DegradationStateMachine] = None
        if LinkEstimator is not None:
            self._estimator = LinkEstimator(cap_bps=self.cap_bps)
            self._controller = PredictiveVideoController()
            self._degradation = DegradationStateMachine()

        self._lock = threading.RLock()
        self._load_config()

        # Apply the configured cap profile after config load. Defaults to
        # measurement-only mode unless a cap is present in bandwidth.yaml.
        self._apply_configured_profile()

    # ------------------------------------------------------------------ #
    # Profile management
    # ------------------------------------------------------------------ #

    def _apply_configured_profile(self) -> None:
        """Apply the cap from config/bandwidth.yaml if set.

        If cap_bps > 0, enforce it; otherwise stay in measurement-only mode
        (no cap). This is where the real competition cap must be configured.
        """
        if self.cap_bps > 0:
            self.current_profile = "configured"
            self._profile_selected = True
            self.profile_applied_ms = time.time() * 1000.0
            if self._estimator is not None:
                self._estimator.cap_bps = self.cap_bps
            if self._controller is not None:
                pass  # controller derives limits from cap at evaluate time
        else:
            self.current_profile = "uncapped"
            self._profile_selected = False
            self.profile_applied_ms = time.time() * 1000.0

    def list_profiles(self) -> Dict:
        """Return all available rate profiles with the active one flagged."""
        active = self.current_profile
        out: Dict[str, Dict] = {}
        for name, prof in DEMO_PROFILES.items():
            out[name] = {
                "label": prof["label"],
                "cap_bps": prof["cap_bps"],
                "burst_bps": prof["burst_bps"],
                "description": prof["description"],
                "active": (self._profile_selected and active == name),
            }
        # Also reflect a manually configured cap.
        if active == "configured":
            out["configured"] = {
                "label": f"configured ({self.cap_bps:,.0f} bps)",
                "cap_bps": self.cap_bps,
                "burst_bps": self.burst_bps,
                "description": "Operator-configured competition cap.",
                "active": True,
            }
        out["uncapped"] = {
            "label": "Uncapped", "cap_bps": 0, "burst_bps": 0,
            "description": "No Linux egress cap; live interface traffic is still measured.",
            "active": self._profile_selected and active == "uncapped",
        }
        # Backwards-compatible API label used by the original bandwidth
        # manager contract. The selectable profile key remains "uncapped".
        # Older clients/tests refer to the no-limit state as "unlimited".
        api_active = "unlimited" if active == "uncapped" else active
        return {
            "profiles": out,
            "active": api_active,
            "measurement_only": self.cap_bps <= 0,
            "applied_ms": self.profile_applied_ms,
        }

    def apply_profile(self, name: str, dry_run: bool = False) -> Dict:
        """Select and apply a bandwidth profile.

        name: one of the named rate profile keys, or "configured" to use the
              cap_bps from bandwidth.yaml.
        dry_run: if True, compute the result without mutating state.
        """
        now_ms = time.time() * 1000.0
        target = name

        if target == "uncapped":
            cap_bps = 0.0
            burst_bps = 0.0
        elif target == "configured":
            cap_bps = self.cap_bps
            burst_bps = self.burst_bps
            if cap_bps <= 0:
                return {"error": "no cap configured in bandwidth.yaml (cap_bps is 0)",
                        "available_profiles": list(DEMO_PROFILES.keys()) + ["uncapped"]}
        elif target in DEMO_PROFILES:
            prof = DEMO_PROFILES[target]
            cap_bps = prof["cap_bps"]
            burst_bps = prof["burst_bps"]
        else:
            return {"error": f"unknown profile '{name}'",
                    "available_profiles": list(DEMO_PROFILES.keys()) + ["uncapped"]}

        if dry_run:
            return {
                "dry_run": True,
                "profile": target,
                "cap_bps": cap_bps,
                "burst_bps": burst_bps,
                "measurement_only": cap_bps <= 0,
            }

        with self._lock:
            prev_profile = self.current_profile
            prev_cap = self.cap_bps
            self.current_profile = target
            self._profile_selected = True
            self.cap_bps = float(cap_bps)
            self.burst_bps = float(burst_bps)
            self.profile_applied_ms = now_ms
            self.profile_dry_run = False
            # Rebuild estimator cap + per-class buckets.
            if self._estimator is not None:
                self._estimator.cap_bps = self.cap_bps
            self._rebuild_buckets()
            self._record_adaptation("profile_applied",
                                    f"{prev_profile} -> {target} (cap {prev_cap:,.0f} -> {self.cap_bps:,.0f} bps)",
                                    now_ms)

        return {
            "status": "applied",
            "profile": target,
            "cap_bps": self.cap_bps,
            "burst_bps": self.burst_bps,
            "measurement_only": self.cap_bps <= 0,
            "previous_profile": prev_profile,
        }

    def _rebuild_buckets(self) -> None:
        """Recreate per-class token buckets under the current cap."""
        for name in list(self.buckets.keys()):
            entry = self.stats.get(name)
            priority = entry.priority if entry else 8
            self.buckets[name] = TokenBucket(
                name,
                self.cap_bps if self.cap_bps > 0 else 0.0,
                self.burst_bps,
            )
            if name in self.stats:
                self.stats[name].priority = priority

    def observe_link(self,
                     uplink_bps: float,
                     downlink_bps: float,
                     rtt_ms: Optional[float] = None,
                     loss_pct: Optional[float] = None,
                     rssi_dbm: Optional[float] = None,
                     queue_bytes: Optional[float] = None,
                     now_ms: Optional[float] = None) -> None:
        """Feed a real link measurement into the predictive estimator."""
        if self._estimator is None:
            return
        if now_ms is None:
            now_ms = time.time() * 1000.0
        self._estimator.observe(uplink_bps, downlink_bps,
                                rtt_ms=rtt_ms, loss_pct=loss_pct,
                                rssi_dbm=rssi_dbm, queue_bytes=queue_bytes,
                                now_ms=now_ms)
        with self._lock:
            self._link_observations.append({
                "t_ms": now_ms,
                "uplink_bps": uplink_bps,
                "downlink_bps": downlink_bps,
                "rtt_ms": rtt_ms,
                "loss_pct": loss_pct,
                "rssi_dbm": rssi_dbm,
                "queue_bytes": queue_bytes,
            })
            if len(self._link_observations) > 500:
                self._link_observations = self._link_observations[-500:]

    def adapt_video(self, now_ms: Optional[float] = None) -> Dict:
        """Run the predictive video controller and return its decision."""
        if self._controller is None or self._estimator is None:
            return {"error": "predictive controller not initialised"}
        if now_ms is None:
            now_ms = time.time() * 1000.0
        prediction = self._estimator.state(now_ms)
        decision = self._controller.evaluate(prediction, now_ms)
        if decision.get("changed"):
            self._record_adaptation("video_adaptation",
                                    decision.get("reason", ""), now_ms,
                                    settings=decision.get("settings"))
        return decision

    def current_video_settings(self) -> Dict:
        if self._controller is None:
            return {"error": "controller not initialised"}
        with self._controller._lock:  # noqa: SLF001
            return self._controller.current().as_dict()

    def get_prediction_state(self) -> Dict:
        if self._estimator is None:
            return {"error": "estimator not initialised"}
        return self._estimator.state()

    def get_degradation_state(self,
                              video_ok: bool = True,
                              video_age_s: Optional[float] = None,
                              link_ok: bool = True,
                              control_ok: bool = True) -> Dict:
        if self._degradation is None:
            return {"error": "degradation state machine not initialised"}
        return self._degradation.evaluate(
            self._estimator.state() if self._estimator else {},
            video_ok=video_ok, video_age_s=video_age_s,
            link_ok=link_ok, control_ok=control_ok)

    def _record_adaptation(self, kind: str, reason: str, now_ms: float,
                           settings: Optional[Dict] = None) -> None:
        event = {"t_ms": now_ms, "kind": kind, "reason": reason}
        if settings is not None:
            event["settings"] = settings
        self.adaptation_events.append(event)
        if len(self.adaptation_events) > 200:
            self.adaptation_events.pop(0)

    def get_adaptation_events(self, limit: int = 50) -> List[Dict]:
        with self._lock:
            return list(self.adaptation_events[-limit:])

    # ------------------------------------------------------------------ #
    # Existing stats (extended with profile + prediction info)
    # ------------------------------------------------------------------ #

    def get_stats(self) -> Dict:
        """Return a dashboard-ready dict of bandwidth statistics."""
        stats = self._get_stats_core()
        stats["profile"] = self.current_profile
        stats["measurement_only"] = self.cap_bps <= 0 and self.current_profile != "configured"
        stats["cap_bps"] = self.cap_bps
        stats["burst_bps"] = self.burst_bps
        stats["applied_ms"] = self.profile_applied_ms
        stats["adaptation_events"] = self.get_adaptation_events(20)
        if self._controller is not None:
            stats["video_settings"] = self.current_video_settings()
        if self._estimator is not None:
            stats["prediction"] = self._estimator.state()
        if self._degradation is not None:
            stats["degradation"] = self._degradation._snapshot(time.time() * 1000.0)  # noqa: SLF001
        return stats

    def _get_stats_core(self) -> Dict:
        """Original get_stats logic, factored out for extension."""
        with self._lock:
            now_ms = time.time() * 1000.0
            elapsed_s = (now_ms - self.start_time_ms) / 1000.0
            if elapsed_s <= 0:
                elapsed_s = 1e-6

            classes_out: Dict = {}
            for name, stat in self.stats.items():
                bucket = self.buckets.get(name)
                classes_out[name] = {
                    "priority": stat.priority,
                    "suppressed": stat.name in self.suppressed,
                    "bytes_sent": stat.bytes_sent,
                    "messages_sent": stat.messages_sent,
                    "bytes_dropped": stat.bytes_dropped,
                    "messages_dropped": stat.messages_dropped,
                    "bytes_deferred": stat.bytes_deferred,
                    "messages_deferred": stat.messages_deferred,
                    "last_sent_ms": stat.last_sent_ms,
                    "rate_bps": (stat.bytes_sent * 8.0 / elapsed_s) if elapsed_s > 0 else 0.0,
                    "max_bps": (bucket.max_bps if bucket is not None else 0.0),
                    "tokens": (bucket.tokens if bucket is not None else 0.0),
                    "traffic_class": CLASS_TO_TRAFFIC_CLASS.get(name, "c3_video"),
                }

            directions_out: Dict = {}
            for name, dstat in self.direction_stats.items():
                directions_out[name] = {
                    "payload_bytes": dstat.payload_bytes,
                    "total_bytes": dstat.total_bytes,
                    "messages": dstat.messages,
                    "rate_bps": (dstat.total_bytes * 8.0 / elapsed_s) if elapsed_s > 0 else 0.0,
                    "last_msg_ms": dstat.last_msg_ms,
                }

            total_bytes = sum(d.total_bytes for d in self.direction_stats.values())
            total_payload = sum(d.payload_bytes for d in self.direction_stats.values())

            return {
                "cap_bps": self.cap_bps,
                "burst_bps": self.burst_bps,
                "measurement_only": self.cap_bps <= 0,
                "elapsed_s": elapsed_s,
                "total_payload_bytes": self.total_payload_bytes,
                "total_bytes": total_bytes,
                "total_messages": self.total_messages,
                "total_rate_bps": (total_bytes * 8.0 / elapsed_s) if elapsed_s > 0 else 0.0,
                "payload_rate_bps": (total_payload * 8.0 / elapsed_s) if elapsed_s > 0 else 0.0,
                "utilisation": ( (total_bytes * 8.0 / elapsed_s) / self.cap_bps * 100.0
                                 if self.cap_bps > 0 else 0.0 ),
                "budget_remaining_bps": max(self.cap_bps - (total_bytes * 8.0 / elapsed_s), 0.0)
                                         if self.cap_bps > 0 else 0.0,
                "classes": classes_out,
                "directions": directions_out,
            }

    def _load_config(self) -> None:
        self.config = {}
        try:
            with open(self.config_path, "r") as f:
                self.config = yaml.safe_load(f) or {}
        except FileNotFoundError:
            self.config = {}
        except Exception:
            self.config = {}

        budget = self.config.get("budget", {}) or {}
        self.cap_bps = float(budget.get("cap_bps", 0.0))
        self.burst_bps = float(budget.get("burst_bps", 0.0))
        self.tracked_directions = list(budget.get("tracked_directions",
                                                  [DIRECTION_UPLINK, DIRECTION_DOWNLINK]))

        # Build buckets for each priority class.
        classes_cfg = self.config.get("classes", []) or []
        for entry in classes_cfg:
            name = entry.get("name", "debug")
            priority = int(entry.get("priority", 8))
            guaranteed_bps = float(entry.get("guaranteed_bps", 0.0))
            max_bps = float(entry.get("max_bps", 0.0))
            # Effective per-class cap = min(global cap, class max).
            effective_max = max_bps
            if self.cap_bps > 0:
                effective_max = min(max_bps, self.cap_bps) if max_bps > 0 else self.cap_bps
            bucket = TokenBucket(name, effective_max, self.burst_bps)
            self.buckets[name] = bucket
            self.stats[name] = ClassStats(name=name, priority=priority)

        # Ensure default classes exist even if config is missing entries.
        for name in PRIORITY_CLASSES:
            if name not in self.buckets:
                self.buckets[name] = TokenBucket(name, self.cap_bps if self.cap_bps > 0 else 0.0,
                                                 self.burst_bps)
                self.stats[name] = ClassStats(name=name, priority=PRIORITY_CLASSES[name])

    def reload_config(self) -> None:
        """Re-load config from disk and synchronise all derived limit state.

        The YAML file is the source of truth after a reload. In particular,
        the predictive estimator must not retain a cap from a previously
        selected UI profile after the configured cap is reset to zero.
        """
        with self._lock:
            self._load_config()
            if self._estimator is not None:
                self._estimator.cap_bps = float(self.cap_bps)
            self._rebuild_buckets()
            self._apply_configured_profile()

    # ------------------------------------------------------------------ #
    # Admission control
    # ------------------------------------------------------------------ #

    def can_send(self, priority_class: str, num_bytes: int) -> bool:
        """Return True if `num_bytes` bytes of `priority_class` may be sent now.

        A suppressed class can never send. A class with no bucket always can
        (unlimited).
        """
        if num_bytes < 0:
            return False
        if priority_class in self.suppressed:
            return False
        bucket = self.buckets.get(priority_class)
        if bucket is None:
            return True
        return bucket.can_send(num_bytes)

    def try_send(self, priority_class: str, num_bytes: int,
                 direction: str = DIRECTION_UPLINK,
                 payload_bytes: Optional[int] = None) -> bool:
        """Attempt to send `num_bytes` bytes of `priority_class`.

        Returns True if admitted (tokens consumed) and records accounting.
        Returns False if deferred/dropped due to budget or suppression.
        """
        if num_bytes < 0:
            return False
        if priority_class in self.suppressed:
            self._record_drop(priority_class, num_bytes)
            return False

        bucket = self.buckets.get(priority_class)
        now_ms = time.time() * 1000.0
        if bucket is not None and not bucket.consume(num_bytes, now_ms):
            self._record_defer(priority_class, num_bytes)
            return False

        self._record_sent(priority_class, num_bytes, direction,
                          payload_bytes=payload_bytes, now_ms=now_ms)
        return True

    # ------------------------------------------------------------------ #
    # Accounting
    # ------------------------------------------------------------------ #

    def _record_sent(self, priority_class: str, num_bytes: int, direction: str,
                     payload_bytes: Optional[int], now_ms: float) -> None:
        with self._lock:
            stat = self.stats.get(priority_class)
            if stat is None:
                stat = ClassStats(name=priority_class,
                                  priority=PRIORITY_CLASSES.get(priority_class, 8))
                self.stats[priority_class] = stat
                self.buckets[priority_class] = TokenBucket(
                    priority_class,
                    self.cap_bps if self.cap_bps > 0 else 0.0,
                    self.burst_bps)
            stat.bytes_sent += num_bytes
            stat.messages_sent += 1
            stat.last_sent_ms = now_ms

            pbytes = payload_bytes if payload_bytes is not None else num_bytes
            self.total_payload_bytes += pbytes
            self.total_messages += 1

            dstat = self.direction_stats.get(direction)
            if dstat is None:
                dstat = DirectionStats(direction)
                self.direction_stats[direction] = dstat
            dstat.payload_bytes += pbytes
            dstat.total_bytes += num_bytes
            dstat.messages += 1
            dstat.last_msg_ms = now_ms

    def _record_drop(self, priority_class: str, num_bytes: int) -> None:
        with self._lock:
            stat = self.stats.get(priority_class)
            if stat is None:
                stat = ClassStats(name=priority_class,
                                  priority=PRIORITY_CLASSES.get(priority_class, 8))
                self.stats[priority_class] = stat
            stat.bytes_dropped += num_bytes
            stat.messages_dropped += 1

    def _record_defer(self, priority_class: str, num_bytes: int) -> None:
        with self._lock:
            stat = self.stats.get(priority_class)
            if stat is None:
                stat = ClassStats(name=priority_class,
                                  priority=PRIORITY_CLASSES.get(priority_class, 8))
                self.stats[priority_class] = stat
            stat.bytes_deferred += num_bytes
            stat.messages_deferred += 1

    # ------------------------------------------------------------------ #
    # Graceful degradation
    # ------------------------------------------------------------------ #

    def suppress_class(self, priority_class: str) -> None:
        """Suppress a priority class (e.g. video under load)."""
        with self._lock:
            self.suppressed.add(priority_class)

    def restore_class(self, priority_class: str) -> None:
        """Restore a previously suppressed class."""
        with self._lock:
            self.suppressed.discard(priority_class)

    def suppress_optional(self) -> None:
        """Suppress all optional (non-critical) classes."""
        optional = {"preview", "debug", "map", "detection"}
        with self._lock:
            self.suppressed.update(optional)

    def restore_all(self) -> None:
        """Restore all suppressed classes."""
        with self._lock:
            self.suppressed.clear()

    def is_suppressed(self, priority_class: str) -> bool:
        with self._lock:
            return priority_class in self.suppressed

    # ------------------------------------------------------------------ #
    # Stats
    # ------------------------------------------------------------------ #

    def get_class_rate_bps(self, priority_class: str) -> float:
        """Current send rate (bits per second) for a class."""
        with self._lock:
            stat = self.stats.get(priority_class)
            if stat is None:
                return 0.0
            now_ms = time.time() * 1000.0
            elapsed_s = (now_ms - self.start_time_ms) / 1000.0
            if elapsed_s <= 0:
                return 0.0
            return stat.bytes_sent * 8.0 / elapsed_s


__all__ = ["BandwidthManager", "TokenBucket", "ClassStats", "DirectionStats",
           "PRIORITY_CLASSES", "DIRECTION_UPLINK", "DIRECTION_DOWNLINK",
           "DEFAULT_CONFIG_PATH", "DEMO_PROFILES", "DEFAULT_PROFILE",
           "CLASS_C1", "CLASS_C2", "CLASS_C3", "CLASS_DEBUG",
           "CLASS_TO_TRAFFIC_CLASS"]