"""DRISHTI AWARE Proof experiment recorder.

Records a repeatable demonstration/experiment run for bandwidth-capped
teleoperation. Captures run metadata, per-sample bandwidth/telemetry metrics,
adaptation events, and state transitions, then exports CSV and JSON.

Designed so the ground station can compare all four demo bandwidth profiles
(1 Mbps / 750 kbps / 500 kbps / 250 kbps) on measured outcomes, not just
intended configuration.
"""

from __future__ import annotations

import csv
import json
import os
import threading
import time
import uuid
from dataclasses import asdict, dataclass, field
from typing import Deque, Dict, List, Optional

from collections import deque


@dataclass
class RunRecord:
    run_id: str
    start_time_s: float
    end_time_s: Optional[float] = None
    profile: str = ""
    cap_bps: float = 0.0
    interface: str = ""
    enforcement_mode: str = "measurement-only"
    notes: str = ""
    samples: List[Dict] = field(default_factory=list)
    events: List[Dict] = field(default_factory=list)

    def duration_s(self) -> float:
        end = self.end_time_s or time.time()
        return max(0.0, end - self.start_time_s)


class ExperimentRecorder:
    """Records experiment runs and exports CSV / JSON.

    Thread-safe. Keeps a bounded number of runs in memory; completed runs are
    also written to disk under data/experiments/.
    """

    def __init__(self, experiment_dir: Optional[str] = None,
                 max_runs: int = 50, max_samples_per_run: int = 2000):
        project_root = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
        self.experiment_dir = experiment_dir or os.path.join(project_root, "data", "experiments")
        os.makedirs(self.experiment_dir, exist_ok=True)
        self.max_runs = int(max_runs)
        self.max_samples_per_run = int(max_samples_per_run)
        self._lock = threading.RLock()
        self._runs: Dict[str, RunRecord] = {}
        self._active_run_id: Optional[str] = None

    # -- run lifecycle -----------------------------------------------------

    def start_run(self, profile: str = "", cap_bps: float = 0.0,
                  interface: str = "", enforcement_mode: str = "measurement-only",
                  notes: str = "", run_id: Optional[str] = None) -> str:
        rid = run_id or str(uuid.uuid4())[:8]
        run = RunRecord(
            run_id=rid,
            start_time_s=time.time(),
            profile=profile,
            cap_bps=float(cap_bps),
            interface=interface,
            enforcement_mode=enforcement_mode,
            notes=notes,
        )
        with self._lock:
            self._runs[rid] = run
            self._active_run_id = rid
            if len(self._runs) > self.max_runs:
                # Drop oldest non-active run.
                for k in list(self._runs.keys()):
                    if k != self._active_run_id:
                        del self._runs[k]
                        break
        return rid

    def end_run(self, run_id: Optional[str] = None) -> Optional[Dict]:
        rid = run_id or self._active_run_id
        if not rid or rid not in self._runs:
            return None
        with self._lock:
            run = self._runs[rid]
            run.end_time_s = time.time()
            if self._active_run_id == rid:
                self._active_run_id = None
            self._persist(run)
            return self.summary(rid)

    def record_sample(self, run_id: Optional[str] = None, sample: Optional[Dict] = None,
                      **kwargs) -> None:
        rid = run_id or self._active_run_id
        if not rid or rid not in self._runs:
            return
        entry = dict(sample or {})
        entry.update(kwargs)
        entry["t_s"] = entry.get("t_s", time.time())
        with self._lock:
            run = self._runs[rid]
            run.samples.append(entry)
            if len(run.samples) > self.max_samples_per_run:
                run.samples = run.samples[-self.max_samples_per_run:]

    def record_event(self, run_id: Optional[str] = None, kind: str = "",
                     reason: str = "", data: Optional[Dict] = None) -> None:
        rid = run_id or self._active_run_id
        if not rid or rid not in self._runs:
            return
        event = {"t_s": time.time(), "kind": kind, "reason": reason,
                 "data": data or {}}
        with self._lock:
            run = self._runs[rid]
            run.events.append(event)

    # -- query / export ----------------------------------------------------

    def summary(self, run_id: str) -> Optional[Dict]:
        with self._lock:
            run = self._runs.get(run_id)
            if run is None:
                return None
            samples = run.samples
            def avg(key):
                vals = [s.get(key) for s in samples if isinstance(s.get(key), (int, float))]
                return round(sum(vals) / len(vals), 3) if vals else None
            def peak(key):
                vals = [s.get(key) for s in samples if isinstance(s.get(key), (int, float))]
                return round(max(vals), 3) if vals else None
            return {
                "run_id": run.run_id,
                "start_time_s": run.start_time_s,
                "end_time_s": run.end_time_s,
                "duration_s": round(run.duration_s(), 3),
                "profile": run.profile,
                "cap_bps": run.cap_bps,
                "interface": run.interface,
                "enforcement_mode": run.enforcement_mode,
                "notes": run.notes,
                "sample_count": len(samples),
                "event_count": len(run.events),
                "avg_uplink_bps": avg("uplink_bps"),
                "peak_uplink_bps": peak("uplink_bps"),
                "avg_downlink_bps": avg("downlink_bps"),
                "peak_downlink_bps": peak("downlink_bps"),
                "avg_utilisation_percent": avg("utilisation_percent"),
                "peak_utilisation_percent": peak("utilisation_percent"),
                "avg_congestion_risk": avg("congestion_risk"),
                "video_settings": samples[-1].get("video_settings") if samples else None,
                "final_state": samples[-1].get("degradation_state") if samples else None,
            }

    def list_runs(self) -> List[Dict]:
        with self._lock:
            return [self.summary(rid) for rid in self._runs]

    def export_json(self, run_id: str, path: Optional[str] = None) -> str:
        with self._lock:
            run = self._runs.get(run_id)
            if run is None:
                raise KeyError(f"unknown run {run_id}")
            payload = asdict(run)
        out = path or os.path.join(self.experiment_dir, f"run-{run.run_id}.json")
        os.makedirs(os.path.dirname(out) or ".", exist_ok=True)
        with open(out, "w") as f:
            json.dump(payload, f, indent=2)
        return out

    def export_csv(self, run_id: str, path: Optional[str] = None) -> str:
        with self._lock:
            run = self._runs.get(run_id)
            if run is None:
                raise KeyError(f"unknown run {run_id}")
            samples = run.samples
        out = path or os.path.join(self.experiment_dir, f"run-{run.run_id}.csv")
        os.makedirs(os.path.dirname(out) or ".", exist_ok=True)
        # Flatten union of all sample keys.
        keys: List[str] = ["t_s"]
        seen = {"t_s"}
        for s in samples:
            for k in s:
                if k not in seen:
                    seen.add(k)
                    keys.append(k)
        with open(out, "w", newline="") as f:
            w = csv.DictWriter(f, fieldnames=keys, extrasaction="ignore")
            w.writeheader()
            for s in samples:
                w.writerow(s)
        return out

    def _persist(self, run: RunRecord) -> None:
        try:
            self.export_json(run.run_id,
                             os.path.join(self.experiment_dir, f"run-{run.run_id}.json"))
        except Exception:
            pass


__all__ = ["ExperimentRecorder", "RunRecord"]
