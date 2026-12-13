"""Unit tests for the experiment recorder (no hardware required)."""

import sys
import os
import tempfile

sys.path.insert(0, "/home/venom/DRISHTI")

from pi.network.experiment_recorder import ExperimentRecorder, RunRecord


def test_start_and_end_run():
    with tempfile.TemporaryDirectory() as d:
        rec = ExperimentRecorder(experiment_dir=d)
        rid = rec.start_run(profile="balanced", cap_bps=750000.0,
                            interface="wlan0", enforcement_mode="enforcement",
                            notes="unit test")
        assert rid == rec._active_run_id
        rec.record_sample(rid, {"t_s": 1.0, "uplink_bps": 1000.0, "utilisation_percent": 10.0})
        rec.record_sample(rid, {"t_s": 2.0, "uplink_bps": 2000.0, "utilisation_percent": 20.0})
        rec.record_event(rid, "adaptation", "step-down", {"rung": "emergency"})
        summary = rec.end_run(rid)
        assert summary is not None
        assert summary["run_id"] == rid
        assert summary["profile"] == "balanced"
        assert summary["sample_count"] == 2
        assert summary["event_count"] == 1
        assert summary["avg_uplink_bps"] == 1500.0
        assert summary["peak_uplink_bps"] == 2000.0
        assert summary["avg_utilisation_percent"] == 15.0


def test_list_runs():
    with tempfile.TemporaryDirectory() as d:
        rec = ExperimentRecorder(experiment_dir=d, max_runs=5)
        rec.start_run(profile="normal")
        rec.start_run(profile="emergency")
        runs = rec.list_runs()
        assert len(runs) == 2


def test_export_json_and_csv():
    with tempfile.TemporaryDirectory() as d:
        rec = ExperimentRecorder(experiment_dir=d)
        rid = rec.start_run(profile="degraded", cap_bps=500000.0)
        rec.record_sample(rid, {"t_s": 1.0, "uplink_bps": 500.0})
        rec.end_run(rid)
        jp = rec.export_json(rid)
        cp = rec.export_csv(rid)
        assert os.path.exists(jp) and jp.endswith(".json")
        assert os.path.exists(cp) and cp.endswith(".csv")
        # Persisted JSON should also exist in experiment_dir.
        persisted = os.path.join(d, f"run-{rid}.json")
        assert os.path.exists(persisted)


def test_unknown_run():
    rec = ExperimentRecorder()
    assert rec.summary("nope") is None
    try:
        rec.export_json("nope")
        assert False, "should have raised"
    except KeyError:
        pass


if __name__ == "__main__":
    test_start_and_end_run()
    test_list_runs()
    test_export_json_and_csv()
    test_unknown_run()
    print("ALL experiment recorder unit tests PASSED")
