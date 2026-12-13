"""Unit tests for the predictive bandwidth estimator, controller and degradation
state machine (no hardware required)."""

import sys
import time

sys.path.insert(0, "/home/venom/DRISHTI")

from pi.network.predictive_control import (
    LinkEstimator, PredictiveVideoController, DegradationStateMachine,
    STATE_NORMAL, STATE_DEGRADED, STATE_VIDEO_LOST, STATE_LINK_LOST,
    VIDEO_LADDER,
)


def test_estimator_measurement_only_no_cap():
    est = LinkEstimator(cap_bps=0.0)
    now = time.time() * 1000.0
    est.observe(50_000, 5_000, rtt_ms=30, loss_pct=0.2, rssi_dbm=-54, now_ms=now)
    st = est.state(now)
    assert st["measurement_only"] is True
    assert st["cap_bps"] == 0.0
    assert st["samples"] >= 1


def test_estimator_with_cap():
    est = LinkEstimator(cap_bps=1_000_000.0)
    now = time.time() * 1000.0
    est.observe(200_000, 20_000, rtt_ms=30, loss_pct=0.1, rssi_dbm=-50, now_ms=now)
    st = est.state(now)
    assert st["cap_bps"] == 1_000_000.0
    # Utilisation = measured/cap * 100 = 20%.
    assert abs(st["predicted_utilisation_percent"] - 20.0) < 1.0


def test_estimator_congestion_risk_high_rtt():
    est = LinkEstimator(cap_bps=1_000_000.0)
    now = time.time() * 1000.0
    # Build samples with low RTT then a high-RTT latest sample.
    for i in range(5):
        est.observe(100_000, 10_000, rtt_ms=20, loss_pct=0.0, rssi_dbm=-50,
                    now_ms=now + i * 1000)
    est.observe(100_000, 10_000, rtt_ms=200, loss_pct=0.0, rssi_dbm=-50,
                now_ms=now + 6000)
    st = est.state(now + 6000)
    assert st["congestion_risk"] > 0.0


def test_controller_steps_down_under_critical():
    ctrl = PredictiveVideoController(warning_threshold_percent=70.0,
                                     critical_threshold_percent=85.0,
                                     recover_dwell_s=1.0)
    start = ctrl.current()
    # Simulate sustained critical utilisation.
    for i in range(5):
        pred = {"predicted_utilisation_percent": 95.0, "congestion_risk": 0.8,
                "confidence": 0.9, "stale": False, "measurement_only": False}
        dec = ctrl.evaluate(pred, now_ms=time.time() * 1000.0 + i * 1000)
        time.sleep(0.01)
    # Should have stepped down at least one rung (lower index -> higher quality;
    # stepping down means higher rung index -> lower quality).
    assert ctrl.current().max_fps <= start.max_fps
    # Lowest rung is emergency/snapshot (max_fps 2.0 or 0.5).
    assert ctrl.current().max_fps in (7.0, 5.0, 2.0, 0.5)


def test_controller_recovers_when_below_warning():
    ctrl = PredictiveVideoController(warning_threshold_percent=70.0,
                                     critical_threshold_percent=85.0,
                                     recover_dwell_s=0.1)
    # Force to lowest rung.
    ctrl.force_rung("snapshot")
    assert ctrl.current().max_fps == 0.5
    now = time.time() * 1000.0
    # Sustain low utilisation long enough to recover.
    for i in range(20):
        pred = {"predicted_utilisation_percent": 10.0, "congestion_risk": 0.1,
                "confidence": 0.9, "stale": False, "measurement_only": False}
        ctrl.evaluate(pred, now_ms=now + i * 1000)
        time.sleep(0.02)
    # Should have stepped back up from snapshot.
    assert ctrl.current().max_fps > 0.5


def test_degradation_states():
    dsm = DegradationStateMachine()
    now = time.time() * 1000.0
    pred = {"predicted_utilisation_percent": 10.0, "congestion_risk": 0.1, "stale": False}
    snap = dsm.evaluate(pred, video_ok=True, video_age_s=0.1, link_ok=True, control_ok=True,
                        now_ms=now)
    assert snap["state"] == STATE_NORMAL

    # Link lost -> LINK-LOST.
    snap = dsm.evaluate(pred, video_ok=True, video_age_s=0.1, link_ok=False, control_ok=True,
                        now_ms=now + 1000)
    assert snap["state"] == STATE_LINK_LOST

    # Recover link, video lost -> VIDEO-LOST.
    snap = dsm.evaluate(pred, video_ok=False, video_age_s=None, link_ok=True, control_ok=True,
                        now_ms=now + 2000)
    assert snap["state"] == STATE_VIDEO_LOST

    # High risk -> DEGRADED.
    pred2 = {"predicted_utilisation_percent": 90.0, "congestion_risk": 0.8, "stale": False}
    snap = dsm.evaluate(pred2, video_ok=True, video_age_s=0.1, link_ok=True, control_ok=True,
                        now_ms=now + 3000)
    assert snap["state"] == STATE_DEGRADED


def test_ladder_has_expected_rungs():
    names = [r["name"] for r in VIDEO_LADDER]
    assert "high" in names and "emergency" in names and "snapshot" in names
    # FPS should descend.
    fps = [r["max_fps"] for r in VIDEO_LADDER]
    assert fps == sorted(fps, reverse=True)


if __name__ == "__main__":
    test_estimator_measurement_only_no_cap()
    test_estimator_with_cap()
    test_estimator_congestion_risk_high_rtt()
    test_controller_steps_down_under_critical()
    test_controller_recovers_when_below_warning()
    test_degradation_states()
    test_ladder_has_expected_rungs()
    print("ALL predictive bandwidth unit tests PASSED")
