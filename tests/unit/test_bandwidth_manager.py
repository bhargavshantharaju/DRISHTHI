"""Unit tests for the DRISHTI bandwidth manager (no hardware required)."""

import sys
import time

sys.path.insert(0, "/home/venom/DRISHTI")

from pi.network.bandwidth_manager import (
    BandwidthManager, DIRECTION_UPLINK, DIRECTION_DOWNLINK,
    DEMO_PROFILES, DEFAULT_PROFILE,
)


def test_default_measurement_only():
    m = BandwidthManager()
    assert m.cap_bps == 0.0
    stats = m.get_stats()
    assert stats["measurement_only"] is True
    assert stats["cap_bps"] == 0.0


def test_apply_demo_profile():
    m = BandwidthManager()
    r = m.apply_profile("balanced")
    assert r["status"] == "applied"
    assert r["profile"] == "balanced"
    assert r["cap_bps"] == 750_000
    assert m.cap_bps == 750_000
    stats = m.get_stats()
    assert stats["measurement_only"] is False


def test_apply_configured_no_cap():
    m = BandwidthManager()
    r = m.apply_profile("configured")
    assert "error" in r


def test_list_profiles():
    m = BandwidthManager()
    lp = m.list_profiles()
    assert lp["active"] == "unlimited"
    for name in DEMO_PROFILES:
        assert name in lp["profiles"]
        assert lp["profiles"][name]["cap_bps"] > 0
    # No profile is active until an actual profile is applied.
    actives = [n for n, p in lp["profiles"].items() if p["active"]]
    assert len(actives) == 0
    m.apply_profile(DEFAULT_PROFILE)
    lp2 = m.list_profiles()
    assert lp2["active"] == DEFAULT_PROFILE
    assert sum(1 for p in lp2["profiles"].values() if p["active"]) == 1


def test_try_send_admission_under_cap():
    m = BandwidthManager()
    m.apply_profile("emergency")  # 250 kbps cap
    # Small sends should be admitted.
    assert m.try_send("safety", 100, DIRECTION_UPLINK, payload_bytes=100) is True
    stats = m.get_stats()
    assert stats["total_messages"] >= 1


def test_unknown_profile_rejected():
    m = BandwidthManager()
    r = m.apply_profile("nope")
    assert "error" in r


if __name__ == "__main__":
    test_default_measurement_only()
    test_apply_demo_profile()
    test_apply_configured_no_cap()
    test_list_profiles()
    test_try_send_admission_under_cap()
    test_unknown_profile_rejected()
    print("ALL bandwidth manager unit tests PASSED")


def test_reload_config_resets_estimator_cap(tmp_path):
    cfg = tmp_path / "bandwidth.yaml"
    cfg.write_text("budget:\n  cap_bps: 0\n  burst_bps: 0\n  tracked_directions: [uplink, downlink]\nclasses: []\n")
    m = BandwidthManager(config_path=str(cfg))
    m.apply_profile("balanced")
    assert m.get_prediction_state()["cap_bps"] == 750_000.0
    m.reload_config()
    assert m.cap_bps == 0.0
    assert m.get_prediction_state()["cap_bps"] == 0.0
    assert m.list_profiles()["active"] == "unlimited"
