"""Regression tests for AWARE Link profile labels and config reload state."""

from pi.network.bandwidth_manager import BandwidthManager


def test_uncapped_profile_preserves_legacy_api_label():
    manager = BandwidthManager(config_path="/path/that/does/not/exist/bandwidth.yaml")
    state = manager.list_profiles()
    # The legacy manager contract exposes the no-limit state as "unlimited".
    # The selectable dashboard profile remains keyed by "uncapped".
    assert state["active"] == "unlimited"
    # Startup measurement-only is the default, not an explicitly selected profile.
    assert not any(item["active"] for item in state["profiles"].values())
    manager.apply_profile("uncapped")
    assert manager.list_profiles()["profiles"]["uncapped"]["active"] is True


def test_reload_config_resets_predictive_estimator_cap(tmp_path):
    config = tmp_path / "bandwidth.yaml"
    config.write_text(
        "budget:\n"
        "  cap_bps: 0\n"
        "  burst_bps: 0\n"
        "  tracked_directions: [uplink, downlink]\n"
        "classes: []\n",
        encoding="utf-8",
    )
    manager = BandwidthManager(config_path=str(config))
    manager.apply_profile("balanced")
    assert manager.get_prediction_state()["cap_bps"] == 750_000.0

    manager.reload_config()

    assert manager.cap_bps == 0.0
    assert manager.get_prediction_state()["cap_bps"] == 0.0
    assert manager.list_profiles()["active"] == "unlimited"
