"""Tests for the real Linux interface monitor without network hardware."""
from pi.network.network_monitor import LiveInterfaceMonitor


def test_live_interface_monitor_reports_delta_rates(monkeypatch):
    monitor = LiveInterfaceMonitor(interface="eth-test", probe_host=None)
    clock = {"t": 10.0}
    counters = {"tx": 1000, "rx": 2000}

    monkeypatch.setattr("pi.network.network_monitor.time.monotonic", lambda: clock["t"])
    monkeypatch.setattr(
        monitor,
        "_read_int",
        lambda path: counters["tx"] if path.endswith("tx_bytes") else counters["rx"],
    )
    monkeypatch.setattr(monitor, "_read_wireless", lambda _now: {
        "signal_dbm": -51.0, "tx_bitrate_mbps": 72.2, "rx_bitrate_mbps": 65.0
    })
    monkeypatch.setattr(monitor, "_probe", lambda _now: None)

    first = monitor.sample_once()
    assert first["tx_bps"] is None
    assert first["rx_bps"] is None

    counters["tx"] = 3000
    counters["rx"] = 5000
    clock["t"] = 12.0
    second = monitor.sample_once()
    assert second["tx_bps"] == 8000.0
    assert second["rx_bps"] == 12000.0
    assert second["signal_dbm"] == -51.0
    assert second["tx_bitrate_mbps"] == 72.2
    assert "all traffic" in second["measurement"]


def test_wireless_rate_unit_conversion():
    assert LiveInterfaceMonitor._to_mbps(1.5, "GBit/s") == 1500.0
    assert LiveInterfaceMonitor._to_mbps(250, "KBit/s") == 0.25
    assert LiveInterfaceMonitor._to_mbps(72.2, "MBit/s") == 72.2
