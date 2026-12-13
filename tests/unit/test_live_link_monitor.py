"""Tests for live Linux interface measurements without real network hardware."""
from pathlib import Path

from pi.network.live_link_monitor import LiveLinkMonitor


def _write_stat(root: Path, name: str, value: int):
    p = root / "wlan0" / "statistics" / name
    p.parent.mkdir(parents=True, exist_ok=True)
    p.write_text(str(value))


def test_live_link_monitor_reports_interface_counter_rates(tmp_path, monkeypatch):
    _write_stat(tmp_path, "tx_bytes", 1000)
    _write_stat(tmp_path, "rx_bytes", 2000)
    (tmp_path / "wlan0" / "operstate").write_text("up")
    state = {"mono": 10.0, "wall": 1000.0}
    monkeypatch.setattr("pi.network.live_link_monitor.time.monotonic", lambda: state["mono"])
    monkeypatch.setattr("pi.network.live_link_monitor.time.time", lambda: state["wall"])

    monitor = LiveLinkMonitor(interface="wlan0", sysfs_root=str(tmp_path))
    monitor._run = lambda args, timeout=1.0: (
        "default via 10.0.0.1 dev wlan0 proto dhcp" if args[:4] == ["ip", "-4", "route", "show"] else ""
    )
    monitor._wireless = lambda iface: (-55.0, 75.0, 72.2, 65.4, "station", 1)
    monitor._ping = lambda gateway: 12.5
    monitor._qdisc = lambda iface: "qdisc fq_codel 0: root refcnt 2"

    first = monitor.sample_once()
    assert first["available"] is True
    assert first["connected"] is True
    assert first["interface"] == "wlan0"
    assert first["rssi_dbm"] == -55.0
    assert first["gateway_rtt_ms"] == 12.5
    assert first["probe_rtt_ms"] == 12.5
    assert first["tx_rate_bps"] == 0.0

    _write_stat(tmp_path, "tx_bytes", 1100)
    _write_stat(tmp_path, "rx_bytes", 2250)
    state["mono"] = 12.0
    state["wall"] = 1002.0
    second = monitor.sample_once()

    assert second["tx_rate_bps"] == 400.0  # 100 bytes * 8 / 2 s
    assert second["rx_rate_bps"] == 1000.0  # 250 bytes * 8 / 2 s
    assert second["tx_bitrate_mbps"] == 72.2
    assert second["rx_bitrate_mbps"] == 65.4
    assert "whole network interface" in second["measurement_scope"]


def test_live_link_monitor_marks_missing_route_unavailable(tmp_path, monkeypatch):
    monitor = LiveLinkMonitor(sysfs_root=str(tmp_path))
    monitor._run = lambda args, timeout=1.0: ""
    snap = monitor.sample_once()
    assert snap["available"] is False
    assert snap["connected"] is False
    assert snap["interface"] is None
    assert "no route interface" in snap["error"]


def test_live_link_monitor_parses_access_point_client_metrics(tmp_path, monkeypatch):
    _write_stat(tmp_path, "tx_bytes", 10)
    _write_stat(tmp_path, "rx_bytes", 20)
    (tmp_path / "wlan0" / "operstate").write_text("up")
    monitor = LiveLinkMonitor(interface="wlan0", sysfs_root=str(tmp_path))
    monitor.peer = "10.247.240.238"
    monitor._run = lambda args, timeout=1.0: (
        "default via 10.247.240.1 dev wlan0" if "route" in args else
        "Not connected." if args[-1:] == ["link"] else
        """Station aa:bb:cc:dd:ee:01 (on wlan0)
\tsignal: -48 dBm
\ttx bitrate: 72.2 MBit/s
\trx bitrate: 65.0 MBit/s
Station aa:bb:cc:dd:ee:02 (on wlan0)
\tsignal: -61 dBm
\ttx bitrate: 48.0 MBit/s
\trx bitrate: 36.0 MBit/s"""
    )
    monitor._ping = lambda target: 4.0
    monitor._qdisc = lambda iface: None
    snap = monitor.sample_once()
    assert snap["wireless_mode"] == "access_point"
    assert snap["wireless_station_count"] == 2
    assert snap["rssi_dbm"] == -61.0  # conservative: weakest client
    assert snap["tx_bitrate_mbps"] == 48.0
    assert snap["rx_bitrate_mbps"] == 36.0


def test_live_link_monitor_reports_unreachable_peer(tmp_path, monkeypatch):
    _write_stat(tmp_path, "tx_bytes", 10)
    _write_stat(tmp_path, "rx_bytes", 20)
    (tmp_path / "wlan0" / "operstate").write_text("up")
    monitor = LiveLinkMonitor(interface="wlan0", sysfs_root=str(tmp_path))
    monitor._run = lambda args, timeout=1.0: (
        "default via 10.247.240.1 dev wlan0" if "route" in args else
        "Not connected." if args[-1:] == ["link"] else ""
    )
    monitor._wireless = lambda iface: (None, None, None, None, None, 0)
    monitor._ping = lambda target: None
    monitor._qdisc = lambda iface: None
    monkeypatch.setattr("pi.network.live_link_monitor.shutil.which", lambda name: "/usr/bin/ping")
    snap = monitor.sample_once()
    assert snap["available"] is True
    assert snap["probe_available"] is True
    assert snap["probe_reachable"] is False
    assert snap["connected"] is False
    assert snap["probe_loss_percent"] == 100.0
