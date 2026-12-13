"""Live Linux network-interface telemetry for DRISHTI AWARE Link.

Metrics are read from Linux interface counters and wireless-driver output:
- TX/RX byte deltas from /sys/class/net/<iface>/statistics (bits/s)
- Wi-Fi RSSI and TX/RX PHY bitrate from `iw` in station or AP mode
- RTT and rolling ICMP loss to a configured peer (default ESP32 URL host),
  or the interface's default gateway when no peer is configured
- current qdisc text from `tc qdisc show`

Important: interface counters are aggregate for the selected NIC. They include
DRISHTI, dashboard, SSH and unrelated traffic. They are NOT per-process or
raw over-the-air payload accounting. RX is measured but the bundled profile
shaper only limits Pi egress/TX.
"""
from __future__ import annotations

import collections
import os
import re
import shutil
import subprocess
import threading
import time
from typing import Any, Deque, Optional
from urllib.parse import urlsplit


class LiveLinkMonitor:
    def __init__(self, interface: Optional[str] = None, interval_s: float = 1.0,
                 ping_interval_s: float = 2.0, sysfs_root: str = "/sys/class/net"):
        self.interface_override = (interface or os.getenv("DRISHTI_LINK_INTERFACE", "")).strip() or None
        # Honor the existing bandwidth.yaml radio_interface setting when the
        # operator has not supplied an environment override.
        if not self.interface_override:
            try:
                import yaml
                project_root = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
                cfg_path = os.path.join(project_root, "config", "bandwidth.yaml")
                with open(cfg_path, "r", encoding="utf-8") as cfg_file:
                    cfg = yaml.safe_load(cfg_file) or {}
                configured_iface = str(((cfg.get("interfaces") or {}).get("radio_interface") or "")).strip()
                self.interface_override = configured_iface or None
            except Exception:
                self.interface_override = None
        self.peer = (os.getenv("DRISHTI_LINK_PEER", "").strip() or None)
        if not self.peer:
            esp32_url = os.getenv("DRISHTI_ESP32_URL", "http://10.247.240.238")
            self.peer = urlsplit(esp32_url).hostname
        self.peer_mac = os.getenv("DRISHTI_LINK_PEER_MAC", "").strip().lower() or None
        self.interval_s = max(0.5, float(interval_s))
        self.ping_interval_s = max(1.0, float(ping_interval_s))
        self.sysfs_root = sysfs_root
        self._lock = threading.RLock()
        self._stop = threading.Event()
        self._thread: Optional[threading.Thread] = None
        self._last_iface: Optional[str] = None
        self._last_tx: Optional[int] = None
        self._last_rx: Optional[int] = None
        self._last_t: Optional[float] = None
        self._last_ping_t = 0.0
        self._last_probe_target: Optional[str] = None
        self._ping_results: Deque[Optional[float]] = collections.deque(maxlen=30)
        self._snapshot: dict[str, Any] = {
            "available": False,
            "connected": False,
            "interface": None,
            "measurement_scope": "whole network interface; includes all processes and background traffic",
            "tx_bytes": 0,
            "rx_bytes": 0,
            "tx_rate_bps": 0.0,
            "rx_rate_bps": 0.0,
            "rssi_dbm": None,
            "signal_quality_percent": None,
            "tx_bitrate_mbps": None,
            "rx_bitrate_mbps": None,
            "wireless_mode": None,
            "wireless_station_count": 0,
            "probe_target": self.peer,
            "probe_kind": "configured_peer" if self.peer else "default_gateway",
            "gateway": None,
            "gateway_rtt_ms": None,
            "gateway_loss_percent": None,
            "qdisc": None,
            "sampled_at_s": None,
            "sample_age_s": None,
            "error": "waiting for first interface sample",
        }

    @staticmethod
    def _run(args: list[str], timeout: float = 1.0) -> str:
        try:
            p = subprocess.run(args, capture_output=True, text=True,
                               timeout=timeout, check=False)
            return p.stdout.strip() if p.returncode == 0 else ""
        except (OSError, subprocess.TimeoutExpired):
            return ""

    def _route(self) -> tuple[Optional[str], Optional[str], Optional[str], Optional[str]]:
        """Return (interface, default gateway, probe target, probe kind).

        Prefer the route to DRISHTI_LINK_PEER / DRISHTI_ESP32_URL over the
        machine's generic default route. This is important when the Pi's rover
        LAN (for example wlan0 in AP mode) is different from its internet NIC.
        """
        iface = None
        gateway = None
        if self.interface_override:
            iface = self.interface_override
            out = self._run(["ip", "-4", "route", "show", "default", "dev", iface], 0.8)
            line = out.splitlines()[0] if out else ""
            gm = re.search(r"\bvia\s+(\S+)", line)
            gateway = gm.group(1) if gm else None
        elif self.peer:
            out = self._run(["ip", "-4", "route", "get", self.peer], 0.8)
            line = out.splitlines()[0] if out else ""
            dm = re.search(r"\bdev\s+(\S+)", line)
            gm = re.search(r"\bvia\s+(\S+)", line)
            iface = dm.group(1) if dm else None
            gateway = gm.group(1) if gm else None
        if not iface:
            out = self._run(["ip", "-4", "route", "show", "default"], 0.8)
            line = out.splitlines()[0] if out else ""
            dm = re.search(r"\bdev\s+(\S+)", line)
            gm = re.search(r"\bvia\s+(\S+)", line)
            iface = dm.group(1) if dm else None
            gateway = gm.group(1) if gm else gateway
        if gateway:
            return iface, gateway, gateway, "default_gateway"
        if self.peer:
            return iface, None, self.peer, "configured_peer"
        return iface, None, None, None

    def _read_counters(self, iface: str) -> tuple[Optional[int], Optional[int], Optional[str]]:
        base = os.path.join(self.sysfs_root, iface, "statistics")
        try:
            with open(os.path.join(base, "tx_bytes"), "r", encoding="ascii") as f:
                tx = int(f.read().strip())
            with open(os.path.join(base, "rx_bytes"), "r", encoding="ascii") as f:
                rx = int(f.read().strip())
            return tx, rx, None
        except (OSError, ValueError) as exc:
            return None, None, str(exc)

    @staticmethod
    def _signal_quality(rssi: Optional[float]) -> Optional[float]:
        # Rough presentation normalisation only; not a PHY capacity estimate.
        return max(0.0, min(100.0, (rssi + 100.0) * (100.0 / 60.0))) if rssi is not None else None

    def _wireless(self, iface: str) -> tuple[Optional[float], Optional[float], Optional[float], Optional[float], Optional[str], int]:
        """Return RSSI, quality, TX/RX PHY Mbps, mode and client count.

        In station mode, `iw link` reports the associated AP. In AP mode,
        `iw station dump` reports client stations; when no MAC is pinned, the
        weakest reported client RSSI/rate is exposed as a conservative link view.
        """
        out = self._run(["iw", "dev", iface, "link"], 0.8)
        if out and "Not connected" not in out:
            signal = re.search(r"signal:\s*(-?\d+(?:\.\d+)?)\s*dBm", out, re.I)
            txrate = re.search(r"tx bitrate:\s*([\d.]+)\s*MBit/s", out, re.I)
            rxrate = re.search(r"rx bitrate:\s*([\d.]+)\s*MBit/s", out, re.I)
            rssi = float(signal.group(1)) if signal else None
            return (rssi, self._signal_quality(rssi),
                    float(txrate.group(1)) if txrate else None,
                    float(rxrate.group(1)) if rxrate else None,
                    "station", 1)

        station_out = self._run(["iw", "dev", iface, "station", "dump"], 0.8)
        blocks = re.split(r"(?=^Station\s+)", station_out, flags=re.M)
        clients = []
        for block in blocks:
            mac_match = re.search(r"^Station\s+([0-9a-f:]{17})", block, re.I | re.M)
            if not mac_match:
                continue
            mac = mac_match.group(1).lower()
            if self.peer_mac and mac != self.peer_mac:
                continue
            sm = re.search(r"^\s*signal:\s*(-?\d+(?:\.\d+)?)\s*dBm", block, re.I | re.M)
            txm = re.search(r"^\s*tx bitrate:\s*([\d.]+)\s*MBit/s", block, re.I | re.M)
            rxm = re.search(r"^\s*rx bitrate:\s*([\d.]+)\s*MBit/s", block, re.I | re.M)
            clients.append({
                "rssi": float(sm.group(1)) if sm else None,
                "tx": float(txm.group(1)) if txm else None,
                "rx": float(rxm.group(1)) if rxm else None,
            })
        if not clients:
            return None, None, None, None, None, 0
        rssis = [c["rssi"] for c in clients if c["rssi"] is not None]
        txs = [c["tx"] for c in clients if c["tx"] is not None]
        rxs = [c["rx"] for c in clients if c["rx"] is not None]
        rssi = min(rssis) if rssis else None  # weakest client for conservative AP view
        tx = min(txs) if txs else None
        rx = min(rxs) if rxs else None
        return rssi, self._signal_quality(rssi), tx, rx, "access_point", len(clients)

    def _ping(self, target: Optional[str]) -> Optional[float]:
        if not target or shutil.which("ping") is None:
            return None
        out = self._run(["ping", "-n", "-c", "1", "-W", "1", target], 1.5)
        m = re.search(r"time[=<]([\d.]+)\s*ms", out, re.I)
        return float(m.group(1)) if m else None

    def _qdisc(self, iface: str) -> Optional[str]:
        out = self._run(["tc", "qdisc", "show", "dev", iface], 0.8)
        return out or None

    def sample_once(self) -> dict[str, Any]:
        iface, gateway, probe_target, probe_kind = self._route()
        now = time.monotonic()
        wall = time.time()
        if not iface:
            snap = {
                "available": False, "connected": False, "interface": None,
                "measurement_scope": "whole network interface; includes DRISHTI, dashboard, SSH and background traffic",
                "tx_bytes": 0, "rx_bytes": 0, "tx_rate_bps": 0.0, "rx_rate_bps": 0.0,
                "rssi_dbm": None, "signal_quality_percent": None,
                "tx_bitrate_mbps": None, "rx_bitrate_mbps": None,
                "wireless_mode": None, "wireless_station_count": 0,
                "probe_target": probe_target, "probe_kind": probe_kind,
                "probe_available": bool(probe_target and shutil.which("ping")),
                "probe_reachable": None,
                "gateway": gateway, "gateway_rtt_ms": None,
                "gateway_loss_percent": None, "probe_rtt_ms": None,
                "probe_loss_percent": None, "qdisc": None,
                "sampled_at_s": wall, "sample_age_s": 0.0,
                "error": "no route interface found for link peer/default route; set DRISHTI_LINK_INTERFACE or DRISHTI_LINK_PEER",
            }
            with self._lock:
                self._snapshot = snap
            return snap

        tx, rx, read_error = self._read_counters(iface)
        tx_bps = rx_bps = 0.0
        if tx is not None and rx is not None:
            if iface == self._last_iface and self._last_t is not None and self._last_tx is not None and self._last_rx is not None:
                dt = max(1e-3, now - self._last_t)
                tx_bps = max(0.0, (tx - self._last_tx) * 8.0 / dt)
                rx_bps = max(0.0, (rx - self._last_rx) * 8.0 / dt)
            self._last_iface, self._last_tx, self._last_rx, self._last_t = iface, tx, rx, now

        rssi, quality, tx_phy, rx_phy, wireless_mode, station_count = self._wireless(iface)
        if probe_target != self._last_probe_target:
            self._ping_results.clear()
            self._last_probe_target = probe_target
            self._last_ping_t = 0.0
        if now - self._last_ping_t >= self.ping_interval_s:
            self._last_ping_t = now
            self._ping_results.append(self._ping(probe_target))
        ping_values = [v for v in self._ping_results if v is not None]
        probe_enabled = bool(probe_target and shutil.which("ping"))
        loss_pct = (100.0 * (len(self._ping_results) - len(ping_values)) / len(self._ping_results)) if self._ping_results and probe_enabled else None
        rtt = ping_values[-1] if ping_values else None
        probe_reachable = (self._ping_results[-1] is not None) if self._ping_results and probe_enabled else None
        try:
            operstate_path = os.path.join(self.sysfs_root, iface, "operstate")
            with open(operstate_path, "r", encoding="ascii") as f:
                operstate = f.read().strip()
        except OSError:
            operstate = "unknown"
        snap = {
            "available": tx is not None and rx is not None,
            "connected": operstate == "up" and probe_target is not None and (probe_reachable is not False),
            "interface": iface,
            "operstate": operstate,
            "measurement_scope": "whole network interface; includes DRISHTI, dashboard, SSH and background traffic",
            "tx_bytes": tx or 0,
            "rx_bytes": rx or 0,
            "tx_rate_bps": tx_bps,
            "rx_rate_bps": rx_bps,
            "rssi_dbm": rssi,
            "signal_quality_percent": quality,
            "tx_bitrate_mbps": tx_phy,
            "rx_bitrate_mbps": rx_phy,
            "wireless_mode": wireless_mode,
            "wireless_station_count": station_count,
            "probe_target": probe_target,
            "probe_kind": probe_kind,
            "probe_available": probe_enabled,
            "probe_reachable": probe_reachable,
            "gateway": gateway,
            # Keep legacy field names for compatibility, while exposing the
            # actual target-neutral names for the dashboard and experiment log.
            "gateway_rtt_ms": rtt,
            "gateway_loss_percent": loss_pct,
            "probe_rtt_ms": rtt,
            "probe_loss_percent": loss_pct,
            "ping_samples": len(self._ping_results),
            "qdisc": self._qdisc(iface),
            "sampled_at_s": wall,
            "sample_age_s": 0.0,
            "error": read_error,
        }
        with self._lock:
            self._snapshot = snap
        return snap

    def start(self) -> None:
        if self._thread and self._thread.is_alive():
            return
        self._stop.clear()
        self.sample_once()
        self._thread = threading.Thread(target=self._loop, name="drishti-live-link", daemon=True)
        self._thread.start()

    def _loop(self) -> None:
        # Wait first so the baseline sample from start() is not immediately
        # followed by a near-zero-interval delta (which would inflate rate).
        while not self._stop.wait(self.interval_s):
            self.sample_once()

    def stop(self) -> None:
        self._stop.set()
        if self._thread and self._thread.is_alive():
            self._thread.join(timeout=2.0)

    def snapshot(self) -> dict[str, Any]:
        with self._lock:
            result = dict(self._snapshot)
        sampled = result.get("sampled_at_s")
        result["sample_age_s"] = max(0.0, time.time() - sampled) if sampled else None
        return result


__all__ = ["LiveLinkMonitor"]
