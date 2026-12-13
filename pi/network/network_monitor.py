"""DRISHTI network monitor.

DRISHTI application accounting plus live Linux network-interface measurement.

Separates:
  1. Application payload/framing counters recorded by DRISHTI send paths.
  2. Aggregate interface TX/RX bytes from Linux kernel counters, including all
     processes and host traffic on the selected NIC.
  3. Internal Pi<->ESP32 USB serial bandwidth, kept separate from Wi-Fi.

Interface rates, Wi-Fi link information and gateway probe results are not
interchangeable with application payload counters. The UI labels each basis.

Rolling windows (1s, 5s, 60s) are kept for rate estimation.

See docs/PROBLEM_STATEMENT_TRACEABILITY.md (R15, R17).
"""

from __future__ import annotations

import collections
import os
import re
import subprocess
import threading
import time
from dataclasses import dataclass, field
from typing import Deque, Dict, List, Optional

PROJECT_ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
if PROJECT_ROOT not in __import__("sys").path:
    __import__("sys").path.insert(0, PROJECT_ROOT)

DEFAULT_SERIAL_DEVICE = ""

WINDOWS_S = (1.0, 5.0, 60.0)

DIRECTION_UPLINK = "uplink"      # Pi -> ground station
DIRECTION_DOWNLINK = "downlink"  # ground station -> Pi


@dataclass
class Sample:
    """A single bandwidth sample at a point in time."""
    t_ms: float
    bytes_count: int


class WindowedRate:
    """Tracks bytes over rolling time windows to estimate rates."""

    def __init__(self, windows_s: tuple = WINDOWS_S):
        self.windows_s = windows_s
        self._samples: Dict[float, Deque[Sample]] = {w: collections.deque() for w in windows_s}
        self._lock = threading.RLock()
        self.total_bytes: int = 0
        self.total_messages: int = 0

    def add(self, bytes_count: int, now_ms: Optional[float] = None) -> None:
        if now_ms is None:
            now_ms = time.time() * 1000.0
        with self._lock:
            self.total_bytes += bytes_count
            self.total_messages += 1
            for w in self.windows_s:
                dq = self._samples[w]
                dq.append(Sample(now_ms, bytes_count))
                cutoff = now_ms - w * 1000.0
                while dq and dq[0].t_ms < cutoff:
                    dq.popleft()

    def rate_bps(self, window_s: float, now_ms: Optional[float] = None) -> float:
        """Bytes per second over the given window."""
        if now_ms is None:
            now_ms = time.time() * 1000.0
        with self._lock:
            dq = self._samples.get(window_s)
            if not dq:
                return 0.0
            cutoff = now_ms - window_s * 1000.0
            # Drop expired (without mutating the stored deque beyond what add
            # already does; here we just compute over in-window samples).
            total = 0
            count = 0
            for s in dq:
                if s.t_ms >= cutoff:
                    total += s.bytes_count
                    count += 1
            if window_s <= 0 or count == 0:
                return 0.0
            return total / window_s

    def snapshot(self, now_ms: Optional[float] = None) -> Dict:
        if now_ms is None:
            now_ms = time.time() * 1000.0
        with self._lock:
            return {
                "total_bytes": self.total_bytes,
                "total_messages": self.total_messages,
                "rates_bps": {
                    f"{int(w)}s": self.rate_bps(w, now_ms)
                    for w in self.windows_s
                },
            }


class LinkStats:
    """Aggregated stats for a single link direction."""

    def __init__(self, name: str):
        self.name = name
        self.rate = WindowedRate()
        self.payload_bytes: int = 0
        self.total_bytes: int = 0
        self.messages: int = 0
        self.dropped: int = 0
        self.sequence_gaps: int = 0
        self.last_seq: Optional[int] = None
        self.last_msg_ms: Optional[float] = None
        self.rtt_samples: Deque[float] = collections.deque(maxlen=100)
        self._lock = threading.Lock()

    def record_sent(self, bytes_count: int, payload_bytes: int,
                    seq: Optional[int], now_ms: float) -> None:
        with self._lock:
            self.rate.add(bytes_count, now_ms)
            self.payload_bytes += payload_bytes
            self.total_bytes += bytes_count
            self.messages += 1
            self.last_msg_ms = now_ms
            if seq is not None:
                if self.last_seq is not None and seq != self.last_seq + 1:
                    self.sequence_gaps += 1
                self.last_seq = seq

    def record_dropped(self, bytes_count: int) -> None:
        with self._lock:
            self.dropped += 1

    def record_rtt(self, rtt_ms: float) -> None:
        with self._lock:
            self.rtt_samples.append(rtt_ms)

    def snapshot(self, now_ms: float) -> Dict:
        with self._lock:
            rate_snap = self.rate.snapshot(now_ms)
            avg_rtt = None
            if self.rtt_samples:
                avg_rtt = sum(self.rtt_samples) / len(self.rtt_samples)
            return {
                "name": self.name,
                "payload_bytes": self.payload_bytes,
                "total_bytes": self.total_bytes,
                "messages": self.messages,
                "dropped": self.dropped,
                "sequence_gaps": self.sequence_gaps,
                "last_msg_ms": self.last_msg_ms,
                "avg_rtt_ms": avg_rtt,
                "rates_bps": rate_snap["rates_bps"],
            }


class NetworkMonitor:
    """Monitors network and serial bandwidth for the teleoperation link.

    Tracks two independent links:
      - radio: the constrained ground-station link (uplink/downlink).
      - serial: internal Pi<->ESP32 link (accounted separately).
    """

    def __init__(self, serial_device: Optional[str] = None):
        self.serial_device = serial_device or DEFAULT_SERIAL_DEVICE
        self._lock = threading.RLock()

        # Radio link (constrained).
        self.radio_up = LinkStats("radio_uplink")
        self.radio_down = LinkStats("radio_downlink")

        # Serial link (internal, separate accounting).
        self.serial_up = LinkStats("serial_uplink")   # ESP32 -> Pi
        self.serial_down = LinkStats("serial_downlink")  # Pi -> ESP32

        self.start_time_ms = time.time() * 1000.0
        self.interface_monitor = LiveInterfaceMonitor()

    def start_live_sampling(self) -> None:
        """Start background sampling of the actual Linux network interface."""
        self.interface_monitor.start()

    def stop_live_sampling(self) -> None:
        self.interface_monitor.stop()

    # ------------------------------------------------------------------ #
    # Radio link recording
    # ------------------------------------------------------------------ #

    def record_radio_sent(self, bytes_count: int, payload_bytes: int,
                          seq: Optional[int] = None,
                          now_ms: Optional[float] = None) -> None:
        if now_ms is None:
            now_ms = time.time() * 1000.0
        with self._lock:
            self.radio_up.record_sent(bytes_count, payload_bytes, seq, now_ms)

    def record_radio_received(self, bytes_count: int, payload_bytes: int,
                              seq: Optional[int] = None,
                              now_ms: Optional[float] = None) -> None:
        if now_ms is None:
            now_ms = time.time() * 1000.0
        with self._lock:
            self.radio_down.record_sent(bytes_count, payload_bytes, seq, now_ms)

    def record_radio_dropped(self, bytes_count: int, direction: str = "uplink") -> None:
        with self._lock:
            link = self.radio_up if direction == DIRECTION_UPLINK else self.radio_down
            link.record_dropped(bytes_count)

    def record_rtt(self, rtt_ms: float) -> None:
        with self._lock:
            self.radio_up.record_rtt(rtt_ms)
            self.radio_down.record_rtt(rtt_ms)

    # ------------------------------------------------------------------ #
    # Serial link recording
    # ------------------------------------------------------------------ #

    def record_serial_sent(self, bytes_count: int, payload_bytes: int,
                           seq: Optional[int] = None,
                           now_ms: Optional[float] = None) -> None:
        if now_ms is None:
            now_ms = time.time() * 1000.0
        with self._lock:
            self.serial_down.record_sent(bytes_count, payload_bytes, seq, now_ms)

    def record_serial_received(self, bytes_count: int, payload_bytes: int,
                               seq: Optional[int] = None,
                               now_ms: Optional[float] = None) -> None:
        if now_ms is None:
            now_ms = time.time() * 1000.0
        with self._lock:
            self.serial_up.record_sent(bytes_count, payload_bytes, seq, now_ms)

    # ------------------------------------------------------------------ #
    # Snapshots
    # ------------------------------------------------------------------ #

    def snapshot(self) -> Dict:
        now_ms = time.time() * 1000.0
        elapsed_s = (now_ms - self.start_time_ms) / 1000.0
        if elapsed_s <= 0:
            elapsed_s = 1e-6

        with self._lock:
            up = self.radio_up.snapshot(now_ms)
            down = self.radio_down.snapshot(now_ms)
            ser_up = self.serial_up.snapshot(now_ms)
            ser_down = self.serial_down.snapshot(now_ms)

        total_radio_bytes = up["total_bytes"] + down["total_bytes"]
        total_radio_payload = up["payload_bytes"] + down["payload_bytes"]
        total_serial_bytes = ser_up["total_bytes"] + ser_down["total_bytes"]

        return {
            "elapsed_s": elapsed_s,
            "radio": {
                "uplink": up,
                "downlink": down,
                "total_bytes": total_radio_bytes,
                "total_payload_bytes": total_radio_payload,
                "rate_bps": (total_radio_bytes * 8.0 / elapsed_s),
                "payload_rate_bps": (total_radio_payload * 8.0 / elapsed_s),
            },
            "serial": {
                "uplink": ser_up,
                "downlink": ser_down,
                "total_bytes": total_serial_bytes,
                "rate_bps": (total_serial_bytes * 8.0 / elapsed_s),
            },
            "combined_rate_bps": ((total_radio_bytes + total_serial_bytes) * 8.0 / elapsed_s),
            # Kernel interface counters include all system traffic on this NIC;
            # keep these separate from application-level DRISHTI byte counters.
            "interface": self.interface_monitor.snapshot(),
        }


class LiveInterfaceMonitor:
    """Samples real NIC byte counters, Wi-Fi link state and gateway latency.

    TX/RX are measured from /sys/class/net statistics and include all traffic
    on the selected interface, not just DRISHTI application payload. RSSI and
    PHY bitrate are read from `iw` when the interface is wireless.
    """

    def __init__(self, interface: Optional[str] = None, probe_host: Optional[str] = None,
                 interval_s: float = 1.0):
        self.interface = interface or os.getenv("DRISHTI_RADIO_INTERFACE") or self._detect_interface()
        self.probe_host = probe_host or os.getenv("DRISHTI_LINK_PROBE_HOST") or self._detect_gateway()
        self.interval_s = max(0.5, float(interval_s))
        self._lock = threading.RLock()
        self._stop = threading.Event()
        self._thread: Optional[threading.Thread] = None
        self._last_tx: Optional[int] = None
        self._last_rx: Optional[int] = None
        self._last_t: Optional[float] = None
        self._last_radio_read = 0.0
        self._last_probe = 0.0
        self._rtt_samples: Deque[float] = collections.deque(maxlen=30)
        self._loss_samples: Deque[float] = collections.deque(maxlen=30)
        self._state: Dict = {
            "name": self.interface, "kind": self._interface_kind(), "operstate": None,
            "tx_bytes": 0, "rx_bytes": 0, "tx_bps": None, "rx_bps": None,
            "signal_dbm": None, "tx_bitrate_mbps": None, "rx_bitrate_mbps": None,
            "rtt_ms": None, "packet_loss_pct": None, "probe_host": self.probe_host,
            "sampled_at_s": None, "measurement": "linux kernel interface byte counters; all traffic on this interface",
        }

    @staticmethod
    def _default_route() -> tuple[Optional[str], Optional[str]]:
        # Prefer iproute2, then parse /proc/net/route (little-endian gateway).
        try:
            out = subprocess.run(["ip", "-4", "route", "get", "1.1.1.1"],
                                 capture_output=True, text=True, timeout=0.5, check=False).stdout
            fields = out.split()
            iface = fields[fields.index("dev") + 1] if "dev" in fields else None
            try:
                gateway = fields[fields.index("via") + 1] if "via" in fields else None
            except (ValueError, IndexError):
                gateway = None
            if iface:
                return iface, gateway
        except Exception:
            pass
        try:
            with open("/proc/net/route", encoding="ascii") as f:
                next(f, None)
                for line in f:
                    parts = line.split()
                    if len(parts) >= 3 and parts[1] == "00000000":
                        raw = bytes.fromhex(parts[2])
                        return parts[0], ".".join(str(x) for x in raw[::-1])
        except Exception:
            pass
        return None, None

    @classmethod
    def _detect_interface(cls) -> Optional[str]:
        iface, _ = cls._default_route()
        if iface and os.path.isdir(f"/sys/class/net/{iface}"):
            return iface
        if os.path.isdir("/sys/class/net/wlan0"):
            return "wlan0"
        return None

    @classmethod
    def _detect_gateway(cls) -> Optional[str]:
        _, gateway = cls._default_route()
        return gateway

    def _interface_kind(self) -> str:
        if not self.interface:
            return "unavailable"
        return "wireless" if (os.path.isdir(f"/sys/class/net/{self.interface}/wireless")
                               or self.interface in self._proc_wireless_names()) else "wired-or-unknown"

    @staticmethod
    def _proc_wireless_names() -> set[str]:
        names: set[str] = set()
        try:
            with open("/proc/net/wireless", encoding="ascii") as f:
                for line in list(f)[2:]:
                    if ":" in line:
                        names.add(line.split(":", 1)[0].strip())
        except Exception:
            pass
        return names

    def start(self) -> None:
        if self._thread and self._thread.is_alive():
            return
        self._stop.clear()
        self._thread = threading.Thread(target=self._run, name="drishti-link-monitor", daemon=True)
        self._thread.start()

    def stop(self) -> None:
        self._stop.set()
        if self._thread and self._thread.is_alive():
            self._thread.join(timeout=1.5)

    @staticmethod
    def _read_int(path: str) -> Optional[int]:
        try:
            with open(path, encoding="ascii") as f:
                return int(f.read().strip())
        except (OSError, ValueError):
            return None

    def _read_wireless(self, now: float) -> dict:
        if not self.interface or self._interface_kind() != "wireless":
            return {"signal_dbm": None, "tx_bitrate_mbps": None, "rx_bitrate_mbps": None}
        if now - self._last_radio_read < 2.0:
            with self._lock:
                return {k: self._state.get(k) for k in ("signal_dbm", "tx_bitrate_mbps", "rx_bitrate_mbps")}
        self._last_radio_read = now
        signal = tx_rate = rx_rate = None
        try:
            out = subprocess.run(["iw", "dev", self.interface, "link"],
                                 capture_output=True, text=True, timeout=0.8, check=False).stdout
            m = re.search(r"signal:\s*(-?\d+)\s*dBm", out, re.I)
            if m:
                signal = float(m.group(1))
            m = re.search(r"tx bitrate:\s*([0-9.]+)\s*([GMK]?Bit/s)", out, re.I)
            if m:
                tx_rate = self._to_mbps(float(m.group(1)), m.group(2))
            m = re.search(r"rx bitrate:\s*([0-9.]+)\s*([GMK]?Bit/s)", out, re.I)
            if m:
                rx_rate = self._to_mbps(float(m.group(1)), m.group(2))
        except (OSError, subprocess.TimeoutExpired):
            pass
        return {"signal_dbm": signal, "tx_bitrate_mbps": tx_rate, "rx_bitrate_mbps": rx_rate}

    @staticmethod
    def _to_mbps(value: float, unit: str) -> float:
        u = unit.lower()
        if u.startswith("g"):
            return value * 1000.0
        if u.startswith("k"):
            return value / 1000.0
        return value

    def _probe(self, now: float) -> None:
        if not self.probe_host or now - self._last_probe < 2.0:
            return
        self._last_probe = now
        rtt = None
        success = False
        try:
            result = subprocess.run(["ping", "-n", "-c", "1", "-W", "1", self.probe_host],
                                    capture_output=True, text=True, timeout=1.4, check=False)
            success = result.returncode == 0
            if success:
                m = re.search(r"time[=<]([0-9.]+)\s*ms", result.stdout + result.stderr, re.I)
                if m:
                    rtt = float(m.group(1))
        except (OSError, subprocess.TimeoutExpired):
            success = False
        with self._lock:
            self._loss_samples.append(0.0 if success else 100.0)
            if rtt is not None:
                self._rtt_samples.append(rtt)
            self._state["rtt_ms"] = (sum(self._rtt_samples) / len(self._rtt_samples)) if self._rtt_samples else None
            self._state["packet_loss_pct"] = (sum(self._loss_samples) / len(self._loss_samples)) if self._loss_samples else None

    def sample_once(self) -> dict:
        now = time.monotonic()
        tx = self._read_int(f"/sys/class/net/{self.interface}/statistics/tx_bytes") if self.interface else None
        rx = self._read_int(f"/sys/class/net/{self.interface}/statistics/rx_bytes") if self.interface else None
        tx_bps = rx_bps = None
        if tx is not None and rx is not None:
            if self._last_t is not None and self._last_tx is not None and self._last_rx is not None:
                dt = max(1e-3, now - self._last_t)
                tx_bps = max(0.0, (tx - self._last_tx) * 8.0 / dt)
                rx_bps = max(0.0, (rx - self._last_rx) * 8.0 / dt)
            self._last_tx, self._last_rx, self._last_t = tx, rx, now
        wireless = self._read_wireless(now)
        self._probe(now)
        operstate = None
        if self.interface:
            try:
                with open(f"/sys/class/net/{self.interface}/operstate", encoding="ascii") as f:
                    operstate = f.read().strip()
            except OSError:
                pass
        with self._lock:
            self._state.update({
                "name": self.interface, "kind": self._interface_kind(), "operstate": operstate,
                "tx_bytes": tx, "rx_bytes": rx, "tx_bps": tx_bps, "rx_bps": rx_bps,
                **wireless, "sampled_at_s": time.time(), "probe_host": self.probe_host,
            })
            return dict(self._state)

    def _run(self) -> None:
        while not self._stop.is_set():
            try:
                self.sample_once()
            except Exception:
                pass
            self._stop.wait(self.interval_s)

    def snapshot(self) -> Dict:
        with self._lock:
            return dict(self._state)


__all__ = ["NetworkMonitor", "LiveInterfaceMonitor", "LinkStats", "WindowedRate", "Sample",
           "DIRECTION_UPLINK", "DIRECTION_DOWNLINK"]