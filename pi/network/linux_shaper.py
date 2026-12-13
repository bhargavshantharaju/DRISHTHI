"""Linux egress shaper for DRISHTI AWARE Link.

The shaper applies a TBF qdisc to the selected interface's outbound traffic.
It does not claim to cap inbound traffic or distinguish per-application C1/C2/C3
flows; those counters remain separately reported by BandwidthManager.
"""
from __future__ import annotations

import os
import re
import subprocess
from typing import Any

DEFAULT_HELPER = os.getenv("DRISHTI_TC_SHAPER_HELPER", "/usr/local/sbin/drishti-tc-shaper")
_IFACE_RE = re.compile(r"^[A-Za-z0-9_.:-]{1,15}$")


class LinuxEgressShaper:
    def __init__(self, helper: str | None = None, timeout_s: float = 3.0):
        self.helper = helper or DEFAULT_HELPER
        self.timeout_s = timeout_s
        self._last: dict[str, Any] = {
            "available": False,
            "active": False,
            "status": "not-installed",
            "interface": None,
            "direction": "egress-only",
            "rate_bps": None,
            "detail": "Linux traffic-shaper helper is not installed yet.",
        }

    def _run(self, *args: str) -> subprocess.CompletedProcess[str]:
        cmd = [self.helper, *args]
        if os.geteuid() != 0:
            cmd = ["sudo", "-n", *cmd]
        return subprocess.run(cmd, capture_output=True, text=True, timeout=self.timeout_s, check=False)

    def apply(self, interface: str, rate_bps: int, burst_bytes: int = 32768) -> dict[str, Any]:
        if not _IFACE_RE.fullmatch(interface or ""):
            return self._fail("Invalid network interface name.")
        if not os.path.exists(f"/sys/class/net/{interface}"):
            return self._fail(f"Network interface {interface} does not exist.", interface)
        if not isinstance(rate_bps, int) or not 32_000 <= rate_bps <= 100_000_000:
            return self._fail("Rate must be between 32 kbps and 100 Mbps.", interface)
        burst_bytes = max(4096, min(1_048_576, int(burst_bytes)))
        try:
            result = self._run("apply", interface, str(rate_bps), str(burst_bytes))
        except (OSError, subprocess.TimeoutExpired) as exc:
            return self._fail(f"Could not execute traffic shaper: {exc}", interface)
        if result.returncode != 0:
            detail = (result.stderr or result.stdout or f"helper exited {result.returncode}").strip()
            return self._fail(detail, interface)
        self._last = {
            "available": True,
            "active": True,
            "status": "applied",
            "interface": interface,
            "direction": "egress-only",
            "rate_bps": rate_bps,
            "burst_bytes": burst_bytes,
            "detail": (result.stdout or "Egress shaping applied.").strip(),
        }
        return dict(self._last)

    def clear(self, interface: str) -> dict[str, Any]:
        if not _IFACE_RE.fullmatch(interface or ""):
            return self._fail("Invalid network interface name.")
        if not os.path.exists(f"/sys/class/net/{interface}"):
            return self._fail(f"Network interface {interface} does not exist.", interface)
        try:
            result = self._run("clear", interface)
        except (OSError, subprocess.TimeoutExpired) as exc:
            return self._fail(f"Could not clear traffic shaper: {exc}", interface)
        if result.returncode != 0:
            detail = (result.stderr or result.stdout or f"helper exited {result.returncode}").strip()
            return self._fail(detail, interface)
        self._last = {
            "available": True,
            "active": False,
            "status": "cleared",
            "interface": interface,
            "direction": "egress-only",
            "rate_bps": None,
            "detail": (result.stdout or "Egress shaping cleared.").strip(),
        }
        return dict(self._last)

    def status(self) -> dict[str, Any]:
        if not os.path.isfile(self.helper) or not os.access(self.helper, os.X_OK):
            return dict(self._last)
        result = dict(self._last)
        result["available"] = True
        if result.get("status") == "not-installed":
            result["status"] = "ready"
            result["detail"] = "Helper installed. Select a profile to apply outbound shaping."
        return result

    def _fail(self, detail: str, interface: str | None = None) -> dict[str, Any]:
        self._last = {
            "available": os.path.isfile(self.helper),
            "active": False,
            "status": "error",
            "interface": interface,
            "direction": "egress-only",
            "rate_bps": None,
            "detail": str(detail)[:1000],
        }
        return dict(self._last)


__all__ = ["LinuxEgressShaper"]
