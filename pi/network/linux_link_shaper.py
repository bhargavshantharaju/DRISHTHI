"""Narrow, validated wrapper around the privileged DRISHTI tc helper."""
from __future__ import annotations

import os
import re
import subprocess
from pathlib import Path

# The installer places this root-owned helper outside the user-writable repo.
DEFAULT_HELPER = Path("/usr/local/sbin/drishti-tc-shaper")


def apply_egress_cap(interface: str, cap_bps: int) -> dict:
    if not re.fullmatch(r"[A-Za-z0-9_.:-]{1,15}", str(interface or "")):
        return {"ok": False, "error": "invalid network interface name"}
    try:
        cap = int(cap_bps)
    except (TypeError, ValueError):
        return {"ok": False, "error": "invalid bandwidth cap"}
    if cap not in {250_000, 500_000, 750_000, 1_000_000}:
        return {"ok": False, "error": "profile cap is not in the supported allowlist"}

    helper = Path(os.getenv("DRISHTI_TC_SHAPER_PATH", str(DEFAULT_HELPER)))
    if not helper.is_file():
        return {"ok": False, "error": f"traffic-control helper is missing: {helper}"}
    # 100 ms token burst; cap burst to a sensible range. TBF's burst is BYTES.
    burst_bytes = max(4096, min(65536, int((cap / 8.0) * 0.1)))
    try:
        p = subprocess.run(
            ["sudo", "-n", str(helper), "apply", interface, str(cap), str(burst_bytes)],
            capture_output=True, text=True, timeout=8.0, check=False,
        )
    except (OSError, subprocess.TimeoutExpired) as exc:
        return {"ok": False, "error": str(exc)}
    if p.returncode != 0:
        message = (p.stderr or p.stdout or "traffic-control helper failed").strip()
        if "password" in message.lower() or "not allowed" in message.lower():
            message += "; run the installer with sudo to install the restricted sudoers rule"
        return {"ok": False, "error": message, "returncode": p.returncode}
    return {
        "ok": True,
        "interface": interface,
        "cap_bps": cap,
        "burst_bytes": burst_bytes,
        "scope": "Pi egress/TX on this network interface; RX is monitored, not shaped",
        "qdisc_output": p.stdout.strip(),
    }


def clear_egress_cap(interface: str) -> dict:
    if not re.fullmatch(r"[A-Za-z0-9_.:-]{1,15}", str(interface or "")):
        return {"ok": False, "error": "invalid network interface name"}
    helper = Path(os.getenv("DRISHTI_TC_SHAPER_PATH", str(DEFAULT_HELPER)))
    try:
        p = subprocess.run(["sudo", "-n", str(helper), "clear", interface],
                           capture_output=True, text=True, timeout=8.0, check=False)
    except (OSError, subprocess.TimeoutExpired) as exc:
        return {"ok": False, "error": str(exc)}
    return {"ok": p.returncode == 0, "error": p.stderr.strip() if p.returncode else None,
            "qdisc_output": p.stdout.strip()}


__all__ = ["apply_egress_cap", "clear_egress_cap"]
