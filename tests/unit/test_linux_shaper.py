"""Input validation tests for the optional Linux egress shaper."""
from pi.network.linux_shaper import LinuxEgressShaper


def test_rejects_invalid_interface_name():
    result = LinuxEgressShaper(helper="/not/installed").apply("bad iface", 250_000)
    assert result["status"] == "error"
    assert result["active"] is False


def test_rejects_rate_outside_supported_range():
    result = LinuxEgressShaper(helper="/not/installed").apply("lo", 1000)
    assert result["status"] == "error"
    assert "32 kbps" in result["detail"]
