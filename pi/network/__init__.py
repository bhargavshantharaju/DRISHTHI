"""DRISHTI network and bandwidth-management package.

Implements bandwidth-capped assisted teleoperation:
- BandwidthManager: token-bucket rate control with priority classes.
- NetworkMonitor: application-level byte/rate measurement.

The official STARFORGE 2026 HW-1 bandwidth cap is not documented in this
repository. All numerical limits in config/bandwidth.yaml are placeholders
intended to be replaced by the operator. The system runs in measurement-only
mode until the official cap is supplied.

See docs/PROBLEM_STATEMENT_TRACEABILITY.md.
"""
