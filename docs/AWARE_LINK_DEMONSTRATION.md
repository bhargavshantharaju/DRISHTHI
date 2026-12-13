# DRISHTI — AWARE Link Demonstration

STARFORGE 2026, HW-1: Bandwidth-Capped Teleoperation.
Exact live demonstration sequence for the judge.

Prerequisites (hardware state):
- Pi booted, Debian 13, `.venv` active, `run-api.sh` (or systemd service) running.
- DRISHTI_ROVER_MOTION_ENABLED=0 (motion software-locked; never changed during demo).
- ESP32 at 10.247.240.238, firmware DRISHTI-ESP32-WIFI-NOGNSS-1.0, Wi-Fi connected.
- YDLIDAR X2 on /dev/ttyUSB0 (real), USB camera on /dev/video0 (real).
- Motor driver replacement pending — motor outputs remain disabled throughout.

The dashboard is at `http://<pi>:8000/dashboard`. No motor drive commands are sent
during the demonstration.

## Demonstration sequence

1. **Turn on Pi.** Confirm `run-api.sh` / systemd service starts FastAPI on
   `0.0.0.0:8000`. Perception starts automatically (no manual POST required).
   `GET /api/v1/system/health` → `running: true`, `lidar_mode: real`,
   `camera_mode: real`, `detection_loaded: true`.

2. **Turn on rover electronics.** Confirm ESP32 connection.
   `GET /api/v1/rover/status` → `connected: true`, `motion_enabled: false`,
   `armed: false`, `safety_latched: true`, `estop_active: true`,
   `motor_outputs_enabled: false`, RSSI ≈ −49 to −59 dBm. Dashboard rover
   controller shows "ESP32 ONLINE", "SOFTWARE LOCKED", IMU values live
   (roll/pitch/accel/gyro/temp).

3. **Confirm LiDAR scanning.** Dashboard LiDAR radar shows 36 sectors,
   real point cloud, nearest obstacle. `lidar.health.scan_freq_hz ≈ 10.5 Hz`.

4. **Confirm camera and detection.** Dashboard front camera renders live MJPEG
   video with detection bounding boxes. `camera.fps_capture ≈ 10–13 FPS`,
   `detection_fps ≈ 4–5 FPS`, inference ≈ 220–260 ms. Detected-object table
   populates with class, confidence, track ID. LiDAR distance shows "dist
   unavailable" (fusion uncalibrated) — honest, not fabricated.

5. **Show the live dashboard.** All panels render: camera, LiDAR radar,
   occupancy map (actual occupied/free cells), object table, sensor fusion
   (uncalibrated), navigation, performance charts (real measurements),
   system health, event log, bandwidth panel. GNSS reads "NOT FITTED". Rover
   controller below the perception workspace, not floating.

6. **Select 1 Mbps (normal profile).** Dashboard AWARE Link selector → Apply.
   `POST /api/v1/system/bandwidth/profile {"profile":"normal"}` → cap 1,000,000 bps,
   enforcement mode, measurement-only=false. Bandwidth panel shows cap,
   measured uplink/downlink, utilisation, remaining budget, prediction,
   congestion risk, confidence, active video settings.

7. **Show actual measurement.** Poll `GET /api/v1/system/bandwidth` at 1 Hz;
   measured goodput appears. Prediction state shows measured goodput,
   available capacity, congestion risk, confidence, explanation ("stable").
   Degradation state = NORMAL.

8. **Select 750 kbps (balanced).** Apply → cap 750,000 bps. Bandwidth panel and
   prediction update. Video settings remain/adapt according to predicted
   utilisation. Log an adaptation event (profile_applied).

9. **Select 500 kbps (degraded).** Apply → cap 500,000 bps. Show further
   predicted utilisation change and video settings (medium → lower rung if
   utilisation approaches threshold). Degradation state may move to DEGRADED
   if risk/utilisation crosses thresholds.

10. **Select 250 kbps (emergency).** Apply → cap 250,000 bps. Show
    emergency-awareness mode: lowest video settings (320×240 @ 0.5–2 FPS,
    q25), prediction shows reduced available capacity, degradation state
    reflects congestion risk. Essential LiDAR + telemetry preserved.

11. **Restore 1 Mbps.** Apply → cap 1,000,000 bps. Show gradual recovery:
    video quality steps back up only after a stable dwell period, not
    immediately. Log every transition.

12. **Show AWARE Proof experiment logs.** Start an experiment run
    (`POST /api/v1/experiment/start`), exercise the profile sequence, end it
    (`POST /api/v1/experiment/end`), export JSON/CSV
    (`GET /api/v1/experiment/export/{run_id}?format=json|csv`). The CSV/JSON
    records run ID, cap, per-sample uplink/downlink/utilisation, congestion
    risk, video settings, degradation state, and adaptation events — measured
    outcomes for all four profiles.

## What the judge should observe

- Profile selection changes the actual cap (enforcement mode toggles), not just
  display text.
- Measured traffic is reported against the configured cap (utilisation %
  and budget remaining).
- Video adapts gradually (resolution/FPS/quality) before a predicted cap
  violation; downward faster than upward; logged with reasons.
- C1 (E-stop/STOP/drive) and C2 (LiDAR/IMU/health) traffic preserved under all
  profiles.
- Fusion reports `calibrated: false` honestly; no fabricated LiDAR distances.
- GNSS reads `NOT FITTED` (not a sensor failure).
- Motor outputs remain disabled at all times; no automatic arming or movement.

## Notes

- The four profiles are internal stress-test values, not official STARFORGE
  limits. The real competition cap must be configured in
  `config/bandwidth.yaml` (`budget.cap_bps`) after organiser confirmation.
- CPU ≈ 60% RAM, Pi 5 temperature ≈ 50–52 °C during live perception.
