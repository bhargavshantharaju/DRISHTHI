# DRISHTI — AWARE Link Architecture

STARFORGE 2026, HW-1: Bandwidth-Capped Teleoperation.
Applies to: `pi/network/bandwidth_manager.py`, `pi/network/predictive_control.py`,
`pi/network/experiment_recorder.py`, `pi/api/perception_api.py`,
`dashboard/index.html`, `config/bandwidth.yaml`.

## 1. Purpose

AWARE Link is the bandwidth-capped teleoperation layer for the DRISHTI rover.
It measures real link traffic, enforces a configurable bandwidth cap, prioritises
traffic, predicts near-term congestion, and adapts video *before* a cap
violation occurs — while always preserving control (C1) and essential telemetry
(C2).

## 2. Traffic classes (C1 / C2 / C3)

The existing nine detailed priority classes are mapped onto three traffic
classes. `CLASS_TO_TRAFFIC_CLASS` in `pi/network/predictive_control.py` defines
the mapping:

| Traffic class | Detailed classes | Treatment |
|---|---|---|
| **C1 CONTROL AND SAFETY** | safety, command | Reserved first. E-stop, drive commands, watchdog, safety status. Never suppressed by telemetry or video. E-stop bypasses the bandwidth check entirely (safety path). |
| **C2 ESSENTIAL TELEMETRY** | obstacle, health, detection, gnss, map | Reserved after C1. 36-sector LiDAR, rover state, IMU, health, object detections, compact map summaries. |
| **C3 VIDEO** | preview | Receives the remaining budget. Adaptive MJPEG preview (resolution / FPS / JPEG quality). |
| *(shed first)* | debug | Debug/diagnostic traffic; suppressed first under load. |

Safety traffic is never suppressed by ordinary telemetry bandwidth controls.
The E-stop and safety latch pathways are independent of the token bucket.

## 3. Real traffic measurement

Traffic is measured at the application layer (bytes counted at the source of
truth when `try_send()` / `record_*_sent()` are called), separated into:

- **uplink** (Pi -> ground station): telemetry, preview, detections, map.
- **downlink** (ground station -> Pi): drive commands.
- **serial** (Pi <-> ESP32): drive command frames accounted separately, not
  mixed with the radio-link budget.

`NetworkMonitor` keeps rolling 1s/5s/60s windows of bytes + messages per link
direction, plus RTT samples. `bandwidth_manager.get_stats()` reports:

- cap_bps, burst_bps, measurement_only flag
- total/payload bytes and messages
- total rate (Bps), utilisation %, budget remaining (bps)
- per-class bytes/messages/dropped/deferred, rate, tokens
- per-direction payload vs total bytes

The official competition measurement policy (interface, overhead, aggregate vs
directional) is not yet known; `config/bandwidth.yaml` `interfaces.radio_interface`
and `budget` are the placeholders to configure after organiser confirmation.

## 4. Token-bucket enforcement

`BandwidthManager` holds one `TokenBucket` per priority class. `try_send()`
admits a send only if the class bucket has sufficient tokens; otherwise the
send is deferred (counted) or dropped (if suppressed). Tokens refill at
`max_bps` up to a burst capacity of `burst_bps` bytes.

With `cap_bps == 0` the system runs in **measurement-only mode**: traffic is
measured and reported but no cap is enforced. This is the default until the
operator configures the real competition cap in `config/bandwidth.yaml`
(`budget.cap_bps`).

Application-level sender-side rate limiting is implemented. Network-level
shaping (`tc`/HTB/TBF/CAKE/IFB) is NOT applied automatically — the operator
must explicitly install any egress/ingress qdisc, using reversible, dry-runnable
scripts, restricted to the selected interface, with a clear/restore operation.

## 5. Demo bandwidth profiles

Four internal stress-test profiles (NOT official STARFORGE limits):

| Profile | Label | cap_bps | burst_bps | Intent |
|---|---|---|---|---|
| normal | 1 Mbps | 1,000,000 | 1,200,000 | Highest validated video profile |
| balanced | 750 kbps | 750,000 | 900,000 | Moderate bitrate and FPS |
| degraded | 500 kbps | 500,000 | 600,000 | Reduce bitrate, then quality/resolution/FPS |
| emergency | 250 kbps | 250,000 | 300,000 | Lowest practical video demand; periodic snapshots |

The dashboard exposes an "AWARE Link bandwidth profile" selector with these four
profiles plus an "Apply Demo Profile" button. Selecting a profile calls
`POST /api/v1/system/bandwidth/profile` which updates `cap_bps`, rebuilds the
per-class token buckets, and logs an adaptation event.

## 6. Predictive bandwidth estimation

`LinkEstimator` (`pi/network/predictive_control.py`) consumes timestamped
rolling measurements:

- uplink/downlink bytes per second (from `NetworkMonitor` 1s rate)
- RTT, packet loss, Wi-Fi RSSI, send-queue bytes
- recent bandwidth-profile changes

It produces (every bandwidth poll, ~1 Hz):

- **measured goodput** (EWMA-smoothed uplink bps)
- **throughput trend** (short-term linear regression, bps/s)
- **congestion risk** (0..1) from RTT growth, loss, queue growth, weak RSSI
- **available capacity** = cap − measured goodput − congestion penalty
- **predicted capacity** = available + trend × forecast horizon (1–3 s)
- **predicted utilisation %**, **confidence** (samples + stability + risk)
- **stale** flag when measurements are older than 5 s

Measured current traffic is never treated as maximum link capacity. The output
is a conservative lower-bound estimate. When confidence is low the controller
falls back to conservative reactive control.

## 7. Predictive video controller

`PredictiveVideoController` adapts the *network* MJPEG preview (not local
capture or object detection). Adaptation dimensions:

- output resolution (640×480 → 480×360 → 320×240 → 320×240 low-FPS → snapshot)
- network-stream FPS (10 → 7 → 5 → 2 → 0.5)
- JPEG quality (45 → 40 → 35 → 25 → 30)

Control logic with thresholds (warning 70%, critical 85%), hysteresis, minimum
dwell time, downward-faster-than-upward recovery, and confidence-aware
decisions:

- predicted utilisation ≥ critical → step down one or more ladder rungs
- between warning and critical → hold
- below warning for a stable dwell period → step up one rung (gradual)
- low confidence / stale / measurement-only → conservative hold; step down only
  if still critical

Every transition is logged with reason (`adaptation_events` in bandwidth stats,
and to the experiment recorder when a run is active). Local camera capture
(12.6 FPS) and object detection (~5 FPS / ~243 ms) continue at full quality;
only the network preview is throttled.

## 8. Degradation state machine

`DegradationStateMachine` with four states:

| State | Meaning |
|---|---|
| NORMAL | Healthy link, sensors OK, bandwidth below warning |
| DEGRADED | Predicted capacity falling or link quality deteriorating (risk ≥ 0.3 or utilisation ≥ 70%) |
| VIDEO-LOST | Video unavailable or stale (> 5 s); control + LiDAR preserved |
| LINK-LOST | Control/safety link unavailable → STOP requested, ESP32 watchdog authoritative, no auto-resume |

Transitions are logged with timestamp and reason. Evaluated on each bandwidth
poll from prediction + video health + link health + control health.

## 9. Safety behaviour

- `DRISHTI_ROVER_MOTION_ENABLED=0` (enforced by `run-api.sh` and the systemd
  service). Motion is software-locked.
- ESP32 starts `armed:false, safety_latched:true, estop_active:true,
  motor_outputs_enabled:false`. Firmware is NOT modified or reflashed.
- No automatic arming, no automatic drive, no automatic E-stop clearing.
- STOP on pointer release, browser blur, hidden tab, drive failure, controller
  disconnect; motion locked if ESP32 status is stale.
- E-stop always has priority and bypasses bandwidth controls.

## 10. Experiment recorder (AWARE Proof)

`ExperimentRecorder` (`pi/network/experiment_recorder.py`) records a run:
run ID, start/end time, profile, cap, interface, enforcement mode, per-sample
bandwidth/telemetry metrics, adaptation events, state transitions. Exports JSON
and CSV under `data/experiments/`. Endpoints:

- `POST /api/v1/experiment/start`
- `POST /api/v1/experiment/end`
- `GET /api/v1/experiment/runs`
- `GET /api/v1/experiment/export/{run_id}?format=json\|csv`

## 11. API endpoints (AWARE Link)

| Endpoint | Method | Purpose |
|---|---|---|
| /api/v1/system/bandwidth | GET | utilisation, budget, classes, directions |
| /api/v1/system/bandwidth/profile | GET | list profiles + active |
| /api/v1/system/bandwidth/profile | POST | select/apply a demo profile |
| /api/v1/system/bandwidth/prediction | GET | predictive estimator state |
| /api/v1/system/bandwidth/degradation | GET | degradation state machine |
| /api/v1/system/bandwidth/video-settings | GET | current adaptive video settings |
| /api/v1/experiment/* | | experiment recorder |

## 12. Limitations

- The official STARFORGE competition cap and measurement policy are unknown;
  `cap_bps` is 0 (measurement-only) by default. Do not claim competition
  compliance until a cap is configured and tested.
- No network-level (`tc`) shaping is applied automatically.
- Prediction is a lightweight statistical estimator, not a validated ML model.
- Video adaptation is MJPEG-only; no H.264 pipeline is implemented.
