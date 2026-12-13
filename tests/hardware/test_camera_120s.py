#!/usr/bin/env python3
"""120-second camera continuity test on real hardware.

Measures:
- Camera capture FPS (from backend health)
- Preview FPS (from successful HTTP responses)
- Average and max frame age
- Consecutive capture failures
- Camera reconnections
- Failed JPEG responses
- Detection FPS
- CPU and memory usage
"""
import json
import sys
import time
import urllib.request

sys.path.insert(0, "/home/venom/DRISHTI")

BASE = "http://127.0.0.1:8000"


def snapshot():
    return json.loads(urllib.request.urlopen(BASE + "/api/v1/perception/snapshot", timeout=5).read())


def metrics():
    return json.loads(urllib.request.urlopen(BASE + "/api/v1/system/metrics", timeout=5).read())


def preview_jpeg():
    r = urllib.request.urlopen(BASE + "/api/v1/perception/camera/preview", timeout=5)
    return r.status, r.read()


def main():
    print("Starting 120-second camera continuity test...")
    print("Press Ctrl+C to stop early.\n")

    # Ensure perception is running
    try:
        req = urllib.request.Request(BASE + "/api/v1/perception/start", method="POST",
                                     data=b"", headers={"Content-Type": "application/json"})
        urllib.request.urlopen(req, timeout=10).read()
    except Exception:
        pass

    time.sleep(2.0)

    t_end = time.time() + 120.0
    preview_ok = 0
    preview_fail = 0
    preview_bytes = 0
    prev_preview_time = None
    prev_capture_fps = None
    frame_ages = []
    max_frame_age = 0.0
    min_frame_age = float("inf")
    consecutive_failures = 0
    max_consecutive_failures = 0
    reconnections = 0
    last_device = None
    last_capturing = None
    det_fps_samples = []
    inf_latency_samples = []
    cpu_samples = []
    mem_samples = []

    sample = 0
    while time.time() < t_end:
        sample += 1
        remaining = t_end - time.time()
        if remaining <= 0:
            break

        try:
            snap = snapshot()
        except Exception as e:
            print(f"  Sample {sample}: snapshot error: {e}")
            time.sleep(1.0)
            continue

        ch = snap.get("camera", {}).get("health", {}) or {}
        det = snap.get("detection", {}) or {}
        fus = snap.get("fusion", {}) or {}
        sh = fus.get("sensor_health", {}) or {}

        # Capture FPS from backend health
        cap_fps = ch.get("fps_capture")
        if cap_fps is not None:
            prev_capture_fps = cap_fps

        # Device / reconnection tracking
        device = ch.get("device")
        capturing = ch.get("capturing", False)
        if last_device is not None and device != last_device:
            reconnections += 1
            print(f"  Sample {sample}: device changed {last_device} -> {device}")
        if last_capturing is not None and last_capturing and not capturing:
            reconnections += 1
            print(f"  Sample {sample}: camera stopped capturing")
        last_device = device
        last_capturing = capturing

        # Frame age
        frame_age = det.get("frame_age_s")
        if frame_age is not None:
            frame_ages.append(frame_age)
            max_frame_age = max(max_frame_age, frame_age)
            min_frame_age = min(min_frame_age, frame_age)

        # Detection stats
        if det.get("detection_fps") is not None:
            det_fps_samples.append(det["detection_fps"])
        if det.get("avg_inference_ms") is not None:
            inf_latency_samples.append(det["avg_inference_ms"])
        consecutive_failures = det.get("dropped_frames", 0)  # use dropped_frames as proxy
        max_consecutive_failures = max(max_consecutive_failures, consecutive_failures)

        # Preview fetch
        try:
            p_status, p_data = preview_jpeg()
            if p_status == 200:
                preview_ok += 1
                preview_bytes += len(p_data)
                now = time.time()
                if prev_preview_time is not None:
                    pass  # preview FPS computed below
                prev_preview_time = now
                consecutive_failures = 0
            else:
                preview_fail += 1
                consecutive_failures += 1
                max_consecutive_failures = max(max_consecutive_failures, consecutive_failures)
        except Exception:
            preview_fail += 1
            consecutive_failures += 1
            max_consecutive_failures = max(max_consecutive_failures, consecutive_failures)

        if sample % 10 == 0:
            elapsed = 120 - remaining
            print(f"  Sample {sample}: cap_fps={prev_capture_fps:.1f} "
                  f"frame_age={frame_age:.3f}s if frame_age else '—' "
                  f"preview_ok={preview_ok} preview_fail={preview_fail} "
                  f"reconnections={reconnections}")

        # Sleep ~1 second but check remaining time
        sleep_time = min(1.0, remaining)
        if sleep_time > 0:
            time.sleep(sleep_time)

    # Compute preview FPS
    total_time = 120.0
    preview_fps = preview_ok / total_time if total_time > 0 else 0.0

    # Host metrics
    try:
        m = metrics()
        cpu_samples.append(m.get("cpu_percent"))
        mem_samples.append(m.get("memory_percent"))
    except Exception:
        pass

    avg_frame_age = sum(frame_ages) / len(frame_ages) if frame_ages else 0.0
    avg_det_fps = sum(det_fps_samples) / len(det_fps_samples) if det_fps_samples else 0.0
    avg_inf = sum(inf_latency_samples) / len(inf_latency_samples) if inf_latency_samples else 0.0
    avg_cpu = sum(c for c in cpu_samples if c is not None) / len([c for c in cpu_samples if c is not None]) if cpu_samples else 0.0
    avg_mem = sum(m for m in mem_samples if m is not None) / len([m for m in mem_samples if m is not None]) if mem_samples else 0.0

    print("\n" + "=" * 60)
    print("120-SECOND CAMERA CONTINUITY TEST RESULTS")
    print("=" * 60)
    print(f"Total samples: {sample}")
    print(f"Preview OK: {preview_ok} ({preview_fps:.1f} fps)")
    print(f"Preview FAIL: {preview_fail}")
    print(f"Preview JPEG bytes: {preview_bytes}")
    print(f"Capture FPS (avg): {prev_capture_fps:.1f}" if prev_capture_fps else "Capture FPS: N/A")
    print(f"Detection FPS (avg): {avg_det_fps:.2f}")
    print(f"Inference latency (avg): {avg_inf:.1f} ms")
    print(f"Frame age: min={min_frame_age:.3f}s max={max_frame_age:.3f}s avg={avg_frame_age:.3f}s")
    print(f"Max consecutive failures: {max_consecutive_failures}")
    print(f"Camera reconnections: {reconnections}")
    print(f"CPU (avg): {avg_cpu:.1f}%")
    print(f"Memory (avg): {avg_mem:.1f}%")
    print("=" * 60)

    # Acceptance checks
    print("\nAcceptance checks:")
    print(f"  No intermittent blank preview: {'PASS' if preview_fail == 0 else 'FAIL'} (failures: {preview_fail})")
    print(f"  No unnecessary reconnections: {'PASS' if reconnections <= 1 else 'FAIL'} (reconnections: {reconnections})")
    print(f"  Frame age < 0.5s: {'PASS' if max_frame_age < 0.5 else 'FAIL'} (max: {max_frame_age:.3f}s)")


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        print("\nTest interrupted by user.")
