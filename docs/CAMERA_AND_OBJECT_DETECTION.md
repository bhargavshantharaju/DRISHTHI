# DRISHTI — Camera and Object Detection

Date: 2026-12-12
Applies to: `pi/sensors/usb_camera.py`, `pi/perception/object_detection.py`, `config/camera.yaml`, `models/vision/`

## 1. Camera hardware (verified)

- **Device:** Lenovo FHD Webcam (USB VID:PID `17ef:4831`)
- **V4L2 node:** `/dev/video0` (UVC 1.00, `uvcvideo` driver)
- **Selected mode:** MJPG 640x480 @ 30 fps (verified actually delivers ~12–33 fps capture on Pi 5 depending on load/backend)
- **Backend:** OpenCV `CAP_V4L2`

See `docs/PERCEPTION_HARDWARE_DISCOVERY.md` for the full supported mode list (YUYV and MJPG, 320x240 up to 1920x1080).

## 2. Camera acquisition service (`UsbCamera`)

Runs in a dedicated thread:
1. Opens `/dev/video0` with the V4L2 backend
2. Configures 640x480 MJPG @ 30 fps and applies best-effort V4L2 controls
3. Reads frames continuously; validates each frame (non-empty)
4. Measures capture FPS over a rolling window
5. On disconnection / read failure: releases, waits `reconnect_interval_s`, re-opens
6. Publishes each frame to a bounded callback queue (maxlen=5, drop-oldest)
7. Provides `encode_preview()` for bandwidth-bounded JPEG dashboard preview (320x240, quality 40, max 10 fps)

A failure in the camera thread never kills LiDAR acquisition, and vice versa.

Simulation mode (`camera.simulation_mode`) is opt-in only and clearly labelled; never used when a real device exists.

## 3. Object detection model selection

**Selected model: MobileNet SSD (Caffe) on COCO/VOC classes.**

| Field | Value |
|-------|-------|
| Architecture | MobileNet backbone, SSD (Single Shot MultiBox Detector) |
| Training data | COCO / VOC — 20 object classes + background |
| Input | 300x300 RGB (OpenCV blob, scale 0.007843, mean 127.5, swapRB) |
| Files | `models/vision/MobileNetSSD_deploy.prototxt` + `models/vision/mobilenet_iter_73000.caffemodel` |
| Inference engine | OpenCV DNN (`cv2.dnn.readNetFromCaffe`) |
| Backend / target | `DNN_BACKEND_DEFAULT`, `DNN_TARGET_CPU` (Pi 5 has no CUDA in this env) |
| Model size | ~23 MB (single caffemodel + prototxt) |

### Why this model

- Single small file pair — no extra framework install beyond OpenCV (already present).
- Runs on Pi 5 CPU via OpenCV DNN.
- Well-understood speed/accuracy trade-off for lightweight perception at 300x300 input.
- Quantized YOLO / TFLite alternatives were considered but would require additional dependencies or conversion tooling; OpenCV DNN Caffe was the simplest reliable path.

### Classes (20 VOC/COCO)

background, aeroplane, bicycle, bird, boat, bottle, bus, car, cat, chair, cow, diningtable, dog, horse, motorbike, person, pottedplant, sheep, sofa, train, tvmonitor

### Limitations (honest)

- Detects **only** these 20 classes — not every real-world object.
- No depth from the model alone; distance comes only from LiDAR fusion (Phase 6).
- Small, distant, occluded, or unusual-viewpoint objects are missed or low-confidence.
- Confidence reflects classifier certainty, **not** measurement precision.
- Texture/appearance is not used to infer material or identity beyond the pretrained class.

### Provenance / checksums (computed 2026-12-12)

- Architecture: https://github.com/chuanqi305/MobileNet-SSD (MIT-licensed reference; original Caffe model from the MobileNet SSD paper)
- Weights: trained on COCO/VOC, distributed with the reference implementation
- `52eed8be80522c152a17fb56740de705b79881bde1a167e0e747310523685fc7`  mobilenet_iter_73000.caffemodel
- `2d180f723b3109e21f8287f6b3c691390d07b60eed998327cd3259ffa0e50608`  MobileNetSSD_deploy.prototxt

Verify: `cd models/vision && sha256sum *`

## 4. Inference and tracking (`ObjectDetector`)

Runs in a dedicated worker thread consuming frames from a bounded queue (maxlen=3, drop-oldest) so old frames never accumulate and the camera acquisition thread is never blocked.

- Loads model lazily (background thread at system start) — never blocks API import.
- `detect(frame)`: builds blob, runs forward pass, filters by `confidence_threshold` (0.45), applies per-class NMS (`nms_threshold` 0.45), caps at `max_detections` (20).
- Reports `inference_ms` per frame and a rolling average; reports load/inference errors without raising.
- **Simple nearest-centroid tracker** (TTL = 5 frames, max association distance 60 px, same-class only) assigns stable `track_id` across adjacent frames.
- `draw(frame, detections)` renders bounding boxes, class labels, confidence, track ID, and LiDAR distance tag when associated.

## 5. Measured performance (Pi 5, live system)

| Metric | Value |
|--------|-------|
| Model load | success (CPU) |
| Inference (avg) | ~142 ms |
| Inference throughput | ~7 fps |
| Camera capture | ~12 fps (640x480 MJPG) |

Inference FPS is below camera capture FPS — the detection worker processes the latest available frame and drops intermediates, so the dashboard always shows a recent detection without stalling acquisition.

## 6. Bandwidth principle

The dashboard receives a compressed JPEG preview (320x240, quality 40, max 10 fps) — **not** full-resolution frames. Full 640x480 processing stays local on the Pi.

## 7. Configuration (`config/camera.yaml`)

| Parameter | Value |
|-----------|-------|
| `device.path` | /dev/video0 |
| `device.simulation_mode` | false |
| `video.width` | 640 |
| `video.height` | 480 |
| `video.fps` | 30 |
| `video.fourcc` | MJPG |
| `video.backend` | V4L2 |
| `controls.*` | exposure/brightness/contrast/etc. (best-effort, where supported) |
| `preview.width/height` | 320 / 240 |
| `preview.jpeg_quality` | 40 |
| `preview.max_fps` | 10 |

## 8. Sample frames / diagnostics

Saved under `data/logs/camera/` (disabled by default: `data.save_every_n = 0`).
