# DRISHTI Vision Models

## MobileNet SSD (COCO/VOC object detection)

| Field | Value |
|-------|-------|
| Model | MobileNet SSD (Single Shot MultiBox Detector) |
| Backbone | MobileNet |
| Training data | COCO / VOC (20 object classes + background) |
| Input | 300x300 RGB (BGR via OpenCV blob, mean 127.5, scale 0.007843) |
| Framework | Caffe (deploy.prototxt + .caffemodel) |
| Inference engine | OpenCV DNN (`cv2.dnn.readNetFromCaffe`), CPU backend (`DNN_BACKEND_DEFAULT`, `DNN_TARGET_CPU`) |
| Why this model | Single ~23 MB file pair, no extra framework install beyond OpenCV (already present), runs on Pi 5 CPU, reasonable speed/accuracy trade-off for lightweight perception. Quantized/TFLite alternatives were considered but OpenCV DNN Caffe was the simplest reliable path with no additional dependency. |

## Files

- `MobileNetSSD_deploy.prototxt` — network architecture
- `mobilenet_iter_73000.caffemodel` — trained weights

## Classes (class_id : name)

0 background, 1 aeroplane, 2 bicycle, 3 bird, 4 boat, 5 bottle, 6 bus, 7 car,
8 cat, 9 chair, 10 cow, 11 diningtable, 12 dog, 13 horse, 14 motorbike,
15 person, 16 pottedplant, 17 sheep, 18 sofa, 19 train, 20 tvmonitor

## Limitations (honest)

- Detects ONLY these 20 classes — not every real-world object.
- No depth from the model alone; distance comes only from LiDAR fusion.
- Small, distant, occluded, or unusual-viewpoint objects are missed or
  low-confidence. Confidence reflects classifier certainty, not measurement
  precision.
- Texture/appearance is not used to infer material or identity beyond the
  pretrained class.

## Provenance

- Architecture (`MobileNetSSD_deploy.prototxt`): https://github.com/chuanqi305/MobileNet-SSD
  (MIT-licensed reference implementation; original Caffe model from the MobileNet SSD paper)
- Weights (`mobilenet_iter_73000.caffemodel`): trained on COCO/VOC, distributed with the
  above reference implementation.
- Download source (this session): GitHub raw, 2026-12-12.

## Checksums (SHA-256), computed 2026-12-12

- `52eed8be80522c152a17fb56740de705b79881bde1a167e0e747310523685fc7`  mobilenet_iter_73000.caffemodel
- `2d180f723b3109e21f8287f6b3c691390d07b60eed998327cd3259ffa0e50608`  MobileNetSSD_deploy.prototxt

Verify with: `cd models/vision && sha256sum -c <(echo "52eed8...  mobilenet_iter_73000.caffemodel")` or `sha256sum *`
