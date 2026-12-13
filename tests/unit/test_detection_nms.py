"""Unit tests for object detection NMS and IoU (no hardware/model required)."""

import sys

sys.path.insert(0, "/home/venom/DRISHTI")

from pi.perception.object_detection import ObjectDetector, Detection


def _det(class_id, confidence, bbox):
    return Detection(
        track_id=-1, class_id=class_id, class_name="obj",
        confidence=confidence, bbox=list(bbox), centroid=[0.0, 0.0],
    )


def test_iou():
    det = ObjectDetector()
    # Identical boxes -> IoU ~1.
    assert abs(det._iou([0, 0, 10, 10], [0, 0, 10, 10]) - 1.0) < 1e-6
    # Non-overlapping -> IoU 0.
    assert det._iou([0, 0, 10, 10], [20, 20, 30, 30]) == 0.0
    # Partial overlap.
    iou = det._iou([0, 0, 10, 10], [5, 5, 15, 15])
    assert 0.0 < iou < 1.0


def test_nms_suppresses_overlapping_same_class():
    det = ObjectDetector(nms_threshold=0.5)
    dets = [
        _det(1, 0.9, [0, 0, 100, 100]),   # high conf
        _det(1, 0.8, [10, 10, 110, 110]),  # overlaps heavily -> suppressed
        _det(1, 0.7, [200, 200, 300, 300]), # far away -> kept
        _det(2, 0.9, [0, 0, 100, 100]),    # diff class, overlaps -> kept
    ]
    out = det._non_max_suppression(dets)
    ids = sorted(d.track_id for d in out) if out and out[0].track_id >= 0 else []
    # We can't rely on track_id (-1). Check confidences present.
    confs = sorted(d.confidence for d in out)
    assert 0.9 in confs  # high conf kept
    assert 0.7 in confs  # far box kept
    # The overlapping 0.8 box should be suppressed (not present).
    assert 0.8 not in confs


def test_detection_structure():
    d = _det(7, 0.85, [10, 20, 110, 120])
    assert d.class_name == "obj"
    assert d.bbox == [10, 20, 110, 120]
    assert d.confidence == 0.85
    assert d.track_id == -1  # tracker assigns real ids


if __name__ == "__main__":
    test_iou()
    test_nms_suppresses_overlapping_same_class()
    test_detection_structure()
    print("ALL detection NMS unit tests PASSED")
