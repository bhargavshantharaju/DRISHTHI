"""Unit tests for the terrain classifier (no hardware, no trained model)."""

import sys

sys.path.insert(0, "/home/venom/DRISHTI")

import numpy as np

from pi.perception.terrain_classifier import (
    TerrainClassifier, TerrainResult, TERRAIN_CLASSES, DEFAULT_MODEL_PATH,
)


def test_not_trained_by_default():
    clf = TerrainClassifier()
    assert clf.is_trained is False
    # load() is not called automatically; load_error is empty until attempted.
    assert clf.load_error == ""


def test_classify_not_trained():
    clf = TerrainClassifier()
    frame = np.zeros((480, 640, 3), dtype=np.uint8)
    res = clf.classify(frame)
    assert res.valid is False
    assert res.source == "not-trained"
    assert res.class_name == ""
    assert res.confidence == 0.0
    assert "not trained" in res.error


def test_classes_list():
    assert "gravel" in TERRAIN_CLASSES
    assert "sand" in TERRAIN_CLASSES
    assert len(TERRAIN_CLASSES) == 6


def test_missing_model_path():
    clf = TerrainClassifier(model_path="/nonexistent/terrain.onnx")
    assert clf.load() is False
    assert clf.is_trained is False


if __name__ == "__main__":
    test_not_trained_by_default()
    test_classify_not_trained()
    test_classes_list()
    test_missing_model_path()
    print("ALL terrain classifier unit tests PASSED")
