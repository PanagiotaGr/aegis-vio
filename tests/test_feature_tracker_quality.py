import cv2
import numpy as np

from src import feature_tracker
from src.feature_tracker import (
    FeatureMatchResult,
    ORBFeatureTracker,
    feature_spatial_spread,
    image_blur_score,
    image_brightness,
)


def _keypoint(x, y):
    return cv2.KeyPoint(float(x), float(y), 1.0)


def test_image_brightness_is_normalized():
    dark = np.zeros((10, 10), dtype=np.uint8)
    bright = np.full((10, 10), 255, dtype=np.uint8)

    assert image_brightness(dark) == 0.0
    assert image_brightness(bright) == 1.0


def test_blur_score_is_higher_for_blurred_image():
    sharp = np.zeros((64, 64), dtype=np.uint8)
    sharp[::2, ::2] = 255
    blurred = cv2.GaussianBlur(sharp, (9, 9), 0)

    assert image_blur_score(blurred) > image_blur_score(sharp)


def test_feature_spatial_spread_detects_collapsed_features():
    collapsed = [_keypoint(10, 10), _keypoint(11, 10), _keypoint(10, 11)]
    spread = [_keypoint(5, 5), _keypoint(95, 5), _keypoint(5, 95), _keypoint(95, 95)]

    assert feature_spatial_spread(spread, (100, 100)) > feature_spatial_spread(collapsed, (100, 100))


def test_match_result_visual_quality_uses_tracking_diagnostics():
    image = np.full((100, 100), 128, dtype=np.uint8)
    keypoints = [_keypoint(10, 10), _keypoint(90, 10), _keypoint(10, 90), _keypoint(90, 90)]
    matches = [cv2.DMatch(i, i, 10.0) for i in range(4)]
    mask = np.array([[1], [1], [0], [1]], dtype=np.uint8)
    result = FeatureMatchResult(
        keypoints_1=keypoints,
        keypoints_2=keypoints,
        matches=matches,
        inlier_mask=mask,
        image_1=image,
        image_2=image,
    )

    quality = result.visual_quality()

    assert quality.feature_count == 4.0
    assert quality.spatial_spread > 0.5
    assert quality.brightness == image_brightness(image)
    assert quality.flow_residual == 0.25


def test_feature_diagnostics_handle_empty_sparse_and_rgb_inputs():
    assert image_brightness(np.empty((0, 10), dtype=np.uint8)) == 0.0
    assert image_blur_score(np.empty((0, 10), dtype=np.uint8)) == 1.0
    assert image_brightness(np.full((4, 4, 3), 255, dtype=np.uint8)) == 1.0
    assert feature_spatial_spread([]) == 0.0
    assert feature_spatial_spread([_keypoint(1, 1)]) == 0.0
    assert feature_spatial_spread([_keypoint(1, 1), _keypoint(3, 5)]) > 0.0


def test_empty_match_result_has_safe_defaults():
    result = FeatureMatchResult([], [], [], None)
    assert result.inlier_ratio == 0.0
    assert result.mean_descriptor_distance == 1.0
    quality = result.visual_quality()
    assert quality.brightness == 0.5
    assert quality.blur_score == 0.0
    assert quality.flow_residual == 1.0


class FakeMatcher:
    def __init__(self, count):
        self.count = count

    def knnMatch(self, descriptors_1, descriptors_2, k):
        return [
            [cv2.DMatch(i, i, 1.0), cv2.DMatch(i, i, 2.0)]
            for i in range(self.count)
        ]


def test_orb_tracker_handles_short_and_ransac_match_paths(monkeypatch):
    keypoints = [_keypoint(i * 5, i * 3) for i in range(8)]
    descriptors = np.zeros((8, 32), dtype=np.uint8)
    tracker = ORBFeatureTracker()
    monkeypatch.setattr(tracker, "detect", lambda image: (keypoints, descriptors))
    tracker.matcher = FakeMatcher(4)
    short = tracker.match(np.zeros((20, 20), dtype=np.uint8), np.zeros((20, 20), dtype=np.uint8))
    assert len(short.matches) == 4
    assert short.inlier_mask is None

    tracker.matcher = FakeMatcher(8)
    monkeypatch.setattr(
        feature_tracker.cv2,
        "findFundamentalMat",
        lambda *args: (np.eye(3), np.ones((8, 1), dtype=np.uint8)),
    )
    result = tracker.match(np.zeros((20, 20), dtype=np.uint8), np.zeros((20, 20), dtype=np.uint8))
    assert len(result.matches) == 8
    assert result.inlier_ratio == 1.0
    assert result.mean_descriptor_distance == 1.0
