import cv2
import numpy as np

from src.feature_tracker import (
    FeatureMatchResult,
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
