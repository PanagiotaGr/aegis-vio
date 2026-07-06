"""Feature tracking front-end for AegisVIO."""

from __future__ import annotations

from dataclasses import dataclass

import cv2
import numpy as np

from src.reliability import VisualQuality


@dataclass
class FeatureMatchResult:
    keypoints_1: list
    keypoints_2: list
    matches: list
    inlier_mask: np.ndarray | None
    image_1: np.ndarray | None = None
    image_2: np.ndarray | None = None

    @property
    def inlier_ratio(self) -> float:
        if self.inlier_mask is None or len(self.matches) == 0:
            return 0.0
        return float(np.mean(self.inlier_mask.ravel() > 0))

    @property
    def mean_descriptor_distance(self) -> float:
        if len(self.matches) == 0:
            return 1.0
        return float(np.mean([match.distance for match in self.matches]))

    def visual_quality(self) -> VisualQuality:
        """Convert tracking diagnostics into reliability-model inputs."""

        image = self.image_2 if self.image_2 is not None else self.image_1
        blur_score = image_blur_score(image) if image is not None else 0.0
        brightness = image_brightness(image) if image is not None else 0.5
        spatial_spread = feature_spatial_spread(self.keypoints_2, image.shape if image is not None else None)
        flow_residual = 1.0 - self.inlier_ratio if self.matches else 1.0

        return VisualQuality(
            feature_count=float(len(self.matches)),
            mean_track_age=1.0,
            spatial_spread=spatial_spread,
            blur_score=blur_score,
            brightness=brightness,
            flow_residual=flow_residual,
            innovation_norm=0.0,
        )


def _to_gray(image: np.ndarray) -> np.ndarray:
    image = np.asarray(image)
    if image.ndim == 3:
        return cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
    return image


def image_brightness(image: np.ndarray) -> float:
    """Return mean image brightness normalized to ``[0, 1]``."""

    gray = _to_gray(image).astype(float)
    if gray.size == 0:
        return 0.0
    scale = 255.0 if gray.max(initial=0.0) > 1.0 else 1.0
    return float(np.clip(np.mean(gray) / scale, 0.0, 1.0))


def image_blur_score(image: np.ndarray, *, sharpness_reference: float = 500.0) -> float:
    """Return a normalized blur score where 1 means very blurred.

    The score is based on the variance of the image Laplacian.  High Laplacian
    variance indicates sharp texture; low variance indicates blur or a
    feature-poor image.
    """

    gray = _to_gray(image).astype(np.uint8)
    if gray.size == 0:
        return 1.0
    sharpness = float(cv2.Laplacian(gray, cv2.CV_64F).var())
    normalized_sharpness = np.clip(sharpness / sharpness_reference, 0.0, 1.0)
    return float(1.0 - normalized_sharpness)


def feature_spatial_spread(keypoints: list, image_shape: tuple[int, ...] | None = None) -> float:
    """Estimate how well keypoints cover the image area.

    The value is close to 0 when features collapse into a small region and
    approaches 1 when their spatial distribution spans the image.
    """

    if len(keypoints) < 2:
        return 0.0

    pts = np.asarray([kp.pt for kp in keypoints], dtype=float)
    span = np.ptp(pts, axis=0)

    if image_shape is None:
        normalizer = np.maximum(np.max(pts, axis=0) - np.minimum(np.min(pts, axis=0), 1.0), 1.0)
    else:
        height, width = image_shape[:2]
        normalizer = np.asarray([max(float(width), 1.0), max(float(height), 1.0)])

    coverage = np.prod(np.clip(span / normalizer, 0.0, 1.0))
    return float(np.sqrt(coverage))


class ORBFeatureTracker:
    """ORB detector, descriptor matcher, and RANSAC outlier rejection."""

    def __init__(self, n_features: int = 1500, ratio_test: float = 0.75) -> None:
        self.ratio_test = ratio_test
        self.detector = cv2.ORB_create(nfeatures=n_features)
        self.matcher = cv2.BFMatcher(cv2.NORM_HAMMING, crossCheck=False)

    def detect(self, image: np.ndarray):
        return self.detector.detectAndCompute(_to_gray(image), None)

    def match(self, image_1: np.ndarray, image_2: np.ndarray) -> FeatureMatchResult:
        kp1, des1 = self.detect(image_1)
        kp2, des2 = self.detect(image_2)
        if des1 is None or des2 is None:
            return FeatureMatchResult(kp1, kp2, [], None, image_1=image_1, image_2=image_2)

        raw = self.matcher.knnMatch(des1, des2, k=2)
        matches = []
        for pair in raw:
            if len(pair) == 2 and pair[0].distance < self.ratio_test * pair[1].distance:
                matches.append(pair[0])

        if len(matches) < 8:
            return FeatureMatchResult(kp1, kp2, matches, None, image_1=image_1, image_2=image_2)

        pts1 = np.float32([kp1[m.queryIdx].pt for m in matches])
        pts2 = np.float32([kp2[m.trainIdx].pt for m in matches])
        _, mask = cv2.findFundamentalMat(pts1, pts2, cv2.FM_RANSAC, 1.0, 0.999)
        return FeatureMatchResult(kp1, kp2, matches, mask, image_1=image_1, image_2=image_2)
