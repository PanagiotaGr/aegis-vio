"""Visual front-end quality cues and adaptive measurement-noise helpers."""
from __future__ import annotations

from dataclasses import dataclass

import numpy as np


@dataclass(frozen=True)
class VisionQuality:
    feature_count: int
    mean_track_age: float
    spatial_spread: float
    inlier_ratio: float
    blur_score: float
    brightness_score: float

    def score(self) -> float:
        count = min(self.feature_count / 150.0, 1.0)
        age = min(self.mean_track_age / 8.0, 1.0)
        terms = [count, age, self.spatial_spread, self.inlier_ratio, self.blur_score, self.brightness_score]
        return float(np.clip(np.mean(terms), 0.0, 1.0))


def adaptive_measurement_covariance(base_R: np.ndarray, quality: float, inflation_gain: float = 8.0) -> np.ndarray:
    """Inflate visual measurement noise when front-end quality degrades."""
    q = float(np.clip(quality, 0.0, 1.0))
    return np.asarray(base_R, dtype=float) * (1.0 + inflation_gain * (1.0 - q))
