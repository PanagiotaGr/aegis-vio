import numpy as np
import pytest

from src.reliability import (
    VisualQuality,
    adaptive_measurement_covariance,
    covariance_inflation,
    normalized_quality_vector,
    visual_reliability,
)


def test_normalized_quality_vector_bounds_values():
    quality = VisualQuality(
        feature_count=1000,
        mean_track_age=50,
        spatial_spread=2.0,
        blur_score=-1.0,
        brightness=1.5,
        flow_residual=4.0,
        innovation_norm=3.0,
    )

    q = normalized_quality_vector(quality)

    assert all(0.0 <= value <= 1.0 for value in q.values())


def test_good_visual_quality_has_higher_reliability_than_bad_quality():
    good = VisualQuality(
        feature_count=180,
        mean_track_age=18,
        spatial_spread=0.9,
        blur_score=0.05,
        brightness=0.5,
        flow_residual=0.05,
        innovation_norm=0.05,
    )
    bad = VisualQuality(
        feature_count=12,
        mean_track_age=1,
        spatial_spread=0.1,
        blur_score=0.9,
        brightness=0.05,
        flow_residual=0.8,
        innovation_norm=0.8,
    )

    assert visual_reliability(good) > visual_reliability(bad)


def test_covariance_inflation_increases_when_reliability_decreases():
    high_reliability = covariance_inflation(0.9, alpha=9.0)
    low_reliability = covariance_inflation(0.1, alpha=9.0)

    assert low_reliability > high_reliability
    assert high_reliability == pytest.approx(1.9)
    assert low_reliability == pytest.approx(9.1)


def test_covariance_inflation_rejects_negative_alpha():
    with pytest.raises(ValueError, match="alpha must be non-negative"):
        covariance_inflation(0.5, alpha=-1.0)


def test_adaptive_measurement_covariance_scales_matrix():
    base = np.eye(3) * 0.01

    adapted = adaptive_measurement_covariance(base, reliability=0.5, alpha=4.0)

    np.testing.assert_allclose(adapted, base * 3.0)


def test_adaptive_measurement_covariance_requires_square_matrix():
    with pytest.raises(ValueError, match="square matrix"):
        adaptive_measurement_covariance(np.zeros((2, 3)), reliability=0.5)
