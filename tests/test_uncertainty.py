import numpy as np
import pytest

from aegis_vio.uncertainty.metrics import (
    covariance_logdet,
    covariance_trace,
    gaussian_entropy_proxy,
    is_psd,
    nees,
    nis,
    uncertainty_risk_score,
)
from src.uncertainty import covariance_trace as legacy_covariance_trace
from src.uncertainty import mahalanobis_distance_squared, uncertainty_score


def test_covariance_trace():
    assert legacy_covariance_trace(np.eye(3)) == 3.0


assert np.isclose(
    mahalanobis_distance_squared(np.array([1.0, 2.0]), np.eye(2)),
    5.0,
)

def test_uncertainty_score_decreases_with_quality():
    cov = np.eye(2) * 0.1
    assert uncertainty_score(cov, quality=0.5) > uncertainty_score(cov, quality=1.0)


def test_covariance_metrics_and_consistency_scores():
    covariance = np.diag([2., 3.])
    assert covariance_trace(covariance) == 5.
    assert covariance_logdet(covariance) == pytest.approx(np.log(6.))
    assert gaussian_entropy_proxy(covariance) > 0.
    assert nees(np.array([1., 2.]), covariance) == pytest.approx(11. / 6.)
    assert nis(np.array([1., 2.]), covariance) == pytest.approx(11. / 6.)
    assert is_psd(covariance)
    assert not is_psd(np.diag([1., -1.]))


def test_covariance_logdet_rejects_non_positive_definite_matrix():
    with pytest.raises(ValueError, match="positive definite"):
        covariance_logdet(np.diag([1., 0.]))


def test_risk_score_is_bounded_and_responds_to_quality_and_innovation():
    low = uncertainty_risk_score(np.eye(3) * .01, vision_quality=1., innovation_score=0.)
    high = uncertainty_risk_score(np.eye(3) * 10., vision_quality=0., innovation_score=100.)
    assert 0. <= low < high <= 1.
    assert uncertainty_risk_score(np.eye(3), vision_quality=-10.) == pytest.approx(
        uncertainty_risk_score(np.eye(3), vision_quality=0.)
    )
