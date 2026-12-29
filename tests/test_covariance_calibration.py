import numpy as np
import pytest
from scipy.stats import chi2

from aegis_vio.evaluation.covariance_calibration import coverage_metrics, fit_inflation


def test_fit_inflation_and_holdout_not_refit():
    q = chi2.ppf(.95, 3)
    train = np.array([q, 2*q, 4*q, np.nan])
    scale = fit_inflation(train)
    assert np.isclose(scale, 4)
    assert coverage_metrics(train, scale)["coverage"]["0.95"] == 1
    test = coverage_metrics([8*q, 16*q], scale)
    assert test["coverage"]["0.95"] == 0
    assert test["inflation"] == scale


def test_never_deflate_and_reject_invalid_values():
    assert fit_inflation([0., .1, .2]) == 1
    with pytest.raises(ValueError):
        fit_inflation([np.nan])
    with pytest.raises(ValueError):
        coverage_metrics([-1])
    with pytest.raises(ValueError, match="Invalid target"):
        fit_inflation([1.0], target=1.0)
