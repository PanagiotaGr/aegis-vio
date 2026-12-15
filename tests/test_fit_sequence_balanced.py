import pytest
from scipy.stats import chi2

from aegis_vio.evaluation.sequence_calibration import fit_and_evaluate, fit_sequence_balanced


def test_equal_recording_weight():
    calibration = {"long": [1.] * 1000, "short": [100.]}
    scale = fit_sequence_balanced(calibration, target=.95)
    assert scale == pytest.approx(100 / chi2.ppf(.95, 3))
    assert fit_sequence_balanced({"long": [1.] * 2000, "short": [100.]}) == pytest.approx(scale)


def test_heldout_does_not_change_fit():
    calibration = {"a": [2., 100.]}
    x = fit_and_evaluate(calibration, {"b": [1.]})
    y = fit_and_evaluate(calibration, {"c": [10000.]})
    assert x["scale"] == y["scale"]
    assert x["macro_coverage"]["0.95"] != y["macro_coverage"]["0.95"]
    assert x["relative_stddev_multiplier"] ** 2 == pytest.approx(x["scale"])
    assert x["baseline"]["scale"] == 1.


def test_invalid_fit():
    with pytest.raises(ValueError):
        fit_and_evaluate({"a": [1.]}, {"a": [2.]})
    for bad in ({}, {"a": [float("nan")]}, {"a": [-1.]}, {"": [1.]}):
        with pytest.raises(ValueError):
            fit_sequence_balanced(bad)
