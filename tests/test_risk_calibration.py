import numpy as np
import pytest

from aegis_vio.navigation.risk import risk_aware_command
from aegis_vio.uncertainty.calibration import RiskCalibration, calibration_metrics


def test_risk_calibration_is_monotonic_and_bounded():
    calibration = RiskCalibration.fit(
        [0.05, 0.10, 0.20, 0.30, 0.70, 0.80, 0.90, 0.95],
        [0, 0, 0, 1, 0, 1, 1, 1],
    )
    scores = calibration.predict(np.linspace(0, 1, 21))
    assert np.all(np.diff(scores) >= 0)
    assert np.all((scores >= 0) & (scores <= 1))


def test_calibrated_risk_can_change_navigation_mode():
    calibration = RiskCalibration.fit(
        np.linspace(0.0, 1.0, 20),
        np.r_[np.zeros(10, dtype=int), np.ones(10, dtype=int)],
    )
    command = risk_aware_command(.5, calibration=calibration)
    assert command.mode in {"CAUTIOUS", "HALT"}


def test_calibration_metrics_report_brier_and_ece():
    report = calibration_metrics([.1, .2, .8, .9], [0, 0, 1, 1], bins=4)
    assert report["samples"] == 4
    assert report["brier"] < .05
    assert report["ece"] < .2
    assert len(report["bins"]) == 2


def test_calibration_rejects_single_class_or_invalid_scores():
    with pytest.raises(ValueError, match="both labels"):
        RiskCalibration.fit([.1, .2], [0, 0])
    with pytest.raises(ValueError, match="finite scores"):
        calibration_metrics([np.nan], [0])
