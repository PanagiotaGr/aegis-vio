import numpy as np
import pytest

from aegis_vio.core.state import VIOState, normalize_quaternion
from aegis_vio.estimation.ekf import ErrorStateEKF
from aegis_vio.evaluation.metrics import ate_rmse, detection_precision_recall, rpe_rmse
from aegis_vio.frontend.quality import VisionQuality, adaptive_measurement_covariance
from aegis_vio.navigation.risk import risk_aware_command
from aegis_vio.uncertainty.metrics import is_psd, nees, nis, uncertainty_risk_score
from aegis_vio.utils.simulation import make_synthetic_trajectory


def test_quaternion_normalization():
    q = normalize_quaternion(np.array([2.0, 0.0, 0.0, 0.0]))
    assert np.isclose(np.linalg.norm(q), 1.0)


def test_imu_propagation_covariance_psd():
    state = ErrorStateEKF().propagate(np.zeros(3), np.zeros(3), 0.01)
    assert state.covariance.shape == (15, 15)
    assert is_psd(state.covariance)


def test_visual_update_dimensions_and_nis():
    ekf = ErrorStateEKF(state=VIOState(covariance=np.eye(15) * 0.1))
    diag = ekf.visual_position_update(np.array([1.0, 0.0, 0.0]), np.eye(3) * 0.05)
    assert diag["nis"] >= 0.0
    assert ekf.state.covariance.shape == (15, 15)


def test_risk_score_and_policy():
    risk = uncertainty_risk_score(np.eye(15) * 0.5, vision_quality=0.1, innovation_score=4.0, trace_scale=1.0)
    command = risk_aware_command(risk)
    assert 0.0 <= risk <= 1.0
    assert command.mode in {"NORMAL", "CAUTIOUS", "HALT"}


def test_nonfinite_risk_fails_closed():
    command = risk_aware_command(float("nan"))
    assert command.mode == "HALT"
    assert command.speed_scale == 0.0
    assert command.relocalization_requested


def test_nees_nis_nonnegative():
    assert nees(np.ones(3), np.eye(3)) == 3.0
    assert nis(np.ones(2), np.eye(2)) == 2.0


def test_visual_quality_adapts_measurement_noise():
    base = np.eye(3)
    low = VisionQuality(10, 1.0, 0.2, 0.3, 0.2, 0.3).score()
    high = VisionQuality(200, 10.0, 0.9, 0.9, 0.9, 0.9).score()
    assert np.trace(adaptive_measurement_covariance(base, low)) > np.trace(adaptive_measurement_covariance(base, high))


def test_simulation_and_evaluation_metrics():
    data = make_synthetic_trajectory(n=40, seed=1)
    assert ate_rmse(data["est_xyz"], data["gt_xyz"]) >= 0.0
    assert rpe_rmse(data["est_xyz"], data["gt_xyz"], delta=1) >= 0.0
    precision, recall = detection_precision_recall(data["vision_quality"] < 0.4, data["failure_label"])
    assert precision == 1.0 and recall == 1.0


def test_evaluation_metrics_validate_inputs():
    with pytest.raises(ValueError, match="matching Nx3"):
        ate_rmse(np.zeros((2, 2)), np.zeros((2, 2)))
    with pytest.raises(ValueError, match="delta"):
        rpe_rmse(np.zeros((2, 3)), np.zeros((2, 3)), delta=0)
