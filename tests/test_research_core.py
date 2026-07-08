import numpy as np

from aegis_vio.core.state import VIOState, normalize_quaternion
from aegis_vio.estimation.ekf import ErrorStateEKF
from aegis_vio.evaluation.metrics import (
    absolute_trajectory_error,
    ate_rmse,
    detection_metrics,
    detection_precision_recall,
    relative_pose_error,
    rpe_rmse,
)
from aegis_vio.evaluation.simulation import SimulationConfig, generate_synthetic_sequence
from aegis_vio.frontend.quality import VisionQuality, adaptive_measurement_covariance
from aegis_vio.navigation.risk import RiskPolicy, risk_aware_command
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
    risk = uncertainty_risk_score(
        np.eye(15) * 0.5, vision_quality=0.1, innovation_score=4.0, trace_scale=1.0
    )
    command = risk_aware_command(risk)
    assert 0.0 <= risk <= 1.0
    assert command.mode in {"NORMAL", "CAUTIOUS", "HALT"}


def test_policy_command_fields():
    command = RiskPolicy(slow_threshold=0.2, halt_threshold=0.6).command(0.7, desired_speed_mps=1.2)
    assert command.mode == "HALT"
    assert command.relocalization_requested
    assert command.speed_mps == 0.0


def test_nees_nis_nonnegative():
    assert nees(np.ones(3), np.eye(3)) == 3.0
    assert nis(np.ones(2), np.eye(2)) == 2.0


def test_visual_quality_adapts_measurement_noise():
    base = np.eye(3)
    low = VisionQuality(10, 1.0, 0.2, 0.3, 0.2, 0.3).score()
    high = VisionQuality(200, 10.0, 0.9, 0.9, 0.9, 0.9).score()
    assert np.trace(adaptive_measurement_covariance(base, low)) > np.trace(
        adaptive_measurement_covariance(base, high)
    )


def test_simulation_and_evaluation_metrics():
    data = make_synthetic_trajectory(n=40, seed=1)
    assert ate_rmse(data["est_xyz"], data["gt_xyz"]) >= 0.0
    assert rpe_rmse(data["est_xyz"], data["gt_xyz"], delta=1) >= 0.0
    precision, recall = detection_precision_recall(data["vision_quality"] < 0.4, data["failure_label"])
    assert precision == 1.0 and recall == 1.0


def test_new_simulation_sequence_and_metrics():
    cfg = SimulationConfig(seed=5, duration_s=2.0, dropout_start_s=0.8)
    seq = generate_synthetic_sequence(cfg)
    assert seq.gt_position.shape[1] == 3
    assert seq.visual_position.shape == seq.gt_position.shape
    assert np.any(seq.failure_label)
    ate = absolute_trajectory_error(seq.visual_position, seq.gt_position)
    rpe = relative_pose_error(seq.visual_position, seq.gt_position, delta=1)
    det = detection_metrics(1.0 - seq.vision_quality, seq.failure_label, threshold=0.5, timestamps=seq.timestamps)
    assert ate["ate_rmse"] >= 0.0
    assert rpe["rpe_rmse"] >= 0.0
    assert det.recall >= 0.0
