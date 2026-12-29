import numpy as np
import pytest

from aegis_vio.core.state import VIOState, small_angle_quaternion
from aegis_vio.estimation.ekf import ErrorStateEKF
from aegis_vio.estimation.ground_constraints import (
    lateral_vertical_model,
    stationary_biases,
    update_ground_velocity,
)
from aegis_vio.estimation.ground_inertial import GroundConstrainedInertial


def test_constraint_jacobian_matches_right_error_finite_difference():
    q = small_angle_quaternion(np.array([.2, -.1, .4]))
    s = VIOState(q_wb=q, v_wb=np.array([.8, .2, -.1]))
    z, H = lateral_vertical_model(s)
    for i in range(15):
        other = VIOState(q_wb=s.q_wb.copy(), v_wb=s.v_wb.copy())
        d = np.zeros(15)
        d[i] = 1e-6
        other.inject_error(d)
        zz, _ = lateral_vertical_model(other)
        np.testing.assert_allclose((zz-z)/1e-6, H[:, i], atol=1e-6)


def test_soft_constraint_preserves_forward_velocity_and_psd():
    s = VIOState(v_wb=np.array([0., .15, .12]), covariance=np.eye(15)*.1)
    ekf = ErrorStateEKF(s)
    before = np.linalg.norm(lateral_vertical_model(s)[0])
    assert update_ground_velocity(ekf)["updated"]
    assert np.linalg.norm(lateral_vertical_model(s)[0]) < before
    assert abs(s.v_wb[0]) < 1e-12
    assert np.min(np.linalg.eigvalsh(s.covariance)) >= 0


def test_gate_rejects_large_slip_without_state_change():
    s = VIOState(v_wb=np.array([0., 4., 0.]))
    ekf = ErrorStateEKF(s)
    assert not update_ground_velocity(ekf)["updated"]
    np.testing.assert_array_equal(s.v_wb, [0., 4., 0.])


def test_stationary_biases_and_motion_rejection():
    expected = np.array([0., 0., 9.81])
    a = np.tile(expected+[.1, -.05, .02], (75, 1))
    w = np.tile([.01, -.02, .005], (75, 1))
    ba, bg = stationary_biases(a, w, expected)
    np.testing.assert_allclose(ba, [.1, -.05, .02], atol=1e-12)
    np.testing.assert_allclose(bg, [.01, -.02, .005], atol=1e-12)
    with pytest.raises(ValueError):
        stationary_biases(a, w+.2, expected)


def test_ground_constraints_validate_parameters_and_sample_blocks():
    with pytest.raises(ValueError, match="noise or gate"):
        update_ground_velocity(ErrorStateEKF(), sigma_lateral=0.)
    with pytest.raises(ValueError, match="sample block"):
        stationary_biases(np.zeros((2, 3)), np.zeros((2, 3)), np.zeros(3))


class StationaryVO:
    def update(self, left, right):
        return np.eye(4), {"inliers": 40, "inlier_ratio": 1.0}


def test_ground_constrained_backend_initializes_and_applies_constraint():
    ekf = ErrorStateEKF()
    backend = GroundConstrainedInertial(StationaryVO(), ekf)
    assert not backend.push_stereo(0, None, None)

    for timestamp_ns in range(0, 750_000_001, 25_000_000):
        backend.push_imu(timestamp_ns, [0., 0., 9.81], [0., 0., 0.])
    assert backend.ready
    assert backend.last_constraint_ns == 750_000_000
    np.testing.assert_allclose(ekf.state.v_wb, 0.)

    backend.push_imu(850_000_000, [0., 0., 9.81], [0., 0., 0.])
    assert backend.ground_updates == 1
    assert backend.ground_rejected == 0
    assert backend.push_stereo(850_000_000, None, None)
    assert backend.visual_updates == 1


def test_ground_constrained_backend_rejects_bad_startup_timestamp():
    backend = GroundConstrainedInertial(StationaryVO(), ErrorStateEKF())
    backend.push_imu(0, [0., 0., 9.81], [0., 0., 0.])
    with pytest.raises(ValueError, match="stationary IMU timestamps"):
        backend.push_imu(-1, [0., 0., 9.81], [0., 0., 0.])
