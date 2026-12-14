import numpy as np
import pytest

from aegis_vio.core.state import VIOState, small_angle_quaternion
from aegis_vio.estimation.ekf import ErrorStateEKF
from aegis_vio.estimation.ground_constraints import (
    lateral_vertical_model,
    stationary_biases,
    update_ground_velocity,
)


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
