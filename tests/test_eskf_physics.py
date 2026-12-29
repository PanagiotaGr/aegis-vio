"""Physical and numerical regression checks for the research ESKF."""
import numpy as np
import pytest

from aegis_vio.core.state import (
    VIOState,
    normalize_quaternion,
    small_angle_quaternion,
)
from aegis_vio.estimation.ekf import ErrorStateEKF, IMUNoise
from aegis_vio.uncertainty.metrics import is_psd


def test_body_acceleration_rotates_into_world_frame():
    state = VIOState(q_wb=small_angle_quaternion(np.array([0, 0, np.pi / 2])))
    ekf = ErrorStateEKF(state=state)
    ekf.propagate(np.array([2, 0, 9.81]), np.zeros(3), 0.1)
    np.testing.assert_allclose(state.v_wb, [0, 0.2, 0], atol=1e-12)
    np.testing.assert_allclose(state.p_wb, [0, 0.01, 0], atol=1e-12)


def test_tilted_stationary_sensor():
    state = VIOState(q_wb=small_angle_quaternion(np.array([np.pi / 2, 0, 0])))
    ekf = ErrorStateEKF(state=state)
    ekf.propagate(np.array([0, 9.81, 0]), np.zeros(3), 0.1)
    np.testing.assert_allclose(state.v_wb, 0, atol=1e-12)


def test_attitude_uncertainty_couples_to_velocity():
    ekf = ErrorStateEKF()
    ekf.propagate(np.array([0, 0, 9.81]), np.zeros(3), 0.01)
    assert np.linalg.norm(ekf.state.covariance[3:6, 6:9]) > 0
    assert is_psd(ekf.state.covariance)


def test_continuous_bias_noise_scales_with_elapsed_time():
    def run(dt, n):
        ekf = ErrorStateEKF(noise=IMUNoise(0, 0, 0.1, 0.2))
        for _ in range(n):
            ekf.propagate(np.array([0, 0, 9.81]), np.zeros(3), dt)
        return ekf.state.covariance[9:15, 9:15]

    np.testing.assert_allclose(run(0.01, 10), run(0.02, 5), atol=1e-10)


def test_position_update_reduces_marginal_covariance():
    ekf = ErrorStateEKF()
    before = np.trace(ekf.state.position_covariance)
    result = ekf.visual_position_update(np.ones(3), np.eye(3) * 0.01)
    assert result["nis"] > 0
    assert np.trace(ekf.state.position_covariance) < before
    assert is_psd(ekf.state.covariance)


@pytest.mark.parametrize("dt", [0.0, -1.0, np.nan, np.inf])
def test_bad_timestep_rejected(dt):
    with pytest.raises(ValueError):
        ErrorStateEKF().propagate(np.zeros(3), np.zeros(3), dt)


def test_invalid_measurement_covariance_rejected():
    with pytest.raises(ValueError):
        ErrorStateEKF().visual_position_update(np.zeros(3), -np.eye(3))


# Regression tests for invalid estimator state and atomic correction.
def test_state_rejects_nonfinite_inputs():
    for value in (np.nan, np.inf, -np.inf):
        with pytest.raises(ValueError):
            normalize_quaternion([1., value, 0., 0.])
        with pytest.raises(ValueError):
            VIOState(p_wb=[value, 0., 0.])
        covariance = np.zeros((15, 15))
        covariance[0, 0] = value
        with pytest.raises(ValueError):
            VIOState(covariance=covariance)


def test_quaternion_normalization_large_finite_values():
    np.testing.assert_allclose(normalize_quaternion([1e308, 1e308, 0., 0.]),
                               [2**-0.5, 2**-0.5, 0., 0.])


def test_quaternion_normalization_rejects_degenerate_and_canonicalizes_sign():
    with pytest.raises(ValueError):
        normalize_quaternion([0., 0., 0., 0.])
    with pytest.raises(ValueError):
        normalize_quaternion([1e-20, 0., 0., 0.])
    np.testing.assert_array_equal(normalize_quaternion([-1., 0., 0., 0.]), [1., 0., 0., 0.])


def test_invalid_error_injection_is_atomic():
    state = VIOState()
    dx = np.ones(15)
    dx[7] = np.nan
    with pytest.raises(ValueError):
        state.inject_error(dx)
    np.testing.assert_array_equal(state.p_wb, np.zeros(3))
    np.testing.assert_array_equal(state.v_wb, np.zeros(3))
    np.testing.assert_array_equal(state.q_wb, [1., 0., 0., 0.])
    np.testing.assert_array_equal(state.b_g, np.zeros(3))
    np.testing.assert_array_equal(state.b_a, np.zeros(3))


def test_state_rejects_overflow_after_error_injection():
    state = VIOState(p_wb=[1.7e308, 0., 0.])
    dx = np.zeros(15)
    dx[0] = 1.7e308
    with np.errstate(over="ignore"), pytest.raises(ValueError, match="Corrected state"):
        state.inject_error(dx)


def test_eskf_rejects_invalid_noise_gravity_and_measurements():
    with pytest.raises(ValueError, match="Noise densities"):
        IMUNoise(gyro=-1.).covariance()
    with pytest.raises(ValueError, match="Gravity"):
        ErrorStateEKF(gravity=[0., 0., np.nan])
    with pytest.raises(ValueError, match="IMU measurements"):
        ErrorStateEKF().propagate([np.nan, 0., 0.], np.zeros(3), .01)
    with pytest.raises(ValueError, match="Position"):
        ErrorStateEKF().visual_position_update([np.nan, 0., 0.], np.eye(3))
