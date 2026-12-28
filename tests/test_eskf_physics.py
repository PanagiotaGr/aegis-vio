"""Physical and numerical regression checks for the research ESKF."""
from copy import deepcopy

import numpy as np
import pytest

from aegis_vio.core.state import VIOState, normalize_quaternion, small_angle_quaternion
from aegis_vio.estimation.ekf import ErrorStateEKF, IMUNoise, discretize_van_loan, rotation_matrix
from aegis_vio.estimation.reprojection import projection
from aegis_vio.estimation.structureless import nullspace_factor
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
        covariance = np.eye(15)
        covariance[0, 0] = value
        with pytest.raises(ValueError):
            VIOState(covariance=covariance)


def test_quaternion_normalization_large_finite_values():
    np.testing.assert_allclose(normalize_quaternion([1e308, 1e308, 0., 0.]),
                               [2**-0.5, 2**-0.5, 0., 0.])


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


@pytest.mark.parametrize("dt", [0.001, 0.1, 1.0])
def test_van_loan_integrated_white_acceleration(dt):
    A = np.array([[0., 1.], [0., 0.]])
    L = np.array([[0.], [1.]])
    F, Q = discretize_van_loan(A, L, np.array([[2.]]), dt)
    np.testing.assert_allclose(F, [[1., dt], [0., 1.]], atol=1e-14)
    np.testing.assert_allclose(Q, 2*np.array([[dt**3/3, dt**2/2],
                                            [dt**2/2, dt]]), atol=1e-14)
    assert np.linalg.eigvalsh(Q).min() >= 0


def test_covariance_stabilization_reports_material_violation():
    with pytest.warns(RuntimeWarning, match="Covariance PSD violation"):
        P = ErrorStateEKF._stabilize_covariance(np.diag([-0.01, 1.]))
    assert np.linalg.eigvalsh(P).min() >= 0


def test_covariance_stabilization_rejects_nonfinite():
    with pytest.raises(ValueError, match="finite"):
        ErrorStateEKF._stabilize_covariance(np.array([[np.nan]]))


def _geometry():
    clone = VIOState(p_wb=[.1, -.2, .3],
                     q_wb=small_angle_quaternion([.1, -.15, .2]))
    current = VIOState(p_wb=[.4, -.1, .35],
                       q_wb=small_angle_quaternion([.12, -.1, .25]))
    left = np.eye(4)
    left[:3, 3] = [.03, -.02, .01]
    right = left.copy()
    right[0, 3] += .12
    return current, clone, np.array([.6, .2, 4.]), [420., 415., 320., 240.], left, right


def test_reprojection_right_error_jacobian():
    current, _, point, K, left, _ = _geometry()
    left[:3, :3] = rotation_matrix(small_angle_quaternion([.05, .1, -.08]))
    _, H = projection(current, point, K, left)
    numeric = np.zeros_like(H)
    eps = 1e-6
    for j in range(15):
        dx = np.eye(15)[j] * eps
        plus, minus = deepcopy(current), deepcopy(current)
        plus.inject_error(dx)
        minus.inject_error(-dx)
        numeric[:, j] = (projection(plus, point, K, left)[0]
                         - projection(minus, point, K, left)[0]) / (2*eps)
    np.testing.assert_allclose(H, numeric, atol=1e-6, rtol=1e-6)


def test_structureless_factor_has_four_gauge_null_directions():
    current, clone, point, K, left, right = _geometry()
    transforms = (left, right, left)
    pixels = np.array([projection(s, point, K, T)[0]
                       for s, T in zip((clone, clone, current), transforms)])
    H, residual = nullspace_factor(current, clone, point, pixels,
                                   (K, K, K), transforms)
    G = np.zeros((21, 4))
    G[:3, :3] = G[15:18, :3] = np.eye(3)
    z = np.array([0., 0., 1.])
    G[:3, 3] = np.cross(z, current.p_wb)
    G[3:6, 3] = np.cross(z, current.v_wb)
    G[6:9, 3] = rotation_matrix(current.q_wb).T @ z
    G[15:18, 3] = np.cross(z, clone.p_wb)
    G[18:21, 3] = rotation_matrix(clone.q_wb).T @ z
    np.testing.assert_allclose(H @ G, 0., atol=1e-9)
    np.testing.assert_allclose(residual, 0., atol=1e-12)


def test_monte_carlo_position_nis_nees():
    """Independent one-step Gaussian position updates with known truth."""
    from scipy.stats import chi2

    rng = np.random.default_rng(20261228)
    n = 1000
    P = np.diag([.04, .09, .16])
    R = np.diag([.01, .02, .03])
    nis, nees = [], []
    for _ in range(n):
        truth = rng.multivariate_normal(np.zeros(3), P)
        measurement = truth + rng.multivariate_normal(np.zeros(3), R)
        covariance = np.eye(15) * .001
        covariance[:3, :3] = P
        ekf = ErrorStateEKF(state=VIOState(covariance=covariance))
        result = ekf.visual_position_update(measurement, R)
        error = truth - ekf.state.p_wb
        nis.append(result["nis"])
        nees.append(float(error @ np.linalg.solve(
            ekf.state.covariance[:3, :3], error)))
    # Bonferroni-adjusted simultaneous 99% acceptance for two statistics.
    lo, hi = chi2.ppf([.0025, .9975], 3*n) / n
    for name, samples in (("NIS", nis), ("position NEES", nees)):
        mean = float(np.mean(samples))
        assert lo <= mean <= hi, (name, mean, lo, hi)


def test_multistep_position_consistency_with_dropout():
    """Matched linear p/v submodel; independent trials at fixed checkpoints."""
    from scipy.stats import chi2

    rng = np.random.default_rng(20261229)
    n, dt = 200, .1
    R = np.eye(3) * .01
    P0 = np.eye(6) * .02
    F = np.eye(6)
    F[:3, 3:] = dt * np.eye(3)
    # Zero process noise isolates propagation and measurement consistency.
    checkpoints = (5, 15, 20)
    nees = {k: [] for k in checkpoints}
    nis = {k: [] for k in (5, 20)}
    traces = []
    for _ in range(n):
        truth = rng.multivariate_normal(np.zeros(6), P0)
        P = np.eye(15) * 1e-10
        P[:6, :6] = P0
        ekf = ErrorStateEKF(state=VIOState(covariance=P),
                            gravity=np.zeros(3), noise=IMUNoise(0, 0, 0, 0))
        trace = []
        for k in range(1, 21):
            truth = F @ truth
            ekf.propagate(np.zeros(3), np.zeros(3), dt)
            if k <= 5 or k > 15:
                result = ekf.visual_position_update(
                    truth[:3] + rng.multivariate_normal(np.zeros(3), R), R)
                if k in nis:
                    nis[k].append(result["nis"])
            if k in checkpoints:
                error = truth - np.r_[ekf.state.p_wb, ekf.state.v_wb]
                cov = ekf.state.covariance[:6, :6]
                nees[k].append(float(error @ np.linalg.solve(cov, error)))
                trace.append(float(np.trace(cov[:3, :3])))
        traces.append(trace)
    # Five checkpoint statistics; simultaneous family-wise 99% interval.
    for dof, groups in ((6, nees), (3, nis)):
        lo, hi = chi2.ppf([.001, .999], n*dof) / n
        for k, values in groups.items():
            mean = float(np.mean(values))
            print(f"DOF={dof} step={k} mean={mean:.6f} bounds=({lo:.6f}, {hi:.6f})")
            assert lo <= mean <= hi, (dof, k, mean, lo, hi)
    nominal, dropout, recovery = np.mean(traces, axis=0)
    print(f"Position covariance trace: {nominal:.6f}, {dropout:.6f}, {recovery:.6f}")
    assert dropout > nominal
    assert recovery < dropout


def test_stochastic_stationary_imu_bias_walk_consistency():
    """Stationary truth, noisy sampled IMU and independent bias random walks."""
    from scipy.stats import chi2

    rng = np.random.default_rng(20261230)
    n, dt, steps = 200, .02, 50
    noise = IMUNoise(gyro=.002, accel=.03, gyro_bias=.0005, accel_bias=.005)
    R = np.eye(3) * .0004
    nees = {20: [], 40: [], 50: []}
    nis = {20: [], 50: []}
    for _ in range(n):
        bg, ba = np.zeros(3), np.zeros(3)
        ekf = ErrorStateEKF(
            state=VIOState(covariance=np.eye(15)*1e-10),
            noise=noise,
        )
        for k in range(1, steps+1):
            # Brownian endpoint and interval-average bias increments have
            # covariance q*dt*[[1, 1/2], [1/2, 1/3]].
            ug, vg, ua, va = rng.standard_normal((4, 3))
            dbg = noise.gyro_bias*np.sqrt(dt)*ug
            dba = noise.accel_bias*np.sqrt(dt)*ua
            avg_g = noise.gyro_bias*np.sqrt(dt)*(.5*ug + vg/np.sqrt(12))
            avg_a = noise.accel_bias*np.sqrt(dt)*(.5*ua + va/np.sqrt(12))
            gyro = bg + avg_g + noise.gyro/np.sqrt(dt)*rng.standard_normal(3)
            accel = (np.array([0., 0., 9.81]) + ba + avg_a
                     + noise.accel/np.sqrt(dt)*rng.standard_normal(3))
            ekf.propagate(accel, gyro, dt)
            bg += dbg
            ba += dba
            if k % 5 == 0 and (k <= 20 or k > 40):
                result = ekf.visual_position_update(
                    rng.multivariate_normal(np.zeros(3), R), R)
                if k in nis:
                    nis[k].append(result["nis"])
            if k in nees:
                s = ekf.state
                # True attitude is identity; right error is log(q_est^-1).
                q = s.q_wb
                vnorm = np.linalg.norm(q[1:])
                angle = (-2*np.arctan2(vnorm, q[0])*q[1:]/vnorm
                         if vnorm > 1e-12 else -2*q[1:])
                error = np.r_[-s.p_wb, -s.v_wb, angle, bg-s.b_g, ba-s.b_a]
                nees[k].append(float(error @ np.linalg.solve(s.covariance, error)))
    # Five fixed-time statistics, Bonferroni family-wise 99% interval.
    for dof, groups in ((15, nees), (3, nis)):
        lo, hi = chi2.ppf([.001, .999], n*dof)/n
        for k, values in groups.items():
            mean = float(np.mean(values))
            print(f"stochastic IMU DOF={dof} step={k} mean={mean:.6f} bounds=({lo:.6f}, {hi:.6f})")
            assert lo <= mean <= hi, (dof, k, mean, lo, hi)


def test_dynamic_translational_imu_consistency():
    """Accelerating truth with fixed attitude, noisy IMU and position dropout."""
    from scipy.stats import chi2

    rng = np.random.default_rng(20261231)
    n, dt = 200, .02
    noise = IMUNoise(gyro=.002, accel=.03, gyro_bias=.0005, accel_bias=.005)
    R = np.eye(3)*.0004
    nees = {20: [], 40: [], 60: []}
    nis = {20: [], 60: []}
    for _ in range(n):
        p, v, bg, ba = np.zeros((4, 3))
        ekf = ErrorStateEKF(state=VIOState(covariance=np.eye(15)*1e-10),
                            noise=noise)
        for k in range(1, 61):
            t = (k-.5)*dt
            a = np.array([.8*np.cos(3*t), .6*np.sin(2*t), .2*np.cos(t)])
            p += v*dt + .5*a*dt**2
            v += a*dt
            ug, vg, ua, va = rng.standard_normal((4, 3))
            sg, sa = noise.gyro_bias*np.sqrt(dt), noise.accel_bias*np.sqrt(dt)
            gyro = bg + sg*(.5*ug+vg/np.sqrt(12))
            gyro += noise.gyro/np.sqrt(dt)*rng.standard_normal(3)
            accel = a + np.array([0., 0., 9.81]) + ba
            accel += sa*(.5*ua+va/np.sqrt(12))
            accel += noise.accel/np.sqrt(dt)*rng.standard_normal(3)
            ekf.propagate(accel, gyro, dt)
            bg += sg*ug
            ba += sa*ua
            if k % 5 == 0 and (k <= 20 or k > 40):
                result = ekf.visual_position_update(
                    p+rng.multivariate_normal(np.zeros(3), R), R)
                if k in nis:
                    nis[k].append(result["nis"])
            if k in nees:
                s = ekf.state
                q = s.q_wb
                vn = np.linalg.norm(q[1:])
                angle = (-2*np.arctan2(vn, q[0])*q[1:]/vn
                         if vn > 1e-12 else -2*q[1:])
                error = np.r_[p-s.p_wb, v-s.v_wb, angle, bg-s.b_g, ba-s.b_a]
                nees[k].append(float(error @ np.linalg.solve(s.covariance, error)))
    for dof, groups in ((15, nees), (3, nis)):
        lo, hi = chi2.ppf([.001, .999], n*dof)/n
        for k, values in groups.items():
            mean = float(np.mean(values))
            print(f"dynamic translation DOF={dof} step={k} mean={mean:.6f} bounds=({lo:.6f}, {hi:.6f})")
            assert lo <= mean <= hi, (dof, k, mean, lo, hi)


def test_dynamic_se3_imu_consistency():
    """Simultaneous translation and rotation with noisy IMU and bias walks."""
    from scipy.spatial.transform import Rotation
    from scipy.stats import chi2

    rng = np.random.default_rng(20270101)
    n, dt = 200, .02
    noise = IMUNoise(gyro=.002, accel=.03, gyro_bias=.0005, accel_bias=.005)
    R = np.eye(3)*.0004
    nees = {20: [], 40: [], 60: []}
    nis = {20: [], 60: []}
    for _ in range(n):
        p, v, bg, ba = np.zeros((4, 3))
        attitude = Rotation.identity()
        ekf = ErrorStateEKF(state=VIOState(covariance=np.eye(15)*1e-10),
                            noise=noise)
        for k in range(1, 61):
            t = (k-.5)*dt
            a = np.array([.8*np.cos(3*t), .6*np.sin(2*t), .2*np.cos(t)])
            w = np.array([.3*np.cos(t), .25*np.sin(2*t), .5])
            midpoint = attitude * Rotation.from_rotvec(w*dt/2)
            specific_force = midpoint.inv().apply(a + [0., 0., 9.81])
            p += v*dt + .5*a*dt**2
            v += a*dt
            attitude = attitude * Rotation.from_rotvec(w*dt)
            ug, vg, ua, va = rng.standard_normal((4, 3))
            sg, sa = noise.gyro_bias*np.sqrt(dt), noise.accel_bias*np.sqrt(dt)
            gyro = w + bg + sg*(.5*ug+vg/np.sqrt(12))
            gyro += noise.gyro/np.sqrt(dt)*rng.standard_normal(3)
            accel = specific_force + ba + sa*(.5*ua+va/np.sqrt(12))
            accel += noise.accel/np.sqrt(dt)*rng.standard_normal(3)
            ekf.propagate(accel, gyro, dt)
            bg += sg*ug
            ba += sa*ua
            if k % 5 == 0 and (k <= 20 or k > 40):
                result = ekf.visual_position_update(
                    p+rng.multivariate_normal(np.zeros(3), R), R)
                if k in nis:
                    nis[k].append(result["nis"])
            if k in nees:
                s = ekf.state
                estimate = Rotation.from_quat(np.r_[s.q_wb[1:], s.q_wb[0]])
                angle = (estimate.inv()*attitude).as_rotvec()
                error = np.r_[p-s.p_wb, v-s.v_wb, angle, bg-s.b_g, ba-s.b_a]
                nees[k].append(float(error @ np.linalg.solve(s.covariance, error)))
    for dof, groups in ((15, nees), (3, nis)):
        lo, hi = chi2.ppf([.001, .999], n*dof)/n
        for k, values in groups.items():
            mean = float(np.mean(values))
            print(f"SE3 DOF={dof} step={k} mean={mean:.6f} bounds=({lo:.6f}, {hi:.6f})")
            assert lo <= mean <= hi, (dof, k, mean, lo, hi)
