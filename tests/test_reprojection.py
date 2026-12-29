import copy

import numpy as np
import pytest

from aegis_vio.core.state import VIOState, small_angle_quaternion
from aegis_vio.estimation.ekf import rotation_matrix
from aegis_vio.estimation.reprojection import projection
from aegis_vio.evaluation.known_map_simulation import simulate_known_map


def test_reprojection_right_error_jacobian_with_extrinsics():
    state = VIOState(p_wb=np.array([0.1, -0.2, 0.3]),
                     q_wb=small_angle_quaternion(np.array([0.1, -0.2, 0.15])))
    T = np.eye(4)
    T[:3, :3] = rotation_matrix(small_angle_quaternion(np.array([0.1, 0.1, 0.1])))
    T[:3, 3] = [0.05, 0.02, -0.01]
    point = np.array([1., 0.5, 6.])
    K = [300, 310, 320, 240]
    _, H = projection(state, point, K, T)
    eps = 1e-6
    numerical = np.zeros_like(H)
    for i in range(15):
        dx = np.zeros(15)
        dx[i] = eps
        plus, minus = copy.deepcopy(state), copy.deepcopy(state)
        plus.inject_error(dx)
        minus.inject_error(-dx)
        numerical[:, i] = (
            projection(plus, point, K, T)[0] - projection(minus, point, K, T)[0]
        ) / (2 * eps)
    np.testing.assert_allclose(H, numerical, atol=1e-6)


def test_known_map_simulation_reproducible_and_paired():
    result = simulate_known_map(7, 40)
    assert result == simulate_known_map(7, 40)
    for method in ("fixed", "adaptive"):
        assert result["metrics"][method]["camera_updates"] > 0
        assert np.isfinite(result["metrics"][method]["ate_rmse_m_unaligned"])
    for a, b in zip(result["rows"]["fixed"], result["rows"]["adaptive"]):
        assert a["feature_count"] == b["feature_count"]
        if a["dropout"]:
            assert a["nis_per_dof"] is None and b["nis_per_dof"] is None


def test_known_map_simulation_validates_time_step():
    with pytest.raises(ValueError, match="at least 40"):
        simulate_known_map(7, steps=39)
