import numpy as np

from aegis_vio.core.state import VIOState
from aegis_vio.estimation.ekf import ErrorStateEKF
from aegis_vio.estimation.reprojection import projection
from aegis_vio.estimation.structureless import StructurelessStereoEKF, nullspace_factor


def setup_geometry():
    left, right = np.eye(4), np.eye(4)
    right[0, 3] = .12
    k = [250., 250., 160., 120.]
    return (k, k, k), (left, right, left)


def test_factor_cancels_global_translation():
    K, T = setup_geometry()
    a = VIOState()
    b = VIOState(p_wb=np.array([.1, 0., 0.]))
    point = np.array([.3, .2, 4.])
    pixels = [projection(s, point, k, t)[0] for s, k, t in zip((a, a, b), K, T)]
    H, r = nullspace_factor(b, a, point, pixels, K, T)
    assert H.shape == (3, 21)
    np.testing.assert_allclose(r, 0., atol=1e-12)
    np.testing.assert_allclose(H[:, :3]+H[:, 15:18], 0., atol=1e-10)


def test_clone_cross_covariance_and_pixel_update():
    K, T = setup_geometry()
    cov = np.eye(15)*.01
    cov[:3, :3] = np.eye(3)*1e-5
    cov[3:6, 3:6] = np.eye(3)*.1
    initial = VIOState(v_wb=np.array([.3, 0., 0.]), covariance=cov)
    backend = StructurelessStereoEKF(ErrorStateEKF(initial))
    backend.anchor()
    prior_cross = backend.cross.copy()
    backend.propagate([0., 0., 9.81], [0., 0., 0.], .5)
    np.testing.assert_allclose(backend.cross, backend.ekf.last_transition @ prior_cross)
    assert np.min(np.linalg.eigvalsh(backend.augmented_covariance())) > -1e-9
    truth_a, truth_b = VIOState(), VIOState(p_wb=np.array([.1, 0., 0.]))
    tracks = []
    rng = np.random.default_rng(42)
    for point in rng.uniform([-1., -.8, 3.], [1., .8, 6.], size=(24, 3)):
        z = np.array([projection(s, point, k, t)[0]
                      for s, k, t in zip((truth_a, truth_a, truth_b), K, T)])
        tracks.append((point, z))
    before = abs(backend.ekf.state.p_wb[0]-.1)
    result = backend.update(tracks, K, T, sigma_px=1.)
    assert result["updated"] and result["features"] >= 4
    assert abs(backend.ekf.state.p_wb[0]-.1) < before
    assert backend.clone is None
    assert np.min(np.linalg.eigvalsh(backend.ekf.state.covariance)) >= 0
