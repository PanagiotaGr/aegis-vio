import numpy as np
import pytest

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


def test_structureless_rejects_invalid_measurements_and_duplicate_anchor():
    K, T = setup_geometry()
    backend = StructurelessStereoEKF(ErrorStateEKF())
    with pytest.raises(ValueError, match="No stochastic pose clone"):
        backend.augmented_covariance()
    with pytest.raises(ValueError, match="clone and positive"):
        backend.update([], K, T)

    backend.anchor()
    with pytest.raises(ValueError, match="Discard prior clone"):
        backend.anchor()
    with pytest.raises(ValueError, match="positive pixel noise"):
        backend.update([], K, T, sigma_px=0.)
    result = backend.update([], K, T)
    assert result == {"updated": False, "features": 0, "nis": None, "dof": 0}
    assert backend.clone is None


def test_nullspace_factor_rejects_invalid_and_degenerate_geometry():
    K, T = setup_geometry()
    state = VIOState()
    point = np.array([.3, .2, 4.])
    pixels = [projection(s, point, k, t)[0] for s, k, t in zip((state, state, state), K, T)]
    with pytest.raises(ValueError, match="three finite"):
        nullspace_factor(state, state, point, np.zeros((2, 2)), K, T)
    invalid = np.asarray(pixels)
    invalid[0, 0] = np.nan
    with pytest.raises(ValueError, match="three finite"):
        nullspace_factor(state, state, point, invalid, K, T)

    same_transforms = (np.eye(4), np.eye(4), np.eye(4))
    with pytest.raises(ValueError, match="Degenerate"):
        nullspace_factor(state, state, point, [projection(state, point, k, same_transforms[0])[0]
                                               for k in K], K, same_transforms)


def test_structureless_update_discards_tracks_rejected_by_factor():
    K, T = setup_geometry()
    backend = StructurelessStereoEKF(ErrorStateEKF())
    backend.anchor()
    result = backend.update([(np.array([.3, .2, 4.]), np.zeros((2, 2)))], K, T)
    assert result == {"updated": False, "features": 0, "nis": None, "dof": 0}
    assert backend.clone is None
