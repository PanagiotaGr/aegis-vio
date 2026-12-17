"""Software-only checks of covariance and local-frame invariance."""
import numpy as np
from scipy.spatial.transform import Rotation

from research.map_integrity.ntu_body_residual import relative
from research.map_integrity.ntu_cross_covariance import fit


def test_cross_covariance_identity():
    x = np.arange(60, dtype=float).reshape(20, 3)
    y = 0.8*x
    _, ind, corr, c = fit(x, y)
    np.testing.assert_allclose(corr, np.cov(x-y, rowvar=False))
    np.testing.assert_allclose(corr, ind-c-c.T)
    assert np.trace(corr) < np.trace(ind)


def test_body_relative_is_invariant_to_world_transform():
    t = np.array([0, 1_000_000_000])
    p = np.array([[0., 0., 0.], [1., 2., 3.]])
    r = np.repeat(np.eye(3)[None], 2, axis=0)
    end = t[1:]
    g = Rotation.from_rotvec([.2, -.3, .7]).as_matrix()
    x, rx, valid = relative(t, p, r, end, end)
    y, ry, valid2 = relative(t, p@g.T+5., g@r, end, end)
    assert valid.all() and valid2.all()
    np.testing.assert_allclose(x, y, atol=1e-12)
    np.testing.assert_allclose(rx, ry, atol=1e-12)
