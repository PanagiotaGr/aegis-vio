"""Software-only checks for delayed bracket selection."""
import numpy as np

from research.map_integrity.ntu_common_motion import sample


def test_delayed_bracket_and_exact():
    t = np.array([0, 100_000_000, 200_000_000, 500_000_000])
    p = np.repeat(np.eye(4)[None], len(t), axis=0)
    p[:, 0, 3] = [0., 1., 2., 5.]
    query = np.array([150_000_000, 150_000_000, 350_000_000, 200_000_000, -1, 600_000_000])
    decision = np.array([199_999_999, 200_000_000, 500_000_000, 200_000_000, 100_000_000, 700_000_000])
    out, valid, _ = sample(t, p, query, decision)
    assert valid.tolist() == [False, True, False, True, False, False]
    np.testing.assert_allclose(out[valid, 0, 3], [1.5, 2.])
