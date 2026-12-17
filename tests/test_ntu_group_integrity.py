"""Software-only checks, not empirical sensor validation."""
import numpy as np
import pytest

from research.map_integrity.ntu_group_integrity import crosscheck, interval, sample


def test_conditional_interval_and_crosscheck():
    lo, hi, d = interval([0.01, 0.06, 0.2], 0.03, 0.08)
    np.testing.assert_allclose(lo, [0., .03, .17])
    np.testing.assert_allclose(hi, [.04, .09, .23])
    assert d.tolist() == [1, 0, -1]
    assert crosscheck(d, [0, 1, -1]).tolist() == [0, 0, -1]
    with pytest.raises(ValueError):
        interval([np.nan], .1, .2)


def test_causal_bracket_and_gap():
    t = np.array([0, 100_000_000, 500_000_000])
    p = np.column_stack([np.arange(3), np.zeros((3, 2))])
    q = np.array([50_000_000, 50_000_000, 300_000_000, 0])
    d = np.array([99_000_000, 100_000_000, 500_000_000, 0])
    out, valid = sample(t, p, q, d)
    assert valid.tolist() == [False, True, False, True]
    np.testing.assert_allclose(out[valid, 0], [.5, 0.])
