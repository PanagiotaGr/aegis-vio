"""Software-only checks for the causal threshold helper."""
import numpy as np
import pytest

from research.map_integrity.domain_adaptive import rolling_threshold


def test_strictly_past_and_prefix_invariance():
    t = np.arange(30, dtype=float)
    score = np.arange(30, dtype=float)
    a = rolling_threshold(score, t, 3.)
    modified = score.copy()
    modified[15:] += 1000
    b = rolling_threshold(modified, t, 3.)
    assert np.array_equal(a[:16], b[:16])
    assert np.array_equal(a[:16], rolling_threshold(score[:16], t[:16], 3.))
    assert a[0] == 3.
    assert a[15] < score[15]


def test_cap_and_invalid_time():
    t = np.arange(30, dtype=float)
    assert np.all(rolling_threshold(t, t, 3., cap=4.) <= 4.)
    with pytest.raises(ValueError):
        rolling_threshold([1, 2], [1, 1], 3.)
