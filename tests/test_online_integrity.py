"""Software-only checks of causal state transitions."""
import numpy as np
import pytest

from research.map_integrity.online_integrity import hysteresis


def test_rejection_immediate_and_recovery_dwell():
    time = np.arange(10) * .1
    eligible = np.ones(10, dtype=bool)
    eligible[7] = False
    result = hysteresis(eligible, time)
    assert not result[:5].any()
    assert result[5:7].all()
    assert not result[7:].any()
    assert np.array_equal(result[:7], hysteresis(eligible[:7], time[:7]))


def test_gap_resets_dwell():
    assert not hysteresis([True, True, True], [0., .1, 1.]).any()
    with pytest.raises(ValueError):
        hysteresis([True, True], [0., 0.])
