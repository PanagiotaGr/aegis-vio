"""Software-only checks for the normalized event definition."""
import numpy as np
import pytest

from research.map_integrity.motion_normalized import metrics


def test_normalized_threshold_and_uniform_ties():
    result = metrics(np.zeros(4), np.array([.1, .2, .3, .4]))
    assert result["aurc"] == pytest.approx(.5)
    assert result["windows"] == 4


def test_perfect_ranking():
    result = metrics(np.arange(4), np.array([.1, .2, .3, .4]))
    assert result["aurc"] == pytest.approx((0 + 0 + 1/3 + 1/2)/4)
