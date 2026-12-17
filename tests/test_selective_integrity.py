"""Software-only checks, not synthetic scientific evidence."""
import numpy as np
import pytest

from research.map_integrity.selective_integrity import disjoint_indices, matched_curve


def test_constant_score_expected_risk_and_tie_order_invariance():
    error = np.array([.2, 0., .3, 0., 0.])
    score = np.ones(5)
    result = matched_curve(score, error)
    assert result["aurc"] == pytest.approx(.4)
    for point in result["points"]:
        assert point["event_rate"] == pytest.approx(.4)
    assert matched_curve(score, error[::-1])["aurc"] == pytest.approx(.4)


def test_good_ranking_and_invalid_input():
    result = matched_curve([0, 1, 2, 3, 4], [0, 0, 0, .2, .3])
    assert result["points"][0]["event_rate"] == 0.
    assert result["points"][-1]["event_rate"] == pytest.approx(.4)
    assert result["aurc"] < .4
    with pytest.raises(ValueError):
        matched_curve([0, 1], [float("nan"), .1])


def test_nonoverlapping_label_windows():
    time = np.arange(0., 10., .05)
    idx = disjoint_indices(time)
    assert idx[0] == 0
    assert np.all(np.diff(time[idx]) >= 1.075)
