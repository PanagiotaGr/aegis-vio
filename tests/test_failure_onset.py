import numpy as np
import pytest

from aegis_vio.evaluation.failure_onset import binary_scores, future_onset_labels


def test_onset_excludes_already_failed_and_incomplete_horizon():
    t = np.arange(6) * .1
    e = np.array([0., .1, .3, .4, .1, .1])
    y = future_onset_labels(t, e, .2, .25)
    np.testing.assert_array_equal(y, [1, 1, -1, -1, -1, -1])


def test_missing_truth_and_gap_are_censored():
    t = [0., .1, .2, .5, .6]
    e = [0., np.nan, 0., 0., 0.]
    assert np.all(future_onset_labels(t, e, .2) == -1)


def test_metrics_ties_and_single_class():
    score = binary_scores([0, 1, -1, 0, 1], [.2, .8, 1., .8, .8])
    assert score["eligible_samples"] == 4
    assert score["roc_auc"] == .75
    assert np.isclose(score["average_precision"], 2/3)
    assert score["tp"] == 2 and score["fp"] == 1
    assert binary_scores([0, 0], [.1, .2])["roc_auc"] is None


def test_failure_onset_validates_inputs_and_scores():
    with pytest.raises(ValueError, match="strictly ordered"):
        future_onset_labels([0.], [0.])
    with pytest.raises(ValueError, match="positive"):
        future_onset_labels([0., .1], [0., .1], horizon_s=0.)
    with pytest.raises(ValueError, match="labels/scores"):
        binary_scores([0, 1], [.5])
    with pytest.raises(ValueError, match="score cutoff"):
        binary_scores([0, 1], [.2, .8], cutoff=2.)
    with pytest.raises(ValueError, match="scores in"):
        binary_scores([0, 1], [1.2, .8])
