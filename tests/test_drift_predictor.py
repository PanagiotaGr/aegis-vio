import numpy as np
import pytest

from aegis_vio.evaluation.drift_predictor import (
    drift_labels,
    features,
    fit_logistic,
    predict,
    select_cutoff,
)


def test_features_are_prefix_invariant():
    t = np.arange(10)*.1
    r = np.linspace(0, 1, 10)
    p = np.column_stack([t, t*0, t*0])
    args = (t, r, 1-r, r, np.ones(10), p)
    np.testing.assert_allclose(features(*args)[:5], features(*(a[:5] for a in args)))


def test_drift_labels_ignore_constant_position_bias_and_censor_end():
    t = np.arange(6)*.1
    g = np.column_stack([t, t*0, t*0])
    e = g + 10
    np.testing.assert_array_equal(drift_labels(t, e, g, .2, .15), [0, 0, 0, 0, -1, -1])
    e[-1, 0] += .2
    assert drift_labels(t, e, g, .2, .15)[3] == 1
    g[2] = np.nan
    assert drift_labels(t, e, g, .2, .15)[0] == -1


def test_fit_and_calibration_on_separate_data():
    x = np.arange(20, dtype=float).reshape(-1, 1)
    y = (x[:, 0] >= 10).astype(int)
    model = fit_logistic(x, y)
    scores = predict(model, x)
    assert np.all(np.diff(scores) > 0)
    cutoff = select_cutoff(y, scores)
    assert np.mean(scores[y == 0] >= cutoff) <= .1
    with pytest.raises(ValueError):
        fit_logistic(x, np.ones(20))
