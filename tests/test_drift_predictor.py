from types import SimpleNamespace

import numpy as np
import pytest

from aegis_vio.evaluation import drift_predictor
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


def test_drift_predictor_validates_streams_models_and_cutoffs(monkeypatch):
    t = np.array([0., .1])
    positions = np.zeros((2, 3))
    with pytest.raises(ValueError, match="diagnostic stream"):
        features(t, [0., 1.], [1., 0.], [0., 1.], [1., 2.], positions)
    with pytest.raises(ValueError, match="drift-label"):
        drift_labels(t, positions, positions, horizon_s=0.)
    with pytest.raises(ValueError, match="training data"):
        fit_logistic(np.zeros((2, 1)), np.array([0, 1]), l2=0.)
    with pytest.raises(ValueError, match="model or features"):
        predict({"mean": [0.], "std": [0.], "weights": [0., 1.]}, [[1.]])
    with pytest.raises(ValueError, match="Calibration"):
        select_cutoff([0, 1], [.2, .8], max_fpr=2.)
    with pytest.raises(ValueError, match="No cutoff"):
        select_cutoff([0, 1], [1., 1.], max_fpr=0.)

    monkeypatch.setattr(
        drift_predictor,
        "minimize",
        lambda *args, **kwargs: SimpleNamespace(success=False, x=np.zeros(2), message="forced"),
    )
    with pytest.raises(ValueError, match="Training failed"):
        fit_logistic(np.array([[0.], [1.]]), np.array([0, 1]))
