import pytest

from aegis_vio.evaluation.sequence_calibration import evaluate_sequences


def test_sequence_balanced_coverage():
    report = evaluate_sequences(
        {"cal": [1.]}, {"long": [0.] * 100, "short": [100.]}, scale=1.
    )
    assert report["macro_coverage"]["0.95"] == .5
    assert report["evaluation_sequences"] == 2
    assert report["macro_mean_nees"] == 50.


def test_reject_overlap_or_invalid():
    with pytest.raises(ValueError):
        evaluate_sequences({"a": [1.]}, {"a": [1.]}, scale=1.)
    with pytest.raises(ValueError):
        evaluate_sequences({"a": [1.]}, {"b": [float("inf")]}, scale=1.)
    with pytest.raises(ValueError):
        evaluate_sequences({"a": [1.]}, {"b": [1.]}, scale=0.)
    with pytest.raises(ValueError, match="sequence names"):
        evaluate_sequences({" ": [1.]}, {"b": [1.]}, scale=1.)
    with pytest.raises(ValueError, match="degrees of freedom"):
        evaluate_sequences({"a": [1.]}, {"b": [1.]}, scale=1., dof=0)
