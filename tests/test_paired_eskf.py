"""Paired ESKF experiment invariants."""
import numpy as np
import pytest

from aegis_vio.evaluation.paired_eskf import run_paired


def test_paired_experiment_repeatable_and_finite():
    result = run_paired(seed=7, steps=40)
    assert result == run_paired(seed=7, steps=40)
    fixed, adaptive = result["rows"]["fixed"], result["rows"]["adaptive"]
    assert len(fixed) == len(adaptive) == 40
    for a, b in zip(fixed, adaptive):
        assert a["position_observed"] == b["position_observed"]
        assert a["gt_x"] == b["gt_x"]
        assert a["quality"] == b["quality"]
        if a["dropout"]:
            assert a["nis_3d"] is None and b["nis_3d"] is None
        for row in (a, b):
            assert np.isfinite(row["position_nees_3d"])
            assert 0 <= row["risk_score"] <= 1
    assert result["metrics"]["fixed"]["observations"] > 0
    assert result["metrics"]["fixed"]["observations"] == result["metrics"]["adaptive"]["observations"]
    assert result["metrics"]["fixed"]["ate_rmse_m_unaligned"] != (
        result["metrics"]["adaptive"]["ate_rmse_m_unaligned"]
    )


def test_paired_experiment_validates_duration():
    with pytest.raises(ValueError, match="at least 20"):
        run_paired(seed=7, steps=19)
