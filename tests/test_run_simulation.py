from scripts.run_simulation import (
    ModePolicy,
    simulate,
    synthetic_visual_quality,
    visual_quality_profile,
)


def test_synthetic_visual_quality_degrades_with_scalar_quality():
    good = synthetic_visual_quality(0.95)
    bad = synthetic_visual_quality(0.1)

    assert good.feature_count > bad.feature_count
    assert good.spatial_spread > bad.spatial_spread
    assert good.blur_score < bad.blur_score
    assert good.flow_residual < bad.flow_residual


def test_visual_quality_profile_mixed_contains_degraded_segments():
    quality = visual_quality_profile(120, "mixed")

    assert quality.min() < 0.5
    assert quality.max() <= 1.0


def test_simulation_rows_include_evaluation_and_reliability_columns():
    rows = simulate(steps=20, dt=0.1, scenario="mixed", seed=7, policy=ModePolicy())
    row = rows[0]

    required = {
        "est_x",
        "est_y",
        "est_z",
        "gt_x",
        "gt_y",
        "gt_z",
        "err_x",
        "err_y",
        "err_z",
        "cov_xx",
        "cov_yy",
        "cov_zz",
        "visual_reliability",
        "measurement_inflation",
        "num_tracked_features",
    }

    assert required.issubset(row.keys())
    assert 0.0 <= row["visual_reliability"] <= 1.0
    assert row["measurement_inflation"] >= 1.0
