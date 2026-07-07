import pandas as pd
import pytest

from scripts.evaluate_results import evaluate_dataframe


def test_evaluate_dataframe_returns_paper_table_metrics():
    df = pd.DataFrame(
        {
            "est_x": [0.0, 1.0, 2.2],
            "est_y": [0.0, 0.0, 0.0],
            "est_z": [0.0, 0.0, 0.0],
            "gt_x": [0.0, 1.0, 2.0],
            "gt_y": [0.0, 0.0, 0.0],
            "gt_z": [0.0, 0.0, 0.0],
            "num_tracked_features": [90, 25, 35],
            "visual_reliability": [0.9, 0.6, 0.2],
            "measurement_inflation": [1.9, 4.6, 8.2],
            "err_x": [0.0, 0.0, 0.2],
            "err_y": [0.0, 0.0, 0.0],
            "err_z": [0.0, 0.0, 0.0],
            "cov_xx": [1.0, 1.0, 1.0],
            "cov_xy": [0.0, 0.0, 0.0],
            "cov_xz": [0.0, 0.0, 0.0],
            "cov_yx": [0.0, 0.0, 0.0],
            "cov_yy": [1.0, 1.0, 1.0],
            "cov_yz": [0.0, 0.0, 0.0],
            "cov_zx": [0.0, 0.0, 0.0],
            "cov_zy": [0.0, 0.0, 0.0],
            "cov_zz": [1.0, 1.0, 1.0],
        }
    )

    metrics = evaluate_dataframe(
        df,
        sequence="synthetic",
        method="AEGIS-VIO",
        align=False,
        with_scale=True,
        rpe_delta=1,
        minimum_features=30,
    )

    assert metrics["sequence"] == "synthetic"
    assert metrics["method"] == "AEGIS-VIO"
    assert metrics["num_poses"] == 3
    assert metrics["alignment"] == "none"
    assert metrics["ate_rmse_m"] == pytest.approx((0.04 / 3.0) ** 0.5)
    assert metrics["rpe_trans_rmse_m"] == pytest.approx((0.04 / 2.0) ** 0.5)
    assert metrics["tracking_failure_rate"] == pytest.approx(1.0 / 3.0)
    assert metrics["mean_tracked_features"] == pytest.approx(50.0)
    assert metrics["mean_visual_reliability"] == pytest.approx((0.9 + 0.6 + 0.2) / 3.0)
    assert metrics["min_visual_reliability"] == pytest.approx(0.2)
    assert metrics["mean_measurement_inflation"] == pytest.approx((1.9 + 4.6 + 8.2) / 3.0)
    assert metrics["max_measurement_inflation"] == pytest.approx(8.2)
    assert metrics["one_minus_reliability_error_corr"] > 0.0
    assert metrics["inflation_error_corr"] > 0.0
    assert metrics["nees_mean"] == pytest.approx(0.04 / 3.0)


def test_evaluate_dataframe_rejects_missing_position_columns():
    df = pd.DataFrame({"est_x": [0.0]})

    with pytest.raises(ValueError, match="missing required CSV columns"):
        evaluate_dataframe(
            df,
            sequence="bad",
            method="AEGIS-VIO",
            align=False,
            with_scale=True,
            rpe_delta=1,
            minimum_features=30,
        )
