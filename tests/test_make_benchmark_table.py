import json

import pandas as pd

from scripts.make_benchmark_table import build_table, best_by_sequence


def test_build_table_from_json_metrics(tmp_path):
    metrics_path = tmp_path / "metrics.json"
    metrics_path.write_text(
        json.dumps(
            {
                "sequence": "EuRoC_MH_01",
                "method": "AEGIS-VIO",
                "alignment": "sim3",
                "ate_rmse_m": 0.123456,
                "rpe_trans_rmse_m": 0.045678,
                "tracking_failure_rate": 0.1,
                "mean_tracked_features": 86.2,
            }
        ),
        encoding="utf-8",
    )

    table = build_table([metrics_path])

    assert list(table.columns) == [
        "Sequence",
        "Method",
        "Align",
        "ATE RMSE ↓ [m]",
        "RPE trans. ↓ [m]",
        "Fail rate ↓",
        "Mean tracks ↑",
    ]
    assert table.iloc[0]["Sequence"] == "EuRoC_MH_01"
    assert table.iloc[0]["ATE RMSE ↓ [m]"] == "0.1235"


def test_build_table_from_csv_metrics(tmp_path):
    metrics_path = tmp_path / "metrics.csv"
    pd.DataFrame(
        [
            {
                "sequence": "synthetic",
                "method": "baseline",
                "alignment": "none",
                "ate_rmse_m": 1.0,
            }
        ]
    ).to_csv(metrics_path, index=False)

    table = build_table([metrics_path], columns=["sequence", "method", "ate_rmse_m"])

    assert table.iloc[0]["Sequence"] == "synthetic"
    assert table.iloc[0]["Method"] == "baseline"
    assert table.iloc[0]["ATE RMSE ↓ [m]"] == "1.0000"


def test_best_by_sequence_selects_lowest_ate():
    df = pd.DataFrame(
        [
            {"sequence": "seq1", "method": "baseline", "ate_rmse_m": 0.5},
            {"sequence": "seq1", "method": "AEGIS-VIO", "ate_rmse_m": 0.2},
            {"sequence": "seq2", "method": "baseline", "ate_rmse_m": 0.8},
        ]
    )

    best = best_by_sequence(df, metric="ate_rmse_m")

    assert set(best["sequence"]) == {"seq1", "seq2"}
    assert best.loc[best["sequence"] == "seq1", "method"].item() == "AEGIS-VIO"
