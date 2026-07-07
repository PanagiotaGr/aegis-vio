import pandas as pd
import pytest

from scripts.plot_reliability_diagnostics import generate_figures, plot_trajectory


def _trajectory_df():
    return pd.DataFrame(
        {
            "time_s": [0.0, 0.1, 0.2, 0.3],
            "gt_x": [0.0, 1.0, 2.0, 3.0],
            "gt_y": [0.0, 0.0, 0.0, 0.0],
            "est_x": [0.0, 1.1, 2.3, 3.6],
            "est_y": [0.0, 0.0, 0.0, 0.0],
            "visual_reliability": [0.95, 0.8, 0.4, 0.2],
            "measurement_inflation": [1.45, 2.8, 6.4, 8.2],
            "cov_xx": [0.01, 0.02, 0.05, 0.09],
            "cov_yy": [0.01, 0.02, 0.05, 0.09],
        }
    )


def test_generate_figures_writes_png_and_pdf(tmp_path):
    csv_path = tmp_path / "trajectory.csv"
    output_dir = tmp_path / "figures"
    _trajectory_df().to_csv(csv_path, index=False)

    written = generate_figures(csv_path, output_dir, dpi=80)

    names = {path.name for path in written}
    assert "trajectory.png" in names
    assert "trajectory.pdf" in names
    assert "reliability_vs_error.png" in names
    assert "measurement_inflation.pdf" in names
    assert "calibration_curve.png" in names
    assert all(path.exists() and path.stat().st_size > 0 for path in written)


def test_plot_trajectory_requires_position_columns(tmp_path):
    df = pd.DataFrame({"est_x": [0.0]})

    with pytest.raises(ValueError, match="missing required columns"):
        plot_trajectory(df, tmp_path)
