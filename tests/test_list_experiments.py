import yaml

from scripts.list_experiments import experiments_to_dataframe, format_experiments, load_manifest


def test_load_manifest_and_convert_to_dataframe(tmp_path):
    manifest_path = tmp_path / "experiments.yaml"
    manifest_path.write_text(
        yaml.safe_dump(
            {
                "version": 1,
                "experiments": [
                    {
                        "id": "exp1",
                        "dataset": "synthetic",
                        "sequence": "mixed",
                        "method": "AEGIS-VIO",
                        "seed": 7,
                        "reporting": {"primary_metric": "ate_rmse_m"},
                    }
                ],
            }
        ),
        encoding="utf-8",
    )

    manifest = load_manifest(manifest_path)
    df = experiments_to_dataframe(manifest)

    assert df.iloc[0]["id"] == "exp1"
    assert df.iloc[0]["dataset"] == "synthetic"
    assert df.iloc[0]["primary_metric"] == "ate_rmse_m"


def test_format_experiments_markdown():
    manifest = {
        "experiments": [
            {
                "id": "exp1",
                "dataset": "synthetic",
                "sequence": "mixed",
                "method": "AEGIS-VIO",
                "seed": 7,
                "reporting": {"primary_metric": "ate_rmse_m"},
            }
        ]
    }
    df = experiments_to_dataframe(manifest)

    rendered = format_experiments(df, "markdown")

    assert "AEGIS-VIO" in rendered
    assert "ate_rmse_m" in rendered
