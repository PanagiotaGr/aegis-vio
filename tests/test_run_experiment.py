import pytest

from scripts.run_experiment import (
    check_expected_outputs,
    experiment_commands,
    find_experiment,
)


def test_find_experiment_by_id():
    manifest = {
        "experiments": [
            {"id": "exp_a", "commands": {"run": "echo run"}},
            {"id": "exp_b", "commands": {"run": "echo other"}},
        ]
    }

    experiment = find_experiment(manifest, "exp_b")

    assert experiment["id"] == "exp_b"


def test_find_experiment_rejects_unknown_id():
    manifest = {"experiments": [{"id": "exp_a"}]}

    with pytest.raises(ValueError, match="unknown experiment id"):
        find_experiment(manifest, "missing")


def test_experiment_commands_can_select_stage():
    experiment = {
        "id": "exp_a",
        "commands": {
            "run": "python run.py",
            "evaluate": "python eval.py",
        },
    }

    commands = experiment_commands(experiment, stages=["evaluate"])

    assert commands == [("evaluate", "python eval.py")]


def test_experiment_commands_rejects_missing_stage():
    experiment = {"id": "exp_a", "commands": {"run": "python run.py"}}

    with pytest.raises(ValueError, match="does not define command stage"):
        experiment_commands(experiment, stages=["evaluate"])


def test_check_expected_outputs_reports_missing_files(tmp_path):
    existing = tmp_path / "metrics.json"
    existing.write_text("{}", encoding="utf-8")
    missing = tmp_path / "trajectory.csv"
    experiment = {
        "expected_outputs": {
            "metrics_json": str(existing),
            "trajectory_csv": str(missing),
        }
    }

    missing_outputs = check_expected_outputs(experiment)

    assert missing_outputs == [f"trajectory_csv: {missing}"]


def test_native_manifest_single_command():
    experiment = {"id": "native_stress_nominal", "command": "bash scripts/run_native_stress.sh nominal structureless"}
    assert experiment_commands(experiment) == [("run", experiment["command"])]


def test_evidence_only_experiment_is_not_executable():
    with pytest.raises(ValueError, match="no executable commands"):
        experiment_commands({"id": "verified_recording"})
