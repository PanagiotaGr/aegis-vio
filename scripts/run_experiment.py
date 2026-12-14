"""Run experiments declared in the AEGIS-VIO reproducibility manifest.

The runner executes commands stored under an experiment id in
``experiments/experiments.yaml``.  Use ``--dry-run`` before launching expensive
experiments to inspect exactly what will be executed.

Examples:
    python scripts/run_experiment.py native_stress_nominal --dry-run
    python scripts/run_experiment.py native_stress_nominal
"""

from __future__ import annotations

import argparse
import shlex
import subprocess
from pathlib import Path
from typing import Any

try:
    from scripts.list_experiments import load_manifest
except ModuleNotFoundError:
    from list_experiments import load_manifest


def find_experiment(manifest: dict[str, Any], experiment_id: str) -> dict[str, Any]:
    for experiment in manifest.get("experiments", []):
        if experiment.get("id") == experiment_id:
            return experiment
    available = ", ".join(exp.get("id", "<missing-id>") for exp in manifest.get("experiments", []))
    raise ValueError(f"unknown experiment id '{experiment_id}'. Available: {available}")


def experiment_commands(experiment: dict[str, Any], *, stages: list[str] | None = None) -> list[tuple[str, str]]:
    commands = experiment.get("commands", {}) or {}
    if not commands and "command" in experiment:
        commands = {"run": experiment["command"]}
    selected_stages = stages or list(commands.keys())
    selected: list[tuple[str, str]] = []
    for stage in selected_stages:
        if stage not in commands:
            raise ValueError(f"experiment '{experiment.get('id')}' does not define command stage '{stage}'")
        command = commands[stage]
        if not isinstance(command, str) or not command.strip():
            raise ValueError(f"command stage '{stage}' must be a non-empty string")
        selected.append((stage, command))
    if not selected:
        raise ValueError(f"experiment '{experiment.get('id')}' has no executable commands")
    return selected


def run_commands(commands: list[tuple[str, str]], *, dry_run: bool = False) -> None:
    for stage, command in commands:
        print(f"[{stage}] {command}")
        if dry_run:
            continue
        subprocess.run(shlex.split(command), check=True)


def expected_outputs(experiment: dict[str, Any]) -> dict[str, str]:
    outputs = experiment.get("expected_outputs", {}) or {}
    return {str(name): str(path) for name, path in outputs.items()}


def check_expected_outputs(experiment: dict[str, Any]) -> list[str]:
    missing: list[str] = []
    for name, path in expected_outputs(experiment).items():
        if not Path(path).exists():
            missing.append(f"{name}: {path}")
    return missing


def main() -> None:
    parser = argparse.ArgumentParser(description="Run an AEGIS-VIO experiment from the reproducibility manifest.")
    parser.add_argument("experiment_id", help="Experiment id from experiments/experiments.yaml")
    parser.add_argument("--manifest", type=Path, default=Path("experiments/experiments.yaml"))
    parser.add_argument("--stage", action="append", help="Command stage to run. May be passed multiple times.")
    parser.add_argument("--dry-run", action="store_true", help="Print commands without executing them.")
    parser.add_argument(
        "--check-outputs",
        action="store_true",
        help="After execution, verify that the manifest's expected outputs exist.",
    )
    args = parser.parse_args()

    manifest = load_manifest(args.manifest)
    experiment = find_experiment(manifest, args.experiment_id)
    commands = experiment_commands(experiment, stages=args.stage)
    run_commands(commands, dry_run=args.dry_run)

    if args.check_outputs and not args.dry_run:
        missing = check_expected_outputs(experiment)
        if missing:
            raise FileNotFoundError("missing expected outputs:\n" + "\n".join(missing))
        print("all expected outputs exist")


if __name__ == "__main__":
    main()
