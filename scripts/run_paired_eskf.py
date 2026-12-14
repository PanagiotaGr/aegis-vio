"""Export paired synthetic position-observation ESKF experiments."""
from __future__ import annotations

import argparse
import csv
import json
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from aegis_vio.evaluation.paired_eskf import run_paired


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--seeds", nargs="+", type=int, default=[7, 11, 23])
    parser.add_argument("--steps", type=int, default=300)
    parser.add_argument("--dt", type=float, default=0.02)
    parser.add_argument("--output-dir", type=Path, default=Path("results/paired_eskf"))
    args = parser.parse_args()
    if len(set(args.seeds)) != len(args.seeds):
        parser.error("Seeds must be unique")
    args.output_dir.mkdir(parents=True, exist_ok=True)
    records = []
    for seed in args.seeds:
        result = run_paired(seed, args.steps, args.dt)
        for method, rows in result.pop("rows").items():
            with (args.output_dir / f"seed_{seed}_{method}.csv").open("w", newline="") as f:
                writer = csv.DictWriter(f, fieldnames=list(rows[0]))
                writer.writeheader()
                writer.writerows(rows)
        records.append(result)
    try:
        revision = subprocess.check_output(
            ["git", "rev-parse", "HEAD"], cwd=ROOT, text=True, stderr=subprocess.DEVNULL
        ).strip()
        dirty = bool(subprocess.check_output(
            ["git", "status", "--porcelain", "--untracked-files=no"], cwd=ROOT, text=True
        ).strip())
    except (OSError, subprocess.CalledProcessError):
        revision, dirty = None, None
    import numpy as np

    manifest = {
        "evidence": "synthetic_position_observation_only",
        "revision": revision, "tracked_worktree_dirty": dirty,
        "python": sys.version, "numpy": np.__version__, "runs": records,
    }
    output = args.output_dir / "manifest.json"
    output.write_text(json.dumps(manifest, indent=2, allow_nan=False) + "\n")
    print(output)


if __name__ == "__main__":
    main()
