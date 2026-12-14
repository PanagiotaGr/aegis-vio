"""Export synthetic pinhole/IMU known-map localization experiments."""
from __future__ import annotations

import argparse
import csv
import json
import subprocess
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from aegis_vio.evaluation.known_map_simulation import simulate_known_map


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--seeds", nargs="+", type=int, default=[7, 11, 23, 37])
    parser.add_argument("--steps", type=int, default=200)
    parser.add_argument("--output-dir", type=Path, default=Path("results/known_map"))
    args = parser.parse_args()
    if len(args.seeds) != len(set(args.seeds)):
        parser.error("Seeds must be unique")
    args.output_dir.mkdir(parents=True, exist_ok=True)
    records = []
    for seed in args.seeds:
        result = simulate_known_map(seed, args.steps)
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
    except (OSError, subprocess.CalledProcessError):
        revision = None
    manifest = {"evidence": "synthetic_known_map_pixel_imu_localization",
                "revision": revision, "python": sys.version, "numpy": np.__version__,
                "runs": records}
    report = json.dumps(manifest, indent=2, allow_nan=False)
    (args.output_dir / "manifest.json").write_text(report + "\n")
    print(report)


if __name__ == "__main__":
    main()
