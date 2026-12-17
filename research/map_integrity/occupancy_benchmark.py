"""Matched synthetic occupancy replay with oracle-assisted delayed correction."""
import argparse
import json
from pathlib import Path

import numpy as np

from research.map_integrity.integrity import Quarantine, Scan, spatial_score, transform
from research.map_integrity.occupancy import Occupancy, compare


def run(seed, scenario="transient"):
    if scenario not in ("nominal", "transient", "overconfident"):
        raise ValueError("unknown scenario")
    rng = np.random.default_rng(seed)
    correction_rng = np.random.default_rng(seed + 100000)
    names = ("always", "health", "spatial", "weighted", "quarantine")
    maps = {name: Occupancy() for name in names}
    counts = dict.fromkeys(names, 0)
    reference = Occupancy()
    policy = Quarantine(0.25, capacity=30, max_age=35)
    z = np.eye(2) * 0.0001
    pending = {}
    for i in range(80):
        truth = np.array([i * 0.13, 0., 0.])
        points = np.array([[0.08, 2.08], [0.08, -1.92], [1.08, 2.08]])
        reference.update(truth[:2], transform(points, truth))
        fault = scenario != "nominal" and 25 <= i < 45
        healthy = scenario == "nominal" or not 30 <= i < 40
        sigma = 0.48 if fault and scenario != "overconfident" else 0.025
        pose = truth + rng.normal(0, [0.025, sigma * 0.3, sigma * 0.1])
        if fault:
            pose += [0.6, 0.6, 0.10]
        cov = np.diag([sigma**2, sigma**2, (sigma * 0.2)**2])
        score = spatial_score(points, pose, cov, z, 2.0)
        endpoints = transform(points, pose)
        for name, accept in (("always", True), ("health", healthy),
                             ("spatial", healthy and score <= 0.25), ("weighted", True)):
            if accept:
                w = min(1.0, 0.25 / max(score, 1e-12)) if name == "weighted" else 1.0
                maps[name].update(pose[:2], endpoints, w)
                counts[name] += 1
        decision = policy.admit(Scan(i, points), healthy, score)
        if decision == "commit":
            maps["quarantine"].update(pose[:2], endpoints)
            counts["quarantine"] += 1
        elif decision == "quarantine":
            pending[i] = truth + correction_rng.normal(0, [0.01, 0.01, 0.003])
        if i == 45:
            for stamp, historical in pending.items():
                released = policy.release(
                    stamp, i, historical, np.diag([0.01**2, 0.01**2, 0.003**2]), z,
                    verified=True, healthy=True, correction_stamp=stamp, scale=2.0,
                )
                if released is not None:
                    maps["quarantine"].update(historical[:2], released)
                    counts["quarantine"] += 1
    policy.advance(115)
    return {
        "seed": seed, "scenario": scenario,
        "methods": {k: dict(compare(v, reference), admitted=counts[k]) for k, v in maps.items()},
        "buffer": {"released": policy.released, "expired": policy.expired,
                   "evicted": policy.evicted, "rejected": policy.rejected},
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--seeds", nargs="+", type=int, default=[7, 11, 23])
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    report = {
        "scope": "synthetic_planar_ray_model_oracle_assisted_correction",
        "threshold_m": 0.25, "illustrative_scale": 2.0,
        "runs": [run(s, f) for s in args.seeds
                 for f in ("nominal", "transient", "overconfident")],
    }
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(report, indent=2, allow_nan=False) + "\n")
    print(args.output)


if __name__ == "__main__":
    main()
