"""Paired synthetic endpoint-cell experiment; no real mapping or safety claim."""
import argparse
import json
from pathlib import Path

import numpy as np

from research.map_integrity.integrity import Quarantine, Scan, spatial_score, transform


def cells(points, resolution=0.25):
    return {tuple(x) for x in np.floor(points / resolution).astype(int)}


def metrics(pred, ref):
    tp = len(pred & ref)
    return {
        "false_occupied_cells": len(pred - ref),
        "missed_reference_cells": len(ref - pred),
        "completeness": tp / len(ref),
        "iou": tp / len(pred | ref),
        "precision": tp / len(pred) if pred else None,
    }


def run(seed):
    rng = np.random.default_rng(seed)
    maps = {k: set() for k in ("always", "health", "spatial", "quarantine")}
    ref = set()
    counts = dict.fromkeys(maps, 0)
    policy = Quarantine(0.25, capacity=30, max_age=35)
    z = np.eye(2) * 0.0001
    corrected = {}
    for i in range(80):
        truth = np.array([i * 0.13, 0.0, 0.0])
        points = np.array([[0.08, 2.08], [0.08, -1.92], [1.08, 2.08]])
        ref |= cells(transform(points, truth))
        fault = 25 <= i < 45
        healthy = not (30 <= i < 40)
        sigma = 0.48 if fault else 0.025
        pose = truth + rng.normal(0, [0.025, sigma * 0.3, sigma * 0.1])
        if fault:
            pose += [0.6, 0.6, 0.10]
        cov = np.diag([sigma**2, sigma**2, (sigma * 0.2)**2])
        score = spatial_score(points, pose, cov, z, scale=2.0)
        observed = cells(transform(points, pose))
        for name, accept in (("always", True), ("health", healthy),
                             ("spatial", healthy and score <= 0.25)):
            if accept:
                maps[name] |= observed
                counts[name] += 1
        decision = policy.admit(Scan(i, points), healthy, score)
        if decision == "commit":
            maps["quarantine"] |= observed
            counts["quarantine"] += 1
        elif decision == "quarantine":
            # Explicit oracle-assisted illustrative correction, not an estimator.
            corrected[i] = truth + rng.normal(0, [0.01, 0.01, 0.003])
        if i == 45:
            for stamp, historical_pose in corrected.items():
                released = policy.release(
                    stamp, i, historical_pose, np.diag([0.01**2, 0.01**2, 0.003**2]),
                    z, verified=True, healthy=True, correction_stamp=stamp, scale=2.0,
                )
                if released is not None:
                    maps["quarantine"] |= cells(released)
                    counts["quarantine"] += 1
    policy.advance(115)
    return {"seed": seed, "reference_cells": len(ref),
            "methods": {k: dict(metrics(v, ref), admitted=counts[k])
                        for k, v in maps.items()},
            "buffer": {"released": policy.released, "expired": policy.expired,
                       "evicted": policy.evicted, "rejected": policy.rejected}}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--seeds", nargs="+", type=int, default=[7, 11, 23])
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    report = {"scope": "toy_endpoint_cells_oracle_assisted_correction",
              "threshold_m": 0.25, "illustrative_scale": 2.0,
              "runs": [run(seed) for seed in args.seeds]}
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(report, indent=2, allow_nan=False) + "\n")
    print(args.output)


if __name__ == "__main__":
    main()
