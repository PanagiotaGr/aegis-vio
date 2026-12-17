"""Retrospective matched-retention diagnostics on real EuRoC recordings."""
import argparse
import hashlib
import json
from pathlib import Path

import numpy as np

from research.map_integrity import real_health_study as health

LEVELS = (.2, .4, .6, .8, 1.)
NEW_EVAL = ("MH_02_easy", "MH_03_medium", "MH_05_difficult")


def matched_curve(score, error):
    """Expected risk for exact k retained; ties are broken uniformly, not by truth."""
    score, error = np.asarray(score, float), np.asarray(error, float)
    if (score.ndim != 1 or score.shape != error.shape or not len(score)
            or not np.isfinite(score).all() or not np.isfinite(error).all()
            or np.any(error < 0)):
        raise ValueError("Invalid selective inputs")
    order = np.argsort(score, kind="stable")
    s, e = score[order], error[order]
    starts = np.r_[0, np.flatnonzero(np.diff(s) != 0)+1]
    sizes = np.diff(np.r_[starts, len(s)])
    event = np.repeat(np.add.reduceat((e > .1).astype(float), starts)/sizes, sizes)
    sq = np.repeat(np.add.reduceat(e**2, starts)/sizes, sizes)
    k = np.arange(1, len(s)+1)
    risk = np.cumsum(event)/k
    rmse = np.sqrt(np.cumsum(sq)/k)
    return {"windows": len(s), "event_rate": float(np.mean(e > .1)),
            "aurc": float(risk.mean()),
            "points": [{"retention": int(np.ceil(q*len(s)))/len(s),
                        "event_rate": float(risk[int(np.ceil(q*len(s)))-1]),
                        "rmse_m": float(rmse[int(np.ceil(q*len(s)))-1])} for q in LEVELS]}


def disjoint_indices(time):
    """Greedy non-overlap with 1.075 s spacing (label horizon plus tolerance)."""
    result = []
    last = -np.inf
    for i, t in enumerate(time):
        if t-last >= 1.075:
            result.append(i)
            last = t
    return np.asarray(result, dtype=int)


def study(root, evaluation=health.EVAL):
    evaluation = tuple(evaluation)
    if (not evaluation or len(set(evaluation)) != len(evaluation)
            or set(evaluation) & set(health.CAL)):
        raise ValueError("Fit and evaluation must be disjoint recordings")
    ids = health.CAL+evaluation
    manifests = {s: json.loads((root/s/"manifest.json").read_text()) for s in ids}
    revisions = {m["revision"] for m in manifests.values()}
    if len(revisions) != 1 or any(
        m.get("evidence") != "real_euroc_stereo_imu_development_replay" for m in manifests.values()
    ):
        raise ValueError("Unexpected provenance")
    report = {"scope": "real_euroc_retrospective_matched_retention_not_online_thresholds",
              "source_revision": next(iter(revisions)), "fit": health.CAL,
              "evaluation": evaluation, "methods": {}}
    for backend in health.METHODS:
        data = {s: health.load(root/s/f"{backend}.csv") for s in ids}
        model = health.fit([data[s] for s in health.CAL])
        hashes = {s: hashlib.sha256((root/s/f"{backend}.csv").read_bytes()).hexdigest() for s in ids}
        result = {"csv_sha256": hashes, "recordings": {}}
        for s in evaluation:
            _, y, t = data[s]
            predictions = health.scores(data[s], model)
            predictions["oracle_lower_bound"] = y
            predictions["random_expected"] = np.zeros(len(y))
            idx = disjoint_indices(t)
            result["recordings"][s] = {
                "all": {n: matched_curve(v, y) for n, v in predictions.items()},
                "nonoverlap": {n: matched_curve(v[idx], y[idx]) for n, v in predictions.items()},
            }
        report["methods"][backend] = result
    return report


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--root", type=Path, required=True)
    p.add_argument("--output", type=Path, required=True)
    p.add_argument("--new-evaluation", action="store_true")
    args = p.parse_args()
    args.output.parent.mkdir(parents=True, exist_ok=True)
    report = study(args.root, NEW_EVAL if args.new_evaluation else health.EVAL)
    args.output.write_text(json.dumps(report, indent=2, allow_nan=False)+"\n")
    for backend, methods in report["methods"].items():
        for seq, recordings in methods["recordings"].items():
            for subset, scores in recordings.items():
                print(backend, seq, subset, json.dumps({
                    name: {"aurc": v["aurc"], "risk_at_80": v["points"][3]}
                    for name, v in scores.items()
                }), flush=True)


if __name__ == "__main__":
    main()
