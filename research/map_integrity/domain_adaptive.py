"""Exploratory label-free threshold adaptation on actual EuRoC replay scores."""
import argparse
import json
from pathlib import Path

import numpy as np
import pandas as pd

from research.map_integrity import real_health_study as health


def rolling_threshold(score, time, initial, *, window_s=10., warmup_s=5., target=.8, cap=None):
    """Use strictly past scores; no labels. Cap is optional source-domain quantile."""
    score, time = np.asarray(score, float), np.asarray(time, float)
    if (score.ndim != 1 or score.shape != time.shape or not len(score)
            or not np.isfinite(score).all() or not np.isfinite(time).all()
            or np.any(np.diff(time) <= 0) or not np.isfinite(initial)
            or not 0 < warmup_s <= window_s or not 0 < target < 1
            or (cap is not None and not np.isfinite(cap))):
        raise ValueError("Invalid adaptation inputs")
    out = np.full(len(score), initial, dtype=float)
    for i, t in enumerate(time):
        start = np.searchsorted(time[:i], t-window_s)
        if i and time[i-1]-time[start] >= warmup_s:
            out[i] = np.quantile(score[start:i], target)
        if cap is not None:
            out[i] = min(out[i], cap)
    return out


def metrics(y, keep):
    event = y > .1
    return {"windows": len(y), "retained": int(keep.sum()), "retention": float(keep.mean()),
            "all_event_rate": float(event.mean()),
            "retained_event_rate": float(event[keep].mean()) if keep.any() else None,
            "retained_rmse_m": float(np.sqrt(np.mean(y[keep]**2))) if keep.any() else None,
            "retained_events": int(event[keep].sum()), "total_events": int(event.sum())}


def study(root):
    manifests = {s: json.loads((root/s/"manifest.json").read_text()) for s in health.CAL+health.EVAL}
    revisions = {m["revision"] for m in manifests.values()}
    if len(revisions) != 1 or any(m.get("evidence") != "real_euroc_stereo_imu_development_replay" for m in manifests.values()):
        raise ValueError("Unexpected provenance")
    report = {"scope": "exploratory_real_euroc_label_free_retention_adaptation_not_safety",
              "source_revision": next(iter(revisions)), "fit": health.CAL, "evaluation": health.EVAL,
              "target_retention": .8, "window_s": 10., "warmup_s": 5., "methods": {}}
    for backend in health.METHODS:
        data = {}
        for s in health.CAL+health.EVAL:
            path = root/s/f"{backend}.csv"
            record = health.load(path)
            raw = pd.read_csv(path)
            raw_t = raw.timestamp_ns.to_numpy(dtype=np.int64)
            # This adapter only supports a contiguous evaluated prefix. Thus label
            # availability cannot remove internal frames from adaptation history.
            if not np.array_equal(record[2], (raw_t[:len(record[2])]-raw_t[0])*1e-9):
                raise ValueError("Noncontiguous evaluation prefix; use full causal feature stream")
            data[s] = record
        model = health.fit([data[s] for s in health.CAL])
        scores = {s: health.scores(data[s], model) for s in data}
        report["methods"][backend] = {}
        for s in health.EVAL:
            _, y, t = data[s]
            results = {"all": metrics(y, np.ones(len(y), bool))}
            for name in ("current_risk", "causal_ridge"):
                source = [scores[c][name] for c in health.CAL]
                initial = health.weighted_quantile(source, .8)
                cap = health.weighted_quantile(source, .95)
                score = scores[s][name]
                for policy, threshold in (("fixed", initial),
                                          ("rolling", rolling_threshold(score, t, initial)),
                                          ("capped", rolling_threshold(score, t, initial, cap=cap))):
                    results[f"{name}_{policy}"] = metrics(y, score <= threshold)
            report["methods"][backend][s] = results
    return report


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--root", type=Path, required=True)
    p.add_argument("--output", type=Path, required=True)
    args = p.parse_args()
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(study(args.root), indent=2, allow_nan=False)+"\n")


if __name__ == "__main__":
    main()
