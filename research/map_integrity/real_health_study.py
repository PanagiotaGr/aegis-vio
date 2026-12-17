"""Exploratory causal health-score study on recorded EuRoC replay CSVs."""
import argparse
import hashlib
import json
from pathlib import Path

import numpy as np
import pandas as pd
from scipy.stats import rankdata

CAL = ("V1_01_easy", "V1_02_medium")
EVAL = ("MH_01_easy", "MH_04_difficult")
METHODS = ("pixel_fixed", "pixel_adaptive")
FEATURES = ("risk", "one_minus_quality", "nis_log", "nis_missing", "features_low",
            "stale_s", "risk_max20", "quality_low_mean20", "speed_m_s")


def load(path):
    d = pd.read_csv(path)
    t = d.timestamp_ns.to_numpy(dtype=np.int64)
    if len(t) < 30 or np.any(np.diff(t) <= 0):
        raise ValueError(f"Invalid chronology: {path}")
    elapsed = (t-t[0])*1e-9
    p = d[["est_x", "est_y", "est_z"]].to_numpy(float)
    g = d[["gt_x", "gt_y", "gt_z"]].to_numpy(float)
    risk = d.risk.to_numpy(float)
    quality = d.quality.to_numpy(float)
    n = d.nis_per_dof.to_numpy(float)
    f = d.pixel_features.to_numpy(float)
    if (not np.isfinite(p).all() or not np.isfinite(risk).all()
            or not np.isfinite(quality).all() or not np.isfinite(f).all()):
        raise ValueError(f"Invalid diagnostic: {path}")
    age = np.empty(len(t))
    last = t[0]
    for i, updated in enumerate(d.updated):
        if updated:
            last = t[i]
        age[i] = (t[i]-last)*1e-9
    speed = np.r_[0., np.linalg.norm(np.diff(p, axis=0), axis=1)/(np.diff(t)*1e-9)]
    x = np.column_stack([risk, 1-quality, np.log1p(np.where(np.isfinite(n), np.maximum(n, 0), 0)),
                         ~np.isfinite(n), 1/(1+np.maximum(f, 0)), age,
                         pd.Series(risk).rolling(20, min_periods=1).max(),
                         pd.Series(1-quality).rolling(20, min_periods=1).mean(), speed])
    # Future reference is used only to label the target, never in causal features.
    j = np.searchsorted(t, t+1_000_000_000)
    i = np.arange(len(t)); valid = j < len(t)
    i, j = i[valid], j[valid]
    valid = (t[j]-t[i]-1_000_000_000 <= 75_000_000)
    valid &= np.isfinite(g[i]).all(axis=1) & np.isfinite(g[j]).all(axis=1)
    i, j = i[valid], j[valid]
    y = np.linalg.norm((p[j]-p[i])-(g[j]-g[i]), axis=1)
    if not len(y) or not np.isfinite(x[i]).all() or not np.isfinite(y).all():
        raise ValueError(f"Invalid matched data: {path}")
    return x[i], y, elapsed[i]


def fit(records):
    x = np.concatenate([r[0] for r in records]); y = np.concatenate([r[1] for r in records])
    w = np.concatenate([np.full(len(r[1]), 1/(len(records)*len(r[1]))) for r in records])
    mu = np.sum(x*w[:, None], axis=0)
    sd = np.sqrt(np.sum((x-mu)**2*w[:, None], axis=0)); sd[sd<1e-8] = 1.
    z = np.column_stack([np.ones(len(x)), (x-mu)/sd])
    penalty = np.eye(z.shape[1])*.1; penalty[0, 0] = 0
    beta = np.linalg.solve(z.T@(w[:, None]*z)+penalty, z.T@(w*np.log1p(y/.01)))
    return mu, sd, beta


def scores(record, model):
    x, _, elapsed = record
    mu, sd, beta = model
    learned = np.column_stack([np.ones(len(x)), (x-mu)/sd])@beta
    return {"current_risk": x[:, 0], "quality_only": x[:, 1], "innovation_only": x[:, 2],
            "stale_only": x[:, 5], "elapsed_only": elapsed, "causal_ridge": learned}


def weighted_quantile(arrays, q):
    values = np.concatenate(arrays)
    weights = np.concatenate([np.full(len(a), 1/(len(arrays)*len(a))) for a in arrays])
    order = np.argsort(values)
    return float(values[order[min(np.searchsorted(np.cumsum(weights[order]), q), len(values)-1)]])


def evaluate(score, y, cutoff):
    event = y > .1
    p = int(event.sum()); n = len(y)-p
    ranks = rankdata(score)
    auc = (ranks[event].sum()-p*(p+1)/2)/(p*n) if p and n else None
    # Group ties in decreasing-score order before computing average precision.
    order = np.argsort(-score, kind="stable"); sorted_score = score[order]
    ends = np.r_[np.flatnonzero(np.diff(sorted_score)!=0), len(score)-1]
    tp = np.cumsum(event[order])[ends]
    ap = np.sum(np.diff(np.r_[0, tp])/p*tp/(ends+1)) if p else None
    keep = score <= cutoff
    return {"frames": len(y), "events": p, "event_prevalence": p/len(y),
            "auroc": float(auc) if auc is not None else None,
            "average_precision": float(ap) if ap is not None else None,
            "retention": float(keep.mean()), "retained_events": int(event[keep].sum()),
            "retained_event_fraction": float(event[keep].mean()) if keep.any() else None,
            "retained_rmse_m": float(np.sqrt(np.mean(y[keep]**2))) if keep.any() else None,
            "all_rmse_m": float(np.sqrt(np.mean(y**2)))}


def study(root):
    manifests = {s: json.loads((root/s/"manifest.json").read_text()) for s in CAL+EVAL}
    revisions = {m["revision"] for m in manifests.values()}
    if len(revisions)!=1 or any(m.get("evidence")!="real_euroc_stereo_imu_development_replay" for m in manifests.values()):
        raise ValueError("Mixed or unexpected provenance")
    report = {"scope": "exploratory_real_euroc_future_translation_drift_not_fault_diagnosis",
              "source_revision": next(iter(revisions)), "fit": CAL, "evaluation": EVAL,
              "horizon_s": 1., "event_threshold_m": .1, "target_fit_retention": .8,
              "features": FEATURES, "ridge_penalty": .1, "methods": {}}
    for method in METHODS:
        data = {s: load(root/s/f"{method}.csv") for s in CAL+EVAL}
        hashes = {s: hashlib.sha256((root/s/f"{method}.csv").read_bytes()).hexdigest() for s in data}
        model = fit([data[s] for s in CAL]); pred = {s: scores(data[s], model) for s in data}
        thresholds = {k: weighted_quantile([pred[s][k] for s in CAL], .8) for k in pred[CAL[0]]}
        report["methods"][method] = {"csv_sha256": hashes, "thresholds": thresholds,
            "model": {"mean": model[0].tolist(), "std": model[1].tolist(), "beta": model[2].tolist()},
            "evaluation": {s: {k: evaluate(v, data[s][1], thresholds[k]) for k,v in pred[s].items()} for s in EVAL}}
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
