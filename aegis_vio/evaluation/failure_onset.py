"""Ground-truth failure labels and causal diagnostic scoring for real replays."""
from __future__ import annotations

import numpy as np


def future_onset_labels(times, errors, horizon_s=1., threshold_m=0.25, max_gap_s=0.15):
    """Predict first threshold crossing within (t,t+horizon], while currently healthy.

    Returns -1 for already-failed samples, incomplete horizons, or missing
    ground truth. These samples are excluded, not counted as negatives.
    Threshold and horizon must be fixed before held-out evaluation.
    """
    t, e = np.asarray(times, float), np.asarray(errors, float)
    if (t.ndim != 1 or t.shape != e.shape or len(t) < 2 or not np.isfinite(t).all()
            or np.any(np.diff(t) <= 0)):
        raise ValueError("Expected strictly ordered, finite time samples")
    limits = np.array([horizon_s, threshold_m, max_gap_s])
    if not np.isfinite(limits).all() or min(limits) <= 0:
        raise ValueError("Horizon, threshold and gap must be positive")
    labels = np.full(len(t), -1, dtype=int)
    for i, now in enumerate(t):
        j = int(np.searchsorted(t, now + horizon_s - 1e-9, side="left"))
        if j >= len(t) or j <= i or not np.isfinite(e[i:j+1]).all():
            continue
        if np.max(np.diff(t[i:j+1])) > max_gap_s or e[i] >= threshold_m:
            continue
        stop = int(np.searchsorted(t, now + horizon_s + 1e-9, side="right"))
        labels[i] = int(np.any(e[i+1:stop] >= threshold_m))
    return labels


def binary_scores(labels, scores, cutoff=0.75):
    """Threshold metrics and tie-aware ROC-AUC; undefined metrics stay null."""
    y, s = np.asarray(labels), np.asarray(scores, float)
    if y.shape != s.shape or y.ndim != 1 or not np.isin(y, [-1, 0, 1]).all():
        raise ValueError("Invalid labels/scores")
    if not np.isfinite(cutoff) or not 0 <= cutoff <= 1:
        raise ValueError("Invalid score cutoff")
    valid = (y >= 0) & np.isfinite(s)
    y, s = y[valid], s[valid]
    if np.any((s < 0) | (s > 1)):
        raise ValueError("Expected diagnostic scores in [0,1]")
    pred = s >= cutoff
    tp = int(np.sum(pred & (y == 1)))
    fp = int(np.sum(pred & (y == 0)))
    tn = int(np.sum(~pred & (y == 0)))
    fn = int(np.sum(~pred & (y == 1)))
    pos, neg = tp + fn, tn + fp
    def ratio(a, b):
        return a / b if b else None
    auc = None
    ap = None
    if pos and neg:
        # Sort equal scores as a group. AUC treats ties as half a win.
        order = np.argsort(-s, kind="stable")
        ysort, ssort = y[order], s[order]
        starts = np.r_[0, np.flatnonzero(np.diff(ssort) != 0) + 1]
        ends = np.r_[starts[1:], len(y)]
        p = n = 0
        area = 0.
        precision_area = 0.
        for start, end in zip(starts, ends):
            dp = int(np.sum(ysort[start:end] == 1))
            dn = int(end - start) - dp
            area += dn * (p + dp / 2)
            p += dp
            n += dn
            precision_area += (dp / pos) * (p / (p + n))
        auc = area / (pos * neg)
        ap = precision_area
    return {"eligible_samples": int(len(y)), "excluded_samples": int(len(valid)-len(y)),
            "positives": pos, "negatives": neg, "tp": tp, "fp": fp, "tn": tn, "fn": fn,
            "precision": ratio(tp, tp+fp), "recall": ratio(tp, pos),
            "false_positive_rate": ratio(fp, neg), "f1": ratio(2*tp, 2*tp+fp+fn),
            "roc_auc": auc, "average_precision": ap, "cutoff": cutoff}
