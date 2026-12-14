"""Causal diagnostics and future relative-drift prediction (not a safety certificate)."""
from __future__ import annotations

import numpy as np
from scipy.optimize import minimize
from scipy.special import expit

FEATURES = ("risk", "visual_quality", "log_nis", "missing_nis", "update",
            "risk_mean", "quality_mean", "missing_update_fraction", "estimated_speed")


def features(times, risk, quality, nis, updated, position, window_s=.5):
    """Only samples at or before each timestamp enter the features."""
    t = np.asarray(times, float)
    r, q, n, u = (np.asarray(v, float) for v in (risk, quality, nis, updated))
    p = np.asarray(position, float)
    if (t.ndim != 1 or len(t) == 0 or np.any(np.diff(t) <= 0)
            or not np.isfinite(t).all() or window_s <= 0
            or any(v.shape != t.shape for v in (r, q, n, u))
            or p.shape != (len(t), 3) or not np.isfinite(p).all()
            or not np.isfinite(r).all() or not np.isfinite(q).all()
            or not np.isin(u, [0, 1]).all() or np.any(np.isinf(n))
            or np.any(n[np.isfinite(n)] < 0)):
        raise ValueError("Invalid diagnostic stream")
    out = []
    for i, now in enumerate(t):
        j = int(np.searchsorted(t, now-window_s, side="left"))
        speed = np.linalg.norm(p[i]-p[i-1])/(now-t[i-1]) if i else 0.
        out.append([r[i], q[i], np.log1p(n[i]) if np.isfinite(n[i]) else 0.,
                    float(not np.isfinite(n[i])), u[i], np.mean(r[j:i+1]),
                    np.mean(q[j:i+1]), 1-np.mean(u[j:i+1]), speed])
    return np.asarray(out)


def drift_labels(times, estimate, truth, horizon_s=1., threshold_m=.15, max_gap_s=.15):
    """Label endpoint displacement error, not absolute position failure.

    The first sample at/after t+h is used, at most max_gap_s later.
    Missing truth, invalid intervals, or incomplete horizons are censored.
    """
    t, e, g = (np.asarray(v, float) for v in (times, estimate, truth))
    if (t.ndim != 1 or not np.isfinite(t).all() or np.any(np.diff(t) <= 0)
            or e.shape != (len(t), 3) or g.shape != e.shape
            or not np.isfinite(e).all()
            or not np.isfinite([horizon_s, threshold_m, max_gap_s]).all()
            or min(horizon_s, threshold_m, max_gap_s) <= 0):
        raise ValueError("Invalid drift-label inputs")
    y = np.full(len(t), -1, int)
    for i, now in enumerate(t):
        j = int(np.searchsorted(t, now+horizon_s-1e-9, side="left"))
        if (j >= len(t) or j <= i or t[j]-now-horizon_s > max_gap_s
                or np.max(np.diff(t[i:j+1])) > max_gap_s
                or not np.isfinite(g[i:j+1]).all()):
            continue
        drift = np.linalg.norm((e[j]-e[i])-(g[j]-g[i]))
        y[i] = int(drift >= threshold_m)
    return y


def fit_logistic(X, y, l2=.01):
    """Standardized L2 logistic regression; no GT-derived feature or test fit."""
    X, y = np.asarray(X, float), np.asarray(y, int)
    if (X.ndim != 2 or y.shape != (len(X),) or not np.isfinite(X).all()
            or not np.isin(y, [0, 1]).all() or not np.isfinite(l2) or l2 <= 0):
        raise ValueError("Invalid training data")
    if len(np.unique(y)) != 2:
        raise ValueError("Training requires both classes")
    mu, sigma = X.mean(axis=0), X.std(axis=0)
    sigma = np.where(sigma > 1e-9, sigma, 1.)
    A = np.column_stack((np.ones(len(X)), (X-mu)/sigma))

    def objective(w):
        z = A @ w
        loss = np.mean(np.logaddexp(0., z)-y*z) + .5*l2*np.dot(w[1:], w[1:])
        grad = A.T @ (expit(z)-y)/len(y)
        grad[1:] += l2*w[1:]
        return loss, grad

    result = minimize(objective, np.zeros(A.shape[1]), jac=True, method="L-BFGS-B")
    if not result.success or not np.isfinite(result.x).all():
        raise ValueError(f"Training failed: {result.message}")
    return {"mean": mu.tolist(), "std": sigma.tolist(),
            "weights": result.x.tolist(), "l2": l2}


def predict(model, X):
    X = np.asarray(X, float)
    mu, sd, w = (np.asarray(model[k], float) for k in ("mean", "std", "weights"))
    if (X.ndim != 2 or X.shape[1] != len(mu) or sd.shape != mu.shape
            or w.shape != (len(mu)+1,) or not np.isfinite(X).all()
            or not np.isfinite(w).all() or not np.isfinite(mu).all()
            or not np.isfinite(sd).all() or np.any(sd <= 0)):
        raise ValueError("Invalid model or features")
    return expit(w[0]+((X-mu)/sd) @ w[1:])


def select_cutoff(y, scores, max_fpr=.10):
    """Select highest recall under empirical FPR cap on calibration only."""
    y, s = np.asarray(y, int), np.asarray(scores, float)
    if (y.shape != s.shape or set(np.unique(y)) != {0, 1}
            or not np.isfinite(s).all() or np.any((s < 0) | (s > 1))
            or not 0 <= max_fpr <= 1):
        raise ValueError("Calibration requires two classes and finite probabilities")
    choices = np.unique(np.r_[0., s, 1.])
    best = None
    for cutoff in choices:
        pred = s >= cutoff
        fpr = np.mean(pred[y == 0])
        recall = np.mean(pred[y == 1])
        if fpr <= max_fpr:
            candidate = (recall, -fpr, cutoff)
            if best is None or candidate > best:
                best = candidate
    if best is None:
        raise ValueError("No cutoff satisfies the calibration constraint")
    return float(best[2])
