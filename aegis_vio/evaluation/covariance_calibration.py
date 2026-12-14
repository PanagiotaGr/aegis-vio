"""Post-hoc covariance calibration with frozen, sequence-disjoint evaluation."""
from __future__ import annotations

import numpy as np
from scipy.stats import chi2


def valid_nees(values):
    x = np.asarray(values, float)
    if x.ndim != 1 or np.any(np.isinf(x)) or np.any(x[np.isfinite(x)] < 0):
        raise ValueError("NEES must be a vector of nonnegative finite values or NaN")
    x = x[np.isfinite(x)]
    if not len(x):
        raise ValueError("No valid ground-truth NEES samples")
    return x


def fit_inflation(values, target=.95, dof=3):
    """Fit scalar s>=1 such that empirical calibration-set coverage reaches target.

    This is empirical calibration on correlated data, not a conformal or
    statistical guarantee on a new sequence.
    """
    if not 0 < target < 1 or not isinstance(dof, int) or dof < 1:
        raise ValueError("Invalid target or degrees of freedom")
    x = valid_nees(values)
    rank = max(0, min(len(x)-1, int(np.ceil(target*len(x)))-1))
    return max(1., float(np.sort(x)[rank] / chi2.ppf(target, dof)))


def coverage_metrics(values, scale=1., dof=3):
    if not np.isfinite(scale) or scale <= 0 or dof < 1:
        raise ValueError("Invalid scale or degrees of freedom")
    x = valid_nees(values) / scale
    return {"samples": len(x), "mean_nees": float(x.mean()),
            "median_nees": float(np.median(x)), "inflation": float(scale),
            "coverage": {str(p): float(np.mean(x <= chi2.ppf(p, dof)))
                         for p in (.5, .9, .95, .99)}}
