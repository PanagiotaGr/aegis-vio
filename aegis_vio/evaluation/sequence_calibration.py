"""Sequence-disjoint evaluation; correlated frames are not independent trials."""
from collections.abc import Mapping

import numpy as np
from scipy.stats import chi2

from aegis_vio.evaluation.covariance_calibration import coverage_metrics, valid_nees


def evaluate_sequences(
    calibration: Mapping[str, object],
    evaluation: Mapping[str, object],
    *,
    scale: float,
    dof: int = 3,
) -> dict:
    """Evaluate a frozen scale on named held-out sequences, equally weighted.

    The caller must establish sequence provenance; names alone cannot detect
    duplicated or overlapping recordings. No confidence interval is inferred
    from correlated frames.
    """
    if not calibration or not evaluation or set(calibration) & set(evaluation):
        raise ValueError("Require disjoint nonempty calibration/evaluation sequences")
    if any(not isinstance(name, str) or not name.strip()
           for name in (*calibration, *evaluation)):
        raise ValueError("Require nonempty sequence names")
    if not isinstance(dof, int) or dof < 1:
        raise ValueError("Invalid degrees of freedom")
    for values in calibration.values():
        valid_nees(values)
    per_sequence = {
        name: coverage_metrics(values, scale=scale, dof=dof)
        for name, values in sorted(evaluation.items())
    }
    levels = next(iter(per_sequence.values()))["coverage"]
    return {
        "calibration_sequences": sorted(calibration),
        "evaluation_sequences": len(per_sequence),
        "scale": float(scale),
        "per_sequence": per_sequence,
        "macro_coverage": {
            level: float(np.mean([m["coverage"][level] for m in per_sequence.values()]))
            for level in levels
        },
        "macro_mean_nees": float(np.mean([m["mean_nees"] for m in per_sequence.values()])),
        "scope": "Sequence-balanced descriptive diagnostics; not calibrated safety probability.",
    }


def fit_sequence_balanced(calibration: Mapping[str, object], *, target=.95, dof=3):
    """Fit the macro empirical NEES quantile using calibration recordings only.

    Each recording has equal total weight regardless of valid frame count.
    The scale is >= 1. This is not a finite-sample coverage guarantee.
    """
    if not calibration or not 0 < target < 1 or type(dof) is not int or dof < 1:
        raise ValueError("Invalid calibration configuration")
    if any(not isinstance(name, str) or not name.strip() for name in calibration):
        raise ValueError("Invalid calibration sequence names")
    arrays = [valid_nees(calibration[name]) for name in sorted(calibration)]
    values = np.concatenate(arrays)
    weights = np.concatenate([np.full(len(x), 1. / len(x)) for x in arrays])
    order = np.argsort(values, kind="stable")
    cdf = np.cumsum(weights[order]) / len(arrays)
    index = min(int(np.searchsorted(cdf, target - 1e-12)), len(values) - 1)
    quantile = float(values[order[index]])
    return max(1., quantile / float(chi2.ppf(target, dof)))


def fit_and_evaluate(calibration, evaluation, *, target=.95, dof=3):
    """Fit on calibration only and report frozen held-out results against scale 1."""
    if not evaluation or set(calibration) & set(evaluation):
        raise ValueError("Require disjoint nonempty calibration/evaluation sequences")
    scale = fit_sequence_balanced(calibration, target=target, dof=dof)
    report = evaluate_sequences(calibration, evaluation, scale=scale, dof=dof)
    report["target"] = float(target)
    report["baseline"] = evaluate_sequences(calibration, evaluation, scale=1., dof=dof)
    report["relative_stddev_multiplier"] = float(np.sqrt(scale))
    report["fit_method"] = "equal-recording-weight empirical NEES quantile"
    return report
