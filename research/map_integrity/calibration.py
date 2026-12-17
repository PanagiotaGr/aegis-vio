"""Descriptive sequence-balanced calibration; no distribution-free guarantee."""
import numpy as np


def _ratios(sequences):
    if not sequences:
        raise ValueError("at least one sequence is required")
    result = {}
    for key, pair in sequences.items():
        errors, scores = (np.asarray(x, dtype=float) for x in pair)
        if (errors.ndim != 1 or scores.shape != errors.shape or not len(errors)
                or not np.isfinite(errors).all() or not np.isfinite(scores).all()
                or (errors < 0).any() or (scores <= 0).any()):
            raise ValueError("invalid error or nominal score")
        ratios = errors / scores
        if not np.isfinite(ratios).all():
            raise ValueError("nonfinite error-to-score ratio")
        result[key] = ratios
    return result


def fit_scale(calibration, target=0.95):
    """Weighted empirical quantile, equal total weight per recording."""
    if not 0 < target < 1:
        raise ValueError("target must be between zero and one")
    ratios = _ratios(calibration)
    values = np.concatenate(list(ratios.values()))
    weights = np.concatenate([
        np.full(len(a), 1 / (len(ratios) * len(a))) for a in ratios.values()
    ])
    order = np.argsort(values)
    index = min(int(np.searchsorted(np.cumsum(weights[order]), target)), len(order) - 1)
    return max(1e-12, float(values[order[index]]))


def evaluate_scale(calibration_ids, evaluation, scale):
    """Reject recording-ID leakage; actual provenance still requires external audit."""
    if not np.isfinite(scale) or scale <= 0:
        raise ValueError("scale must be finite and positive")
    if set(calibration_ids) & set(evaluation):
        raise ValueError("calibration and evaluation recording IDs overlap")
    ratios = _ratios(evaluation)
    per_sequence = {k: float(np.mean(v <= scale)) for k, v in ratios.items()}
    return {"scale": float(scale), "per_sequence": per_sequence,
            "macro_coverage": float(np.mean(list(per_sequence.values()))),
            "micro_coverage": float(np.mean(np.concatenate(list(ratios.values())) <= scale))}
