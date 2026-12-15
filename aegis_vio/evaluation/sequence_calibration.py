"""Sequence-disjoint evaluation; correlated frames are not independent trials."""
from collections.abc import Mapping

import numpy as np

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
