"""Deterministic synthetic trajectories and degradation labels."""
from __future__ import annotations

import numpy as np


def make_synthetic_trajectory(n: int = 200, seed: int = 7) -> dict[str, np.ndarray]:
    rng = np.random.default_rng(seed)
    t = np.linspace(0.0, 20.0, n)
    gt = np.c_[0.15*t, np.sin(0.4*t), 0.3*np.cos(0.2*t)]
    noise = rng.normal(0.0, 0.015, size=gt.shape)
    est = gt + noise
    quality = np.ones(n) * 0.9
    quality[n//3: n//2] = 0.35
    quality[2*n//3: 2*n//3 + n//10] = 0.15
    failure = quality < 0.4
    return {"time": t, "gt_xyz": gt, "est_xyz": est, "vision_quality": quality, "failure_label": failure}
