"""Uncertainty, consistency, and risk metrics."""
from __future__ import annotations

import numpy as np


def covariance_trace(P: np.ndarray) -> float:
    return float(np.trace(np.asarray(P, dtype=float)))


def covariance_logdet(P: np.ndarray) -> float:
    sign, logdet = np.linalg.slogdet(np.asarray(P, dtype=float))
    if sign <= 0:
        raise ValueError("Covariance must be positive definite for logdet")
    return float(logdet)


def gaussian_entropy_proxy(P: np.ndarray) -> float:
    n = P.shape[0]
    return float(0.5 * (n * (1.0 + np.log(2.0 * np.pi)) + covariance_logdet(P)))


def nees(error: np.ndarray, covariance: np.ndarray) -> float:
    e = np.asarray(error, dtype=float).reshape(-1)
    P = np.asarray(covariance, dtype=float)
    return float(e.T @ np.linalg.pinv(P) @ e)


def nis(innovation: np.ndarray, innovation_covariance: np.ndarray) -> float:
    r = np.asarray(innovation, dtype=float).reshape(-1)
    S = np.asarray(innovation_covariance, dtype=float)
    return float(r.T @ np.linalg.pinv(S) @ r)


def uncertainty_risk_score(P: np.ndarray, vision_quality: float, innovation_score: float = 0.0, trace_scale: float = 1.0) -> float:
    tr = covariance_trace(P) / max(trace_scale, 1e-12)
    cov_term = tr / (1.0 + tr)
    vision_term = 1.0 - float(np.clip(vision_quality, 0.0, 1.0))
    innov_term = float(np.clip(innovation_score / (1.0 + innovation_score), 0.0, 1.0))
    return float(np.clip(0.45 * cov_term + 0.35 * vision_term + 0.20 * innov_term, 0.0, 1.0))


def is_psd(P: np.ndarray, atol: float = 1e-9) -> bool:
    return bool(np.min(np.linalg.eigvalsh(0.5 * (P + P.T))) >= -atol)
