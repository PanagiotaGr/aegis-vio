"""Deterministic synthetic scenarios for uncertainty-aware VIO experiments."""
from __future__ import annotations

from dataclasses import dataclass

import numpy as np


@dataclass(frozen=True)
class SimulationConfig:
    """Configuration for a synthetic trajectory and degradation scenario."""

    seed: int = 7
    duration_s: float = 12.0
    dt: float = 0.05
    radius_m: float = 2.0
    vertical_rate_mps: float = 0.03
    camera_noise_m: float = 0.03
    imu_noise_scale: float = 1.0
    blur_start_s: float | None = None
    low_light_start_s: float | None = None
    dropout_start_s: float | None = None
    aggressive_motion_start_s: float | None = None


@dataclass(frozen=True)
class SyntheticSequence:
    """Synthetic sensor and ground-truth sequence."""

    timestamps: np.ndarray
    gt_position: np.ndarray
    visual_position: np.ndarray
    accel: np.ndarray
    gyro: np.ndarray
    vision_quality: np.ndarray
    failure_label: np.ndarray


def _quality_after(t: np.ndarray, start: float | None, nominal: float, degraded: float) -> np.ndarray:
    q = np.full_like(t, nominal, dtype=float)
    if start is not None:
        ramp = np.clip((t - start) / 2.0, 0.0, 1.0)
        q = nominal * (1.0 - ramp) + degraded * ramp
    return q


def generate_synthetic_sequence(config: SimulationConfig) -> SyntheticSequence:
    """Generate a deterministic circular trajectory with optional degradation."""
    rng = np.random.default_rng(config.seed)
    timestamps = np.arange(0.0, config.duration_s + config.dt, config.dt)
    omega = 2.0 * np.pi / max(config.duration_s, config.dt)
    gt = np.column_stack(
        [
            config.radius_m * np.cos(omega * timestamps),
            config.radius_m * np.sin(omega * timestamps),
            config.vertical_rate_mps * timestamps,
        ]
    )
    vel = np.gradient(gt, config.dt, axis=0)
    accel_world = np.gradient(vel, config.dt, axis=0)
    gyro = np.column_stack(
        [
            np.zeros_like(timestamps),
            np.zeros_like(timestamps),
            np.full_like(timestamps, omega),
        ]
    )
    if config.aggressive_motion_start_s is not None:
        idx = timestamps >= config.aggressive_motion_start_s
        gyro[idx, 2] *= 3.0
        accel_world[idx] *= 2.0

    blur_q = _quality_after(timestamps, config.blur_start_s, 1.0, 0.25)
    light_q = _quality_after(timestamps, config.low_light_start_s, 1.0, 0.30)
    dropout_q = _quality_after(timestamps, config.dropout_start_s, 1.0, 0.15)
    vision_quality = np.clip((blur_q + light_q + dropout_q) / 3.0, 0.0, 1.0)
    measurement_scale = config.camera_noise_m * (1.0 + 8.0 * (1.0 - vision_quality))
    visual = gt + rng.normal(scale=measurement_scale[:, None], size=gt.shape)
    accel = accel_world + rng.normal(scale=0.02 * config.imu_noise_scale, size=gt.shape)
    gyro = gyro + rng.normal(scale=0.002 * config.imu_noise_scale, size=gyro.shape)
    failure = vision_quality < 0.5
    return SyntheticSequence(timestamps, gt, visual, accel, gyro, vision_quality, failure)
