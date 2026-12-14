"""Conservative scan and benchmark geometry for the simulation only."""
from __future__ import annotations

import numpy as np


def laser_clearance(ranges, angle_min, angle_increment, range_min, range_max):
    """Return minimum radial and forward-corridor clearance in metres.

    Positive infinity represents no return. NaN, negative infinity and
    out-of-range finite measurements are unknown, not free space.
    """
    r = np.asarray(ranges, float)
    if (r.ndim != 1 or len(r) < 20 or not np.isfinite(
            [angle_min, angle_increment, range_min, range_max]).all()
            or angle_increment <= 0 or range_min < 0 or range_max < .6
            or angle_increment*(len(r)-1) < 6.0):
        return 0., 0.
    valid = np.isposinf(r) | (np.isfinite(r) & (r >= range_min) & (r <= range_max))
    if not valid.all():
        return 0., 0.
    a = angle_min + np.arange(len(r))*angle_increment
    hits = np.where(np.isposinf(r), range_max, r)
    x, y = hits*np.cos(a), hits*np.sin(a)
    front = hits[(x > 0) & (np.abs(y) <= .28)]
    return float(hits.min()), float(front.min()) if len(front) else range_max


def gated_velocity(linear, angular, clearance, risk, fresh, require_vio=True):
    """Bound commands; no reverse; fail closed on missing/stale data."""
    radial, forward = clearance
    if (not fresh or not np.isfinite([linear, angular, radial, forward]).all()
            or radial <= .28 or (require_vio and (
                not np.isfinite(risk) or not 0 <= risk < .75))):
        return 0., 0.
    scale = min(1., (.75-risk)/.4) if require_vio else 1.
    v = float(np.clip(linear, 0., .20))*scale
    w = float(np.clip(angular, -.6, .6))*scale
    if forward <= .43:
        v = 0.
    return v, w


def box_clearance(xy, center=(1.1, 0.), half=(.18, .35), radius=.25):
    """Signed distance of a conservative circular footprint from a box."""
    p = np.asarray(xy, float)
    if p.shape[-1] != 2 or not np.isfinite(p).all():
        raise ValueError("Expected finite XY coordinates")
    q = np.abs(p-np.asarray(center))-np.asarray(half)
    distance = np.linalg.norm(np.maximum(q, 0), axis=-1)+np.minimum(np.max(q, axis=-1), 0)
    return distance-radius
