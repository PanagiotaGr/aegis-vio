"""Offline research prototype for planar scan admission; not a safety system."""
from collections import OrderedDict
from dataclasses import dataclass

import numpy as np


def _covariance(value, size):
    a = np.asarray(value, dtype=float)
    if a.shape != (size, size) or not np.isfinite(a).all():
        raise ValueError("invalid covariance")
    if not np.allclose(a, a.T, atol=1e-10, rtol=0):
        raise ValueError("asymmetric covariance")
    if np.linalg.eigvalsh(a)[0] < -1e-10:
        raise ValueError("non-PSD covariance")
    return (a + a.T) / 2


def transform(points, pose):
    p, x = np.asarray(points, dtype=float), np.asarray(pose, dtype=float)
    if p.ndim != 2 or p.shape[1] != 2 or not len(p) or x.shape != (3,):
        raise ValueError("expected nonempty Nx2 points and SE(2) pose")
    if not np.isfinite(p).all() or not np.isfinite(x).all():
        raise ValueError("nonfinite geometry")
    c, s = np.cos(x[2]), np.sin(x[2])
    r = np.array([[c, -s], [s, c]])
    return p @ r.T + x[:2]


def spatial_score(points, pose, pose_cov, point_cov, scale=1.0):
    """Maximum linearized endpoint score, not a guaranteed protection level."""
    if not np.isfinite(scale) or scale <= 0:
        raise ValueError("scale must be positive")
    q = transform(points, pose) - np.asarray(pose)[:2]
    p = _covariance(pose_cov, 3)
    z = _covariance(point_cov, 2)
    theta = pose[2]
    c, s = np.cos(theta), np.sin(theta)
    r = np.array([[c, -s], [s, c]])
    j = np.zeros((len(q), 2, 3))
    j[:, 0, 0] = j[:, 1, 1] = 1
    j[:, 0, 2], j[:, 1, 2] = -q[:, 1], q[:, 0]
    cov = j @ p @ j.transpose(0, 2, 1) + r @ z @ r.T
    return float(scale * np.sqrt(max(0.0, np.linalg.eigvalsh(cov).max())))


@dataclass(frozen=True)
class Scan:
    stamp: int
    points: np.ndarray


class Quarantine:
    """Bounded offline FIFO; correction callback must verify historical pose externally."""

    def __init__(self, tolerance, capacity=50, max_age=100):
        if not np.isfinite(tolerance) or tolerance <= 0 or capacity < 1 or max_age < 1:
            raise ValueError("invalid policy configuration")
        self.tolerance = tolerance
        self.capacity = capacity
        self.max_age = max_age
        self.pending = OrderedDict()
        self.last = -1
        self.now = -1
        self.expired = self.evicted = self.rejected = self.released = 0

    def advance(self, now):
        if now < self.now:
            raise ValueError("clock went backwards")
        self.now = now
        for stamp in list(self.pending):
            if now - stamp >= self.max_age:
                del self.pending[stamp]
                self.expired += 1

    def admit(self, scan, healthy, score):
        if scan.stamp <= self.last or scan.stamp < self.now:
            self.rejected += 1
            return "reject"
        self.advance(scan.stamp)
        self.last = scan.stamp
        points = np.array(scan.points, dtype=float, copy=True)
        if points.ndim != 2 or points.shape[1] != 2 or not len(points):
            self.rejected += 1
            return "reject"
        if not np.isfinite(points).all():
            self.rejected += 1
            return "reject"
        if healthy and np.isfinite(score) and 0 <= score <= self.tolerance:
            return "commit"
        points.setflags(write=False)
        self.pending[scan.stamp] = Scan(scan.stamp, points)
        if len(self.pending) > self.capacity:
            self.pending.popitem(last=False)
            self.evicted += 1
        return "quarantine"

    def release(self, stamp, now, corrected_pose, pose_cov, point_cov, *,
                verified, healthy, correction_stamp, scale=1.0):
        self.advance(now)
        if (stamp not in self.pending or correction_stamp != stamp
                or not verified or not healthy):
            return None
        scan = self.pending[stamp]
        score = spatial_score(scan.points, corrected_pose, pose_cov, point_cov, scale)
        if score > self.tolerance or not np.isfinite(score):
            return None
        points = transform(scan.points, corrected_pose)
        del self.pending[stamp]
        self.released += 1
        return points
