"""Disjoint stereo feature-pair processing with direct pixel/IMU fusion."""
from __future__ import annotations

import cv2
import numpy as np

from aegis_vio.estimation.stereo_inertial import StereoInertial
from aegis_vio.estimation.structureless import StructurelessStereoEKF
from aegis_vio.uncertainty.metrics import uncertainty_risk_score


class StructurelessInertial(StereoInertial):
    def __init__(self, vo, ekf, adaptive=True, sigma_px=1.5):
        super().__init__(vo, ekf, adaptive=adaptive)
        self.backend = StructurelessStereoEKF(ekf)
        self.sigma_px = sigma_px
        self.tracks = None
        self.nis_dof = 0
        self.features = 0
        K0, K1 = vo.P1[:, :3], vo.P2[:, :3]
        if not np.allclose(vo.P1[:, 3], 0):
            raise ValueError("Expected left-rectified camera reference")
        right = vo.T_b_rect.copy()
        right[:3, 3] -= right[:3, :3] @ np.linalg.solve(K1, vo.P2[:, 3])
        self.transforms = (vo.T_b_rect, right, vo.T_b_rect)
        def k(K):
            return [K[0, 0], K[1, 1], K[0, 2], K[1, 2]]

        self.intrinsics = (k(K0), k(K1), k(K0))

    def advance(self, timestamp_ns):
        if self.time_ns is None or self.imu is None:
            return False
        dt = (int(timestamp_ns)-self.time_ns)*1e-9
        if dt < 0 or dt > .25:
            raise ValueError("Nonchronological sensor event or excessive IMU gap")
        if dt:
            self.backend.propagate(*self.imu, dt)
            self.time_ns = int(timestamp_ns)
        return True

    def push_stereo(self, timestamp_ns, left, right):
        if not self.advance(timestamp_ns):
            return False
        kp, desc, _ = self.vo._frame(left, right)
        self.nis, self.nis_dof, self.features = None, 0, 0
        if self.tracks is None:
            if self.vo.last_stereo_observations is not None:
                self.tracks = self.vo.last_stereo_observations
                self.backend.anchor()
            return False
        xyz, old_desc, uv_l, uv_r = self.tracks
        self.tracks = None  # Disjoint image pairs; never reuse these observations.
        matches = self.vo._matches(old_desc, desc)
        chosen, used = [], set()
        for m in sorted(matches, key=lambda match: match.distance):
            if m.trainIdx not in used:
                chosen.append(m)
                used.add(m.trainIdx)
        if len(chosen) < 8:
            self.quality = 0.
            self.backend.discard()
            return False
        obj = np.array([xyz[m.queryIdx] for m in chosen], np.float64)
        uv = np.array([kp[m.trainIdx].pt for m in chosen], np.float64)
        ok, _, _, inliers = cv2.solvePnPRansac(
            obj, uv, self.vo.K, None, iterationsCount=150, reprojectionError=3.,
            confidence=.999, flags=cv2.SOLVEPNP_EPNP,
        )
        if not ok or inliers is None or len(inliers) < 8 or len(inliers)/len(chosen) < .35:
            self.quality = 0.
            self.backend.discard()
            return False
        # PnP is only association gating, not a pose observation.
        self.quality = min(1., len(inliers)/50)*len(inliers)/len(chosen)
        rows = []
        used_right = set()
        for i in inliers.ravel():
            idx = chosen[i].queryIdx
            key = tuple(uv_r[idx])
            if key in used_right:
                continue
            used_right.add(key)
            rows.append((xyz[idx], np.array([uv_l[idx], uv_r[idx], uv[i]])))
            if len(rows) == 40:
                break
        sigma = self.sigma_px*np.sqrt(1+8*(1-self.quality)) if self.adaptive else self.sigma_px
        result = self.backend.update(rows, self.intrinsics, self.transforms, sigma)
        self.features = result["features"]
        self.nis, self.nis_dof = result["nis"], result["dof"]
        if result["updated"]:
            self.last_visual_ns = int(timestamp_ns)
            self.visual_updates += 1
        else:
            self.quality = 0.
        return result["updated"]

    def risk(self):
        if self.last_visual_ns is None or self.time_ns is None:
            return 1.
        age = (self.time_ns-self.last_visual_ns)*1e-9
        if age > .5:
            return 1.
        innovation = self.nis/self.nis_dof if self.nis_dof else 0.
        score = uncertainty_risk_score(self.ekf.state.position_covariance, self.quality,
                                       innovation_score=innovation, trace_scale=.1)
        return max(score, min(1., age/.5))
