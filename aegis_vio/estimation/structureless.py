"""Two-pose structureless stereo ESKF update with a stochastic pose clone."""
from __future__ import annotations

import numpy as np

from aegis_vio.core.state import VIOState
from aegis_vio.estimation.ekf import ErrorStateEKF, rotation_matrix, skew
from aegis_vio.estimation.reprojection import projection

POSE = [0, 1, 2, 6, 7, 8]


def nullspace_factor(current, clone, point_w, pixels, intrinsics, transforms):
    """Three views: anchor left/right and current left; eliminate 3D feature error.

    The world point is a nuisance linearization point, not an absolute position
    observation. Hx order is current 15D followed by clone [dp,dtheta].
    """
    z = np.asarray(pixels, float)
    if z.shape != (3, 2) or not np.isfinite(z).all():
        raise ValueError("Expected three finite pixel observations")
    hx, hf, residual = [], [], []
    for i, (state, K, T) in enumerate(zip((clone, clone, current), intrinsics, transforms)):
        predicted, h = projection(state, point_w, K, T)
        block = np.zeros((2, 21))
        if i < 2:
            block[:, 15:] = h[:, POSE]
        else:
            block[:, :15] = h
        hx.append(block)
        hf.append(-h[:, :3])
        residual.append(z[i]-predicted)
    Hx, Hf, r = np.vstack(hx), np.vstack(hf), np.concatenate(residual)
    U, s, _ = np.linalg.svd(Hf, full_matrices=True)
    if s[-1] <= 1e-8*s[0]:
        raise ValueError("Degenerate landmark geometry")
    N = U[:, 3:].T
    return N @ Hx, N @ r


class StructurelessStereoEKF:
    """Augment one past pose with exact cross-covariance, then marginalize it."""

    def __init__(self, ekf: ErrorStateEKF):
        self.ekf = ekf
        self.clone = None
        self.cross = self.clone_cov = None

    def anchor(self):
        if self.clone is not None:
            raise ValueError("Discard prior clone before augmenting")
        s = self.ekf.state
        self.clone = VIOState(p_wb=s.p_wb.copy(), q_wb=s.q_wb.copy())
        P = s.covariance
        self.cross = P[:, POSE].copy()
        self.clone_cov = P[np.ix_(POSE, POSE)].copy()

    def discard(self):
        self.clone = self.cross = self.clone_cov = None

    def propagate(self, accel, gyro, dt):
        state = self.ekf.propagate(accel, gyro, dt)
        if self.clone is not None:
            self.cross = self.ekf.last_transition @ self.cross
        return state

    def augmented_covariance(self):
        if self.clone is None:
            raise ValueError("No stochastic pose clone")
        return np.block([[self.ekf.state.covariance, self.cross],
                         [self.cross.T, self.clone_cov]])

    def update(self, tracks, intrinsics, transforms, sigma_px=1.5):
        """Use disjoint stereo feature tracks; gate 3D projected residuals.

        Each track contains a triangulated anchor-left point and three measured
        pixels. The PnP pose is never used as a filter measurement.
        """
        if self.clone is None or not np.isfinite(sigma_px) or sigma_px <= 0:
            raise ValueError("Need a clone and positive pixel noise")
        P = self.augmented_covariance()
        state = self.ekf.state
        clone = self.clone
        T = transforms[0]
        R = rotation_matrix(clone.q_wb)
        Hs, rs = [], []
        for point, pixels in tracks:
            point_w = clone.p_wb + R @ (T[:3, :3] @ point + T[:3, 3])
            try:
                H, r = nullspace_factor(state, clone, point_w, pixels, intrinsics, transforms)
                H, r = H/sigma_px, r/sigma_px
                S = H @ P @ H.T + np.eye(3)
                # 99% chi-square gate for three projected pixel residuals.
                if float(r @ np.linalg.solve(S, r)) <= 11.34486673:
                    Hs.append(H)
                    rs.append(r)
            except (ValueError, np.linalg.LinAlgError):
                continue
        count = len(Hs)
        if count < 4:
            self.discard()
            return {"updated": False, "features": count, "nis": None, "dof": 0}
        H, r = np.vstack(Hs), np.concatenate(rs)
        S = H @ P @ H.T + np.eye(len(r))
        K = np.linalg.solve(S, H @ P).T
        dx = K @ r
        nis = float(r @ np.linalg.solve(S, r))
        I_KH = np.eye(21)-K @ H
        post = I_KH @ P @ I_KH.T + K @ K.T
        # The clone is discarded after the joint update. Retain the current
        # marginal (not a conditional covariance) and reset its right error.
        reset = np.eye(15)
        reset[6:9, 6:9] -= .5*skew(dx[6:9])
        state.inject_error(dx[:15])
        state.covariance = self.ekf._stabilize_covariance(reset @ post[:15, :15] @ reset.T)
        self.discard()
        return {"updated": True, "features": count, "nis": nis, "dof": len(r)}
