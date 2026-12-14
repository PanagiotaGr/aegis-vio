"""Metric stereo visual odometry using rectification, ORB and temporal PnP.

Landmarks are triangulated from sensor images, not ground truth or known maps.
This is a frame-to-frame VO front end, not a jointly optimized SLAM backend.
"""
from __future__ import annotations

import cv2
import numpy as np


class StereoVO:
    def __init__(self, K0, D0, K1, D1, T_b_c0, T_b_c1, size, T_w_b):
        T_10 = np.linalg.inv(T_b_c1) @ T_b_c0
        R1, R2, P1, P2, _, _, _ = cv2.stereoRectify(
            K0, np.asarray(D0).reshape(-1, 1), K1, np.asarray(D1).reshape(-1, 1),
            tuple(size), np.ascontiguousarray(T_10[:3, :3]),
            np.ascontiguousarray(T_10[:3, 3].reshape(3, 1)),
            flags=cv2.CALIB_ZERO_DISPARITY, alpha=0,
        )
        self.maps = [
            cv2.initUndistortRectifyMap(K, D, R, P, tuple(size), cv2.CV_32FC1)
            for K, D, R, P in ((K0, D0, R1, P1), (K1, D1, R2, P2))
        ]
        self.size = tuple(size)
        self.P1, self.P2 = P1, P2
        self.K = P1[:, :3].copy()
        self.T_b_rect = T_b_c0.copy()
        self.T_b_rect[:3, :3] = T_b_c0[:3, :3] @ R1.T
        self.T_w_rect = T_w_b @ self.T_b_rect
        self.orb = cv2.ORB_create(nfeatures=1200)
        self.matcher = cv2.BFMatcher(cv2.NORM_HAMMING)
        self.anchor = None
        self.last_stereo_observations = None
        self.frame_diagnostics = {"left": 0, "right": 0, "ratio_matches": 0, "epipolar_matches": 0, "landmarks": 0}

    def _matches(self, a, b):
        if a is None or b is None or len(b) < 2:
            return []
        return [pair[0] for pair in self.matcher.knnMatch(a, b, k=2)
                if len(pair) == 2 and pair[0].distance < 0.75 * pair[1].distance]

    def _frame(self, left, right):
        self.last_stereo_observations = None
        if left.shape[::-1] != self.size or right.shape[::-1] != self.size:
            raise ValueError("Grayscale image dimensions must match calibration")
        images = [cv2.remap(im, *maps, cv2.INTER_LINEAR)
                  for im, maps in zip((left, right), self.maps)]
        (kl, dl), (kr, dr) = [self.orb.detectAndCompute(im, None) for im in images]
        pairs = self._matches(dl, dr)
        self.frame_diagnostics = {"left": len(kl), "right": len(kr), "ratio_matches": len(pairs), "epipolar_matches": 0, "landmarks": 0}
        pairs = [m for m in pairs if abs(kl[m.queryIdx].pt[1] - kr[m.trainIdx].pt[1]) < 2
                 and kl[m.queryIdx].pt[0] - kr[m.trainIdx].pt[0] > 0.5]
        self.frame_diagnostics["epipolar_matches"] = len(pairs)
        if len(pairs) < 8:
            return kl, dl, None
        a = np.array([kl[m.queryIdx].pt for m in pairs], float)
        b = np.array([kr[m.trainIdx].pt for m in pairs], float)
        x = cv2.triangulatePoints(self.P1, self.P2, a.T, b.T)
        valid = np.abs(x[3]) > 1e-10
        xyz = np.full((len(pairs), 3), np.nan)
        xyz[valid] = (x[:3, valid] / x[3, valid]).T
        valid &= np.isfinite(xyz).all(axis=1) & (xyz[:, 2] > 0.15) & (xyz[:, 2] < 30)
        idx = [m.queryIdx for m, keep in zip(pairs, valid) if keep]
        self.frame_diagnostics["landmarks"] = len(idx)
        anchor = (xyz[valid], dl[idx]) if len(idx) >= 8 else None
        if anchor is not None:
            self.last_stereo_observations = (xyz[valid], dl[idx], a[valid], b[valid])
        return kl, dl, anchor

    def update(self, left, right):
        kp, desc, new_anchor = self._frame(left, right)
        if self.anchor is None:
            self.anchor = new_anchor
            return None, {"inliers": 0, "matches": 0, "initialized": new_anchor is not None}
        points, old_desc = self.anchor
        matches = self._matches(old_desc, desc)
        if len(matches) < 8 or new_anchor is None:
            return None, {"inliers": 0, "matches": len(matches), "initialized": True}
        obj = np.array([points[m.queryIdx] for m in matches], np.float64)
        uv = np.array([kp[m.trainIdx].pt for m in matches], np.float64)
        ok, rv, tv, inliers = cv2.solvePnPRansac(
            obj, uv, self.K, None, iterationsCount=150, reprojectionError=3.0,
            confidence=0.999, flags=cv2.SOLVEPNP_EPNP,
        )
        n = 0 if inliers is None else len(inliers)
        diag = {"inliers": n, "matches": len(matches), "initialized": True}
        if not ok or n < 8 or n / len(matches) < 0.35:
            return None, diag
        idx = inliers.ravel()
        rv, tv = cv2.solvePnPRefineLM(obj[idx], uv[idx], self.K, None, rv, tv)
        transform = np.eye(4)
        transform[:3, :3] = cv2.Rodrigues(rv)[0]
        transform[:3, 3] = tv.ravel()
        if not np.isfinite(transform).all() or np.linalg.norm(tv) > 2.0:
            return None, diag
        self.T_w_rect = self.T_w_rect @ np.linalg.inv(transform)
        self.anchor = new_anchor
        diag["inlier_ratio"] = n / len(matches)
        return self.T_w_rect @ np.linalg.inv(self.T_b_rect), diag
