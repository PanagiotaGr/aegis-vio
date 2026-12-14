import cv2
import numpy as np

from aegis_vio.frontend.stereo_vo import StereoVO


def test_metric_stereo_vo_on_translated_texture():
    rng = np.random.default_rng(42)
    left = rng.integers(0, 256, (240, 320), np.uint8)
    left = cv2.GaussianBlur(left, (3, 3), 0)
    right = np.roll(left, -12, axis=1)
    K = np.array([[240., 0, 160], [0, 240., 120], [0, 0, 1]])
    T0, T1 = np.eye(4), np.eye(4)
    T1[0, 3] = 0.12
    vo = StereoVO(K, np.zeros(5), K, np.zeros(5), T0, T1, (320, 240), np.eye(4))
    pose, diag = vo.update(left, right)
    assert pose is None and diag["initialized"]
    pose, diag = vo.update(np.roll(left, -2, axis=1), np.roll(right, -2, axis=1))
    assert pose is not None
    assert diag["inliers"] >= 8
    assert 0.005 < pose[0, 3] < 0.08
