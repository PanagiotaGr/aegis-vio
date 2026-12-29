import cv2
import numpy as np
import pytest

from aegis_vio.frontend.stereo_vo import StereoVO


def _make_vo():
    K = np.array([[240.0, 0, 160], [0, 240.0, 120], [0, 0, 1]])
    T0, T1 = np.eye(4), np.eye(4)
    T1[0, 3] = 0.12
    return StereoVO(K, np.zeros(5), K, np.zeros(5), T0, T1, (320, 240), np.eye(4))


def _keypoints(count=8):
    return [cv2.KeyPoint(float(i * 10 + 5), float(i * 5 + 5), 1.0) for i in range(count)]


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


def test_stereo_vo_guards_invalid_frames_and_sparse_matches(monkeypatch):
    vo = _make_vo()
    descriptors = np.zeros((2, 32), dtype=np.uint8)

    assert vo._matches(None, descriptors) == []
    assert vo._matches(descriptors, None) == []
    assert vo._matches(descriptors, descriptors[:1]) == []

    with pytest.raises(ValueError, match="dimensions"):
        vo._frame(np.zeros((239, 320), dtype=np.uint8), np.zeros((240, 320), dtype=np.uint8))

    monkeypatch.setattr(vo, "_matches", lambda left, right: [])
    _, _, anchor = vo._frame(np.zeros((240, 320), dtype=np.uint8), np.zeros((240, 320), dtype=np.uint8))
    assert anchor is None
    assert vo.frame_diagnostics["ratio_matches"] == 0


def test_stereo_vo_update_rejects_missing_anchor_and_bad_pnp(monkeypatch):
    vo = _make_vo()
    keypoints = _keypoints()
    descriptors = np.zeros((8, 32), dtype=np.uint8)
    vo.anchor = (np.zeros((8, 3)), descriptors)
    monkeypatch.setattr(vo, "_frame", lambda left, right: (keypoints, descriptors, None))
    monkeypatch.setattr(vo, "_matches", lambda left, right: [])

    pose, diag = vo.update(np.zeros((240, 320), dtype=np.uint8), np.zeros((240, 320), dtype=np.uint8))
    assert pose is None
    assert diag == {"inliers": 0, "matches": 0, "initialized": True}

    matches = [cv2.DMatch(i, i, 1.0) for i in range(8)]
    monkeypatch.setattr(vo, "_frame", lambda left, right: (keypoints, descriptors, (np.zeros((8, 3)), descriptors)))
    monkeypatch.setattr(vo, "_matches", lambda left, right: matches)
    monkeypatch.setattr(
        cv2,
        "solvePnPRansac",
        lambda *args, **kwargs: (False, np.zeros((3, 1)), np.zeros((3, 1)), np.arange(7).reshape(-1, 1)),
    )

    pose, diag = vo.update(np.zeros((240, 320), dtype=np.uint8), np.zeros((240, 320), dtype=np.uint8))
    assert pose is None
    assert diag["inliers"] == 7


def test_stereo_vo_rejects_excessive_pnp_translation(monkeypatch):
    vo = _make_vo()
    keypoints = _keypoints()
    descriptors = np.zeros((8, 32), dtype=np.uint8)
    matches = [cv2.DMatch(i, i, 1.0) for i in range(8)]
    vo.anchor = (np.zeros((8, 3)), descriptors)
    monkeypatch.setattr(vo, "_frame", lambda left, right: (keypoints, descriptors, (np.zeros((8, 3)), descriptors)))
    monkeypatch.setattr(vo, "_matches", lambda left, right: matches)
    monkeypatch.setattr(
        cv2,
        "solvePnPRansac",
        lambda *args, **kwargs: (True, np.zeros((3, 1)), np.array([[3.0], [0.0], [0.0]]), np.arange(8).reshape(-1, 1)),
    )
    monkeypatch.setattr(
        cv2,
        "solvePnPRefineLM",
        lambda *args, **kwargs: (np.zeros((3, 1)), np.array([[3.0], [0.0], [0.0]])),
    )

    pose, diag = vo.update(np.zeros((240, 320), dtype=np.uint8), np.zeros((240, 320), dtype=np.uint8))
    assert pose is None
    assert diag["inliers"] == 8
