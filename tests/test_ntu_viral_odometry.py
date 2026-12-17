"""Software-only checks of prism lever arm and offline interpolation."""
import numpy as np

from research.map_integrity.ntu_viral_odometry import body_pose, interpolate, prism_position


def test_prism_position_uses_orientation():
    pose = np.eye(4)
    pose[:3, :3] = [[0, -1, 0], [1, 0, 0], [0, 0, 1]]
    pose[:3, 3] = [3., 4., 5.]
    np.testing.assert_allclose(prism_position(pose, np.array([1., 0., 0.])), [3., 5., 5.])


def test_lidar_body_origin_and_lever():
    ext = np.eye(4)
    ext[0, 3] = 2.
    pose = np.eye(4)
    pose[:3, :3] = [[0, -1, 0], [1, 0, 0], [0, 0, 1]]
    np.testing.assert_allclose(body_pose(pose, pose, ext), np.eye(4))
    np.testing.assert_allclose(body_pose(pose, np.eye(4), ext)[:3, 3], [2., -2., 0.])


def test_interpolation_no_extrapolation_or_gap_bridge():
    t = [10, 20, 100]
    p = [[0, 0, 0], [2, 0, 0], [4, 0, 0]]
    out, valid = interpolate(t, p, [0, 10, 15, 50, 100, 110], max_gap_ns=20)
    assert valid.tolist() == [False, True, True, False, True, False]
    np.testing.assert_allclose(out[valid, 0], [0., 1., 4.])
