import numpy as np
import pytest

from aegis_vio.estimation.ekf import ErrorStateEKF
from aegis_vio.estimation.stereo_inertial import StereoInertial
from aegis_vio.estimation.structureless_inertial import StructurelessInertial


class ChainedVO:
    def __init__(self, pose=None, diagnostics=None):
        self.pose = pose
        self.diagnostics = diagnostics or {"inliers": 25, "inlier_ratio": 0.8}

    def update(self, left, right):
        return self.pose, self.diagnostics


def test_stereo_inertial_requires_imu_and_handles_visual_updates():
    backend = StereoInertial(ChainedVO(), ErrorStateEKF())
    assert not backend.push_stereo(0, None, None)
    assert backend.risk() == 1.0

    backend.push_imu(0, [0., 0., 9.81], [0., 0., 0.])
    assert not backend.push_stereo(100_000_000, None, None)

    pose = np.eye(4)
    pose[0, 3] = 0.1
    backend.vo.pose = pose
    assert backend.push_stereo(100_000_000, None, None)
    assert backend.visual_updates == 1
    assert backend.last_visual_ns == 100_000_000
    assert backend.nis is not None
    assert 0.0 <= backend.risk() <= 1.0

    backend.push_imu(300_000_000, [0., 0., 9.81], [0., 0., 0.])
    backend.push_imu(500_000_000, [0., 0., 9.81], [0., 0., 0.])
    backend.push_imu(700_000_000, [0., 0., 9.81], [0., 0., 0.])
    assert backend.risk() == 1.0


def test_stereo_inertial_rejects_nonchronological_and_large_gaps():
    backend = StereoInertial(ChainedVO(), ErrorStateEKF())
    backend.push_imu(0, [0., 0., 9.81], [0., 0., 0.])
    with pytest.raises(ValueError, match="Out-of-order"):
        backend.push_imu(-1, [0., 0., 9.81], [0., 0., 0.])
    with pytest.raises(ValueError, match="250 ms"):
        backend.push_imu(300_000_001, [0., 0., 9.81], [0., 0., 0.])


class Keypoint:
    def __init__(self, x, y):
        self.pt = (float(x), float(y))


class Match:
    def __init__(self, query_idx, train_idx, distance=1.0):
        self.queryIdx = query_idx
        self.trainIdx = train_idx
        self.distance = distance


class StructurelessVO:
    def __init__(self, count=8):
        self.P1 = np.array([[240., 0., 160., 0.], [0., 240., 120., 0.], [0., 0., 1., 0.]])
        self.P2 = self.P1.copy()
        self.P2[0, 3] = -28.8
        self.K = self.P1[:, :3]
        self.T_b_rect = np.eye(4)
        self.last_stereo_observations = (
            np.column_stack((np.linspace(-.5, .5, count), np.zeros(count), np.full(count, 4.))),
            np.arange(count, dtype=np.uint8).reshape(count, 1),
            np.column_stack((np.linspace(20., 80., count), np.full(count, 40.))),
            np.column_stack((np.linspace(18., 78., count), np.full(count, 40.))),
        )
        self.keypoints = [Keypoint(20 + 8 * i, 40) for i in range(count)]
        self.matches = [Match(i, i, float(i)) for i in range(count)]
        self.frame_calls = 0

    def _frame(self, left, right):
        observations = self.last_stereo_observations
        self.frame_calls += 1
        if self.frame_calls > 1:
            self.last_stereo_observations = None
        return self.keypoints, np.arange(len(self.keypoints), dtype=np.uint8).reshape(-1, 1), observations

    def _matches(self, old_desc, desc):
        return self.matches


class BackendDouble:
    def __init__(self):
        self.anchors = 0
        self.discards = 0

    def anchor(self):
        self.anchors += 1

    def discard(self):
        self.discards += 1

    def propagate(self, accel, gyro, dt):
        return None

    def update(self, rows, intrinsics, transforms, sigma):
        assert len(rows) == 8
        assert sigma > 0
        return {"updated": True, "features": len(rows), "nis": 6., "dof": 12}


class FlexibleBackend(BackendDouble):
    def __init__(self, updated=True):
        super().__init__()
        self.updated = updated
        self.row_count = None

    def update(self, rows, intrinsics, transforms, sigma):
        self.row_count = len(rows)
        return {"updated": self.updated, "features": len(rows), "nis": 6., "dof": 12}


def test_structureless_inertial_anchors_and_updates(monkeypatch):
    vo = StructurelessVO()
    backend = StructurelessInertial(vo, ErrorStateEKF())
    double = BackendDouble()
    backend.backend = double
    backend.push_imu(0, [0., 0., 9.81], [0., 0., 0.])

    assert not backend.push_stereo(0, None, None)
    assert double.anchors == 1
    assert backend.tracks is not None

    def solve_pnp(obj, uv, camera, distortion, **kwargs):
        return True, np.zeros(3), np.zeros(3), np.arange(8).reshape(-1, 1)

    monkeypatch.setattr(
        "aegis_vio.estimation.structureless_inertial.cv2.solvePnPRansac", solve_pnp
    )
    assert backend.push_stereo(100_000_000, None, None)
    assert backend.visual_updates == 1
    assert backend.features == 8
    assert backend.nis == 6.
    assert backend.nis_dof == 12
    assert 0.0 <= backend.risk() <= 1.0


def test_structureless_inertial_rejects_short_match_set():
    vo = StructurelessVO(count=7)
    backend = StructurelessInertial(vo, ErrorStateEKF())
    double = BackendDouble()
    backend.backend = double
    backend.push_imu(0, [0., 0., 9.81], [0., 0., 0.])
    assert not backend.push_stereo(0, None, None)
    assert not backend.push_stereo(100_000_000, None, None)
    assert backend.quality == 0.
    assert double.discards == 1
    assert backend.risk() == 1.


def test_structureless_inertial_validates_reference_and_timing():
    invalid_vo = StructurelessVO()
    invalid_vo.P1[:, 3] = 1.
    with pytest.raises(ValueError, match="left-rectified"):
        StructurelessInertial(invalid_vo, ErrorStateEKF())

    backend = StructurelessInertial(StructurelessVO(), ErrorStateEKF())
    assert not backend.push_stereo(0, None, None)
    backend.push_imu(0, [0., 0., 9.81], [0., 0., 0.])
    with pytest.raises(ValueError, match="Nonchronological"):
        backend.push_imu(-1, [0., 0., 9.81], [0., 0., 0.])
    with pytest.raises(ValueError, match="excessive IMU gap"):
        backend.push_imu(300_000_001, [0., 0., 9.81], [0., 0., 0.])


def test_structureless_inertial_rejects_bad_pnp(monkeypatch):
    backend = StructurelessInertial(StructurelessVO(), ErrorStateEKF())
    double = BackendDouble()
    backend.backend = double
    backend.push_imu(0, [0., 0., 9.81], [0., 0., 0.])
    assert not backend.push_stereo(0, None, None)
    monkeypatch.setattr(
        "aegis_vio.estimation.structureless_inertial.cv2.solvePnPRansac",
        lambda *args, **kwargs: (False, np.zeros(3), np.zeros(3), None),
    )
    assert not backend.push_stereo(100_000_000, None, None)
    assert double.discards == 1


def test_structureless_inertial_handles_duplicate_tracks_and_backend_rejection(monkeypatch):
    vo = StructurelessVO()
    backend = StructurelessInertial(vo, ErrorStateEKF())
    double = FlexibleBackend(updated=False)
    backend.backend = double
    backend.push_imu(0, [0., 0., 9.81], [0., 0., 0.])
    assert not backend.push_stereo(0, None, None)
    xyz, old_desc, uv_l, uv_r = backend.tracks
    backend.tracks = (xyz, old_desc, uv_l, np.tile(uv_r[0], (len(uv_r), 1)))
    monkeypatch.setattr(
        "aegis_vio.estimation.structureless_inertial.cv2.solvePnPRansac",
        lambda *args, **kwargs: (True, np.zeros(3), np.zeros(3), np.arange(8).reshape(-1, 1)),
    )
    assert not backend.push_stereo(100_000_000, None, None)
    assert double.row_count == 1
    assert backend.quality == 0.


def test_structureless_inertial_limits_rows_and_reports_stale_risk(monkeypatch):
    backend = StructurelessInertial(StructurelessVO(count=45), ErrorStateEKF())
    double = FlexibleBackend(updated=False)
    backend.backend = double
    backend.push_imu(0, [0., 0., 9.81], [0., 0., 0.])
    assert not backend.push_stereo(0, None, None)
    monkeypatch.setattr(
        "aegis_vio.estimation.structureless_inertial.cv2.solvePnPRansac",
        lambda *args, **kwargs: (True, np.zeros(3), np.zeros(3), np.arange(45).reshape(-1, 1)),
    )
    assert not backend.push_stereo(100_000_000, None, None)
    assert double.row_count == 40

    backend.last_visual_ns = 100_000_000
    backend.push_imu(300_000_000, [0., 0., 9.81], [0., 0., 0.])
    backend.push_imu(500_000_000, [0., 0., 9.81], [0., 0., 0.])
    backend.push_imu(700_000_000, [0., 0., 9.81], [0., 0., 0.])
    assert backend.risk() == 1.
