"""Fixture tests: point-time masking must preserve point correspondence."""
import numpy as np
import pytest

from research.map_integrity import ntu_lidar_deskew


def test_point_time_mask(monkeypatch):
    a = np.zeros(103, dtype=[("x", "f4"), ("y", "f4"), ("z", "f4"), ("t", "u4")])
    a["x"] = np.arange(103)
    a["x"][50] = np.nan
    a["t"] = np.arange(103)*100
    monkeypatch.setattr(ntu_lidar_deskew, "point_fields", lambda _: a)
    p, t = ntu_lidar_deskew.points_and_times(None)
    assert len(p) == 101
    np.testing.assert_array_equal(t, p[:, 0]*100)
    a["t"] = 0
    with pytest.raises(ValueError, match="degenerate"):
        ntu_lidar_deskew.points_and_times(None)
