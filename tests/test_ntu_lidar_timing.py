"""PointCloud2 layout fixture tests; not scientific measurements."""
from types import SimpleNamespace

import numpy as np
import pytest

from research.map_integrity.ntu_lidar_timing import inspect_cloud, summary


@pytest.mark.parametrize("endian", ["<", ">"])
def test_padding_and_unsigned_t(endian):
    dtype = np.dtype({"names": ["x", "y", "z", "t", "ring"],
                      "formats": [endian+"f4"]*3+[endian+"u4", "u1"],
                      "offsets": [0, 4, 8, 16, 20], "itemsize": 24})
    buf = bytearray(112)
    arr = np.ndarray((2, 2), dtype=dtype, buffer=buf, strides=(56, 24))
    arr["x"] = [[1, 2], [3, 0]]
    arr["t"] = [[0, 100000000], [4000000000, 1]]
    arr["ring"] = [[0, 0], [1, 1]]
    msg = SimpleNamespace(width=2, height=2, point_step=24, row_step=56,
                          is_bigendian=endian == ">", data=buf,
                          fields=[SimpleNamespace(name=n, datatype=t, count=1, offset=o)
                                  for n, t, o in zip(dtype.names, [7, 7, 7, 6, 2], [0, 4, 8, 16, 20])])
    out = inspect_cloud(msg)
    assert out["valid_xyz"] == 3
    assert out["valid_t_span"] == 4000000000
    assert out["row_time_decreases"] == 1
    assert out["distinct_valid_rings"] == 2


def test_reject_duplicate_scan_stamps():
    with pytest.raises(ValueError, match="Nonmonotonic"):
        summary([{"timestamp_ns": 10}, {"timestamp_ns": 10}])
