import csv

import numpy as np
import pytest
import yaml

from scripts.audit_euroc import audit_sequence


def fixture_sequence(tmp_path):
    root = tmp_path / "mav0"
    times = [1400000000000000000, 1400000000050000000, 1400000000100000000]
    for sensor, n in (("cam0", 2), ("cam1", 2), ("imu0", 7),
                      ("state_groundtruth_estimate0", 17)):
        folder = root / sensor
        folder.mkdir(parents=True)
        if sensor.startswith("cam"):
            (folder / "data").mkdir()
            for t in times:
                (folder / "data" / f"{t}.png").touch()
        with (folder / "data.csv").open("w", newline="") as f:
            writer = csv.writer(f)
            writer.writerow(["#timestamp"] + ["value"] * (n - 1))
            for t in times:
                writer.writerow([t, f"{t}.png"] if n == 2 else [t] + [0] * (n - 1))
        if sensor != "state_groundtruth_estimate0":
            T = np.eye(4)
            if sensor == "cam1":
                T[0, 3] = 0.1
            cal = {"T_BS": {"rows": 4, "cols": 4, "data": T.ravel().tolist()},
                   "camera_model": "pinhole", "intrinsics": [300, 300, 320, 240]}
            (folder / "sensor.yaml").write_text(yaml.safe_dump(cal))
    return tmp_path


def test_audit_fixture_preserves_integer_timestamps(tmp_path):
    result = audit_sequence(fixture_sequence(tmp_path))
    assert result["exact_stereo_pairs"] == 3
    assert result["overlap_start_ns"] == 1400000000000000000
    assert result["stereo_baseline_m"] == 0.1


def test_audit_rejects_missing_image(tmp_path):
    sequence = fixture_sequence(tmp_path)
    next((sequence / "mav0/cam0/data").iterdir()).unlink()
    with pytest.raises(ValueError, match="Missing"):
        audit_sequence(sequence)
