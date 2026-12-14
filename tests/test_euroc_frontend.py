import cv2
import numpy as np

from scripts.run_euroc_frontend import replay
from tests.test_euroc_audit import fixture_sequence


def test_frontend_replay_on_generated_image_fixture(tmp_path):
    sequence = fixture_sequence(tmp_path)
    rng = np.random.default_rng(7)
    image = rng.integers(0, 256, (240, 320), dtype=np.uint8)
    for i, path in enumerate(sorted((sequence / "mav0/cam0/data").glob("*.png"))):
        assert cv2.imwrite(str(path), np.roll(image, i, axis=1))
    rows, audit = replay(sequence)
    assert len(rows) == 2
    assert audit["exact_stereo_pairs"] == 3
    for row in rows:
        assert row["imu_packets_since_previous_frame"] == 1
        assert row["latest_imu_age_s"] == 0
        assert 0 <= row["reliability_score"] <= 1
        assert row["keypoints"] > 0
