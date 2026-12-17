"""Software-only checks of native profile edits."""
import pytest

from research.map_integrity.fast_livo2_modality import configure

SOURCE = """common:
  img_en: 1
  lidar_en: 1
imu:
  imu_en: true
time_offset:
  lidar_time_offset: -0.1
evo:
  seq_name: "eee_01"
"""


def test_livo_preserves_sensor_configuration():
    assert configure(SOURCE, "livo") == SOURCE.replace("eee_01", "eee_03_livo")


def test_lio_changes_only_camera_flag_and_output_name():
    assert configure(SOURCE, "lio") == SOURCE.replace(
        "eee_01", "eee_03_lio").replace("img_en: 1", "img_en: 0")


def test_unexpected_profile_rejected():
    with pytest.raises(ValueError):
        configure(SOURCE.replace("lidar_en: 1", "lidar_en: 0"), "lio")
    with pytest.raises(ValueError):
        configure(SOURCE, "invalid")
