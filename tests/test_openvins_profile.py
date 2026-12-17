"""Software-only checks of exact configuration changes."""
import pytest

from research.map_integrity.openvins_profile import configure


def test_dynamic_profile_preserves_other_settings():
    source = "init_dyn_use: false # note\ncalib_cam_extrinsics: true\n"
    assert configure(source, "dynamic_initialization") == (
        "init_dyn_use: true # note\ncalib_cam_extrinsics: true\n"
    )


def test_missing_or_duplicate_settings_are_rejected():
    with pytest.raises(ValueError):
        configure("init_dyn_use: false\ninit_dyn_use: false\n", "dynamic_initialization")
    with pytest.raises(ValueError):
        configure("other: true\n", "fixed_calibration")
