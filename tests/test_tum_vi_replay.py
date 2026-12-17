"""Software-only checks, not scientific sensor evidence."""
import io
import tarfile

import numpy as np
import pytest

from research.map_integrity.tum_vi_replay import extract, gray8


def test_fixed_intensity_conversion():
    image = np.zeros((512, 512), dtype=np.uint16)
    image[0, :3] = [255, 256, 65535]
    out = gray8(image)
    assert out.dtype == np.uint8
    assert out[0, :3].tolist() == [0, 1, 255]
    with pytest.raises(ValueError):
        gray8(out)


def _archive(path, extra_name, link=False):
    with tarfile.open(path, "w") as tar:
        for sensor in ("cam0", "cam1", "imu0", "mocap0"):
            data = b"fixture"
            member = tarfile.TarInfo(f"dataset-room1/mav0/{sensor}/data.csv")
            member.size = len(data)
            tar.addfile(member, io.BytesIO(data))
        extra = tarfile.TarInfo(extra_name)
        if link:
            extra.type = tarfile.SYMTYPE
            extra.linkname = "/outside"
        tar.addfile(extra)


def test_auxiliary_dso_link_is_ignored(tmp_path):
    archive = tmp_path / "input.tar"
    _archive(archive, "dataset-room1/dso/cam1/images", link=True)
    root = extract(archive, tmp_path / "out")
    assert (root / "cam0/data.csv").read_bytes() == b"fixture"
    assert not (root.parent / "dso").exists()


@pytest.mark.parametrize("name,link", [
    ("dataset-room1/mav0/cam0/unsafe", True),
    ("../escape", False),
    ("dataset-room1/mav0/cam0/data.csv", False),
])
def test_unsafe_sensor_members_rejected(tmp_path, name, link):
    archive = tmp_path / "input.tar"
    _archive(archive, name, link)
    with pytest.raises(ValueError):
        extract(archive, tmp_path / "out")
