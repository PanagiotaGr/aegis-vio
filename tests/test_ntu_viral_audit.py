"""Software-only checks for pairing and archive containment."""
from zipfile import ZipFile

import pytest

from research.map_integrity.ntu_viral_audit import extract_bag, stereo_pairs


def test_stereo_one_to_one_and_tolerance():
    assert stereo_pairs([100, 200, 300], [102, 198, 304], 3) == [(0, 0, -2), (1, 1, 2)]
    assert stereo_pairs([100, 101], [100], 3) == [(0, 0, 0)]
    with pytest.raises(ValueError):
        stereo_pairs([100, 100], [100])


def test_extract_only_bag(tmp_path):
    z = tmp_path / "source.zip"
    with ZipFile(z, "w") as archive:
        archive.writestr("recording/recording.bag", b"fixture")
        archive.writestr("recording/calibration.yaml", b"fixture")
    out = tmp_path / "output.bag"
    assert len(extract_bag(z, out)) == 2
    assert out.read_bytes() == b"fixture"
    assert not (tmp_path / "recording").exists()


def test_reject_path_traversal(tmp_path):
    z = tmp_path / "source.zip"
    with ZipFile(z, "w") as archive:
        archive.writestr("../bad.bag", b"fixture")
    with pytest.raises(ValueError):
        extract_bag(z, tmp_path / "output.bag")
