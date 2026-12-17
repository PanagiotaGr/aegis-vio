"""Software-only checks: normalization allows metadata and nothing else."""
import hashlib

import pytest

from research.map_integrity.ntu_nya02_replay import normalized_calibration_sha


def test_normalization_preserves_other_bytes():
    raw = b'%YAML:1.0\r\n\r\ndataset_name: nya_02\r\nfx: 425.1\r\n'
    expected = raw.replace(b'nya_02', b'eee_03')
    assert normalized_calibration_sha(raw) == hashlib.sha256(expected).hexdigest()
    assert normalized_calibration_sha(raw.replace(b'425.1', b'425.2')) != hashlib.sha256(expected).hexdigest()


def test_reject_missing_duplicate_or_wrong_dataset_metadata():
    for raw in (b'dataset_name: eee_03\n', b'fx: 1\n',
                b'dataset_name: nya_02\ndataset_name: nya_02\n'):
        with pytest.raises(ValueError):
            normalized_calibration_sha(raw)
