import zlib
from zipfile import ZipFile

import pytest

from research.map_integrity.ntu_viral_calibration import extract, inspect_yaml

SAMPLE = b'%YAML:1.0\n---\nT: !!opencv-matrix\n  rows: 4\n  cols: 4\n  dt: d\n  data: [1,0,0,.1,0,1,0,0,0,0,1,0,0,0,0,1]\n'


def test_opencv_matrix_and_geometry():
    out = inspect_yaml(SAMPLE)['matrix_candidates']['T']
    assert out['rotation_det'] == 1.
    assert out['translation_norm'] == pytest.approx(.1)
    assert out['last_row'] == [0., 0., 0., 1.]


def test_invalid_matrix():
    with pytest.raises(ValueError):
        inspect_yaml(SAMPLE.replace(b'cols: 4', b'cols: 3'))


def test_extract_verified_member(tmp_path):
    archive = tmp_path/'in.zip'
    with ZipFile(archive, 'w') as z:
        z.writestr('eee_03/camera_left.yaml', SAMPLE)
    expected = {'camera_left.yaml': (len(SAMPLE), f'{zlib.crc32(SAMPLE):08x}')}
    assert extract(archive, tmp_path/'out', expected)['camera_left.yaml']['bytes'] == len(SAMPLE)
    with pytest.raises(ValueError):
        extract(archive, tmp_path/'bad', {'camera_left.yaml': (1, '00000000')})


def test_duplicate_noise_keys_are_preserved():
    out = inspect_yaml(b'gyro_std: 0.003\ngyro_std: 0.00002\n')
    assert out['duplicate_top_level_keys'] == {'gyro_std': ['0.003', '0.00002']}
    assert not out['unambiguous_top_level']
