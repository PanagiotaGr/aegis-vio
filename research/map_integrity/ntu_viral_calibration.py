"""Preserve and inspect the original NTU VIRAL calibration files."""
import argparse
import hashlib
import json
from pathlib import Path
from zipfile import ZipFile

import numpy as np
import yaml

EXPECTED = {
    'camera_left.yaml': (1103, 'cf8964be'),
    'camera_right.yaml': (1099, '29812263'),
    'imu_v100.yaml': (720, '9fe4dfa6'),
    'leica_prism.yaml': (472, 'b5bf9669'),
    'lidar_horz.yaml': (632, 'd70822a8'),
    'lidar_vert.yaml': (659, '98bc3226'),
    'uwb_nodes.yaml': (516, '20dc50b5'),
}
ARCHIVE_SHA256 = 'c842b269cbc9c31788b22095d49e49814499769ef22df9a0728c9e7f2a0f8b94'


class CalibrationLoader(yaml.SafeLoader):
    """Allow only the OpenCV matrix extension to safe YAML."""


def matrix(loader, node):
    value = loader.construct_mapping(node, deep=True)
    rows, cols = value['rows'], value['cols']
    if type(rows) is not int or type(cols) is not int or not 0 < rows*cols <= 10000:
        raise ValueError('Invalid matrix dimensions')
    data = np.asarray(value['data'], dtype=float)
    if data.shape != (rows*cols,) or not np.isfinite(data).all():
        raise ValueError('Invalid matrix data')
    return data.reshape(rows, cols).tolist()


CalibrationLoader.add_constructor('tag:yaml.org,2002:opencv-matrix', matrix)


def inspect_yaml(raw):
    source = raw.decode('utf-8-sig')
    source = '\n'.join(line for line in source.splitlines() if not line.startswith('%YAML:'))
    # Inspect the source nodes before normal YAML construction loses duplicates.
    root = yaml.compose(source, Loader=CalibrationLoader)
    if not isinstance(root, yaml.MappingNode):
        raise ValueError('Expected calibration mapping')
    entries = {}
    for key, value in root.value:
        if isinstance(key, yaml.ScalarNode):
            entries.setdefault(key.value, []).append(
                value.value if isinstance(value, yaml.ScalarNode) else '<non-scalar>')
    duplicates = {k: v for k, v in entries.items() if len(v) > 1}
    data = yaml.load(source, Loader=CalibrationLoader)
    if not isinstance(data, dict):
        raise ValueError('Expected calibration mapping')
    matrices = {}
    def visit(value, key):
        if isinstance(value, dict):
            for k, v in value.items():
                visit(v, f'{key}.{k}' if key else str(k))
        elif isinstance(value, list):
            try:
                a = np.asarray(value, dtype=float)
            except (TypeError, ValueError):
                return
            if not np.isfinite(a).all():
                raise ValueError(f'Nonfinite calibration array: {key}')
            if a.shape == (4, 4):
                r = a[:3, :3]
                matrices[key] = {'shape': [4, 4], 'values': a.tolist(),
                                 'rotation_det': float(np.linalg.det(r)),
                                 'rotation_orthogonality_fro': float(np.linalg.norm(r.T@r-np.eye(3))),
                                 'last_row': a[3].tolist(),
                                 'translation_norm': float(np.linalg.norm(a[:3, 3]))}
        elif isinstance(value, float) and not np.isfinite(value):
            raise ValueError(f'Nonfinite calibration scalar: {key}')
    visit(data, '')
    return {'top_level_keys': sorted(map(str, data)), 'matrix_candidates': matrices,
            'duplicate_top_level_keys': duplicates, 'unambiguous_top_level': not duplicates}


def extract(archive, output, expected=EXPECTED):
    output.mkdir(parents=True, exist_ok=False)
    result = {}
    with ZipFile(archive) as z:
        for name, (size, crc) in expected.items():
            member = 'eee_03/'+name
            items = [m for m in z.infolist() if m.filename == member]
            if len(items) != 1 or items[0].file_size != size or f'{items[0].CRC:08x}' != crc:
                raise ValueError(f'Unexpected calibration member: {member}')
            raw = z.read(items[0])  # ZIP CRC checked by the reader.
            (output/name).write_bytes(raw)
            result[name] = {'sha256': hashlib.sha256(raw).hexdigest(), 'bytes': size,
                            'crc32': crc, **inspect_yaml(raw)}
    return result


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--archive', type=Path, required=True)
    p.add_argument('--output', type=Path, required=True)
    a = p.parse_args()
    h = hashlib.sha256()
    with a.archive.open('rb') as f:
        for chunk in iter(lambda: f.read(8*1024*1024), b''):
            h.update(chunk)
    if h.hexdigest() != ARCHIVE_SHA256:
        raise ValueError('Archive differs from audited source')
    result = {'scope': 'real_ntu_viral_calibration_inventory_not_frame_semantic_validation',
              'sequence': 'eee_03', 'archive_sha256': h.hexdigest(),
              'files': extract(a.archive, a.output/'calibration')}
    (a.output/'calibration_audit.json').write_text(json.dumps(result, indent=2, allow_nan=False)+'\n')


if __name__ == '__main__':
    main()
