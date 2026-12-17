"""Software-only checks of diagnostic stage attribution."""
from research.map_integrity.ntu_visual_diagnostics import failure_stage


def test_prerequisite_failure_labels():
    assert failure_stage(False, 0, {}, False) == 'waiting_for_initial_stereo'
    assert failure_stage(False, 8, {}, False) == 'initialized'
    assert failure_stage(True, 7, {}, False) == 'current_stereo_insufficient'
    assert failure_stage(True, 8, {'matches': 7, 'inliers': 0}, False) == 'temporal_matches_insufficient'
    assert failure_stage(True, 8, {'matches': 30, 'inliers': 9}, False) == 'pnp_inlier_gate'
    assert failure_stage(True, 8, {'matches': 20, 'inliers': 8}, False) == 'other_pnp_or_transform_gate'
    assert failure_stage(True, 8, {}, True) == 'updated'
