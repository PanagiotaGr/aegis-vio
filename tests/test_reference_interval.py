"""Software-only checks, not scientific sensor evidence."""
import numpy as np
import pytest

from research.map_integrity.reference_interval import assess, intervals


def test_three_way_partition_and_errors():
    out = assess([.2, 1., 2.], [.3, 1.2, 2.1], .2, 1.)
    assert (out['accepted'], out['ambiguous'], out['rejected']) == (1, 1, 1)
    assert out['false_accepts'] == out['false_rejects'] == 0
    assert out['interval_coverage'] == 1.


def test_conditional_triangle_interval():
    a, b = intervals([.4, 3.], [.5, .2])
    np.testing.assert_allclose(a, [0., 2.8])
    np.testing.assert_allclose(b, [.9, 3.2])


def test_invalid_and_empty_admission():
    with pytest.raises(ValueError):
        intervals([1.], -1.)
    with pytest.raises(ValueError):
        intervals([np.nan], 1.)
    assert assess([2.], [3.], 0., 1.)['accepted_bad_fraction'] is None
