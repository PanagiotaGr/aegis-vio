"""Software-only tests for retrospective speed stratification."""
import numpy as np
import pytest

from research.map_integrity.speed_stratified import stratified


def test_constant_scores_and_weighting():
    speed = np.array([0., .1, 1., 1.1, 1.2])
    error = np.array([.2, 0., .3, .4, 0.])
    out = stratified(speed, error, {'constant': np.zeros(5)}, [.5])
    assert [b['windows'] for b in out['bins']] == [2, 3]
    assert out['weighted']['constant']['aurc'] == pytest.approx(.6)
    assert out['weighted']['constant']['event_at_80'] == pytest.approx(.6)


def test_edges_and_invalid_scores():
    out = stratified(np.array([.5, 1.]), np.array([0., .2]), {'s': np.array([0., 1.])}, [.5])
    assert [b['bin'] for b in out['bins']] == [1]
    with pytest.raises(ValueError):
        stratified([0., 1.], [0., .2], {'s': np.array([0., np.nan])}, [.5])
    with pytest.raises(ValueError):
        stratified([0., 1.], [0., .2], {'s': np.zeros(2)}, [.5, .5])
