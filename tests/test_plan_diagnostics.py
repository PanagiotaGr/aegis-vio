import numpy as np
import pytest

from aegis_vio.navigation.plan_diagnostics import sampled_grid_values


def test_grid_index_and_unknown_outside():
    result = sampled_grid_values([[.5, .5], [1.5, .5], [.5, 1.5],
                                  [1.5, 1.5], [-.1, .5], [2, .5]],
                                 [0, 100, -1, 50], 2, 2, 1., (0., 0.), 0.)
    assert result.tolist() == [0, 100, -1, 50, -2, -2]


def test_rotated_grid_origin():
    result = sampled_grid_values([[9.5, 20.5], [9.5, 21.5], [8.5, 20.5]],
                                 [0, 100, -1, 50], 2, 2, 1., (10., 20.), np.pi/2)
    assert result.tolist() == [0, 100, -1]


def test_invalid_grid():
    with pytest.raises(ValueError):
        sampled_grid_values([[0., 0.]], [0], 2, 2, 1., (0., 0.), 0.)
    with pytest.raises(ValueError):
        sampled_grid_values([[np.nan, 0.]], [0], 1, 1, 1., (0., 0.), 0.)
