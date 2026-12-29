import numpy as np
import pytest

from aegis_vio.navigation.scan_guard import box_clearance, gated_velocity, laser_clearance


def test_scan_guard_stops_forward_but_can_turn():
    r = np.full(721, np.inf)
    r[360] = .40
    c = laser_clearance(r, -np.pi, np.pi/360, .05, 8.)
    assert np.isclose(c[1], .40)
    v, w = gated_velocity(.2, .5, c, .1, True)
    assert v == 0 and w > 0
    r[360] = .2
    assert gated_velocity(.2, .5, laser_clearance(r, -np.pi, np.pi/360, .05, 8.), .1, True) == (0., 0.)


def test_unknown_stale_and_high_risk_fail_closed():
    r = np.full(721, np.inf)
    c = laser_clearance(r, -np.pi, np.pi/360, .05, 8.)
    assert gated_velocity(.2, .2, c, .8, True) == (0., 0.)
    assert gated_velocity(.2, .2, c, .1, False) == (0., 0.)
    assert gated_velocity(.2, .2, c, float("nan"), True, False) == (.2, .2)
    r[10] = np.nan
    assert laser_clearance(r, -np.pi, np.pi/360, .05, 8.) == (0., 0.)
    assert laser_clearance(r[:10], -np.pi, np.pi/360, .05, 8.) == (0., 0.)


def test_box_clearance():
    c = box_clearance([[1.1, 0], [1.1, .6], [1.1, .8]])
    assert c[0] < 0
    assert abs(c[1]) < 1e-12
    assert c[2] > 0


def test_box_clearance_rejects_invalid_coordinates():
    with pytest.raises(ValueError, match="finite XY"):
        box_clearance([[1.0, float("nan")]])
    with pytest.raises(ValueError, match="finite XY"):
        box_clearance([[1.0, 2.0, 3.0]])
