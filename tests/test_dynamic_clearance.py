import pytest

from aegis_vio.navigation.dynamic_clearance import moving_clearance


def test_interpolated_clearance_preserves_ns():
    t=1400000000000000000
    robot=[[t+10,0.,0.],[t+20,0.,0.]]
    obstacle=[[t,1.,-1.],[t+20,1.,1.]]
    r=moving_clearance(robot,obstacle)
    assert r["associated_samples"]==2
    assert r["min_sampled_clearance_m"]==pytest.approx(.55)
    assert r["obstacle_crossed_y_zero"]


def test_overlap_is_not_collision_free():
    r=moving_clearance([[0,0,0],[10,0,0]],[[0,.3,0],[10,.3,0]])
    assert r["min_sampled_clearance_m"]<0


def test_missing_time_alignment_rejected():
    with pytest.raises(ValueError):
        moving_clearance([[0,0,0],[10,0,0]],[[20,1,1],[30,1,1]])


def test_invalid_trajectories_are_rejected():
    with pytest.raises(ValueError, match="Insufficient"):
        moving_clearance([[0, 0, 0]], [[0, 1, 1], [1, 1, 1]])

    with pytest.raises(ValueError, match="Non-monotonic"):
        moving_clearance([[1, 0, 0], [0, 0, 0]], [[0, 1, 1], [1, 1, 1]])

    with pytest.raises(ValueError, match="Non-finite"):
        moving_clearance([[0, 0, 0], [1, float("nan"), 0]], [[0, 1, 1], [1, 1, 1]])
