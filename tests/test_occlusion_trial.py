import pytest

from aegis_vio.navigation.occlusion_trial import obstacle_velocity, visual_recovery


def test_obstacle_schedule_preserves_original_and_moves_away():
    assert obstacle_velocity(0, "park") == (0., .25)
    assert obstacle_velocity(12, "park") == (0., 0.)
    assert obstacle_velocity(25, "park") == (0., 0.)
    assert obstacle_velocity(22, "retreat") == (.25, 0.)
    assert obstacle_velocity(29, "retreat") == (0., 0.)
    with pytest.raises(ValueError):
        obstacle_velocity(0, "invalid")


def test_recovery_requires_observed_loss_and_resume():
    frames = [[0, 0, 0, 0, 0, 10], [1_000_000_000, 0, 0, 0, 0, 0],
              [1_600_000_000, 0, 0, 0, 0, 0], [2_000_000_000, 0, 0, 0, 0, 20]]
    risks = [[1_500_000_000, 1.]]
    commands = [[1_500_000_000, 0., 0.], [2_100_000_000, .1, 0.]]
    assert visual_recovery(frames, risks, commands, 0)["recovery_observed"]
    assert not visual_recovery(frames, risks, commands[:1], 0)["recovery_observed"]
    assert not visual_recovery(frames[:1], risks, commands, 0)["loss_observed"]
    assert not visual_recovery(frames[:3], risks, commands, 0)["recovery_observed"]
