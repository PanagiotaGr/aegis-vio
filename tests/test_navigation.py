import numpy as np
import pytest

from src.navigation import apply_speed_scale, compute_velocity_command
from src.uncertainty_aware_controller import (
    ControllerConfig,
    NavigationMode,
    UncertaintyAwareController,
)


def test_velocity_command_norm():
    cmd = compute_velocity_command(np.array([0.0, 0.0]), np.array([1.0, 0.0]), max_speed=0.5)
    assert np.isclose(np.linalg.norm(cmd), 0.5)


def test_velocity_command_is_zero_at_target():
    cmd = compute_velocity_command(np.array([1.0, 2.0]), np.array([1.0, 2.0]))
    assert np.array_equal(cmd, np.zeros(2))


def test_speed_scale():
    cmd = apply_speed_scale(np.array([1.0, 0.0]), 0.5)
    assert np.allclose(cmd, np.array([0.5, 0.0]))


def test_controller_recovery_mode():
    controller = UncertaintyAwareController()
    assert controller.update(1.0) == NavigationMode.RECOVERY
    assert controller.update(0.0) == NavigationMode.NOMINAL


def test_controller_nonfinite_uncertainty_fails_closed():
    controller = UncertaintyAwareController()
    assert controller.update(float("nan")) == NavigationMode.RECOVERY
    assert controller.speed_scale() == controller.config.recovery_speed


def test_controller_rejects_invalid_configuration():
    with pytest.raises(ValueError, match="Thresholds"):
        ControllerConfig(cautious_threshold=.8, recovery_threshold=.2)
    with pytest.raises(ValueError, match="finite"):
        ControllerConfig(nominal_speed=float("nan"))
    with pytest.raises(ValueError, match="positive integer"):
        ControllerConfig(recovery_timeout_steps=0)


def test_persistent_uncertainty_halts_until_explicit_reset():
    controller = UncertaintyAwareController(ControllerConfig(recovery_timeout_steps=3))
    assert controller.update(.9) == NavigationMode.RECOVERY
    assert controller.update(.9) == NavigationMode.RECOVERY
    assert controller.update(.9) == NavigationMode.HALT
    assert controller.speed_scale() == 0.0
    assert controller.update(0.0) == NavigationMode.HALT
    controller.reset()
    assert controller.update(0.0) == NavigationMode.NOMINAL


def test_controller_transitions_through_cautious_and_recovery_speeds():
    controller = UncertaintyAwareController()
    assert controller.speed_scale() == 1.0
    assert controller.update(.10) == NavigationMode.CAUTIOUS
    assert controller.speed_scale() == .5
    assert controller.update(.35) == NavigationMode.RECOVERY
    assert controller.speed_scale() == .2


def test_controller_hysteresis_prevents_premature_recovery():
    controller = UncertaintyAwareController()
    controller.update(.10)
    assert controller.update(.08) == NavigationMode.CAUTIOUS
    assert controller.update(.06) == NavigationMode.NOMINAL

    controller.update(.50)
    assert controller.update(.31) == NavigationMode.CAUTIOUS
    assert controller.update(.06) == NavigationMode.NOMINAL


def test_controller_uses_custom_thresholds_and_speeds():
    config = ControllerConfig(
        cautious_threshold=.2,
        recovery_threshold=.6,
        hysteresis=.1,
        nominal_speed=2.0,
        cautious_speed=.75,
        recovery_speed=.1,
    )
    controller = UncertaintyAwareController(config)
    assert controller.speed_scale() == 2.0
    assert controller.update(.2) == NavigationMode.CAUTIOUS
    assert controller.speed_scale() == .75
    assert controller.update(.6) == NavigationMode.RECOVERY
    assert controller.speed_scale() == .1
