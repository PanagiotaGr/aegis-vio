import matplotlib
import numpy as np

matplotlib.use("Agg")

from src.imu_integrator import IMUIntegrator, IMUState
from src.visualization import plot_trajectory, plot_uncertainty


def test_imu_integrator_propagates_constant_world_acceleration():
    state = IMUState(position=np.zeros(3), velocity=np.array([1., 0., 0.]))
    result = IMUIntegrator().propagate(state, np.array([0., 2., 0.]), .5)
    np.testing.assert_allclose(result.position, [.5, .25, 0.])
    np.testing.assert_allclose(result.velocity, [1., 1., 0.])
    np.testing.assert_array_equal(state.position, np.zeros(3))


def test_visualization_writes_nested_output_files(tmp_path):
    estimated = np.array([[0., 0., 0.], [1., 1., 0.]])
    truth = np.array([[0., 0., 0.], [1., 0., 0.]])
    trajectory = tmp_path / "figures" / "trajectory.png"
    uncertainty = tmp_path / "figures" / "uncertainty.png"

    plot_trajectory(estimated, truth, trajectory)
    plot_uncertainty(np.array([0., 1.]), np.array([.2, .8]), uncertainty)

    assert trajectory.is_file() and trajectory.stat().st_size > 0
    assert uncertainty.is_file() and uncertainty.stat().st_size > 0


def test_visualization_interactive_fallbacks(monkeypatch):
    shown = []
    monkeypatch.setattr("matplotlib.pyplot.show", lambda: shown.append(True))
    plot_trajectory(np.zeros((2, 3)))
    plot_uncertainty(np.array([0., 1.]), np.array([0., 1.]))
    assert len(shown) == 2
