import numpy as np

from src.reliability import VisualQuality
from src.vio_estimator import AegisVIOEstimator


def test_adaptive_update_records_reliability_and_inflation():
    estimator = AegisVIOEstimator()
    quality = VisualQuality(
        feature_count=10,
        mean_track_age=1,
        spatial_spread=0.1,
        blur_score=0.9,
        brightness=0.1,
        flow_residual=0.8,
        innovation_norm=0.8,
    )

    reliability = estimator.update_position_adaptive(
        position_xyz=[0.0, 0.0, 0.0],
        visual_quality=quality,
        measurement_noise=0.05,
        inflation_alpha=9.0,
    )

    assert 0.0 <= reliability <= 1.0
    assert estimator.last_visual_reliability == reliability
    assert estimator.last_measurement_inflation > 1.0


def test_standard_update_keeps_baseline_reliability_metadata():
    estimator = AegisVIOEstimator()

    estimator.update_position(position_xyz=[0.0, 0.0, 0.0], measurement_noise=0.05)

    assert estimator.last_visual_reliability == 1.0
    assert estimator.last_measurement_inflation == 1.0


def test_constant_velocity_prediction_updates_position_and_covariance():
    estimator = AegisVIOEstimator()
    estimator.state[3:6] = [1., 2., 3.]
    covariance_before = estimator.covariance.copy()

    estimator.predict_constant_velocity(.5, process_noise=.01)

    np.testing.assert_allclose(estimator.state[:3], [.5, 1., 1.5])
    np.testing.assert_allclose(estimator.state[3:6], [1., 2., 3.])
    assert np.trace(estimator.covariance) > np.trace(covariance_before)


def test_position_update_moves_state_and_uncertainty_score_is_bounded():
    estimator = AegisVIOEstimator()
    estimator.update_position([1., -2., .5], measurement_noise=.01)

    np.testing.assert_allclose(estimator.state[:3], [1., -2., .5], atol=3e-3)
    assert estimator.uncertainty_score(quality=0.0) >= estimator.uncertainty_score(quality=1.0)
    assert 0.0 <= estimator.uncertainty_score(quality=1.0) <= 1.0


def test_adaptive_measurement_inflation_decreases_for_good_quality():
    estimator = AegisVIOEstimator()
    bad = VisualQuality(feature_count=5, blur_score=1., brightness=0., flow_residual=1.)
    good = VisualQuality(
        feature_count=200,
        mean_track_age=20.,
        spatial_spread=1.,
        blur_score=0.,
        brightness=.5,
    )

    estimator.update_position_adaptive([0., 0., 0.], bad)
    bad_inflation = estimator.last_measurement_inflation
    estimator.update_position_adaptive([0., 0., 0.], good)

    assert estimator.last_measurement_inflation < bad_inflation
