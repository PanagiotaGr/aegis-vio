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
