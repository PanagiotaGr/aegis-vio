# Verified paired ESKF synthetic experiment

Evidence: GitHub Actions run [49252618140](https://github.com/PanagiotaGr/aegis-vio/actions/runs/49252618140), Python 3.11 job 151526229046, revision `737771bdbe34336a8f5fd2d44b692f65e263fba2`.
All three Python matrix jobs passed their tests, experiment and artifact upload. 
The Python 3.11 run reported 65 passing unit tests.

- Eight seeds: 7, 11, 23, 37, 53, 71, 89, 101.
- 300 steps per seed, 0.02 s IMU period.
- Identical position observations and IMU samples for fixed and adaptive R.
- [Original artifact](https://github.com/PanagiotaGr/aegis-vio/actions/runs/49252618140/artifacts/16734646174); artifact availability is subject to GitHub retention.
- The accompanying JSON is the manifest recovered from the job log.

| Metric (mean across seeds) | Fixed | Adaptive |
|---|---:|---:|
| ate_rmse_m_unaligned | 0.135141 | 0.097951 |
| translation_increment_rmse_m | 0.044722 | 0.029920 |
| mean_position_nees_3d | 16.268157 | 3.167005 |
| mean_nis_3d | 24.191490 | 4.891556 |

Mean ATE reduction: 27.52%.
This is synthetic position-observation evidence only. Quality is a scenario
input, not a learned predictor. No camera, unknown landmarks, physical
navigation or real-world data are validated by this experiment. NEES/NIS
means do not by themselves establish statistical calibration.
