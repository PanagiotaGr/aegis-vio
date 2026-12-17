# OpenVINS MH_04 divergence diagnosis — 2026-12-17

Source: actual downloaded artifacts from run 50008869235 (see [recovered comparison](OPENVINS_RECOVERED_2026_12_17.md)). Parsed original pose and estimator logs from the two recorded sensor replays. The original automation failed at Git metadata capture; these observations are from preserved estimator outputs, not a successful end-to-end rerun.

| Diagnostic | V1_02_medium | MH_04_difficult |
|---|---:|---:|
| Initialized accelerometer bias (m/s², logged components) | (-0.0180, -0.0006, 0.0062) | (-0.8398, 0.0818, 0.2696) |
| Initial velocity (m/s) | (0,0,0) | (0,0,0) |
| Time from first saved pose to estimated displacement >10 m | not reached | 6.555 s |
| Time from first saved pose to estimated displacement >100 m | not reached | 13.055 s |
| Maximum estimated inter-pose translation speed | 2.151 m/s | 1026.204 m/s |
| First logged cam0 extrinsic translation | (0.065,-0.020,-0.009) m | (0.069,-0.017,-0.006) m |
| Last logged cam0 extrinsic translation | (0.068,-0.006,0.009) m | (0.175,-0.064,-0.037) m |
| First / last logged time offset | -0.00005 / -0.00024 s | -0.00308 / 0.00152 s |

MH_04 logs also show repeated failed static-initialization attempts before reported successful initialization. Default settings enable online camera intrinsics, extrinsics and time-offset calibration; dynamic initialization is disabled. The observed bias and calibration drift motivate hypotheses, NOT causal attribution: poor initialization, calibration instability, sensor timing/association, and other failure modes remain possible.

## Controlled configuration ablation (planned, no results yet)

Reuse the same pinned upstream revision plus previously documented Jazzy header compatibility, same real MH_04 data, MCAP conversion, playback rate, estimator comparison and original source calibration. The default configuration is the existing retry, run 50012971433. Three exploratory alternatives:
- fixed_calibration: disable online camera intrinsics/extrinsics/time-offset calibration, retain original static initialization.
- dynamic_initialization: enable dynamic initialization, retain default online camera calibration.
- fixed_calibration_dynamic_initialization: combine the two changes.

All profiles are saved with logs and patch, all failures retained, common timestamp SE(3) comparison with no scale fit. AEGIS uses reference initial pose and velocity, unlike OpenVINS; not a fair matched-initialization leaderboard. Inspect associated counts, pose support, ATE and raw divergence, and document failures rather than omit them. These ablations use a previously examined recording, not independent validation; do not choose a winning configuration and then claim independent test performance on MH_04. No mathematical modifications to OpenVINS or changes to live AEGIS control. No causal claim until execution and repeatability checks.
