# Completed native FAST-LIVO2 baseline on NTU VIRAL eee_03

[Actual run 50033107309](https://github.com/PanagiotaGr/aegis-vio/actions/runs/50033107309), source c8757113ae30ad543780d9c2e2af6c48e0c915cd, [artifact 17107082365](https://github.com/PanagiotaGr/aegis-vio/actions/runs/50033107309/artifacts/17107082365). Native ROS1 build and actual three-stream replay completed; 1810 output poses. Same verified original bag hash 1539fdbe89487ffdff543afad9e58971c4334c679d474cbdfc3bd378d31507c8, original upstream profile and pinned revisions, no Leica topic in estimator playback. Artifact trajectory.tum SHA256 386bdbb0b812e912985b4e956d348a699db38eedc7e42f64adab105f74b9317f matches reported digest. Build logs, ROS logs, revisions, package inventory, compatibility patch and output-only profile patch retained. Earlier failed run 50032574410 preserved.

Locally recomputed four estimators on exactly the same 2990 Leica position samples over 150.754163027 s. Inputs: earlier independent odometry artifact 17104976032, FAST-LIVO2 artifact 17107082365, original calibration artifact 17102424971. Verified identical bag hash and Leica calibration hash. Use estimated body orientation to transform actual prism lever arm; linearly interpolate prism positions at reference timestamps with maximum 200 ms bracketing gap, no extrapolation; independent full SE(3) retrospective alignment with no scale. All four ATE/median/max values reproduce their original workflow reports (floating-point roundoff only).

| Estimator | Prism ATE RMSE m | Median m | Maximum m |
|---|---:|---:|---:|
| AEGIS Stereo VO | 8.452108 | 7.582441 | 14.802136 |
| Horizontal KISS-ICP | .839783 | .445145 | 2.467153 |
| Vertical KISS-ICP | 11.083996 | 10.101553 | 20.924519 |
| FAST-LIVO2 | .032240 | .023795 | .094403 |

Reproduce: python -m research.map_integrity.ntu_fast_livo2_common_support --independent github-actions-artifact-17104976032.zip --fast github-actions-artifact-17107082365.zip --calibration github-actions-artifact-17102424971.zip --output common_support.json. Local execution verified (module import adjusted for repo).

FAST-LIVO2 uses camera, horizontal LiDAR and IMU with its native time/deskew settings; other three estimators are single-modality, deskew disabled, no shared IMU. Same evaluation support is not identical input or an isolated fusion-effect ablation. This is a strong external accuracy baseline on one development recording, not an independent holdout, statistical confidence, integrity guarantee, or new AEGIS fusion method. No claim of novel superiority. Keep actual reserved sequences separate for future confirmatory evaluations.
