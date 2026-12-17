# Shared-estimator error diagnostic on actual NTU VIRAL — development only

Executed locally on the original successful modality artifacts 17110391971 (LIVO) and 17108513264 (LIO), run 50039044105. Both native estimators use the same horizontal LiDAR and body IMU, with camera additionally in LIVO. Exact trajectory SHA256 checks against each original report, same audited bag SHA256 and byte-identical Leica reference CSV (SHA256 79d676b4a23d57d8492d773cac1bb173ac5190cb311887b1ac7d9dd7b60e839f). No additional sensor replay. Reproduce: python -m research.map_integrity.ntu_shared_error_audit --livo github-actions-artifact-17110391971.zip --lio github-actions-artifact-17108513264.zip --output shared_error.json.

Use estimated orientation and calibrated body-to-prism lever arm. Interpolate prism positions to common Leica timestamps (2990, no extrapolation, max 200 ms bracket). Separately align each estimator to Leica using a 10 s or 20 s prefix of the reference interval only; fit rotation by proper orthogonal Procrustes, no scale. Subsequent 1 s displacement vectors compared to the same reference displacement; endpoint tolerance 75 ms, choose nonoverlapping windows chronologically. Compute displacement error vectors e_V and e_L in the fitted reference frame, their norm correlation and disagreement norm ||e_V-e_L||. This is retrospective reference-aligned analysis, not a deployable live residual or a covariance estimator. Common reference noise and prefix rotation errors may themselves induce correlations. Thresholds 2/5/10 cm are exploratory, not safety bounds.

| Alignment prefix | Prefix rows | Subsequent disjoint windows | LIVO displacement RMSE m | LIO displacement RMSE m | Disagreement RMSE m | Error norm Pearson r |
|---|---:|---:|---:|---:|---:|---:|
|10 s|199|136|.074742|.061129|.023684|.924573|
|20 s|397|127|.027532|.024202|.017322|.658943|

The 10 s alignment is poorly conditioned: singular values for LIVO 448.436, 4.317, .162; 20 s values 2406.400, 324.316, 212.717. Thus 10 s estimates are particularly sensitive to alignment and should not be interpreted as physical common-mode failure. The 20 s result is a sensitivity analysis, not a preregistered primary outcome. Per-axis error correlations at 20 s .817678, .838221, .706420. Both prefixes and evaluation windows use the same previously examined recording. Temporal dependence remains even without overlapping windows.

| Prefix | Threshold m | Both displacement errors exceed | Both exceed and disagreement <= threshold |
|---|---:|---:|---:|
|10 s|.02|124|65|
|10 s|.05|88|87|
|10 s|.10|3|3|
|20 s|.02|56|41|
|20 s|.05|2|2|
|20 s|.10|0|0|

The data illustrate that small inter-estimator disagreement is not a sufficient bound on individual displacement errors. Neither correlation nor these counts identify shared IMU or LiDAR as the cause, establish a calibrated joint covariance, demonstrate fault detection, or prove independence of Leica errors. No injected faults, no online reference use, no physical navigation or map recovery. New held-out recordings and a reference-independent monitor are required before drawing general conclusions. No changes to the production estimator.
