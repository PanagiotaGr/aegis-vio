# Real EuRoC feature ablation and recording-level sensitivity — 2026-12-17

Executed locally using actual replay artifacts: original four from [run 50005305767](https://github.com/PanagiotaGr/aegis-vio/actions/runs/50005305767), additional three from [run 50009470839](https://github.com/PanagiotaGr/aegis-vio/actions/runs/50009470839). Artifact IDs: V1_01 17093926120, V1_02 17093906432, MH_01 17093134608, MH_04 17093483232, MH_02 17096070042, MH_03 17095700562, MH_05 17094894587. Recomputed the full predictor AURC on both backends and all five evaluation recordings, including nonoverlap subsets. All 14 input CSV SHA256 values match the previous original and frozen reports; the calibration CSV hashes are identical between the two runs. All 20 full-predictor AURC values match the earlier reports to absolute tolerance 1e-12.

## Equal-recording-weight aggregate

Primary frozen additional split is MH_02/MH_03/MH_05; combined five-recording aggregate is descriptive and includes the two earlier exploratory recordings. Means weight recordings equally; neither frames nor backend variants are independent replications.

| Split / backend | Current risk AURC | Full predictor AURC | Relative reduction | Current event rate at 80% retention | Full event rate at 80% |
|---|---:|---:|---:|---:|---:|
| Additional fixed | .21510 | .17840 | 17.06% | 34.74% | 30.42% |
| Additional adaptive | .24106 | .21376 | 11.33% | 36.95% | 33.83% |
| Combined fixed | .20361 | .16935 | 16.83% | 33.90% | 29.72% |
| Combined adaptive | .22639 | .20238 | 10.61% | 36.24% | 33.26% |
| Additional fixed, nonoverlap | .22618 | .17986 | 20.48% | 33.90% | 29.09% |
| Additional adaptive, nonoverlap | .23545 | .20235 | 14.06% | 35.22% | 32.13% |

Dropping one of the three additional evaluation recordings at a time (no refit) leaves the mean absolute AURC gain positive in every case: fixed .02760–.04366; adaptive .02224–.03141. This is sensitivity to recording composition, not cross-validation or a confidence interval. Full predictor closes 37.18% and 24.88% of the respective current-risk-to-oracle AURC gap in the additional recordings. The oracle uses future reference and cannot be deployed.

## Post-hoc diagnostic ablations

Freeze the existing source split, feature scaling, 0.1 ridge penalty, labels and metric. Refit separate models only on original V1_01/V1_02 calibration CSVs with predetermined feature groups (see code). This is exploratory since all five evaluation recordings have been seen. Do not select a new production model from these results and report the same recordings as independent confirmation. The existing frozen TUM-VI evaluation is unchanged.

Macro AURC, three additional recordings, all windows (lower is better):

| Model | Structureless fixed | Structureless adaptive |
|---|---:|---:|
| Existing risk | .21510 | .24106 |
| Elapsed time only | .21879 | .24484 |
| Full nine-feature predictor | .17840 | .21376 |
| Without current risk and trailing risk maximum | .20977 | .32022 |
| Without trailing risk/quality history | .17722 | .21376 |
| Without speed | .23201 | .25323 |
| Vision diagnostics, including staleness and trailing quality, no risk or speed | .46762 | .49034 |
| Speed only | .20888 | .23048 |
| Random expected | .41908 | .44536 |
| Oracle lower bound | .11639 | .13135 |

Removal of speed worsens both backend means; the speed-only baseline is competitive, so part of the improvement may reflect motion magnitude rather than imminent physical failure. Removing the two explicit trailing history features gives nearly identical or slightly lower AURC, so this study does not demonstrate incremental benefit from those features. Vision-only diagnostics perform worse than random expectation on these target recordings. No causal feature attribution: correlated inputs, fixed regularization, only three additional recordings in one physical environment. Full report includes all-window and non-overlap evaluations on five recordings and input hashes. Retrospective ranking is not a deployable threshold.

Reproduce from repository root with the seven extracted artifact folders under a common root:
`python -m research.map_integrity.feature_ablation --root /path/to/recordings --output /tmp/feature_ablation_results.json`.
No synthetic data, new sensor replay, changes to estimator or live navigation. No model selection or independent test claim for the ablations.
