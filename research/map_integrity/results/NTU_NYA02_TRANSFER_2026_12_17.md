# Completed frozen NTU VIRAL nya_02 integrity transfer — 2026-12-17

Actual native [run 50050994269](https://github.com/PanagiotaGr/aegis-vio/actions/runs/50050994269), revision 2a2e0c3f6ef8681fd32d67fef48dc0441b3d974c. All three jobs passed; original failed calibration-check run retained. Artifacts: LIVO 17118372644, LIO 17118841395, vertical 17114438664. PR 75 merged 6f0d5118540936012109ea22c2b9314ab555978a. Actual target bag SHA256 00c98142333fc4e77aff5cd9f2752dde69c5acb71cd40c81d3dbd2694b143452. Locally executed the frozen transfer script against these downloaded artifacts, verifying trajectory hashes, original prism calibration, native mode and identical reference bytes. Output JSON SHA256 f2cbb8c0d97405751dae6ce003b7e5f8ad0d39eb544e0e2cbf4f626a47f0166c. No new sensor replay locally.

| Native estimator | Pose rows | Prism ATE RMSE m | Median m | Maximum m |
|---|---:|---:|---:|---:|
| LIVO | 4283 | .039850731 | .029417065 | .165361046 |
| LIO | 4284 | .029352354 | .025263284 | .111623280 |
| Vertical KISS-ICP raw | 4286 | 2.889348730 | 2.353135262 | 7.616806962 |

All three original reports use all 7679 Leica samples, span 388.212953091 s, retrospective SE(3) alignment without scale. Not independently recomputed ATE in this script. The monitor instead uses scalar 1 s prism displacement magnitude, no alignment needed. Reference used only for offline labels. Grid from pose times, same nonoverlap, 150 ms decision delay, 200 ms bracket-gap limit as source. All 428 scheduled windows supported by the estimators in header time; 388 have reference support, 40 cannot be scored. No claim of actual online availability. Source-frozen margins LIO .036964397825566514 m; vertical 6.150159593589334 m. Primary tolerance .05 m; secondary .02/.10/.20 m. No target fitting or threshold selection.

| Tolerance m | Bad | Naive shared A/R/U (FA/FR) | Shared margin A/R/U (FA/FR) | Separate margin A/R/U (FA/FR) | Both groups A/R/U (FA/FR) |
|---:|---:|---|---|---|---|
| .02 | 89 | 368/20/0 (77/8) | 0/2/386 (0/0) | 0/0/388 (0/0) | 0/0/388 (0/0) |
| .05 | 8 | 386/2/0 (6/0) | 321/1/66 (6/0) | 0/0/388 (0/0) | 0/0/388 (0/0) |
| .10 | 1 | 387/1/0 (0/0) | 386/0/2 (0/0) | 0/0/388 (0/0) | 0/0/388 (0/0) |
| .20 | 0 | 388/0/0 (0/0) | 388/0/0 (0/0) | 0/0/388 (0/0) | 0/0/388 (0/0) |

A=accept, R=reject, U=abstain, FA=false accept, FR=false reject; all on matched labeled support. Primary shared acceptance declines from 386/388 (99.48%) to 321/388 (82.73%) while retaining all six false accepts; conditional bad fraction rises from 6/386 (1.55%) to 6/321 (1.87%). No improvement at primary threshold. LIO witness margin covers 373/388 (96.13%) and resulting target interval 377/388 (97.16%); vertical covers 388/388 for both, but with unusably wide margin. Marginal coverage does not guarantee low error among accepted decisions. Secondary .02 m avoidance of false accepts entirely trades away acceptance. Separate/both policies never accept at any frozen tolerance; their zero false accepts are vacuous. Only one reserved target recording; nonoverlap does not imply statistical independence. Direction errors and absolute positioning not monitored. No generalization, calibrated protection level, new covariance estimator, navigation or map recovery demonstrated.

Reproduce: python -m research.map_integrity.ntu_frozen_transfer --livo github-actions-artifact-17118372644.zip --lio github-actions-artifact-17118841395.zip --vertical github-actions-artifact-17114438664.zip --output nya02_transfer.json

Keep sbs_02 untouched for next independent evaluation. Any new method may use the now observed nya_02 data as development only and must be frozen before examining sbs_02. The current source-frozen method has failed the primary usefulness comparison; do not present it as a successful integrity method. A genuinely useful independent witness or richer directional information is required before map quarantine decisions.
