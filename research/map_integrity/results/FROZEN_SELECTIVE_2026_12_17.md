# Completed frozen additional-recording evaluation — 2026-12-17

All five replay jobs and the analysis job succeeded in [run 50009470839](https://github.com/PanagiotaGr/aegis-vio/actions/runs/50009470839). [Full original artifact](https://github.com/PanagiotaGr/aegis-vio/actions/runs/50009470839/artifacts/17095121813). Source revision 5a244c792aaa561cb0e9a2b0de6b3af7a00320a7. The JSON next to this document preserves the metrics printed in the completed analysis logs.

Fit V1_01/V1_02; evaluate MH_02/MH_03/MH_05 with frozen causal ridge ranking. Lower AURC is better. At matched 80% retention, lower event fraction is better.

| Backend | Sequence | Current AURC | Ridge AURC | Relative AURC reduction | Current event fraction at 80% | Ridge event fraction at 80% |
|---|---|---:|---:|---:|---:|---:|
| pixel_fixed | MH_02_easy | 0.1279 | 0.1051 | 17.81% | 24.18% | 21.31% |
| pixel_fixed | MH_03_medium | 0.2276 | 0.1727 | 24.11% | 27.28% | 21.70% |
| pixel_fixed | MH_05_difficult | 0.2898 | 0.2574 | 11.19% | 52.77% | 48.25% |
| pixel_adaptive | MH_02_easy | 0.1610 | 0.1419 | 11.86% | 28.34% | 26.69% |
| pixel_adaptive | MH_03_medium | 0.2389 | 0.2135 | 10.63% | 27.82% | 23.74% |
| pixel_adaptive | MH_05_difficult | 0.3233 | 0.2859 | 11.57% | 54.67% | 51.04% |

All six comparisons improve AURC and matched-80% event rate. All six nonoverlapping-window comparisons also improve both metrics. Ridge has the lowest AURC among the non-oracle baselines in these six all-window comparisons. Combined with the previous exploratory MH_01/MH_04 analysis, ten backend-recording pairs improve versus current risk; this is five recordings, not ten independent trials. MH_05 still has substantial accepted-event fractions, around 48–51% at 80% retention. No safe operating threshold or navigation improvement is established. Further independent environments, external estimator comparison, prospective calibration and actual controlled recovery trials are necessary. Do not select or refit the model on these outputs and call the same recordings untouched validation.
