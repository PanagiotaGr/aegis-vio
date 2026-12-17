# Real EuRoC matched-retention study — 2026-12-17

## Question

Does the fixed causal drift ranking reduce error at the SAME retained measurement fraction? A threshold that simply rejects more scans is not evidence of a better ranking. This is retrospective selective prediction, not a deployable threshold or probability guarantee.

Related work: [SUPER](https://arxiv.org/abs/2512.14189) studies VIO performance and risk assessment; [Park et al., Calibrated Prediction with Covariate Shift via Unsupervised Domain Adaptation, AISTATS 2020](https://proceedings.mlr.press/v108/park20b.html) addresses shifted calibration. Conformal coverage depends on assumptions that correlated VIO windows and domain shift may violate. We do not claim a conformal or safety guarantee or novelty based on selective metrics alone.

## Executed study

Downloaded the four real replay artifacts from [run 50005305767](https://github.com/PanagiotaGr/aegis-vio/actions/runs/50005305767) and executed the analysis locally. Source revision 106c5f8b21f3e0081ca7494a18067980f296b7e3. Same fit recordings, causal features, ridge penalty and target as REAL_HEALTH_STUDY.md; no fit on evaluation sequences. Define error as future 1 s translation displacement error, event > 0.1 m. Sort by ascending predicted risk, retain ceil(q*N) windows at q=20,40,60,80,100%. Ties are evaluated by expected uniform random tie-breaking, not ordering by truth. AURC is the discrete mean event rate over all retained counts k=1..N; lower is better. Compare all six scores plus random expectation and oracle lower bound (evaluation-only). Separately take a deterministic greedy subset spaced at least 1.075 seconds apart to avoid overlapping target horizons. Temporal and recording dependence remains; no independent-window p-values.

| Backend / sequence | Current AURC | Ridge AURC | Current retained event rate at 80% | Ridge retained event rate at 80% |
|---|---:|---:|---:|---:|
| pixel_fixed MH_01 | .1032 | .0822 | 22.95% | 16.94% |
| pixel_fixed MH_04 | .2696 | .2294 | 42.36% | 40.40% |
| pixel_adaptive MH_01 | .1051 | .0904 | 23.02% | 19.18% |
| pixel_adaptive MH_04 | .3037 | .2802 | 47.34% | 45.66% |

Non-overlap check (160 windows MH_01 and 85 MH_04 per backend):

| Backend / sequence | Current AURC | Ridge AURC | Current event rate at 80% | Ridge event rate at 80% |
|---|---:|---:|---:|---:|
| pixel_fixed MH_01 | .1156 | .0925 | 25.78% | 18.75% |
| pixel_fixed MH_04 | .2893 | .2394 | 44.12% | 41.18% |
| pixel_adaptive MH_01 | .1067 | .0906 | 23.44% | 17.97% |
| pixel_adaptive MH_04 | .3371 | .2962 | 50.00% | 47.06% |

Ridge reduces AURC in four of four exploratory comparisons, including on the non-overlapping subset. Absolute event rates remain high on difficult recordings. All four recordings have already been examined in this project. The evaluation sorting uses a complete recording for retrospective comparison, NOT online thresholds; the oracle is explicitly not an operational baseline. No claim of safety or navigation improvement.

## Frozen additional-recording evaluation (before execution)

New workflow uses V1_01_easy / V1_02_medium for fitting; MH_02_easy / MH_03_medium / MH_05_difficult for evaluation, same full remaining sequence after 100-pair startup, same existing estimators and 1-second labels, no model/feature/threshold selection after viewing these outputs. These are additional recordings, not necessarily never examined in the wider project. They are still Machine Hall, not independent environments. Primary metric per recording/backend: all-window AURC difference (ridge minus current risk). Secondary: non-overlap AURC and matched 80% event rate. Report every recording, including failure to complete or associate; no frame-level significance claim. Cross-dataset validation and externally implemented SUPER remain pending. A real operating policy requires causal thresholds and evidence of calibration under shift, separate from ranking performance.

Reproduce the original local analysis from root:
`python -m research.map_integrity.selective_integrity --root /path/to/recordings --output /tmp/selective_integrity.json`
Additional split: append `--new-evaluation`. Original artifact IDs in REAL_HEALTH_STUDY.md. New workflow results pending.
