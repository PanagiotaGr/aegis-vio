# Speed-stratified real EuRoC audit — 2026-12-17

Executed locally using the same seven actual replay artifact folders listed in FEATURE_ABLATION_2026_12_17.md. All 14 input CSV hashes match that prior report. Two software regression tests passed locally. No new sensor replay, no synthetic scientific data. This is post-hoc analysis of already examined recordings, not a new held-out experiment. The frozen TUM-VI predictor is unchanged.

Question: does the full predictor rank future displacement error better *within* approximate current estimated-speed strata, or primarily by distinguishing motion magnitudes? For each backend compute three equal-recording-weight quartiles of causal estimated speed using original V1_01/V1_02 fit windows only: fixed 0.362613/0.598302/0.959711 m/s; adaptive 0.359174/0.599965/0.961927 m/s. Apply these edges to target recordings, rank separately inside each nonempty bin, and average the bin AURC and bin 80%-retention event rate using bin population weights. Average recordings equally. The resulting stratified AURC is a different estimand from unstratified AURC; bin 80% point uses ceil(.8*n), with population weighting rather than exact pooled retained counts. Use same original predictor and speed-only fitted control, current risk, elapsed-only and random tie expectation. No target fitting or label-dependent bin edges.

## Additional three recordings: population-weighted within-speed-bin AURC

| Backend | Current risk | Full predictor | Speed only | Elapsed only | Random | Relative full reduction vs current |
|---|---:|---:|---:|---:|---:|---:|
| Fixed all | .254833 | .247721 | .345833 | .251712 | .419082 | 2.79% |
| Adaptive all | .286701 | .281875 | .370968 | .286251 | .445363 | 1.68% |
| Fixed nonoverlap | .254732 | .238722 | .310796 | .238298 | .406571 | 6.29% |
| Adaptive nonoverlap | .267268 | .258353 | .319087 | .257921 | .428344 | 3.34% |

Unstratified additional-recording reductions were 17.06% and 11.33% respectively. Within-speed-bin all-window gains are much smaller. The nonoverlap elapsed-only control marginally beats the full predictor on both backend means. At the weighted within-bin 80% point, full predictor event fractions are 35.75% fixed and 38.27% adaptive vs 37.00% and 39.18% for current risk; elapsed-only gives 35.32% and 37.86%. MH_03 adaptive within-bin AURC worsens (.2443 to .2556). The full predictor is not uniformly superior after approximate motion stratification.

Interpretation: motion magnitude and elapsed time are plausible contributors to the original ranking gain. Conditioning on estimated speed (itself affected by estimator error) with coarse bins does not establish causal attribution or fully remove confounding. Elapsed time is a strong retrospective baseline here, not a general fault detector. No physical fault, safety, navigation or independent generalization claim. Future experiments should pre-register motion-normalized or relative error targets and compare against speed/time controls on fresh recordings; do not change the ongoing frozen TUM-VI protocol after viewing its outputs.

Reproduce: `python -m research.map_integrity.speed_stratified --root /path/to/recordings --output /tmp/speed_stratified_results.json`. Full report contains all five recordings, both backends, both window subsets, bin counts and all input hashes. Existing recorded sensor artifacts are not redistributed.
