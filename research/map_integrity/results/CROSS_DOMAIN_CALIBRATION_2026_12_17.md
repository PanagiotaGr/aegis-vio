# Cross-domain causal threshold audit — 2026-12-17

Executed locally using actual sensor replay CSV artifacts: source V1_01/V1_02 from run 50005305767 (17093926120, 17093906432), target room1/room2 from run 50015884286 (17099335605, 17097897368), and original frozen transfer report 17097054987. All four target CSV SHA256 values match the original report; both source models reproduce coefficients and thresholds to absolute tolerance 1e-10. The fixed-policy retention is reproduced. No new sensor replay, target refitting or synthetic scientific data. Both target rooms have already been examined, so this is a post-hoc policy audit, not a fresh independent test.

Evaluate fixed source 80th-percentile cutoff, rolling target 80th-percentile over strictly past 10 seconds (source cutoff until five seconds of history), rolling capped at source 95th percentile, and either rolling variant with the previously used current-risk <0.75 and visual age <=0.25 s guard. Use the existing rolling quantile and full-stream causal feature implementations without changing the model. Compute every policy over all frames, including those without reference labels, then associate labeled windows for error evaluation. The event is future 1 s displacement error >0.1 m; it is not an online observable or a physical fault label. Guard constants are exploratory defaults, not safety requirements. A cap cannot enforce a target-domain error rate.

## Frozen predictor policy results

Each policy cell gives retained labeled windows % / conditional event rate among retained windows %. Unfiltered prevalence is reported separately.

| Backend / room | All event rate | Fixed cutoff | Rolling | Capped rolling | Guarded rolling |
|---|---:|---|---|---|---|
| fixed room1 | 50.40% | 19.34 / 3.39 | 63.66 / 54.00 | 14.37 / 5.09 | 63.62 / 54.03 |
| fixed room2 | 60.54% | 18.94 / 6.26 | 61.12 / 68.87 | 13.44 / 8.82 | 61.03 / 68.90 |
| adaptive room1 | 45.93% | 16.80 / 1.83 | 61.08 / 51.61 | 12.29 / 4.70 | 61.04 / 51.64 |
| adaptive room2 | 58.13% | 18.37 / 6.94 | 59.75 / 67.65 | 11.73 / 13.11 | 59.45 / 67.70 |

In all four pairs, uncapped adaptation raises retention but also raises the conditional event rate above even the unfiltered prevalence. Guarding makes negligible improvement in availability or risk. Source caps are again very conservative; here they retain fewer labeled windows than the fixed 80th-percentile cutoff and admit a larger conditional event fraction. Longest consecutive rejection spans for fixed/rolling ridge are 105.80/3.45, 96.80/3.60, 107.20/2.90 and 96.80/3.80 seconds respectively, measured on the full diagnostic stream. These are not physical robot stop durations.

Current-risk comparator, same policies and source-only parameters:

| Backend / room | Fixed | Rolling | Capped rolling |
|---|---|---|---|
| fixed room1 | 16.11 / 1.20 | 63.82 / 58.70 | 12.72 / 7.27 |
| fixed room2 | 18.28 / 5.77 | 66.96 / 66.47 | 14.32 / 5.21 |
| adaptive room1 | 13.49 / 0.57 | 62.74 / 54.79 | 9.83 / 3.14 |
| adaptive room2 | 16.04 / 3.29 | 65.64 / 65.60 | 10.41 / 4.64 |

No policy consistently dominates on risk and availability. The rolling percentile estimates relative score rank, not absolute event probability; sustained degradation can become the new normal. These results disfavor unconstrained label-free percentile adaptation. No target-label-assisted tuning, no certified risk control or closed-loop benefit. A future method requires independent observable reference or defensible shift assumptions, prospective limits and fresh recordings. Do not select a policy from these data and present them as untouched tests.

## Reproduce

Extract the four replay folders under one root and the original transfer JSON from its artifact; run:
`python -m research.map_integrity.cross_domain_calibration --root /path/to/recordings --original /path/to/tum_vi_transfer.json --output /tmp/cross_domain_calibration_results.json`.

Local JSON SHA256: 1b85f324a41262d010f5509c7903c76d7b8eb56583b380158be8da0055b26097. Full report includes input hashes, both backends, both scores, all five policies, full-stream retention, accepted-bad/rejected-good fractions and transitions. Two local software tests passed (prefix invariance and cap/health guard behavior). Full CI pending. No live estimator, ROS navigation, or safety behavior changed.
