# Motion-normalized real EuRoC error prediction — 2026-12-17

Executed locally on the seven previously examined real replay artifacts listed in FEATURE_ABLATION_2026_12_17.md. This is post-hoc hypothesis testing, NOT a new independent evaluation, and does not change the ongoing frozen TUM-VI experiment. No new sensor replay or synthetic scientific data. Same source split, two estimator variants, causal features and ridge regularization as earlier studies.

Target: ratio of the one-second world-frame displacement discrepancy to max(0.5 m, reference path length during the same window). Event ratio >0.2. The 0.5 m floor is an exploratory engineering choice to avoid singular relative errors near standstill; at or below it, the event definition equals absolute error >0.1 m. Future reference path length and error are used only for training/evaluation labels. Reject windows with missing intermediate reference or intersample gap >100 ms. All original labeled evaluation windows survived (3518, 1856, 2879, 2511, 2101 for MH_01, MH_04, MH_02, MH_03, MH_05 respectively). New ridge models fit normalized error on original V1_01/V1_02 only, using the existing log1p transform and equal recording weight. Compare original frozen absolute-error predictor, normalized all features, normalized without speed, speed-only fit, current risk, elapsed-only, random and oracle. AURC event threshold changed, so absolute values are not directly comparable with the previous absolute-error AURC.

| Model | Fixed AURC | Adaptive AURC | Fixed nonoverlap | Adaptive nonoverlap |
|---|---:|---:|---:|---:|
| Current risk | .10599 | .12227 | .11599 | .11780 |
| Original absolute-error predictor | .10425 | .11396 | .10970 | .10782 |
| Normalized full | .13974 | .16833 | .14555 | .17072 |
| Normalized without speed | .10610 | .11910 | .11214 | .11559 |
| Normalized speed-only | .34640 | .37233 | .34207 | .36558 |
| Elapsed time only | .10221 | .11930 | .10584 | .10808 |
| Random expected | .24728 | .26966 | .24674 | .25820 |
| Oracle lower bound | .04743 | .05545 | .04635 | .05009 |

Equal recording means on the three additional Machine Hall recordings (MH_02/MH_03/MH_05). Lower AURC is better. The normalized full model is worse than current risk on both backends; removing speed substantially improves it but does not uniformly beat current risk or the original predictor. Elapsed-only is competitive. On additional sequences the distance floor is active in 50.1%, 31.2%, and 22.8% of windows respectively; this target therefore does not remove all dependence on motion. Different floor and event definitions may change findings and should be preregistered on new recordings rather than optimized here. Neither this nor earlier studies establish motion-independent fault diagnosis. No live control changes.

Reproduce: `python -m research.map_integrity.motion_normalized --root /path/to/recordings --output /tmp/motion_normalized_results.json`. Full report includes input hashes, both backends, five evaluation recordings, bin-free matched-retention AURC and nonoverlap subsets. The software tie/threshold check passed locally; full CI pending.
