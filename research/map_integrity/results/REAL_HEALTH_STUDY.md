# Real-data causal health-score pilot — 2026-12-17

Executed locally on the original CSV artifacts from [run 50005305767](https://github.com/PanagiotaGr/aegis-vio/actions/runs/50005305767), source revision 106c5f8b21f3e0081ca7494a18067980f296b7e3. No synthetic data or new sensor replay. This is a retrospective exploratory analysis, not a registered confirmatory experiment. All four recordings have already been examined in this project.

Target: norm of the estimated minus reference displacement over the following 1 s (first timestamp at or after 1 s, maximum additional 75 ms), event > 0.1 m. Ground truth enters only training labels and offline evaluation labels. Input features: present risk, visual quality, innovation, missing innovation indicator, feature count, time since last update, trailing 20-sample risk/quality, and past estimated speed. No future measurements in inputs. Equal recording weight, ridge regression with penalty 0.1, log1p error target. Fit on V1_01_easy/V1_02_medium only; evaluate separately on MH_01_easy/MH_04_difficult. Cutoffs fitted to target 80% retention on calibration recordings only. Compare current risk, quality, NIS, stale age, elapsed time and causal ridge.

## Results (actual local execution, rounded)

| Backend | Evaluation | Events / windows | Current AP | Ridge AP | Current AUROC | Ridge AUROC | Current retention | Ridge retention | Ridge retained event rate |
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|
| pixel_fixed | MH_01 | 909/3518 | 0.4111 | 0.6268 | 0.7627 | 0.8423 | 0.2169 | 0.2175 | 0.0000 |
| pixel_fixed | MH_04 | 830/1856 | 0.5414 | 0.6655 | 0.6692 | 0.7645 | 0.2430 | 0.2150 | 0.0902 |
| pixel_adaptive | MH_01 | 907/3518 | 0.4053 | 0.5531 | 0.7568 | 0.8133 | 0.2581 | 0.2351 | 0.0024 |
| pixel_adaptive | MH_04 | 950/1856 | 0.6419 | 0.7088 | 0.7059 | 0.7613 | 0.2500 | 0.2295 | 0.0939 |

Elapsed-only AP respectively 0.3977, 0.4983, 0.3925, 0.5670. Ridge ranks events better than current risk in all four comparisons, but transferred cutoffs retain only 21–24% rather than 80%. Ridge does not consistently improve the retained event rate versus existing risk (fixed MH_04: 9.02% vs 8.43%; adaptive MH_04: 9.39% vs 9.05%). This is a negative operating-point result, despite improved ranking. No safety, calibrated probability, physical fault classification, or navigation improvement claim. Overlapping windows are correlated; there are only two evaluation recordings. Need unseen environments and matched-retention comparison before conclusions.

## Reproduce

Download the original artifacts (do not substitute invented trajectories) and extract each into its sequence directory under a common root:
- [V1_01_easy](https://github.com/PanagiotaGr/aegis-vio/actions/runs/50005305767/artifacts/17093926120)
- [V1_02_medium](https://github.com/PanagiotaGr/aegis-vio/actions/runs/50005305767/artifacts/17093906432)
- [MH_01_easy](https://github.com/PanagiotaGr/aegis-vio/actions/runs/50005305767/artifacts/17093134608)
- [MH_04_difficult](https://github.com/PanagiotaGr/aegis-vio/actions/runs/50005305767/artifacts/17093483232)

Run from repo root: `python -m research.map_integrity.real_health_study --root /path/to/recordings --output /tmp/health_study.json`. Report retains coefficients, input CSV hashes, all six baseline scores and per-recording metrics. Fit/evaluation recording identities are fixed; no new model selection on Machine Hall. This predictor is not integrated into live control.
