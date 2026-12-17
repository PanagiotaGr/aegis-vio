# Completed frozen KITTI reference-conditioned integrity evaluation — 2026-12-17

Original [run 50020606423](https://github.com/PanagiotaGr/aegis-vio/actions/runs/50020606423) completed successfully, AEGIS revision 5eda937c5e221d6179628e103df123431554b553, KISS-ICP 1.2.3. Downloaded original [artifact 17098869813](https://github.com/PanagiotaGr/aegis-vio/actions/runs/50020606423/artifacts/17098869813), reference_interval.json SHA256 0039970d7bb08ddd3cb9d05a717747b5f7e9080ef0d59ef05dc3130f6807edfc. Actual synchronized KITTI stereo VO, LiDAR and offline OXTS reference. No new sensor replay performed locally. Frozen protocol in REFERENCE_INTERVAL_2026_12_17.md; source 0005, evaluation 0009/0011, 60 frames each, exclude common identity anchor. No target fitting. Independently recomputed source quantile, triangle inequality and all 24 target decision tables from the artifact diagnostic rows; counts and interval coverages agree with original output.

Source empirical 95th percentile (higher method) reference endpoint margin b = 0.7297679273250811 m, covers 57/59 source scans. Target reference-margin coverage is 32/59 = 54.24% on each drive. Actual VO endpoint interval coverage is distinct: 53/59 = 89.83% on 0009 and 59/59 = 100% on 0011. Oracle intervals contain all observed endpoint errors; not deployable. Triangle inequality holds in all 177 non-anchor source and target observations.

| Drive | VO ATE m | LiDAR ATE m | Max LiDAR endpoint error m | Reference margin coverage | VO interval coverage |
|---|---:|---:|---:|---:|---:|
| 0009 | 1.022917 | .875666 | 1.709148 | 32/59 | 53/59 |
| 0011 | 36.057363 | .684091 | 1.201297 | 32/59 | 59/59 |

## Decision results (all frozen tolerances)

A=accept, R=reject, U=ambiguous, FA=false accept, FR=false reject. No false rejects for either policy across these observations. Counts are scans, not independent trials. Direct disagreement baseline and source margin use no target truth for decisions.

| T m | Drive | Bad scans | Direct A/R/U | Direct FA | Source margin A/R/U | Source margin FA |
|---:|---|---:|---|---:|---|---:|
| 1 | 0009 | 32 | 39/20/0 | 12 | 6/6/47 | 0 |
| 1 | 0011 | 54 | 5/54/0 | 0 | 4/53/2 | 0 |
| 2 | 0009 | 9 | 54/5/0 | 4 | 47/0/12 | 0 |
| 2 | 0011 | 53 | 6/53/0 | 0 | 6/52/1 | 0 |
| **5 (primary)** | 0009 | 0 | 59/0/0 | 0 | 59/0/0 | 0 |
| **5 (primary)** | 0011 | 51 | 8/51/0 | 0 | 8/50/1 | 0 |
| 10 | 0009 | 0 | 59/0/0 | 0 | 59/0/0 | 0 |
| 10 | 0011 | 47 | 12/47/0 | 0 | 12/46/1 | 0 |

At the primary 5 m tolerance both policies accept 67/118 and have zero observed false accepts. The margin adds one ambiguous scan instead of rejecting it; no primary improvement established. At secondary 1 m tolerance false accepts decrease 12→0 with accepted scans 44→10; at 2 m they decrease 4→0 with accepted scans 60→53. These are observed secondary tradeoffs, not a safety guarantee. The low transfer coverage of the reference margin invalidates any general 95% bound interpretation. The geometry is a conditional inequality, not a statistical calibration result.

Same recording date, same sensor rig, short prefixes and temporal dependence. OXTS is offline evaluation reference, not independent live verification. Stereo VO is not full VIO, and this work neither fuses IMU nor modifies navigation. No claim of novel mathematical inequality, certified safety, map improvement or cross-city generalization. Both new drives are now examined; further tuning requires fresh evaluation data. Archive the actual results rather than change the primary tolerance or select favorable secondary results.
