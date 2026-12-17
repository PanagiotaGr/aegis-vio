# Reference-conditioned endpoint integrity — 2026-12-17

## Mathematical model
For a fixed scan point set S, let E(A,B)=max over p in S of ||Ap-Bp||, where A and B are rigid transforms into the common world frame. Triangle inequality gives |E(V,G)-E(V,L)| <= E(L,G), for stereo VO V, LiDAR odometry L and offline reference G. Consequently, if the LiDAR reference error E(L,G) is at most b, the VO endpoint error lies in [max(0,d-b),d+b], where d=E(V,L). This is a conditional deterministic implication, not a probabilistic guarantee that b is valid. Common drift, synchronization, frame conventions, sensor degeneracy and reference errors can invalidate the practical interpretation. It is not novel to use the triangle inequality.

At tolerance T, accept only if d+b<=T, reject only if d-b>T, else abstain as ambiguous. Decision does not use target reference. A disagreement value alone is not an error bound. This work uses real stereo VO, not full VIO, and KISS-ICP LiDAR odometry; OXTS is reference only, not a third independent online estimator. No motion commands, mapping changes, or certified integrity.

## Actual post-hoc pilot
Downloaded the original [KITTI cross-sensor artifact 17094237937](https://github.com/PanagiotaGr/aegis-vio/actions/runs/50006005449/artifacts/17094237937). JSON SHA256 153a050c6dd1d54ca5a8d63e711d2506af121cf53310ccbce2999a0815b402fd; source revision 8472a867e3d1114693cee4da37d47ce8f9e7374d. Executed reference_interval.py on the preserved actual endpoint diagnostics, excluding frame zero (shared identity initialization). 59 scans per drive, already examined data. The 0.5 m and 1 m margins are illustrative, not fit or certified; oracle uses actual LiDAR reference error for a mathematical check only.

| Drive | Max LiDAR endpoint error m | Max abs(disagreement - VO endpoint error) m | 0.5 m interval empirical coverage |
|---|---:|---:|---:|
| 0014 | .743323 | .627781 | 52/59 (88.14%) |
| 0052 | .645209 | .352505 | 59/59 (100%) |

1 m illustrative and oracle intervals contain the observed errors for all 118 evaluated scans. This cannot establish coverage on future drives. At the descriptive 5 m tolerance:

| Drive / method | Accepted | Rejected | Ambiguous | False accepts | False rejects |
|---|---:|---:|---:|---:|---:|
| 0014 disagreement only | 11 | 48 | 0 | 0 | 0 |
| 0014 margin .5 m | 9 | 47 | 3 | 0 | 0 |
| 0052 disagreement only | 15 | 44 | 0 | 1 | 0 |
| 0052 margin .5 m | 13 | 42 | 4 | 0 | 0 |

A margin avoided one observed false acceptance at the cost of fewer accepted scans. At 2 m, 0014 accepts zero scans under both policies. This is not independent validation or proof of safety; sample counts are temporally dependent, and 5 m is a diagnostic endpoint tolerance, not allowable robot localization error. Three local software tests passed (partition, conditional interval, invalid inputs). Reproduce with python -m research.map_integrity.reference_interval --artifact cross_sensor.json --output reference_interval_audit.json.

## Frozen additional-recording protocol (before results)
New workflow acquires actual official KITTI raw synchronized archives (Geiger et al., IJRR 2013, https://www.cvlibs.net/datasets/kitti/raw_data.php), 60-frame prefixes, date 2011_09_26. Existing 0005 is the only calibration drive; two additional drives 0009 and 0011 not used by the earlier pilot are evaluation. Use the same stereo VO, KISS-ICP 1.2.3 (deskew off), range-filtered and subsampled endpoints, OXTS initialization and evaluation as before. Fit b only as empirical source 95th percentile of LiDAR endpoint errors, excluding shared identity anchor. Freeze 5 m primary tolerance with 1,2,10 m secondary. No target fitting, no target GT in decisions; target GT only for computing observed coverage and errors. Report per-drive source-margin coverage, endpoint interval coverage, all three decision counts, false accepts/rejects, VO and LiDAR ATE, and direct disagreement baseline. Oracle is clearly non-deployable. Preserve failures, acquisition member hashes and exact revision. Same date and rig, not cross-city or cross-dataset generalization; small prefixes and empirical quantile, no conformal or statistical guarantee. No claims on new drives before the workflow completes.
