# Real EuRoC cross-revision repeatability — 2026-12-17

Executed locally against eight downloaded actual replay artifacts, original [run 50005305767](https://github.com/PanagiotaGr/aegis-vio/actions/runs/50005305767) and repeat [run 50020606166](https://github.com/PanagiotaGr/aegis-vio/actions/runs/50020606166). Revisions 106c5f8b21f3e0081ca7494a18067980f296b7e3 and 5eda937c5e221d6179628e103df123431554b553. All four acquisition manifests byte-identical; replay manifests agree excluding revision and metrics (OpenCV 4.14.0, NumPy 2.4.6, startup skip 100, reference-assisted initialization). Same timestamp support and ground-truth columns for all 16 comparisons. No visual-update flag changed. Eight of sixteen CSVs byte-identical. No additional sensor replay performed locally.

| Recording | Original artifact | Repeat artifact | Identical CSVs / 4 | Max absolute ATE change m | Max instantaneous 3D position difference m |
|---|---:|---:|---:|---:|---:|
| V1_01_easy | 17093926120 | 17100007468 | 2 | 2.523e-9 | 6.149e-8 |
| V1_02_medium | 17093906432 | 17100301683 | 4 | 0 | 0 |
| MH_01_easy | 17093134608 | 17100735927 | 0 | .007273 | .077355 |
| MH_04_difficult | 17093483232 | 17099748092 | 2 | 1.755e-8 | 5.285e-8 |

Identical six of eight structureless CSVs; both MH_01 structureless outputs differ. For MH_01 fixed/adaptive chained ATE original to repeat: 4.823443→4.816968 m and 4.821877→4.815429 m. Structureless fixed/adaptive: 1.042851→1.035578 m and 1.014288→1.011523 m. Max instantaneous position norm differences for MH_01 fixed/adaptive chained .077355/.077209 m and structureless .026141/.021946 m. Maximum absolute risk differences .035194/.023939/.026026/.025748 respectively.

The overall trajectory metrics are close, but not every output is bitwise deterministic. Different revisions and execution environments may contribute; this comparison does not isolate a cause. Do not equate aggregate repeatability with per-frame risk reproducibility, independent statistical replication, or verified physical safety. Preserve the original frozen predictor source CSVs and hashes; do not silently substitute rerun artifacts. No claim of independent accuracy improvement.

Reproduce: python -m research.map_integrity.replay_repeatability --pair original1.zip repeat1.zip --pair original2.zip repeat2.zip --pair original3.zip repeat3.zip --pair original4.zip repeat4.zip --output repeatability.json, using the four pairs above. Report includes all CSV hashes, per-method ATE, instantaneous position and risk differences, and update flags. Code executed locally on all eight artifacts. Full CI pending.
