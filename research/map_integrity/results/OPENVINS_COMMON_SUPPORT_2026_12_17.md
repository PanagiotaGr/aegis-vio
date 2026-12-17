# Completed OpenVINS ablation and common-support alignment audit — 2026-12-17

Actual artifacts from [default retry](https://github.com/PanagiotaGr/aegis-vio/actions/runs/50012971433) and [ablation run](https://github.com/PanagiotaGr/aegis-vio/actions/runs/50014200616): default 17097808525, fixed calibration 17099327375, dynamic initialization 17098509337, combined 17100000783. All four artifacts share the same EuRoC MH_04 archive SHA256 and byte-identical AEGIS pixel_fixed/pixel_adaptive CSVs. The dynamic-only run also produced its complete comparison artifact. No simulated data or new sensor replay in this audit.

The common intersection contains 1875/1876 reference rows, spans 93.7 s, uses the same nearest unique association tolerance (10 ms). Fit rigid transform without scale on the first 5 s (101 rows), freeze it, measure ATE on the remaining 1774 rows. For post-prefix one-second displacement, use 1754 windows with first endpoint >=1 s and <=1.075 s. Also report alignment-free difference of displacement magnitudes; this metric is blind to direction. Prefix alignment uses reference positions offline and is not an online estimator or equal-initialization comparison. Five seconds is an exploratory evaluation choice. The complete JSON records prefix singular values, association counts and ZIP/CSV hashes. No statistical independence of overlapping windows.

| Method | Full SE(3) aligned ATE m | First-5-s fit, subsequent ATE m | 1-s displacement RMSE m (prefix rotation) | Displacement magnitude RMSE m |
|---|---:|---:|---:|---:|
| AEGIS pixel_fixed | .595674 | 1.092964 | .141972 | .083526 |
| AEGIS pixel_adaptive | .614493 | 1.152759 | .144039 | .092553 |
| OpenVINS default | diverged | diverged | 567.222891 | 566.278424 |
| OpenVINS fixed calibration | diverged | diverged | 619.713735 | 618.694448 |
| OpenVINS dynamic initialization | .119395 | .356675 | .061647 | .029106 |
| OpenVINS combined | .183201 | .346440 | .060148 | .025165 |

Both dynamic-enabled profiles avoid observed divergence and outperform AEGIS on the common support in this development recording, even when alignment is fitted only on the prefix. Dynamic-only gives lower full aligned ATE; combined gives slightly lower prefix-aligned postprefix ATE and displacement RMSE. The four configuration outcomes are consistent with an initialization-related issue, but do not prove root cause or repeated-trial reliability. The combined profile was frozen before seeing the dynamic-only output (PR 56); do not change that validation protocol. AEGIS starts with reference pose/velocity; OpenVINS independently initializes. No claim of general superiority or safety. Divergence remains a recorded outcome, not a nominal ATE score.

Reproduce with `python -m research.map_integrity.trajectory_support --profile default=default.zip --profile fixed_calibration=fixed.zip --profile dynamic_initialization=dynamic.zip --profile combined=combined.zip --output common_support.json` using the four original artifacts. Executed locally against all four; no new tests claimed. Existing CI must pass before merge.
