# Completed frozen OpenVINS profile validation — 2026-12-17

Both jobs passed in [run 50021280108](https://github.com/PanagiotaGr/aegis-vio/actions/runs/50021280108), with the combined profile frozen in PR 56 before these outputs: fixed camera calibration and dynamic initialization, upstream revision 69488123ed9362dd44b6f28e7f4680abbff1442b and documented Jazzy header patch. Original artifacts downloaded and inspected: V1_03 17102206346, MH_02 17102208168. Same comparison convention as earlier, retrospective common-timestamp SE(3) alignment with no scale fit. AEGIS initializes with reference pose and velocity; OpenVINS independently initializes.

| Recording | Associated/reference rows | OpenVINS poses | OpenVINS aligned ATE m | AEGIS fixed | AEGIS adaptive | AEGIS pixel fixed | AEGIS pixel adaptive |
|---|---:|---:|---:|---:|---:|---:|---:|
| V1_03_difficult | 1985/1994 | 1985 | .054746264 | 89.286846 | 92.919107 | .228802 | .220654 |
| MH_02_easy | 2898/2899 | 2952 | .104923820 | 3.631271 | 3.633930 | .720125 | .730312 |

Maximum association offset 0.000000238419 s for both. OpenVINS translation increment RMSE .002564686 and .001476837 m. No observed divergence for this profile on either additional recording. These were previously examined by the wider AEGIS project but not used to select the OpenVINS profile. OpenVINS is a strong accuracy baseline on these two recordings, not a proof of universal superiority, independent risk-predictor performance, or physical safety. Preserve earlier default divergence and all ablations. No additional tuning after these results.
