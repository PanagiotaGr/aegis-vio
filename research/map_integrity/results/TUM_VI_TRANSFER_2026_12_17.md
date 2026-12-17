# Completed frozen EuRoC → TUM-VI transfer — 2026-12-17

All three jobs in [run 50015884286](https://github.com/PanagiotaGr/aegis-vio/actions/runs/50015884286) passed: real room1 and room2 replays and frozen transfer analysis. Source replay revision 106c5f8b21f3e0081ca7494a18067980f296b7e3; target replay revision 89bee10f4eb4201b6a0fdd3dd9f3a8808036f567. Downloaded and inspected original [transfer JSON artifact 17097054987](https://github.com/PanagiotaGr/aegis-vio/actions/runs/50015884286/artifacts/17097054987), SHA-256 of tum_vi_transfer.json: 4a9440f44c7b0c944ef6de16a4ce766bd35909bb34f9e5fd7636b47cc2e8168d. Room replay artifacts: room1 17099335605, room2 17097897368. This is actual sensor data; no synthetic fallback. Original frozen protocol in ../TUM_VI_PROTOCOL.md. Source training on V1_01/V1_02 only; source CSV hashes verified by transfer workflow; no target fitting or threshold selection.

## Estimator replay

| Room | Stereo pairs | Reference-associated pairs | Fixed/adaptive updates (each) | Fixed unaligned ATE m | Adaptive unaligned ATE m |
|---|---:|---:|---:|---:|---:|
| room1 | 2721 | 2667 | 1360 | 1.378938 | 1.428264 |
| room2 | 2781 | 2488 | 1387 | 1.189339 | 1.207548 |

Reference-assisted initialization and local finite-difference initial velocity; no later reference corrections. Reference gaps mean not all frames are scored. This is not a leaderboard comparison.

## Frozen predictor: primary AURC and matched 80% retention

| Backend / room | Labeled windows | Current AURC | Ridge AURC | Elapsed-only AURC | Current retained event fraction at 80% | Ridge retained event fraction at 80% |
|---|---:|---:|---:|---:|---:|---:|
| fixed room1 | 2595 | .255901 | .250046 | .246865 | 45.09% | 44.27% |
| fixed room2 | 2276 | .289120 | .286775 | .288339 | 53.32% | 50.69% |
| adaptive room1 | 2595 | .223889 | .221109 | .210477 | 40.03% | 39.21% |
| adaptive room2 | 2276 | .276518 | .285901 | .273324 | 50.69% | 48.49% |

The full predictor improves primary AURC in three of four backend-recording pairs; the fourth worsens. Elapsed-only is better than ridge in three of four. Equal-room macro AURC fixed .272511 to .268411 (1.50% reduction); adaptive .250204 to .253505 (1.32% increase). These are two recordings, not four independent replicates. At matched 80% all four event rates decrease, but absolute event rates remain large. Do not select only the favorable 80% point as the primary result.

Nonoverlap AURC current/ridge/elapsed: fixed room1 .238386/.235191/.211215; fixed room2 .300662/.301195/.295570; adaptive room1 .222645/.196896/.181699; adaptive room2 .269394/.284890/.259538. Elapsed-only wins over ridge in all four nonoverlap comparisons. No systematic transfer benefit demonstrated.

## Source 80th-percentile thresholds (not retrospective matched retention)

| Backend / room | Current retention | Ridge retention | Current retained event fraction | Ridge retained event fraction |
|---|---:|---:|---:|---:|
| fixed room1 | 16.11% | 19.34% | 1.20% | 3.39% |
| fixed room2 | 18.28% | 18.94% | 5.77% | 6.26% |
| adaptive room1 | 13.49% | 16.80% | 0.57% | 1.83% |
| adaptive room2 | 16.04% | 18.37% | 3.29% | 6.94% |

Ridge increases retention slightly but admits more error events among retained windows in all four comparisons. Both policies fall far below the source 80% retention objective. This is an important failure of operating-point transfer, not calibrated safety coverage. The event label remains one-second displacement error >0.1 m. All-window and nonoverlap metrics are descriptive; no frame-level significance claim.

## Scientific decision

The original positive EuRoC ranking result does not generalize uniformly to TUM-VI, and the elapsed-only comparator remains strong. Preserve this negative evidence. Both room recordings have now been examined; any future tuned model must use a distinct evaluation split. Do not claim motion-independent fault diagnosis, certified integrity, physical recovery or external VIO superiority. Further work should focus on falsifiable improvements over simple time/motion controls and causal threshold transfer rather than optimizing these already examined recordings.
