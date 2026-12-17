# Completed causal shadow policy — additional real EuRoC recordings

2026-12-17. [Successful workflow 50010678151](https://github.com/PanagiotaGr/aegis-vio/actions/runs/50010678151), [original JSON artifact 17095901487](https://github.com/PanagiotaGr/aegis-vio/actions/runs/50010678151/artifacts/17095901487). Metrics below transcribed from the downloaded JSON, not simulated. Replay source revision 5a244c792aaa561cb0e9a2b0de6b3af7a00320a7; shadow-policy workflow revision 799b9a840a6ac3bf2b74741f04eee1e35795f834. Separate V1_01 fit, V1_02 calibration; MH_02/MH_03/MH_05 evaluation. All policies computed causally on full recorded diagnostic streams, labels used only for evaluation. Event is future one-second displacement error >0.1 m. No motion commands or map updates.

Each policy cell gives retained labeled windows %, event rate among retained windows %, and longest rejected span (seconds). All event rate is the unfiltered prevalence.

| Backend / sequence | All event rate | Source risk80 | Source ridge80 | Guarded | Guarded + 0.5 s dwell |
|---|---:|---|---|---|---|
| fixed MH_02 | 35.57% | 26.81 / 4.15 / 104.45 | 89.34 / 28.27 / 2.65 | 42.55 / 3.84 / 24.30 | 32.41 / 3.54 / 30.50 |
| fixed MH_03 | 31.66% | 9.56 / 17.50 / 113.35 | 46.40 / 12.45 / 11.50 | 23.30 / 9.91 / 21.50 | 10.35 / 15.38 / 50.40 |
| fixed MH_05 | 58.50% | 19.28 / 0.74 / 85.15 | 44.22 / 29.06 / 8.80 | 18.75 / 1.78 / 32.45 | 14.42 / 1.65 / 59.80 |
| adaptive MH_02 | 39.32% | 29.25 / 5.34 / 101.25 | 90.48 / 33.09 / 2.15 | 42.31 / 4.68 / 28.60 | 31.12 / 4.46 / 30.60 |
| adaptive MH_03 | 33.65% | 13.06 / 18.90 / 108.65 | 46.87 / 14.70 / 11.50 | 22.30 / 12.14 / 21.60 | 10.00 / 13.94 / 50.40 |
| adaptive MH_05 | 60.64% | 20.04 / 2.38 / 84.45 | 45.36 / 32.42 / 8.80 | 18.71 / 3.05 / 32.45 | 14.33 / 1.66 / 59.80 |

The existing 0.75 risk threshold accepts every labeled bad window on these three recordings for both backends. Guarded policy reduces conditional event rate versus that baseline but retains only 18.71–42.55% of labeled windows. The 0.5 s dwell decreases retention further and increases conditional error in both MH_03 comparisons. Source ridge80 retains more with shorter abstention spans than source risk80, but conditional risk is not consistently lower. No policy consistently dominates on risk and availability. Longest rejected span is not physical stop duration. Do not select thresholds after inspecting these evaluation recordings and claim independent validation. No verified recovery or closed-loop benefit is established.

Full report includes input hashes, fit/calibration constants, accepted-bad and rejected-good fractions and transitions. Use original artifact for all metrics.
