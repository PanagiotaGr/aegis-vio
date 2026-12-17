# Causal shadow-policy evaluation — 2026-12-17

Executed locally against the original real EuRoC CSV artifacts from [run 50005305767](https://github.com/PanagiotaGr/aegis-vio/actions/runs/50005305767). Source revision 106c5f8b21f3e0081ca7494a18067980f296b7e3. This is a new exploratory policy, not the previously frozen two-recording ranking model. Fit on V1_01 only, calibrate on V1_02 only. Evaluate MH_01/MH_04. The empirical 95th residual quantile in log error space is not a guaranteed bound or conformal coverage under dependent observations and domain shift. Event threshold >0.1 m over next second. All causal features are computed on the complete stream before selecting reference-labeled windows; no evaluation reference is used for admission. This is offline shadow mode, no navigation or mapping actions.

Seven comparators: accept all, existing risk <0.75, source risk80, source ridge80, descriptive residual margin, residual margin + existing risk/staleness guard, and guarded hysteresis (0.5 s continuous eligibility, reset at gaps >0.25 s). Thresholds fixed before inspecting this policy's outputs, but the recordings are already examined. Guard values are exploratory engineering defaults, not safety requirements.

| Backend / sequence | All event rate | Guarded retention | Guarded accepted event rate | Hysteresis retention | Hysteresis accepted event rate | Longest rejected span with hysteresis |
|---|---:|---:|---:|---:|---:|---:|
| pixel_fixed MH_01 | 25.84% | 36.30% | 2.19% | 25.21% | 0.00% | 29.25 s |
| pixel_fixed MH_04 | 44.72% | 20.91% | 13.66% | 16.27% | 7.95% | 76.25 s |
| pixel_adaptive MH_01 | 25.78% | 36.78% | 2.63% | 25.33% | 0.67% | 29.25 s |
| pixel_adaptive MH_04 | 51.19% | 20.91% | 13.92% | 15.73% | 8.90% | 76.20 s |

Longest rejected span is the time between first and last consecutively rejected sample, not a physical robot stop duration. Event rate is conditional on retained labeled windows; zero observed events is not zero risk. The policy is too conservative for a deployment claim. Need coverage and prolonged abstention metrics, stronger causal recovery, external recordings, and closed-loop experiments before motion control. No live ROS nodes changed. Do not select thresholds on these evaluation recordings and claim independent validation.

Reproduce: `python -m research.map_integrity.online_integrity --root /path/to/recordings --output /tmp/online_integrity.json`. Full report includes accepted bad fraction, rejected good fraction, full-stream retention, transitions, source revision and input hashes. New workflow reuses actual artifacts from frozen selective evaluation run 50009470839; no rerunning or synthetic fallback. Additional evaluation MH_02/MH_03/MH_05 uses the fixed policy above without tuning. Results pending. They are additional recordings, not a new independent physical environment.
