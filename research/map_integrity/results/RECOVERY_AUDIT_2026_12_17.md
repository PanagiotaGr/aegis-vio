# Observed recovery opportunity audit — 2026-12-17

Executed on actual EuRoC replay CSVs from [run 50005305767](https://github.com/PanagiotaGr/aegis-vio/actions/runs/50005305767), revision 106c5f8b21f3e0081ca7494a18067980f296b7e3. No synthetic data, new motion, or counterfactual active recovery. Same fit V1_01, calibration V1_02, causal guarded score and evaluation MH_01/MH_04 as ONLINE_INTEGRITY_2026_12_17.md. All these recordings were previously examined. A bad episode is a continuous span >=0.5 s of future 1 s displacement-error labels >0.1 m; split at gaps >0.25 s. A recovery opportunity is an immediately following continuous good-label span >=0.5 s, with no gap >0.25 s. These labels are retrospective, not online knowledge or physical fault/recovery ground truth. Report blocked at onset, never blocked, reject-to-admit transitions during bad episodes, and opportunities where the policy never admits. Causal admission policies are unchanged except exploratory dwell sweep of 0, 0.1, 0.25, 0.5, 1 s. The existing risk threshold is 0.75. No policy selection from this evaluation.

| Backend / sequence | Bad episodes | Good opportunities | Guarded blocked at onset | Guarded premature reentries | Guarded missed good opportunities | Dwell 0.5 s blocked at onset | Dwell 0.5 s premature reentries | Dwell 0.5 s missed opportunities |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| pixel_fixed MH_01 | 20 | 16 | 17 | 9 | 3 | 20 | 0 | 13 |
| pixel_fixed MH_04 | 14 | 11 | 13 | 15 | 7 | 13 | 0 | 11 |
| pixel_adaptive MH_01 | 19 | 15 | 16 | 11 | 3 | 18 | 0 | 12 |
| pixel_adaptive MH_04 | 13 | 7 | 12 | 12 | 3 | 12 | 0 | 7 |

Existing risk <0.75 never blocks at onset in any of these 66 episodes counted across backend-recording pairs; 65/66 are never blocked during the episode. Guarded blocks 58/66 at onset, with 47 reject-to-admit transitions during bad episodes; 16/49 good opportunities are missed. Dwell 0.5 s blocks 63/66 at onset, with zero observed reject-to-admit transitions during bad episodes, but misses 43/49 good opportunities. These aggregated counts are descriptive, not independent samples (same recordings across backends). No reentry does not mean no accepted bad samples. A policy that never reopens trivially suppresses reentries.

At dwell 0.1 s, missed opportunities are 10/16, 10/11, 9/15, 6/7; premature reentries 1 in each of four comparisons. Dwell 1 s misses all 49 opportunities. Conditional median delay excludes never-admitted opportunities; report alongside misses. The full JSON includes every episode and opportunity plus input hashes. This is negative evidence for simply increasing dwell.

Reproduce: `python -m research.map_integrity.recovery_audit --root /path/to/recordings --output /tmp/recovery_audit.json`. Three local software tests passed (episode boundaries, reentry counting, missed opportunity and invalid time). This does not establish active recovery.

## Actual active recovery: next experiment, not yet validated
Use recorded streams to measure detection and availability, not to infer the effects of actions that were never taken. A real robot trial requires an independent localization reference, independently monitored collision avoidance, supervised safe test area and recorded action/pose/health telemetry. Predefine stop-only, stationary observation and safe information-seeking motion policies; compare randomized or matched scenario blocks with distinct real trials, document intervention counts and aborts. Evaluate time to independently verified sustained low drift, success/abort rates, clearance, and lost mission time. Do not execute automatically on existing robot, bypass safety paths or use ground truth in online decisions. Freeze design before collection. No real action dataset or physical robot access is established here.

## Additional real replay
[MH_05_difficult completed job](https://github.com/PanagiotaGr/aegis-vio/actions/runs/50009470839/job/154155124064), source revision 5a244c792aaa561cb0e9a2b0de6b3af7a00320a7, 2121 stereo pairs. Unaligned ATE fixed/adaptive chained 6.331175 / 6.336487 m, pixel fixed/adaptive 1.524623 / 1.649221 m. Mean position NEES 34312.514 / 24301.285 / 5.610 / 5.643. Initial reference pose/velocity, no later truth correction. The frozen selective benchmark has not completed; no predictor conclusion on MH_05 yet.
