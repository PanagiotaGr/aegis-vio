# Native dynamic navigation and controlled stereo recovery — recorded evidence

## Native dynamic repeatability

All three runs in [49308080764](https://github.com/PanagiotaGr/aegis-vio/actions/runs/49308080764) passed the existing dynamic mission checks, using VIO odometry, live LiDAR SLAM Toolbox mapping, Nav2 and active uncertainty/LiDAR guard. Goal errors were 0.134611, 0.154438 and 0.125202 m; minimum sampled moving-obstacle clearances were 0.123083, 0.110024 and 0.123841 m. Mean goal error is 0.138084 m. Earlier failed trials are retained, and this is not a general reliability estimate.

The three original MCAP ZIP artifacts were downloaded and their uncompressed MCAP/CDR odometry records independently decoded. Over the actual pilot observation interval, deduplicated /nav/odom timestamps were associated with simulator ground truth and wheel odometry via linear XY and wrapped-yaw interpolation (maximum bracket 100 ms; no fitted alignment). All 3000 unique nav timestamps had paired matches.

| Trial / artifact | Paired samples | Reference path m | Nav XY absolute RMSE m | Wheel displacement RMSE m | Nav yaw RMSE deg |
|---|---:|---:|---:|---:|---:|
| [1](https://github.com/PanagiotaGr/aegis-vio/actions/runs/49308080764/artifacts/16763057325) | 983 | 5.1062 | .433715 | .198374 | 14.9814 |
| [2](https://github.com/PanagiotaGr/aegis-vio/actions/runs/49308080764/artifacts/16761889225) | 1001 | 5.0624 | .191381 | .193616 | 5.9342 |
| [3](https://github.com/PanagiotaGr/aegis-vio/actions/runs/49308080764/artifacts/16760919006) | 1016 | 4.2055 | .163268 | .200955 | 3.3167 |

Nav XY displacement RMSE is .433715, .191381 and .163268 m respectively. Wheel comparison subtracts each initial position; axes are assumed coincident. The wheel trajectory is recorded but not used in VIO navigation. /nav/odom is the VIO odom-frame estimate, not the SLAM-corrected map pose. Goal error and odometry error are different measures. Results do not establish that VIO outperforms wheel odometry generally.

For reproducibility, extract the original artifact, source ROS Jazzy and run from the repository root:

```bash
PYTHONPATH="$PWD:${PYTHONPATH:-}" python3 scripts/evaluate_nav_trajectory.py PATH_TO_EXTRACTED_RUN
```

The added native ROS reader implements equivalent metrics using the existing odometry comparison module; the three above were independently calculated from original MCAP bytes, not yet rerun with the added ROS script.

## Controlled stereo interruption

[Workflow 49308081374](https://github.com/PanagiotaGr/aegis-vio/actions/runs/49308081374) produced one full recovery pass and one mission pass with evidence-check failure:

| Configured dropout | Observed duration | Goal error m | New update after observed end | Resumed command after observed end | Post-dropout displacement m | Evidence pass |
|---|---:|---:|---:|---:|---:|---|
| 3 s | 2.98 s | .171006 | .140 s | .178 s | 1.105151 | yes |
| 2 s | 2.026 s | .150297 | .000 s | .042 s | 1.126159 | no |

Original [3 s MCAP](https://github.com/PanagiotaGr/aegis-vio/actions/runs/49308081374/artifacts/16762263452), [2 s MCAP](https://github.com/PanagiotaGr/aegis-vio/actions/runs/49308081374/artifacts/16760774571). The 3 s trial met all eight original independent recovery checks. In the 2 s trial seven checks passed, but the high-risk check failed: original MCAP shows risk 1 and dropout true at 14.750 s; risk .100044 arrives at 14.824 s, followed by dropout false and visual count 60 at 14.826 s. There is exactly one sub-.75 risk sample in the evaluated high-risk interior, 2 ms before the separate dropout flag. The independent command check passed with 26 stopped samples. This is consistent with the separate topics' arrival ordering during the restoration tick, not proof of unsafe motion. Retain the original failed evidence result.

New atomic /aegis/visual_health diagnostic combines the same process tick's risk, dropout flag, accepted update count, source clock and estimator state stamp. The actual guard still consumes the original /aegis/risk topic. Evaluation associates the combined diagnostic with the recorded clock rather than independently matching three unheadered messages at the boundary. All original mission/stop thresholds are unchanged. New atomic-diagnostic native runs are pending; the old result is not retroactively relabeled. Controlled stereo suppression is a software fault test, not physical occlusion or physical robot validation.
