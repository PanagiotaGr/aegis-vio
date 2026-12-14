# Completed native ROS 2 / Gazebo integration runs

[Workflow run 49264954840, attempt 3](https://github.com/PanagiotaGr/aegis-vio/actions/runs/49264954840) completed successfully for both chained and structureless backends. Source revision `e7c5464c2e503bcb5ea57c3bb216c1dd71a434fa`.

| Backend | ATE RMSE (m) | Wheel displacement RMSE (m) | GT displacement (m) | Visual updates | MCAP |
|---|---:|---:|---:|---:|---|
| chained | 2.684 | 0.038 | 0.928 | 47 | [Artifact](https://github.com/PanagiotaGr/aegis-vio/actions/runs/49264954840/artifacts/16740679947) |
| structureless | 6.056 | 0.028 | 0.767 | 21 | [Artifact](https://github.com/PanagiotaGr/aegis-vio/actions/runs/49264954840/artifacts/16742835983) |

Both jobs passed the guard, duration, and real sensor traffic checks. The supervisor verified metadata, MCAP framing and ros2 bag info; both bags were 56.9 MiB. ROS nodes emitted shutdown warnings, but recordings finalized and jobs succeeded. These are separate closed-loop runs, not a paired fixed-input comparison. Wheel odometry substantially outperformed VIO. A zero command during dropout is not measured physical stopping distance or certified collision safety. Full report fields and bag info are in [JSON](gazebo_completed_runs.json).
