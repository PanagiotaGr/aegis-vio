# Native Nav2 / Gazebo LiDAR pilot

This separate research experiment uses Jazzy Nav2 Planner Server (Navfn A*)
and Controller Server (DWB initially, now Regulated Pure Pursuit), managed by the actual Nav2 lifecycle manager,
with ComputePathToPose and FollowPath actions. The physical Gazebo world
contains a collidable obstacle at (1.1,0) of size 0.36 x 0.70 m and a 360-degree
GPU LiDAR. Rolling obstacle and inflation costmaps use actual simulated scan
data. The goal is (2.2,0) in the initial wheel-odometry frame. No global
map, AMCL, SLAM, or NavigateToPose behavior-tree/recovery claim is made.

Wheel odometry is the localization baseline because previous VIO ATE was
unacceptably high. The wheel relay publishes planar odom->base_link and a
fixed base_scan transform; ground truth is subscribed only by the evaluator.
The controller publishes requested velocity, and the separate guard is the
only publisher of the bridged /cmd_vel. It checks stale scans and commands,
forward corridor clearance, radial proximity and optionally VIO risk.
This is a low-speed simulation-only heuristic, not certified safety.

```bash
sudo apt install ros-jazzy-navigation2 ros-jazzy-ros-gz ros-jazzy-cv-bridge ros-jazzy-tf2-ros python3-opencv python3-numpy python3-colcon-common-extensions
bash scripts/run_nav2_pilot.sh false
```

The CI baseline uses explicit require_vio=false to isolate Nav2/laser
integration; the guard still enforces scan and command freshness and proximity.
The default launch and shell mode require_vio=true keeps the VIO health gate:
`bash scripts/run_nav2_pilot.sh true`. A failure to reach the goal under
that gate is reported as a failure, not silently bypassed. The two conditions
are separate closed-loop experiments.

Acceptance requires actual action success, observed obstacle scan, command
traffic, final independent GT position within 0.30 m of goal, nonnegative
sampled clearance of a 0.25 m circular footprint from the obstacle, and
nonnegative sampled planner-path clearance. This sampled geometric check
does not measure contact events or continuous swept-volume clearance; other
visual-only scenery is not a collision benchmark. No runtime success is
claimed until a completed report is verified.

## Actual failed native attempt

Run [49263542078, attempt 3](https://github.com/PanagiotaGr/aegis-vio/actions/runs/49263542078) observed 265 LiDAR scans and detected the obstacle. Navfn returned a path intersecting the benchmark box; the controller aborted with failed progress, and the final ground-truth goal error was 1.653 m. The guard prevented sampled footprint overlap (minimum sampled clearance 0.118 m). No goal success or continuous collision-free proof is claimed. Explicit per-source scan height bounds 0–2 m were added to both costmaps because the default source maximum height can exclude elevated returns (see [Nav2 obstacle layer documentation](https://docs.nav2.org/rolling/configuration_and_development/configuration_guide/core_servers/costmap_2d/costmap_plugins/obstacle/)). This is a hypothesis pending a fresh native run. Original acceptance criteria unchanged.

## Second native attempt and controller change

[Run 49271189108](https://github.com/PanagiotaGr/aegis-vio/actions/runs/49271189108) confirmed that explicit LiDAR height bounds fixed the obstacle-intersecting plan. The path contained 117 poses and sampled clearance was +0.0654 m; actual minimum sampled clearance was +0.4522 m. The controller still aborted for lack of progress, ending 1.9901 m from goal. The recorded applied linear command was zero for most samples, while small angular commands persisted. To test a path-following alternative, the active controller is now the official [Jazzy Regulated Pure Pursuit plugin](https://docs.nav2.org/jazzy/configuration_and_development/configuration_guide/controller_plugins/configuring_regulated_pp/) with rotate-to-heading and collision detection enabled. This is a new controller hypothesis, not a proven fix. Guard thresholds and acceptance criteria remain unchanged. The guard now publishes actual requested/applied velocity, scan clearances and freshness for offline diagnosis; the pilot stores these in guard_diagnostics.csv.

## Full-stack runs and physical maneuver diagnosis

Run 49274179051 tested the actual NavigateToPose action using the new physical mapped lab, map_server, Navfn, RPP, behavior_server and bt_navigator with AMCL enabled and disabled. Both produced obstacle-aware paths, but aborted. Actual guard CSVs showed zero positive requested linear commands in both trials: 1,218 nonzero angular commands in the wheel trial and 472 in AMCL, applied by the guard. The robot's final displacement remained around 0.06 m. This indicates a turning/localization/planner interaction rather than the forward safety gate. The rigid rear caster is now a passive sphere on a ball joint, following the official Gazebo Harmonic building-robot example; the base mass center is shifted aft to maintain three-point contact. These changes are physical-model hypotheses. Fixed-duration positive and negative turn preflight captures independent GT and wheel yaw, requiring both to rotate in the commanded direction before NavigateToPose. No thresholds for obstacle clearance or goal accuracy were relaxed.


The first desktop trial 49274709623 recorded native Gazebo and RViz but timed out during late-subscriber readiness. The captured image showed a spurious front obstacle line. The next desktop trial incorporates the passive ball caster and physical yaw preflight, and requests transient-local QoS for AMCL and costmap snapshots so late subscribers receive retained state. Full costmaps are published regularly. No goal result is claimed until the new report passes.