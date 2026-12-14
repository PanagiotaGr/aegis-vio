# Native Gazebo Harmonic + ROS 2 Jazzy SLAM desktop missions

This is a recording of the same autonomous mission that generates its MCAP, not a separate manually commanded demonstration. Gazebo server and GUI, RViz2, live SLAM Toolbox mapping, Nav2 and guarded structureless stereo-inertial odometry share the same simulation. Ground truth and wheel odometry remain offline references only; no fallback is introduced.

Two independent scenarios use the existing enriched worlds: a three-second controlled stereo estimator interruption and a dynamic crossing obstacle. Mission, MCAP trajectory, recovery (when applicable), GUI-window presence, and video results remain separate. Existing safety thresholds are unchanged. Display rendering adds compute load; compare with the headless results separately.

On Ubuntu 24.04 with the workflow dependencies installed, from the repository root:

```bash
xvfb-run -a -s '-screen 0 1600x900x24 +extension GLX +render -noreset' bash scripts/run_slam_desktop_mission.sh recovery
xvfb-run -a -s '-screen 0 1600x900x24 +extension GLX +render -noreset' bash scripts/run_slam_desktop_mission.sh dynamic
```

The runner refuses to overwrite an earlier run directory. Archive results before repeating. The MP4, window evidence, status, and mission logs are under results/desktop-SCENARIO. The associated original MCAP, ground truth CSV, mission report and trajectory report are under results/slam or results/dynamic. All are uploaded even on failure. Native execution and video quality remain pending until the workflow finishes. No physical hardware validation is implied.
