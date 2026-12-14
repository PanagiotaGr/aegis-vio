# AEGIS-VIO

**Uncertainty-aware visual–inertial odometry for resilient robotic navigation.**

[![Python](https://img.shields.io/badge/Python-3.9%2B-3776AB)](pyproject.toml)
[![ROS 2](https://img.shields.io/badge/ROS%202-Jazzy-22314E)](docs/ROS2_GAZEBO.md)
[![Gazebo](https://img.shields.io/badge/Gazebo-Harmonic-F58220)](docs/ROS2_GAZEBO.md)
[![CI](https://github.com/PanagiotaGr/aegis-vio/actions/workflows/ci.yml/badge.svg)](https://github.com/PanagiotaGr/aegis-vio/actions/workflows/ci.yml)
[![License](https://img.shields.io/badge/License-MIT-green)](LICENSE)

AEGIS-VIO studies how a robot can monitor the reliability of its pose estimate
and adapt motion commands when visual–inertial estimation degrades. It combines
stereo vision, inertial state estimation, consistency diagnostics and a
risk-conditioned motion guard. This is an experimental research system, not a
production or safety-certified navigation stack.

## Live autonomous SLAM simulation — Gazebo Harmonic + RViz2

<!-- SLAM_MISSION_MEDIA_START -->
<p align="center">
  <a href="assets/readme/slam_dynamic_mission.mp4"><img src="assets/readme/slam_dynamic_mission.gif" alt="Actual Gazebo Harmonic and RViz2 autonomous SLAM navigation screen capture" width="100%" /></a>
</p>

**[Watch the full original MP4 (1600 × 900, 92.3 s)](assets/readme/slam_dynamic_mission.mp4)** · [Screenshot](assets/readme/slam_dynamic_mission_poster.png) · [Mission report](assets/readme/slam_dynamic_mission_report.json)

The looping preview is a 25-second excerpt of the same original desktop capture; no simulated animation or reconstructed trajectory is substituted.
<!-- SLAM_MISSION_MEDIA_END -->

Two actual desktop missions (dynamic crossing obstacle and controlled 3 s stereo interruption) passed navigation, native MCAP trajectory and GUI/video checks in [workflow 49313886012](https://github.com/PanagiotaGr/aegis-vio/actions/runs/49313886012). The video is captured during the same autonomous mission, not a separately driven demo.

- [Dynamic mission MP4, MCAP and reports (ZIP)](https://github.com/PanagiotaGr/aegis-vio/actions/runs/49313886012/artifacts/16768240877)
- [Recovery mission MP4, MCAP and reports (ZIP)](https://github.com/PanagiotaGr/aegis-vio/actions/runs/49313886012/artifacts/16768940777)
- [Reproduction instructions](docs/NATIVE_SLAM_DESKTOP.md)
- [Complete benchmark evidence and limitations](docs/evidence/NATIVE_SIMULATION_VALIDATION_2026_12_14.md)

Six headless navigation trials and a separate GUI demonstration also passed in [workflow 49313129552](https://github.com/PanagiotaGr/aegis-vio/actions/runs/49313129552). These are selected enriched simulation trials, not proof of universal reliability or physical robot safety. Sparse visual worlds and some independent repeat runs failed; those results remain in the record.

## Primary experimental protocol: native physics and recorded data

The primary [experiment manifest](experiments/experiments.yaml) now selects native ROS 2/Gazebo runs and recorded EuRoC datasets, not heuristic numerical traces. See [native sensor stress suite](docs/NATIVE_STRESS_SUITE.md) for seven sensor conditions and nine CI cases.

```bash
bash scripts/run_native_stress.sh nominal structureless
bash scripts/run_native_stress.sh mixed structureless
```

Verified live SLAM with a moving collidable obstacle achieved goal error 0.1782 m and minimum sampled moving-obstacle clearance 0.2221 m using wheel odometry and the independent LiDAR guard (VIO gate off). [Native job](https://github.com/PanagiotaGr/aegis-vio/actions/runs/49293182930/job/151665644406). This is not a physical robot or successful VIO-gated navigation. The new stress suite is experimental until its own logs complete. Historical synthetic code and data remain labeled separately for regression and reproducibility.

## Gazebo Sim GUI + live ROS 2

<!-- GUI_DEMO_START -->
<p align="center">
  <a href="assets/readme/gazebo_gui.mp4"><img src="assets/readme/gazebo_gui.gif" alt="Actual Gazebo Sim GUI and live ROS 2 terminal" width="100%" /></a>
</p>

**[Watch the full Gazebo desktop recording (1600 × 900)](assets/readme/gazebo_gui.mp4)** ·
[Run report](assets/readme/gazebo_gui_report.json) ·
[X11 window inventory](assets/readme/gui_windows.txt).

Actual screen capture of Gazebo Sim and ROS 2 Jazzy CLI, using a virtual X11
display in CI. The robot is driven by the live estimator-health command guard.
This is not a successful Nav2 goal-navigation demonstration.
<!-- GUI_DEMO_END -->

## Native ROS 2 / Gazebo sensor demonstration

<!-- NATIVE_DEMO_START -->
<p align="center">
  <a href="assets/readme/native_gazebo_demo.mp4">
    <img src="assets/readme/native_gazebo_demo.gif" alt="Native Gazebo robot, onboard stereo cameras and live ROS 2 telemetry" width="100%" />
  </a>
</p>

**[Watch the full 720p MP4](assets/readme/native_gazebo_demo.mp4)** ·
[Verified run report](assets/readme/native_gazebo_demo.json).

Recorded from a new native Gazebo physics run. External and onboard camera images
are rendered by Gazebo; telemetry comes from ROS 2 messages. This is a
command-guard smoke experiment, not validated Nav2 navigation or physical robot safety.
<!-- NATIVE_DEMO_END -->

## System architecture

```mermaid
flowchart LR
    C["Stereo camera"] --> V["ORB / stereo geometry"]
    I["IMU"] --> E["15D error-state filter"]
    V --> E
    V --> H["Visual health"]
    E --> H
    H --> R["Risk / consistency"]
    R --> G["Command guard"]
    N["Requested velocity"] --> G
    G --> M["Robot / Gazebo"]
    M -. sensor feedback .-> C
    M -. sensor feedback .-> I
```

The baseline fuses chained stereo VO positions with IMU propagation.
An experimental structureless pixel-residual update uses a stochastic pose
clone and feature nullspace elimination. Neither is yet a validated full
MSCKF or SLAM system. Ground truth is reserved for initialization where
specified and for offline evaluation, not ongoing estimator correction.

## First VIO-only dynamic obstacle navigation

Native repeatability [workflow 49300610823](https://github.com/PanagiotaGr/aegis-vio/actions/runs/49300610823) achieved two successful missions out of three with structureless VIO odometry, live SLAM Toolbox, Nav2 and the active uncertainty/LiDAR guard. Goal errors were 0.1365 m and 0.1554 m, and sampled moving clearances 0.1920 m and 0.1065 m. The third mission aborted after sustained stereo occlusion; it is retained in the results. [All three original artifacts and occlusion analysis](docs/evidence/VIO_DYNAMIC_REPEAT_2026_12_14.md). The new park/retreat comparison is pending native verification. These are controlled Gazebo trials, not physical robot validation.

## First VIO-localized live SLAM navigation

On 14 December 2026, the enriched native Gazebo environment achieved Nav2 goal success using structureless VIO odometry, live LiDAR SLAM Toolbox mapping and the active VIO uncertainty guard: **0.1462 m final goal error**, **0.3450 m minimum sampled static clearance**, 142 visual updates. A separate dynamic obstacle trial with wheel odometry and the active VIO guard achieved 0.1686 m goal error and 0.1147 m sampled moving clearance. The VIO-only dynamic trial failed during startup due to an estimator IMU continuity error; no unsafe motion was observed. [All seven outcomes, original logs and artifacts](docs/evidence/VIO_NAVIGATION_SUCCESS_2026_12_14.md). These are single native simulation trials in a controlled enriched scene, not physical-robot safety certification.

## Verified Nav2 goal navigation

Native Gazebo Harmonic and ROS 2 Jazzy Nav2 NavigateToPose succeeded on 14 December 2026 with wheel odometry and with AMCL/LiDAR localization. Final independent ground-truth goal error was 0.282 m and 0.175 m respectively; the actual Gazebo/RViz desktop run achieved 0.161 m. All three used `require_vio=false`. These are known-map simulation experiments, not VIO-localized navigation or physical robot validation. [Verified logs, reports and desktop recording](docs/evidence/NAV2_SUCCESS_2026_12_14.md).

## Verified experiments

| Experiment | Measured result | Evidence |
|---|---|---|
| Paired synthetic ESKF, 8 seeds | ATE 0.135 m fixed / 0.098 m adaptive | [Manifest](docs/evidence/PAIRED_ESKF_8_SEEDS.md) |
| EuRoC V1_02_medium, 1,571 pairs | ATE 5.830 m fixed / 4.456 m adaptive | [Real replay](https://github.com/PanagiotaGr/aegis-vio/actions/runs/49257216541/artifacts/16735034817) |
| Native Gazebo command-guard smoke | Both chained and structureless live jobs passed; finalized MCAP recordings | [Native run](https://github.com/PanagiotaGr/aegis-vio/actions/runs/49264954840) |

### EuRoC development benchmark

The V1_02_medium replay skips 100 startup pairs and uses 1,571 remaining
timestamp-associated stereo pairs with a 75.40 m ground-truth path.
The initial pose and velocity use ground truth; no subsequent truth correction
or fitted alignment is used.

| Metric | Fixed | Adaptive |
|---|---:|---:|
| Unaligned ATE RMSE | 5.830 m | 4.456 m |
| Translation-increment RMSE | 0.533 m | 0.388 m |
| Mean 3D position NEES | 2107.63 | 1320.96 |
| Accepted visual updates | 1,027 | 1,027 |

Adaptive ATE is 23.6% lower on this development replay, but both methods
remain inaccurate and substantially overconfident. The shorter 600-pair
subset did not show an adaptive ATE improvement. This is not a held-out
superiority result.

### Additional real-data results

A 600-pair V1_02_medium pilot achieved **0.132 m ATE** with the adaptive
structureless pixel update, compared with 1.922 m for the chained adaptive
baseline. This is a fixed development segment, not a held-out result.
All three full room-1 chained replays completed. Post-hoc covariance
inflation required factors over 4,000 and was overly conservative on
the held-out sequence (100% coverage at every evaluated nominal level).
The learned 1-second relative-drift predictor reached 94.75% recall
but 100% false-positive rate on the held-out sequence (only 12 negatives).
These findings do not establish reliable failure prediction or calibrated
probabilities. See [verified reports](docs/evidence/REAL_DATA_RESULTS_2026_12_14.md).

### Native simulator evidence

In the previously recorded Gazebo experiment, the robot moved 0.910 m.
A zero command was observed 0.360 s after the first observed active visual
dropout. Unaligned localization ATE was 3.576 m. The smoke checks passed;
the overall workflow did not. The original MCAP was incomplete.

A subsequent native experiment completed successfully for both backends, with finalized 56.9 MiB MCAP bags. Chained VIO ATE was 2.684 m and structureless VIO ATE was 6.056 m on separate closed-loop trajectories; wheel displacement RMSE was 0.038 m and 0.028 m respectively. Both guards issued zero commands during observed visual dropout. These results validate integration, not accurate localization or collision safety. See [verified comparison](docs/evidence/GAZEBO_COMPLETED_RUNS.md).

The [paired recorded-sensor benchmark](https://github.com/PanagiotaGr/aegis-vio/pull/27)
compares five estimators on the same captured data. Wheel odometry achieved
0.038 m ATE, outperforming all tested VIO backends on that trajectory.
These retrospective results identify a localization problem rather than
demonstrating successful autonomy. A subsequent three-backend matrix also
passed all smoke checks, including the ground-constrained estimator; ATE
remains poor and varies across separate closed-loop trajectories.

## Quick start

### Python experiments

```bash
git clone https://github.com/PanagiotaGr/aegis-vio.git
cd aegis-vio
python -m venv .venv
source .venv/bin/activate
pip install -e '.[dev]'
pytest -q
python scripts/run_paired_eskf.py --seeds 7 11 23 37 53 71 89 101
```

### Real ROS 2 / Gazebo video

Requires Ubuntu 24.04, ROS 2 Jazzy and Gazebo Harmonic. In a ROS-enabled
terminal install the dependencies and run the actual simulator:

```bash
sudo apt install ros-jazzy-ros-gz ros-jazzy-cv-bridge \
  python3-opencv python3-numpy python3-yaml python3-colcon-common-extensions \
  libgl1-mesa-dri libegl1 libegl-mesa0 ffmpeg
bash scripts/run_native_demo.sh
```

Output: `results/native_demo/` (native camera MP4/GIF if checks pass,
telemetry CSVs, source revision, report and simulator logs).
The output directory must be new; pass a different relative directory for
a repeat run. The demo uses a real external Gazebo-rendered camera, not an
artist's animation. It checks sensor traffic, visual updates, movement and
the dropout command response before generating publishable media.

See [native simulator instructions](docs/ROS2_GAZEBO.md) and
[video recording protocol](docs/NATIVE_DEMO.md).

### Real EuRoC replay

```bash
pip install remotezip
python scripts/download_euroc_v102.py
python scripts/run_euroc_stereo_inertial.py \
  --sequence datasets/euroc/V1_02_medium --skip-pairs 100 \
  --max-pairs 600 --output-dir results/euroc/v102
```

See the [dataset protocol](docs/DATASET_PROTOCOL.md).

## Research status

| Component | Status |
|---|---|
| Error-state EKF, adaptive covariance, synthetic experiments | Implemented; prior verified tests |
| Real stereo / IMU EuRoC development replay | Verified |
| Native Gazebo camera, IMU and command-guard experiment | Two- and three-backend live matrices passed; native 720p demo published |
| Structureless stereo pixel update | Real EuRoC segment pilot passed; live Gazebo accuracy poor |
| Covariance calibration and learned drift predictor | Same-room sequence-disjoint audit completed; held-out false-positive rate 100% |
| [Comparative Gazebo / bag supervisor](https://github.com/PanagiotaGr/aegis-vio/pull/25) | Merged; live integration checks passed |
| [LiDAR / Nav2 planner-controller pilot](https://github.com/PanagiotaGr/aegis-vio/pull/26) | Native NavigateToPose succeeded with wheel/AMCL localization; VIO gate not yet verified |
| [Ground-constrained VIO and recorded-sensor replay](https://github.com/PanagiotaGr/aegis-vio/pull/27) | Merged; live integration passed, accuracy not validated |
| TUM-VI, physical robot and safety certification | Not demonstrated |

## Documentation

- [Mathematical formulation](docs/MATHEMATICAL_FORMULATION.md)
- [Known-map reprojection simulation](docs/KNOWN_MAP_SIMULATION.md)
- [EuRoC development evidence](docs/evidence/EUROC_V102_REMAINING_SEQUENCE.md)
- [Failure-onset evaluation](docs/FAILURE_ONSET_EVALUATION.md)
- [Covariance calibration](docs/COVARIANCE_CALIBRATION.md)
- [Structureless stereo VIO](docs/STRUCTURELESS_STEREO_VIO.md)
- [Future drift predictor](docs/REAL_DRIFT_PREDICTOR.md)
- [Previous Gazebo demo provenance](docs/evidence/GAZEBO_DEMO.md)

## Repository structure

```text
aegis_vio/    estimation, visual frontend, uncertainty, evaluation
ros2_ws/      ROS 2 nodes, Gazebo world, bridge and launch
scripts/      real and synthetic replay, analysis, native video capture
tests/        unit and research-core validation
docs/         methods, protocols and verified evidence
assets/       documentation media
```

## Citation

```bibtex
@software{grosdouli_aegis_vio_2026,
  author = {Grosdouli, Panagiota},
  title = {AEGIS-VIO: Uncertainty-Aware Visual-Inertial Odometry
           for Self-Monitoring and Risk-Aware Robotic Navigation},
  year = {2026},
  url = {https://github.com/PanagiotaGr/aegis-vio}
}
```

MIT License. See [LICENSE](LICENSE).
