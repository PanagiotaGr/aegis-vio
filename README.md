<div align="center">

# AEGIS-VIO

### Uncertainty-aware visual–inertial odometry for resilient robotic navigation

**State estimation · Estimator self-monitoring · Risk-conditioned autonomy**

[![Python](https://img.shields.io/badge/Python-3.9%2B-3776AB?logo=python&logoColor=white)](pyproject.toml)
[![Research CI](https://github.com/PanagiotaGr/aegis-vio/actions/workflows/research-ci.yml/badge.svg)](https://github.com/PanagiotaGr/aegis-vio/actions/workflows/research-ci.yml)
[![ROS 2](https://img.shields.io/badge/ROS%202-Jazzy-22314E?logo=ros)](docs/ROS2_GAZEBO.md)
[![Gazebo](https://img.shields.io/badge/Gazebo-Harmonic-F58220)](docs/ROS2_GAZEBO.md)
[![Scope](https://img.shields.io/badge/Scope-research%20prototype-orange)](#limitations-and-roadmap)

[Research](#research-motivation) · [Demo](#native-robotics-showcase) · [Results](#experimental-evidence) · [Method](#method-and-architecture) · [Quick start](#quick-start) · [Documentation](#documentation)

</div>

---

## Research motivation

**How should an autonomous robot respond when its own localization estimate becomes unreliable?**

Visual–inertial odometry (VIO) can degrade under visual occlusion, insufficient texture, sensor disturbances and model mismatch. A pose estimate alone is insufficient for robust autonomy: a robot must also assess estimation health and adapt its motion when confidence deteriorates.

AEGIS-VIO investigates this connection between probabilistic state estimation and navigation. It combines stereo vision, inertial propagation, adaptive measurement uncertainty, consistency diagnostics and a risk-conditioned command guard in Python and ROS 2.

This is a research prototype evaluated with synthetic experiments, recorded physical sensor data and native Gazebo simulation. Physical-robot navigation and certified safety are not established.

## Latest native Gazebo demonstration

<p align="center">
  <a href="assets/readme/native_gazebo_demo.mp4">
    <img src="assets/readme/native_gazebo_demo.gif" alt="Latest verified native Gazebo sensor demonstration" width="100%" />
  </a>
</p>

**[Watch the latest full MP4](assets/readme/native_gazebo_demo.mp4)** ·
[Poster](assets/readme/native_gazebo_poster.png) ·
[Machine-readable report](assets/readme/native_gazebo_demo.json)

The latest verified recording captures a native Gazebo sensor experiment with stereo cameras, IMU, ROS 2 telemetry and the command guard. It is an integration demonstration, not physical-robot validation or a formal safety guarantee.

| Recorded metric | Latest native run |
|---|---:|
| Duration | **13.0 s** |
| Exact stereo pairs | **131** |
| IMU messages | **1,310** |
| Accepted visual updates | **46** |
| Ground-truth displacement | **0.894 m** |
| Completion checks | **Passed** |

## Native autonomous navigation showcase

**ROS 2 Jazzy · Gazebo Harmonic · Nav2 · SLAM Toolbox · RViz2**

<!-- SLAM_MISSION_MEDIA_START -->
<p align="center">
  <a href="assets/readme/slam_dynamic_mission.mp4"><img src="assets/readme/slam_dynamic_mission.gif" alt="Actual Gazebo Harmonic and RViz2 autonomous SLAM navigation screen capture" width="100%" /></a>
</p>

**[Watch the full original MP4 (1600 × 900, 92.3 s)](assets/readme/slam_dynamic_mission.mp4)** · [Screenshot](assets/readme/slam_dynamic_mission_poster.png) · [Mission report](assets/readme/slam_dynamic_mission_report.json)

The looping preview is a 25-second excerpt of the same original desktop capture; no simulated animation or reconstructed trajectory is substituted.
<!-- SLAM_MISSION_MEDIA_END -->

The published video is a native simulation mission with structureless VIO as the odometry source, live LiDAR SLAM Toolbox mapping, Nav2 and an active VIO/LiDAR command guard. The dynamic mission passed its configured checks.

| Recorded metric | Dynamic desktop mission |
|---|---:|
| Final goal error | **0.1655 m** |
| Minimum sampled moving-obstacle clearance | **0.1086 m** |
| Accepted visual updates | 240 |
| Absolute XY trajectory RMSE (MCAP evaluation) | 0.3105 m |

A separate desktop mission with a controlled three-second stereo interruption also passed its mission, trajectory, recovery and recording checks. Both missions ran in enriched simulated environments. Automated recording checks do not imply independent visual review or continuous collision-free certification.

[Mission report](assets/readme/slam_dynamic_mission_report.json) · [Validation evidence](docs/evidence/NATIVE_SIMULATION_VALIDATION_2026_12_14.md) · [Original CI run](https://github.com/PanagiotaGr/aegis-vio/actions/runs/49313886012) · [Reproduction guide](docs/NATIVE_SLAM_DESKTOP.md)

[Dynamic mission recording + MCAP](https://github.com/PanagiotaGr/aegis-vio/actions/runs/49313886012/artifacts/16768240877) · [Recovery mission recording + MCAP](https://github.com/PanagiotaGr/aegis-vio/actions/runs/49313886012/artifacts/16768940777)

## Key contributions

- **Visual–inertial state estimation:** stereo ORB geometry and inertial propagation with a 15-dimensional error-state Kalman filter (ESKF).
- **Adaptive measurement uncertainty:** visual-quality-dependent covariance and estimation-consistency diagnostics.
- **Structureless stereo update:** experimental two-pose stochastic cloning and feature-nullspace projection of pixel residuals.
- **Risk-conditioned motion:** estimator-health monitoring, bounded motion commands and a LiDAR guard that rejects stale or invalid inputs.
- **Native robotics integration:** VIO odometry, live LiDAR mapping, Nav2 goal execution, MCAP recording and independent simulation-reference evaluation.
- **Reproducible research:** paired synthetic experiments, EuRoC development replays, native sensor stress protocols and preserved failed trials.

## Experimental evidence

Different experiments assess different questions. Synthetic estimation, recorded real-data replay and closed-loop simulation are not interchangeable.

| Experiment | Recorded result | Scope |
|---|---:|---|
| Paired synthetic ESKF, eight seeds | **27.52%** lower mean ATE RMSE | Identical synthetic position observations and IMU |
| EuRoC V1_02_medium, 1,571 pairs | **23.58%** lower ATE RMSE | Fixed vs adaptive chained development replay |
| Structureless EuRoC pilot, 600 pairs | **0.132 m** ATE RMSE | Selected development segment |
| Enriched native navigation | **6/6** headless missions passed | One selected validation matrix |
| Native desktop missions | **2/2** passed | Dynamic crossing and controlled stereo interruption |
| Earlier independent dynamic VIO repeats | **2/3** passed | One sustained-occlusion abort retained |

### 1. Paired synthetic state-estimation experiment

The fixed and adaptive ESKF variants received identical position observations and IMU samples across eight seeds (300 steps per seed).

| Mean metric | Fixed | Adaptive |
|---|---:|---:|
| Unaligned ATE RMSE (m) | 0.135141 | **0.097951** |
| Translation-increment RMSE (m) | 0.044722 | **0.029920** |
| Mean 3D position NEES | 16.268 | 3.167 |
| Mean NIS | 24.191 | 4.892 |

These are synthetic position-observation results, not camera-based validation. Scenario-provided quality and mean NEES/NIS do not establish real-data calibration.

[Experimental manifest](docs/evidence/PAIRED_ESKF_8_SEEDS.md) · [Machine-readable results](docs/evidence/paired_eskf_8_seeds_manifest.json)

### 2. EuRoC recorded stereo and inertial data

The V1_02_medium development replay uses 1,571 timestamp-associated stereo pairs after a 100-pair startup skip, with a 75.40 m ground-truth path. Initial pose and velocity use ground truth; no subsequent truth correction or fitted alignment is used.

| Metric | Fixed chained | Adaptive chained |
|---|---:|---:|
| Unaligned ATE RMSE (m) | 5.830 | **4.456** |
| Translation-increment RMSE (m) | 0.533 | **0.388** |
| Mean 3D position NEES | 2107.63 | 1320.96 |
| Accepted visual updates | 1,027 | 1,027 |

Adaptive ATE is 23.58% lower on this replay, but both estimates remain inaccurate and substantially overconfident. The shorter 600-pair chained comparison did not show an adaptive ATE improvement.

A separate structureless pixel-update pilot on that 600-pair development segment reported 0.132 m ATE versus 1.922 m for the chained adaptive baseline. This is not a held-out or full-sequence superiority result.

[Development replay](docs/evidence/EUROC_V102_REMAINING_SEQUENCE.md) · [Original replay artifact](https://github.com/PanagiotaGr/aegis-vio/actions/runs/49257216541/artifacts/16735034817) · [Real-data evidence](docs/evidence/REAL_DATA_RESULTS_2026_12_14.md)

<details>
<summary><strong>Full room-1 replay and uncertainty calibration findings</strong></summary>

| EuRoC sequence | Stereo pairs | Fixed ATE (m) | Adaptive ATE (m) |
|---|---:|---:|---:|
| V1_01_easy | 2,771 | 3.916 | 3.927 |
| V1_02_medium | 1,571 | 5.830 | 4.456 |
| V1_03_difficult | 1,994 | 100.976 | 107.128 |

Post-hoc covariance inflation required factors exceeding 4,000. The held-out difficult sequence reached 100% coverage at every evaluated scaled nominal level, indicating overconservative uncertainty rather than validated calibration. The learned one-second relative-drift predictor reached 94.75% recall but 100% false-positive rate (only 12 negatives).

These limitations motivate better observability, consistency analysis and independent cross-environment validation; the learned predictor is not suitable for deployment as a safety classifier.

[Full results](docs/evidence/REAL_DATA_RESULTS_2026_12_14.md) · [Calibration method](docs/COVARIANCE_CALIBRATION.md) · [Drift prediction](docs/REAL_DRIFT_PREDICTOR.md)

</details>

### 3. Native closed-loop navigation and repeatability

The selected enriched-scene validation matrix recorded six successful headless missions. MCAP-based evaluation associates estimated poses with an independent Gazebo reference.

| Scenario | Goal error (m) | Absolute XY RMSE (m) | Yaw RMSE (°) |
|---|---:|---:|---:|
| Baseline | 0.154 | 0.127 | 2.563 |
| Stereo dropout, 2 s | 0.154 | 0.080 | 1.351 |
| Stereo dropout, 3 s | 0.158 | 0.075 | 1.083 |
| Dynamic trial 1 | 0.122 | 0.364 | 18.000 |
| Dynamic trial 2 | 0.149 | 0.299 | 9.927 |
| Dynamic trial 3 | 0.145 | 0.183 | 4.290 |

[Native validation matrix](https://github.com/PanagiotaGr/aegis-vio/actions/runs/49313129552) · [Full evaluation and limitations](docs/evidence/NATIVE_SIMULATION_VALIDATION_2026_12_14.md)

Results are scene-dependent. Earlier VIO-only dynamic repeats passed two of three missions; the third aborted under persistent occlusion. Other sparse-world, independent dynamic and planned-clearance checks also failed. In a separate park/retreat comparison, one of three park and three of three retreat trials passed; retreat trials had no observed sustained visual loss, so they do not prove recovery from occlusion.

[All three earlier repeats](docs/evidence/VIO_DYNAMIC_REPEAT_2026_12_14.md) · [First VIO-localized SLAM evidence](docs/evidence/VIO_NAVIGATION_SUCCESS_2026_12_14.md)

<details>
<summary><strong>Wheel / AMCL baselines and additional native diagnostics</strong></summary>

Known-map Nav2 goal success was observed using wheel and AMCL/LiDAR localization with the VIO requirement disabled (goal errors 0.282 m and 0.175 m). A wheel-odometry live-SLAM dynamic run with the VIO gate off reported 0.1782 m goal error and 0.2221 m minimum sampled moving clearance. These are comparison experiments, not VIO-localized success.

Earlier chained and structureless native command-guard runs passed integration checks with finalized MCAP recordings, but localization errors were substantial (2.684 m and 6.056 m ATE on separate trajectories). A paired replay of the same captured sensor data found wheel odometry achieved 0.038 m ATE, outperforming all tested VIO backends on that trajectory.

[Known-map navigation](docs/evidence/NAV2_SUCCESS_2026_12_14.md) · [Completed native runs](docs/evidence/GAZEBO_COMPLETED_RUNS.md) · [Paired recorded-sensor replay](docs/evidence/GAZEBO_PAIRED_REPLAY.md)

</details>

## Method and architecture

The ESKF propagates position, velocity, attitude and inertial biases from IMU measurements. Stereo visual measurements correct the state through either a chained-position baseline or the experimental structureless pixel update.

```math
\delta x =
\begin{bmatrix}
\delta p & \delta v & \delta \theta & \delta b_a & \delta b_g
\end{bmatrix}^{\mathsf T}
\in \mathbb{R}^{15}
```

The structureless update augments the filter with a past pose clone and eliminates unknown landmark errors through a feature-Jacobian left-nullspace projection. This is a two-pose experimental measurement update, not a complete MSCKF, sliding-window optimizer or visual SLAM implementation.

```mermaid
flowchart TD
    C["Stereo camera"] --> V["ORB / stereo geometry"]
    I["IMU"] --> E["15D error-state filter"]
    V --> E
    V --> H["Visual quality and estimator health"]
    E --> H
    H --> R["Risk / consistency diagnostics"]
    E --> S["VIO odometry"]
    L["LiDAR"] --> M["SLAM Toolbox mapping"]
    S --> M
    M --> N["Nav2 planner / controller"]
    S --> N
    N --> G["Command guard"]
    L --> G
    R --> G
    G --> B["Robot / Gazebo"]
    B -. sensor feedback .-> C
    B -. sensor feedback .-> I
    B -. sensor feedback .-> L
```

*Conceptual overview of the VIO-localized native configuration; alternative experiments use wheel odometry or AMCL. The filter itself does not implement SLAM Toolbox or Nav2.*

| Component | Implementation / scientific notes |
|---|---|
| State estimation | [ESKF](aegis_vio/estimation/ekf.py) · [State](aegis_vio/core/state.py) |
| Visual front end | [Stereo VO](aegis_vio/frontend/stereo_vo.py) · [Visual quality](aegis_vio/frontend/quality.py) |
| Structureless VIO | [Implementation](aegis_vio/estimation/structureless_inertial.py) · [Derivation](docs/STRUCTURELESS_STEREO_VIO.md) |
| Risk monitoring | [Uncertainty metrics](aegis_vio/uncertainty/metrics.py) · [Health monitoring](aegis_vio/navigation/estimate_health.py) |
| Motion guard | [Risk policy](aegis_vio/navigation/risk.py) · [LiDAR guard](aegis_vio/navigation/scan_guard.py) |
| Robotics integration | [ROS 2 workspace](ros2_ws/) · [Gazebo guide](docs/ROS2_GAZEBO.md) |

The risk score is an experimental diagnostic, not a calibrated probability of collision or failure. The navigation guard is not a formal safety guarantee.

## Additional simulation recordings

<details>
<summary><strong>Gazebo GUI + live ROS 2 command guard</strong></summary>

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

</details>

<details>
<summary><strong>Native Gazebo sensor demonstration</strong></summary>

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

</details>

## Quick start

### Python research experiments

Python 3.9 or later.

```bash
git clone https://github.com/PanagiotaGr/aegis-vio.git
cd aegis-vio
python -m venv .venv
source .venv/bin/activate
python -m pip install -e '.[dev,research]'
pytest -q
python scripts/run_paired_eskf.py --seeds 7 11 23 37 53 71 89 101
```

### EuRoC stereo–inertial replay

```bash
python scripts/download_euroc_v102.py
python scripts/run_euroc_stereo_inertial.py \
  --sequence datasets/euroc/V1_02_medium --skip-pairs 100 \
  --max-pairs 600 --include-structureless \
  --output-dir results/euroc/pixel_pilot
```

This reproduces the selected development protocol, not the longer 1,571-pair result. See the [dataset protocol](docs/DATASET_PROTOCOL.md) and [full development replay evidence](docs/evidence/EUROC_V102_REMAINING_SEQUENCE.md).

### ROS 2 / Gazebo native simulation

Requires Ubuntu 24.04, ROS 2 Jazzy and Gazebo Harmonic. In a ROS-enabled terminal on a dedicated simulation host:

```bash
sudo apt install ros-jazzy-ros-gz ros-jazzy-cv-bridge \
  python3-opencv python3-numpy python3-yaml python3-colcon-common-extensions \
  libgl1-mesa-dri libegl1 libegl-mesa0 ffmpeg
bash scripts/run_native_demo.sh
```

The command-guard smoke experiment writes native sensor media, telemetry, source revision, report and simulator logs under `results/native_demo/`. Choose a new relative output directory for repeat runs. This command does not reproduce the Nav2 goal-navigation mission.

For native autonomous navigation and desktop recordings, follow the additional dependencies and commands in [the native mission guide](docs/NATIVE_SLAM_DESKTOP.md).

### Native sensor stress experiments

```bash
bash scripts/run_native_stress.sh nominal structureless
bash scripts/run_native_stress.sh mixed structureless
```

The [primary experiment manifest](experiments/experiments.yaml) selects native Gazebo and recorded EuRoC experiments. The seven sensor conditions and nine CI cases are documented in the [native stress suite](docs/NATIVE_STRESS_SUITE.md); do not infer passing results for pending cases.

## Repository structure

```text
aegis_vio/    State estimation, visual frontend, uncertainty and navigation
ros2_ws/      ROS 2 nodes, Gazebo integration and launch configuration
configs/      Experiment configuration
scripts/      Replay, benchmarks, analysis and native recording
experiments/  Primary and legacy experiment manifests
datasets/     Dataset acquisition / organization
tests/        Research-core and software validation
docs/         Scientific methods, protocols and evidence
assets/       Recorded demonstration media
plots/        Research visualization outputs
```

## Evaluation and reproducibility

Report absolute trajectory error (ATE), relative translation error, NEES/NIS, uncertainty calibration, mission outcome, sampled clearance, guard response and recovery. Keep reference frames, timestamp association, initial ground-truth usage, sensor conditions, revisions, configurations and failed outcomes explicit. Compare estimators on identical recorded inputs whenever possible; separate closed-loop trajectories are not paired estimator comparisons.

Original workflow artifacts are subject to GitHub retention. The repository retains selected machine-readable reports, manifests and documentation.

[Evaluation protocol](docs/evaluation_protocol.md) · [Evidence directory](docs/evidence/) · [Experiment manifest](experiments/experiments.yaml)

## Limitations and roadmap

| Area | Current scope / next milestone |
|---|---|
| VIO accuracy | Development pilots and native integration; drift and difficult-sequence failures remain |
| Uncertainty calibration | Large NEES and overconservative post-hoc calibration; independent environment evaluation needed |
| Failure prediction | High false-positive rate on held-out sequence; not suitable for deployment |
| Navigation | Selected enriched-scene successes; sparse scenes and persistent occlusion remain unresolved |
| Hardware safety | No physical-robot closed-loop validation or formal safety certification |

Next priorities include consistent long-track estimation, observability analysis, cross-environment calibration, matched disturbance experiments, repeatability under visual loss, and physical-robot evaluation only after independent validation.

**AEGIS-VIO is a research prototype, not a certified navigation or collision-avoidance system.**

## Documentation

| Topic | Resource |
|---|---|
| Research and theory | [Overview](docs/RESEARCH_OVERVIEW.md) · [Mathematical formulation](docs/MATHEMATICAL_FORMULATION.md) |
| Estimation | [Structureless stereo VIO](docs/STRUCTURELESS_STEREO_VIO.md) · [Known-map reprojection](docs/KNOWN_MAP_SIMULATION.md) |
| Reliability | [Failure onset](docs/FAILURE_ONSET_EVALUATION.md) · [Covariance calibration](docs/COVARIANCE_CALIBRATION.md) |
| Robotics | [ROS 2 / Gazebo](docs/ROS2_GAZEBO.md) · [Native desktop missions](docs/NATIVE_SLAM_DESKTOP.md) |
| Greek documentation | [Ελληνικό README](README_EL.md) · [Οδηγίες εγκατάστασης](docs/INSTALLATION_EL.md) |

[Previous README (historical snapshot)](https://github.com/PanagiotaGr/aegis-vio/blob/2170249336e1a5470e9add6c650e7b8b365558c3/README.md) preserves earlier detailed runtime notes; its status statements reflect that revision.

## Citation and author

**Panagiota Grosdouli** · [GitHub](https://github.com/PanagiotaGr)

Please cite the project using [CITATION.cff](CITATION.cff).

```bibtex
@software{grosdouli_aegis_vio_2026,
  author = {Grosdouli, Panagiota},
  title = {AEGIS-VIO: Uncertainty-Aware Visual-Inertial Odometry},
  year = {2026},
  url = {https://github.com/PanagiotaGr/aegis-vio}
}
```

License: [MIT](LICENSE). External datasets retain their own terms.

---

<div align="center">

**AEGIS-VIO — from estimating motion to monitoring the reliability of that estimate.**

</div>
