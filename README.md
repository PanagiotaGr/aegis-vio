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

## Native ROS 2 / Gazebo demonstration

<!-- NATIVE_DEMO_START -->
**New video pending a successful native run.** The previous simulator experiment
recorded real stereo and IMU topics, motion and a zero command during a visual
dropout. Its overall CI job was cancelled during cleanup and the bag was not
finalized. The new demo workflow records an external Gazebo camera as well as both
onboard cameras and ROS telemetry; only a passing new run can publish video here.

[Native video workflow](https://github.com/PanagiotaGr/aegis-vio/actions/workflows/native-gazebo-demo.yml) ·
[Previous native simulator evidence](docs/evidence/GAZEBO_DEMO.md) ·
[Previous run artifact](https://github.com/PanagiotaGr/aegis-vio/actions/runs/49256059295/artifacts/16737847365)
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
demonstrating successful autonomy.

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
| Native Gazebo camera, IMU and command-guard experiment | Two successful live jobs with finalized MCAP recordings |
| Structureless stereo pixel update | Experimental implementation; further validation required |
| Covariance calibration and learned drift predictor | Implementation; held-out evaluation pending |
| [Comparative Gazebo / bag supervisor](https://github.com/PanagiotaGr/aegis-vio/pull/25) | Open research PR |
| [LiDAR / Nav2 planner-controller pilot](https://github.com/PanagiotaGr/aegis-vio/pull/26) | Open research PR; no successful Nav2 run yet |
| [Ground-constrained VIO and recorded-sensor replay](https://github.com/PanagiotaGr/aegis-vio/pull/27) | Open research PR; retrospective evidence |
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
