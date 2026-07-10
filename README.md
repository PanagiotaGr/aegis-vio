<div align="center">

# AEGIS-VIO

### Uncertainty-Aware Visual-Inertial Odometry for Self-Monitoring and Risk-Aware Robotic Navigation

[![CI](https://github.com/PanagiotaGr/aegis-vio/actions/workflows/ci.yml/badge.svg)](https://github.com/PanagiotaGr/aegis-vio/actions/workflows/ci.yml)
[![Python](https://img.shields.io/badge/python-3.9%2B-blue.svg)](https://www.python.org/)
[![Research](https://img.shields.io/badge/research-PhD%20robotics-purple.svg)](#phd-research-positioning)
[![Status](https://img.shields.io/badge/status-research%20prototype-orange.svg)](#implementation-status)
[![License: MIT](https://img.shields.io/badge/license-MIT-yellow.svg)](#license)

**AEGIS-VIO investigates whether a robot can estimate its motion and simultaneously recognize when that estimate is no longer trustworthy enough for safe autonomy.**

</div>

---

## Overview

AEGIS-VIO is a robotics research platform for **uncertainty-aware visual-inertial odometry (VIO)** and **risk-aware navigation**. The project combines state estimation, visual quality assessment, probabilistic consistency monitoring, uncertainty quantification, and navigation-level safety responses.

Conventional VIO and SLAM systems are usually evaluated primarily through trajectory accuracy. In real robotic deployment, however, a pose estimate may remain numerically available even when it is degraded by motion blur, poor illumination, aggressive motion, low texture, feature loss, incorrect data association, or sensor inconsistency. A self-monitoring robot should therefore estimate not only its state, but also whether that state remains sufficiently reliable for downstream control and planning.

The repository is designed as a reproducible foundation for PhD-level research in:

- probabilistic robotics,
- visual-inertial state estimation,
- uncertainty quantification,
- fault and degradation detection,
- risk-aware motion planning,
- resilient and self-aware autonomous systems.

---

## PhD research positioning

### Working research theme

**Self-Monitoring State Estimation and Risk-Aware Navigation for Resilient Autonomous Robots**

### Central research question

> How can a visual-inertial odometry system estimate robot motion, quantify the reliability of that estimate, detect unsafe degradation early, and translate estimator risk into appropriate navigation behavior?

### Core hypothesis

A robotic navigation system that jointly reasons about state uncertainty, innovation consistency, visual degradation, and failure risk can respond more safely to perception failures than a system that uses pose estimates alone.

### Research objectives

1. Develop a reproducible visual-inertial state-estimation baseline with explicit covariance propagation.
2. Quantify estimator reliability using covariance, consistency, calibration, and degradation indicators.
3. Detect unsafe operating conditions before catastrophic localization failure.
4. Learn or calibrate risk scores from estimator and sensor-health signals.
5. Couple estimation risk to navigation actions such as speed reduction, stopping, recovery, and relocalization.
6. Evaluate the complete system across synthetic degradations, public datasets, ROS2 experiments, and physical robotic platforms.

### Intended scientific contributions

- **Estimator self-awareness:** a unified representation of confidence, consistency, and perceptual health.
- **Failure anticipation:** detection of localization degradation before large trajectory divergence.
- **Risk calibration:** mapping estimator diagnostics to empirically meaningful failure probabilities.
- **Closed-loop safety:** navigation behavior conditioned on localization risk rather than pose alone.
- **Reproducible evaluation:** controlled degradation protocols, benchmark configurations, and failure-detection metrics.

---

## Research questions and experimental hypotheses

| ID | Research question | Testable hypothesis |
|---|---|---|
| RQ1 | Which estimator diagnostics best predict VIO degradation? | Combining covariance, NIS/NEES, and visual-quality indicators predicts failures better than any single diagnostic. |
| RQ2 | Can risk be detected before trajectory error becomes critical? | Temporal trends in uncertainty and innovation inconsistency provide earlier warning than ATE thresholds. |
| RQ3 | Does adaptive measurement covariance improve robustness? | Quality-conditioned measurement noise reduces inconsistency during blur, low texture, and feature dropout. |
| RQ4 | Can calibrated estimator risk improve robotic safety? | Risk-aware slow-down, halt, and relocalization policies reduce unsafe motion and collision exposure. |
| RQ5 | How well does risk generalize across domains? | Models calibrated on one environment require adaptation but retain useful monotonic risk ordering across datasets. |
| RQ6 | What is the accuracy-safety-computation trade-off? | Lightweight monitoring can improve failure detection without materially degrading real-time estimation throughput. |

---

## System architecture

```text
Camera + IMU
     │
     ├───────────────┐
     ▼               ▼
Visual Front-End   IMU Preintegration / Propagation
feature count      angular velocity
track age          linear acceleration
spatial spread     bias-sensitive dynamics
inlier ratio
blur / brightness
     │               │
     └───────┬───────┘
             ▼
      Error-State Estimator
 nominal state · covariance · innovation
 Joseph update · PSD stabilization
             │
             ▼
    Estimator Health Monitoring
 covariance trace / log-det / entropy proxy
 NIS · NEES · visual quality · temporal trends
             │
             ▼
       Calibrated Risk Model
 normal · degraded · unsafe · lost
             │
             ▼
      Risk-Aware Navigation
 continue · cautious slow-down · halt
 relocalize · request assistance
```

The current implementation provides the research scaffolding for this architecture. A complete geometric visual-inertial backend and dataset-backed closed-loop evaluation remain active research tasks.

---

## Mathematical formulation

The nominal navigation state is

```text
x = {p_WB, v_WB, q_WB, b_g, b_a}
```

with a 15-dimensional error state

```text
δx = [δp, δv, δθ, δb_g, δb_a].
```

IMU propagation evolves the nominal state and covariance:

```text
Pₖ₊₁ = Fₖ Pₖ Fₖᵀ + Gₖ Qₖ Gₖᵀ.
```

For a visual residual `r`, Jacobian `H`, and measurement covariance `R`, the innovation covariance and Kalman gain are

```text
S = HPHᵀ + R
K = PHᵀS⁻¹.
```

Consistency is monitored using the normalized innovation squared (NIS) and, where ground truth is available, the normalized estimation error squared (NEES). Estimator risk is formulated as a normalized combination of uncertainty growth, innovation inconsistency, visual degradation, and temporal persistence.

See [`docs/MATHEMATICAL_FORMULATION.md`](docs/MATHEMATICAL_FORMULATION.md) for the detailed formulation.

---

## Implemented research components

### State estimation

- 15D error-state representation.
- IMU-driven nominal-state and covariance propagation.
- Joseph-form covariance update.
- Positive-semidefinite covariance stabilization.
- Deterministic synthetic trajectory generation.

### Visual health assessment

- feature-count and tracking-quality indicators,
- spatial feature-distribution quality,
- blur and brightness diagnostics,
- adaptive visual measurement covariance.

### Uncertainty and consistency monitoring

- covariance trace,
- covariance log-determinant,
- Gaussian entropy proxy,
- NIS,
- NEES,
- normalized uncertainty and risk scores.

### Risk-aware robotic response

- normal-operation command,
- cautious speed reduction,
- emergency halt scaffold,
- relocalization-request interface.

### Research engineering

- Python package configuration,
- deterministic experiment configurations,
- unit tests and continuous integration,
- synthetic evaluation scripts,
- public-dataset command scaffolds,
- ROS2 launch scaffold,
- experiment-status separation to prevent unsupported benchmark claims.

---

## Installation

```bash
git clone https://github.com/PanagiotaGr/aegis-vio.git
cd aegis-vio
python -m pip install --upgrade pip
pip install -e .[dev]
pytest -q
```

Python 3.9 or newer is required. Core dependencies include NumPy, SciPy, OpenCV, Matplotlib, pandas, and PyYAML.

---

## Quick start

### Run the deterministic synthetic experiment

```bash
python scripts/run_simulation.py --config configs/synthetic_nominal.yaml
python scripts/evaluate_results.py \
  --csv results/synthetic_nominal/trajectory.csv \
  --output results/synthetic_nominal/metrics.json
```

### Generate the demonstration artifact

```bash
python scripts/make_demo_gif.py --output assets/demo.gif
```

### Run the research-core tests

```bash
pytest tests/test_research_core.py -q
```

---

## Public-dataset evaluation

### EuRoC MAV

```bash
python scripts/download_euroc.py --sequence MH_01_easy
python scripts/run_euroc.py \
  --dataset_root datasets/MH_01_easy/mav0 \
  --output_dir results/euroc_mh01
```

Dataset-backed benchmark values are considered valid only when the repository contains:

- the exact dataset sequence,
- configuration file,
- command used,
- software revision,
- generated metrics,
- trajectory plots,
- failure and degradation annotations where applicable.

No state-of-the-art or public benchmark performance is claimed unless those artifacts are committed under `results/`.

### Planned benchmark families

- EuRoC MAV,
- TUM-VI,
- KITTI / KITTI-360,
- ROS2 bag datasets,
- custom indoor and outdoor robot trajectories.

---

## ROS2 integration

```bash
ros2 launch aegis_vio aegis_vio.launch.py
```

ROS2 support is currently a **prototype scaffold**. It should not be treated as validated until the repository documents:

- ROS2 distribution and workspace setup,
- subscribed camera and IMU topics,
- timestamp and frame conventions,
- parameters and launch configuration,
- recorded bag files,
- real-time rate and latency,
- navigation-stack interface,
- repeatable robot experiments.

---

## Evaluation protocol

A PhD-grade evaluation should separate four complementary dimensions.

### 1. State-estimation accuracy

- Absolute Trajectory Error (ATE),
- Relative Pose Error (RPE),
- position and orientation drift,
- scale and bias behavior where applicable.

### 2. Statistical consistency and calibration

- NIS and NEES,
- empirical confidence-region coverage,
- covariance calibration,
- expected calibration error or reliability curves for risk predictions.

### 3. Failure-detection performance

- precision, recall, and F1 score,
- false-alarm rate,
- missed-failure rate,
- area under ROC and precision-recall curves,
- time-to-detection,
- warning lead time before critical trajectory error.

### 4. Robotic safety and recovery

- unsafe distance traveled after degradation,
- collision or near-collision exposure,
- commanded speed reduction,
- stopping distance,
- relocalization success,
- mission-completion rate,
- recovery time.

---

## Recommended degradation experiments

| Degradation axis | Example intervention | Expected estimator effect |
|---|---|---|
| Motion blur | synthetic blur or aggressive angular motion | feature loss and innovation growth |
| Low illumination | brightness reduction and noise | reduced tracking quality |
| Low texture | blank or repetitive regions | weak geometric constraints |
| Feature dropout | controlled removal of tracks | covariance growth |
| IMU noise | increased noise density | drift and inconsistency |
| Bias shift | injected gyro/accelerometer bias | systematic state error |
| Timestamp offset | camera–IMU desynchronization | residual inconsistency |
| Extrinsic error | perturbed calibration | biased visual update |
| Dynamic scene content | moving objects and occlusion | outliers and false constraints |
| Temporary sensor loss | dropped image or IMU intervals | degraded observability |

Each experiment should compare nominal estimation, uncertainty monitoring, failure detection, and navigation response.

---

## Baselines and ablations

### Estimation baselines

Future comparisons should include established open-source VIO systems where licensing and interfaces permit, such as OpenVINS, VINS-Fusion or VINS-Mono, and factor-graph-based alternatives.

### Monitoring baselines

- covariance thresholding only,
- visual-quality thresholding only,
- NIS thresholding only,
- learned risk model,
- proposed fused diagnostic score.

### Required ablations

- without adaptive measurement covariance,
- without visual-quality indicators,
- without NIS/NEES features,
- static versus temporally filtered risk,
- manually selected versus calibrated thresholds,
- estimator-only versus closed-loop navigation evaluation.

---

## Implementation status

| Area | Status | Evidence / qualification |
|---|---:|---|
| Core state and quaternion utilities | Implemented | package code and tests |
| Error-state EKF IMU propagation | Implemented | `aegis_vio/estimation/ekf.py`, tests |
| Covariance propagation and PSD stabilization | Implemented | EKF stabilization logic and tests |
| Visual quality and adaptive covariance | Implemented | `aegis_vio/frontend/quality.py` |
| NIS, NEES, and uncertainty metrics | Implemented | `aegis_vio/uncertainty/metrics.py` |
| Risk-aware command policy | Implemented scaffold | `aegis_vio/navigation/risk.py` |
| Deterministic synthetic experiments | Implemented | configs, scripts, tests |
| Full geometric visual update | Prototype | current residual is not a complete reprojection backend |
| EuRoC/TUM-VI/KITTI benchmark results | Planned | no benchmark numbers claimed |
| Calibrated failure-risk model | Planned | requires labelled degradation experiments |
| Closed-loop planner integration | Planned | command interface exists; robot validation pending |
| ROS2 deployment | Prototype | workspace and bag validation pending |
| Physical robot experiments | Planned | hardware protocol not yet committed |

---

## Repository structure

```text
.
├── aegis_vio/
│   ├── estimation/       # state estimation and covariance propagation
│   ├── frontend/         # visual-quality diagnostics
│   ├── navigation/       # risk-aware command policy
│   └── uncertainty/      # uncertainty and consistency metrics
├── configs/              # deterministic experiment configurations
├── docs/                 # formulation and research documentation
├── scripts/              # simulation, evaluation, dataset, and demo tools
├── tests/                # unit and research-core tests
├── assets/               # generated visual artifacts
├── results/              # committed, configuration-linked results only
├── pyproject.toml
└── README.md
```

---

## Reproducibility requirements

Every reported experiment should record:

- Git commit SHA,
- dataset and exact sequence,
- sensor calibration,
- random seed,
- estimator configuration,
- degradation configuration,
- risk thresholds or learned-model checkpoint,
- hardware and operating system,
- runtime and update frequency,
- evaluation command,
- raw and processed output paths.

Executed experiments must be clearly distinguished from planned experiments and illustrative examples.

---

## Current limitations

- The current visual update is a diagnostic prototype rather than a full MSCKF, OKVIS, VINS, OpenVINS, or factor-graph reprojection backend.
- Public benchmark accuracy has not yet been established.
- Risk thresholds are not yet calibrated against a sufficiently broad labelled failure dataset.
- A high covariance or innovation score does not by itself prove that navigation is unsafe; operational risk depends on robot dynamics and environment.
- The current navigation response is a policy scaffold, not a validated safety controller.
- ROS2 and physical-robot performance remain to be demonstrated experimentally.
- Real-time computational cost has not yet been characterized across embedded hardware.

The repository must therefore be treated as a research prototype, not as production-ready localization or safety software.

---

## PhD research roadmap

### Phase 1 — Reproducible estimator baseline

- complete the geometric visual-inertial update,
- validate Jacobians and covariance propagation,
- reproduce public-dataset trajectories,
- establish deterministic benchmark configurations.

### Phase 2 — Estimator self-monitoring

- characterize covariance, NIS, NEES, and visual-health signals,
- construct degradation labels and failure definitions,
- evaluate early-warning capability,
- calibrate risk probabilities.

### Phase 3 — Robustness and domain shift

- evaluate blur, low light, low texture, dynamic scenes, and synchronization faults,
- test cross-dataset and cross-platform generalization,
- develop adaptive and learned risk models.

### Phase 4 — Closed-loop risk-aware navigation

- connect risk to local planning and speed control,
- implement halt and active-relocalization behavior,
- measure safety, mission completion, and recovery.

### Phase 5 — Physical robot validation

- integrate with a ROS2 mobile robot or aerial platform,
- release repeatable bag datasets and experiment protocols,
- compare accuracy-only navigation against risk-aware navigation,
- document real-time and embedded performance.

---

## Potential thesis outputs

1. A reproducible benchmark for uncertainty-aware VIO under controlled degradation.
2. A calibrated estimator-health and failure-prediction model.
3. A risk-aware navigation policy driven by localization reliability.
4. A ROS2 dataset and experimental protocol for self-monitoring autonomy.
5. Publications spanning state estimation, probabilistic robotics, resilient navigation, and robot safety.

---

## Citation

```bibtex
@software{Grosdouli_AEGIS_VIO_2026,
  author = {Grosdouli, Panagiota},
  title = {AEGIS-VIO: Uncertainty-Aware Visual-Inertial Odometry for Self-Monitoring Robotic Navigation},
  year = {2026},
  url = {https://github.com/PanagiotaGr/aegis-vio}
}
```

---

## License

This project is distributed under the MIT License.

---

## Acknowledgements

AEGIS-VIO is informed by research in visual-inertial odometry, simultaneous localization and mapping, Bayesian state estimation, probabilistic robotics, uncertainty calibration, fault detection, and safe autonomy. The project does not claim state-of-the-art performance without verified and reproducible experiments.
