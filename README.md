# AEGIS-VIO

<p align="center">
  <strong>Uncertainty-aware visual–inertial odometry for self-monitoring and risk-aware robotic navigation</strong>
</p>

<p align="center">
  <a href="https://github.com/PanagiotaGr/aegis-vio/actions/workflows/ci.yml"><img alt="CI" src="https://github.com/PanagiotaGr/aegis-vio/actions/workflows/ci.yml/badge.svg" /></a>
  <img alt="Python" src="https://img.shields.io/badge/Python-3.9%2B-blue" />
  <img alt="Status" src="https://img.shields.io/badge/status-research%20prototype-orange" />
  <img alt="Evidence" src="https://img.shields.io/badge/evidence-synthetic%20%2B%20unit%20tests-purple" />
  <img alt="License" src="https://img.shields.io/badge/license-MIT-green" />
</p>

<p align="center">
  <img src="assets/readme/aegis_guardian_ring.svg" alt="AEGIS-VIO guardian ring architecture" width="100%" />
</p>

<p align="center"><em>Generated explanatory overview. It is not public-dataset, hardware, deployment, or formal-safety evidence.</em></p>

> **Research question**  
> How can a visual–inertial estimator quantify its own reliability, anticipate unsafe degradation, and convert estimator health into protective navigation behavior before localization failure becomes safety critical?

---

## Why AEGIS-VIO?

Trajectory accuracy alone is not enough for resilient autonomy. A robot may continue receiving pose estimates even when motion blur, low texture, illumination change, feature loss, IMU bias, timestamp offset, or sensor inconsistency make those estimates unsafe for downstream control.

AEGIS-VIO studies a closed loop:

```text
camera + IMU
    -> visual–inertial state estimation
    -> uncertainty and consistency monitoring
    -> failure-risk assessment
    -> protective navigation response
```

The central hypothesis is that a robot that reasons jointly about covariance, innovations, visual health, temporal degradation, and failure risk can respond more safely than one that consumes pose estimates alone.

This repository is a **research prototype**. It does not claim production VIO, certified safety, hardware validation, real-world deployment, or state-of-the-art performance.

---

## At a glance

| Research layer | Current capability | Evidence level |
|---|---|---|
| State representation | 15D error-state formulation | Implemented prototype |
| IMU propagation | nominal-state and covariance propagation | Unit-tested research component |
| Covariance update | Joseph form and PSD stabilization | Unit-tested research component |
| Visual health | feature, blur, brightness, distribution diagnostics | Implemented baseline |
| Adaptive visual covariance | quality-conditioned measurement uncertainty | Implemented baseline |
| Consistency monitoring | NIS, NEES and covariance summaries | Implemented |
| Risk-aware command policy | continue, slow, halt, relocalize | Implemented scaffold |
| Synthetic experiments | deterministic configurations and outputs | Synthetic validation |
| EuRoC / TUM-VI evaluation | real EuRoC stereo/IMU replay; TUM-VI adapter pending | Pending dataset run evidence |
| ROS 2 integration | Jazzy/Harmonic stereo/IMU estimator and command guard | Pending Gazebo runtime evidence |
| Hardware and formal safety | not demonstrated | Not claimed |

---

## System architecture

```mermaid
flowchart LR
    CAM[Camera frames] --> VF[Visual frontend]
    IMU[IMU stream] --> PROP[IMU propagation]
    VF --> ESKF[15-state error-state estimator]
    PROP --> ESKF
    VF --> VH[Visual-health diagnostics]
    ESKF --> CONS[NIS / NEES / covariance health]
    VH --> RISK[Risk assessment]
    CONS --> RISK
    RISK --> NAV[Protective navigation policy]
    NAV --> A1[Continue]
    NAV --> A2[Slow down]
    NAV --> A3[Halt]
    NAV --> A4[Relocalize]
```

The generated SVG provides the visual story; the Mermaid diagram remains the machine-readable companion.

---

## Mathematical perspective

The nominal navigation state is

```math
x = \{p_{WB}, v_{WB}, q_{WB}, b_g, b_a\},
```

with the 15-dimensional local error state

```math
\delta x = [\delta p,\delta v,\delta\theta,\delta b_g,\delta b_a]^T.
```

IMU propagation evolves the covariance as

```math
P_{k+1}=F_kP_kF_k^T+G_kQ_kG_k^T.
```

For residual `r`, measurement Jacobian `H`, and measurement covariance `R`,

```math
S=HPH^T+R,
\qquad
K=PH^TS^{-1}.
```

Estimator consistency is monitored using normalized innovation squared and, when ground truth is available, normalized estimation error squared:

```math
\mathrm{NIS}=r^TS^{-1}r,
\qquad
\mathrm{NEES}=e^TP^{-1}e.
```

Risk is treated as a separate diagnostic layer derived from uncertainty growth, innovation inconsistency, visual degradation, and temporal persistence. An uncalibrated score is not presented as a probability.

See [`docs/MATHEMATICAL_FORMULATION.md`](docs/MATHEMATICAL_FORMULATION.md) for detailed assumptions and notation.

---

## Implemented research components

### State estimation

- 15D error-state representation;
- IMU-driven nominal-state and covariance propagation;
- Joseph-form covariance update;
- positive-semidefinite covariance stabilization;
- deterministic synthetic trajectory generation.

### Visual health

- feature count and tracking-quality indicators;
- spatial feature-distribution quality;
- blur and brightness diagnostics;
- adaptive visual measurement covariance.

### Uncertainty and consistency

- covariance trace and log-determinant;
- Gaussian entropy proxy;
- NIS and NEES;
- normalized uncertainty and diagnostic-risk scores.

### Protective navigation scaffold

- normal-operation command;
- cautious speed reduction;
- emergency halt;
- relocalization request.

These components support controlled research experiments. They do not yet form a fully validated production-quality visual–inertial navigation stack.

---

## Installation

```bash
git clone https://github.com/PanagiotaGr/aegis-vio.git
cd aegis-vio
python -m venv .venv
source .venv/bin/activate
python -m pip install --upgrade pip
pip install -e '.[dev]'
```

Windows PowerShell:

```powershell
.venv\Scripts\Activate.ps1
pip install -e '.[dev]'
```

Run the tests:

```bash
pytest -q
```

---

## Reproduce the synthetic research path

```bash
python scripts/run_simulation.py --scenario nominal --output_dir results/synthetic_nominal
python scripts/evaluate_results.py \
  --csv results/synthetic_nominal/trajectory.csv \
  --output results/synthetic_nominal/metrics.json
python scripts/make_demo_gif.py --output assets/demo.gif
```

Expected artifacts include trajectory data, uncertainty diagnostics, metric summaries, and an illustrative animation. These outputs are classified as **Synthetic Validation**.

---

## Reproduce estimator and geometry experiments

```bash
python scripts/run_paired_eskf.py --seeds 7 11 23 37 53 71 89 101
python scripts/run_known_map_sim.py --seeds 7 11 23 37
```

[Verified paired synthetic results](docs/evidence/PAIRED_ESKF_8_SEEDS.md) |
[Known-map simulation](docs/KNOWN_MAP_SIMULATION.md) |
[Dataset acquisition and replay](docs/DATASET_PROTOCOL.md).

The paired experiment uses synthetic position observations; the geometric
experiment uses known 3D landmarks and projected noisy pixels. Neither
establishes unknown-map real-world VIO performance.

## Evaluation framework

A rigorous experiment should evaluate four dimensions on identical seeds, configurations, and failure definitions.

| Dimension | Representative measures |
|---|---|
| Estimation accuracy | ATE, RPE, position/orientation drift |
| Statistical consistency | NIS, NEES, covariance coverage and calibration |
| Failure prediction | precision, recall, F1, false alarms, missed failures, warning lead time |
| Navigation safety | unsafe distance, speed reduction, stopping distance, recovery success, mission completion |

Recommended controlled degradation axes include blur, low illumination, low texture, feature dropout, IMU noise, bias shift, timestamp offset, extrinsic perturbation, dynamic content, and temporary sensor loss.

Injected degradation should not automatically be treated as estimator failure. Failure labels should be based on observable estimator or navigation behavior.

---

## Public datasets and ROS 2

The new [real EuRoC replay](docs/DATASET_PROTOCOL.md) triangulates unknown landmarks from stereo images and fuses chained VO position measurements with timestamped IMU. The [ROS 2 Jazzy / Gazebo Harmonic experiment](docs/ROS2_GAZEBO.md) runs the same estimator in a physics simulator with rendered stereo cameras, IMU, health-gated commands, independent ground truth and ROS bag recording. Both are loosely coupled prototypes; runtime evidence must come from completed workflows. Neither provides certified safety or full tightly coupled VIO.

The repository contains scaffolding for dataset and ROS 2 research, but these paths must be interpreted conservatively.

### Dataset evidence requirements

A public-dataset result should include:

- exact sequence and source;
- committed configuration;
- command and software revision;
- generated metrics and trajectories;
- degradation or failure annotations where relevant;
- explicit statement of train/calibration/test separation.

No public benchmark value is claimed without those artifacts.

### ROS 2 evidence requirements

ROS 2 remains a prototype scaffold until the repository documents topics, timestamps, coordinate frames, parameters, launch files, bag data, latency, navigation interfaces, and repeatable robot experiments.

---

## Repository map

```text
aegis_vio/          estimator, frontend, uncertainty and navigation modules
configs/             deterministic experiment configurations
scripts/             simulation, evaluation and media entry points
tests/               unit and research-core tests
docs/                formulation, architecture and evaluation documentation
assets/               generated explanatory and demo media
results/              generated experiment outputs
```

---

## Research roadmap

1. Complete a tightly coupled executable visual–inertial sequence.
2. Add explicit failure labels and calibrated risk evaluation.
3. Run controlled multi-seed degradation studies.
4. Execute EuRoC and TUM-VI experiments with reproducible manifests.
5. Compare transparent, statistical, and learned failure detectors.
6. Integrate recovery and relocalization experiments.
7. Validate ROS 2 bag replay and simulation interfaces.
8. Proceed to physical robots only after dataset and simulation evidence stabilizes.

---

## Limitations

- The current backend is a research prototype rather than a production VIO system.
- Synthetic validation does not establish real-world robustness.
- Risk scores are not automatically calibrated failure probabilities.
- Public-dataset and ROS 2 workflows remain incomplete until evidence artifacts are committed.
- Hardware validation, formal guarantees, and safety certification are not claimed.
- External systems such as OpenVINS or VINS-Fusion should be treated as comparison targets, not as implemented components of this repository.

---

## Research positioning

AEGIS-VIO lies at the intersection of:

- probabilistic robotics;
- visual–inertial state estimation;
- uncertainty quantification;
- runtime monitoring;
- failure anticipation;
- risk-aware navigation;
- resilient autonomous systems.

The broader goal is not only to estimate where a robot is, but to determine whether that estimate remains trustworthy enough to act upon.

---

## Citation

```bibtex
@software{grosdouli_aegis_vio_2026,
  author = {Grosdouli, Panagiota},
  title = {AEGIS-VIO: Uncertainty-Aware Visual-Inertial Odometry for Self-Monitoring and Risk-Aware Robotic Navigation},
  year = {2026},
  url = {https://github.com/PanagiotaGr/aegis-vio},
  note = {Research prototype; synthetic and unit-test validation}
}
```

## License

MIT License. See [`LICENSE`](LICENSE).
