# AEGIS-VIO

<p align="center">
  <strong>Uncertainty-aware visual–inertial odometry for self-monitoring and risk-aware robotic navigation</strong>
</p>

<p align="center">
  <a href="https://github.com/PanagiotaGr/aegis-vio/actions/workflows/ci.yml"><img alt="CI" src="https://github.com/PanagiotaGr/aegis-vio/actions/workflows/ci.yml/badge.svg" /></a>
  <img alt="Python" src="https://img.shields.io/badge/Python-3.9%2B-blue" />
  <img alt="Status" src="https://img.shields.io/badge/status-research%20prototype-orange" />
  <img alt="Evidence" src="https://img.shields.io/badge/evidence-EuRoC%20%2B%20Gazebo-purple" />
  <img alt="License" src="https://img.shields.io/badge/license-MIT-green" />
</p>

<p align="center">
  <img src="assets/readme/aegis_guardian_ring.svg" alt="AEGIS-VIO guardian ring architecture" width="100%" />
</p>

<p align="center"><em>Generated explanatory overview. It is not public-dataset, hardware, deployment, or formal-safety evidence.</em></p>

> **Research question**  
> How can a visual–inertial estimator quantify its own reliability, anticipate unsafe degradation, and convert estimator health into protective navigation behavior before localization failure becomes safety critical?

---

## Real ROS 2 / Gazebo demo

<p align="center">
  <img src="assets/readme/ros2_gazebo_recorded.gif" alt="Animated preview of actual Gazebo left and right cameras, recorded risk and commanded velocity" width="512" />
</p>

<p align="center"><em>Recorded stereo frames from native ROS 2 Jazzy / Gazebo Harmonic. R = risk score, v = linear command (m/s), * = observed visual dropout. Downsampled grayscale preview; not an artist's rendering or a Nav2 demonstration.</em></p>

![Recorded Gazebo diagnostics, position error, risk and commands](assets/readme/gazebo_recorded_diagnostics.svg)

The simulator published 129 left/right camera messages each, 1,288 IMU messages and 379 independent ground-truth samples; the estimator applied 46 visual updates. The robot displaced 0.910 m and the guard issued a zero command during the injected camera dropout. The smoke checks passed, but the overall workflow was cancelled during cleanup and the MCAP was not finalized. Localization accuracy was poor (3.576 m unaligned ATE RMSE). The observed 360 ms from dropout observation to first zero command is not a physical stopping-distance or certified safety result.

**Evidence:** [native Gazebo run](https://github.com/PanagiotaGr/aegis-vio/actions/runs/49256059295) · [original ROS artifact](https://github.com/PanagiotaGr/aegis-vio/actions/runs/49256059295/artifacts/16737847365) · [demo provenance](docs/evidence/GAZEBO_DEMO.md) · [ROS 2 launch instructions](docs/ROS2_GAZEBO.md).

### Real public-dataset benchmark

| EuRoC V1_02_medium (development) | Fixed ESKF | Adaptive ESKF |
|---|---:|---:|
| Unaligned ATE RMSE (1,571 stereo pairs) | 5.830 m | 4.456 m |
| Mean 3D position NEES | 2107.63 | 1320.96 |
| Accepted visual updates | 1,027 | 1,027 |

The full remaining sequence after the fixed startup skip contains 75.40 m of ground-truth path. Adaptive ATE is 23.6% lower on this development replay, but both estimators are severely overconfident. These are not held-out superiority results. See [verified EuRoC manifest](docs/evidence/EUROC_V102_REMAINING_SEQUENCE.md) and [original workflow artifact](https://github.com/PanagiotaGr/aegis-vio/actions/runs/49257216541/artifacts/16735034817).

### Research work in progress

| Component | Status |
|---|---|
| Structureless stereo pixel update | Experimental code in main; real-data validation pending |
| Covariance calibration and learned drift predictor | Code in main; sequence-disjoint runtime results pending |
| [Comparative Gazebo validation / recording supervisor](https://github.com/PanagiotaGr/aegis-vio/pull/25) | Open PR; actual previous recording analyzed |
| [LiDAR + Nav2 planner/controller](https://github.com/PanagiotaGr/aegis-vio/pull/26) | Open PR; new runtime not verified |
| [Ground-constrained VIO and paired recorded-sensor replay](https://github.com/PanagiotaGr/aegis-vio/pull/27) | Open PR; retrospective replay results available, not live navigation |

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
| EuRoC / TUM-VI evaluation | real EuRoC stereo/IMU replay; TUM-VI adapter pending | Verified development replay; held-out pending |
| ROS 2 integration | Jazzy/Harmonic stereo/IMU estimator and command guard | Native smoke checks passed; workflow cleanup failed |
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

The new [real EuRoC replay](docs/DATASET_PROTOCOL.md) triangulates unknown landmarks from stereo images and fuses chained VO position measurements with timestamped IMU. The [ROS 2 Jazzy / Gazebo Harmonic experiment](docs/ROS2_GAZEBO.md) runs the same estimator in a physics simulator with rendered stereo cameras, IMU, health-gated commands, independent ground truth and ROS bag recording. The baseline is loosely coupled; a structureless pixel-update research pilot also exists. The completed EuRoC development replay and Gazebo smoke report are linked above; the overall Gazebo workflow was cancelled in cleanup. Neither provides certified safety or full tightly coupled VIO.

These paths are executable research prototypes. Actual recorded evidence must be interpreted conservatively.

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

ROS 2 remains a research prototype: see the native simulator launch, bridge configuration and evidence above. Clean bag recording, repeatable live runs, accurate localization, and Nav2 navigation validation are outstanding.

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
- Real development dataset and native Gazebo evidence exist, but held-out calibration, clean simulator shutdown, and autonomous navigation validation remain incomplete.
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
  note = {Research prototype; synthetic tests, EuRoC development replay and native Gazebo smoke evidence}
}
```

## License

MIT License. See [`LICENSE`](LICENSE).
