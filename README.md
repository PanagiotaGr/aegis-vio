<div align="center">

#  AEGIS-VIO

### Uncertainty-Aware Visual-Inertial Navigation in Challenging Environments

*A robot that doesn't just estimate where it is — it knows how much to trust itself.*

[![CI](https://github.com/PanagiotaGr/aegis-vio/actions/workflows/ci.yml/badge.svg)](https://github.com/PanagiotaGr/aegis-vio/actions/workflows/ci.yml)
[![Python](https://img.shields.io/badge/python-3.9%2B-blue.svg)](https://www.python.org/)
[![ROS2](https://img.shields.io/badge/ROS2-Humble%20%7C%20Jazzy-22314E.svg)](https://docs.ros.org/)
[![Tests](https://img.shields.io/badge/tests-64%20passing-brightgreen.svg)](#testing)
[![License: MIT](https://img.shields.io/badge/license-MIT-yellow.svg)](#license)
[![Status](https://img.shields.io/badge/status-research%20prototype-orange.svg)](#status--roadmap)

</div>

---

##  The idea

Almost every VIO/SLAM system publishes a pose estimate every frame — even
when that estimate has quietly become garbage. Motion blur, low light,
a feature-poor corridor, an aggressive turn: the numbers keep coming out,
but nobody's watching whether they can still be trusted.

**AEGIS-VIO closes that loop.** It propagates a full probabilistic state
estimate, turns frame-level visual reliability into adaptive measurement
covariance, and feeds calibrated uncertainty straight back into the robot's behavior:
slow down, widen the safety margin, stop and re-localize — *before* the
drift becomes a collision, not after.

```
                 ┌─────────────┐      ┌──────────────────┐      ┌─────────────────────┐
   IMU  ───────▶ │             │      │                  │      │                     │
                 │  Error-State├─────▶│   Uncertainty     ├─────▶│  Uncertainty-Aware  │
 Camera ───────▶ │     EKF     │      │   Quantification  │      │     Navigator       │
                 │             │      │  trace · entropy  │      │  speed · margin ·   │
                 └──────▲──────┘      │  NEES/NIS · risk   │      │  halt / recovery    │
                        │             └──────────────────┘      └─────────────────────┘
                 ┌──────┴──────┐
                 │ Reliability  │
                 │   Model      │   ← feature count · spatial spread · blur · brightness
                 │  ρ ∈ [0,1]   │      inlier residuals · innovation → adaptive R_k
                 └─────────────┘
```

##  Quick start

```bash
git clone https://github.com/PanagiotaGr/aegis-vio.git
cd aegis-vio
pip install -r requirements.txt && pip install -e .

# grab a sequence and run the full pipeline
python scripts/download_euroc.py --sequence MH_01_easy
python scripts/run_euroc.py --dataset_root ./datasets/MH_01_easy/mav0 --output_dir ./results/MH_01_easy
python scripts/evaluate_results.py \
  --csv ./results/MH_01_easy/trajectory.csv \
  --sequence EuRoC_MH_01_easy \
  --method AEGIS-VIO \
  --align \
  --output ./results/MH_01_easy/metrics.json

# build a paper-ready benchmark table from one or more metric exports
python scripts/make_benchmark_table.py results/*/metrics.json \
  --format markdown \
  --output results/benchmark_table.md

pytest tests/ -v
```

### Synthetic simulation

For a lightweight demo that does not require downloading EuRoC/TUM-VI data:

```bash
python scripts/run_simulation.py --scenario mixed --output_dir results/simulation
python scripts/evaluate_results.py \
  --csv results/simulation/trajectory.csv \
  --sequence synthetic_mixed \
  --align \
  --output results/simulation/metrics.csv
python scripts/make_benchmark_table.py results/simulation/metrics.csv \
  --format latex \
  --output results/simulation/benchmark_table.tex
python scripts/plot_reliability_diagnostics.py \
  --csv results/simulation/trajectory.csv \
  --output_dir results/simulation/figures
```

This creates a synthetic trajectory, degrades visual quality, estimates `visual_reliability`, logs adaptive `measurement_inflation`, propagates covariance, computes risk, and exports evaluation-compatible CSV/plots. See [`docs/simulation.md`](docs/simulation.md).

A small reproducibility example is included in [`results/examples/synthetic_mixed`](results/examples/synthetic_mixed). It contains illustrative metric exports and the generated paper-style table format; these files document the reporting pipeline, not final public-dataset performance.

Want it running live on a robot? `ros2 launch aegis_vio aegis_vio.launch.py` — see [`docs/usage.md`](docs/usage.md).

## What's actually inside

| Layer | What it does | Key file(s) |
|---|---|---|
| **State estimation** | EKF scaffold with baseline and reliability-aware adaptive visual update | `src/ekf.py`, `src/imu_integrator.py`, `src/vio_estimator.py` |
| **Visual reliability** | Logistic reliability model mapping quality cues to `ρ ∈ [0,1]`, then inflating visual covariance as `R_k = R_0(1 + α(1-ρ))` | `src/reliability.py` |
| **Visual front-end** | ORB tracking and RANSAC diagnostics converted into reliability cues: feature count, spatial spread, blur, brightness, and flow residual | `src/feature_tracker.py`, `src/reliability.py` |
| **Synthetic experiments** | Degraded visual-quality scenarios that log reliability, measurement inflation, covariance, trajectory error, and evaluation-compatible trajectory CSVs | `scripts/run_simulation.py` |
| **Uncertainty quantification** | Covariance trace/determinant, differential entropy, Mahalanobis distance, 95% confidence ellipsoids, NEES/NIS consistency testing | `src/uncertainty.py` |
| **Risk-aware navigation** | Thresholded state machine — `NORMAL → CAUTIOUS → RECOVERY → HALT` — scaling speed and safety margins; greedy active-viewpoint selection | `src/navigation.py` |
| **Evaluation** | Aligned ATE/RPE, NEES/NIS, tracking failures, reliability/error correlation, and measurement-inflation diagnostics | `src/evaluator.py`, `scripts/evaluate_results.py`, `scripts/make_benchmark_table.py`, `docs/evaluation_protocol.md` |
| **Figures** | Publication-ready PNG/PDF diagnostics: trajectory, reliability versus error, covariance inflation, and calibration curve | `scripts/plot_reliability_diagnostics.py` |
| **Reproducibility** | YAML experiment registry with seeds, scenarios, commands, expected outputs, command-line listing, and manifest-driven execution | `experiments/experiments.yaml`, `scripts/list_experiments.py`, `scripts/run_experiment.py` |
| **CI** | Multi-version Python test matrix plus manifest and benchmark-table validation | `.github/workflows/ci.yml` |
| **Research review** | Scientific-claim, evaluation, reproducibility, and reporting-integrity checklist used before merge | `.github/pull_request_template.md`, `docs/research_review_checklist.md` |
| **Live operation** | Full ROS2 package — VIO node, uncertainty node, navigation node, launch file, custom messages | `ros2_ws/src/aegis_vio/` |

##  Repository layout

```
aegis-vio/
├── src/                          # core, ROS2-independent Python library
│   ├── dataset_loader.py         # EuRoC / TUM-VI dataset reader
│   ├── feature_tracker.py        # ORB front-end + quality cue extraction
│   ├── imu_integrator.py         # strap-down IMU mechanization + Jacobians
│   ├── vio_estimator.py          # front-end + EKF orchestration
│   ├── ekf.py                    # error-state EKF (predict / update)
│   ├── reliability.py            # visual reliability → adaptive measurement covariance
│   ├── uncertainty.py            # trace · det · entropy · Mahalanobis · NEES · NIS · risk
│   ├── navigation.py             # uncertainty → speed / margin / mode mapping
│   ├── uncertainty_aware_controller.py   # top-level control loop
│   ├── evaluator.py              # ATE / RPE / consistency metrics
│   └── visualization.py          # publication-quality plots
├── experiments/                  # reproducibility manifests
│   └── experiments.yaml
├── ros2_ws/src/aegis_vio/        # ROS2 package (live operation)
│   ├── aegis_vio/                # vio_node · navigation_node · uncertainty_node
│   ├── launch/aegis_vio.launch.py
│   ├── config/{config,dataset,ekf,navigation}.yaml
│   └── msg/{StateEstimate,UncertaintyMetrics}.msg
├── .github/                      # CI workflow and PR template
│   ├── pull_request_template.md
│   └── workflows/ci.yml
├── scripts/                      # run_euroc.py · evaluate_results.py · make_benchmark_table.py
├── tests/                        # pytest unit tests for every src/ module
├── datasets/ models/ results/ plots/   # working directories
├── docs/                         # installation.md · usage.md · experiments.md · simulation.md
├── requirements.txt
├── setup.py
└── README.md
```

## Testing

64 unit tests cover the EKF prediction/update cycle, IMU mechanization,
every uncertainty metric, the navigation state machine, reliability-aware
measurement covariance, tracker-derived quality cues, simulation logging schema, diagnostic figures, and the evaluation pipeline. CI runs them on Python 3.9, 3.10, and 3.11:

```bash
pytest tests/ -v --cov=src
```

##  Experimental protocol

`docs/experiments.md` specifies seven challenging-environment stress
tests — **motion blur, low light, dynamic objects, fast motion,
feature-poor scenes, sensor noise, IMU drift** — each with a hypothesis,
metrics, expected outcome, and failure mode, plus the statistical
reporting protocol (N≥5 repeats, paired significance testing against a
naive constant-speed baseline).

`docs/evaluation_protocol.md` defines the benchmark metrics used for paper-style reporting: aligned ATE, RPE, NEES, NIS, front-end failure rate, runtime, reliability/error correlation, measurement-inflation statistics, and ablations.

Experiment runs are registered in [`experiments/experiments.yaml`](experiments/experiments.yaml). Inspect or run them with:

```bash
python scripts/list_experiments.py --format markdown
python scripts/run_experiment.py synthetic_mixed_aegis_vio_seed_7 --dry-run
python scripts/run_experiment.py synthetic_mixed_aegis_vio_seed_7 --stage evaluate --check-outputs
```

Before merging research-facing changes, use [`docs/research_review_checklist.md`](docs/research_review_checklist.md) to verify scientific claims, evaluation protocol, reproducibility, software quality, and reporting integrity.

##  Status & roadmap

The shipped measurement update in `vio_estimator.py` is an intentionally
simplified, clearly documented placeholder — a stepping stone toward a
full multi-view reprojection-error back-end (à la MSCKF / OpenVINS).
Planned extensions:

1. **Learned uncertainty prediction** — CNN/Transformer mapping image
   patches directly to predicted observation noise.
2. **Full landmark triangulation + factor-graph back-end** (GTSAM
   integration point already scaffolded).
3. **Active viewpoint selection** for next-best-view exploration.
4. **Risk-aware trajectory planning** (cost-map inflation already
   scaffolded in `navigation.inflate_obstacle_costmap`).
5. **Uncertainty-aware keyframe/marginalization selection.**

## Acknowledgements

Built in the spirit of the visual-inertial state estimation, active
perception, and risk-aware autonomy research direction pursued by
robotics and computer vision groups publishing at CVPR, ICRA, IROS, RSS,
and CoRL.

## License

MIT
