# AEGIS-VIO Repository Audit

This audit records the current scientific and engineering status of AEGIS-VIO after inspection through the GitHub repository interface. It is intentionally conservative: no benchmark claims are made unless there is committed evidence under `results/`.

## Scientific audit

| Severity | Finding | Impact | Action |
|---:|---|---|---|
| High | The estimator is an error-state EKF research scaffold, not a complete competitive VIO backend. | Readers could overinterpret the package as a full MSCKF/VINS/OpenVINS alternative. | README and docs must explicitly label the visual update as Prototype. |
| High | No public EuRoC, TUM-VI, or KITTI benchmark numbers are committed. | Accuracy and robustness claims cannot be verified. | Mark benchmark results as Pending and require configs, logs, and metrics before claims. |
| Medium | Risk score combines uncertainty and visual quality, but calibration against failure labels is not yet validated. | Risk thresholds may not transfer to real robots. | Add calibration experiments and report false alarm / missed detection rates. |
| Medium | Visual degradation modelling is synthetic. | Synthetic results may not predict real blur, low light, rolling shutter, or occlusion. | Add dataset-backed degradation labels or manually audited scenario splits. |

## Engineering audit

| Severity | Finding | Impact | Action |
|---:|---|---|---|
| High | Core logic should remain in Python modules, never only in notebooks. | Reproducibility and testing degrade if experiments live only in notebooks. | Enforce scripts and modules as primary interfaces. |
| Medium | ROS2 support is a scaffold unless validated in a ROS2 workspace. | Users may expect runnable robot deployment. | Label ROS2 as Prototype and document topics/parameters. |
| Medium | Generated visual assets must be code-generated and reproducible. | Manual figures can disconnect from code. | Use `scripts/make_demo_gif.py` and deterministic plotting scripts. |

## Documentation audit

The README already establishes the research identity around uncertainty-aware visual-inertial odometry, self-monitoring autonomy, and risk-aware navigation. Missing documentation should prioritize: mathematical formulation, dataset protocol, experiment registry, reproducibility, and honest status tables.

## Reproducibility audit

Every experiment must save:

- resolved YAML configuration,
- deterministic seed,
- trajectory CSV,
- metrics JSON,
- figures generated from logged data,
- command used to run the experiment.

Dataset benchmark entries are **Pending** until these artifacts exist in `results/`.

## ROS2 audit

ROS2 integration is **Prototype**. It should expose a VIO node, a risk monitor node, parameter YAMLs, launch files, and RViz visualization only after validation in a ROS2 workspace. Until then, documentation must avoid deployment claims.

## Visual presentation audit

The project needs code-generated architecture, VIO pipeline, risk timeline, covariance, NEES/NIS, and trajectory figures. Placeholder diagrams are acceptable only when labelled Prototype or Planned.
