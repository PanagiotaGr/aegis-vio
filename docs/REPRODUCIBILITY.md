# Reproducibility Protocol

AEGIS-VIO treats reproducibility as part of the scientific contribution. A result is not considered reportable unless its configuration, command, logs, and metrics are committed or archived.

## Required experiment artifacts

Each run should create a directory under `results/<experiment_name>/` containing:

```text
config.yaml          # fully resolved experiment configuration
metrics.csv          # time-indexed metrics when available
summary.json         # aggregate metrics and status
trajectory.csv       # timestamp, estimate, ground truth when available
figures/             # generated plots
run_command.txt      # exact command used
```

## Status semantics

- **Implemented**: code exists, has tests or smoke coverage, and can be run from the repository.
- **Prototype**: scaffold or simplified model exists, but it is not validated as a complete research result.
- **Planned**: documented target without working implementation or committed evidence.
- **Pending**: experiment or benchmark is defined but no verified result is committed.

## Determinism

Experiments should declare a `seed` field. Synthetic data generation, degradation scheduling, feature dropout, and noise simulation must use deterministic random number generators initialized from that seed.

## Scientific honesty checklist

Before adding a number to README, docs, or paper material, verify that:

1. the dataset source is documented,
2. the command is reproducible,
3. the metric definition is stated,
4. the raw or intermediate logs are available,
5. the result is not selectively reported,
6. limitations and failure cases are preserved.

## Non-goals

The repository must not claim state-of-the-art performance without a direct, reproducible comparison against accepted baselines such as OpenVINS, VINS-Mono, OKVIS, ORB-SLAM3, or a clearly defined in-repository baseline.
