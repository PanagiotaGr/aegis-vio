# Research review checklist

Use this checklist before merging changes that affect estimation, uncertainty, evaluation, experiments, or reported results.  The goal is to keep AEGIS-VIO closer to a reproducible research artifact than a collection of demos.

## 1. Scientific claim

- [ ] The PR states the hypothesis or research claim being supported.
- [ ] The claim is measurable with an explicit metric.
- [ ] The claim is limited to the datasets/scenarios actually evaluated.
- [ ] The PR distinguishes implemented behavior from planned work.

## 2. Evaluation protocol

- [ ] ATE is reported with the alignment mode stated: none, SE(3), or Sim(3).
- [ ] RPE uses a declared frame/time interval.
- [ ] Uncertainty claims include NEES/NIS or another calibration metric.
- [ ] Robustness claims include at least one stressor: blur, low light, dynamic objects, feature dropout, sensor noise, or IMU drift.
- [ ] Baselines are named and configured explicitly.

## 3. Reproducibility

- [ ] The experiment is registered in `experiments/experiments.yaml`.
- [ ] The random seed is fixed when stochastic simulation, sampling, or learning is used.
- [ ] Inputs and outputs are declared in the manifest.
- [ ] `scripts/run_experiment.py <experiment_id> --dry-run` prints the expected commands.
- [ ] Metric exports can be regenerated with `scripts/evaluate_results.py`.
- [ ] Paper tables can be regenerated with `scripts/make_benchmark_table.py`.

## 4. Software quality

- [ ] Unit tests cover new numerical behavior and failure cases.
- [ ] CI passes on supported Python versions.
- [ ] New scripts have a CLI help string and sensible error messages.
- [ ] Heavy dependencies are optional or documented.
- [ ] Public examples are clearly labelled as illustrative unless they are final benchmark results.

## 5. Reporting integrity

- [ ] Tables do not mix synthetic examples with public-dataset benchmark claims.
- [ ] Example numbers are identified as examples, not final performance.
- [ ] README claims match implemented code paths.
- [ ] Limitations are stated when the backend or measurement model is simplified.
- [ ] Any future-work item is written as future work, not as completed functionality.

## 6. Merge decision

A PR is ready to merge when:

1. the scientific claim is narrow and testable,
2. the evaluation command is reproducible,
3. CI passes,
4. the README/docs do not overclaim,
5. the change improves the research story of AEGIS-VIO.
