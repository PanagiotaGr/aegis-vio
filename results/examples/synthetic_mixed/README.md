# Synthetic mixed benchmark example

This directory contains small example metric exports and a generated benchmark table.  The numbers are illustrative outputs for the repository's reproducibility pipeline, not a claim of final performance on EuRoC, TUM-VI, KITTI, or any external benchmark.

## Files

| File | Purpose |
| --- | --- |
| `aegis_metrics.json` | Example metrics for the uncertainty-aware AEGIS-VIO configuration. |
| `baseline_metrics.json` | Example metrics for a baseline EKF-style configuration. |
| `benchmark_table.md` | Paper-style table generated from the metric exports. |

## Recreate the table

```bash
python scripts/make_benchmark_table.py \
  results/examples/synthetic_mixed/aegis_metrics.json \
  results/examples/synthetic_mixed/baseline_metrics.json \
  --format markdown \
  --output results/examples/synthetic_mixed/benchmark_table.md
```

## Why this is included

A research repository should make the reporting pipeline visible and testable.  These artifacts show the expected metric schema and the final table format before running expensive public-dataset experiments.
