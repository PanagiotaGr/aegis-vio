## Summary

Describe the change and the research/software problem it solves.

## Scientific claim

What claim does this PR support? Keep it narrow and measurable.

## Evaluation

- [ ] I added or updated unit tests.
- [ ] I ran `pytest tests/ -v` locally, or CI is expected to run it.
- [ ] I updated `experiments/experiments.yaml` if this change affects experiments.
- [ ] I regenerated metrics/tables if this change affects reported results.

## Reproducibility commands

```bash
# Example commands used to reproduce the result, if applicable
python scripts/list_experiments.py --format markdown
python scripts/run_experiment.py <experiment_id> --dry-run
python scripts/evaluate_results.py --csv <trajectory.csv> --sequence <name> --method <method> --align --output <metrics.json>
python scripts/make_benchmark_table.py <metrics.json> --format markdown --output <table.md>
```

## Reporting integrity

- [ ] README/docs accurately distinguish implemented functionality from future work.
- [ ] Synthetic examples are not presented as public-dataset benchmark results.
- [ ] Limitations are stated for simplified models or placeholder components.

## Checklist

See [`docs/research_review_checklist.md`](docs/research_review_checklist.md) before merging.
