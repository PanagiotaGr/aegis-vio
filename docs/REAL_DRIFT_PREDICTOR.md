# Real-sequence future drift prediction

The absolute-error onset diagnostic on the V1_02 600-pair subset had no
eligible negative samples. It cannot establish discriminative performance.
This new task is explicitly different: forecast whether the relative
displacement error over the next 1 s exceeds 0.15 m. A constant offset
does not count as relative drift. All incomplete/invalid GT windows are
censored. Threshold and horizon are engineering defaults, not safe limits.

Train a standardized L2 logistic regression on V1_02_medium (adaptive
estimator only); select the highest-recall score threshold satisfying
empirical FPR <= 10% on V1_01_easy; then evaluate unchanged on V1_03_difficult.
Inputs are risk, quality, NIS and availability, update flag, trailing
0.5 s diagnostics and estimated speed. No GT, NEES, future samples, or
test-derived normalization enter the model. Ground truth is offline only.
If the training or calibration class support is inadequate, export that
failure rather than fabricate an AUC or model. The JSON model is portable
numeric weights, not a pickle. Scores are not validated probabilities.
This is a same-room sequence-held-out pilot, not cross-environment validation.

```bash
python scripts/train_real_drift_predictor.py --root results/euroc --output results/drift_predictor
```

The existing covariance workflow runs the new training/evaluation after
actual dataset replays and uploads the metrics and prediction CSVs.
The previous absolute error onset audit remains separate.
