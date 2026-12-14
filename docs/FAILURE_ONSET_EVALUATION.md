# Ground-truth failure-onset audit

The original exploratory failure-prediction scripts used a future uncertainty
proxy and a random row split; their metrics are not valid evidence of predicting
localization error. This independent audit instead uses measured position error
from the actual EuRoC trajectory replay. At time t, while error is below 0.25 m,
the target is whether a sampled position error reaches 0.25 m in (t,t+1 s].
Already-failed samples, missing GT, excessive sampling gaps and incomplete
horizons are censored. Threshold/horizon are engineering defaults for development,
not universal safety limits. The diagnostic inputs are contemporaneous risk and
1 minus visual quality; ground truth is only an offline label.

```bash
python scripts/report_real_replay.py --replay results/euroc/V1_02_medium --output results/euroc/V1_02_medium/report
```

The report exports per-frame labels, XY trajectory and risk/error/NEES plots,
ROC-AUC and average precision where both classes exist, plus thresholded
precision/recall/F1 and false-positive rate. It compares existing diagnostic
scores, not a trained or calibrated failure predictor. Undefined metrics remain
null. Fixed/adaptive labels are method-specific because their actual errors differ.
Do not use overlapping windows from one sequence for a random train/test split.
Next gate: collect independent development/calibration/held-out sequences,
train with causal features only, fix hyperparameters before held-out evaluation,
and report event-level warning lead time and sequence-level uncertainty.
