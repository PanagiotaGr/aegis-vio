# Uncertainty and risk calibration

AEGIS-VIO produces a bounded diagnostic risk score. That score is not a
probability by default. A score of `0.75`, for example, has no universal
probabilistic interpretation until it has been calibrated on representative
data.

## Calibration protocol

Calibration must use a recording-level split:

1. fit on complete calibration recordings;
2. freeze the mapping and threshold;
3. evaluate once on disjoint recordings;
4. report Brier score, expected calibration error (ECE), reliability bins, and
   the empirical failure rate;
5. preserve the source revision, sequence names, labels, and CSV hashes.

Frame-level random splitting is not acceptable because adjacent frames are
correlated and would leak the same trajectory into both partitions.

The implementation is in
[`aegis_vio/uncertainty/calibration.py`](../aegis_vio/uncertainty/calibration.py).
It uses a smoothed monotonic empirical mapping, so calibrated failure
probabilities cannot decrease as raw risk increases.

## Reproducible command

Create one CSV for the calibration recordings and one for the held-out
evaluation recordings. Each file must contain:

```text
risk,failure
0.12,0
0.81,1
```

Then run:

```bash
python scripts/calibrate_risk.py \
  --calibration-csv results/calibration.csv \
  --evaluation-csv results/held_out.csv \
  --output results/risk_calibration.json
```

The JSON report contains the frozen profile, raw metrics, calibrated metrics,
sample counts, and the declared limitation. The navigation policy accepts the
profile explicitly:

```python
from aegis_vio.navigation.risk import risk_aware_command
from aegis_vio.uncertainty.calibration import RiskCalibration

calibration = RiskCalibration.fit(calibration_risk, calibration_failure)
command = risk_aware_command(raw_risk, calibration=calibration)
```

## Interpretation

Calibration can reduce overconfidence in the diagnostic score, but it does not
solve model mismatch, temporal dependence, domain shift, or unobserved failure
modes. It does not establish a collision probability, a chance constraint, or a
formal safety guarantee. Physical-robot validation remains a separate required
gate.
