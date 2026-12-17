# AEGIS-VIO: Uncertainty-Aware Map Protection and Verified Scan Reintegration

Working manuscript — not submission ready.

## Abstract (proposal)
Transient visual-inertial localization failures can misregister otherwise valid range measurements. We investigate spatial uncertainty-aware scan admission, bounded quarantine and independently verified historical-pose correction. We propose paired offline and closed-loop experiments to test the map accuracy/completeness trade-off against simpler gating and uncertainty-weighted mapping. Results, novelty and generalization remain to be established.

## 1 Introduction
Motivation, concrete research questions, distinction between estimator health and map integrity. State contributions only after validation.

## 2 Related work
VIO integrity, probabilistic mapping, robust scan selection, delayed fusion, pose graph correction, active recovery. See ../RELATED_WORK.md.

## 3 Method
SE(2) prototype, future SE(3), calibration, policy, verification interface, time/space bounds, assumptions and failure modes.

## 4 Evaluation
Independent splits, matched inputs, nominal and fault protocols, map reference, coverage and paired inference. See ../PROTOCOL.md.

## 5 Results
Pending: no numerical claims. Planned figures: risk-coverage curves; maps and errors; paired accuracy/completeness trade-off; calibration by environment; recovery latency and failure cases.

## 6 Limitations
Correlated errors, covariance bias, scan deskew, verification independence, map representation, simulator-to-real transfer, limited independent runs.

## 7 Conclusion
Pending evidence. Candidate venues RA-L/IROS only after novelty and evaluation review.
