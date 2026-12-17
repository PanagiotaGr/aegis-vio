# Delayed common-time NTU VIRAL motion comparison

Actual local analysis of original artifact [17104976032](https://github.com/PanagiotaGr/aegis-vio/actions/runs/50030192501/artifacts/17104976032), ZIP SHA256 f58a3e3528b1e0eecc4dab92e33e1bfb46c5bd9039ba81e4c50895c50e89ba2c, source 339d553ca9dc972a0e5250e251c6cc5e10da06cf. No new replay or ground truth. Reproduce: python -m research.map_integrity.ntu_common_motion --artifact github-actions-artifact-17104976032.zip --output common_motion.json. Original local output SHA256 0687bcf196cea1dac3e76b22351434852ea0423d297489128500a39ed74cc604. One local software fixture test passed (same algorithm, local module import).

Compare both LiDARs only, using horizontal header times as decision ticks. Target end = decision - 150 ms, start = end - 1 s. Interpolate translation linearly and rotation by SO(3) geodesic between adjacent poses. Require both brackets at or before decision in header time, no extrapolation, maximum bracket gap 200 ms, previous pose age <=150 ms, distinct start/end preceding samples. Compare to past-hold on exactly the same requested times and valid windows. 1801/1801 windows, not the earlier triple-sensor window set. Header causality is not actual receipt or processing causality. Engineering cutoffs posthoc on development data.

| Method | Translation disagreement p50/p95/max m | Rotation disagreement p50/p95/max deg |
|---|---|---|
| Past hold | .684218 / 5.930836 / 9.644790 | 4.273802 / 22.558999 / 43.111559 |
| Delayed interpolation | .686074 / 6.003440 / 9.570647 | 4.317182 / 22.915839 / 42.854223 |

No material reduction in disagreement from interpolation; p95 slightly increases. This does not identify a fault, estimate error vs truth, establish absolute synchronization, validate interpolation under rapid motion, or show covariance calibration. Same overlapping windows, same development recording. No new fusion method or safety claim. The practical implication is that aligning nominal header times alone is insufficient to resolve the observed discrepancy. Future studies need reference error and genuinely independent data.
