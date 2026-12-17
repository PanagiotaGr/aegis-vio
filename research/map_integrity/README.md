# AEGIS-VIO Map Integrity Research

Working title: **Uncertainty-aware map protection and verified scan reintegration for resilient robotic navigation**.

This isolated research workspace is experimental; it does not change the live ROS 2 stack or claim safety, novelty, or a successful publication. The scientific question is whether spatially calibrated admission plus bounded quarantine and independently verified historical-pose reintegration improves map accuracy at matched map coverage, versus simpler alternatives.

## Cross-dataset and external estimator validation
- [TUM_VI_PROTOCOL.md](TUM_VI_PROTOCOL.md): frozen EuRoC-to-TUM-VI transfer protocol, independent real room recordings; execution pending.
- [OPENVINS_DIVERGENCE_2026_12_17.md](results/OPENVINS_DIVERGENCE_2026_12_17.md): observed log diagnostics and explicit configuration ablations.

## Observed recovery audit
- [RECOVERY_AUDIT_2026_12_17.md](results/RECOVERY_AUDIT_2026_12_17.md): executed episode-level audit, negative dwell trade-off, and actual active-recovery protocol.
- [recovery_audit.py](recovery_audit.py): recovery opportunities and missed/reentry metrics on real recorded trajectories.

## Causal shadow-policy evaluation
- [ONLINE_INTEGRITY_2026_12_17.md](results/ONLINE_INTEGRITY_2026_12_17.md): actual real-data online-decision replay and prolonged abstention limitations.
- [online_integrity.py](online_integrity.py): full-stream causal guard and hysteresis, with split fit/calibration.

## Matched-retention evaluation
- [SELECTIVE_INTEGRITY_2026_12_17.md](results/SELECTIVE_INTEGRITY_2026_12_17.md): executed real-data comparison at equal retention and frozen additional-recording protocol.
- [selective_integrity.py](selective_integrity.py): risk-coverage curves, tie-aware AURC and non-overlapping windows.

## Domain adaptation and external baseline results
- [DOMAIN_ADAPTIVE_AUDIT.md](results/DOMAIN_ADAPTIVE_AUDIT.md): completed KISS-ICP comparison and actual EuRoC label-free adaptation trade-offs.
- [domain_adaptive.py](domain_adaptive.py): causal rolling and capped threshold policies.

## Recorded-data health prediction
- [REAL_HEALTH_STUDY.md](results/REAL_HEALTH_STUDY.md): executed real EuRoC future-drift study, including poor transferred retention.
- [real_health_study.py](real_health_study.py): reproducible causal predictor and comparison with current risk.

## External research baselines
- [EXTERNAL_BASELINES.md](EXTERNAL_BASELINES.md): prior work, KISS-ICP and OpenVINS protocols.
- [cross_sensor.py](cross_sensor.py): real KITTI cross-sensor disagreement and delayed consistency pilot.
- [compare_openvins.py](compare_openvins.py): common-timestamp comparison for externally executed OpenVINS.

## Real data track (priority)
- [REAL_DATA.md](REAL_DATA.md): real EuRoC and KITTI protocols, limitations and commands.
- [real_euroc.py](real_euroc.py): cross-recording real pose diagnostics.
- [real_kitti.py](real_kitti.py): real stereo/Velodyne endpoint mapping pilot.
- [kitti_acquire.py](kitti_acquire.py): bounded official data acquisition.
- [Real-data Actions workflow](../../.github/workflows/map-integrity-real.yml): replay and evidence artifacts.

## Start here
- [RELATED_WORK.md](RELATED_WORK.md): literature and novelty audit.
- [PROTOCOL.md](PROTOCOL.md): hypotheses, splits, baselines, metrics and acceptance gates.
- [calibration.py](calibration.py): sequence-balanced empirical scale fitting and held-out coverage diagnostics.
- [occupancy.py](occupancy.py): sparse log-odds ray mapping and reference metrics.
- [occupancy_benchmark.py](occupancy_benchmark.py): paired synthetic occupancy replay including overconfident faults.
- [METHOD.md](METHOD.md): mathematical model, assumptions and algorithm.
- [INTEGRATION.md](INTEGRATION.md): ROS 2, fault diagnosis, recovery, external estimators.
- [experiments.json](experiments.json): proposed experiment matrix (not executed).
- [paper/PAPER.md](paper/PAPER.md): manuscript outline with no invented findings.
- [results/README.md](results/README.md): evidence policy.

From repository root, after installing the existing dev dependencies:

```bash
python -m pip install -e '.[dev]'
pytest -q tests/test_map_integrity_research.py
python -m research.map_integrity.benchmark --output /tmp/map_integrity.json
python -m research.map_integrity.occupancy_benchmark --output /tmp/map_occupancy.json
```

The benchmark uses a toy planar endpoint-cell map and synthetic pose faults with an illustrative delayed corrected-pose stream, NOT live SLAM, occupancy/free-space mapping, real sensor data or proof of recovery. The scale and thresholds are examples, not fitted on real data. Inspect the complete report including losses, coverage and failed cases.

The second benchmark adds a simple planar log-odds ray model, a soft-weighting baseline, and nominal/transient/overconfident scenarios. Its reference map is generated from true synthetic poses; its delayed historical correction is explicitly oracle-assisted. No real occupancy, dynamics, or verified recovery claim follows from it.

## Status
- [x] Isolated research structure, literature starting points, protocol and paper skeleton.
- [x] Experimental SE(2) endpoint uncertainty and bounded chronological quarantine implementation.
- [x] Synthetic paired endpoint-cell benchmark and regression tests authored.
- [x] Descriptive sequence-balanced scale fitting and disjoint-ID coverage diagnostics implemented; real calibration pending.
- [ ] Execute and archive test/benchmark results; independently verify calibration.
- [ ] Compare OpenVINS and AEGIS on identical recordings.
- [ ] Extend to ray-based occupancy maps and native ROS 2 replay, then independent closed-loop trials.
- [ ] Cross-environment calibration, fault diagnosis, active recovery and verified historical pose estimation.
- [ ] Full literature review, statistics, manuscript and submission decision.
