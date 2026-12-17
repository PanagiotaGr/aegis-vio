# Related work and novelty audit (initial, 2026-12-17)

This is a preliminary reading list, not a systematic review. Do not claim that no prior method exists.

| Work / source | Relevance | Required comparison |
|---|---|---|
| [Uncertainty-Aware Visual-Inertial SLAM with Volumetric Occupancy Mapping, ICRA 2025](https://doi.org/10.1109/ICRA55743.2025.11127824) | Couples visual-inertial estimation and occupancy mapping; propagates depth uncertainty into mapping and alignment | Distinguish delayed scan admission and corrected historical-pose verification from uncertainty-aware fusion |
| [Feedback-Driven SLAM with Adaptive Point Cloud Selection and Uncertainty-Aware Pose Optimization, Sensors 2026](https://www.mdpi.com/1424-8220/26/10/3275) | Feedback from pose uncertainty into mapping/point selection | Compare admission and coverage trade-offs, not just uncertainty weighting |
| [A Comprehensive Survey on the Integrity of Localization Systems, Sensors 2025](https://www.mdpi.com/1424-8220/25/2/358) | Integrity, protection levels and fault detection | Do not call empirical bounds certified protection levels |
| [OpenVINS](https://docs.openvins.com/) | Reference VIO estimator, not a map protection method | Matched initialization, sensor logs, alignment, calibration |
| [Newer College stereo/LiDAR/IMU](https://ori-drs.github.io/newer-college-dataset/stereo-cam/) | Candidate synchronized multimodal data with reference trajectory | Verify transforms, timestamp association, reference geometry and license |
| [Hilti-Oxford 2022](https://hilti-challenge.com/dataset-2022) | Camera/LiDAR/IMU benchmark with ground truth in challenging scenes | Independent environment; verify calibration and reference map availability |
| [SUPER preprint](https://arxiv.org/abs/2512.14189) | Candidate closely related estimator-health/recovery literature | Read full paper and verify exact method, publication status, available code before claims |

Search IEEE Xplore, ACM DL, Scopus, Google Scholar and arXiv for combinations of SLAM / map corruption / localization integrity / scan rejection / delayed integration / pose graph correction / rollback / submap reintegration / active recovery / occupancy uncertainty. Record dates, query strings, inclusion decisions and DOI. Include relevant negative results and recent work. Follow citations in both directions. Review probabilistic occupancy weighting, pose-graph map rebuilding and reversible fusion explicitly; they may invalidate the proposed novelty.

Candidate gap (unverified): calibrated endpoint risk under transient VIO failures + bounded scan quarantine + historical pose correction verification, evaluated jointly against hard gating, soft weighting and map rebuilding at matched coverage and latency. Each component alone has precedents. If overlap is found, narrow to the empirical evaluation or abandon the novelty claim.

## Additional verified precedents (2026-12-17)
See [EXTERNAL_BASELINES.md](EXTERNAL_BASELINES.md). BundleFusion (2017) establishes prior work on surface reintegration; KISS-ICP (RA-L 2023) is a strong LiDAR-only control. Do not equate delayed bidirectional LiDAR consistency with independent verification. Candidate contribution narrowed to empirical comparison of calibrated cross-sensor disagreement and delayed consistency against LiDAR-only mapping on real recordings; novelty remains unverified.
