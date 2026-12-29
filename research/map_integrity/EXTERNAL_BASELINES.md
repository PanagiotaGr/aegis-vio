# External baselines and delayed map consistency

## Literature-backed decisions
- Geneva et al., OpenVINS, ICRA 2020, https://doi.org/10.1109/ICRA40945.2020.9196524. Use official stereo MSCKF as an estimator baseline. Tutorial: https://docs.openvins.com/gs-tutorial.html. The comparator accepts an externally exported TUM trajectory in the same IMU/body convention and compares shared reference timestamps with rigid SE(3) alignment (no scale fit). OpenVINS has not been run by this commit.
- Vizzo et al., KISS-ICP, RA-L 2023, https://doi.org/10.1109/LRA.2023.3236571. Use unmodified pinned Python package as LiDAR-only baseline. Disable deskew for this pilot because per-point timestamps are unavailable in synchronized BIN files. Fixed voxel size 0.8 m; no tuning on evaluation drives. Report this configuration, not official leaderboard equivalence.
- Dai et al., BundleFusion, TOG 2017, https://arxiv.org/abs/1604.01093. Online surface reintegration and pose correction precede our idea. Our delayed consistency pilot is not a reproduction of BundleFusion.
- Uncertainty-Aware Visual-Inertial SLAM with Volumetric Occupancy Mapping, ICRA 2025, https://doi.org/10.1109/ICRA55743.2025.11127824. Joint uncertainty-aware mapping already exists.
- SUPER, https://arxiv.org/abs/2512.14189. Runtime uncertainty/risk assessment in VIO already exists; full method comparison remains pending.

## New real-data development pilot
On the same official KITTI synchronized drives and 60-frame prefixes, estimate stereo VO and LiDAR-only odometry without ground truth corrections. Compare all VO scans, all LiDAR scans, VO health gating, cross-sensor disagreement gating, and delayed candidate reintegration. Fit scale on drive 0005 only; evaluate drives 0014/0052 with a predetermined threshold sweep. Use actual scan endpoints and OXTS-transformed endpoints only for reference evaluation. No artificial noise or oracle correction.

For each delayed candidate, reverse a six-scan LiDAR window, align to the forward LiDAR pose five frames later, and compare the candidate's endpoint displacement to the original forward LiDAR estimate. This is a fixed-delay consistency heuristic using shared LiDAR data and a shared anchor; it does NOT independently verify a pose, cannot detect common-mode drift, and is not certified recovery. Evaluate against LiDAR-all, which is essential to determine whether combining methods adds anything. The current implementation is offline, not live quarantine or full occupancy. Ground truth is not used in admission decisions outside calibration. No claim of novelty or improvement until reports are audited; consider abandoning the method if LiDAR-all dominates.

## Commands
```bash
python -m pip install -e '.[research]' pykitti kiss-icp==1.2.3
python -m research.map_integrity.cross_sensor --root /tmp/kitti --output /tmp/cross_sensor.json
python -m research.map_integrity.compare_openvins --aegis path/to/pixel_adaptive.csv --openvins path/to/poseimu.tum --output /tmp/openvins.json
```
For OpenVINS record source SHA, configuration, ROS bag provenance, time convention, initialization, failures and raw trajectory. Use the same stereo/IMU stream and evaluation interval; aligned scores are retrospective, not online accuracy. External method execution, robust calibration, additional independent recordings, map rebuilding and true VIO+LiDAR integration remain pending.

## Executable upstream OpenVINS replay (2026-12-17)
The new [workflow](../../.github/workflows/map-integrity-openvins.yml) builds pinned upstream OpenVINS commit `69488123ed9362dd44b6f28e7f4680abbff1442b` separately in ROS 2 Jazzy, converts the exact recorded EuRoC source to MCAP without a ground-truth topic, remaps official sensor topics, records `/ov_msckf/poseimu`, and compares each AEGIS backend at shared timestamps with SE(3) alignment. OpenVINS uses its own default initialization and calibration settings; AEGIS uses initial reference pose/velocity and skips 100 pairs. Thus this is a retrospective development comparison, NOT matched initialization or a leaderboard reproduction. Report association rates, runtime logs, failures, version and configurations. The ROS 2 Jazzy build, playback completeness, time convention and outputs must be verified before claims. No numerical OpenVINS results are yet available.

The first Jazzy build failed on legacy image_transport headers. The retry uses a minimal include-compatibility patch (see openvins_jazzy_headers.py and upstream PR #500), not byte-identical upstream code; estimator mathematics remains unchanged. See results/DOMAIN_ADAPTIVE_AUDIT.md for provenance. Build/replay not yet verified.
