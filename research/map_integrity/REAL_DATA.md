# Real recorded sensor evaluation

No new results are claimed until the workflow and reports are retrieved and audited. No synthetic data or simulated fallback is used by this workflow.

## EuRoC: actual stereo + IMU, pose-only
Reuse the repository's pinned ASL dataset mirror and acquisition SHA-256 manifests. Calibrate on Vicon Room 1 sequences V1_01_easy and V1_02_medium, evaluate on Machine Hall MH_01_easy and MH_04_difficult, full remainder after fixed 100-pair startup skip. The project already explored some of these recordings; this is a frozen analysis split, not a claim that the data have never been seen. Run all four current backends (fixed/adaptive chained and fixed/adaptive structureless). Initial pose and velocity use ground truth only at initialization; later reference is evaluation-only. Report ATE, RPE increment, NEES, NIS, selective ATE/risk coverage, all failures. The calibration module fits a descriptive covariance inflation on calibration recordings only. This experiment has no LiDAR and cannot validate map protection.

## KITTI: actual synchronized stereo images and Velodyne
Source: https://www.cvlibs.net/datasets/kitti/raw_data.php ; Geiger, Lenz, Stiller, Urtasun, Vision meets Robotics: The KITTI Dataset, IJRR 2013. CC BY-NC-SA 3.0. Use the first 60 synchronized frames of 2011_09_26 drives 0005 (calibration), 0014 and 0052 (evaluation). This is a small development pilot, not the official benchmark or a cross-environment claim. Download only from the public official distribution endpoint; if it is inaccessible, fail explicitly and use a legally acquired local prefix instead. No access-control bypass. Retain source URLs and member hashes; do not redistribute images or point clouds. Timestamp association uses the official synchronized frame indices. Stereo VO uses the existing ORB/PnP front end and real rectified calibration, LiDAR/body transform, and reference OXTS pose. There is NO IMU integration in this KITTI pilot. Only initial pose aligns world coordinates. Reference OXTS is used solely for offline evaluation and scale fitting on the designated calibration drive.

The real LiDAR endpoint 3D voxel map uses a fixed resolution, real returns and the same scans transformed by reference poses for comparison. This is a relative reference map, not an independent surveyed occupancy map; no claims about free space, collision safety or physical navigation. The risk proxy is an uncalibrated heuristic from inlier ratio, elapsed frames and stale estimates; scale fitted on the calibration drive and tested separately. Compare always, health, spatial hard gating and soft weighting over fixed threshold sweep, and report map completeness versus unmatched voxels. No artificial faults, oracle historical corrections or reintegration claims. Real quarantine/recovery requires independently estimated historical pose and separate validation; OpenVINS integration, true uncertainty-aware 3D occupancy, independent real map reference and physical trials remain future milestones.

## Execute
Use the GitHub Actions workflow Real-data map integrity research or locally from root after installing dependencies:
```bash
python -m pip install -e '.[research]' pykitti
python -m research.map_integrity.real_kitti --root /tmp/kitti --output /tmp/kitti_report.json
```
If official acquisition fails, acquire the data legitimately from KITTI and supply a local prefix with the exact required 60 synchronized frames per drive using --local. The local mode does not certify provenance.

Earlier real data evidence (not a new experiment): [December 14 real results](../../docs/evidence/REAL_DATA_RESULTS_2026_12_14.md). Preserve previous failures. No simulation results may be used as evidence in the real-data study.
