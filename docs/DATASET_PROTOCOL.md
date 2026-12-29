# Dataset acquisition and evidence protocol

## EuRoC (first target)
Official archive: https://www.research-collection.ethz.ch/items/bcaf173e-5dac-484b-bc37-faf97a594f1f
DOI: 10.3929/ethz-b-000690084. The ETH collection now supplies grouped
archives (Machine Hall approximately 12 GB). Download the archive, extract
the ASL sequence MH_01_easy (not the ROS bag), and place it under
`datasets/euroc/MH_01_easy/mav0/`. If archives are nested, extract the inner
sequence ZIP too. Keep downloaded data outside Git; observe noncommercial
use restrictions and cite the original dataset.

```bash
python scripts/audit_euroc.py --sequence datasets/euroc/MH_01_easy --output results/euroc/MH_01_easy/audit.json
python scripts/run_euroc.py --sequence datasets/euroc/MH_01_easy
```

The audit checks timestamp order, image-file presence, stereo pairs, calibration
rigid transforms, and overlapping GT/IMU intervals. It is not a VIO benchmark.
Use integer nanoseconds until subtracting the time origin. Never use future
ground truth in an estimator; use only for initialization if explicitly
declared and for offline evaluation. Ground truth poses may require frame
conversion. Commit a manifest with exact sequence, checksums, parameters,
software revision, association policy, alignment, and actual output metrics.

## TUM-VI
https://cvg.cit.tum.de/data/datasets/visual-inertial-dataset
Start with room sequences, validate available GT intervals and use the correct
fisheye model. Do not extrapolate GT over long sequences. Adapter pending.

## UZH-FPV
https://fpv.ifi.uzh.ch/datasets/
Stress test with public ground truth only; some benchmark GT is withheld.
Adapter pending.

See configs/dataset_registry.yaml for a proposed sequence-level split. Keep
held-out sequences frozen and do not tune on test results.

## Camera front-end replay

```bash
python scripts/run_euroc_frontend.py --sequence datasets/euroc/MH_01_easy --output-dir results/euroc/MH_01_easy/frontend
```

This actually reads the left camera images, runs the existing ORB/RANSAC
front-end and records quality, feature counts and causal IMU timestamp
association. It does not estimate a trajectory or fuse visual/inertial
measurements. The generated-image fixture verifies the replay interface;
public dataset measurements remain pending until run on downloaded data.

## Real stereo/IMU development run

```bash
python -m pip install -e '.[research]'
python scripts/download_euroc_v102.py
python scripts/run_euroc_stereo_inertial.py --sequence datasets/euroc/V1_02_medium --skip-pairs 100 --max-pairs 600 --output-dir results/euroc/V1_02_medium
```

The pinned third-party archive/checksum are documented at
https://github.com/ucb-bar/xrsight (dataset and profiles). This SHA-256 is
not an independently published ETH checksum. The range download avoids the
whole 5.7 GB collection and may fail if the mirror does not support HTTP
ranges. Official data source: https://doi.org/10.3929/ethz-b-000690084.
Raw dataset images are not uploaded or committed. V1_02_medium is a
development sequence, not a held-out test. The 600-pair subset is only a
development run; omit limits for a full replay. Stereo VO triangulates
unknown landmarks; IMU propagation uses sample timestamps and calibrated
noise densities. Ground truth pose and velocity initialize the frame;
subsequent GT is offline only. VO position observations are temporally
correlated; heuristic R is not calibrated and no tight-coupling claim is made.
