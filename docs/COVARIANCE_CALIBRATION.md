# Real-sequence covariance calibration protocol

The verified V1_02 development subset had mean 3D position NEES 2572 (fixed)
and 1711 (adaptive), versus an ideal expected value of 3. This points to
substantial mismatch between reported covariance and realized error; chained
VO position observations are correlated and the filter ignores that correlation.

Freeze the protocol before seeing the new runs:

- V1_01_easy: calibration only.
- V1_02_medium: development (prior subset already examined).
- V1_03_difficult: held-out same-room sequence.
- Each replay skips the first 100 common pairs, then uses all remaining pairs.
- The pinned mirror supplies actual archives; V1_02 has an independently
  reported expected SHA-256, V1_01 and V1_03 record observed SHA-256 and verify
  ZIP member CRCs. These are not ETH-published checksums.
- Initial GT pose and velocity only; offline GT evaluation thereafter.

For each method fit s=max(1, empirical 95th percentile of calibration NEES /
chi-square_3(0.95)). Report P_report=s P_position. Keep s frozen across
development and held-out sequences. Report 50/90/95/99% empirical ellipsoid
coverage, raw and scaled NEES, and unchanged trajectory metrics. No refitting
on held-out data, no correction of trajectories and no fitted alignment.
This calibration does not alter filtering, runtime risk or control decisions.
Samples are correlated; this is descriptive coverage, not a confidence guarantee
or a claim of calibrated full-state covariance. The test is in the same room;
future Machine Hall and TUM-VI tests remain necessary.

Run the workflow Real EuRoC covariance calibration, or download/replay each
sequence with scripts/download_euroc_room1.py and
scripts/run_euroc_stereo_inertial.py, then use
`python scripts/report_covariance_calibration.py --root results/euroc --output results/calibration`.
