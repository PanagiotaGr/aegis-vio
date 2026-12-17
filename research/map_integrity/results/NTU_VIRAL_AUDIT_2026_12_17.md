# Completed NTU VIRAL eee_03 raw-sensor audit — 2026-12-17

Actual [branch run 50025355504](https://github.com/PanagiotaGr/aegis-vio/actions/runs/50025355504), source 1c5c24278590e8318ec692c3fd10c92893b495a0. Downloaded [artifact 17102012007](https://github.com/PanagiotaGr/aegis-vio/actions/runs/50025355504/artifacts/17102012007); original audit.json SHA256 a52fe52d617613bf3b335890853e3e52c1997aaa34a04d80c996e2312f06e581. Archive SHA256 c842b269cbc9c31788b22095d49e49814499769ef22df9a0728c9e7f2a0f8b94 matches pinned published checksum. ROS bag size 4261528188 bytes; SHA256 1539fdbe89487ffdff543afad9e58971c4334c679d474cbdfc3bd378d31507c8. ROSbags 0.10.11. All eight required topics present with expected message types; zero non-increasing header timestamps per topic.

| Stream | Count | Span-average Hz (N-1)/duration | Median interval ms | Max gap ms |
|---|---:|---:|---:|---:|
| Left camera | 1813 | 9.997 | 100.030 | 100.805 |
| Right camera | 1813 | 9.997 | 100.033 | 101.149 |
| VectorNav | 70475 | 388.615 | 5.061 | 16.765 |
| Horizontal LiDAR | 1814 | 10.001 | 103.054 | 108.217 |
| Vertical LiDAR | 1813 | 10.000 | 103.049 | 108.719 |
| Horizontal LiDAR IMU | 18135 | 99.994 | 10.002 | 16.561 |
| Vertical LiDAR IMU | 18135 | 99.993 | 10.002 | 18.337 |
| Leica | 2990 | 19.827 | 50.011 | 117.096 |

All 1813 stereo pairs match at 3 ms tolerance; maximum absolute timestamp difference 0.445 ms. Both cameras mono8 752x480. Both LiDARs 1024x16, 48-byte point records with XYZ float32, t uint32, ring uint8, intensity, reflectivity, ambient, range. No point timing units or deskew verification yet. Common header time span of all streams 150.754163027 s. Leica starts ~28.7 s after first image; no orientation truth. A high span-average IMU rate and much longer median intersample interval indicate nonuniform timing; do not assume uniform IMU dt or infer cause without full interarrival distribution. Bag receipt minus header timestamps are logged; not physical sensor synchronization errors. Raw bags not committed.

Seven calibration YAMLs present. Their filenames, byte counts and CRCs are pinned in ntu_viral_calibration.py. A new calibration workflow downloads the exact archive, checks SHA256, extracts the seven known YAML files only, hashes each, and reports top-level keys and numerical properties of 4x4 matrix candidates, supporting OpenCV YAML tags. It does not infer frame directions or temporal offset signs from shapes. Three local software tests passed using tiny fixtures (not scientific sensor data). Real calibration extraction results pending. Official documentation https://ntu-aris.github.io/ntu_viral_dataset/sensors_and_usage.html and https://ntu-aris.github.io/ntu_viral_dataset/evaluation_tutorial.html. Future prism evaluation must use estimator orientation and the documented lever arm, no ground-truth orientation initialization.

Calibration extraction subsequently passed (50026616261); see [calibration verification](NTU_VIRAL_CALIBRATION_2026_12_17.md) for the duplicate gyro_std blocker.
