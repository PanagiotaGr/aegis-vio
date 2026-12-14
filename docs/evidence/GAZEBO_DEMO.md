# Recorded ROS 2 / Gazebo demo media

- Source run: [49256059295](https://github.com/PanagiotaGr/aegis-vio/actions/runs/49256059295)
- Source artifact: [16737847365](https://github.com/PanagiotaGr/aegis-vio/actions/runs/49256059295/artifacts/16737847365)
- Source archive SHA-256: `b6bbfb380cac01d7dc109b84eecc4faf61a7166e608abca789aec54e2d02427d`
- The bounded MCAP prefix contained 131 timestamp-paired stereo frames through simulator time 13.0 s, 1,301 IMU samples, 382 ground-truth and 650 wheel-odometry messages. These are prefix extraction counts, distinct from smoke-recorder counts.
- `assets/readme/ros2_gazebo_recorded.gif` is a compact five-frame grayscale preview from actual stereo pairs at approximately 0, 3, 6.4, 8 and 13 s. The images are resized to 64 × 48 pixels each; R and v are the latest recorded risk and linear command at each frame. A star denotes an observed active visual dropout. Frame durations represent elapsed recording time with a short end hold. Before the first risk observation the display uses the guard's initial risk default of 1.
- `assets/readme/gazebo_recorded_diagnostics.svg` displays decimated samples (every eighth estimator row for position error and trajectory, every twelfth GT row, 0.25 s previous-sample risk/command values). It is a chart of measured values, not a simulator screen capture.
- The smoke report recorded 240 associated estimates, 3.5758616465 m unaligned ATE RMSE, 0.9096156533 m true displacement, and a zero command 0.360 s after the first observed active dropout. That is not a stopping-distance measurement. The smoke checks passed but overall CI was cancelled; MCAP lacks finalized metadata. No new live run or successful Nav2 navigation is claimed.
- The original full-resolution 720p dashboard MP4 was also rendered from the extracted frames and recorded CSVs as a separate user-deliverable file. The compact GIF and SVG are the repository-hosted README media.

The camera images are real simulator-rendered measurements, converted to grayscale for this presentation. Ground truth is offline evaluation only. The visual dropout disables estimator camera processing; the simulated camera topics remain present in the recording.
