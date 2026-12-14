# Paired actual Gazebo recording replay

Source [run 49256059295](https://github.com/PanagiotaGr/aegis-vio/actions/runs/49256059295),
[artifact 16737847365](https://github.com/PanagiotaGr/aegis-vio/actions/runs/49256059295/artifacts/16737847365).
The previous live smoke completed, but the workflow was cancelled during
cleanup; the MCAP is incomplete. Only a bounded prefix was used, not a
claim of complete bag integrity. The first 13 simulator seconds yielded
131 stereo pairs, 1301 IMU records, 382 GT and 650 wheel odometry records.
All estimator source files used in the replay were locally reconstructed
and verified to match the Git blob hashes listed in the evidence JSON.

```bash
python scripts/extract_gazebo_recording.py --archive gazebo-native-49256059295.zip --output results/gazebo_replay
OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 python scripts/replay_gazebo_recording.py --root results/gazebo_replay
```

The reproducibility scripts are cleaned-up versions of the locally executed
analysis scripts. The extraction is specific to this archive, including
its SHA256, uncompressed MCAP chunks, and original message layout.
Compare 122 common camera timestamps from 0.8 to 12.9 s, excluding the
ground backend's startup interval. Reapply the original 5–7 s dropout
relative to the first IMU stamp. Use known initial spawn pose, not GT
correction; GT is offline only. Wheel baseline adds the known 0.15 m
initial z offset to its planar pose. No alignment is fitted.

| Backend | ATE RMSE (m) | Final error (m) |
|---|---:|---:|
| chained_fixed | 2.672489 | 7.057708 |
| chained_adaptive | 2.565828 | 6.809789 |
| structureless_fixed | 4.916946 | 13.088913 |
| structureless_adaptive | 4.837084 | 12.885409 |
| ground_adaptive | 2.687139 | 9.015869 |
| wheel | 0.037816 | 0.049761 |
| stationary | 0.745661 | 0.909616 |

Both new VIO approaches are worse than chained adaptive on this recording.
Wheel odometry is substantially better, and a stationary baseline beats
all VIO variants. Ground constraints were accepted 38 times and rejected
84 times. The next valid scientific step is debugging association and
inertial observability, rather than tuning on this one sequence and claiming
generalization. This is a fixed-input retrospective replay, not a new
closed-loop Gazebo experiment or navigation safety evaluation.
