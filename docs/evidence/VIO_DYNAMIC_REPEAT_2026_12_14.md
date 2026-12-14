# Native dynamic VIO navigation: repeatability and occlusion

The original three independent runs of [workflow 49300610823](https://github.com/PanagiotaGr/aegis-vio/actions/runs/49300610823) used the same enriched world, structureless VIO odometry as sole odometry source, live SLAM Toolbox mapping, Nav2 and the active VIO/LiDAR guard. Two passed all existing mission checks. The remaining one aborted; retain all three.

| Trial | Goal error (m) | Minimum sampled moving clearance (m) | Accepted visual updates | Result |
|---|---:|---:|---:|---|
| 1 | .136507 | .191955 | 249 | succeeded |
| 2 | 2.040333 | .185330 | 135 | aborted |
| 3 | .155375 | .106470 | 247 | succeeded |

These are single-scene repeats, not a population reliability estimate. The two successful results are the first combined VIO-only dynamic navigation evidence. The failed trial had no IMU continuity exception during the mission. The independent Gazebo reference trajectory stopped at x=1.266238, y=1.814125 m, yaw=-.916512 rad; the obstacle finished at x=1.700057, y=1.349796 m. The original MCAP camera frames show the red cylinder occupying most of the view at 30, 40 and 60 simulated seconds, and the left frontend count became zero while the right retained 131 keypoints. The risk reached 1 and motion stopped. This is a persistent visual occlusion, not proof of a camera transport failure.

Original artifacts: [trial 1](https://github.com/PanagiotaGr/aegis-vio/actions/runs/49300610823/artifacts/16758072455), [trial 2](https://github.com/PanagiotaGr/aegis-vio/actions/runs/49300610823/artifacts/16759856763), [trial 3](https://github.com/PanagiotaGr/aegis-vio/actions/runs/49300610823/artifacts/16758891894).

## New comparison

Preserve the original park scenario. The alternative retreat scenario issues the same +0.25 m/s lateral command during the first 12 simulated seconds after Nav2 goal acceptance. After a fixed 10-second pause the obstacle receives +0.25 m/s in x for seven seconds, then stops. Motion is time-scheduled independently of ground truth and robot feedback; the actual position is recorded. Require the previous goal, map, clearance and crossing checks and at least 1 m measured x retreat after the full schedule. This is a different environmental intervention, not an algorithmic fix to permanent occlusion. No risk thresholds are relaxed and no wheel/ground-truth fallback is added.

The report separately measures loss episodes (less than eight triangulated landmarks for at least 0.5 s), high risk, a zero command, return of landmarks and later nonzero command. A mission without observed loss is not evidence of recovery. These sampled diagnostics are not formal causal or safety certification. A failed trial is retained. Six new CI jobs compare park and retreat, three each. Results pending.

```bash
bash scripts/run_dynamic_navigation.sh vio true structureless enriched park
bash scripts/run_dynamic_navigation.sh vio true structureless enriched retreat
```
