# Native simulation evidence — 2026-12-14

## Successful enriched-scene validation

[Workflow 49313129552](https://github.com/PanagiotaGr/aegis-vio/actions/runs/49313129552), head d2d1ae1, completed all seven jobs (six autonomous missions plus a separate GUI demo). Original mission, trajectory association, recovery when applicable and shutdown-log checks passed. The native MCAP evaluator reported the following:

| Scenario | Goal error (m) | Absolute XY RMSE (m) | Yaw RMSE (deg) | Paired samples |
|---|---:|---:|---:|---:|
| Baseline | .153953 | .126710 | 2.563 | 645 |
| Dropout 2 s | .153709 | .080440 | 1.351 | 627 |
| Dropout 3 s | .158370 | .074587 | 1.083 | 642 |
| Dynamic 1 | .122379 | .364126 | 18.000 | 988 |
| Dynamic 2 | .148692 | .299250 | 9.927 | 1006 |
| Dynamic 3 | .145174 | .183105 | 4.290 | 874 |

[Desktop workflow 49313886012](https://github.com/PanagiotaGr/aegis-vio/actions/runs/49313886012), head 19a0f00, completed both missions; mission, trajectory, GUI and video checks passed, as did the recovery check for its applicable trial. Dynamic XY RMSE .310486 m, yaw RMSE 12.489 deg; recovery XY RMSE .142314 m, yaw RMSE 4.621 deg. Videos and MCAP are in [dynamic ZIP](https://github.com/PanagiotaGr/aegis-vio/actions/runs/49313886012/artifacts/16768240877) and [recovery ZIP](https://github.com/PanagiotaGr/aegis-vio/actions/runs/49313886012/artifacts/16768940777). Video checks are automated; no independent visual inspection is claimed.

## Preserved failures and corrective work

- [Sparse SLAM matrix](https://github.com/PanagiotaGr/aegis-vio/actions/runs/49313928936): both gated missions timed out with zero accepted updates and no meaningful translation. Ungated wheel run passed.
- [Sparse dynamic wheel matrix](https://github.com/PanagiotaGr/aegis-vio/actions/runs/49313928857): gated run timed out with zero accepted updates; ungated run passed.
- [Known-map matrix](https://github.com/PanagiotaGr/aegis-vio/actions/runs/49313146106): both gated cases failed; both ungated cases passed. One gated log also shows invalid-context wait-set teardown.
- [Independent enriched dynamic repeat](https://github.com/PanagiotaGr/aegis-vio/actions/runs/49313146205): two passes, trial 3 aborted with 2.027 m goal error, 133 updates. Separate [earlier trial](https://github.com/PanagiotaGr/aegis-vio/actions/runs/49310147781/job/151725187008) reached goal but failed sampled planned clearance (-.208 m). These are different failure modes; their root causes remain open.

The positive gated matrices now explicitly use the enriched visual world and structureless backend, as in successful trials; this is a changed experimental condition, not retroactive repair of sparse-world results. The original sparse protocols are still runnable via existing scripts with their original arguments. No collision geometry, guard thresholds or acceptance criteria were weakened. Per-plan coordinates and timestamps for minimum clearance are exported for diagnosis; this does not establish a correct map-to-ground-truth transform. New results remain pending. A broader reliability claim, safe motion in featureless worlds, and physical robot validation are not established.

## Additional independent park/retreat comparison

[Workflow 49313929095](https://github.com/PanagiotaGr/aegis-vio/actions/runs/49313929095), head 19a0f00: park 1/3 and retreat 3/3 passed. Park failures reached the goal but had sampled planned clearance -0.2032 m and -0.1914 m, while sampled physical static clearance remained positive. Retreat trials had positive sampled moving clearances 0.1542–0.3333 m and no observed sustained visual loss, so this is not evidence that retreat restores vision after an actual loss. Preserve both conditions, do not infer a causal advantage from three trials.

New diagnostics export every plan point with the recent received global costmap cell value (unknown -1, outside -2, absent if unmatched/stale). This is an offline comparison in the declared map frame, not footprint clearance or synchronized world-frame validation. Both costmaps are recorded to MCAP for further analysis, including failed missions when the recorder finalizes. Existing pass criteria unchanged.
