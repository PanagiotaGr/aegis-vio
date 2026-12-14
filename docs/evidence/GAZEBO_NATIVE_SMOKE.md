# Verified native ROS 2 / Gazebo integration reports

Two actual Gazebo experiments completed their smoke checks. The overall
workflows were cancelled after the JSON report was printed, so neither is
a successful end-to-end CI result. The artifact listings and completed job
logs provide evidence of actual sensor traffic, visual updates, motion
and zero commands during the injected dropout. A zero command is not a
measured stopping distance, and the large unaligned ATE is a clear failure
of localization accuracy for these trajectories.

| Run | Camera L/R | IMU | Updates | GT displacement (m) | ATE (m) | Halt during dropout |
|---|---:|---:|---:|---:|---:|---|
| [49255433011](https://github.com/PanagiotaGr/aegis-vio/actions/runs/49255433011) | 131/129 | 1281 | 46 | 0.912 | 8.116 | true |
| [49256059295](https://github.com/PanagiotaGr/aegis-vio/actions/runs/49256059295) | 129/129 | 1288 | 46 | 0.910 | 3.576 | true |

The original derived artifacts are linked in the accompanying JSON; they
are subject to GitHub retention. Do not claim validated navigation or a
complete CI pass. Subsequent workflows must verify clean shutdown and
finalized bag integrity separately.
