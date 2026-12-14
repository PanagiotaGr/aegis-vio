# Independent analysis of actual Gazebo recording

Source: [run 49256059295](https://github.com/PanagiotaGr/aegis-vio/actions/runs/49256059295),
[original artifact 16737847365](https://github.com/PanagiotaGr/aegis-vio/actions/runs/49256059295/artifacts/16737847365).
The artifact was downloaded and its recorded CSVs and bounded MCAP prefix
were analyzed independently. The matching left/right 320x240 RGB camera
messages were decoded from actual ROS CDR payloads at simulated timestamp
4,000,000 ns. The complete bag was not extracted because its uncompressed
MCAP entry is 6,842,515,456 bytes and metadata.yaml is absent. This is
evidence of an incomplete recording, not a valid complete bag.

The 240 associated estimator samples reproduce the reported unaligned ATE
3.5758616465 m. Final position error: 9.6108547012 m. Axis RMSE x/y/z:
2.6277025737 / 0.7244877981 / 2.3145373467 m. Actual displacement: 0.9096156533 m.
First observed active dropout: 5.932 s; first subsequent high-risk sample:
6.254 s; first zero linear and angular command during dropout: 6.292 s.
The corresponding delays are 0.322 s and 0.360 s in simulator time, and
GT displacement from first active dropout observation to first zero command
is 0.0591485879 m (linearly interpolated). These are observation-to-command
metrics, not exact sensor failure onset or physical stopping distance.

The supervisor now bounds the recording and checks metadata, MCAP leading
and trailing magic and ros2 bag info. It cannot retroactively repair the old
bag. New CI jobs completed before reporting steps/logs; the latest retry of
Nav2 failed in 6 seconds with no artifact. The underlying runner/account
cause cannot be verified from the accessible API. No new successful
simulation is claimed.
