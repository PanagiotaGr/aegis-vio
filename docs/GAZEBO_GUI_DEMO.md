# Native Gazebo desktop recording

Unlike the sensor-camera montage, this experiment records the actual Gazebo
Sim graphical interface and a real ROS 2 terminal on an X11 display. A paused
Gazebo server and the GUI client share the Gazebo transport partition, then
the world is unpaused via its native control service. ROS 2 nodes use actual
simulation topics. No mock desktop or generated scene is substituted.

```bash
sudo apt install xvfb xauth openbox wmctrl xterm fonts-dejavu-core libxcb-cursor0
bash scripts/run_gui_demo.sh
```

Install the remaining dependencies listed in the [native video protocol](NATIVE_DEMO.md).
The output includes actual X11 video, a poster, the real window inventory,
telemetry, process logs and a report. GUI capture uses wall-clock time.
Successful publication requires integration checks, matching revision and media hashes.
This is a low-speed command-guard experiment, not validated Nav2 navigation.
