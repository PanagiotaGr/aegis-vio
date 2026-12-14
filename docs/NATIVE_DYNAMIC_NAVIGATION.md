# Native dynamic obstacle experiment

This is Gazebo Harmonic physics, ROS 2 Jazzy, live SLAM Toolbox mapping and native Nav2 planner/controller. It does not use browser animation or a generated numerical trajectory as evidence. The crossing obstacle is a collidable cylinder (radius 0.20 m, mass 5 kg) commanded via the Gazebo VelocityControl system. It starts at (1.7,-1.5) m and receives a fixed +0.25 m/s lateral command for 12 simulated seconds beginning after the Nav2 goal is accepted. Actual obstacle motion may differ from the command because of physics; the evaluator checks recorded poses. Ground truth of both entities is available to the test harness and recorder only; the motion schedule does not depend on either ground truth, and Nav2 receives only its ordinary odometry, map and LiDAR topics.

The existing static box remains in the world. The dynamic case retains all original goal, static clearance and map acceptance thresholds, and additionally requires the complete timed crossing, at least 95% robot/obstacle pose association, measured lateral span >=2 m, crossing y=0, center separation <=1 m at least once, and nonnegative sampled circular clearance. This is sampled geometric evidence, not continuous collision certification. The obstacle's command and measured pose are recorded alongside camera, IMU, LiDAR, TF, map, commands and odometry in native MCAP.

Run on Ubuntu 24.04 with ROS 2 Jazzy, Gazebo Harmonic, Nav2, SLAM Toolbox and dependencies listed in the workflow:

```bash
bash scripts/run_dynamic_navigation.sh wheel false
bash scripts/run_dynamic_navigation.sh wheel true
```

The first trial retains the independent LiDAR guard but does not require VIO health. The second additionally requires the unchanged VIO gate. Neither result is assumed successful before its own report passes. To open native Gazebo and RViz interactively after building the workspace:

```bash
source /opt/ros/jazzy/setup.bash
source ros2_ws/install/setup.bash
export PYTHONPATH="$PWD:${PYTHONPATH:-}"
ros2 launch aegis_vio_ros dynamic_slam_lab.launch.py gui:=true rviz:=true require_vio:=false odom_source:=wheel
# In another terminal with the same environment:
ros2 run aegis_vio_ros slam_pilot --output results/dynamic/manual --slam --dynamic --use-amcl false --require-vio false --ros-args -p use_sim_time:=true
```

Actual recorded EuRoC datasets are a separate real-world VIO benchmark, not sensor readings from this simulated robot. Physical robot validation remains outside this simulation. The historical browser demo is not used to establish native results.
