# Usage

## Check EuRoC loading

```bash
python scripts/run_euroc.py --sequence datasets/euroc/MH_01_easy
```

## Evaluate trajectory CSV

```bash
python scripts/evaluate_results.py --csv results/trajectory.csv
```

## ROS2 package

The ROS2 workspace is located in:

```text
ros2_ws/src/aegis_vio_ros/
```

Build the package from the workspace root before launching a node:

```bash
cd ros2_ws
colcon build --packages-select aegis_vio_ros
source install/setup.bash
ros2 launch aegis_vio_ros gazebo.launch.py
```

The ROS2 nodes are integration scaffolds for the research modules and Gazebo sensors.
