from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    root = Path(get_package_share_directory("aegis_vio_ros"))
    params = str(root / "config/nav2_lab.yaml")
    sim = {"use_sim_time": True}
    # Separate launch for live mapping: no saved map or AMCL process.
    command_remap = [("cmd_vel", "/aegis/requested_cmd_vel")]
    return LaunchDescription([
        DeclareLaunchArgument("require_vio", default_value="true"),
        DeclareLaunchArgument("odom_source", default_value="wheel"),
        DeclareLaunchArgument("slam_health_gate", default_value="false"),
        DeclareLaunchArgument("backend", default_value="ground"),
        DeclareLaunchArgument("dropout", default_value="false"),
        DeclareLaunchArgument("dropout_start_s", default_value="5.0"),
        DeclareLaunchArgument("dropout_duration_s", default_value="2.0"),
        DeclareLaunchArgument("world", default_value=str(root / "worlds/aegis_nav_lab.sdf")),
        DeclareLaunchArgument("gui", default_value="false"),
        DeclareLaunchArgument("rviz", default_value="false"),
        ExecuteProcess(cmd=["gz", "sim", "-s", "-r", "--headless-rendering",
                            LaunchConfiguration("world")], output="screen"),
        ExecuteProcess(cmd=["gz", "sim", "-g"], condition=IfCondition(LaunchConfiguration("gui")),
                       additional_env={"QT_QPA_PLATFORM": "xcb"}, output="screen"),
        Node(package="rviz2", executable="rviz2", name="rviz2", parameters=[sim],
             arguments=["-d", str(root / "config/nav2_lab.rviz")],
             additional_env={"QT_QPA_PLATFORM": "xcb"},
             condition=IfCondition(LaunchConfiguration("rviz"))),
        Node(package="ros_gz_bridge", executable="parameter_bridge",
             parameters=[{"config_file": str(root / "config/bridge_nav.yaml")}]),
        Node(package="aegis_vio_ros", executable="nav_relay", parameters=[sim, {"odom_source": LaunchConfiguration("odom_source"),
                                      "slam_health_gate": ParameterValue(LaunchConfiguration("slam_health_gate"), value_type=bool)}]),
        Node(package="aegis_vio_ros", executable="estimator",
             parameters=[sim, {"dropout": ParameterValue(LaunchConfiguration("dropout"), value_type=bool),
                               "dropout_start_s": ParameterValue(LaunchConfiguration("dropout_start_s"), value_type=float),
                               "dropout_duration_s": ParameterValue(LaunchConfiguration("dropout_duration_s"), value_type=float),
                               "backend": LaunchConfiguration("backend")}]),
        Node(package="aegis_vio_ros", executable="nav_guard",
             parameters=[sim, {"require_vio": ParameterValue(
                 LaunchConfiguration("require_vio"), value_type=bool)}]),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(
            str(Path(get_package_share_directory("slam_toolbox")) / "launch/online_async_launch.py")),
            launch_arguments={"use_sim_time": "true", "slam_params_file": str(root / "config/slam_lab.yaml")}.items()),
        Node(package="nav2_planner", executable="planner_server", name="planner_server",
             parameters=[params]),
        Node(package="nav2_controller", executable="controller_server", name="controller_server",
             parameters=[params], remappings=command_remap),
        Node(package="nav2_behaviors", executable="behavior_server", name="behavior_server",
             parameters=[params], remappings=command_remap),
        Node(package="nav2_bt_navigator", executable="bt_navigator", name="bt_navigator",
             parameters=[params]),
        Node(package="nav2_lifecycle_manager", executable="lifecycle_manager",
             name="lifecycle_manager_navigation", parameters=[sim, {
                 "autostart": True, "node_names": ["planner_server", "controller_server",
                                                  "behavior_server", "bt_navigator"]}]),
    ])
