from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    root = Path(get_package_share_directory("aegis_vio_ros"))
    params = str(root / "config/nav2_lab.yaml")
    sim = {"use_sim_time": True}
    return LaunchDescription([
        DeclareLaunchArgument("require_vio", default_value="true"),
        ExecuteProcess(cmd=["gz", "sim", "-s", "-r", "--headless-rendering",
                            str(root / "worlds/aegis_nav_lab.sdf")], output="screen"),
        Node(package="ros_gz_bridge", executable="parameter_bridge",
             parameters=[{"config_file": str(root / "config/bridge_nav.yaml")}]),
        Node(package="aegis_vio_ros", executable="nav_relay", parameters=[sim]),
        Node(package="aegis_vio_ros", executable="estimator",
             parameters=[sim, {"dropout": False}]),
        Node(package="aegis_vio_ros", executable="nav_guard",
             parameters=[sim, {"require_vio": ParameterValue(
                 LaunchConfiguration("require_vio"), value_type=bool)}]),
        Node(package="nav2_planner", executable="planner_server", name="planner_server",
             parameters=[params]),
        Node(package="nav2_controller", executable="controller_server", name="controller_server",
             parameters=[params], remappings=[("cmd_vel", "/aegis/requested_cmd_vel")]),
        Node(package="nav2_lifecycle_manager", executable="lifecycle_manager",
             name="lifecycle_manager_navigation", parameters=[sim, {
                 "autostart": True, "node_names": ["planner_server", "controller_server"]}]),
    ])
