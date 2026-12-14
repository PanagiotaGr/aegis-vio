from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from pathlib import Path


def generate_launch_description():
    root = Path(get_package_share_directory("aegis_vio_ros"))
    dropout = ParameterValue(LaunchConfiguration("dropout"), value_type=bool)
    return LaunchDescription([
        DeclareLaunchArgument("dropout", default_value="true"),
        DeclareLaunchArgument("backend", default_value="chained"),
        ExecuteProcess(cmd=["gz", "sim", "-s", "-r", "--headless-rendering",
                            str(root / "worlds/aegis_lab.sdf")], output="screen"),
        Node(package="ros_gz_bridge", executable="parameter_bridge",
             parameters=[{"config_file": str(root / "config/bridge.yaml")}], output="screen"),
        Node(package="aegis_vio_ros", executable="estimator",
             parameters=[{"use_sim_time": True, "dropout": dropout,
                          "backend": LaunchConfiguration("backend")}], output="screen"),
        Node(package="aegis_vio_ros", executable="guard",
             parameters=[{"use_sim_time": True}], output="screen"),
    ])
