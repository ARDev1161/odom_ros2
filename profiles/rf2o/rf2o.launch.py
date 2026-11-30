"""Optional separate-process RF2O profile. No automatic activation or calibration defaults."""
from pathlib import Path
from ament_index_python.packages import get_package_prefix
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import LifecycleNode, Node

def start(context):
    wrapper=LaunchConfiguration("odom_params").perform(context)
    producer=LaunchConfiguration("rf2o_params").perform(context)
    if not Path(wrapper).is_file() or not Path(producer).is_file():
        raise RuntimeError("Both explicit parameter files must exist")
    exe=Path(get_package_prefix("rf2o_laser_odometry"))/"lib/rf2o_laser_odometry/rf2o_relative_node"
    if not exe.is_file():
        raise RuntimeError("Source installed pinned RF2O relative producer first")
    return [
        LifecycleNode(package="odom_ros2", executable="odom_node", name="odom",namespace="",output="screen",parameters=[wrapper]),
        Node(package="rf2o_laser_odometry",executable="rf2o_relative_node",name="rf2o_relative",namespace="",output="screen",parameters=[producer]),
    ]

def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("odom_params",description="Explicit graph backend and sources YAML"),
        DeclareLaunchArgument("rf2o_params",description="Explicit validated calibration and producer YAML"),
        OpaqueFunction(function=start),
    ])
