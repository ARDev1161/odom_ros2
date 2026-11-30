from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import LifecycleNode
from launch_ros.substitutions import FindPackageShare

def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('params', default_value=PathJoinSubstitution([FindPackageShare('odom_ros2'), 'config', 'planar.yaml'])),
        LifecycleNode(package='odom_ros2', executable='odom_node', name='odom', namespace='', output='screen',
                      parameters=[LaunchConfiguration('params')]),
    ])
