"""
ab_object_detection/launch/detector.launch.py

Launches the MobileNetSSD camera object detection node.

Usage:
  ros2 launch ab_object_detection detector.launch.py
"""

from launch import LaunchDescription
from launch_ros.actions import Node
from launch.substitutions import PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    cfg = PathJoinSubstitution(
        [FindPackageShare('ab_object_detection'), 'config', 'detector.yaml']
    )

    return LaunchDescription([
        Node(
            package='ab_object_detection',
            executable='detector_node',
            name='detector_node',
            output='screen',
            parameters=[cfg],
            arguments=['--ros-args', '--log-level', 'warn'],
        )
    ])