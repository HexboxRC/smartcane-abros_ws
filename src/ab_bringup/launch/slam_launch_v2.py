"""
slam_launch_v2.py
=================
Changes from v1:
  - sync_slam_toolbox_node → async_slam_toolbox_node
    sync blocks the entire ROS executor while processing each scan.
    On Pi4 with Nav2 + detection running simultaneously this causes
    TF timeouts, controller missed-rate warnings, and audio stutter.
    async processes scans in a background thread — same map quality,
    much better overall system responsiveness.

  - Hardcoded path → FindPackageShare
    v1: parameters=["/home/aarav/abros_ws/src/ab_bringup/config/slam.yaml"]
    v2: parameters=[PathJoinSubstitution([FindPackageShare('ab_bringup'), 'config', 'slam.yaml'])]
    The v1 path breaks if the workspace is not at ~/abros_ws or if launched
    from a different user. FindPackageShare resolves correctly after colcon build.
"""

from launch import LaunchDescription
from launch_ros.actions import Node
from launch.substitutions import PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    slam_cfg = PathJoinSubstitution(
        [FindPackageShare('ab_bringup'), 'config', 'slam_v2.yaml']
    )

    return LaunchDescription([
        Node(
            package='slam_toolbox',
            executable='async_slam_toolbox_node',   # async — required for Pi4
            name='slam_toolbox',
            output='screen',
            parameters=[slam_cfg],
            respawn=False,
            arguments=['--ros-args', '--log-level', 'warn'],
        )
    ])