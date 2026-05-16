from launch import LaunchDescription
from launch_ros.actions import Node
from launch.substitutions import PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare

def generate_launch_description():
    return LaunchDescription([
        Node(
            package="slam_toolbox",
            executable="sync_slam_toolbox_node",
            name="slam_toolbox",
            output="screen",
            parameters=["/home/aarav/abros_ws/src/ab_bringup/config/slam.yaml"],
            # optional while debugging:
            respawn=False,  # set True later if you want auto-restart on crash
            arguments=["--ros-args", "--log-level", "warn"]
        )
    ])
