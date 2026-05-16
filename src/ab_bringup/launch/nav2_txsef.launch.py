"""
nav2_txsef.launch.py
====================
Nav2 navigation stack for TXSEF live demo — NO pre-built map required.

Key difference from nav2.launch.py:
  nav2.launch.py      → bringup_launch.py   requires a map file + starts AMCL
  nav2_txsef.launch.py → navigation_launch.py  navigation only, no map/AMCL

SLAM Toolbox (slam_launch_v2.py) provides:
  • /map topic          (live-built occupancy grid)
  • map → odom TF       (localisation transform)

This file starts:
  controller_server, smoother_server, planner_server, route_server,
  behavior_server, bt_navigator, waypoint_follower, velocity_smoother,
  collision_monitor, lifecycle_manager_navigation
"""

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    nav2_bringup_dir = get_package_share_directory('nav2_bringup')

    use_sim_time = LaunchConfiguration('use_sim_time')
    params_file  = LaunchConfiguration('params_file')

    declare_use_sim_time = DeclareLaunchArgument(
        'use_sim_time',
        default_value='false',
        description='Use simulation clock if true'
    )

    declare_params_file = DeclareLaunchArgument(
        'params_file',
        default_value=PathJoinSubstitution(
            [FindPackageShare('ab_bringup'), 'config', 'nav2_params_v3b.yaml']
        ),
        description='Nav2 params — v3 is tuned for Pi4 + mecanum'
    )

    navigation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(nav2_bringup_dir, 'launch', 'navigation_launch.py')
        ),
        launch_arguments={
            'use_sim_time': use_sim_time,
            'params_file':  params_file,
            'autostart':    'true',
        }.items()
    )

    ld = LaunchDescription()
    ld.add_action(declare_use_sim_time)
    ld.add_action(declare_params_file)
    ld.add_action(navigation)
    return ld