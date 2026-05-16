from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from launch.substitutions import PathJoinSubstitution

def generate_launch_description():
    map_yaml = LaunchConfiguration('map')
    params   = LaunchConfiguration('params_file')

    return LaunchDescription([
        DeclareLaunchArgument(
            'map',
            default_value='/home/aarav/ab_maps/test_map.yaml',
            description='Full path to map YAML (static map for localization)'
        ),
        DeclareLaunchArgument(
            'params_file',
            default_value=PathJoinSubstitution([FindPackageShare('ab_bringup'), 'config', 'nav2_params.yaml']),
            description='Nav2 parameters file'
        ),

        # Map server (static map)
        Node(
            package='nav2_map_server',
            executable='map_server',
            name='map_server',
            output='screen',
            parameters=[{'yaml_filename': map_yaml, 'use_sim_time': False}],
        ),

        # AMCL (publishes map->odom)
        Node(
            package='nav2_amcl',
            executable='amcl',
            name='amcl',
            output='screen',
            parameters=[params],
        ),

        # Nav2 core servers
        Node(package='nav2_controller', executable='controller_server',
             name='controller_server', output='screen', parameters=[params]),
        Node(package='nav2_planner', executable='planner_server',
             name='planner_server', output='screen', parameters=[params]),
        Node(package='nav2_smoother', executable='smoother_server',
             name='smoother_server', output='screen', parameters=[params]),
        Node(package='nav2_behaviors', executable='behavior_server',
             name='behavior_server', output='screen', parameters=[params]),
        Node(package='nav2_bt_navigator', executable='bt_navigator',
             name='bt_navigator', output='screen', parameters=[params]),
        Node(package='nav2_waypoint_follower', executable='waypoint_follower',
             name='waypoint_follower', output='screen', parameters=[params]),

        # Lifecycle manager to bring Nav2 nodes up automatically
        Node(
            package='nav2_lifecycle_manager',
            executable='lifecycle_manager',
            name='lifecycle_manager_navigation',
            output='screen',
            parameters=[{
                'use_sim_time': False,
                'autostart': True,
                'node_names': [
                    'map_server', 'amcl',
                    'controller_server', 'planner_server',
                    'smoother_server', 'behavior_server',
                    'bt_navigator', 'waypoint_follower'
                ],
            }],
        ),
    ])
