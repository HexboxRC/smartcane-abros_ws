"""
nav_stack.launch.py
STARTUP SEQUENCE:
   0s  — HARDWARE  : motors, LiDAR, encoders, odom, EKF, joystick, IMU, ultrasonic
  10s  — SLAM      : async_slam_toolbox_node starts
  14s  — LIFECYCLE : ros2 lifecycle set /slam_toolbox configure
  16s  — LIFECYCLE : ros2 lifecycle set /slam_toolbox activate
  18s  — PERCEPTION: detector + fuser_v2
  25s  — NAV2      : navigation stack (SLAM map is active by now)
  
WHAT YOU SEE ON SCREEN (output=screen nodes only):
  - slam_toolbox  : "Registering sensor" confirms map building
  - cane_mvp_node : every wake word, query, TTS line, and nav goal
  Everything else → /home/aarav/.ros/log/  (ros2 launch --log-dir to find it)
"""

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    IncludeLaunchDescription,
    TimerAction,
    SetEnvironmentVariable,
    ExecuteProcess,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():

    nav2_pkg     = get_package_share_directory('nav2_bringup')
    desc_pkg     = get_package_share_directory('ab_description')

    
    slam_cfg    = PathJoinSubstitution([FindPackageShare('ab_bringup'), 'config', 'slam_v2.yaml'])
    ekf_cfg     = PathJoinSubstitution([FindPackageShare('ab_bringup'), 'config', 'ekf.yaml'])
    nav2_params = PathJoinSubstitution([FindPackageShare('ab_bringup'), 'config', 'nav2_params_v3g1.yaml'])

    return LaunchDescription([

        # ── Environment ───────────────────────────────────────────────────
        SetEnvironmentVariable('RCUTILS_LOGGING_SEVERITY', 'WARN'),
        SetEnvironmentVariable('PYTHONWARNINGS', 'ignore'),
        SetEnvironmentVariable('ROS_LOCALHOST_ONLY', '0'),

        # ═════════════════════════════════════════════════════════════════
        # STAGE 1 — 0s — HARDWARE
        # ═════════════════════════════════════════════════════════════════
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(desc_pkg, 'launch', 'description.launch.py')
            )
        ),

        Node(
            package='ab_control', executable='motor_tel_node_v2', name='motor_tel_ctrl',  # v3: motor_tel_node_v2
            output='log',
            arguments=['--ros-args', '--log-level', 'warn'],
            parameters=[{
                'addr1': 0x10, 'addr2': 0x0F,
                'max_speed': 300, 'max_lin': 0.6, 'max_strafe': 0.6, 'max_ang': 1.5,
                'deadband_lin': 0.03, 'deadband_strafe': 0.03, 'deadband_ang': 0.05,
                'expo_lin': 0.35, 'expo_strafe': 0.35, 'expo_ang': 0.35,
                'timeout': 0.30,
                'invert_fl': True, 'invert_fr': True, 'invert_br': False, 'invert_bl': False,
                'wheel_gains': [1.0, 1.0, 1.0, 1.0],
                'slew_per_tick': 100,
            }],
        ),

        Node(
            package='sllidar_ros2', executable='sllidar_node', name='rplidar',
            output='log',
            parameters=[{
                'channel_type': 'serial', 'serial_port': '/dev/rplidar',
                'serial_baudrate': 115200, 'frame_id': 'laser_frame',
                'angle_compensate': True, 'scan_mode': 'Standard',
            }],
        ),

        Node(
            package='ab_encoder', executable='serial_quad_encoder', name='serial_quad_encoder',
            output='log',
            parameters=[{
                'port': '/dev/ttyUSB1', 'baud': 115200,
                'reopen_on_silence_sec': 10.0,
                'kick_dtr_rts': False, 'kick_once': True, 'kick_on_reopen': False,
            }],
        ),

        Node(
            package='ab_odom', executable='mec_wheel_odom', name='mec_wheel_odom',
            output='log',
            parameters=[{
                'wheel_radius': 0.038088, 'ticks_per_rev': 360,
                'track_width': 0.144, 'wheel_base': 0.184,
                'odom_frame': 'odom', 'base_frame': 'base_footprint',
                'publish_tf': False,
                'update_hz': 50.0, 'max_dt': 0.25, 'max_tick_jump': 2000,
                'invert_fl': False, 'invert_fr': False, 'invert_br': False, 'invert_bl': False,
                'topic_fr': 'wheel_fr/ticks', 'topic_fl': 'wheel_fl/ticks',
                'topic_br': 'wheel_br/ticks', 'topic_bl': 'wheel_bl/ticks',
            }],
        ),

        Node(
            package='robot_localization', executable='ekf_node', name='ekf_odom',
            output='log', parameters=[ekf_cfg],
        ),

        Node(
            package='ab_sensors', executable='joystick_node_v2', name='joystick_node',  # v3: joystick_node_v2
            output='log',
            parameters=[{
                'i2c_bus': 1, 'i2c_addr': 0x48, 'chan_x': 0, 'chan_y': 1,
                'publish_hz': 20.0, 'calibration_samples': 40,
                'ema_alpha': 0.15,        # v3: smoother (was 0.25)
                'invert_x': False, 'invert_y': False,
                'min_x': 13.0, 'max_x': 252.0,  # v3: known raw ranges
                'min_y': 19.0, 'max_y': 253.0,
                'deadzone': 0.15,         # v3: new param
            }],
        ),

        Node(
            package='ab_sensors', executable='mpu9250_marg', name='mpu9250_marg',
            output='log',
            arguments=['--ros-args', '--log-level', 'warn'],
            parameters=[{
                'frame_id': 'imu_link',
                'rate_hz': 50.0,
                'addr': 0x68,
                'beta': 0.1,
                'mag_flip_x': 1.0,
                'mag_flip_y': 1.0,
                'mag_flip_z': 1.0,
            }],
        ),

        # # Note: Disabled Ultrasonic for demo due to CPU load concerns on Pi4 (SLAM + Nav2 are already heavy). (03/25/26)
        # Node(
        #     package='ab_sensors', executable='ultrasonic_node', name='ultrasonic_front_raw',
        #     output='log', parameters=[{'trig_pin': 23, 'echo_pin': 24, 'scale': 'cm'}],
        # ),
        # Node(
        #     package='ab_sensors', executable='ultrasonic_bridge', name='ultrasonic_front_bridge',
        #     output='log',
        #     parameters=[{
        #         'input_topic': '/ultrasonic/distance', 'output_topic': '/ultrasonic/front',
        #         'frame_id': 'ultrasonic_front', 'radiation_type': 0,
        #         'field_of_view': 0.52, 'min_range': 0.02, 'max_range': 4.0,
        #         'hz': 20, 'scale': 'cm',
        #     }],
        # ),

        # ═════════════════════════════════════════════════════════════════
        # STAGE 2 — 10s — SLAM TOOLBOX
        # ═════════════════════════════════════════════════════════════════
        TimerAction(
            period=15.0,
            actions=[
                Node(
                    package='slam_toolbox',
                    executable='async_slam_toolbox_node',
                    name='slam_toolbox',
                    output='screen',
                    parameters=[slam_cfg],
                    respawn=False,
                    arguments=['--ros-args', '--log-level', 'warn'],
                ),
            ]
        ),

        # ═════════════════════════════════════════════════════════════════
        # STAGE 3 — SLAM LIFECYCLE (configure at 14s, activate at 16s)
        # FIX: Explicit lifecycle calls guarantee map is building before Nav2.
        # Even with use_lifecycle_manager=false in slam.yaml, explicit calls
        # are the reliable approach on Pi hardware.
        # ═════════════════════════════════════════════════════════════════
        TimerAction(
            period=19.0,
            actions=[
                ExecuteProcess(
                    cmd=['ros2', 'lifecycle', 'set', '/slam_toolbox', 'configure'],
                    output='screen',
                ),
            ]
        ),

        TimerAction(
            period=23.0,
            actions=[
                ExecuteProcess(
                    cmd=['ros2', 'lifecycle', 'set', '/slam_toolbox', 'activate'],
                    output='screen',
                ),
            ]
        ),


        # ═════════════════════════════════════════════════════════════════
        # STAGE 5 — 25s — NAV2
        # Starts after SLAM lifecycle activate (t=16s) + 9s buffer
        # ═════════════════════════════════════════════════════════════════
        TimerAction(
            period=40.0,
            actions=[
                IncludeLaunchDescription(
                    PythonLaunchDescriptionSource(
                        os.path.join(nav2_pkg, 'launch', 'navigation_launch.py')
                    ),
                    launch_arguments={
                        'use_sim_time': 'false',
                        'params_file':  nav2_params,
                        'autostart':    'true',
                    }.items()
                ),
            ]
        ),



    ])