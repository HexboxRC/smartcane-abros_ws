"""
ab_bringup/launch/demo.launch.py  (v3 - fixed)

BEFORE launching this, start Piper TTS manually in a separate terminal:
  ~/abros_ws/abvenv/bin/python -m piper.http_server \
    --model ~/.local/share/piper/voices/en_US/amy_low/en_US-amy-low.onnx \
    --host 127.0.0.1 --port 8042

Wait until you see "Listening on port 8042" then run:
  ros2 launch ab_bringup demo.launch.py map:=/home/aarav/ab_maps/map_gm_rm_v1.yaml

Startup order:
  0s  → Hardware: URDF, motors, LiDAR, encoder, odom, EKF
  5s  → Nav2: map server, AMCL, planner, controller, bt_navigator
  8s  → Perception: detector (2Hz) + fuser (1Hz)
  12s → Voice: ab_cane_mvp_node only (piper already running externally)

After launch (~18s total):
  - Set initial pose via RViz 2D Pose Estimate on your laptop
  - Say "Hello" clearly to activate
"""

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    TimerAction,
    SetEnvironmentVariable,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():

    bringup_pkg = get_package_share_directory('ab_bringup')
    nav2_pkg    = get_package_share_directory('nav2_bringup')
    desc_pkg    = get_package_share_directory('ab_description')
    det_cfg     = PathJoinSubstitution(
        [FindPackageShare('ab_object_detection'), 'config', 'detector.yaml']
    )

    map_yaml    = LaunchConfiguration('map')
    params_file = LaunchConfiguration('params_file')

    return LaunchDescription([

        SetEnvironmentVariable('RCUTILS_LOGGING_SEVERITY', 'WARN'),
        SetEnvironmentVariable('PYTHONWARNINGS', 'ignore'),

        DeclareLaunchArgument(
            'map',
            default_value='/home/aarav/ab_maps/map_gm_rm_v1.yaml',
            description='Full path to map YAML'
        ),
        DeclareLaunchArgument(
            'params_file',
            default_value=os.path.join(bringup_pkg, 'config', 'nav2_params_v2.yaml'),
            description='Nav2 params file'
        ),

        # ══════════════════════════════════════════════════════════════════
        # STAGE 1 (0s) — Hardware
        # ══════════════════════════════════════════════════════════════════

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(desc_pkg, 'launch', 'description.launch.py')
            )
        ),

        Node(
            package='ab_control',
            executable='motor_tel_node',
            name='motor_tel_ctrl',
            output='log',
            parameters=[{
                'addr1': 0x10, 'addr2': 0x0F,
                'max_speed': 300,
                'max_lin': 0.6, 'max_strafe': 0.6, 'max_ang': 1.5,
                'deadband_lin': 0.03, 'deadband_strafe': 0.03, 'deadband_ang': 0.05,
                'expo_lin': 0.35, 'expo_strafe': 0.35, 'expo_ang': 0.35,
                'timeout': 0.30,
                'invert_fl': True, 'invert_fr': True,
                'invert_br': False, 'invert_bl': False,
                'wheel_gains': [1.0, 1.0, 1.0, 1.0],
                'slew_per_tick': 100,
            }],
        ),

        Node(
            package='sllidar_ros2',
            executable='sllidar_node',
            name='rplidar',
            output='log',
            parameters=[{
                'channel_type': 'serial',
                'serial_port': '/dev/rplidar',
                'serial_baudrate': 115200,
                'frame_id': 'laser_frame',
                'angle_compensate': True,
                'scan_mode': 'Standard',
            }],
        ),

        Node(
            package='ab_encoder',
            executable='serial_quad_encoder',
            name='serial_quad_encoder',
            output='log',
            parameters=[{
                'port': '/dev/ttyUSB1',
                'baud': 115200,
                'reopen_on_silence_sec': 10.0,
                'kick_dtr_rts': False,
                'kick_once': True,
                'kick_on_reopen': False,
            }],
        ),

        Node(
            package='ab_odom',
            executable='mec_wheel_odom',
            name='mec_wheel_odom',
            output='log',
            parameters=[{
                'wheel_radius': 0.038088,
                'ticks_per_rev': 360,
                'track_width': 0.144,
                'wheel_base': 0.184,
                'odom_frame': 'odom',
                'base_frame': 'base_footprint',
                'publish_tf': False,
                'invert_fl': True, 'invert_fr': True,
                'invert_br': False, 'invert_bl': False,
                'update_hz': 50.0,
                'max_dt': 0.25,
                'max_tick_jump': 2000,
                'topic_fr': 'wheel_fr/ticks',
                'topic_fl': 'wheel_fl/ticks',
                'topic_br': 'wheel_br/ticks',
                'topic_bl': 'wheel_bl/ticks',
            }],
        ),

        Node(
            package='robot_localization',
            executable='ekf_node',
            name='ekf_odom',
            output='log',
            parameters=[os.path.join(bringup_pkg, 'config', 'ekf.yaml')],
        ),

        # ══════════════════════════════════════════════════════════════════
        # STAGE 2 (5s) — Nav2
        # ══════════════════════════════════════════════════════════════════

        TimerAction(
            period=5.0,
            actions=[
                IncludeLaunchDescription(
                    PythonLaunchDescriptionSource(
                        os.path.join(nav2_pkg, 'launch', 'bringup_launch.py')
                    ),
                    launch_arguments={
                        'map': map_yaml,
                        'use_sim_time': 'false',
                        'params_file': params_file,
                        'autostart': 'true',
                        'use_docking': 'false',
                    }.items()
                ),
            ]
        ),

        # ══════════════════════════════════════════════════════════════════
        # STAGE 3 (8s) — Perception (ONE instance only)
        # ══════════════════════════════════════════════════════════════════

        TimerAction(
            period=8.0,
            actions=[
                Node(
                    package='ab_object_detection',
                    executable='detector_node',
                    name='detector_node',
                    output='log',
                    parameters=[
                        det_cfg,
                        {
                            'publish_hz': 2.0,
                            # ← True so voice node gets camera images for vision
                            'publish_annotated_image': True,
                        }
                    ],
                ),
                Node(
                    package='ab_fusion',
                    executable='fuser_node',
                    name='fuser_node',
                    output='log',
                    parameters=[{
                        'stale_sec': 5.0,
                        'publish_hz': 1.0,
                        'lidar_angle_offset_deg': 0.0,
                        'min_detection_range': 0.20,
                        'max_detection_range': 6.0,
                        'angle_expand_deg': 4.0,
                        'ema_alpha': 0.35,
                        'marker_lifetime_sec': 5.0,
                    }],
                ),
            ]
        ),

        # ══════════════════════════════════════════════════════════════════
        # STAGE 4 (12s) — Voice node only
        # Piper TTS server must be running EXTERNALLY before this launch.
        # Parameters match exactly what ab_cane_mvp_node.py declares_parameter.
        # ══════════════════════════════════════════════════════════════════

        TimerAction(
            period=12.0,
            actions=[
                Node(
                    package='ab_voice',
                    executable='ab_cane_mvp_node',
                    name='cane_mvp_node',
                    output='screen',   # screen so you see TTS + heard text
                    parameters=[{
                        'record_seconds':    5.0,
                        'audio_sample_rate': 48000,
                        'mic_input_index':   1,      # check with: python3 -c "import sounddevice as sd; print(sd.query_devices())"
                        'openai_model':      'gpt-4o-mini',
                    }],
                ),
            ]
        ),

    ])
