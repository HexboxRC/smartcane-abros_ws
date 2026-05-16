"""
ab_bringup/launch/obj_det_stack.launch.py
============================================
Perception-only bringup — stripped from demo_txsef_v2.launch.py.

Nodes launched:
  1.  0s  ab_object_detection / detector_node
  2.  5s  ab_fusion           / fuser_node_v2
  3. 10s  ab_apps             / notification_node
  3. 10s  ab_apps             / fall_detection_node
  [commented] ab_voice        / ab_cane_mvp_v4_node

NOTE: fuser and notification use inline parameters (no yaml config files).

Usage:
  ros2 launch ab_bringup obj_det_stack.launch.py
"""

from launch import LaunchDescription
from launch.actions import (
    TimerAction,
    SetEnvironmentVariable,
)
from launch.substitutions import PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():

    det_cfg = PathJoinSubstitution(
        [FindPackageShare('ab_object_detection'), 'config', 'detector.yaml']
    )

    return LaunchDescription([

        # ── Environment ───────────────────────────────────────────────────
        SetEnvironmentVariable('RCUTILS_LOGGING_SEVERITY', 'WARN'),
        SetEnvironmentVariable('PYTHONWARNINGS', 'ignore'),

        # ═════════════════════════════════════════════════════════════════
        # STAGE 1 — 0s — DETECTOR
        # ═════════════════════════════════════════════════════════════════
        Node(
            package='ab_object_detection',
            executable='detector_node',
            name='detector_node',
            output='screen',
            parameters=[det_cfg, {'publish_hz': 2.0, 'publish_annotated_image': True}],
            arguments=['--ros-args', '--log-level', 'warn'],
        ),

        # ═════════════════════════════════════════════════════════════════
        # STAGE 2 — 5s — FUSER  (inline params — no yaml)
        # ═════════════════════════════════════════════════════════════════
        # TimerAction(
        #     period=5.0,
        #     actions=[
        #         Node(
        #             package='ab_fusion',
        #             executable='fuser_node_v3',
        #             name='fuser_node_v3',
        #             output='screen',
        #             parameters=[{
        #                 'stale_sec': 5.0,
        #                 'publish_hz': 2.0,
        #                 'lidar_angle_offset_deg': 0.0,
        #                 'min_detection_range': 0.20,
        #                 'max_detection_range': 6.0,
        #                 'angle_expand_deg': 4.0,
        #                 'ema_alpha': 0.35,
        #                 'marker_lifetime_sec': 5.0,
        #                 'map_frame': 'map',
        #                 'base_frame': 'base_footprint',
        #             }],
        #             arguments=['--ros-args', '--log-level', 'warn'],
        #         ),
        #     ]
        # ),

        # ═════════════════════════════════════════════════════════════════
        # STAGE 3 — 10s — NOTIFICATION  (inline params — no yaml)
        # ═════════════════════════════════════════════════════════════════
        TimerAction(
            period=10.0,
            actions=[
                Node(
                    package='ab_apps',
                    executable='notification_node',
                    name='notification_node',
                    output='screen',
                    parameters=[{
                        'publish_hz': 2.0,
                        'alert_distance_m': 1.0,
                        'alert_cooldown_sec': 3.0,
                    }],
                    arguments=['--ros-args', '--log-level', 'warn'],
                ),
                Node(
                    package='ab_apps',
                    executable='fall_detection_v2_node',
                    name='fall_detection_v2_node',
                    output='screen',
                    parameters=[{
                        'tilt_deg':     50.0,
                        'tilt_hold_ms': 500.0,
                        'spike_g':      5.0,
                        'cooldown_s':   15.0,
                        'device_name':  'Cane',
                    }],
                    arguments=['--ros-args', '--log-level', 'warn'],
                ),
            ]
        ),

        # ═════════════════════════════════════════════════════════════════
        # [COMMENTED OUT] VOICE NODE
        # Uncomment and adjust period when voice pipeline is needed.
        # ═════════════════════════════════════════════════════════════════
        # TimerAction(
        #     period=15.0,
        #     actions=[
        #         Node(
        #             package='ab_voice',
        #             executable='ab_cane_mvp_v4_node',
        #             name='cane_mvp_node',
        #             output='screen',
        #             parameters=[{
        #                 'record_seconds':    5.0,
        #                 'audio_sample_rate': 48000,
        #                 'mic_input_index':   1,
        #                 'openai_model':      'gpt-4o-mini',
        #             }],
        #         ),
        #     ]
        # ),

    ])