"""
ab_voice/launch/ab_cane_mvp.launch.py

Launches the full perception + voice pipeline:
  1. detector_node   — camera → object bounding boxes
  2. fuser_node      — LiDAR + detections → named object map positions
  3. cane_mvp_node   — voice input / GPT / TTS / Nav2 navigation

Run AFTER bringup_min.launch.py (or use cane_full.launch.py for everything at once).
"""

from launch import LaunchDescription
from launch_ros.actions import Node
from launch.substitutions import PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    det_cfg = PathJoinSubstitution(
        [FindPackageShare('ab_object_detection'), 'config', 'detector.yaml']
    )

    return LaunchDescription([

        # ── Object Detector ────────────────────────────────────────────────
        Node(
            package='ab_object_detection',
            executable='detector_node',
            name='detector_node',
            output='screen',
            parameters=[det_cfg],
            arguments=['--ros-args', '--log-level', 'warn'],
        ),

        # ── LiDAR-Camera Fuser ─────────────────────────────────────────────
        Node(
            package='ab_fusion',
            executable='fuser_node',
            name='fuser_node',
            output='screen',
            parameters=[{
                'stale_sec':               5.0,
                'publish_hz':              2.0,
                # Set this to non-zero if your LiDAR's 0° scan angle
                # is not pointing forward (robot +X direction).
                # Positive = CCW rotation needed.
                'lidar_angle_offset_deg':  0.0,
                'min_detection_range':     0.20,
                'max_detection_range':     6.0,
                'angle_expand_deg':        4.0,   # expand bbox each side
                'ema_alpha':               0.35,
                'marker_lifetime_sec':     4.0,
            }],
            arguments=['--ros-args', '--log-level', 'warn'],
        ),

        # ── Voice / Navigation Orchestrator ───────────────────────────────
        Node(
            package='ab_voice',
            executable='ab_cane_mvp_v2_node',
            name='ab_cane_mvp_v2_node',
            output='screen',
            parameters=[{
                'button_pin':         17,     # BCM GPIO — press to activate voice
                'led_pin':            27,     # BCM GPIO — blinks while listening
                'record_seconds':     5.0,    # how long to capture audio
                'audio_sample_rate':  48000,
                'audio_channels':     1,
                'openai_model':       'gpt-4o',
                'tts_engine':         'espeak',  # 'espeak' or 'pyttsx3'
                'tts_rate_wpm':       155,
                'nav_arrival_radius': 0.35,
            }],
        ),
    ])
