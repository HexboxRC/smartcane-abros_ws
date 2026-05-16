"""
ab_bringup/launch/test_motors.launch.py

Minimal launch to test wheel direction and odometry ONLY.
No LiDAR, no EKF, no RViz — safe to kill and restart quickly.

Usage:
  ros2 launch ab_bringup test_motors.launch.py

Then in another terminal:
  ros2 run teleop_twist_keyboard teleop_twist_keyboard

Watch /odom to verify odom direction matches physical motion:
  ros2 topic echo /odom --field twist.twist
"""

from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([

        # ── Encoder (ESP32 ticks) ─────────────────────────────────────────
        Node(
            package='ab_encoder',
            executable='serial_quad_encoder',
            name='serial_quad_encoder',
            output='screen',
            parameters=[{
                'port':                  '/dev/ttyUSB1',
                'baud':                  115200,
                'reopen_on_silence_sec': 10.0,
                'kick_dtr_rts':          False,
                'kick_once':             True,
                'kick_on_reopen':        False,
            }],
        ),

        # ── Mecanum wheel odometry ─────────────────────────────────────────
        Node(
            package='ab_odom',
            executable='mec_wheel_odom',
            name='mec_wheel_odom',
            output='screen',
            parameters=[{
                'wheel_radius':  0.038088,
                'ticks_per_rev': 360,
                'track_width':   0.144,
                'wheel_base':    0.184,
                'odom_frame':    'odom',
                'base_frame':    'base_footprint',
                'publish_tf':    True,   # True here since no EKF running

                # ── TUNE THESE — flip one at a time until motion is correct ──
                # Test: press 'i' (forward). If robot goes forward but odom
                # shows negative vx, flip all four. If only one wheel spins
                # wrong, flip just that wheel.
                'invert_fl':     False,
                'invert_fr':     False,
                'invert_br':     False,
                'invert_bl':     False,

                'update_hz':     50.0,
                'max_dt':        0.25,
                'max_tick_jump': 2000,
                'topic_fr':      'wheel_fr/ticks',
                'topic_fl':      'wheel_fl/ticks',
                'topic_br':      'wheel_br/ticks',
                'topic_bl':      'wheel_bl/ticks',
            }],
        ),

        # ── Motor controller ──────────────────────────────────────────────
        Node(
            package='ab_control',
            executable='motor_tel_node',
            name='motor_tel_ctrl',
            output='screen',
            parameters=[{
                'addr1':           0x10,
                'addr2':           0x0F,
                'max_speed':       300,
                'max_lin':         0.6,
                'max_strafe':      0.6,
                'max_ang':         1.5,
                'deadband_lin':    0.03,
                'deadband_strafe': 0.03,
                'deadband_ang':    0.05,
                'expo_lin':        0.35,
                'expo_strafe':     0.35,
                'expo_ang':        0.35,
                'timeout':         0.30,

                # ── TUNE THESE — if robot goes backward when pressing 'i',
                # flip invert_fl and invert_fr together. If it spins wrong,
                # flip invert_br and invert_bl together.
                'invert_fl':       True,
                'invert_fr':       True,
                'invert_br':       False,
                'invert_bl':       False,

                'wheel_gains':     [1.0, 1.0, 1.0, 1.0],
                'slew_per_tick':   100,
            }],
        ),
    ])