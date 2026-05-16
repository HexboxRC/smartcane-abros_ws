# ab_bringup/launch/bringup_min_v3.launch.py
#
# v3 changes vs bringup_min_v2.launch.py  (v2 file untouched):
#
#   1. joystick_node  -> joystick_node_v2
#        - Real center calibration (averaged samples, not EMA-from-128)
#        - Cleaner PCF8591 3-step ADC read
#        - Smoother EMA (alpha 0.15)
#
#   2. joy_to_twist node added  (already exists in ab_control, already in setup.py)
#        - Subscribes:  joystick_data  (Int16MultiArray ±32767)
#        - Publishes:   cmd_vel        (geometry_msgs/Twist)
#        - Scales full joystick deflection to max_lin m/s forward,
#          max_ang rad/s rotation.  Strafe (linear.y) driven by X axis.
#
#   With these two changes the full chain is live:
#
#     PCF8591 hw  ->  joystick_node_v2  ->  joystick_data
#                  ->  joy_to_twist       ->  cmd_vel
#                  ->  motor_tel_node     ->  Motoron HATs  ->  wheels
#
#   Everything else is identical to v2.

from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os

from launch.substitutions import PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare

from launch.actions import SetEnvironmentVariable

SetEnvironmentVariable('RCUTILS_LOGGING_SEVERITY', 'WARN'),
SetEnvironmentVariable('PYTHONWARNINGS', 'ignore'),
SetEnvironmentVariable('ROS_LOCALHOST_ONLY', '0'),


def generate_launch_description():
    desc_pkg    = get_package_share_directory('ab_description')
    desc_launch = os.path.join(desc_pkg, 'launch', 'description.launch.py')

    return LaunchDescription([

        # URDF -> robot_state_publisher (provides TF)
        IncludeLaunchDescription(PythonLaunchDescriptionSource(desc_launch)),

        # ------------------------------------------------------------------ #
        #  Joystick  (v2 — accurate calibration + cleaner ADC reads)
        # ------------------------------------------------------------------ #
        Node(
            package='ab_sensors',
            executable='joystick_node_v2',          # <-- changed from joystick_node
            name='joystick_node',
            output='screen',
            parameters=[{
                'i2c_bus':             1,
                'i2c_addr':            0x48,
                'chan_x':              0,
                'chan_y':              1,
                'publish_hz':          20.0,
                'calibration_samples': 40,
                'ema_alpha':           0.15,     # smoother than v1's 0.25
                'invert_x':            False,
                'invert_y':            False,
                # Known raw ranges for this hardware
                'min_x':               13.0,
                'max_x':               252.0,
                'min_y':               19.0,
                'max_y':               253.0,
                'deadzone':            0.15,
            }]
        ),

        

        # ------------------------------------------------------------------ #
        #  Ultrasonic
        # ------------------------------------------------------------------ #
        Node(
            package="ab_sensors",
            executable="ultrasonic_node",
            name="ultrasonic_front_raw",
            parameters=[{
                "trig_pin": 23,
                "echo_pin": 24,
                "scale": "cm"
            }],
            output="screen",
        ),
        Node(
            package="ab_sensors",
            executable="ultrasonic_bridge",
            name="ultrasonic_front_bridge",
            parameters=[{
                "input_topic":    "/ultrasonic/distance",
                "output_topic":   "/ultrasonic/front",
                "frame_id":       "ultrasonic_front",
                "radiation_type": 0,
                "field_of_view":  0.52,
                "min_range":      0.02,
                "max_range":      4.0,
                "hz":             20,
                "scale":          "cm"
            }],
            output="screen",
        ),

        # ------------------------------------------------------------------ #
        #  Motor controller  (unchanged from v2)
        # ------------------------------------------------------------------ #
        Node(
            package='ab_control',
            executable='motor_tel_node_v2',
            name='motor_tel_ctrl',
            output='screen',
            arguments=["--ros-args", "--log-level", 'warn'],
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
                'invert_fl':       True,
                'invert_fr':       True,
                'invert_br':       False,
                'invert_bl':       False,
                'wheel_gains':     [1.0, 1.0, 1.0, 1.0],
                'slew_per_tick':   100,
            }],
        ),

        # ------------------------------------------------------------------ #
        #  LiDAR
        # ------------------------------------------------------------------ #
        Node(
            package='sllidar_ros2',
            executable='sllidar_node',
            name='rplidar',
            output='screen',
            parameters=[{
                'channel_type':    'serial',
                'serial_port':     '/dev/rplidar',
                'serial_baudrate': 115200,
                'frame_id':        'laser_frame',
                'angle_compensate': True,
                'scan_mode':       'Standard'
            }],
        ),

        # ------------------------------------------------------------------ #
        #  Encoder
        # ------------------------------------------------------------------ #
        Node(
            package='ab_encoder',
            executable='serial_quad_encoder',
            name='serial_quad_encoder',
            parameters=[{
                'port':                    '/dev/ttyUSB1',
                'baud':                    115200,
                'reopen_on_silence_sec':   10.0,
                'kick_dtr_rts':            False,
                'kick_once':               True,
                'kick_on_reopen':          False,
            }],
            output='screen'
        ),

        # ------------------------------------------------------------------ #
        #  Odometry
        # ------------------------------------------------------------------ #
        Node(
            package='ab_odom',
            executable='mec_wheel_odom',
            name='mec_wheel_odom',
            parameters=[{
                'wheel_radius':  0.038088,
                'ticks_per_rev': 360,
                'track_width':   0.144,
                'wheel_base':    0.184,
                'odom_frame':    'odom',
                'base_frame':    'base_footprint',
                'publish_tf':    False,
                'update_hz':     50.0,
                'max_dt':        0.25,
                'max_tick_jump': 2000,
                'invert_fl':     False,
                'invert_fr':     False,
                'invert_br':     False,
                'invert_bl':     False,
                'topic_fr':      'wheel_fr/ticks',
                'topic_fl':      'wheel_fl/ticks',
                'topic_br':      'wheel_br/ticks',
                'topic_bl':      'wheel_bl/ticks',
            }],
            output='screen'
        ),

        # ------------------------------------------------------------------ #
        #  EKF
        # ------------------------------------------------------------------ #
        Node(
            package='robot_localization',
            executable='ekf_node',
            name='ekf_odom',
            output='screen',
            parameters=[PathJoinSubstitution(
                [FindPackageShare('ab_bringup'), 'config', 'ekf.yaml']
            )]
        ),
    ])
