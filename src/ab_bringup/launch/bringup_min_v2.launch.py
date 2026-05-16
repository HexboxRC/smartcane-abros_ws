# ab_bringup/launch/bringup_min.launch.py
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os

from launch.substitutions import PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare

from launch.actions import SetEnvironmentVariable

# Global log level for ROS2 (WARN or ERROR)
SetEnvironmentVariable('RCUTILS_LOGGING_SEVERITY', 'WARN'),
# Silence Python SyntaxWarning spam from third-party libs
SetEnvironmentVariable('PYTHONWARNINGS', 'ignore'),
# Make sure the deprecation warning isn’t triggered by old env
SetEnvironmentVariable('ROS_LOCALHOST_ONLY', '0'),

#rviz_cfg = os.path.join(get_package_share_directory('ab_bringup'), 'rviz', 'min_launch_v2.rviz')

def generate_launch_description():
    desc_pkg = get_package_share_directory('ab_description')
    desc_launch = os.path.join(desc_pkg, 'launch', 'description.launch.py')

    return LaunchDescription([
        # URDF → robot_state_publisher (provides TF)
        IncludeLaunchDescription(PythonLaunchDescriptionSource(desc_launch)),

        # Joystick
        Node(
            package='ab_sensors',
            executable='joystick_node',
            name='joystick_node',
            output='screen',
                parameters=[{
                    'i2c_bus': 1,
                    'i2c_addr': 0x48,
                    'chan_x': 0,
                    'chan_y': 1,
                    'publish_hz': 20.0,
                    'calibration_samples': 40,
                    'ema_alpha': 0.25,
                    'invert_x': False,
                    'invert_y': False,
    }]
        ),

        # Ultrasonic raw (Float32) + bridge -> Range
        Node(
            package="ab_sensors",
            executable="ultrasonic_node",
            name="ultrasonic_front_raw",
            parameters=[{
                "trig_pin": 23,
                "echo_pin": 24,
                # emit in centimeters to match bridge scale below
                "scale": "cm"   # or remove if your node already outputs cm
            }],
            output="screen",
        ),
        Node(
            package="ab_sensors",
            executable="ultrasonic_bridge",
            name="ultrasonic_front_bridge",
            parameters=[{
                "input_topic": "/ultrasonic/distance",
                "output_topic": "/ultrasonic/front",
                "frame_id": "ultrasonic_front",
                "radiation_type": 0,      # 0=ULTRASOUND
                "field_of_view": 0.52,    # ~30°
                "min_range": 0.02,
                "max_range": 4.0,
                "hz": 20,
                "scale": "cm"             # because your /ultrasonic/distance is in centimeters
            }],
            output="screen",
        ),


        # Motor + LiDAR
        # Node(
        #     package='ab_apps',
        #     executable='motor_lid_us_joy_node',
        #     name='motor_ctrl',
        #     output='screen',
        #         parameters=[{
        #             'addr1': 0x10,
        #             'addr2': 0x0F,
        #             'max_speed': 300,
        #             'deadband': 0.12,
        #             'expo': 0.35,
        #             'calibration_samples': 40,
        #             'timeout': 0.30,
        #             'wheel_gains': [1.00, 1.00, 1.00, 1.00],  # tune here for straight drive
        #             'obstacle_stops': False,     # <--- disables lidar/ultrasonic gating
        #             # (thresholds kept for when you set obstacle_stops=True again)
        #             'lidar_stop_min_range': 0.35,
        #             'ultra_stop_min_range': 0.30,
        #             # 'require_enable': True,
        #             # 'enable_button_index': 2,
        #             # 'invert_fl': False, 'invert_fr': False, 'invert_br': False, 'invert_bl': False,
        #         }],
        #     arguments=["--ros-args", "--log-level", 'warn'],
        # ),
         
        Node(
            package='ab_control',
            executable='motor_tel_node',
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
                'invert_fl':       True,   # hardware verified
                'invert_fr':       True,   # hardware verified
                'invert_br':       False,  # hardware verified
                'invert_bl':       False,  # hardware verified
                'wheel_gains':     [1.0, 1.0, 1.0, 1.0],
                'slew_per_tick':   100,
            }],
        ),

        Node(
            package='sllidar_ros2',
            executable='sllidar_node',
            name='rplidar',
            output='screen',
            parameters=[{'channel_type': 'serial',
                         'serial_port': '/dev/rplidar',  # /dev/ttyUSB0 or /dev/rplidar if you set the udev rule
                         'serial_baudrate': 115200,
                         'frame_id':'laser_frame',
                         'angle_compensate': True,
                         'scan_mode': 'Standard'

                        }],
                        
        ),
        # Encoder (dual JSON -> two topics)
        Node(
            package='ab_encoder',
            #executable='serial_dual_encoder',   # <-- use the dual node
            executable='serial_quad_encoder',
            name='serial_quad_encoder',
            parameters=[{
                 'port':'/dev/ttyUSB1',
                 'baud':115200,
                 'reopen_on_silence_sec': 10.0,
                 'kick_dtr_rts': False,
                 'kick_once': True,
                 'kick_on_reopen': False,
            }],
            output='screen'
        ),


        # Odometry (now consume left/right directly)

        # Node(
        #      package='ab_odom',
        #      executable='mec_wheel_odom',
        #      name='mec_wheel_odom',
        #      parameters=[{
        #          'wheel_radius': 0.038088, #0.03,
        #          'ticks_per_rev': 360,
        #          'track_width': 0.144, #0.19431,
        #          'wheel_base': 0.184, #0.25400,

        #          'odom_frame': 'odom',
        #          'base_frame': 'base_footprint',  # IMPORTANT
        #          'publish_tf': False,             # IMPORTANT (EKF publishes TF)

        #          'update_hz': 50.0,
        #          'max_dt': 0.25,
        #          'max_tick_jump': 2000,

        #          # encoder topics
        #          'topic_fr': 'wheel_fr/ticks',
        #          'topic_fl': 'wheel_fl/ticks',
        #          'topic_br': 'wheel_br/ticks',
        #          'topic_bl': 'wheel_bl/ticks',

        #         #PROPER FIX: Tune these 4 flags!
        #          'invert_fl': False,
        #          'invert_fr': False,
        #          'invert_br': False,
        #          'invert_bl': False,


        #      }],
        #      output='screen'
        # ),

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
                'invert_fl':     False,   # verified from tick test
                'invert_fr':     False,   # verified from tick test
                'invert_br':     False,   # verified from tick test
                'invert_bl':     False,   # verified from tick test
                'topic_fr':      'wheel_fr/ticks',
                'topic_fl':      'wheel_fl/ticks',
                'topic_br':      'wheel_br/ticks',
                'topic_bl':      'wheel_bl/ticks',
            }],
            output='screen'
        ),


        #Node(
        #    package='rviz2', executable='rviz2', name='rviz2',
        #    arguments=['-d', rviz_cfg],
        #    output='screen'
        #),
        Node(
            package='robot_localization',
            executable='ekf_node',
            name='ekf_odom',
            output='screen',
            parameters=[PathJoinSubstitution([FindPackageShare('ab_bringup'), 'config', 'ekf.yaml'])]
        ),
    ])
