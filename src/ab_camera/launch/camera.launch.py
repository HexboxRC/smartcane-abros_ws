from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

def generate_launch_description():
    device_arg          = DeclareLaunchArgument('device', default_value='/dev/video0')
    width_arg           = DeclareLaunchArgument('width', default_value='640')
    height_arg          = DeclareLaunchArgument('height', default_value='480')
    fps_arg             = DeclareLaunchArgument('fps', default_value='15')
    frame_id_arg        = DeclareLaunchArgument('frame_id', default_value='camera_link')
    camera_name_arg     = DeclareLaunchArgument('camera_name', default_value='navcane_camera')
    camera_info_url_arg = DeclareLaunchArgument('camera_info_url', default_value='')  # e.g., file:///home/aarav/.ros/camera_info/navcane.yaml
    pixel_format_arg    = DeclareLaunchArgument('pixel_format', default_value='YUYV') # try 'MJPG' if you need higher FPS

    node = Node(
        package='v4l2_camera',
        executable='v4l2_camera_node',
        name='v4l2_camera',
        output='screen',
        parameters=[{
            'video_device': LaunchConfiguration('device'),
            'image_size':  [LaunchConfiguration('width'), LaunchConfiguration('height')],
            'time_per_frame': [1, LaunchConfiguration('fps')],   # 1/fps
            'pixel_format': LaunchConfiguration('pixel_format'),
            'camera_frame_id': LaunchConfiguration('frame_id'),
            'camera_name': LaunchConfiguration('camera_name'),
            'camera_info_url': LaunchConfiguration('camera_info_url'),
            'output_encoding': 'rgb8'
        }],
        remappings=[
            ('image', '/camera/image_raw'),
            ('camera_info', '/camera/camera_info'),
        ]
    )

    return LaunchDescription([
        device_arg, width_arg, height_arg, fps_arg,
        frame_id_arg, camera_name_arg, camera_info_url_arg, pixel_format_arg,
        node
    ])
