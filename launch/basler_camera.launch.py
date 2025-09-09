from launch import LaunchDescription
from launch_ros.actions import Node
from launch.substitutions import LaunchConfiguration
from launch.actions import DeclareLaunchArgument


def generate_launch_description():
    image_topic = LaunchConfiguration('image_topic')
    camera_info_topic = LaunchConfiguration('camera_info_topic')
    camera_frame = LaunchConfiguration('camera_frame')
    device_serial = LaunchConfiguration('device_serial')
    camera_name = LaunchConfiguration('camera_name')
    camera_info_url = LaunchConfiguration('camera_info_url')
    target_fps = LaunchConfiguration('target_fps')

    return LaunchDescription([
        DeclareLaunchArgument('image_topic', default_value='/camera/image_raw'),
        DeclareLaunchArgument('camera_info_topic', default_value='/camera/camera_info'),
        DeclareLaunchArgument('camera_frame', default_value='basler_optical_frame'),
        DeclareLaunchArgument('device_serial', default_value=''),
        DeclareLaunchArgument('camera_name', default_value='basler'),
        DeclareLaunchArgument('camera_info_url', default_value=''),
        DeclareLaunchArgument('target_fps', default_value='30.0'),

        Node(
            package='aruco_basler',
            executable='basler_camera_node',
            name='basler_camera',
            output='screen',
            parameters=[{
                'image_topic': image_topic,
                'camera_info_topic': camera_info_topic,
                'camera_frame': camera_frame,
                'device_serial': device_serial,
                'camera_name': camera_name,
                'camera_info_url': camera_info_url,
                'target_fps': target_fps,
            }]
        )
    ])


