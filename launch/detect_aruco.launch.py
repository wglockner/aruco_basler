from launch import LaunchDescription
from launch_ros.actions import Node
from launch.substitutions import LaunchConfiguration
from launch.actions import DeclareLaunchArgument
from launch_ros.parameter_descriptions import ParameterValue
from launch.substitutions import Command
from launch.conditions import IfCondition
from ament_index_python.packages import get_package_share_directory
import os


def generate_launch_description():
    camera_topic = LaunchConfiguration('camera_topic')
    camera_info_topic = LaunchConfiguration('camera_info_topic')
    marker_length_m = LaunchConfiguration('marker_length_m')
    dictionary_id = LaunchConfiguration('dictionary_id')
    camera_frame = LaunchConfiguration('camera_frame')
    base_frame = LaunchConfiguration('base_frame')
    use_rviz = LaunchConfiguration('use_rviz')
    use_basler = LaunchConfiguration('use_basler')
    device_serial = LaunchConfiguration('device_serial')
    camera_name = LaunchConfiguration('camera_name')
    camera_info_url = LaunchConfiguration('camera_info_url')
    target_fps = LaunchConfiguration('target_fps')

    # Get the package share directory
    pkg_share = get_package_share_directory('aruco_basler')
    rviz_config_file = os.path.join(pkg_share, 'rviz', 'aruco_viz.rviz')

    return LaunchDescription([
        DeclareLaunchArgument('camera_topic', default_value='/camera/image_raw'),
        DeclareLaunchArgument('camera_info_topic', default_value='/camera/camera_info'),
        DeclareLaunchArgument('marker_length_m', default_value='0.09'),
        DeclareLaunchArgument('dictionary_id', default_value='0'), # 0: DICT_4X4_50
        DeclareLaunchArgument('camera_frame', default_value='basler_optical_frame'),
        DeclareLaunchArgument('base_frame', default_value='camera_link'),
        DeclareLaunchArgument('use_rviz', default_value='true'),
        DeclareLaunchArgument('use_basler', default_value='false'),
        DeclareLaunchArgument('device_serial', default_value=''),
        DeclareLaunchArgument('camera_name', default_value='basler'),
        DeclareLaunchArgument('camera_info_url', default_value=''),
        DeclareLaunchArgument('target_fps', default_value='30.0'),

        # Static transform from base frame to camera frame
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='camera_static_transform',
            arguments=['0', '0', '0', '0', '0', '0', base_frame, camera_frame]
        ),

        Node(
            package='aruco_basler',
            executable='aruco_detector_node',
            name='aruco_detector',
            output='screen',
            parameters=[{
                'marker_length_m': marker_length_m,
                'dictionary_id': dictionary_id,
                'camera_topic': camera_topic,
                'camera_info_topic': camera_info_topic,
                'camera_frame': camera_frame,
                'base_frame': base_frame,
                'publish_tf': True,
                'publish_markers': True,
                'publish_debug_image': True,
            }]
        ),

        # Optional Basler camera publisher
        Node(
            package='aruco_basler',
            executable='basler_camera_node',
            name='basler_camera',
            output='screen',
            parameters=[{
                'image_topic': camera_topic,
                'camera_info_topic': camera_info_topic,
                'camera_frame': camera_frame,
                'device_serial': device_serial,
                'camera_name': camera_name,
                'camera_info_url': camera_info_url,
                'target_fps': target_fps,
            }],
            condition=IfCondition(use_basler)
        ),

        # Launch RViz with ArUco configuration
        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            arguments=['-d', rviz_config_file],
            condition=IfCondition(use_rviz),
            output='screen'
        )
    ])
