from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os


def start_nodes(context):
    config = LaunchConfiguration('config').perform(context)
    video = LaunchConfiguration('video_path').perform(context)
    publisher_parameters = [config]
    if video:
        publisher_parameters.append({'video_path': video})
    return [
        Node(package='moonwake_buoy_detector', executable='buoy_image_listener',
             name='buoy_image_listener', parameters=[config], output='screen'),
        Node(package='moonwake_buoy_detector', executable='video_image_publisher',
             name='video_image_publisher', parameters=publisher_parameters, output='screen'),
    ]


def generate_launch_description():
    config = os.path.join(get_package_share_directory('moonwake_buoy_detector'), 'config', 'detector.yaml')
    return LaunchDescription([
        DeclareLaunchArgument('config', default_value=config),
        DeclareLaunchArgument('video_path', default_value=''),
        OpaqueFunction(function=start_nodes),
    ])
