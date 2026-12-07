from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(
            package='camera_ros',
            executable='camera_node',
            name='camera',
            parameters=[
                {'width': 960},
                {'height': 540},
                {'format': 'YUYV'},
                {'role': 'video'},
                {'jpeg_quality': 75},
                {'FrameDurationLimits': [66666, 66666]},  # ~15 fps
            ],
        ),
    ])