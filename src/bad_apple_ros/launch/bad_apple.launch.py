"""Launch file for the Bad Apple!! ROS 2 demo.

Starts the video publisher and the ASCII renderer.  The audio player runs on
the host, so it is started separately (see the README).
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    media_path = LaunchConfiguration('media_path')
    width = LaunchConfiguration('width')
    invert = LaunchConfiguration('invert')
    loop = LaunchConfiguration('loop')
    autoplay = LaunchConfiguration('autoplay')
    publish_rate = LaunchConfiguration('publish_rate')

    return LaunchDescription([
        DeclareLaunchArgument(
            'media_path',
            default_value='',
            description='Path to the Bad Apple!! video (blank = bundled asset).',
        ),
        DeclareLaunchArgument(
            'width',
            default_value='100',
            description='ASCII art width in characters.',
        ),
        DeclareLaunchArgument(
            'invert',
            default_value='false',
            description='Invert the brightness mapping.',
        ),
        DeclareLaunchArgument(
            'loop',
            default_value='true',
            description='Loop the video when it ends.',
        ),
        DeclareLaunchArgument(
            'autoplay',
            default_value='true',
            description='Start playback automatically.',
        ),
        DeclareLaunchArgument(
            'publish_rate',
            default_value='30.0',
            description='Image publish rate in Hz.',
        ),
        Node(
            package='bad_apple_ros',
            executable='bad_apple_node',
            name='bad_apple',
            output='screen',
            parameters=[{
                'media_path': ParameterValue(media_path, value_type=str),
                'loop': ParameterValue(loop, value_type=bool),
                'autoplay': ParameterValue(autoplay, value_type=bool),
                'publish_rate': ParameterValue(publish_rate, value_type=float),
            }],
        ),
        Node(
            package='bad_apple_ros',
            executable='bad_apple_ascii',
            name='bad_apple_ascii',
            output='screen',
            # "ros2 launch" prefixes every output line with
            # "[bad_apple_ascii-2] " by default, which breaks the ASCII art.
            output_format='{line}',
            parameters=[{
                'width': ParameterValue(width, value_type=int),
                'invert': ParameterValue(invert, value_type=bool),
            }],
        ),
    ])
