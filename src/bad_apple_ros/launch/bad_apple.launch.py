"""Launch file for the Bad Apple!! ROS 2 demo.

Starts the video publisher, the drawing arm (with its own URDF, TF tree and
control pipeline) and the telemetry dashboard.  The classic ASCII renderer
and RViz are optional.

    ros2 launch bad_apple_ros bad_apple.launch.py
    ros2 launch bad_apple_ros bad_apple.launch.py ascii:=true rviz:=true
"""

import os
from typing import List

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    share = get_package_share_directory('bad_apple_ros')
    urdf_path = os.path.join(share, 'urdf', 'ur10e.urdf')
    rviz_config = os.path.join(share, 'config', 'bad_apple.rviz')

    with open(urdf_path, 'r', encoding='utf-8') as handle:
        robot_description = handle.read()

    media_path = LaunchConfiguration('media_path')
    width = LaunchConfiguration('width')
    invert = LaunchConfiguration('invert')
    loop = LaunchConfiguration('loop')
    autoplay = LaunchConfiguration('autoplay')
    publish_rate = LaunchConfiguration('publish_rate')
    ascii_view = LaunchConfiguration('ascii')
    robot = LaunchConfiguration('robot')
    dashboard = LaunchConfiguration('dashboard')
    rviz = LaunchConfiguration('rviz')
    workspace_origin = LaunchConfiguration('workspace_origin')
    workspace_size = LaunchConfiguration('workspace_size')
    max_velocity = LaunchConfiguration('max_velocity')
    max_acceleration = LaunchConfiguration('max_acceleration')
    joint_velocity_limit = LaunchConfiguration('joint_velocity_limit')
    sync = LaunchConfiguration('sync')
    sheet_lead = LaunchConfiguration('sheet_lead')
    end_hold = LaunchConfiguration('end_hold')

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
        DeclareLaunchArgument(
            'ascii',
            default_value='false',
            description='Also render the classic ASCII art in the terminal.',
        ),
        DeclareLaunchArgument(
            'robot',
            default_value='true',
            description='Run the drawing arm controller.',
        ),
        DeclareLaunchArgument(
            'dashboard',
            default_value='true',
            description='Show the control telemetry dashboard.',
        ),
        DeclareLaunchArgument(
            'rviz',
            default_value='false',
            description='Open RViz with the robot, the TF tree and the path.',
        ),
        DeclareLaunchArgument(
            'workspace_origin',
            default_value='[-0.02, 0.0]',
            description='Lower left corner of the drawing workspace [m].',
        ),
        DeclareLaunchArgument(
            'workspace_size',
            default_value='[1.60, 1.20]',
            description='Size of the drawing workspace [m].',
        ),
        DeclareLaunchArgument(
            'max_velocity',
            default_value='6.0',
            description='Maximum tool speed [m/s].',
        ),
        DeclareLaunchArgument(
            'max_acceleration',
            default_value='30.0',
            description='Maximum tool acceleration [m/s^2].',
        ),
        DeclareLaunchArgument(
            'joint_velocity_limit',
            default_value='16.0',
            description='Maximum joint velocity [rad/s].',
        ),
        DeclareLaunchArgument(
            'sync',
            default_value='false',
            description='Sheet-sync mode: each line-art sheet finishes '
                        'exactly when its frame appears in the background '
                        'video (which keeps playing at full speed).',
        ),
        DeclareLaunchArgument(
            'sheet_lead',
            default_value='4.0',
            description='How far ahead of the video the next sheet frame is '
                        'requested [s].',
        ),
        DeclareLaunchArgument(
            'end_hold',
            default_value='0.0',
            description='Optional pause on the finished sheet [s]; 0 clears '
                        'it immediately and starts the next drawing.',
        ),

        # ------------------------------------------------------------------
        # Video publisher
        # ------------------------------------------------------------------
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
                'end_hold': ParameterValue(end_hold, value_type=float),
            }],
        ),

        # ------------------------------------------------------------------
        # Robot: description, TF tree and controller
        # ------------------------------------------------------------------
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='robot_state_publisher',
            output='screen',
            parameters=[{'robot_description': robot_description}],
            condition=IfCondition(robot),
        ),
        Node(
            package='bad_apple_ros',
            executable='bad_apple_arm',
            name='bad_apple_arm',
            output='screen',
            parameters=[{
                'workspace_origin': ParameterValue(
                    workspace_origin, value_type=List[float]),
                'workspace_size': ParameterValue(
                    workspace_size, value_type=List[float]),
                'max_velocity': ParameterValue(max_velocity, value_type=float),
                'max_acceleration': ParameterValue(
                    max_acceleration, value_type=float),
                'joint_velocity_limit': ParameterValue(
                    joint_velocity_limit, value_type=float),
                'sync': ParameterValue(sync, value_type=bool),
                'sheet_lead': ParameterValue(sheet_lead, value_type=float),
                'end_hold': ParameterValue(end_hold, value_type=float),
            }],
            condition=IfCondition(robot),
        ),

        # ------------------------------------------------------------------
        # Control room view
        # ------------------------------------------------------------------
        Node(
            package='bad_apple_ros',
            executable='bad_apple_dashboard',
            name='bad_apple_dashboard',
            output='screen',
            condition=IfCondition(dashboard),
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
            condition=IfCondition(ascii_view),
        ),

        # ------------------------------------------------------------------
        # 3D view
        # ------------------------------------------------------------------
        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            output='screen',
            arguments=['-d', rviz_config],
            condition=IfCondition(rviz),
            # RViz flickers while resizing under Xwayland when Qt scales the
            # window for a HiDPI display (ros2/rviz#1052, #1079).  Render at
            # 1:1 pixels instead and enlarge the fonts so the UI stays
            # readable; the 3D view is crisp and the resize is stable.
            additional_env={
                'QT_SCALE_FACTOR': '1',
                'QT_ENABLE_HIGHDPI_SCALING': '0',
                'QT_FONT_DPI': '192',
            },
        ),
    ])
