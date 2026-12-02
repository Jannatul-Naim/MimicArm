"""Update 1: teleoperation by arm tracking. Owner: M5.

Starts arm_tracker, motion_mapper, mode_manager and (optionally) web_video_server.
The micro-ROS agent runs in its own container (docker/compose.yaml).

    ros2 launch robomimic_bringup update1.launch.py
    ros2 launch robomimic_bringup update1.launch.py camera_index:=2 video:=false

Camera view with landmarks: http://<pi-address>:8080/stream?topic=/tracker/image
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    config = os.path.join(
        get_package_share_directory('robomimic_bringup'), 'config', 'calibration.yaml')

    camera_index = ParameterValue(LaunchConfiguration('camera_index'), value_type=int)
    video = LaunchConfiguration('video')

    return LaunchDescription([
        DeclareLaunchArgument('camera_index', default_value='0',
                              description='OpenCV index of the webcam (/dev/videoN)'),
        DeclareLaunchArgument('video', default_value='true',
                              description='Start web_video_server on port 8080'),

        Node(package='robomimic_vision', executable='arm_tracker', name='arm_tracker',
             parameters=[config, {'camera_index': camera_index}], output='screen'),
        Node(package='robomimic_control', executable='motion_mapper', name='motion_mapper',
             parameters=[config], output='screen'),
        Node(package='robomimic_control', executable='mode_manager', name='mode_manager',
             parameters=[config], output='screen'),
        Node(package='web_video_server', executable='web_video_server',
             name='web_video_server', parameters=[{'port': 8080}],
             condition=IfCondition(video), output='screen'),
    ])
