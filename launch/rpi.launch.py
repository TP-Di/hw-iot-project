"""
RPi launch — run this ON the Raspberry Pi:
  ros2 launch face_tracker rpi.launch.py
"""
from launch import LaunchDescription
from launch_ros.actions import Node
from launch.substitutions import PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    params = PathJoinSubstitution(
        [FindPackageShare('face_tracker'), 'config', 'params.yaml']
    )
    return LaunchDescription([
        Node(
            package    = 'face_tracker',
            executable = 'publisher.py',
            name       = 'face_tracker_publisher',
            output     = 'screen',
            parameters = [params],
        ),
    ])
