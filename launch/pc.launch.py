"""
PC launch — run this ON the PC:
  ros2 launch face_tracker pc.launch.py
"""
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(
            package    = 'face_tracker',
            executable = 'subscriber.py',
            name       = 'face_tracker_subscriber',
            output     = 'screen',
        ),
    ])
