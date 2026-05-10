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
            executable = 'face_tracker_node.py',
            name       = 'face_tracker',
            output     = 'screen',
            parameters = [params],
        ),
    ])
