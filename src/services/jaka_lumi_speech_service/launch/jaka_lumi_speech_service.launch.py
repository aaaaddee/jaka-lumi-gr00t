from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(
            package="jaka_lumi_speech_service",
            executable="speech_service_node.py",
            name="jaka_lumi_speech_service",
            output="screen",
        ),
    ])
