from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(
            package="jaka_lumi_perception_server",
            executable="perception_server_node.py",
            name="jaka_lumi_perception_server",
            output="screen",
        ),
    ])
