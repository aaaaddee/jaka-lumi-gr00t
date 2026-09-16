from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("dry_run", default_value="true"),
        DeclareLaunchArgument("max_actions", default_value="0"),
        Node(
            package="jaka_lumi_isaacsim",
            executable="gr00t_policy_client.py",
            name="jaka_lumi_gr00t_policy_client",
            output="screen",
            parameters=[{
                "dry_run": ParameterValue(LaunchConfiguration("dry_run"), value_type=bool),
                "max_actions": ParameterValue(
                    LaunchConfiguration("max_actions"), value_type=int
                ),
            }],
        ),
    ])
