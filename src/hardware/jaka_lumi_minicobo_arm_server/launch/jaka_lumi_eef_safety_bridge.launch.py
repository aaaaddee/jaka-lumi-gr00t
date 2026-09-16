from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("ip", default_value="192.168.10.90"),
        DeclareLaunchArgument("enable_motion", default_value="false"),
        DeclareLaunchArgument("enforce_workspace", default_value="true"),
        DeclareLaunchArgument("use_actual_tcp", default_value="true"),
        DeclareLaunchArgument("gripper_tool_do_channel", default_value="0"),
        Node(
            package="jaka_lumi_minicobo_arm_server",
            executable="jaka_lumi_eef_safety_bridge",
            name="jaka_lumi_eef_safety_bridge",
            output="screen",
            parameters=[{
                "ip": LaunchConfiguration("ip"),
                "enable_motion": ParameterValue(LaunchConfiguration("enable_motion"), value_type=bool),
                "enforce_workspace": ParameterValue(LaunchConfiguration("enforce_workspace"), value_type=bool),
                "use_actual_tcp": ParameterValue(LaunchConfiguration("use_actual_tcp"), value_type=bool),
                "gripper_tool_do_channel": ParameterValue(
                    LaunchConfiguration("gripper_tool_do_channel"),
                    value_type=int,
                ),
            }],
        ),
    ])
