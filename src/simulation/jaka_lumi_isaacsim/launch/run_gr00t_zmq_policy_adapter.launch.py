from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("server_host", default_value="127.0.0.1"),
        DeclareLaunchArgument("server_port", default_value="5555"),
        DeclareLaunchArgument("inference_hz", default_value="1.0"),
        DeclareLaunchArgument("rgb_topic", default_value="/camera/color/image_raw"),
        DeclareLaunchArgument(
            "task_description", default_value="put the eraser into the metal container"
        ),
        DeclareLaunchArgument("action_scale", default_value="0.25"),
        DeclareLaunchArgument("max_translation_m", default_value="0.005"),
        DeclareLaunchArgument("max_rotation_rad", default_value="0.0174533"),
        Node(
            package="jaka_lumi_isaacsim",
            executable="gr00t_zmq_policy_adapter.py",
            name="jaka_lumi_gr00t_zmq_policy_adapter",
            output="screen",
            parameters=[{
                "server_host": LaunchConfiguration("server_host"),
                "server_port": ParameterValue(LaunchConfiguration("server_port"), value_type=int),
                "inference_hz": ParameterValue(LaunchConfiguration("inference_hz"), value_type=float),
                "rgb_topic": LaunchConfiguration("rgb_topic"),
                "task_description": LaunchConfiguration("task_description"),
                "action_scale": ParameterValue(LaunchConfiguration("action_scale"), value_type=float),
                "max_translation_m": ParameterValue(
                    LaunchConfiguration("max_translation_m"), value_type=float
                ),
                "max_rotation_rad": ParameterValue(
                    LaunchConfiguration("max_rotation_rad"), value_type=float
                ),
            }],
        ),
    ])
