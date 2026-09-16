from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    task_config_path = PathJoinSubstitution(
        [FindPackageShare("jaka_lumi_task_orchestrator"), "config", "tasks.json"]
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            "task_config_path",
            default_value=task_config_path,
        ),
        Node(
            package="jaka_lumi_task_orchestrator",
            executable="jaka_lumi_task_orchestrator_node",
            name="jaka_lumi_task_orchestrator",
            output="screen",
            parameters=[{
                "task_config_path": LaunchConfiguration("task_config_path"),
            }],
        ),
    ])
