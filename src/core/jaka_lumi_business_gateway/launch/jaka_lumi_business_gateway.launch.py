from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            "location_to_marker_map",
            default_value="[]",
        ),
        DeclareLaunchArgument(
            "run_task_action_name",
            default_value="/jaka_lumi_task_orchestrator/run_task",
        ),
        DeclareLaunchArgument(
            "move_to_marker_action_name",
            default_value="/jaka_lumi_agv/move_to_marker",
        ),
        DeclareLaunchArgument(
            "cancel_agv_service_name",
            default_value="/jaka_lumi_agv/cancel_task",
        ),
        Node(
            package="jaka_lumi_business_gateway",
            executable="jaka_lumi_business_gateway_node",
            name="jaka_lumi_business_gateway",
            output="screen",
            parameters=[{
                "location_to_marker_map": LaunchConfiguration("location_to_marker_map"),
                "run_task_action_name": LaunchConfiguration("run_task_action_name"),
                "move_to_marker_action_name": LaunchConfiguration("move_to_marker_action_name"),
                "cancel_agv_service_name": LaunchConfiguration("cancel_agv_service_name"),
            }],
        ),
    ])
