from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("dataset_name", default_value="jaka_lumi_stack_blocks"),
        DeclareLaunchArgument("output_dir", default_value="/tmp/lumi_vla_data"),
        DeclareLaunchArgument("fps", default_value="10"),
        DeclareLaunchArgument("task_desc", default_value="stack the red block on the blue block"),
        DeclareLaunchArgument("action_source", default_value="tcp_delta"),
        DeclareLaunchArgument("require_robot_state", default_value="true"),
        DeclareLaunchArgument("rgb_topic", default_value="/camera/color/image_raw"),
        DeclareLaunchArgument("depth_topic", default_value="/camera/depth/image_raw"),
        DeclareLaunchArgument("gripper_state_topic", default_value="/jaka_lumi/gripper/record_state"),
        DeclareLaunchArgument("storage_format", default_value="auto"),
        Node(
            package="jaka_lumi_isaacsim",
            executable="data_collector.py",
            name="lumi_vla_data_collector",
            output="screen",
            arguments=[
                "--dataset-name", LaunchConfiguration("dataset_name"),
                "--output-dir", LaunchConfiguration("output_dir"),
                "--fps", LaunchConfiguration("fps"),
                "--task-desc", LaunchConfiguration("task_desc"),
                "--action-source", LaunchConfiguration("action_source"),
                "--require-robot-state", LaunchConfiguration("require_robot_state"),
                "--rgb-topic", LaunchConfiguration("rgb_topic"),
                "--depth-topic", LaunchConfiguration("depth_topic"),
                "--gripper-state-topic", LaunchConfiguration("gripper_state_topic"),
                "--storage-format", LaunchConfiguration("storage_format"),
            ],
        ),
    ])
