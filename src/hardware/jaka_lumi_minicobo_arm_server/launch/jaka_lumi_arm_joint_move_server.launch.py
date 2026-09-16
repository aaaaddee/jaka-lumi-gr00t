# 中文注释说明：
# 1. 这是 joint_move 实验版机械臂动作服务节点的启动入口。
# 2. 用于验证当前控制器是否能接受 joint_move，而不影响原始 servo_j 版本。

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch_ros.actions import Node
from launch.substitutions import LaunchConfiguration
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('ip', default_value='192.168.10.90', description='IP address'),
        DeclareLaunchArgument('eef_enable_motion', default_value='false'),
        DeclareLaunchArgument('eef_enforce_workspace', default_value='true'),
        DeclareLaunchArgument('gripper_enable_motion', default_value='true'),
        DeclareLaunchArgument('gripper_tool_do_channel', default_value='0'),
        DeclareLaunchArgument('gripper_use_dual_do', default_value='true'),
        DeclareLaunchArgument('eef_max_delta_translation_m', default_value='0.02'),
        DeclareLaunchArgument('eef_max_delta_rotation_rad', default_value='0.0872665'),
        DeclareLaunchArgument('eef_joint_move_speed', default_value='0.1'),
        DeclareLaunchArgument('eef_joint_move_acc', default_value='0.3'),
        DeclareLaunchArgument('workspace_x_min', default_value='-0.5'),
        DeclareLaunchArgument('workspace_x_max', default_value='0.5'),
        DeclareLaunchArgument('workspace_y_min', default_value='-0.5'),
        DeclareLaunchArgument('workspace_y_max', default_value='0.5'),
        DeclareLaunchArgument('workspace_z_min', default_value='0.02'),
        DeclareLaunchArgument('workspace_z_max', default_value='1.5'),
        DeclareLaunchArgument('trajectory_joint_move_speed', default_value='0.2'),
        DeclareLaunchArgument('trajectory_joint_move_acc', default_value='0.5'),
        Node(
            package='jaka_lumi_minicobo_arm_server',
            executable='jaka_lumi_arm_joint_move_server',
            name='jaka_lumi_arm_joint_move_server',
            output='screen',
            parameters=[
                {'ip': LaunchConfiguration('ip')},
                {'eef_enable_motion': ParameterValue(LaunchConfiguration('eef_enable_motion'), value_type=bool)},
                {'eef_enforce_workspace': ParameterValue(LaunchConfiguration('eef_enforce_workspace'), value_type=bool)},
                {
                    'gripper_enable_motion': ParameterValue(
                        LaunchConfiguration('gripper_enable_motion'),
                        value_type=bool,
                    )
                },
                {
                    'gripper_tool_do_channel': ParameterValue(
                        LaunchConfiguration('gripper_tool_do_channel'),
                        value_type=int,
                    )
                },
                {
                    'gripper_use_dual_do': ParameterValue(
                        LaunchConfiguration('gripper_use_dual_do'),
                        value_type=bool,
                    )
                },
                {
                    'eef_max_delta_translation_m': ParameterValue(
                        LaunchConfiguration('eef_max_delta_translation_m'),
                        value_type=float,
                    )
                },
                {
                    'eef_max_delta_rotation_rad': ParameterValue(
                        LaunchConfiguration('eef_max_delta_rotation_rad'),
                        value_type=float,
                    )
                },
                {
                    'eef_joint_move_speed': ParameterValue(
                        LaunchConfiguration('eef_joint_move_speed'),
                        value_type=float,
                    )
                },
                {
                    'eef_joint_move_acc': ParameterValue(
                        LaunchConfiguration('eef_joint_move_acc'),
                        value_type=float,
                    )
                },
                {
                    'workspace_x_min': ParameterValue(
                        LaunchConfiguration('workspace_x_min'), value_type=float
                    )
                },
                {
                    'workspace_x_max': ParameterValue(
                        LaunchConfiguration('workspace_x_max'), value_type=float
                    )
                },
                {
                    'workspace_y_min': ParameterValue(
                        LaunchConfiguration('workspace_y_min'), value_type=float
                    )
                },
                {
                    'workspace_y_max': ParameterValue(
                        LaunchConfiguration('workspace_y_max'), value_type=float
                    )
                },
                {
                    'workspace_z_min': ParameterValue(
                        LaunchConfiguration('workspace_z_min'), value_type=float
                    )
                },
                {
                    'workspace_z_max': ParameterValue(
                        LaunchConfiguration('workspace_z_max'), value_type=float
                    )
                },
                {
                    'trajectory_joint_move_speed': ParameterValue(
                        LaunchConfiguration('trajectory_joint_move_speed'),
                        value_type=float,
                    )
                },
                {
                    'trajectory_joint_move_acc': ParameterValue(
                        LaunchConfiguration('trajectory_joint_move_acc'),
                        value_type=float,
                    )
                },
            ],
        ),
    ])
