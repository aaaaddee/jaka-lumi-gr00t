# -*- coding: utf-8 -*-
"""
JAKA Lumi VLA 训练场景启动文件
一键启动: Isaac Sim 仿真 + 6DOF 机械臂 + 方块环境 + 数据采集节点

使用方式:
  # 默认 (10个episode, 每个10秒, 30fps)
  ros2 launch jaka_lumi_isaacsim run_vla_scene.launch.py

  # 自定义参数
  ros2 launch jaka_lumi_isaacsim run_vla_scene.launch.py \
    dataset_name:=my_vla_dataset \
    auto_episodes:=5 \
    episode_duration:=15.0

  # 无头模式 (用于远程训练服务器)
  ros2 launch jaka_lumi_isaacsim run_vla_scene.launch.py \
    headless:=native \
    auto_episodes:=50
"""

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    OpaqueFunction,
    RegisterEventHandler,
    TimerAction,
)
from launch.substitutions import (
    LaunchConfiguration,
    PathJoinSubstitution,
    PythonExpression,
    FindExecutable,
)
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    # ----------------------------------------------------------
    # Launch 参数
    # ----------------------------------------------------------
    usd_pkg_arg = DeclareLaunchArgument(
        'usd_pkg',
        default_value='jaka_lumi_description',
        description='包含 USD 模型的 ROS2 包名'
    )

    usd_rel_arg = DeclareLaunchArgument(
        'usd_rel',
        default_value='urdf/jaka_lumi/jaka_lumi_moveit.usd',
        description='USD 文件在包内的相对路径'
    )

    headless_arg = DeclareLaunchArgument(
        'headless',
        default_value='',
        description='Isaac Sim 无头模式: native / webrtc (空=GUI)'
    )

    dataset_name_arg = DeclareLaunchArgument(
        'dataset_name',
        default_value='jaka_lumi_vla',
        description='LeRobot v2 数据集名称'
    )

    output_dir_arg = DeclareLaunchArgument(
        'output_dir',
        default_value='/tmp/lumi_vla_data',
        description='数据集输出目录'
    )

    fps_arg = DeclareLaunchArgument(
        'fps',
        default_value='30',
        description='数据采样频率 (Hz)'
    )

    task_desc_arg = DeclareLaunchArgument(
        'task_desc',
        default_value='move the robotic arm to target position',
        description='任务描述文本 (GR00T 训练用)'
    )

    auto_episodes_arg = DeclareLaunchArgument(
        'auto_episodes',
        default_value='5',
        description='自动采集 episode 数量 (0=手动控制)'
    )

    episode_duration_arg = DeclareLaunchArgument(
        'episode_duration',
        default_value='10.0',
        description='每个 episode 时长 (秒)'
    )

    # ----------------------------------------------------------
    # USD 路径解析
    # ----------------------------------------------------------
    usd_abs = PathJoinSubstitution([
        FindPackageShare(LaunchConfiguration('usd_pkg')),
        LaunchConfiguration('usd_rel'),
    ])

    # ----------------------------------------------------------
    # 启动 Isaac Sim 仿真
    # ----------------------------------------------------------
    isaac_sim_process = ExecuteProcess(
        cmd=[
            FindExecutable(name='bash'),
            '-c',
            [
                PathJoinSubstitution([
                    FindPackageShare('jaka_lumi_isaacsim'),
                    'scripts/python.sh'
                ]),
                ' ',
                PathJoinSubstitution([
                    FindPackageShare('jaka_lumi_isaacsim'),
                    'scripts/pick_place_scene.py'
                ]),
            ]
        ],
        additional_env={
            'LUMI_USD_PATH': usd_abs,
        },
        output='screen',
        name='isaac_sim_vla_scene',
    )

    # ----------------------------------------------------------
    # 启动数据采集节点 (延迟 15 秒启动, 等待 Isaac Sim 加载完成)
    # ----------------------------------------------------------
    data_collector_node = Node(
        package='jaka_lumi_isaacsim',
        executable='data_collector.py',
        name='lumi_vla_data_collector',
        output='screen',
        parameters=[{
            'dataset_name': LaunchConfiguration('dataset_name'),
            'output_dir': LaunchConfiguration('output_dir'),
            'fps': LaunchConfiguration('fps'),
            'task_desc': LaunchConfiguration('task_desc'),
            'auto_episodes': LaunchConfiguration('auto_episodes'),
            'episode_duration': LaunchConfiguration('episode_duration'),
        }],
    )

    delayed_data_collector = TimerAction(
        period=15.0,  # 等待 Isaac Sim 完全启动
        actions=[data_collector_node],
    )

    return LaunchDescription([
        # 参数声明
        usd_pkg_arg,
        usd_rel_arg,
        headless_arg,
        dataset_name_arg,
        output_dir_arg,
        fps_arg,
        task_desc_arg,
        auto_episodes_arg,
        episode_duration_arg,

        # 启动 Isaac Sim
        isaac_sim_process,

        # 延迟启动数据采集
        delayed_data_collector,
    ])
