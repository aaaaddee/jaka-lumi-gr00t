#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
JAKA Lumi VLA 完整数据采集 Pipeline

架构:
  - pick_place_scene.py     → Isaac Sim 进程 (唯一 SimulationApp, 通过 python.sh)
  - trajectory_controller.py → 纯 ROS2 节点
  - scripted_trajectory.py   → 纯 ROS2 节点
  - data_collector.py        → 纯 ROS2 节点

使用方式:
  ros2 launch jaka_lumi_isaacsim run_full_pipeline.launch.py
  ros2 launch jaka_lumi_isaacsim run_full_pipeline.launch.py num_episodes:=100
"""

from pathlib import Path
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    TimerAction,
)
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    # 解析所有绝对路径
    pkg_share = Path(get_package_share_directory('jaka_lumi_isaacsim'))
    desc_share = Path(get_package_share_directory('jaka_lumi_description'))

    python_sh = str(pkg_share / 'scripts' / 'python.sh')
    scene_py = str(pkg_share / 'scripts' / 'pick_place_scene.py')
    default_usd = str(desc_share / 'urdf' / 'jaka_lumi' / 'jaka_lumi_moveit.usd')

    # 启动参数
    usd_path_arg = DeclareLaunchArgument('usd_path', default_value=default_usd)
    num_episodes_arg = DeclareLaunchArgument('num_episodes', default_value='50')
    output_dir_arg = DeclareLaunchArgument('output_dir', default_value='/tmp/lumi_vla_data')
    dataset_name_arg = DeclareLaunchArgument('dataset_name', default_value='jaka_lumi_vla')
    fps_arg = DeclareLaunchArgument('fps', default_value='30')
    episode_duration_arg = DeclareLaunchArgument('episode_duration', default_value='10.0')
    task_desc_arg = DeclareLaunchArgument(
        'task_desc',
        default_value='pick up the block and place it on another block')

    # 组件 1: Isaac Sim (唯一 SimulationApp, 通过 python.sh)
    isaac_process = ExecuteProcess(
        cmd=['bash', python_sh, scene_py],
        additional_env={'LUMI_USD_PATH': LaunchConfiguration('usd_path')},
        output='screen',
        name='isaac_sim_vla_scene',
    )

    # 组件 2: 轨迹控制器 (延迟 10 秒, 纯 ROS2)
    delayed_controller = TimerAction(
        period=10.0,
        actions=[Node(
            package='jaka_lumi_isaacsim',
            executable='trajectory_controller.py',
            name='lumi_trajectory_controller',
            output='screen',
        )],
    )

    # 组件 3: 脚本化轨迹 (延迟 12 秒, 纯 ROS2)
    delayed_scripted = TimerAction(
        period=12.0,
        actions=[Node(
            package='jaka_lumi_isaacsim',
            executable='scripted_trajectory.py',
            name='lumi_scripted_trajectory',
            output='screen',
            parameters=[{
                'num_episodes': LaunchConfiguration('num_episodes'),
                'fps': LaunchConfiguration('fps'),
            }],
        )],
    )

    # 组件 4: 数据采集 (延迟 15 秒, 纯 ROS2)
    delayed_collector = TimerAction(
        period=15.0,
        actions=[Node(
            package='jaka_lumi_isaacsim',
            executable='data_collector.py',
            name='lumi_vla_data_collector',
            output='screen',
            parameters=[{
                'dataset_name': LaunchConfiguration('dataset_name'),
                'output_dir': LaunchConfiguration('output_dir'),
                'fps': LaunchConfiguration('fps'),
                'task_desc': LaunchConfiguration('task_desc'),
                'auto_episodes': LaunchConfiguration('num_episodes'),
                'episode_duration': LaunchConfiguration('episode_duration'),
            }],
        )],
    )

    return LaunchDescription([
        usd_path_arg,
        num_episodes_arg,
        output_dir_arg,
        dataset_name_arg,
        fps_arg,
        episode_duration_arg,
        task_desc_arg,
        isaac_process,
        delayed_controller,
        delayed_scripted,
        delayed_collector,
    ])
