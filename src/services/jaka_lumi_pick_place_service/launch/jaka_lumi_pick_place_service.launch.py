#!/usr/bin/env python3
# 中文注释说明：
# 1. 启动数字积木抓取 action 服务。
# 2. 默认 backend=ros_topics，用来兼容原 demo 的 /pick_place_cmd 与 /pick_place_status。

from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(
            package="jaka_lumi_pick_place_service",
            executable="pick_place_service_node.py",
            name="jaka_lumi_pick_place_service",
            output="screen",
            parameters=[{
                "backend": "ros_topics",
                "command_topic": "/pick_place_cmd",
                "status_topic": "/pick_place_status",
                "default_timeout_sec": 45.0,
            }],
        )
    ])
