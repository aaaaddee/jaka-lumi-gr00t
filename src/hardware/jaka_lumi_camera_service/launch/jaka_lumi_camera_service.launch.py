#!/usr/bin/env python3
# 中文注释说明：
# 1. 启动相机接入状态节点。
# 2. Orbbec 驱动仍需单独启动，本节点只负责订阅和发布健康状态。

from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(
            package="jaka_lumi_camera_service",
            executable="camera_service_node.py",
            name="jaka_lumi_camera_service",
            output="screen",
            parameters=[{
                "color_topic": "/camera/color/image_raw",
                "depth_topic": "/camera/depth/image_raw",
                "status_topic": "/jaka_lumi/camera/status",
                "stale_after_sec": 1.5,
                "publish_period_sec": 1.0,
            }],
        )
    ])
