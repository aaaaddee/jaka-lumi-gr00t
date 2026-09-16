#!/usr/bin/env python3
# 中文注释说明：
# 1. 在 RK3566 上直接使用 /dev/video4 发布彩色图像。
# 2. 同时启动相机健康节点，并允许 RGB-only 模式。

from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(
            package="jaka_lumi_camera_service",
            executable="v4l2_color_camera_node.py",
            name="jaka_lumi_v4l2_color_camera",
            output="screen",
            parameters=[{
                "device": "/dev/video4",
                "image_topic": "/camera/color/image_raw",
                "camera_info_topic": "/camera/color/camera_info",
                "frame_id": "camera_color_optical_frame",
                "width": 640,
                "height": 400,
                "fps": 30.0,
                "fourcc": "MJPG",
            }],
        ),
        Node(
            package="jaka_lumi_camera_service",
            executable="camera_service_node.py",
            name="jaka_lumi_camera_service",
            output="screen",
            parameters=[{
                "color_topic": "/camera/color/image_raw",
                "depth_topic": "/camera/depth/image_raw",
                "status_topic": "/jaka_lumi/camera/status",
                "require_depth": False,
                "stale_after_sec": 1.5,
                "publish_period_sec": 1.0,
            }],
        ),
    ])
