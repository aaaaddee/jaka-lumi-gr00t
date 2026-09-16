#!/usr/bin/env python3
# 中文注释说明：
# 1. 订阅 Orbbec ROS2 彩色/深度图像话题。
# 2. 周期发布相机健康状态 JSON，给调试、感知节点和状态中枢使用。

import json
import time
from dataclasses import dataclass
from typing import Optional

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_msgs.msg import String


@dataclass
class StreamState:
    topic: str
    frame_count: int = 0
    last_stamp_sec: Optional[float] = None
    last_receive_sec: Optional[float] = None
    width: int = 0
    height: int = 0
    encoding: str = ""
    frame_id: str = ""
    fps: float = 0.0
    _window_start_sec: Optional[float] = None
    _window_count: int = 0

    def update(self, msg: Image, receive_sec: float) -> None:
        self.frame_count += 1
        self._window_count += 1
        if self._window_start_sec is None:
            self._window_start_sec = receive_sec

        elapsed = receive_sec - self._window_start_sec
        if elapsed >= 1.0:
            self.fps = self._window_count / elapsed
            self._window_start_sec = receive_sec
            self._window_count = 0

        self.last_stamp_sec = float(msg.header.stamp.sec) + float(msg.header.stamp.nanosec) * 1e-9
        self.last_receive_sec = receive_sec
        self.width = int(msg.width)
        self.height = int(msg.height)
        self.encoding = msg.encoding
        self.frame_id = msg.header.frame_id

    def as_dict(self, now_sec: float, stale_after_sec: float) -> dict:
        age_sec = None
        alive = False
        if self.last_receive_sec is not None:
            age_sec = max(0.0, now_sec - self.last_receive_sec)
            alive = age_sec <= stale_after_sec

        return {
            "topic": self.topic,
            "alive": alive,
            "frame_count": self.frame_count,
            "age_sec": age_sec,
            "width": self.width,
            "height": self.height,
            "encoding": self.encoding,
            "frame_id": self.frame_id,
            "fps": round(self.fps, 2),
        }


class CameraServiceNode(Node):
    def __init__(self) -> None:
        super().__init__("jaka_lumi_camera_service")
        self.color_topic = self.declare_parameter("color_topic", "/camera/color/image_raw").value
        self.depth_topic = self.declare_parameter("depth_topic", "/camera/depth/image_raw").value
        self.status_topic = self.declare_parameter("status_topic", "/jaka_lumi/camera/status").value
        self.require_depth = bool(self.declare_parameter("require_depth", True).value)
        self.stale_after_sec = float(self.declare_parameter("stale_after_sec", 1.5).value)
        publish_period_sec = float(self.declare_parameter("publish_period_sec", 1.0).value)

        self.color_state = StreamState(topic=self.color_topic)
        self.depth_state = StreamState(topic=self.depth_topic)

        self.status_pub = self.create_publisher(String, self.status_topic, 10)
        self.color_sub = self.create_subscription(
            Image,
            self.color_topic,
            self.color_callback,
            qos_profile_sensor_data,
        )
        self.depth_sub = self.create_subscription(
            Image,
            self.depth_topic,
            self.depth_callback,
            qos_profile_sensor_data,
        )
        self.timer = self.create_timer(publish_period_sec, self.publish_status)

        self.get_logger().info(
            "Camera service ready. color=%s, depth=%s, status=%s"
            % (self.color_topic, self.depth_topic, self.status_topic)
        )

    def color_callback(self, msg: Image) -> None:
        self.color_state.update(msg, time.time())

    def depth_callback(self, msg: Image) -> None:
        self.depth_state.update(msg, time.time())

    def publish_status(self) -> None:
        now_sec = time.time()
        color = self.color_state.as_dict(now_sec, self.stale_after_sec)
        depth = self.depth_state.as_dict(now_sec, self.stale_after_sec)
        status = {
            "stamp_sec": now_sec,
            "connected": bool(color["alive"] and (depth["alive"] or not self.require_depth)),
            "require_depth": self.require_depth,
            "color": color,
            "depth": depth,
        }

        msg = String()
        msg.data = json.dumps(status, ensure_ascii=False)
        self.status_pub.publish(msg)

        if status["connected"]:
            self.get_logger().debug(f"camera connected: {msg.data}")
        else:
            self.get_logger().warn(
                f"camera waiting: color_alive={color['alive']} depth_alive={depth['alive']}"
            )


def main() -> None:
    rclpy.init()
    node = CameraServiceNode()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
