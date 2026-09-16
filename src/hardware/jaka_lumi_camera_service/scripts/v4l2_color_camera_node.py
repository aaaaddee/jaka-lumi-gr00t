#!/usr/bin/env python3
# 中文注释说明：
# 1. 直接从 Linux V4L2 设备读取彩色图像，绕开 Orbbec ROS2 驱动。
# 2. 用于 RK3566 上先跑通 RGB 感知链路，发布标准 sensor_msgs/Image。

import time
from typing import Optional

import cv2
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import CameraInfo, Image


class V4L2ColorCameraNode(Node):
    def __init__(self) -> None:
        super().__init__("jaka_lumi_v4l2_color_camera")

        self.device = self.declare_parameter("device", "/dev/video4").value
        self.image_topic = self.declare_parameter("image_topic", "/camera/color/image_raw").value
        self.camera_info_topic = self.declare_parameter(
            "camera_info_topic",
            "/camera/color/camera_info",
        ).value
        self.frame_id = self.declare_parameter("frame_id", "camera_color_optical_frame").value
        self.width = int(self.declare_parameter("width", 640).value)
        self.height = int(self.declare_parameter("height", 400).value)
        self.fps = float(self.declare_parameter("fps", 30.0).value)
        self.fourcc = str(self.declare_parameter("fourcc", "MJPG").value)
        self.reopen_delay_sec = float(self.declare_parameter("reopen_delay_sec", 1.0).value)

        self.image_pub = self.create_publisher(Image, self.image_topic, 10)
        self.camera_info_pub = self.create_publisher(CameraInfo, self.camera_info_topic, 10)

        self.cap: Optional[cv2.VideoCapture] = None
        self.last_reopen_sec = 0.0
        self.open_capture()

        period_sec = 1.0 / self.fps if self.fps > 0 else 1.0 / 30.0
        self.timer = self.create_timer(period_sec, self.capture_once)
        self.get_logger().info(
            "V4L2 color camera ready. device=%s topic=%s size=%dx%d fps=%.1f fourcc=%s"
            % (self.device, self.image_topic, self.width, self.height, self.fps, self.fourcc)
        )

    def open_capture(self) -> None:
        if self.cap is not None:
            self.cap.release()

        self.cap = cv2.VideoCapture(self.device, cv2.CAP_V4L2)
        if self.fourcc:
            self.cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*self.fourcc[:4]))
        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, self.width)
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, self.height)
        self.cap.set(cv2.CAP_PROP_FPS, self.fps)
        self.cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)

        if not self.cap.isOpened():
            self.get_logger().error("Failed to open V4L2 device: %s", self.device)

    def capture_once(self) -> None:
        if self.cap is None or not self.cap.isOpened():
            self.reopen_if_due()
            return

        ok, frame = self.cap.read()
        if not ok or frame is None:
            self.get_logger().warn("Failed to read frame from %s", self.device)
            self.reopen_if_due()
            return

        if len(frame.shape) == 2:
            encoding = "mono8"
            height, width = frame.shape
            step = width
        else:
            encoding = "bgr8"
            height, width = frame.shape[:2]
            step = width * 3

        stamp = self.get_clock().now().to_msg()
        image = Image()
        image.header.stamp = stamp
        image.header.frame_id = self.frame_id
        image.height = int(height)
        image.width = int(width)
        image.encoding = encoding
        image.is_bigendian = False
        image.step = int(step)
        image.data = frame.tobytes()
        self.image_pub.publish(image)

        camera_info = CameraInfo()
        camera_info.header = image.header
        camera_info.width = image.width
        camera_info.height = image.height
        self.camera_info_pub.publish(camera_info)

    def reopen_if_due(self) -> None:
        now_sec = time.time()
        if now_sec - self.last_reopen_sec < self.reopen_delay_sec:
            return
        self.last_reopen_sec = now_sec
        self.open_capture()

    def destroy_node(self) -> bool:
        if self.cap is not None:
            self.cap.release()
        return super().destroy_node()


def main() -> None:
    rclpy.init()
    node = V4L2ColorCameraNode()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
