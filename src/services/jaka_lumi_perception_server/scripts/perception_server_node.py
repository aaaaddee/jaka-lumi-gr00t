#!/usr/bin/env python3
# 中文注释说明：
# 1. 这是感知服务第一版占位节点。
# 2. 当前周期发布一份空快照，表示感知链路边界已经建立，但算法尚未接入。

import rclpy
from rclpy.node import Node
from jaka_lumi_perception_interfaces.msg import PerceptionSnapshot


class PerceptionServerNode(Node):
    def __init__(self) -> None:
        super().__init__("jaka_lumi_perception_server")
        self.snapshot_pub = self.create_publisher(
            PerceptionSnapshot,
            "/jaka_lumi/perception/snapshot",
            10,
        )
        self.timer = self.create_timer(1.0, self.publish_snapshot)

    def publish_snapshot(self) -> None:
        snapshot = PerceptionSnapshot()
        snapshot.stamp = self.get_clock().now().to_msg()
        snapshot.pipeline_name = "placeholder_perception_pipeline"
        snapshot.mode = "standby"
        snapshot.targets = []
        self.snapshot_pub.publish(snapshot)


def main() -> None:
    rclpy.init()
    node = PerceptionServerNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
