#!/usr/bin/env python3
# 中文注释说明：
# 1. 这是语音服务第一版占位节点。
# 2. 当前不接 ASR / TTS，只保留输入输出文本边界。

import rclpy
from rclpy.node import Node
from std_msgs.msg import String

# 语音服务占位节点，接收输入文本并发布回复文本，目前仅作为接口占位，后续将接入 ASR / TTS 模块。
class SpeechServiceNode(Node):
    def __init__(self) -> None:
        super().__init__("jaka_lumi_speech_service")
        self.input_sub = self.create_subscription(
            String,
            "/jaka_lumi/speech/input_text",
            self.input_callback,
            10,
        )
        self.output_pub = self.create_publisher(
            String,
            "/jaka_lumi/speech/output_text",
            10,
        )

    def input_callback(self, msg: String) -> None:
        reply = String()
        reply.data = f"speech_service_placeholder received: {msg.data}"
        self.output_pub.publish(reply)


def main() -> None:
    rclpy.init()
    node = SpeechServiceNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
