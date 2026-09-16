#!/usr/bin/env python3
# 中文注释说明：
# 1. 这是 Agent 服务的轻量意图解析节点。
# 2. 当前先用规则解析 LUMI 数字积木抓取指令，后续可替换或叠加 LLM。

import json
import re
from typing import Optional, Tuple

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from std_msgs.msg import String

from jaka_lumi_app_interfaces.action import PickPlaceNumberBlock


ACTION_WORDS = ("把", "放", "拿", "抓", "移", "搬", "取")

NUMBER_MAPPING = {
    "0": "0", "零": "0",
    "1": "1", "一": "1", "1号": "1", "1號": "1", "一号": "1", "一號": "1",
    "2": "2", "二": "2", "两": "2", "2号": "2", "2號": "2", "二号": "2", "二號": "2",
    "3": "3", "三": "3", "3号": "3", "3號": "3", "三号": "3", "三號": "3",
    "4": "4", "四": "4", "4号": "4", "4號": "4", "四号": "4", "四號": "4",
    "5": "5", "五": "5", "5号": "5", "5號": "5", "五号": "5", "五號": "5",
    "6": "6", "六": "6", "6号": "6", "6號": "6", "六号": "6", "六號": "6",
    "7": "7", "七": "7", "7号": "7", "7號": "7", "七号": "7", "七號": "7",
    "8": "8", "八": "8", "8号": "8", "8號": "8", "八号": "8", "八號": "8",
    "9": "9", "九": "9", "9号": "9", "9號": "9", "九号": "9", "九號": "9",
}

ORANGE_WORDS = ("橙色", "橙", "橘色", "橘", "橙色盘子", "橙盘子", "橘色盘子", "重色")
YELLOW_WORDS = ("黄色", "黄", "黄色盘子", "黄盘子", "黄色磐子", "黄色的磐子")
BLOCK_SYNONYMS = {
    "金木": "积木",
    "木块": "积木",
}


class AgentServiceNode(Node):
    def __init__(self) -> None:
        super().__init__("jaka_lumi_agent_service")
        self.pick_place_action_name = self.declare_parameter(
            "pick_place_action_name",
            "/jaka_lumi_pick_place/pick_place_number_block",
        ).value
        self.default_timeout_sec = float(
            self.declare_parameter("pick_place_timeout_sec", 45.0).value
        )

        self.user_input_sub = self.create_subscription(
            String,
            "/jaka_lumi/agent/user_input",
            self.user_input_callback,
            10,
        )
        self.skill_request_pub = self.create_publisher(
            String,
            "/jaka_lumi/agent/skill_request",
            10,
        )
        self.reply_pub = self.create_publisher(
            String,
            "/jaka_lumi/agent/reply_text",
            10,
        )
        self.speech_output_pub = self.create_publisher(
            String,
            "/jaka_lumi/speech/output_text",
            10,
        )
        self.pick_place_client = ActionClient(
            self,
            PickPlaceNumberBlock,
            self.pick_place_action_name,
        )

        self.get_logger().info(
            "Agent service ready. pick_place_action=%s" % self.pick_place_action_name
        )

    def user_input_callback(self, msg: String) -> None:
        text = msg.data.strip()
        parsed = parse_pick_place_text(text)
        if parsed is None:
            self._publish_reply("请给指令如：把二号积木放到橙色盘子")
            return

        target_class, tray_id = parsed
        request_payload = {
            "skill_name": "pick_place_number_block",
            "target_class": target_class,
            "tray_id": tray_id,
            "source_text": text,
        }
        request = String()
        request.data = json.dumps(request_payload, ensure_ascii=False)
        self.skill_request_pub.publish(request)

        if not self.pick_place_client.wait_for_server(timeout_sec=0.1):
            self._publish_reply("抓取服务暂未启动，请先启动 pick_place_service")
            return

        goal_msg = PickPlaceNumberBlock.Goal()
        goal_msg.target_class = target_class
        goal_msg.tray_id = tray_id
        goal_msg.dry_run = False
        goal_msg.timeout_sec = self.default_timeout_sec

        block_number = target_class.replace("num", "", 1)
        self._publish_reply(f"收到，准备抓取{block_number}号积木")
        send_future = self.pick_place_client.send_goal_async(
            goal_msg,
            feedback_callback=self.pick_place_feedback_callback,
        )
        send_future.add_done_callback(self.pick_place_goal_response_callback)

    def pick_place_feedback_callback(self, feedback_msg) -> None:
        feedback = feedback_msg.feedback
        self.get_logger().info(
            "pick-place feedback: stage=%s status=%s",
            feedback.stage,
            feedback.status,
        )

    def pick_place_goal_response_callback(self, future) -> None:
        goal_handle = future.result()
        if not goal_handle.accepted:
            self._publish_reply("抓取请求被拒绝，请检查目标编号和托盘配置")
            return

        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(self.pick_place_result_callback)

    def pick_place_result_callback(self, future) -> None:
        result = future.result().result
        self._publish_reply(result.message)

    def _publish_reply(self, text: str) -> None:
        msg = String()
        msg.data = text
        self.reply_pub.publish(msg)
        self.speech_output_pub.publish(msg)
        self.get_logger().info("reply: %s", text)


def parse_pick_place_text(text: str) -> Optional[Tuple[str, str]]:
    processed = text.strip()
    for old, new in BLOCK_SYNONYMS.items():
        processed = processed.replace(old, new)

    if not any(word in processed for word in ACTION_WORDS):
        return None

    number = parse_number(processed)
    tray_id = parse_tray(processed)
    if number is None or tray_id is None:
        return None
    return f"num{number}", tray_id


def parse_number(text: str) -> Optional[str]:
    match = re.search(r"num([0-9])", text, re.IGNORECASE)
    if match:
        return match.group(1)

    for key in sorted(NUMBER_MAPPING.keys(), key=len, reverse=True):
        if key in text:
            return NUMBER_MAPPING[key]
    return None


def parse_tray(text: str) -> Optional[str]:
    if any(word in text for word in ORANGE_WORDS):
        return "A"
    if any(word in text for word in YELLOW_WORDS):
        return "B"
    if "A区" in text or "A盘" in text or "a区" in text or "a盘" in text:
        return "A"
    if "B区" in text or "B盘" in text or "b区" in text or "b盘" in text:
        return "B"
    return None


def main() -> None:
    rclpy.init()
    node = AgentServiceNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
