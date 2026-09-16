#!/usr/bin/env python3
# 中文注释说明：
# 1. 数字积木抓取 action server。
# 2. 第一版不直接绑定 YOLO/JAKA SDK，而是把标准 action 适配到原 demo 的 ROS2 话题协议。
# 3. 后续把 lumi_node_final.py 的真实执行逻辑移入本包时，上层 action 接口可以保持不变。

import json
import threading
import time
import uuid
from typing import Optional

import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from std_msgs.msg import String

from jaka_lumi_app_interfaces.action import PickPlaceNumberBlock


FINAL_STATUS = {
    "COMPLETED",
    "TRAY_FULL",
    "UNREACHABLE",
    "NOT_RECOGNIZED",
    "TIMEOUT",
    "ERROR",
}


def status_to_message(status_code: str, target_class: str, tray_id: str) -> str:
    block_number = target_class.replace("num", "", 1)
    tray_name = {
        "A": "橙色盘子",
        "B": "黄色盘子",
        "auto": "目标盘子",
    }.get(tray_id, f"{tray_id}盘子")

    if status_code == "COMPLETED":
        return f"已经成功将{block_number}号积木放到{tray_name}"
    if status_code == "TRAY_FULL":
        return f"{tray_name}已满，请清空后再试"
    if status_code == "UNREACHABLE":
        return "机械臂无法到达指定位置，请重试"
    if status_code == "NOT_RECOGNIZED":
        return f"未能识别{block_number}号积木，请确认它在视野范围内"
    if status_code == "TIMEOUT":
        return "执行超时，请重试"
    return "执行抓取命令时出现错误，请重试"


class PickPlaceServiceNode(Node):
    def __init__(self) -> None:
        super().__init__("jaka_lumi_pick_place_service")
        self.callback_group = ReentrantCallbackGroup()

        self.backend = self.declare_parameter("backend", "ros_topics").value
        self.command_topic = self.declare_parameter("command_topic", "/pick_place_cmd").value
        self.status_topic = self.declare_parameter("status_topic", "/pick_place_status").value
        self.action_name = self.declare_parameter(
            "action_name",
            "/jaka_lumi_pick_place/pick_place_number_block",
        ).value
        self.default_timeout_sec = float(
            self.declare_parameter("default_timeout_sec", 45.0).value
        )

        self.command_pub = self.create_publisher(String, self.command_topic, 10)
        self.global_status_sub = self.create_subscription(
            String,
            self.status_topic,
            self._global_status_callback,
            10,
            callback_group=self.callback_group,
        )

        self._goal_lock = threading.Lock()
        self._active_request_id: Optional[str] = None
        self._active_result: Optional[str] = None
        self._active_event = threading.Event()

        self.action_server = ActionServer(
            self,
            PickPlaceNumberBlock,
            self.action_name,
            execute_callback=self.execute_callback,
            goal_callback=self.goal_callback,
            cancel_callback=self.cancel_callback,
            callback_group=self.callback_group,
        )

        self.get_logger().info(
            "Pick-place service ready. action=%s, backend=%s, cmd_topic=%s, status_topic=%s"
            % (self.action_name, self.backend, self.command_topic, self.status_topic)
        )

    def goal_callback(self, goal_request):
        target_class = goal_request.target_class.strip()
        tray_id = goal_request.tray_id.strip()
        error = self._validate_goal(target_class, tray_id)
        if error:
            self.get_logger().warn("Reject pick-place goal: %s", error)
            return GoalResponse.REJECT
        return GoalResponse.ACCEPT

    def cancel_callback(self, _goal_handle):
        return CancelResponse.ACCEPT

    def execute_callback(self, goal_handle):
        goal = goal_handle.request
        target_class = goal.target_class.strip()
        tray_id = goal.tray_id.strip()
        timeout_sec = float(goal.timeout_sec) if goal.timeout_sec > 0 else self.default_timeout_sec

        self._publish_feedback(goal_handle, "validate", "accepted")

        if goal.dry_run:
            self._publish_feedback(goal_handle, "completed", "dry_run")
            goal_handle.succeed()
            return self._make_result(
                True,
                "COMPLETED",
                f"dry-run: {target_class} -> {tray_id}",
                "",
            )

        if self.backend == "mock":
            time.sleep(0.2)
            self._publish_feedback(goal_handle, "completed", "mock_completed")
            goal_handle.succeed()
            return self._make_result(
                True,
                "COMPLETED",
                status_to_message("COMPLETED", target_class, tray_id),
                "",
            )

        if self.backend != "ros_topics":
            goal_handle.abort()
            return self._make_result(
                False,
                "ERROR",
                f"unsupported backend: {self.backend}",
                "dispatch",
            )

        status_code = self._dispatch_via_ros_topics(
            goal_handle,
            target_class,
            tray_id,
            timeout_sec,
        )
        success = status_code == "COMPLETED"
        message = status_to_message(status_code, target_class, tray_id)
        failed_stage = "" if success else "pick_place"

        if success:
            goal_handle.succeed()
        elif status_code == "TIMEOUT":
            goal_handle.abort()
        elif goal_handle.is_cancel_requested:
            goal_handle.canceled()
            failed_stage = "canceled"
        else:
            goal_handle.abort()

        return self._make_result(success, status_code, message, failed_stage)

    def _dispatch_via_ros_topics(
        self,
        goal_handle,
        target_class: str,
        tray_id: str,
        timeout_sec: float,
    ) -> str:
        request_id = uuid.uuid4().hex
        reply_topic = f"{self.status_topic.rstrip('/')}/reply_{request_id}"

        with self._goal_lock:
            self._active_request_id = request_id
            self._active_result = None
            self._active_event.clear()

        def reply_callback(msg: String) -> None:
            self._accept_status(msg.data, request_id=request_id)

        reply_sub = self.create_subscription(
            String,
            reply_topic,
            reply_callback,
            10,
            callback_group=self.callback_group,
        )

        payload = {
            "target": target_class,
            "policy": tray_id,
            "reply": reply_topic,
            "request_id": request_id,
        }

        msg = String()
        msg.data = json.dumps(payload, ensure_ascii=False)
        self._publish_feedback(goal_handle, "dispatch", msg.data)
        self.command_pub.publish(msg)

        self._publish_feedback(goal_handle, "waiting_result", reply_topic)
        start_time = time.time()
        try:
            while time.time() - start_time < timeout_sec:
                if goal_handle.is_cancel_requested:
                    return "ERROR"
                if self._active_event.wait(timeout=0.1):
                    with self._goal_lock:
                        result = self._active_result or "ERROR"
                    return result
            return "TIMEOUT"
        finally:
            try:
                self.destroy_subscription(reply_sub)
            except Exception as exc:
                self.get_logger().debug("destroy reply subscription failed: %s", exc)
            with self._goal_lock:
                if self._active_request_id == request_id:
                    self._active_request_id = None
                    self._active_result = None
                    self._active_event.clear()

    def _global_status_callback(self, msg: String) -> None:
        self._accept_status(msg.data, request_id=None)

    def _accept_status(self, raw_status: str, request_id: Optional[str]) -> None:
        status = raw_status.strip().upper()
        if status not in FINAL_STATUS:
            return

        with self._goal_lock:
            if self._active_request_id is None:
                return
            if request_id is not None and request_id != self._active_request_id:
                return
            self._active_result = status
            self._active_event.set()

    def _publish_feedback(self, goal_handle, stage: str, status: str) -> None:
        feedback = PickPlaceNumberBlock.Feedback()
        feedback.stage = stage
        feedback.status = status
        goal_handle.publish_feedback(feedback)

    def _make_result(
        self,
        success: bool,
        status_code: str,
        message: str,
        failed_stage: str,
    ):
        result = PickPlaceNumberBlock.Result()
        result.success = success
        result.status_code = status_code
        result.message = message
        result.failed_stage = failed_stage
        return result

    def _validate_goal(self, target_class: str, tray_id: str) -> Optional[str]:
        if target_class not in {f"num{i}" for i in range(10)}:
            return f"target_class must be num0-num9, got '{target_class}'"
        if tray_id not in {"A", "B", "auto"}:
            return f"tray_id must be A, B, or auto, got '{tray_id}'"
        return None


def main() -> None:
    rclpy.init()
    node = PickPlaceServiceNode()
    executor = MultiThreadedExecutor(num_threads=2)
    executor.add_node(node)
    try:
        executor.spin()
    finally:
        executor.shutdown()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
