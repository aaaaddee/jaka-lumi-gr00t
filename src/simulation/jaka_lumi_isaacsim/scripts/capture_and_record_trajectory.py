#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Capture joint waypoints from the teach pendant, then execute one episode."""

import argparse
import copy
import math
import threading
import time
from datetime import datetime
from pathlib import Path

import rclpy
import yaml
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import JointState

from auto_record_trajectory import (
    AutoEpisodeExecutor,
    default_config_path,
    points_in_radians,
    validate_sequence,
)


POINT_ORDER = [
    "home",
    "pre_grasp",
    "grasp",
    "lift",
    "pre_place",
    "place",
    "retreat",
]

POINT_HINTS = {
    "home": "安全初始位",
    "pre_grasp": "抓取前接近位",
    "grasp": "夹爪闭合位置",
    "lift": "抓取后的抬升位",
    "pre_place": "放置前接近位",
    "place": "夹爪张开位置",
    "retreat": "放置后的撤离位",
}


class JointWaypointRecorder(Node):
    def __init__(self, joint_names):
        super().__init__("jaka_lumi_joint_waypoint_recorder")
        self.joint_names = list(joint_names)
        self.latest_positions = None
        self.latest_stamp = None
        self.lock = threading.Lock()
        self.create_subscription(JointState, "/joint_states", self._joint_cb, 20)

    def _joint_cb(self, msg):
        positions = []
        for name in self.joint_names:
            if name not in msg.name:
                return
            index = msg.name.index(name)
            if index >= len(msg.position):
                return
            positions.append(float(msg.position[index]))
        with self.lock:
            self.latest_positions = positions
            self.latest_stamp = time.monotonic()

    def snapshot_degrees(self, max_age_sec=1.0):
        with self.lock:
            if self.latest_positions is None or self.latest_stamp is None:
                raise RuntimeError("尚未收到完整的 /joint_states")
            age = time.monotonic() - self.latest_stamp
            if age > max_age_sec:
                raise RuntimeError("/joint_states 已超过 %.1f 秒未更新" % max_age_sec)
            return [round(math.degrees(value), 3) for value in self.latest_positions]


def load_template(path):
    payload = yaml.safe_load(Path(path).read_text(encoding="utf-8"))
    if not isinstance(payload, dict):
        raise ValueError("模板必须是 YAML mapping")
    return payload


def default_output_path(output_dir):
    timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    return Path(output_dir).expanduser().resolve() / ("captured_trajectory_%s.yaml" % timestamp)


def save_config(path, config):
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(
        yaml.safe_dump(config, allow_unicode=True, sort_keys=False),
        encoding="utf-8",
    )


def wait_for_joint_state(node, timeout_sec):
    deadline = time.monotonic() + timeout_sec
    while time.monotonic() < deadline:
        try:
            node.snapshot_degrees(max_age_sec=timeout_sec)
            return
        except RuntimeError:
            time.sleep(0.1)
    raise RuntimeError("等待 /joint_states 超时")


def capture_points(node, template):
    captured = copy.deepcopy(template)
    captured["trajectory_name"] = "captured_%s" % datetime.now().strftime("%Y%m%d_%H%M%S")
    captured["units"] = "degrees"
    points = captured.setdefault("points", {})

    print("\n依次记录 7 个点。每个点调整完成后按 Enter；输入 q 可取消。")
    for index, point_name in enumerate(POINT_ORDER, start=1):
        hint = POINT_HINTS[point_name]
        while True:
            answer = input("\n[%d/7] 请调整到 %s (%s)，完成后按 Enter: " % (index, point_name, hint))
            if answer.strip().lower() == "q":
                raise KeyboardInterrupt
            try:
                joints_deg = node.snapshot_degrees(max_age_sec=1.0)
            except RuntimeError as exc:
                print("无法记录：%s" % exc)
                continue
            point_config = points.setdefault(point_name, {})
            point_config["joints"] = joints_deg
            print("已记录 %s: %s deg" % (point_name, joints_deg))
            break
    return captured


def main(args=None):
    parser = argparse.ArgumentParser()
    parser.add_argument("--template", default=str(default_config_path()))
    parser.add_argument(
        "--output-dir",
        default=str(Path.cwd() / "jaka_data" / "trajectory_configs"),
    )
    parser.add_argument("--output")
    parser.add_argument("--capture-only", action="store_true")
    parser.add_argument("--joint-state-timeout", type=float, default=10.0)
    parser.add_argument("--interface-timeout", type=float, default=15.0)
    parsed, ros_args = parser.parse_known_args(args)

    template = load_template(parsed.template)
    joint_names = template.get("joint_names", [])
    if len(joint_names) != 6:
        raise SystemExit("模板 joint_names 必须包含 6 个关节")

    rclpy.init(args=ros_args)
    recorder = JointWaypointRecorder(joint_names)
    executor = SingleThreadedExecutor()
    executor.add_node(recorder)
    spin_thread = threading.Thread(target=executor.spin, daemon=True)
    spin_thread.start()

    try:
        print("等待 /joint_states...")
        wait_for_joint_state(recorder, parsed.joint_state_timeout)
        config = capture_points(recorder, template)
        points = points_in_radians(config)
        config["sequence"] = validate_sequence(config, points)
        output_path = Path(parsed.output).expanduser().resolve() if parsed.output else default_output_path(parsed.output_dir)
        save_config(output_path, config)
        print("\n配置已保存：%s" % output_path)
    except KeyboardInterrupt:
        print("\n已取消，本轮未执行。")
        return
    finally:
        executor.remove_node(recorder)
        executor.shutdown(timeout_sec=2.0)
        spin_thread.join(timeout=2.0)
        recorder.destroy_node()

    if parsed.capture_only:
        print("capture-only 模式：未执行真机。")
        rclpy.shutdown()
        return

    answer = input(
        "\n请确认相机、采集器、积木和急停均已就绪。按 Enter 自动执行并采集，输入 q 仅保存: "
    )
    if answer.strip().lower() == "q":
        print("配置已保存，本轮未执行。")
        rclpy.shutdown()
        return

    node = AutoEpisodeExecutor(config, points)
    try:
        node.wait_for_interfaces(parsed.interface_timeout)
        node.execute_episode()
    except KeyboardInterrupt:
        node.cancel_active_goal()
        node.publish_recording("stop_failure")
        print("\n执行已中断。")
    except Exception as exc:
        node.cancel_active_goal()
        node.get_logger().error("自动采集失败：%s" % exc)
        raise SystemExit(1) from exc
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
