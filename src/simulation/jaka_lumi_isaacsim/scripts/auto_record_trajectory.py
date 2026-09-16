#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Execute one real-robot waypoint episode and control dataset recording."""

import argparse
import math
import sys
import time
from pathlib import Path

import rclpy
import yaml
from action_msgs.msg import GoalStatus
from ament_index_python.packages import get_package_share_directory
from control_msgs.action import FollowJointTrajectory
from rclpy.action import ActionClient
from rclpy.node import Node
from std_msgs.msg import Bool, String
from trajectory_msgs.msg import JointTrajectoryPoint


JOINT_LIMITS_RAD = [
    (-6.2831, 6.2831),
    (-2.1816, 2.1816),
    (-2.2689, 2.2689),
    (-6.2831, 6.2831),
    (-2.0943, 2.0943),
    (-6.2831, 6.2831),
]


def default_config_path():
    try:
        share_dir = Path(get_package_share_directory("jaka_lumi_isaacsim"))
        return share_dir / "config" / "real_stack_trajectory_001.yaml"
    except Exception:
        source_config = Path(__file__).resolve().parent.parent / "config" / "real_stack_trajectory_001.yaml"
        return source_config


def load_config(path):
    payload = yaml.safe_load(Path(path).read_text(encoding="utf-8"))
    if not isinstance(payload, dict):
        raise ValueError("trajectory config must be a mapping")
    return payload


def duration_msg(seconds):
    seconds = max(float(seconds), 0.0)
    whole = int(seconds)
    nanoseconds = int(round((seconds - whole) * 1_000_000_000))
    if nanoseconds >= 1_000_000_000:
        whole += 1
        nanoseconds -= 1_000_000_000
    from builtin_interfaces.msg import Duration

    return Duration(sec=whole, nanosec=nanoseconds)


def points_in_radians(config):
    units = str(config.get("units", "degrees")).lower()
    if units not in ("degrees", "radians"):
        raise ValueError("units must be degrees or radians")

    converted = {}
    for name, point in config.get("points", {}).items():
        joints = point.get("joints", [])
        if len(joints) != 6:
            raise ValueError("point %s must contain 6 joints" % name)
        values = [float(value) for value in joints]
        if units == "degrees":
            values = [math.radians(value) for value in values]
        for index, value in enumerate(values):
            lower, upper = JOINT_LIMITS_RAD[index]
            if not math.isfinite(value) or value < lower or value > upper:
                raise ValueError(
                    "point %s joint %d %.6f rad outside [%.6f, %.6f]"
                    % (name, index + 1, value, lower, upper)
                )
        converted[name] = {
            "joints": values,
            "duration_sec": float(point.get("duration_sec", 8.0)),
            "wait_after_sec": float(point.get("wait_after_sec", 1.0)),
        }
    for required in ("home", "pre_grasp", "grasp", "lift", "pre_place", "place", "retreat"):
        if required not in converted:
            raise ValueError("missing required point: %s" % required)
    return converted


def validate_sequence(config, points):
    sequence = config.get("sequence", [])
    if not sequence:
        raise ValueError("sequence is empty")
    for index, step in enumerate(sequence):
        step_type = step.get("type")
        if step_type == "move":
            if step.get("point") not in points:
                raise ValueError("sequence step %d references unknown point" % index)
        elif step_type == "gripper":
            if step.get("command") not in ("open", "close"):
                raise ValueError("sequence step %d has invalid gripper command" % index)
        else:
            raise ValueError("sequence step %d has invalid type" % index)
    return sequence


class AutoEpisodeExecutor(Node):
    def __init__(self, config, points):
        super().__init__("jaka_lumi_auto_episode_executor")
        self.config = config
        self.points = points
        action_name = config.get(
            "action_server",
            "/jaka_lumi_minicobo_arm_controller/follow_joint_trajectory",
        )
        self.joint_names = list(config.get("joint_names", []))
        if len(self.joint_names) != 6:
            raise ValueError("joint_names must contain 6 names")
        self.action_client = ActionClient(self, FollowJointTrajectory, action_name)
        self.recording_pub = self.create_publisher(String, "/jaka_lumi/vla/recording_control", 10)
        self.gripper_command_pub = self.create_publisher(Bool, "/jaka_lumi/gripper/command", 10)
        self.gripper_state_pub = self.create_publisher(Bool, "/jaka_lumi/gripper/record_state", 10)
        self.last_safety_status = ""
        self.active_goal_handle = None
        self.create_subscription(String, "/jaka_lumi/safety/status", self._safety_cb, 10)

    def _safety_cb(self, msg):
        self.last_safety_status = msg.data

    def wait_for_interfaces(self, timeout_sec):
        self.get_logger().info("waiting for joint action server")
        if not self.action_client.wait_for_server(timeout_sec=timeout_sec):
            raise RuntimeError("joint action server is unavailable")
        deadline = time.monotonic() + timeout_sec
        while self.recording_pub.get_subscription_count() == 0:
            if time.monotonic() >= deadline:
                raise RuntimeError("data collector is not subscribed to recording_control")
            rclpy.spin_once(self, timeout_sec=0.1)
        while self.gripper_command_pub.get_subscription_count() == 0:
            if time.monotonic() >= deadline:
                raise RuntimeError("joint_move server is not subscribed to gripper/command")
            rclpy.spin_once(self, timeout_sec=0.1)

    def publish_recording(self, command):
        msg = String(data=command)
        self.recording_pub.publish(msg)
        rclpy.spin_once(self, timeout_sec=0.1)
        self.get_logger().info("recording_control=%s" % command)

    def set_gripper(self, command, wait_after_sec):
        closed = command == "close"
        self.last_safety_status = ""
        self.gripper_command_pub.publish(Bool(data=closed))
        self.gripper_state_pub.publish(Bool(data=closed))
        deadline = time.monotonic() + max(3.0, float(wait_after_sec) + 2.0)
        expected = "executed:gripper_%s" % command
        while time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.1)
            if self.last_safety_status == expected:
                time.sleep(float(wait_after_sec))
                self.gripper_state_pub.publish(Bool(data=closed))
                self.get_logger().info("gripper %s" % command)
                return
            if self.last_safety_status.startswith("reject:gripper"):
                raise RuntimeError(self.last_safety_status)
        raise RuntimeError("timeout waiting for %s" % expected)

    def move_to(self, point_name):
        point_config = self.points[point_name]
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = self.joint_names
        target = JointTrajectoryPoint()
        target.positions = point_config["joints"]
        target.time_from_start = duration_msg(point_config["duration_sec"])
        goal.trajectory.points = [target]

        self.get_logger().info(
            "moving to %s, requested duration %.1f s"
            % (point_name, point_config["duration_sec"])
        )
        send_future = self.action_client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, send_future, timeout_sec=5.0)
        goal_handle = send_future.result()
        if goal_handle is None or not goal_handle.accepted:
            raise RuntimeError("goal rejected for point %s" % point_name)
        self.active_goal_handle = goal_handle

        result_future = goal_handle.get_result_async()
        timeout = max(45.0, point_config["duration_sec"] + 30.0)
        rclpy.spin_until_future_complete(self, result_future, timeout_sec=timeout)
        result = result_future.result()
        if result is None:
            goal_handle.cancel_goal_async()
            raise RuntimeError("timeout moving to point %s" % point_name)
        self.active_goal_handle = None
        if result.status != GoalStatus.STATUS_SUCCEEDED:
            raise RuntimeError("move to %s failed with status %d" % (point_name, result.status))
        if result.result.error_code != FollowJointTrajectory.Result.SUCCESSFUL:
            raise RuntimeError(
                "move to %s failed: %s" % (point_name, result.result.error_string)
            )
        time.sleep(point_config["wait_after_sec"])

    def cancel_active_goal(self):
        if self.active_goal_handle is None:
            return
        cancel_future = self.active_goal_handle.cancel_goal_async()
        rclpy.spin_until_future_complete(self, cancel_future, timeout_sec=3.0)
        self.active_goal_handle = None

    def execute_episode(self):
        recording = self.config.get("recording", {})
        self.get_logger().info("initializing at home outside recording")
        self.move_to("home")
        self.set_gripper("open", wait_after_sec=1.0)
        time.sleep(float(recording.get("settle_before_start_sec", 1.0)))

        self.publish_recording("start")
        time.sleep(0.5)
        try:
            for step in self.config["sequence"]:
                if step["type"] == "move":
                    self.move_to(step["point"])
                else:
                    self.set_gripper(
                        step["command"],
                        wait_after_sec=float(step.get("wait_after_sec", 1.0)),
                    )
        except Exception:
            self.publish_recording("stop_failure")
            raise

        self.publish_recording("stop_success")
        time.sleep(float(recording.get("settle_after_stop_sec", 1.0)))
        self.get_logger().info("episode completed successfully")


def print_summary(config, points):
    print("trajectory:", config.get("trajectory_name", "unnamed"))
    print("units: radians after validation")
    for name, point in points.items():
        degrees = [round(math.degrees(value), 3) for value in point["joints"]]
        print("  %-12s %s duration=%.1fs" % (name, degrees, point["duration_sec"]))
    print("sequence:")
    for step in config["sequence"]:
        print(" ", step)


def main(args=None):
    parser = argparse.ArgumentParser()
    parser.add_argument("--config", default=str(default_config_path()))
    parser.add_argument("--execute", action="store_true")
    parser.add_argument("--interface-timeout", type=float, default=15.0)
    parsed, ros_args = parser.parse_known_args(args)

    try:
        config = load_config(parsed.config)
        points = points_in_radians(config)
        config["sequence"] = validate_sequence(config, points)
    except Exception as exc:
        raise SystemExit("invalid trajectory config: %s" % exc) from exc

    print_summary(config, points)
    if not parsed.execute:
        print("validation only; add --execute to move the real robot")
        return

    rclpy.init(args=ros_args)
    node = AutoEpisodeExecutor(config, points)
    try:
        node.wait_for_interfaces(parsed.interface_timeout)
        node.execute_episode()
    except KeyboardInterrupt:
        node.cancel_active_goal()
        node.publish_recording("stop_failure")
        raise
    except Exception as exc:
        node.cancel_active_goal()
        node.get_logger().error("automatic episode failed: %s" % exc)
        raise SystemExit(1) from exc
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main(sys.argv[1:])
