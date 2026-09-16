#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
GR00T/LeRobot v2 style real-robot data collector for JAKA Lumi.

Records:
  observation.images.cam_high      RGB video
  observation.images.depth_high    normalized depth video for diagnostics
  observation.state                joints + TCP xyz/rotation-vector + observed gripper state
  action                           EEF xyz/rotation-vector delta + observed gripper state
"""

import argparse
import json
import math
import time
from pathlib import Path

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from geometry_msgs.msg import PoseStamped, TwistStamped
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image, JointState
from std_msgs.msg import Bool, String


ARM_JOINT_NAMES = ["l_a1", "l_a2", "l_a3", "l_a4", "l_a5", "l_a6"]
STATE_NAMES = [
    "joint.l_a1",
    "joint.l_a2",
    "joint.l_a3",
    "joint.l_a4",
    "joint.l_a5",
    "joint.l_a6",
    "tcp.x",
    "tcp.y",
    "tcp.z",
    "tcp.rotvec.x",
    "tcp.rotvec.y",
    "tcp.rotvec.z",
    "gripper.observed_closed",
]
ACTION_NAMES = [
    "delta.x",
    "delta.y",
    "delta.z",
    "delta.rotvec.x",
    "delta.rotvec.y",
    "delta.rotvec.z",
    "gripper.observed_closed",
]


def str_to_bool(value):
    if isinstance(value, bool):
        return value
    return str(value).strip().lower() in ("1", "true", "yes", "y", "on")


def normalize_quaternion(quaternion):
    quaternion = np.asarray(quaternion, dtype=np.float64)
    norm = float(np.linalg.norm(quaternion))
    if norm < 1e-12:
        return np.asarray([0.0, 0.0, 0.0, 1.0], dtype=np.float64)
    return quaternion / norm


def multiply_quaternions(left, right):
    lx, ly, lz, lw = left
    rx, ry, rz, rw = right
    return np.asarray([
        lw * rx + lx * rw + ly * rz - lz * ry,
        lw * ry - lx * rz + ly * rw + lz * rx,
        lw * rz + lx * ry - ly * rx + lz * rw,
        lw * rw - lx * rx - ly * ry - lz * rz,
    ], dtype=np.float64)


def quaternion_to_rotation_vector(quaternion):
    quaternion = normalize_quaternion(quaternion)
    if quaternion[3] < 0.0:
        quaternion = -quaternion
    vector_norm = float(np.linalg.norm(quaternion[:3]))
    if vector_norm < 1e-12:
        return 2.0 * quaternion[:3]
    angle = 2.0 * math.atan2(vector_norm, float(quaternion[3]))
    return quaternion[:3] * (angle / vector_norm)


def relative_rotation_vector(previous, current):
    previous = normalize_quaternion(previous)
    current = normalize_quaternion(current)
    previous_inverse = np.asarray(
        [-previous[0], -previous[1], -previous[2], previous[3]], dtype=np.float64
    )
    # Base-frame delta: current = delta * previous.
    delta = multiply_quaternions(current, previous_inverse)
    return quaternion_to_rotation_vector(delta)


class Gr00tLeRobotWriter:
    def __init__(self, root_dir, dataset_name, fps, task_description, robot_type, storage_format="auto"):
        self.root_dir = Path(root_dir)
        self.dataset_name = dataset_name
        self.fps = fps
        self.task_description = task_description
        self.robot_type = robot_type
        self.storage_format = storage_format
        self.dataset_dir = self.root_dir / dataset_name
        self.meta_dir = self.dataset_dir / "meta"
        self.data_dir = self.dataset_dir / "data" / "chunk-000"
        self.rgb_video_dir = self.dataset_dir / "videos" / "chunk-000" / "observation.images.cam_high"
        self.depth_video_dir = self.dataset_dir / "videos" / "chunk-000" / "observation.images.depth_high"
        for path in [self.meta_dir, self.data_dir, self.rgb_video_dir, self.depth_video_dir]:
            path.mkdir(parents=True, exist_ok=True)

        self.episode_count = 0
        self.total_frames = 0
        self.current = None
        self.rgb_shape = [480, 640, 3]
        self.depth_shape = [480, 640, 3]
        self._write_tasks()
        self._load_existing_counts()
        self._write_modality()
        self._write_info()

    def start_episode(self):
        if self.current is not None:
            raise RuntimeError("episode already active")
        episode_index = self.episode_count
        self.current = {
            "episode_index": episode_index,
            "records": [],
            "start_time": time.time(),
            "rgb_writer": None,
            "depth_writer": None,
            "rgb_path": self.rgb_video_dir / f"episode_{episode_index:06d}.mp4",
            "depth_path": self.depth_video_dir / f"episode_{episode_index:06d}.mp4",
        }
        return episode_index

    def add_frame(self, state, action, rgb, depth, timestamp=None):
        if self.current is None:
            return
        if timestamp is None:
            timestamp = time.time() - self.current["start_time"]
        frame_index = len(self.current["records"])
        global_index = self.total_frames + frame_index
        self.current["records"].append({
            "index": global_index,
            "episode_index": self.current["episode_index"],
            "frame_index": frame_index,
            "timestamp": float(timestamp),
            "task_index": 0,
            "observation.state": np.asarray(state, dtype=np.float32).tolist(),
            "action": np.asarray(action, dtype=np.float32).tolist(),
        })
        if rgb is not None:
            self._write_video_frame("rgb_writer", "rgb_path", rgb)
        if depth is not None:
            self._write_video_frame("depth_writer", "depth_path", depth)

    def finish_episode(self, success=True):
        if self.current is None:
            return None
        records = self.current["records"]
        if self.current["rgb_writer"] is not None:
            self.current["rgb_writer"].release()
        if self.current["depth_writer"] is not None:
            self.current["depth_writer"].release()

        episode_index = self.current["episode_index"]
        if not records:
            self.current = None
            return None

        # Observed TCP deltas are measured when the new observation arrives. Move each
        # one back by a frame so action[t] describes the transition from obs[t] to
        # obs[t + 1], which is the alignment expected by behavior-cloning datasets.
        self._align_observed_actions(records)

        data_path = self._write_records(episode_index, records)

        self._append_jsonl(self.meta_dir / "episodes.jsonl", {
            "episode_index": episode_index,
            "tasks": [0],
            "length": len(records),
            "success": bool(success),
            "data_path": str(data_path.relative_to(self.dataset_dir)),
        })
        self.episode_count += 1
        self.total_frames += len(records)
        self.current = None
        self._write_info()
        return data_path

    @staticmethod
    def _align_observed_actions(records):
        if len(records) < 2:
            return
        old_actions = [list(record["action"]) for record in records]
        for index in range(len(records) - 1):
            records[index]["action"] = old_actions[index + 1]
        records[-1]["action"] = [
            0.0,
            0.0,
            0.0,
            0.0,
            0.0,
            0.0,
            float(records[-1]["observation.state"][12]),
        ]

    def _write_records(self, episode_index, records):
        if self.storage_format not in ("auto", "parquet", "jsonl"):
            raise ValueError("storage_format must be auto, parquet, or jsonl")

        if self.storage_format in ("auto", "parquet"):
            data_path = self.data_dir / f"episode_{episode_index:06d}.parquet"
            try:
                import pandas as pd

                pd.DataFrame(records).to_parquet(data_path, index=False)
                return data_path
            except ImportError:
                if self.storage_format == "parquet":
                    raise

        data_path = self.data_dir / f"episode_{episode_index:06d}.jsonl"
        with data_path.open("w", encoding="utf-8") as f:
            for record in records:
                f.write(json.dumps(record, ensure_ascii=False) + "\n")
        return data_path

    def _write_video_frame(self, writer_key, path_key, image):
        frame = self._as_bgr8(image)
        h, w = frame.shape[:2]
        if writer_key == "rgb_writer":
            self.rgb_shape = [h, w, 3]
        elif writer_key == "depth_writer":
            self.depth_shape = [h, w, 3]
        if self.current[writer_key] is None:
            self.current[writer_key] = cv2.VideoWriter(
                str(self.current[path_key]),
                cv2.VideoWriter_fourcc(*"mp4v"),
                self.fps,
                (w, h),
            )
        self.current[writer_key].write(frame)

    def _as_bgr8(self, image):
        if image.ndim == 2:
            if image.dtype != np.uint8:
                image = cv2.normalize(image, None, 0, 255, cv2.NORM_MINMAX).astype(np.uint8)
            return cv2.cvtColor(image, cv2.COLOR_GRAY2BGR)
        if image.dtype != np.uint8:
            image = np.clip(image, 0, 255).astype(np.uint8)
        return cv2.cvtColor(image, cv2.COLOR_RGB2BGR)

    def _write_tasks(self):
        path = self.meta_dir / "tasks.jsonl"
        path.write_text(
            json.dumps({"task_index": 0, "task": self.task_description}, ensure_ascii=False) + "\n",
            encoding="utf-8",
        )
        episodes_path = self.meta_dir / "episodes.jsonl"
        if not episodes_path.exists():
            episodes_path.write_text("", encoding="utf-8")

    def _load_existing_counts(self):
        episodes_path = self.meta_dir / "episodes.jsonl"
        if not episodes_path.exists():
            return
        episode_count = 0
        total_frames = 0
        for line in episodes_path.read_text(encoding="utf-8").splitlines():
            if not line.strip():
                continue
            item = json.loads(line)
            episode_count = max(episode_count, int(item["episode_index"]) + 1)
            total_frames += int(item.get("length", 0))
        self.episode_count = episode_count
        self.total_frames = total_frames

    def _write_modality(self):
        modality = {
            "state": {
                "joints": {"start": 0, "end": 6},
                "tcp_pose": {"start": 6, "end": 12},
                "gripper": {"start": 12, "end": 13},
            },
            "action": {
                "eef_delta": {"start": 0, "end": 6},
                "gripper": {"start": 6, "end": 7},
            },
            "video": {
                "cam_high": {"original_key": "observation.images.cam_high"},
                "depth_high": {"original_key": "observation.images.depth_high"},
            },
            "annotation": {
                "human.task_description": {"original_key": "task_index"}
            },
        }
        (self.meta_dir / "modality.json").write_text(
            json.dumps(modality, indent=2, ensure_ascii=False), encoding="utf-8"
        )

    def _write_info(self):
        info = {
            "codebase_version": "v2.0",
            "robot_type": self.robot_type,
            "fps": self.fps,
            "tcp_orientation_representation": "rotation_vector",
            "action_rotation_representation": "base_frame_rotation_vector_delta",
            "action_alignment": "observation_t_to_observation_t_plus_1",
            "total_episodes": self.episode_count,
            "total_frames": self.total_frames,
            "total_tasks": 1,
            "total_videos": self.episode_count * 2,
            "chunks_size": 1000,
            "data_path": "data/chunk-{episode_chunk:03d}/episode_{episode_index:06d}.parquet",
            "video_path": "videos/chunk-{episode_chunk:03d}/{video_key}/episode_{episode_index:06d}.mp4",
            "features": {
                "observation.state": {
                    "dtype": "float32",
                    "shape": [len(STATE_NAMES)],
                    "names": STATE_NAMES,
                },
                "action": {
                    "dtype": "float32",
                    "shape": [len(ACTION_NAMES)],
                    "names": ACTION_NAMES,
                },
                "observation.images.cam_high": {
                    "dtype": "video",
                    "shape": self.rgb_shape,
                    "names": ["height", "width", "channel"],
                },
                "observation.images.depth_high": {
                    "dtype": "video",
                    "shape": self.depth_shape,
                    "names": ["height", "width", "channel"],
                },
                "timestamp": {"dtype": "float32", "shape": [1]},
                "frame_index": {"dtype": "int64", "shape": [1]},
                "episode_index": {"dtype": "int64", "shape": [1]},
                "task_index": {"dtype": "int64", "shape": [1]},
            },
        }
        (self.meta_dir / "info.json").write_text(
            json.dumps(info, indent=2, ensure_ascii=False), encoding="utf-8"
        )
        (self.dataset_dir / "metadata.json").write_text(
            json.dumps(info, indent=2, ensure_ascii=False), encoding="utf-8"
        )

    def _append_jsonl(self, path, payload):
        with path.open("a", encoding="utf-8") as f:
            f.write(json.dumps(payload, ensure_ascii=False) + "\n")


class DataCollectorNode(Node):
    def __init__(self, parameter_overrides=None):
        super().__init__(
            "lumi_vla_data_collector",
            parameter_overrides=parameter_overrides or [],
            automatically_declare_parameters_from_overrides=False,
        )
        self.declare_parameter("dataset_name", "jaka_lumi_stack_blocks")
        self.declare_parameter("output_dir", "/tmp/lumi_vla_data")
        self.declare_parameter("fps", 10)
        self.declare_parameter("task_desc", "stack the red block on the blue block")
        self.declare_parameter("robot_type", "jaka_lumi_arm_6dof")
        self.declare_parameter("auto_start", False)
        self.declare_parameter("action_source", "tcp_delta")
        self.declare_parameter("require_robot_state", True)
        self.declare_parameter("rgb_topic", "/camera/color/image_raw")
        self.declare_parameter("depth_topic", "/camera/depth/image_raw")
        self.declare_parameter("gripper_state_topic", "/jaka_lumi/gripper/record_state")
        self.declare_parameter("storage_format", "auto")

        self.dataset_name = self.get_parameter("dataset_name").value
        self.output_dir = self.get_parameter("output_dir").value
        self.fps = int(self.get_parameter("fps").value)
        self.task_desc = self.get_parameter("task_desc").value
        self.robot_type = self.get_parameter("robot_type").value
        self.auto_start = bool(self.get_parameter("auto_start").value)
        self.action_source = self.get_parameter("action_source").value
        self.require_robot_state = bool(self.get_parameter("require_robot_state").value)
        self.rgb_topic = self.get_parameter("rgb_topic").value
        self.depth_topic = self.get_parameter("depth_topic").value
        self.gripper_state_topic = self.get_parameter("gripper_state_topic").value
        self.storage_format = self.get_parameter("storage_format").value

        self.writer = Gr00tLeRobotWriter(
            self.output_dir,
            self.dataset_name,
            self.fps,
            self.task_desc,
            self.robot_type,
            self.storage_format,
        )
        self.bridge = CvBridge()
        self.is_recording = False
        self.current_joint_state = None
        self.current_tcp_pose = None
        self.current_tcp_quaternion = None
        self.current_rgb = None
        self.current_depth = None
        self.last_gripper_closed = False
        self.pending_action = np.zeros(7, dtype=np.float32)
        self.previous_tcp_pose = None
        self.previous_tcp_quaternion = None
        self.collected_frames = 0
        self.last_wait_log_time = 0.0

        qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
            depth=10,
        )
        self.create_subscription(JointState, "/joint_states", self._joint_cb, qos)
        self.create_subscription(Image, self.rgb_topic, self._rgb_cb, qos)
        self.create_subscription(Image, self.depth_topic, self._depth_cb, qos)
        self.create_subscription(PoseStamped, "/jaka_lumi/tcp_pose", self._tcp_cb, 10)
        self.create_subscription(Bool, self.gripper_state_topic, self._gripper_state_cb, 10)
        self.create_subscription(TwistStamped, "/jaka_lumi/eef_delta_cmd", self._action_cb, 10)
        self.create_subscription(String, "/jaka_lumi/vla/recording_control", self._recording_cb, 10)
        self.create_timer(1.0 / self.fps, self._collect)

        if self.auto_start:
            self._start_episode()

        self.get_logger().info(
            "collector ready dataset=%s fps=%d rgb=%s depth=%s action_source=%s require_robot_state=%s storage=%s task=%s"
            % (
                self.dataset_name,
                self.fps,
                self.rgb_topic,
                self.depth_topic,
                self.action_source,
                self.require_robot_state,
                self.storage_format,
                self.task_desc,
            )
        )

    def _joint_cb(self, msg):
        pos = []
        for name in ARM_JOINT_NAMES:
            if name in msg.name:
                pos.append(msg.position[msg.name.index(name)])
        if len(pos) == 6:
            self.current_joint_state = np.asarray(pos, dtype=np.float32)

    def _rgb_cb(self, msg):
        try:
            self.current_rgb = self.bridge.imgmsg_to_cv2(msg, desired_encoding="rgb8")
        except Exception as exc:
            self.get_logger().warn("RGB conversion failed: %s" % exc)

    def _depth_cb(self, msg):
        try:
            self.current_depth = self.bridge.imgmsg_to_cv2(msg, desired_encoding="passthrough")
        except Exception as exc:
            self.get_logger().warn("depth conversion failed: %s" % exc)

    def _tcp_cb(self, msg):
        quaternion = normalize_quaternion([
            msg.pose.orientation.x,
            msg.pose.orientation.y,
            msg.pose.orientation.z,
            msg.pose.orientation.w,
        ])
        rotation_vector = quaternion_to_rotation_vector(quaternion)
        self.current_tcp_pose = np.asarray([
            msg.pose.position.x,
            msg.pose.position.y,
            msg.pose.position.z,
            rotation_vector[0],
            rotation_vector[1],
            rotation_vector[2],
        ], dtype=np.float32)
        self.current_tcp_quaternion = quaternion

    def _gripper_state_cb(self, msg):
        self.last_gripper_closed = bool(msg.data)
        self.pending_action[6] = 1.0 if self.last_gripper_closed else 0.0

    def _action_cb(self, msg):
        self.pending_action = np.asarray([
            msg.twist.linear.x,
            msg.twist.linear.y,
            msg.twist.linear.z,
            msg.twist.angular.x,
            msg.twist.angular.y,
            msg.twist.angular.z,
            1.0 if self.last_gripper_closed else 0.0,
        ], dtype=np.float32)

    def _recording_cb(self, msg):
        command = msg.data.strip().lower()
        self.get_logger().info("recording_control received: %s" % command)
        if command == "start":
            self._start_episode()
        elif command in ("stop", "stop_success", "success"):
            self._end_episode(success=True)
        elif command in ("stop_failure", "failure"):
            self._end_episode(success=False)
        else:
            self.get_logger().warn("unknown recording command: %s" % msg.data)

    def _collect(self):
        if not self.is_recording:
            return
        missing = []
        if self.current_rgb is None:
            missing.append("rgb:%s" % self.rgb_topic)
        if self.require_robot_state and self.current_joint_state is None:
            missing.append("joint_states:/joint_states")
        if self.require_robot_state and self.current_tcp_pose is None:
            missing.append("tcp_pose:/jaka_lumi/tcp_pose")
        if missing:
            now = time.time()
            if now - self.last_wait_log_time > 2.0:
                self.get_logger().warn("recording but waiting for %s" % ", ".join(missing))
                self.last_wait_log_time = now
            return

        joint_state = self.current_joint_state
        tcp_pose = self.current_tcp_pose
        if joint_state is None:
            joint_state = np.zeros(6, dtype=np.float32)
        if tcp_pose is None:
            tcp_pose = np.zeros(6, dtype=np.float32)

        action = self._current_action(tcp_pose, self.current_tcp_quaternion)
        state = np.concatenate([
            joint_state,
            tcp_pose,
            np.asarray([1.0 if self.last_gripper_closed else 0.0], dtype=np.float32),
        ])
        self.writer.add_frame(state, action, self.current_rgb, self.current_depth)
        self.collected_frames += 1
        self.pending_action[:6] = 0.0
        self.pending_action[6] = 1.0 if self.last_gripper_closed else 0.0
        self.previous_tcp_pose = tcp_pose.copy()
        self.previous_tcp_quaternion = (
            None
            if self.current_tcp_quaternion is None
            else self.current_tcp_quaternion.copy()
        )

    def _current_action(self, tcp_pose, tcp_quaternion):
        if self.action_source == "command":
            return self.pending_action.copy()
        if self.action_source != "tcp_delta":
            self.get_logger().warn("unknown action_source=%s, using tcp_delta" % self.action_source)

        action = np.zeros(7, dtype=np.float32)
        if self.previous_tcp_pose is not None:
            action[:3] = tcp_pose[:3] - self.previous_tcp_pose[:3]
        if self.previous_tcp_quaternion is not None and tcp_quaternion is not None:
            action[3:6] = relative_rotation_vector(
                self.previous_tcp_quaternion, tcp_quaternion
            )
        action[6] = 1.0 if self.last_gripper_closed else 0.0
        return action

    def _start_episode(self):
        if self.is_recording:
            self.get_logger().warn("already recording")
            return
        episode_index = self.writer.start_episode()
        self.is_recording = True
        self.previous_tcp_pose = None
        self.previous_tcp_quaternion = None
        self.collected_frames = 0
        self.last_wait_log_time = 0.0
        self.get_logger().info("recording episode %06d" % episode_index)

    def _end_episode(self, success=True):
        if not self.is_recording:
            self.get_logger().warn("not recording")
            return
        self.is_recording = False
        path = self.writer.finish_episode(success=success)
        if path is None:
            self.get_logger().warn(
                "episode discarded: no frames. Last seen rgb=%s joint=%s tcp=%s"
                % (
                    self.current_rgb is not None,
                    self.current_joint_state is not None,
                    self.current_tcp_pose is not None,
                )
            )
            return
        self.get_logger().info(
            "episode saved: %s success=%s frames=%d" % (path, success, self.collected_frames)
        )


def main(args=None):
    parser = argparse.ArgumentParser()
    parser.add_argument("--dataset-name", default="jaka_lumi_stack_blocks")
    parser.add_argument("--output-dir", default="/tmp/lumi_vla_data")
    parser.add_argument("--fps", type=int, default=10)
    parser.add_argument("--task-desc", default="stack the red block on the blue block")
    parser.add_argument("--auto-start", action="store_true")
    parser.add_argument("--action-source", choices=["tcp_delta", "command"], default="tcp_delta")
    parser.add_argument("--require-robot-state", default="true")
    parser.add_argument("--no-require-robot-state", action="store_true")
    parser.add_argument("--rgb-topic", default="/camera/color/image_raw")
    parser.add_argument("--depth-topic", default="/camera/depth/image_raw")
    parser.add_argument("--gripper-state-topic", default="/jaka_lumi/gripper/record_state")
    parser.add_argument("--storage-format", choices=["auto", "parquet", "jsonl"], default="auto")
    parsed, ros_args = parser.parse_known_args(args)

    rclpy.init(args=ros_args)
    overrides = [
        rclpy.parameter.Parameter("dataset_name", rclpy.Parameter.Type.STRING, parsed.dataset_name),
        rclpy.parameter.Parameter("output_dir", rclpy.Parameter.Type.STRING, parsed.output_dir),
        rclpy.parameter.Parameter("fps", rclpy.Parameter.Type.INTEGER, parsed.fps),
        rclpy.parameter.Parameter("task_desc", rclpy.Parameter.Type.STRING, parsed.task_desc),
        rclpy.parameter.Parameter("auto_start", rclpy.Parameter.Type.BOOL, parsed.auto_start),
        rclpy.parameter.Parameter("action_source", rclpy.Parameter.Type.STRING, parsed.action_source),
        rclpy.parameter.Parameter("rgb_topic", rclpy.Parameter.Type.STRING, parsed.rgb_topic),
        rclpy.parameter.Parameter("depth_topic", rclpy.Parameter.Type.STRING, parsed.depth_topic),
        rclpy.parameter.Parameter(
            "gripper_state_topic", rclpy.Parameter.Type.STRING, parsed.gripper_state_topic
        ),
        rclpy.parameter.Parameter("storage_format", rclpy.Parameter.Type.STRING, parsed.storage_format),
        rclpy.parameter.Parameter(
            "require_robot_state",
            rclpy.Parameter.Type.BOOL,
            False if parsed.no_require_robot_state else str_to_bool(parsed.require_robot_state),
        ),
    ]
    node = DataCollectorNode(parameter_overrides=overrides)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
