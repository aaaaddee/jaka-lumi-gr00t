#!/usr/bin/env python3
"""Bridge live ROS observations to the official GR00T ZeroMQ policy server."""

import math
import threading
import time

import msgpack
import numpy as np
import rclpy
import zmq
from cv_bridge import CvBridge
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image, JointState
from std_msgs.msg import Bool, Float32MultiArray, String


ARM_JOINT_NAMES = ["l_a1", "l_a2", "l_a3", "l_a4", "l_a5", "l_a6"]


def _msgpack_encode(obj):
    if isinstance(obj, np.ndarray):
        if obj.dtype.kind == "O":
            raise TypeError("object-dtype arrays are not supported")
        contiguous = np.ascontiguousarray(obj)
        return {
            b"nd": True,
            b"type": contiguous.dtype.str,
            b"kind": b"",
            b"shape": contiguous.shape,
            b"data": contiguous.tobytes(),
        }
    if isinstance(obj, (np.bool_, np.number)):
        return {
            b"nd": False,
            b"type": obj.dtype.str,
            b"data": obj.tobytes(),
        }
    raise TypeError("cannot encode %s" % type(obj).__name__)


def _msgpack_decode(obj):
    if not isinstance(obj, dict):
        return obj
    if obj.get("__ModalityConfig__") or obj.get(b"__ModalityConfig__"):
        return obj.get("as_json", obj.get(b"as_json"))
    nd_key = b"nd" if b"nd" in obj else "nd" if "nd" in obj else None
    if nd_key is None:
        return obj
    type_key = b"type" if b"type" in obj else "type"
    data_key = b"data" if b"data" in obj else "data"
    dtype = np.dtype(obj[type_key])
    if bool(obj[nd_key]):
        kind_key = b"kind" if b"kind" in obj else "kind"
        if obj.get(kind_key, b"") in (b"O", "O"):
            raise ValueError("refusing object-dtype ndarray payload")
        shape_key = b"shape" if b"shape" in obj else "shape"
        return np.frombuffer(obj[data_key], dtype=dtype).reshape(tuple(obj[shape_key]))
    return np.frombuffer(obj[data_key], dtype=dtype)[0]


class LightweightPolicyClient:
    """Small client compatible with GR00T PolicyServer without installing GR00T."""

    def __init__(self, host, port, timeout_ms):
        self.host = host
        self.port = int(port)
        self.timeout_ms = int(timeout_ms)
        self.context = zmq.Context()
        self._init_socket()

    def _init_socket(self):
        if hasattr(self, "socket"):
            self.socket.close(linger=0)
        self.socket = self.context.socket(zmq.REQ)
        self.socket.setsockopt(zmq.RCVTIMEO, self.timeout_ms)
        self.socket.setsockopt(zmq.SNDTIMEO, self.timeout_ms)
        self.socket.setsockopt(zmq.LINGER, 0)
        self.socket.connect("tcp://%s:%d" % (self.host, self.port))

    def call_endpoint(self, endpoint, data=None, requires_input=True):
        request = {"endpoint": endpoint}
        if requires_input:
            request["data"] = data or {}
        try:
            self.socket.send(msgpack.packb(request, default=_msgpack_encode))
            response = msgpack.unpackb(
                self.socket.recv(), object_hook=_msgpack_decode, raw=False
            )
        except zmq.error.Again:
            self._init_socket()
            raise TimeoutError("policy server request timed out")
        if isinstance(response, dict) and "error" in response:
            raise RuntimeError("policy server error: %s" % response["error"])
        return response

    def ping(self):
        try:
            self.call_endpoint("ping", requires_input=False)
            return True
        except (TimeoutError, zmq.error.ZMQError):
            return False

    def get_action(self, observation):
        response = self.call_endpoint(
            "get_action", {"observation": observation, "options": None}
        )
        return tuple(response)

    def reset(self):
        return self.call_endpoint("reset", {"options": None})

    def get_modality_config(self):
        return self.call_endpoint("get_modality_config", requires_input=False)


def normalize_quaternion(quaternion):
    quaternion = np.asarray(quaternion, dtype=np.float64)
    norm = float(np.linalg.norm(quaternion))
    if norm < 1e-12:
        return np.asarray([0.0, 0.0, 0.0, 1.0], dtype=np.float64)
    return quaternion / norm


def quaternion_to_rotation_vector(quaternion):
    quaternion = normalize_quaternion(quaternion)
    if quaternion[3] < 0.0:
        quaternion = -quaternion
    vector_norm = float(np.linalg.norm(quaternion[:3]))
    if vector_norm < 1e-12:
        return 2.0 * quaternion[:3]
    angle = 2.0 * math.atan2(vector_norm, float(quaternion[3]))
    return quaternion[:3] * (angle / vector_norm)


def clip_vector_norm(vector, max_norm):
    vector = np.asarray(vector, dtype=np.float32)
    if max_norm <= 0.0:
        return np.zeros_like(vector)
    norm = float(np.linalg.norm(vector))
    if norm > max_norm:
        vector = vector * (max_norm / norm)
    return vector


class Gr00tZmqPolicyAdapter(Node):
    def __init__(self):
        super().__init__("jaka_lumi_gr00t_zmq_policy_adapter")

        self.declare_parameter("server_host", "127.0.0.1")
        self.declare_parameter("server_port", 5555)
        self.declare_parameter("request_timeout_ms", 15000)
        self.declare_parameter("inference_hz", 1.0)
        self.declare_parameter("task_description", "put the eraser into the metal container")
        self.declare_parameter("rgb_topic", "/camera/color/image_raw")
        self.declare_parameter("joint_topic", "/joint_states")
        self.declare_parameter("tcp_topic", "/jaka_lumi/tcp_pose")
        self.declare_parameter("gripper_state_topic", "/jaka_lumi/gripper/record_state")
        self.declare_parameter("action_topic", "/jaka_lumi/gr00t/action")
        self.declare_parameter("status_topic", "/jaka_lumi/gr00t/status")
        self.declare_parameter("image_timeout_sec", 0.5)
        self.declare_parameter("state_timeout_sec", 0.5)
        self.declare_parameter("action_scale", 0.25)
        self.declare_parameter("max_translation_m", 0.005)
        self.declare_parameter("max_rotation_rad", 0.0174533)
        self.declare_parameter("gripper_close_threshold", 0.7)
        self.declare_parameter("gripper_open_threshold", 0.3)

        self.inference_hz = max(0.1, float(self.get_parameter("inference_hz").value))
        self.task_description = str(self.get_parameter("task_description").value)
        self.image_timeout_sec = float(self.get_parameter("image_timeout_sec").value)
        self.state_timeout_sec = float(self.get_parameter("state_timeout_sec").value)
        self.action_scale = float(self.get_parameter("action_scale").value)
        self.max_translation_m = float(self.get_parameter("max_translation_m").value)
        self.max_rotation_rad = float(self.get_parameter("max_rotation_rad").value)
        self.gripper_close_threshold = float(
            self.get_parameter("gripper_close_threshold").value
        )
        self.gripper_open_threshold = float(
            self.get_parameter("gripper_open_threshold").value
        )

        self.bridge = CvBridge()
        self.lock = threading.Lock()
        self.rgb = None
        self.joints = None
        self.tcp_pose = None
        self.gripper_closed = False
        self.last_gripper_command = False
        self.rgb_time = 0.0
        self.joints_time = 0.0
        self.tcp_time = 0.0
        self.gripper_time = 0.0
        self.request_active = False
        self.last_wait_log_time = 0.0

        qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
            depth=2,
        )
        self.create_subscription(
            Image, str(self.get_parameter("rgb_topic").value), self._rgb_cb, qos
        )
        self.create_subscription(
            JointState, str(self.get_parameter("joint_topic").value), self._joint_cb, qos
        )
        self.create_subscription(
            PoseStamped, str(self.get_parameter("tcp_topic").value), self._tcp_cb, 10
        )
        self.create_subscription(
            Bool,
            str(self.get_parameter("gripper_state_topic").value),
            self._gripper_cb,
            10,
        )
        self.action_pub = self.create_publisher(
            Float32MultiArray, str(self.get_parameter("action_topic").value), 10
        )
        self.status_pub = self.create_publisher(
            String, str(self.get_parameter("status_topic").value), 10
        )

        self.client = LightweightPolicyClient(
            host=str(self.get_parameter("server_host").value),
            port=int(self.get_parameter("server_port").value),
            timeout_ms=int(self.get_parameter("request_timeout_ms").value),
        )
        if not self.client.ping():
            raise RuntimeError("GR00T policy server ping failed")
        modality = self.client.get_modality_config()
        self.get_logger().info("policy server connected; modalities=%s" % modality)
        self.client.reset()

        self.create_timer(1.0 / self.inference_hz, self._timer_cb)
        self._publish_status("ready")
        self.get_logger().info(
            "GR00T adapter ready at %.2f Hz; output is diagnostic action only" % self.inference_hz
        )

    def _publish_status(self, text):
        self.status_pub.publish(String(data=str(text)))

    def _rgb_cb(self, msg):
        try:
            rgb = self.bridge.imgmsg_to_cv2(msg, desired_encoding="rgb8")
        except Exception as exc:
            self.get_logger().warn("RGB conversion failed: %s" % exc)
            return
        with self.lock:
            self.rgb = np.ascontiguousarray(rgb, dtype=np.uint8)
            self.rgb_time = time.monotonic()

    def _joint_cb(self, msg):
        positions = []
        for name in ARM_JOINT_NAMES:
            if name not in msg.name:
                return
            positions.append(msg.position[msg.name.index(name)])
        with self.lock:
            self.joints = np.asarray(positions, dtype=np.float32)
            self.joints_time = time.monotonic()

    def _tcp_cb(self, msg):
        quaternion = [
            msg.pose.orientation.x,
            msg.pose.orientation.y,
            msg.pose.orientation.z,
            msg.pose.orientation.w,
        ]
        rotvec = quaternion_to_rotation_vector(quaternion)
        tcp_pose = np.asarray(
            [
                msg.pose.position.x,
                msg.pose.position.y,
                msg.pose.position.z,
                rotvec[0],
                rotvec[1],
                rotvec[2],
            ],
            dtype=np.float32,
        )
        with self.lock:
            self.tcp_pose = tcp_pose
            self.tcp_time = time.monotonic()

    def _gripper_cb(self, msg):
        with self.lock:
            self.gripper_closed = bool(msg.data)
            self.last_gripper_command = bool(msg.data)
            self.gripper_time = time.monotonic()

    def _snapshot(self):
        now = time.monotonic()
        with self.lock:
            missing = []
            if self.rgb is None or now - self.rgb_time > self.image_timeout_sec:
                missing.append("rgb")
            if self.joints is None or now - self.joints_time > self.state_timeout_sec:
                missing.append("joints")
            if self.tcp_pose is None or now - self.tcp_time > self.state_timeout_sec:
                missing.append("tcp_pose")
            if missing:
                return None, missing
            observation = {
                "video": {"cam_high": self.rgb[None, None, ...].copy()},
                "state": {
                    "joints": self.joints[None, None, ...].copy(),
                    "tcp_pose": self.tcp_pose[None, None, ...].copy(),
                    "gripper": np.asarray(
                        [[[1.0 if self.gripper_closed else 0.0]]],
                        dtype=np.float32,
                    ),
                },
                "language": {
                    "annotation.human.task_description": [[self.task_description]]
                },
            }
        return observation, []

    def _first_action(self, action):
        eef = np.asarray(action["eef_delta"], dtype=np.float32)
        gripper = np.asarray(action["gripper"], dtype=np.float32)
        if eef.ndim == 3:
            eef = eef[0]
        if gripper.ndim == 3:
            gripper = gripper[0]
        if eef.ndim != 2 or eef.shape[0] < 1 or eef.shape[1] != 6:
            raise ValueError("unexpected eef_delta shape %s" % (eef.shape,))
        if gripper.ndim not in (1, 2) or gripper.shape[0] < 1:
            raise ValueError("unexpected gripper shape %s" % (gripper.shape,))

        raw = eef[0].copy()
        if not np.all(np.isfinite(raw)):
            raise ValueError("non-finite EEF action")
        scaled = raw * self.action_scale
        scaled[:3] = clip_vector_norm(scaled[:3], self.max_translation_m)
        scaled[3:6] = clip_vector_norm(scaled[3:6], self.max_rotation_rad)

        gripper_value = float(np.ravel(gripper[0])[0])
        if not math.isfinite(gripper_value):
            raise ValueError("non-finite gripper action")
        if gripper_value >= self.gripper_close_threshold:
            self.last_gripper_command = True
        elif gripper_value <= self.gripper_open_threshold:
            self.last_gripper_command = False

        command = np.concatenate(
            [scaled, np.asarray([float(self.last_gripper_command)], dtype=np.float32)]
        )
        return raw, gripper_value, command

    def _timer_cb(self):
        if self.request_active:
            return
        observation, missing = self._snapshot()
        if observation is None:
            now = time.monotonic()
            if now - self.last_wait_log_time > 2.0:
                self.get_logger().warn("waiting for fresh observation: %s" % ", ".join(missing))
                self.last_wait_log_time = now
            self._publish_status("waiting:" + ",".join(missing))
            return

        self.request_active = True
        started = time.monotonic()
        try:
            action, _ = self.client.get_action(observation)
            raw, raw_gripper, command = self._first_action(action)
            latency = time.monotonic() - started
            self.action_pub.publish(Float32MultiArray(data=command.tolist()))
            self._publish_status("ok:latency=%.3f" % latency)
            self.get_logger().info(
                "latency=%.3fs raw_eef=%s raw_gripper=%.3f safe_action=%s"
                % (
                    latency,
                    np.array2string(raw, precision=4, suppress_small=True),
                    raw_gripper,
                    np.array2string(command, precision=4, suppress_small=True),
                )
            )
        except Exception as exc:
            self._publish_status("error:%s" % exc)
            self.get_logger().error("policy request rejected: %s" % exc)
        finally:
            self.request_active = False


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = Gr00tZmqPolicyAdapter()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    except Exception as exc:
        if node is not None:
            node.get_logger().fatal(str(exc))
        else:
            print("GR00T adapter startup failed: %s" % exc)
        raise
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
