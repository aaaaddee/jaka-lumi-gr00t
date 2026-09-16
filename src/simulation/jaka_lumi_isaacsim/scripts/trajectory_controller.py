#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
JAKA Lumi 6DOF 机械臂轨迹控制器 (纯 ROS2, 无 omni 依赖)

订阅 /joint_command，平滑插值后发布到 Isaac Sim 的控制 ActionGraph。
pick_place_scene.py 中的 ROS2 Joint State Publisher 会读取 USD 关节状态并发布。

使用方式:
  ros2 run jaka_lumi_isaacsim trajectory_controller.py
"""

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from sensor_msgs.msg import JointState
import numpy as np

ARM_JOINT_NAMES = ["l_a1", "l_a2", "l_a3", "l_a4", "l_a5", "l_a6"]
ARM_JOINT_LIMITS = np.array([
    [-6.2831, 6.2831], [-2.1816, 2.1816], [-2.2689, 2.2689],
    [-6.2831, 6.2831], [-2.0943, 2.0943], [-6.2831, 6.2831],
])
INTERPOLATION_SPEED = 0.05


class TrajectoryControllerNode(Node):
    def __init__(self):
        super().__init__('lumi_trajectory_controller')

        self.current_positions = np.zeros(6)
        self.target_positions = np.zeros(6)

        qos = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT,
                         durability=DurabilityPolicy.VOLATILE, depth=10)

        self.command_sub = self.create_subscription(
            JointState, '/joint_command', self.command_cb, qos)
        self.state_pub = self.create_publisher(JointState, '/joint_states', qos)
        self.timer = self.create_timer(0.01, self.step)

        self.get_logger().info("🚀 轨迹控制器启动 (100Hz)")

    def command_cb(self, msg):
        for i, name in enumerate(ARM_JOINT_NAMES):
            if name in msg.name:
                self.target_positions[i] = msg.position[msg.name.index(name)]

    def step(self):
        for i in range(6):
            diff = self.target_positions[i] - self.current_positions[i]
            if abs(diff) < 1e-6:
                continue
            self.current_positions[i] += diff * INTERPOLATION_SPEED
            self.current_positions[i] = np.clip(
                self.current_positions[i], ARM_JOINT_LIMITS[i, 0], ARM_JOINT_LIMITS[i, 1])

        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = list(ARM_JOINT_NAMES)
        msg.position = self.current_positions.tolist()
        self.state_pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = TrajectoryControllerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
