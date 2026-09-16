#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
JAKA Lumi 6DOF 脚本化轨迹节点 (纯 ROS2, 无 omni 依赖)

通过 /joint_command 话题发送预设的抓取-放置轨迹。
需要 Isaac Sim 的 pick_place_scene.py 在同一 ROS2 网络中运行以驱动仿真。

使用方式:
  ros2 run jaka_lumi_isaacsim scripted_trajectory.py
  或通过 run_full_pipeline.launch.py 自动启动
"""

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from sensor_msgs.msg import JointState
import numpy as np
import time

ARM_JOINT_NAMES = ["l_a1", "l_a2", "l_a3", "l_a4", "l_a5", "l_a6"]

ARM_JOINT_LIMITS = np.array([
    [-6.2831, 6.2831],
    [-2.1816, 2.1816],
    [-2.2689, 2.2689],
    [-6.2831, 6.2831],
    [-2.0943, 2.0943],
    [-6.2831, 6.2831],
])

HOME_POSITION = np.array([0.0, -0.5, 1.0, 0.0, 1.2, 0.0])

BLOCK_POSITIONS = {
    "red":    (0.15, 0.55, 0.78),
    "green":  (0.25, 0.60, 0.78),
    "blue":   (0.10, 0.65, 0.78),
    "yellow": (0.20, 0.70, 0.78),
    "purple": (0.30, 0.55, 0.78),
}


def generate_pick_place_trajectory(source_pos, target_pos, num_waypoints=50,
                                   lift_height=0.20):
    """生成抓取-放置关节轨迹 (笛卡尔空间 → 向量插值占位)"""
    traj = []
    src = np.array(source_pos)
    tgt = np.array(target_pos)
    lift_z = src[2] + lift_height

    for p in [src, src + [0, 0, lift_height],
              tgt + [0, 0, lift_height], tgt,
              tgt + [0, 0, lift_height], src + [0, 0, lift_height],
              HOME_POSITION[:3]]:
        start = traj[-1][:3] if traj else HOME_POSITION[:3]
        for i in range(num_waypoints):
            t = i / max(num_waypoints - 1, 1)
            pos = start + t * (p - start)
            traj.append(np.concatenate([pos, HOME_POSITION[3:]]))

    return np.array(traj)


def randomize_block_positions():
    randomized = {}
    for color, pos in BLOCK_POSITIONS.items():
        offset = np.random.uniform(-0.05, 0.05, 3)
        randomized[color] = tuple(np.array(pos) + offset)
    return randomized


class ScriptedTrajectoryNode(Node):
    def __init__(self):
        super().__init__('lumi_scripted_trajectory')

        self.declare_parameter('num_episodes', 50)
        self.declare_parameter('fps', 30)
        self.declare_parameter('waypoints_per_phase', 50)

        self.num_episodes = self.get_parameter('num_episodes').value
        self.fps = self.get_parameter('fps').value
        self.waypoints_per_phase = self.get_parameter('waypoints_per_phase').value

        self.current_episode = 0
        self.current_trajectory = None
        self.trajectory_index = 0
        self.is_executing = False
        self.start_time = None

        qos = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT,
                         durability=DurabilityPolicy.VOLATILE, depth=10)

        self.command_pub = self.create_publisher(JointState, '/joint_command', qos)
        self.timer = self.create_timer(1.0 / self.fps, self.step)

        self.get_logger().info(f"🚀 脚本化轨迹启动 (episodes={self.num_episodes}, fps={self.fps})")
        self._start_episode()

    def _start_episode(self):
        self.get_logger().info(f"🎬 Episode {self.current_episode}/{self.num_episodes}")
        bp = randomize_block_positions()
        colors = list(bp.keys())
        src = np.random.choice(colors)
        tgt = np.random.choice([c for c in colors if c != src])
        self.get_logger().info(f"   抓取: {src} → 放置: {tgt}")

        self.current_trajectory = generate_pick_place_trajectory(
            bp[src], bp[tgt], self.waypoints_per_phase)
        self.trajectory_index = 0
        self.is_executing = True
        self.start_time = time.time()

    def step(self):
        if not self.is_executing or self.current_trajectory is None:
            return

        if self.trajectory_index >= len(self.current_trajectory):
            self.get_logger().info(f"✅ Episode {self.current_episode} 完成")
            self.current_episode += 1
            if self.current_episode >= self.num_episodes:
                self.get_logger().info("🎉 全部完成!")
                self.is_executing = False
                return
            self._start_episode()
            return

        target = self.current_trajectory[self.trajectory_index]

        # Clip to joint limits
        for i in range(6):
            target[i] = np.clip(target[i], ARM_JOINT_LIMITS[i, 0], ARM_JOINT_LIMITS[i, 1])

        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = list(ARM_JOINT_NAMES)
        msg.position = target.tolist()
        self.command_pub.publish(msg)
        self.trajectory_index += 1


def main(args=None):
    rclpy.init(args=args)
    node = ScriptedTrajectoryNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
