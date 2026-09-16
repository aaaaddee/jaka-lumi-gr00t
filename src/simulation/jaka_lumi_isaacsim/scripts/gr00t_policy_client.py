#!/usr/bin/env python3
"""
Minimal Phase-5 policy client shim.

It does not load GR00T directly. It consumes a 7D action vector from
/jaka_lumi/gr00t/action and either logs it (dry-run) or forwards it to the
Phase-1 safety bridge.
"""

import numpy as np
import rclpy
from geometry_msgs.msg import TwistStamped
from rclpy.node import Node
from std_msgs.msg import Bool, Float32MultiArray


class Gr00tPolicyClient(Node):
    def __init__(self):
        super().__init__("jaka_lumi_gr00t_policy_client")
        self.declare_parameter("dry_run", True)
        self.declare_parameter("max_actions", 0)
        self.declare_parameter("action_topic", "/jaka_lumi/gr00t/action")
        self.declare_parameter("eef_delta_topic", "/jaka_lumi/eef_delta_cmd")
        self.declare_parameter("gripper_command_topic", "/jaka_lumi/gripper/command")

        self.dry_run = bool(self.get_parameter("dry_run").value)
        self.max_actions = max(0, int(self.get_parameter("max_actions").value))
        self.action_count = 0
        self.delta_pub = self.create_publisher(TwistStamped, self.get_parameter("eef_delta_topic").value, 10)
        self.gripper_pub = self.create_publisher(Bool, self.get_parameter("gripper_command_topic").value, 10)
        self.create_subscription(
            Float32MultiArray,
            self.get_parameter("action_topic").value,
            self._action_cb,
            10,
        )
        self.get_logger().info(
            "policy client ready dry_run=%s max_actions=%d"
            % (self.dry_run, self.max_actions)
        )

    def _action_cb(self, msg):
        action = np.asarray(msg.data, dtype=np.float32)
        if action.shape[0] != 7:
            self.get_logger().warn("expected 7D action, got %d" % action.shape[0])
            return
        if self.dry_run:
            self.get_logger().info("dry-run action=%s" % np.array2string(action, precision=4))
            return

        twist = TwistStamped()
        twist.header.stamp = self.get_clock().now().to_msg()
        twist.header.frame_id = "base_link"
        twist.twist.linear.x = float(action[0])
        twist.twist.linear.y = float(action[1])
        twist.twist.linear.z = float(action[2])
        twist.twist.angular.x = float(action[3])
        twist.twist.angular.y = float(action[4])
        twist.twist.angular.z = float(action[5])
        self.delta_pub.publish(twist)

        gripper = Bool()
        gripper.data = bool(action[6] >= 0.5)
        self.gripper_pub.publish(gripper)

        self.action_count += 1
        if self.max_actions > 0 and self.action_count >= self.max_actions:
            self.get_logger().warn(
                "max_actions=%d reached; stopping policy client" % self.max_actions
            )
            rclpy.shutdown()


def main(args=None):
    rclpy.init(args=args)
    node = Gr00tPolicyClient()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
