#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
EEF delta keyboard teleop for JAKA Lumi VLA data collection.

Keys:
  W/S: +X/-X      A/D: +Y/-Y      R/F: +Z/-Z
  I/K: +roll/-roll  J/L: +pitch/-pitch  U/O: +yaw/-yaw
  G: toggle gripper close/open
  [ / ]: decrease/increase step size
  Shift+R: start recording
  Shift+S: stop recording as success
  Shift+F: stop recording as failure
  Q: quit
"""

import select
import sys
import termios
import tty

import rclpy
from geometry_msgs.msg import TwistStamped
from rclpy.node import Node
from std_msgs.msg import Bool, String


class KeyboardTeleopNode(Node):
    def __init__(self):
        super().__init__("lumi_eef_keyboard_teleop")
        self.declare_parameter("eef_delta_topic", "/jaka_lumi/eef_delta_cmd")
        self.declare_parameter("gripper_command_topic", "/jaka_lumi/gripper/command")
        self.declare_parameter("recording_control_topic", "/jaka_lumi/vla/recording_control")
        self.declare_parameter("linear_step_m", 0.005)
        self.declare_parameter("angular_step_rad", 0.035)

        self.eef_delta_topic = self.get_parameter("eef_delta_topic").value
        self.gripper_command_topic = self.get_parameter("gripper_command_topic").value
        self.recording_control_topic = self.get_parameter("recording_control_topic").value
        self.linear_step_m = float(self.get_parameter("linear_step_m").value)
        self.angular_step_rad = float(self.get_parameter("angular_step_rad").value)
        self.gripper_closed = False

        self.delta_pub = self.create_publisher(TwistStamped, self.eef_delta_topic, 10)
        self.gripper_pub = self.create_publisher(Bool, self.gripper_command_topic, 10)
        self.recording_pub = self.create_publisher(String, self.recording_control_topic, 10)
        self.timer = self.create_timer(0.02, self.poll_keys)

        self.get_logger().info(
            "EEF teleop ready | W/S A/D R/F xyz | I/K J/L U/O rpy | G gripper | "
            "Shift+R start | Shift+S success | Shift+F failure | Q quit"
        )

    def poll_keys(self):
        try:
            if not select.select([sys.stdin], [], [], 0)[0]:
                return
            ch = sys.stdin.read(1)
        except Exception:
            return

        if ch == "q":
            rclpy.shutdown()
            return
        if ch == "R":
            self._publish_recording("start")
            return
        if ch == "S":
            self._publish_recording("stop_success")
            return
        if ch == "F":
            self._publish_recording("stop_failure")
            return
        if ch == "g":
            self.gripper_closed = not self.gripper_closed
            msg = Bool()
            msg.data = self.gripper_closed
            self.gripper_pub.publish(msg)
            self.get_logger().info("gripper=%s" % ("close" if self.gripper_closed else "open"))
            return
        if ch == "[":
            self.linear_step_m = max(0.001, self.linear_step_m * 0.8)
            self.angular_step_rad = max(0.005, self.angular_step_rad * 0.8)
            self._log_step()
            return
        if ch == "]":
            self.linear_step_m = min(0.02, self.linear_step_m * 1.25)
            self.angular_step_rad = min(0.087, self.angular_step_rad * 1.25)
            self._log_step()
            return

        delta = self._delta_for_key(ch)
        if delta is None:
            return
        self._publish_delta(delta)

    def _delta_for_key(self, ch):
        lin = self.linear_step_m
        ang = self.angular_step_rad
        mapping = {
            "w": (lin, 0.0, 0.0, 0.0, 0.0, 0.0),
            "s": (-lin, 0.0, 0.0, 0.0, 0.0, 0.0),
            "a": (0.0, lin, 0.0, 0.0, 0.0, 0.0),
            "d": (0.0, -lin, 0.0, 0.0, 0.0, 0.0),
            "r": (0.0, 0.0, lin, 0.0, 0.0, 0.0),
            "f": (0.0, 0.0, -lin, 0.0, 0.0, 0.0),
            "i": (0.0, 0.0, 0.0, ang, 0.0, 0.0),
            "k": (0.0, 0.0, 0.0, -ang, 0.0, 0.0),
            "j": (0.0, 0.0, 0.0, 0.0, ang, 0.0),
            "l": (0.0, 0.0, 0.0, 0.0, -ang, 0.0),
            "u": (0.0, 0.0, 0.0, 0.0, 0.0, ang),
            "o": (0.0, 0.0, 0.0, 0.0, 0.0, -ang),
        }
        return mapping.get(ch)

    def _publish_delta(self, delta):
        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "base_link"
        msg.twist.linear.x = delta[0]
        msg.twist.linear.y = delta[1]
        msg.twist.linear.z = delta[2]
        msg.twist.angular.x = delta[3]
        msg.twist.angular.y = delta[4]
        msg.twist.angular.z = delta[5]
        self.delta_pub.publish(msg)
        self.get_logger().info(
            "delta xyz/rpy = [%.4f %.4f %.4f | %.4f %.4f %.4f]"
            % delta
        )

    def _publish_recording(self, command):
        msg = String()
        msg.data = command
        self.recording_pub.publish(msg)
        self.get_logger().info("recording_control=%s" % command)

    def _log_step(self):
        self.get_logger().info(
            "step linear=%.4fm angular=%.4frad" % (self.linear_step_m, self.angular_step_rad)
        )


def main(args=None):
    rclpy.init(args=args)
    node = KeyboardTeleopNode()
    old = termios.tcgetattr(sys.stdin)
    try:
        tty.setcbreak(sys.stdin.fileno())
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, old)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
