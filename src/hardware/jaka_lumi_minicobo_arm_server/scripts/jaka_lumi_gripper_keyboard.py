#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Keyboard gripper controller using the joint_move server's SDK connection."""

import argparse
import select
import sys
import termios
import tty

import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool


class RawTerminal:
    def __enter__(self):
        self.fd = sys.stdin.fileno()
        self.old_settings = termios.tcgetattr(self.fd)
        tty.setcbreak(self.fd)
        return self

    def __exit__(self, exc_type, exc, tb):
        termios.tcsetattr(self.fd, termios.TCSADRAIN, self.old_settings)


class JakaGripperKeyboard(Node):
    def __init__(self, initial_closed=False, rate_hz=10.0):
        super().__init__("jaka_lumi_gripper_keyboard")
        self.closed = bool(initial_closed)
        self.command_pub = self.create_publisher(Bool, "/jaka_lumi/gripper/command", 10)
        self.state_pub = self.create_publisher(Bool, "/jaka_lumi/gripper/state", 10)
        self.record_state_pub = self.create_publisher(Bool, "/jaka_lumi/gripper/record_state", 10)
        self.create_timer(1.0 / rate_hz, self.publish_state)
        self.get_logger().info("gripper keyboard ready: o=open, c=close, q=quit")
        self.publish_state()

    def command_gripper(self, closed):
        closed = bool(closed)
        self.command_pub.publish(Bool(data=closed))
        self.closed = closed
        self.publish_state()
        self.get_logger().info("gripper %s" % ("closed" if self.closed else "opened"))

    def publish_state(self):
        msg = Bool(data=self.closed)
        self.state_pub.publish(msg)
        self.record_state_pub.publish(msg)

def main(args=None):
    parser = argparse.ArgumentParser()
    parser.add_argument("--initial", choices=["open", "closed"], default="open")
    parser.add_argument("--rate-hz", type=float, default=10.0)
    parsed, ros_args = parser.parse_known_args(args)

    rclpy.init(args=ros_args)
    node = JakaGripperKeyboard(
        initial_closed=(parsed.initial == "closed"),
        rate_hz=parsed.rate_hz,
    )
    try:
        with RawTerminal():
            while rclpy.ok():
                rclpy.spin_once(node, timeout_sec=0.05)
                ready, _, _ = select.select([sys.stdin], [], [], 0.0)
                if not ready:
                    continue
                key = sys.stdin.read(1).lower()
                if key == "o":
                    node.command_gripper(False)
                elif key == "c":
                    node.command_gripper(True)
                elif key == "q":
                    break
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
