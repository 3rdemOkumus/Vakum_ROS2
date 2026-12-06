#!/usr/bin/env python3
"""Bounded simulation-only ROS command; stop on normal completion or Ctrl+C."""
import argparse
import math
import time

import rclpy
from geometry_msgs.msg import Twist
from rclpy.signals import SignalHandlerOptions


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("v", type=float)
    parser.add_argument("w", type=float)
    parser.add_argument("seconds", type=float, nargs="?", default=3.0)
    args = parser.parse_args()
    if not all(map(math.isfinite, (args.v, args.w, args.seconds))) or not (
        abs(args.v) <= 0.25 and abs(args.w) <= 1.5 and 0 < args.seconds <= 30
    ):
        parser.error("v: +/-0.25 m/s, w: +/-1.5 rad/s, seconds: 0..30")
    rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node("vacuum_sim_drive")
    pub = node.create_publisher(Twist, "/vacuum_sim/cmd_vel", 10)
    msg = Twist()
    msg.linear.x = args.v
    msg.angular.z = args.w
    try:
        deadline = time.monotonic() + 5
        while pub.get_subscription_count() == 0 and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
        if pub.get_subscription_count() == 0:
            print("ROS-Gazebo bridge bulunamadi. Once rgz bridge.")
            return 1
        end = time.monotonic() + args.seconds
        while time.monotonic() < end:
            pub.publish(msg)
            time.sleep(0.1)
    except KeyboardInterrupt:
        pass
    finally:
        for _ in range(5):
            pub.publish(Twist())
            time.sleep(0.1)
        node.destroy_node()
        rclpy.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
