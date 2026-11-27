#!/usr/bin/env python3
"""Only clock authority for this ROS graph. Fail closed on a reset or duplicate source."""
import time
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rosgraph_msgs.msg import Clock


class ClockGuard(Node):
    def __init__(self):
        super().__init__('edubot_clock_guard')
        self.last = None
        self.failed = False
        self.pub = self.create_publisher(Clock, '/clock', QoSProfile(depth=1))
        self.sub = self.create_subscription(Clock, '/edubot/clock_raw', self.receive,
                                            QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))
        self.timer = self.create_timer(0.2, self.check)

    def fail(self, reason):
        if not self.failed:
            self.failed = True
            self.get_logger().error(reason + '; stopping simulation. Restart after closing other sessions.')

    def check(self):
        if self.count_publishers('/clock') > 1 or self.count_publishers('/edubot/clock_raw') > 1:
            self.fail('Multiple simulation clock publishers detected')

    def receive(self, msg):
        self.check()
        if self.failed:
            return
        stamp = msg.clock.sec * 10**9 + msg.clock.nanosec
        if self.last is not None and stamp < self.last:
            self.fail(f'Clock moved backwards: {self.last} -> {stamp}')
            return
        self.last = stamp
        self.pub.publish(msg)


def main():
    rclpy.init()
    node = ClockGuard()
    try:
        while rclpy.ok() and not node.failed:
            rclpy.spin_once(node, timeout_sec=0.2)
        return 1 if node.failed else 0
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    raise SystemExit(main())
