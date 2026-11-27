#!/usr/bin/env python3
"""Wait for a moving simulation clock and a transform at a fresh scan stamp."""
from collections import deque
import time
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformListener


def main():
    rclpy.init()
    node=Node('wait_for_sim_tf')
    timeout=node.declare_parameter('startup_timeout',120.0).value
    buf=Buffer(node=node)
    listener=TransformListener(buf,node)
    scans=deque(maxlen=48)
    sub=node.create_subscription(LaserScan,'/scan',lambda msg: scans.append(msg.header),qos_profile_sensor_data)
    start=time.monotonic(); first_clock=None; success=False; stable_since=None; previous_clock=None
    while rclpy.ok() and time.monotonic()-start<timeout:
        rclpy.spin_once(node,timeout_sec=.1)
        now=node.get_clock().now()
        if previous_clock is not None and now.nanoseconds < previous_clock:
            stable_since = None
            first_clock = None
        previous_clock = now.nanoseconds
        if node.count_publishers('/clock') != 1:
            stable_since = None
            continue
        if first_clock is None and now.nanoseconds>0: first_clock=now.nanoseconds
        if first_clock is None or now.nanoseconds<=first_clock or not scans: continue
        if stable_since is None: stable_since = time.monotonic()
        if any(0 <= (now - stamp).nanoseconds <= 1_000_000_000 and
               buf.can_transform('odom', header.frame_id, stamp)
               for header in reversed(scans) for stamp in [Time.from_msg(header.stamp)]):
            if time.monotonic() - stable_since >= 2.0:
                success=True; break
    if success: node.get_logger().info('Simulation clock and timestamped scan TF ready')
    else: node.get_logger().error('Timed out waiting for simulation clock and odom-to-LiDAR TF; navigation not started')
    node.destroy_node()
    if rclpy.ok(): rclpy.shutdown()
    return 0 if success else 1

if __name__=='__main__': raise SystemExit(main())
