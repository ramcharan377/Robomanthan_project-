#!/usr/bin/env python3
"""Bounded wall-time startup checks for localization and navigation."""
from collections import deque
import time
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from lifecycle_msgs.srv import GetState
from lifecycle_msgs.msg import State
from nav_msgs.msg import OccupancyGrid
from nav2_msgs.msg import Costmap
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformListener


def main():
    rclpy.init()
    node = Node('edubot_wait_nav_data')
    stage = node.declare_parameter('stage', 'localization').value
    timeout = node.declare_parameter('startup_timeout', 120.0).value
    qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                     reliability=ReliabilityPolicy.RELIABLE)
    data = {}
    scans = deque(maxlen=48)
    def receive(key, msg):
        data[key] = (msg, time.monotonic())
    subs = [node.create_subscription(OccupancyGrid, '/map', lambda m: receive('map', m), qos),
            node.create_subscription(LaserScan, '/scan', lambda m: scans.append((m.header, time.monotonic())), qos_profile_sensor_data)]
    names = ['map_server', 'amcl']
    if stage == 'navigation':
        names += ['controller_server', 'planner_server', 'smoother_server', 'behavior_server',
                  'bt_navigator', 'waypoint_follower', 'velocity_smoother']
        for scope in ('local', 'global'):
            topic = '/' + scope + '_costmap/costmap'
            subs.append(node.create_subscription(OccupancyGrid, topic, lambda m, k=scope: receive(k, m), qos))
            subs.append(node.create_subscription(Costmap, topic + '_raw', lambda m, k=scope: receive(k+'_raw', m), qos))
    clients = {n: node.create_client(GetState, '/'+n+'/get_state') for n in names}
    states = {}; pending = {}
    buf = Buffer(node=node); listener = TransformListener(buf, node)
    start = time.monotonic(); last_log = start-10; next_query = start
    try:
        while rclpy.ok() and time.monotonic()-start < timeout:
            rclpy.spin_once(node, timeout_sec=.1)
            now = time.monotonic()
            for n, future in list(pending.items()):
                if future.done():
                    try: states[n] = future.result().current_state.id
                    except Exception: states.pop(n, None)
                    del pending[n]
            if now >= next_query:
                for n, client in clients.items():
                    if n not in pending and client.service_is_ready():
                        pending[n] = client.call_async(GetState.Request())
                next_query = now + .5
            missing = []
            for name in names:
                if states.get(name) == State.PRIMARY_STATE_ACTIVE:
                    continue
                if not clients[name].service_is_ready():
                    missing.append(name + ' lifecycle service unavailable')
                else:
                    missing.append(f'{name} lifecycle state={states.get(name, "pending")}')
            m = data.get('map')
            if not m or not m[0].info.width or not m[0].info.height:
                missing.append('/map missing')
            # Let the costmap servers start once AMCL has localized the base.
            # Sensor-time TF is required before declaring navigation ready.
            if not buf.can_transform('map', 'base_link', Time()):
                missing.append('map-to-base_link TF missing')
            if stage == 'navigation' and not any(now - received <= 2 and buf.can_transform(
                    'map', header.frame_id, Time.from_msg(header.stamp))
                    for header, received in reversed(scans)):
                missing.append('fresh map-to-laser TF missing')
            if stage == 'navigation':
                for scope in ('local','global'):
                    for key in (scope, scope+'_raw'):
                        item = data.get(key)
                        if not item or now-item[1]>3 or not len(item[0].data):
                            missing.append(key+' costmap missing/stale')
            if not missing:
                node.get_logger().info(stage+' READY: required lifecycle nodes, map and TF'+(' and both costmaps' if stage=='navigation' else ''))
                return 0
            if now-last_log>=5:
                node.get_logger().info(stage+' waiting: '+ '; '.join(missing)); last_log=now
        node.get_logger().error(stage+' startup timed out: '+'; '.join(missing))
        return 1
    finally:
        node.destroy_node()
        if rclpy.ok(): rclpy.shutdown()

if __name__ == '__main__':
    raise SystemExit(main())
