"""Translate the P9 build's pathFollower velocity to Unitree Move/StopMove."""
import json
import math
import signal
import time

import rclpy
from geometry_msgs.msg import PointStamped, TwistStamped
from nav_msgs.msg import Path
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import Bool
from unitree_api.msg import Request


def main():
    running = True

    def stop(*_):
        nonlocal running
        running = False

    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
        signal.signal(sig, stop)
    node = rclpy.create_node('p9_upstream_sport')
    pub = node.create_publisher(Request, '/api/sport/request', 1)
    deadlines = dict.fromkeys(('tracking', 'path', 'waypoint', 'cmd'), 0.)
    last_stamp = {}
    velocity = (0., 0., 0.)

    def advancing(key, msg, ttl):
        t = msg.header.stamp
        stamp = (t.sec, t.nanosec)
        if stamp > last_stamp.get(key, (-1, 0)):
            last_stamp[key] = stamp
            deadlines[key] = time.monotonic() + ttl

    def tracking(msg):
        deadlines['tracking'] = time.monotonic() + 1 if msg.data else 0.

    def path(msg):
        if msg.poses:
            advancing('path', msg, 1.)
        else:
            deadlines['path'] = 0.

    def waypoint(msg):
        if all(math.isfinite(v) for v in (msg.point.x, msg.point.y, msg.point.z)):
            advancing('waypoint', msg, 4.)
        else:
            deadlines['waypoint'] = 0.

    def command(msg):
        nonlocal velocity
        velocity = (msg.twist.linear.x, msg.twist.linear.y, msg.twist.angular.z)
        advancing('cmd', msg, 0.5)

    def publish(values):
        req = Request()
        req.header.identity.id = time.time_ns()
        move = any(values) and all(math.isfinite(v) for v in values)
        req.header.identity.api_id = 1008 if move else 1003
        req.header.policy.noreply = move
        req.parameter = json.dumps(dict(zip(('x', 'y', 'z'), values)), allow_nan=False) if move else '{}'
        pub.publish(req)

    node.create_subscription(TwistStamped, '/p9/upstream/cmd_vel', command, 1)
    node.create_subscription(Path, '/path', path, 1)
    node.create_subscription(PointStamped, '/way_point', waypoint, 1)
    node.create_subscription(Bool, '/pointlio/tracking_valid', tracking, qos_profile_sensor_data)
    node.create_timer(0.05, lambda: publish(velocity if min(deadlines.values()) > time.monotonic() else (0., 0., 0.)))
    try:
        while running and rclpy.ok():
            rclpy.spin_once(node, timeout_sec=.05)
    finally:
        for _ in range(3):
            publish((0., 0., 0.))
            time.sleep(.05)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
