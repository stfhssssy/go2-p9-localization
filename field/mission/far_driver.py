#!/usr/bin/env python3
"""Run one CSV through FAR in order. Only gated planner output reaches Sport."""
import json
import math
import os
from pathlib import Path
import signal
import time

import rclpy
from rclpy.signals import SignalHandlerOptions
from unitree_api.msg import Request
from go2_p9_navigation.guard_node import GuardNode, stamp_ns
from route import map_point


class CsvDriver(GuardNode):
    hardware_control = True
    control_contract = 'p9-csv-far-v1'

    def __init__(self):
        super().__init__()
        self.route = json.loads(Path(os.environ['P9_ROUTE']).read_text())
        self.goals = []
        self.anchor = None
        self.yaw = None
        self.index = 0
        self.active_point = False
        self.inside_since = None
        self.last_progress = self.started = time.monotonic()
        self.position_checkpoint = None
        self.terminal = None
        self.completed = []
        self.sport = self.create_publisher(Request, '/api/sport/request', 1)
        self.record('waiting', 'Waiting for P9 and FAR')

    def record(self, state, reason):
        data = dict(state=state, reason=reason, marker_start=self.route['marker_start'],
                    p9_start=self.anchor, targets_camera_init=self.goals, reached=self.completed,
                    active_row=self.index+1 if self.index<len(self.route['points']) else None)
        result = self.output / 'mission.json'
        result.parent.mkdir(parents=True, exist_ok=True)
        tmp = result.with_suffix('.tmp')
        tmp.write_text(json.dumps(data, indent=2, allow_nan=False)+'\n')
        tmp.replace(result)
        self.get_logger().info(f'{state}: {reason}')

    def finish(self, state, reason):
        if self.terminal is None:
            self.core.stop(reason)
            self.publish((0., 0., 0.))
            self.terminal = state
            self.record(state, reason)
            self.status()

    def stop(self, request, response):
        self.finish('stopped', 'Mission stopped')
        response.success = True
        response.message = 'CSV mission stopped'
        return response

    def goal(self, msg):
        self.get_logger().warning('This mission takes goals from its CSV')

    def odom(self, msg):
        super().odom(msg)
        if 'odom' in self.core.times and self.core.stamps['odom'] == stamp_ns(msg.header.stamp):
            q = msg.pose.pose.orientation
            self.yaw = math.atan2(2*(q.w*q.z + q.x*q.y), 1-2*(q.y*q.y + q.z*q.z))

    def publish(self, v):
        super().publish(v)
        req = Request()
        req.header.identity.id = time.time_ns()
        req.header.identity.api_id = 1008 if any(v) else 1003
        req.header.policy.noreply = True
        req.parameter = json.dumps(dict(zip(('x','y','z'), v)), allow_nan=False) if any(v) else '{}'
        self.sport.publish(req)

    def tick(self):
        self.refresh_clock()
        now = time.monotonic()
        core = self.core
        if self.terminal:
            return
        if not self.route['points']:
            self.finish('completed', 'CSV contains zero destinations')
            return
        if self.anchor is None:
            if now-self.started > 90:
                self.finish('failed', 'Startup timeout waiting for P9, terrain, FAR or Sport subscriber')
                return
            if (self.yaw is None or not core.planning_ready(now) or
                    not self.goal_pub.get_subscription_count() or not self.sport.get_subscription_count()):
                return
            self.anchor = (*core.pose[:2], self.yaw)
            self.goals = [map_point(point, self.route['marker_start'], self.anchor)
                          for point in self.route['points']]
        if not core.localized(now) or core.clock_reset_latched or not self.sport.get_subscription_count():
            self.finish('failed', 'Lost localization, clock or Sport subscriber')
            return
        target = self.goals[self.index]
        if not self.active_point:
            ok, reason = core.request_goal(core.world_frame, target, now)
            if not ok:
                self.finish('failed', reason)
                return
            self.publish_goal()
            self.active_point = True
            self.position_checkpoint = core.pose[:2]
            self.last_progress = self.point_started = self.last_route = now
            self.record('navigating', f'FAR goal {self.index+1} of {len(self.goals)}')
        distance = math.dist(target, core.pose[:2])
        if core.route_fault or (core.goal is None and core.reason != 'Goal reached'):
            self.finish('failed', core.route_fault or core.reason)
            return
        if distance <= core.cfg.goal_reached_distance_m:
            self.publish((0., 0., 0.))
            if self.inside_since is None:
                self.inside_since = (now, core.stamps['odom'])
            if now-self.inside_since[0] >= .35 and core.stamps['odom'] > self.inside_since[1]:
                self.completed.append(dict(row=self.index+1, marker_xy=self.route['points'][self.index],
                                           body_xy=core.pose[:2], distance_m=distance))
                core.stop('CSV point reached')
                self.index += 1
                self.active_point = False
                self.inside_since = None
                if self.index == len(self.goals):
                    self.finish('completed', 'Reached all CSV destinations')
            return
        self.inside_since = None
        if core.goal is None:
            self.finish('failed', 'Left arrival radius after FAR cleared the goal')
            return
        if core.planning_ready(now) and core.route_ready(now):
            self.last_route = now
        if math.dist(core.pose[:2], self.position_checkpoint) >= .12:
            self.position_checkpoint = core.pose[:2]
            self.last_progress = now
        if now-self.last_route > 20 or now-self.last_progress > 35 or now-self.point_started > 180:
            self.finish('failed', f'Row {self.index+1} timed out: {core.reason}, distance {distance:.2f} m')
            return
        self.publish(core.output(now))


def main():
    running = True

    def stop(*_):
        nonlocal running
        running = False

    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
        signal.signal(sig, stop)
    node = CsvDriver()
    try:
        while running and rclpy.ok() and not node.terminal:
            rclpy.spin_once(node, timeout_sec=.1)
    finally:
        if rclpy.ok():
            node.finish('stopped', 'ROS mission interrupted')
            for _ in range(3):
                node.publish((0., 0., 0.))
                time.sleep(.04)
        node.destroy_node()
        rclpy.try_shutdown()
    return 0 if node.terminal == 'completed' else 1


if __name__ == '__main__':
    raise SystemExit(main())
