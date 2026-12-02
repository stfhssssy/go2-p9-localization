#!/usr/bin/env python3
"""Run one CSV through FAR in order. Only gated planner output reaches Sport."""
import json
import math
import os
from pathlib import Path
import signal
import time

import rclpy
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from unitree_api.msg import Request, Response
from unitree_go.msg import SportModeState
from posture import HOLD_SECONDS, STAND_SETTLE_SECONDS, ACTION_TIMEOUT, SIT, RISE_SIT, Posture, SportSample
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
        self.posture = Posture()
        self.pending_request = None
        self.report = None
        self.next_goal_deadline = None
        self.create_subscription(SportModeState, '/lf/sportmodestate', self.sport_feedback, qos_profile_sensor_data)
        self.create_subscription(Response, '/api/sport/response', self.sport_response, qos_profile_sensor_data)
        self.sport = self.create_publisher(Request, '/api/sport/request', 1)
        self.record('waiting', 'Waiting for P9 and FAR')

    def record(self, state, reason):
        data = dict(state=state, reason=reason, marker_start=self.route['marker_start'],
                    p9_start=self.anchor, targets_camera_init=self.goals, reached=self.completed, report_in_progress=self.report,
                    active_row=self.index+1 if self.index<len(self.route['points']) else None)
        state_sample = self.posture.latest
        if state_sample is not None:
            data['sport_feedback'] = dict(mode=state_sample.mode, height_m=state_sample.height,
                                          pitch_rad=state_sample.pitch, speed_m_s=state_sample.speed,
                                          angular_speed_rad_s=state_sample.angular_speed)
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
        self.send_sport(1008 if any(v) else 1003,
                        json.dumps(dict(zip(('x','y','z'), v)), allow_nan=False) if any(v) else '{}')

    def send_sport(self, api, parameter='{}'):
        req = Request()
        req.header.identity.id = time.time_ns()
        req.header.identity.api_id = api
        req.header.policy.noreply = api not in (SIT, RISE_SIT)
        req.parameter = parameter
        self.sport.publish(req)
        return (api, req.header.identity.id)

    def sport_feedback(self, msg):
        gyro = math.hypot(*msg.imu_state.gyroscope)
        omega = max(gyro, abs(msg.yaw_speed)) if math.isfinite(msg.yaw_speed) else math.nan
        self.posture.observe(SportSample(stamp_ns(msg.stamp), time.monotonic(), int(msg.mode), float(msg.body_height),
                                         float(msg.imu_state.rpy[1]), math.hypot(*msg.velocity), omega,
                                         int(msg.error_code)))

    def sport_response(self, msg):
        ident = msg.header.identity
        if self.pending_request == (ident.api_id, ident.id) and msg.header.status.code:
            self.finish('failed', f'Sport API {ident.api_id} rejected with code {msg.header.status.code}')

    def start_posture(self, action, now):
        self.posture.begin(action, now)
        self.pending_request = self.send_sport(action)
        self.record('sitting' if action == SIT else 'rising', f'Row {self.index+1}: sent Sport API {action}')

    def posture_tick(self, now):
        posture = self.posture
        if now >= posture.deadline:
            self.finish('failed', f'Row {self.index+1}: timed out confirming Sport API {posture.phase}, mode {posture.latest.mode}')
            return
        elapsed = posture.stable_seconds()
        if posture.phase == SIT:
            if elapsed >= HOLD_SECONDS:
                self.report.update(seated_hold_sec=elapsed, seated_body_xy=self.core.pose[:2])
                self.start_posture(RISE_SIT, now)
        elif elapsed >= STAND_SETTLE_SECONDS:
            self.report['standing_confirmed'] = True
            self.completed.append(self.report)
            self.report = None
            posture.phase = None
            self.pending_request = None
            self.index += 1
            self.active_point = False
            self.inside_since = None
            self.next_goal_deadline = now + 20.
            if self.index == len(self.goals):
                self.finish('completed', 'Reported at all CSV destinations and confirmed standing')
            else:
                self.record('standing', 'Ready for the next CSV destination')

    def tick(self):
        self.refresh_clock()
        now = time.monotonic()
        core = self.core
        if self.terminal:
            return
        if not self.route['points']:
            self.finish('completed', 'CSV contains zero destinations')
            return
        if self.posture.fault:
            self.finish('failed', self.posture.fault)
            return
        if self.anchor is None:
            if now-self.started > 90:
                self.finish('failed', 'Startup timeout waiting for P9, terrain, FAR or standing Sport feedback')
                return
            if (not self.posture.standing_still(now) or self.yaw is None or not core.planning_ready(now) or
                    not self.goal_pub.get_subscription_count() or not self.sport.get_subscription_count()):
                return
            self.anchor = (*core.pose[:2], self.yaw)
            self.goals = [map_point(point, self.route['marker_start'], self.anchor)
                          for point in self.route['points']]
        if not core.localized(now) or core.clock_reset_latched or not self.sport.get_subscription_count():
            self.finish('failed', 'Lost localization, clock or Sport subscriber')
            return
        if not self.posture.fresh(now):
            self.finish('failed', 'Sport posture feedback stopped advancing')
            return
        if self.posture.phase is not None:
            self.posture_tick(now)
            return
        target = self.goals[self.index]
        if not self.active_point:
            if self.next_goal_deadline is not None and not core.planning_ready(now):
                if now >= self.next_goal_deadline:
                    self.finish('failed', 'FAR inputs did not recover after rising')
                return
            self.next_goal_deadline = None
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
            if self.inside_since is None:
                self.inside_since = (now, core.stamps['odom'])
            if now-self.inside_since[0] > ACTION_TIMEOUT:
                self.finish('failed', 'Timed out waiting for a stationary standing pose before Sit')
            elif (now-self.inside_since[0] >= .35 and core.stamps['odom'] > self.inside_since[1]
                  and self.posture.standing_still(now)):
                self.report = dict(row=self.index+1, marker_xy=self.route['points'][self.index],
                                   body_xy=core.pose[:2], distance_m=distance,
                                   standing_height_m=self.posture.latest.height,
                                   standing_pitch_rad=self.posture.latest.pitch)
                core.stop('CSV point reached; withholding gait commands through Sit and RiseSit')
                self.start_posture(SIT, now)
            else:
                self.publish((0., 0., 0.))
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
