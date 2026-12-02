"""Explicit FAR navigation policy; does not impersonate TARE exploration status."""
import math
from pathlib import Path
import sys

# Reuse the release's acknowledgement, expiry, stop, and limit policy unchanged.
sys.path.insert(0, str(Path(__file__).resolve().parent))
from control_core import ControlPolicy


class NavigationControlPolicy(ControlPolicy):
    def __init__(self, *args, **kwargs):
        super().__init__(*args, **kwargs)
        self.goal_id = None
        self.command_instance = None
        self.command_sequence = -1

    def guard(self, data, now, wall_ns):
        try:
            instance, sequence, created = (data[k] for k in
                                          ('node_instance_id', 'status_sequence', 'created_stamp_ns'))
            if not isinstance(instance, str) or not instance or type(sequence) is not int or type(created) is not int:
                raise ValueError('Invalid navigation identity/stamp')
            age = (wall_ns-created)/1e9
            changed = self.guard_instance is not None and instance != self.guard_instance
            if changed and self.engaged():
                self.fault('navigation process changed; re-arm required')
            if changed:
                self.guard_sequence = -1
                self.goal_id = None
            if not -.1 <= age <= 1.5 or sequence <= self.guard_sequence:
                if self.engaged(): self.fault('navigation status stale/repeated')
                self.guard_active = False
                return
            goal, goal_id, path_stamp = data.get('goal'), data.get('goal_id'), data.get('path_stamp_ns')
            valid_goal = (isinstance(goal, (list, tuple)) and len(goal) == 3
                          and all(type(v) in (float, int) and math.isfinite(v) for v in goal)
                          and type(goal_id) is int and goal_id > 0
                          and type(path_stamp) is int and path_stamp >= goal_id)
            planner_ready=((data.get('planner_mode')=='far' and data.get('far_ready') is True)
                           or (data.get('planner_mode')=='local' and data.get('local_planner_ready') is True))
            active = (data.get('control_contract') == 'p9nav-attended-v1'
                      and data.get('mode') == 'live' and data.get('use_sim_time') is False
                      and data.get('sim_command_output') is False
                      and data.get('ready') is True and data.get('localized') is True
                      and planner_ready and data.get('route_command_ready') is True
                      and data.get('clock_reset_latched') is False and valid_goal)
            if active and self.goal_id is not None and goal_id != self.goal_id and self.engaged():
                self.fault('clicked goal changed; inspect the new route and re-arm')
            self.guard_instance, self.guard_sequence = instance, sequence
            self.goal_id = goal_id if active else None
            self.guard_active = bool(active)
            self.receipts['guard'] = now
            if not active and self.engaged():
                self.fault('navigation has no fresh goal, route and command')
        except (KeyError, TypeError, ValueError, OverflowError, AttributeError):
            self.guard_active = False
            if self.engaged(): self.fault('invalid navigation status')

    def ready(self, now):
        if not self.guard_active:
            return 'navigation has no fresh accepted goal, route and command'
        return super().ready(now)

    def guarded_velocity(self, data, now, wall_ns):
        """The velocity and goal identity travel in ONE message, avoiding topic races."""
        try:
            instance = data['node_instance_id']
            sequence, created = data['command_sequence'], data['created_stamp_ns']
            if (type(sequence) is not int or type(created) is not int
                    or data.get('control_contract') != 'p9nav-attended-v1'
                    or data.get('mode') != 'live' or data.get('use_sim_time') is not False
                    or data.get('frame_id') != 'base_link'):
                raise ValueError('Invalid command contract')
            age = (wall_ns-created)/1e9
            if not -.1 <= age <= .35:
                raise ValueError('Stale/future command timestamp')
            if instance != self.command_instance:
                self.command_instance, self.command_sequence = instance, -1
            if sequence <= self.command_sequence:
                raise ValueError('Repeated/reordered command')
            self.command_sequence = sequence
            if (instance != self.guard_instance or self.goal_id is None
                    or type(data.get('goal_id')) is not int or data['goal_id'] != self.goal_id):
                raise ValueError('Command belongs to a different goal or guard')
            self.velocity(data['velocity'], now)
        except (KeyError, TypeError, ValueError, OverflowError, AttributeError) as error:
            self.receipts['command'] = -math.inf
            if self.engaged(): self.fault(str(error))
