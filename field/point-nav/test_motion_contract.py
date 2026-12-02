import math
from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parent / 'control'))
from navigation_control_core import NavigationControlPolicy
sys.path.insert(0, str(Path(__file__).resolve().parent / 'overlay'))
from attended_contract import snapshot
from guard_core import NavigationGuard


def status(t=1., seq=1, **changes):
    d = dict(control_contract='p9nav-attended-v1', mode='live', use_sim_time=False,
             sim_command_output=False, node_instance_id='nav-a', status_sequence=seq,
             created_stamp_ns=int(t*1e9), ready=True, localized=True, far_ready=True,planner_mode='far',
             route_command_ready=True, clock_reset_latched=False, goal=[1., 0., 0.],
             goal_id=500000000, path_stamp_ns=int(t*1e9))
    d.update(changes)
    return d


def command(t=1., seq=1, **changes):
    d = dict(control_contract='p9nav-attended-v1', mode='live', use_sim_time=False,
             node_instance_id='nav-a', command_sequence=seq, created_stamp_ns=int(t*1e9),
             frame_id='base_link', goal_id=500000000, velocity=[.3, .2, 0., 0., 0., .5])
    d.update(changes)
    return d


class NavigationPolicyTests(unittest.TestCase):
    def test_field_caps_preserve_goal_gate_and_deadman(self):
        for speed in (.5, .8):
            p = NavigationControlPolicy(True, speed, .5, 1.)
            self.fresh(p); self.assertTrue(p.request_arm(1.)); p.stop_ack(True)
            self.fresh(p, 1.1, 2)
            p.guarded_velocity(command(1.11,3,velocity=[1.,.8,0.,0.,0.,1.5]),1.11,1110000000)
            p.deadman(1.11)
            self.assertEqual(p.tick(1.11).velocity, (speed,.5,1.))
            self.fresh(p, 1.8, 4)
            self.assertEqual(p.tick(1.8).kind, 'stop')
            self.assertEqual(p.reason, 'operator deadman expired')

    def test_field_caps_reject_invalid_values(self):
        for values in [(math.nan,.5,1.),(.81,.5,1.),(.8,.51,1.),(.8,.5,1.01),(0.,.5,1.)]:
            with self.assertRaises(ValueError):
                NavigationControlPolicy(True, *values)

    def fresh(self, p, t=1., seq=1):
        p.robot(int(t*1e9), t, [.33, 0., 0., 0.])
        p.guard(status(t, seq), t, int(t*1e9))
        p.guarded_velocity(command(t, seq), t, int(t*1e9))

    def armed(self):
        p = NavigationControlPolicy(enabled=True)
        self.fresh(p)
        self.assertTrue(p.request_arm(1.))
        p.stop_ack(True)
        self.fresh(p, 1.1, 2)
        p.deadman(1.1)
        self.assertEqual(p.tick(1.1).kind, 'move')
        return p

    def test_preview_cannot_arm(self):
        p = NavigationControlPolicy()
        self.fresh(p)
        self.assertFalse(p.request_arm(1.))

    def test_local_mode_and_second_goal_rearm(self):
        p=NavigationControlPolicy(enabled=True)
        def feed(t,seq,goal_id):
            p.robot(int(t*1e9),t,[.33,0.,0.,0.])
            p.guard(status(t,seq,planner_mode='local',far_ready=False,local_planner_ready=True,goal_id=goal_id),t,int(t*1e9))
            p.guarded_velocity(command(t,seq,goal_id=goal_id),t,int(t*1e9))
        feed(1.,1,500000000);self.assertTrue(p.request_arm(1.));p.stop_ack(True)
        feed(1.1,2,500000000);p.deadman(1.1);self.assertEqual(p.tick(1.1).kind,'move')
        feed(1.2,3,600000000);p.deadman(1.2);self.assertEqual(p.tick(1.2).kind,'stop')
        feed(1.3,4,600000000);p.deadman(1.3);self.assertEqual(p.tick(1.3).kind,'idle')
        self.assertTrue(p.request_arm(1.3));p.stop_ack(True)
        feed(1.4,5,600000000);p.deadman(1.4);self.assertEqual(p.tick(1.4).kind,'move')

    def test_caps_and_deadman_and_ack(self):
        p = NavigationControlPolicy(enabled=True)
        self.fresh(p); self.assertTrue(p.request_arm(1.))
        p.deadman(1.1); self.fresh(p, 1.1, 2)
        self.assertEqual(p.tick(1.1).kind, 'idle')
        p.stop_ack(True)
        p.deadman_started = False
        self.assertEqual(p.tick(1.1).kind, 'idle')
        p.deadman(1.1)
        self.assertEqual(p.tick(1.1).velocity, (.15, .1, .25))

    def test_invalid_status_contracts_stop(self):
        for change in [dict(mode='replay'), dict(use_sim_time=True), dict(sim_command_output=True),
                       dict(control_contract='p9explore'), dict(ready=False), dict(localized=False),
                       dict(far_ready=False), dict(planner_mode='invalid'),dict(planner_mode='local'),dict(route_command_ready=False), dict(goal=None),
                       dict(goal=[math.nan, 0., 0.]), dict(goal_id=None), dict(clock_reset_latched=True),
                       dict(path_stamp_ns=1), dict(created_stamp_ns=-1000000000), dict(created_stamp_ns=9000000000),
                       dict(status_sequence=2), dict(node_instance_id='nav-b')]:
            with self.subTest(change=change):
                p = self.armed()
                p.guard(status(1.2, 3, **change), 1.2, 1200000000)
                self.assertEqual(p.tick(1.2).kind, 'stop')

    def test_new_goal_in_status_disarms(self):
        p = self.armed()
        p.guard(status(1.2, 3, goal_id=600000000), 1.2, 1200000000)
        self.assertEqual(p.tick(1.2).kind, 'stop')
        p.guarded_velocity(command(1.21, 3, goal_id=600000000), 1.21, 1210000000)
        p.deadman(1.21)
        self.assertEqual(p.tick(1.21).kind, 'idle')

    def test_command_goal_change_before_status_disarms(self):
        p = self.armed()
        p.guarded_velocity(command(1.2, 3, goal_id=600000000), 1.2, 1200000000)
        self.assertEqual(p.tick(1.2).kind, 'stop')

    def test_invalid_atomic_commands_stop(self):
        for change in [dict(mode='replay'), dict(use_sim_time=True), dict(frame_id='camera_init'),
                       dict(control_contract='wrong'), dict(node_instance_id='nav-b'), dict(goal_id=None),
                       dict(command_sequence=2), dict(created_stamp_ns=1), dict(created_stamp_ns=9000000000),
                       dict(velocity=[math.nan, 0, 0, 0, 0, 0]), dict(velocity=[0, 0, 1, 0, 0, 0]),
                       dict(velocity=[1, 2])]:
            with self.subTest(change=change):
                p = self.armed()
                p.guarded_velocity(command(1.2, 3, **change), 1.2, 1200000000)
                self.assertEqual(p.tick(1.2).kind, 'stop')

    def test_commands_expire_and_do_not_auto_resume(self):
        p = self.armed()
        self.assertEqual(p.tick(1.46).kind, 'stop')
        self.fresh(p, 1.5, 3); p.deadman(1.5)
        self.assertEqual(p.tick(1.5).kind, 'idle')

    def test_inputs_must_update_after_arm(self):
        p = NavigationControlPolicy(enabled=True)
        self.fresh(p); p.request_arm(1.); p.stop_ack(True); p.deadman(1.1)
        self.assertEqual(p.tick(1.1).kind, 'idle')

    def test_telemetry_staleness_stops(self):
        p = self.armed()
        p.guard(status(1.7, 3), 1.7, 1700000000)
        p.guarded_velocity(command(1.7, 3), 1.7, 1700000000)
        p.deadman(1.7)
        self.assertEqual(p.tick(1.7).kind, 'stop')

    def test_deadman_expiry_and_competing_control(self):
        p = self.armed(); self.fresh(p, 1.8, 3)
        self.assertEqual(p.tick(1.8).kind, 'stop')
        p = self.armed(); p.competing_control()
        self.assertEqual(p.tick(1.2).kind, 'stop')

    def test_actual_navigation_contract(self):
        core = NavigationGuard()
        def feed(t):
            ns = int(t*1e9); core.clock(ns, t)
            core.odometry(ns, 'camera_init', 'base_link', (0,0,0), (0,0,0,1), t)
            for name in ('scan','terrain','terrain_ext','far_terrain'): core.cloud(name, ns, 'camera_init', 100, t)
            core.tracking(True,t);core.graph(1.,t);core.graph_ready(True,t)
            return ns
        ns=feed(10.)
        self.assertTrue(core.request_goal('camera_init',(1.,0.),10.)[0])
        self.assertFalse(snapshot(core,'live',False,'a',1,ns,10.)['route_command_ready'])
        ns=feed(10.3)
        self.assertTrue(core.waypoint(ns,'camera_init',(1.,0.,0.),10.3))
        self.assertTrue(core.global_route(ns,'camera_init',[(0.,0.,0.),(1.,0.,0.)],10.3))
        self.assertTrue(core.path(ns,'vehicle',[(0,0,0),(1,0,0)],10.3))
        self.assertFalse(snapshot(core,'live',False,'a',2,ns,10.3)['route_command_ready'])
        self.assertTrue(core.command(ns,'vehicle',(.1,0.,0.),10.3))
        self.assertTrue(snapshot(core,'live',False,'a',3,ns,10.3)['route_command_ready'])
        # A fresh local command cannot authorize a route to a reprojected goal.
        self.assertFalse(core.global_route(ns+1,'camera_init',[(0.,0.,0.),(2.,0.,0.)],10.31))
        self.assertFalse(snapshot(core,'live',False,'a',4,ns+1,10.31)['route_command_ready'])
        self.assertEqual(core.output(10.31),(0.,0.,0.))
        ns=feed(10.9)
        self.assertFalse(snapshot(core,'live',False,'a',4,ns,10.9)['route_command_ready'])
        core.stop()
        self.assertIsNone(snapshot(core,'live',False,'a',5,ns,10.9)['goal_id'])


if __name__ == '__main__': unittest.main()
