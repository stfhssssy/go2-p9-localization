#!/usr/bin/env python3
"""Offline launcher tests. Docker/DDS/robot control are never started."""
import contextlib
import hashlib
import io
import json
import math
from pathlib import Path
import subprocess
import tempfile
import unittest
from unittest.mock import patch

import point_nav as nav


def result(code=0, text=''):
    return subprocess.CompletedProcess([], code, text, '')


class LaunchTests(unittest.TestCase):
    def test_invalid_limits_rejected_before_any_command(self):
        for option, value in (('--speed', 'nan'), ('--speed', 'inf'), ('--speed', '0'),
                              ('--speed', '0.81'), ('--lateral', '0.51'), ('--yaw', '1.01')):
            with self.subTest(option=option, value=value), patch.object(nav, 'run') as run, contextlib.redirect_stderr(io.StringIO()):
                self.assertEqual(nav.main(['live', option, value]), 2)
                run.assert_not_called()

    def test_one_speed_profile_changes_every_layer_and_preserves_gates(self):
        template = json.loads((nav.BASE / 'defaults/navigation-point.json').read_text())
        original = json.loads(json.dumps(template))
        profile = nav.make_profile(template, dict(speed=.8, lateral=.2, yaw=.7))
        self.assertEqual(template, original)
        for component in ('local_planner', 'path_follower'):
            self.assertEqual(profile[component]['maxSpeed'], .8)
            self.assertEqual(profile[component]['autonomySpeed'], .8)
        self.assertAlmostEqual(profile['path_follower']['maxYawRate'], math.degrees(.7))
        self.assertEqual(profile['guard']['max_forward_m_s'], .8)
        self.assertEqual(profile['guard']['max_lateral_m_s'], .2)
        self.assertEqual(profile['guard']['max_yaw_rad_s'], .7)
        for key in ('max_goal_shift_m', 'command_timeout_sec', 'path_timeout_sec'):
            self.assertEqual(profile['guard'][key], original['guard'][key])

    def test_cli_cannot_override_control_speed(self):
        with contextlib.redirect_stderr(io.StringIO()), self.assertRaises(SystemExit):
            nav.parser().parse_args(['control', '--max-forward', '.8'])

    def test_bridge_limits_come_from_session_and_motion_is_opt_in(self):
        m = {'container_id': 'captured-container-id', 'limits': dict(speed=.8, lateral=.25, yaw=.75)}
        command = nav.control_args(m)
        self.assertNotIn('--enable-motion', command)
        self.assertEqual(command[3], 'captured-container-id')
        for name, value in (('--max-forward', '.8'), ('--max-lateral', '.25'), ('--max-yaw', '.75')):
            self.assertEqual(float(command[command.index(name) + 1]), float(value))
        self.assertIn('--enable-motion', nav.control_args(m, True))

    def test_existing_point_container_blocks_live(self):
        with patch.object(nav, 'inspect', return_value={'Id': 'old'}), patch.object(nav, 'run') as run:
            with self.assertRaisesRegex(ValueError, 'already exists'):
                nav.check_conflicts()
            run.assert_not_called()

    def test_existing_exploration_blocks_live(self):
        with patch.object(nav, 'inspect', return_value=None), patch.object(nav, 'run', return_value=result(text='p9-explore-live\n')):
            with self.assertRaisesRegex(ValueError, 'exploration'):
                nav.check_conflicts()

    def test_existing_lio_or_far_blocks_live(self):
        with patch.object(nav, 'inspect', return_value=None), patch.object(nav, 'run', side_effect=[result(), result(text='123\n')]):
            with self.assertRaisesRegex(ValueError, 'Point-LIO/FAR'):
                nav.check_conflicts()

    def test_cannot_skip_process_check_if_pgrep_failed(self):
        with patch.object(nav, 'inspect', return_value=None), patch.object(nav, 'run', side_effect=[result(), result(2)]):
            with self.assertRaisesRegex(ValueError, 'Could not check'):
                nav.check_conflicts()

    def test_clean_process_check(self):
        with patch.object(nav, 'inspect', return_value=None), patch.object(nav, 'run', side_effect=[result(), result(1)]):
            nav.check_conflicts()

    def test_iface_required_and_conflicting_discovery_removed(self):
        with patch.dict(nav.os.environ, {}, clear=True):
            with self.assertRaises(ValueError): nav.ros_environment()
        with patch.dict(nav.os.environ, {'SAR_ROBOT_IFACE': 'end0', 'ROS_LOCALHOST_ONLY': '1', 'ROS_STATIC_PEERS': 'old'}):
            env = nav.ros_environment()
            self.assertEqual(env['ROS_DOMAIN_ID'], '0')
            self.assertNotIn('ROS_LOCALHOST_ONLY', env)
            self.assertNotIn('ROS_STATIC_PEERS', env)
            self.assertIn('name="end0"', env['CYCLONEDDS_URI'])

    def test_actual_payload_complete(self):
        self.assertEqual(len(nav.payload_digest()), 64)

    def session_fixture(self, directory):
        root = Path(directory).resolve()
        output = root / 'runs/test-session'
        output.mkdir(parents=True)
        profile = output / 'navigation-point.yaml'
        profile.write_text('{}')
        nav_sha = hashlib.sha256(profile.read_bytes()).hexdigest()
        manifest = dict(kind=nav.KIND, session='session1', container_id='cid1', image_id='image1',
                        deployment_root=str(root), field_root=str(nav.BASE), planner='far',
                        limits=dict(speed=.8, lateral=.5, yaw=1.), payload_sha256='codehash',
                        navigation_config=str(profile), navigation_sha256=nav_sha)
        path = output / 'field-session.json'
        nav.write_json(path, manifest)
        labels = dict(kind=nav.KIND, session='session1', manifest=str(path), root=str(root),
                      field=str(nav.BASE), planner='far', payload_sha256='codehash', navigation_sha256=nav_sha,
                      speed='0.8', lateral='0.5', yaw='1.0')
        info = dict(Id='cid1', Image='image1', State={'Running': True},
                    Config={'Labels': {nav.LABEL + k: v for k, v in labels.items()}})
        return root, manifest, path, info

    def test_session_accepts_matching_id_labels_and_files(self):
        with tempfile.TemporaryDirectory() as directory:
            root, m, path, info = self.session_fixture(directory)
            with patch.object(nav, 'inspect', return_value=info), patch.object(nav, 'payload_digest', return_value='codehash'):
                self.assertEqual(nav.session(root), m)

    def test_session_rejects_recreated_container(self):
        with tempfile.TemporaryDirectory() as directory:
            root, m, path, info = self.session_fixture(directory)
            info['Id'] = 'new-container'
            with patch.object(nav, 'inspect', return_value=info), self.assertRaisesRegex(ValueError, 'identity mismatch'):
                nav.session(root)

    def test_session_rejects_manifest_only_speed_change(self):
        with tempfile.TemporaryDirectory() as directory:
            root, m, path, info = self.session_fixture(directory)
            m['limits']['speed'] = .5
            nav.write_json(path, m)
            with patch.object(nav, 'inspect', return_value=info), self.assertRaisesRegex(ValueError, 'identity mismatch'):
                nav.session(root)

    def test_session_rejects_profile_change(self):
        with tempfile.TemporaryDirectory() as directory:
            root, m, path, info = self.session_fixture(directory)
            Path(m['navigation_config']).write_text('{"changed":true}')
            with patch.object(nav, 'inspect', return_value=info), patch.object(nav, 'payload_digest', return_value='codehash'), self.assertRaisesRegex(ValueError, 'profile changed'):
                nav.session(root)

    def test_session_rejects_code_change(self):
        with tempfile.TemporaryDirectory() as directory:
            root, m, path, info = self.session_fixture(directory)
            with patch.object(nav, 'inspect', return_value=info), patch.object(nav, 'payload_digest', return_value='newcode'), self.assertRaisesRegex(ValueError, 'code changed'):
                nav.session(root)

    def test_startup_captures_container_identity_without_motion(self):
        with tempfile.TemporaryDirectory() as directory:
            home = Path(directory).resolve()
            root = home / 'p9-explore'
            (root / 'config').mkdir(parents=True)
            (root / 'config/live.yaml').write_text('calibrated: true\n')
            (root / 'explore.sh').write_text('# mocked\n')
            env = {'SAR_ROBOT_IFACE': 'end0', 'ROS_DOMAIN_ID': '0', 'RMW_IMPLEMENTATION': 'rmw_cyclonedds_cpp',
                   'ROS_AUTOMATIC_DISCOVERY_RANGE': 'SUBNET', 'CYCLONEDDS_URI': '<dds/>'}
            calls = []
            def fake_run(args, **kwargs):
                calls.append([str(x) for x in args])
                return result(text='cid1\n' if args[:2] == ['docker', 'create'] else '')
            args = nav.parser().parse_args(['live', '--planner', 'far', '--speed', '.8', '--yaw', '1'])
            with patch.object(nav.Path, 'home', return_value=home), patch.object(nav, 'ros_environment', return_value=env), \
                 patch.object(nav, 'check_conflicts'), patch.object(nav, 'run', side_effect=fake_run), \
                 patch.object(nav, 'inspect', return_value={'Id': 'cid1', 'Image': 'image1'}), \
                 patch.object(nav.os, 'execvpe') as execute, contextlib.redirect_stdout(io.StringIO()):
                nav.live(args, root)
            manifest = json.loads(next((root / 'runs').glob('*/field-session.json')).read_text())
            self.assertEqual(manifest['container_id'], 'cid1')
            self.assertEqual(manifest['limits']['speed'], .8)
            self.assertFalse(manifest['hardware_control'])
            self.assertEqual((root / 'config/live.yaml').read_text(), 'calibrated: true\n')
            self.assertEqual(calls[0][-3:], ['sync-time', '--seconds', '15'])
            create = next(c for c in calls if c[:2] == ['docker', 'create'])
            self.assertNotIn('--enable-motion', create)
            self.assertIn('p9nav', create)
            self.assertNotIn('p9explore', create)
            self.assertEqual(create[create.index('--planner') + 1], 'far')
            self.assertTrue(any('org.p9.field.speed=0.8' == part for part in create))
            self.assertEqual(execute.call_args.args[1], ['docker', 'start', '-a', nav.CONTAINER])


if __name__ == '__main__':
    unittest.main()
