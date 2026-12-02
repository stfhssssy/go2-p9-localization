#!/usr/bin/env python3
"""Caffeine point navigation launcher. Live starts planning; motion is opt-in."""
import argparse
import copy
from datetime import datetime, timezone
import fcntl
import hashlib
import json
import math
import os
from pathlib import Path
import re
import subprocess
import sys
import uuid

BASE = Path(__file__).resolve().parent
CONTAINER = 'p9-point-plan'
ENTRY = '/usr/local/bin/p9explore-entrypoint'
IMAGE = 'sha256:c21a504e7d5095bc7acf67904a0e1c95a6829be5dd33035f12fff2519964f656'
KIND = 'p9-point-field-v1'
LABEL = 'org.p9.field.'
OVERLAYS = ('guard_node.py', 'attended_contract.py', 'guard_core.py', 'terrain_filter.py', 'cli.py')
LOCK_HANDLE = None


def run(args, *, capture=False, check=True, env=None):
    return subprocess.run([str(a) for a in args], check=check, text=True,
                          stdout=subprocess.PIPE if capture else None,
                          stderr=subprocess.PIPE if capture else None, env=env)


def inspect(name=CONTAINER):
    result = run(['docker', 'inspect', name], capture=True, check=False)
    if result.returncode:
        return None
    data = json.loads(result.stdout)
    return data[0] if len(data) == 1 else None


def check_limits(speed, lateral, yaw):
    for name, value, maximum in (('speed', speed, .8), ('lateral', lateral, .5), ('yaw', yaw, 1.)):
        if type(value) not in (float, int) or not math.isfinite(value) or not 0 < value <= maximum:
            raise ValueError(f'{name} must be finite and in (0, {maximum}]')
    return dict(speed=float(speed), lateral=float(lateral), yaw=float(yaw))


def make_profile(template, limits):
    limits = check_limits(**limits)
    profile = copy.deepcopy(template)
    for key in ('local_planner', 'path_follower'):
        profile.setdefault(key, {}).update(maxSpeed=limits['speed'], autonomySpeed=limits['speed'])
    profile['path_follower']['maxYawRate'] = math.degrees(limits['yaw'])
    profile.setdefault('guard', {}).update(max_forward_m_s=limits['speed'],
                                         max_lateral_m_s=limits['lateral'], max_yaw_rad_s=limits['yaw'])
    return profile


def ros_environment():
    interface = os.environ.get('SAR_ROBOT_IFACE', '')
    if not re.fullmatch(r'[A-Za-z0-9_.:-]+', interface):
        raise ValueError('SAR_ROBOT_IFACE is missing/invalid; run in the robot login environment')
    env = dict(os.environ)
    for key in ('ROS_LOCALHOST_ONLY', 'ROS_STATIC_PEERS'):
        env.pop(key, None)
    env.update(ROS_DOMAIN_ID='0', RMW_IMPLEMENTATION='rmw_cyclonedds_cpp',
               ROS_AUTOMATIC_DISCOVERY_RANGE='SUBNET',
               CYCLONEDDS_URI='<CycloneDDS><Domain><General><Interfaces><NetworkInterface name="'
               + interface + '"/></Interfaces></General></Domain></CycloneDDS>')
    return env


def payload_digest(base=BASE):
    files = [base / 'point_nav.py', base / 'plan', base / 'defaults/navigation-point.json']
    files += [base / 'overlay' / name for name in (*OVERLAYS, 'navigation.launch.py')]
    files += [base / 'control' / name for name in
              ('p9nav_control.py', 'navigation_control_core.py', 'control_core.py', 'control_cleanup.py')]
    h = hashlib.sha256()
    for path in sorted(files):
        if not path.is_file():
            raise ValueError(f'Missing field package file: {path}')
        h.update(str(path.relative_to(base)).encode() + b'\0' + path.read_bytes() + b'\0')
    return h.hexdigest()


def check_conflicts():
    if inspect() is not None:
        raise ValueError(f'{CONTAINER} already exists; stop its control terminal and use plan shutdown first')
    active = run(['docker', 'ps', '--format', '{{.Names}}'], capture=True).stdout.splitlines()
    if 'p9-explore-live' in active:
        raise ValueError('p9-explore-live is running; shut down exploration before point navigation')
    existing = run(['pgrep', '-f', '^/[^ ]*/pointlio_mapping( |$)|^/[^ ]*/far_planner( |$)'],
                   capture=True, check=False)
    if existing.returncode == 0:
        raise ValueError('Another Point-LIO/FAR process is running; stop the previous stack first')
    if existing.returncode != 1:
        raise ValueError('Could not check for existing Point-LIO/FAR processes')


def overlay_mounts(base=BASE):
    package = '/opt/p9_ws/install/go2_p9_navigation'
    args = []
    for name in OVERLAYS:
        args += ['-v', f'{base}/overlay/{name}:{package}/lib/python3.12/site-packages/go2_p9_navigation/{name}:ro']
    args += ['-v', f'{base}/overlay/navigation.launch.py:{package}/share/go2_p9_navigation/launch/navigation.launch.py:ro']
    return args


def write_json(path, data):
    temporary = path.with_suffix('.tmp')
    temporary.write_text(json.dumps(data, indent=2, allow_nan=False) + '\n')
    temporary.replace(path)


def live(args, root):
    limits = check_limits(args.speed, args.lateral, args.yaw)
    env = ros_environment()
    digest = payload_digest()
    for path in (root / 'explore.sh', root / 'config/live.yaml'):
        if not path.is_file():
            raise ValueError(f'Existing calibrated deployment required: {path}')
    if not str(root).startswith(str(Path.home().resolve()) + '/'):
        raise ValueError('Deployment root must be below the robot home directory')
    check_conflicts()
    template = json.loads((BASE / 'defaults/navigation-point.json').read_text())
    profile = make_profile(template, limits)
    run([root / 'explore.sh', 'sync-time', '--seconds', '15'], env=env)
    # Recheck after clock observation, before creating a new stack.
    check_conflicts()
    tag = datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%S.%fZ') + '-' + uuid.uuid4().hex[:8]
    output = root / 'runs' / ('point-field-' + tag)
    output.mkdir(parents=True, exist_ok=False)
    navigation = output / 'navigation-point.yaml'
    write_json(navigation, profile)  # JSON is valid YAML; no extra host Python packages needed.
    manifest_path = output / 'field-session.json'
    nav_sha = hashlib.sha256(navigation.read_bytes()).hexdigest()
    image = os.environ.get('P9_POINT_IMAGE', IMAGE)
    labels = {'kind': KIND, 'session': tag, 'manifest': str(manifest_path), 'root': str(root),
              'field': str(BASE), 'planner': args.planner, 'payload_sha256': digest,
              'navigation_sha256': nav_sha, **{k: repr(v) for k, v in limits.items()}}
    create = ['docker', 'create', '--rm', '--init', '--name', CONTAINER, '--network', 'host', '--ipc', 'host',
              '--stop-signal', 'SIGINT', '--stop-timeout', '30']
    for key, value in labels.items():
        create += ['--label', LABEL + key + '=' + value]
    for key in ('ROS_DOMAIN_ID', 'RMW_IMPLEMENTATION', 'ROS_AUTOMATIC_DISCOVERY_RANGE', 'CYCLONEDDS_URI'):
        create += ['-e', key + '=' + env[key]]
    create += ['-e', 'ROS_LOG_DIR=' + str(output / 'ros-logs'),
               '-v', f'{Path.home()}:{Path.home()}', '-v', '/opt/sar:/opt/sar:ro',
               '-v', f'{BASE}:{BASE}:ro'] + overlay_mounts()
    create += [image, 'p9nav', 'live', '--config', str(root / 'config/live.yaml'),
               '--planner', args.planner, '--navigation-config', str(navigation), '--output', str(output / 'stack')]
    created_id = run(create, capture=True, env=env).stdout.strip()
    info = inspect()
    if not info or info['Id'] != created_id:
        raise ValueError('Created container identity mismatch; container was not started')
    manifest = dict(kind=KIND, session=tag, container_id=created_id, image_id=info['Image'],
                    deployment_root=str(root), field_root=str(BASE), planner=args.planner, limits=limits,
                    navigation_config=str(navigation), navigation_sha256=nav_sha,
                    payload_sha256=digest, output=str(output), hardware_control=False,
                    created_utc=datetime.now(timezone.utc).isoformat())
    write_json(manifest_path, manifest)
    print(f'Point navigation: {args.planner}; limits {limits}', flush=True)
    print(f'Run: {output}\nPlanning only. Open plan rviz; control is a separate opt-in command.', flush=True)
    os.execvpe('docker', ['docker', 'start', '-a', CONTAINER], env)


def session(root, *, require_running=True):
    info = inspect()
    if not info:
        raise ValueError(f'{CONTAINER} is absent; start plan live first')
    if require_running and not info.get('State', {}).get('Running'):
        raise ValueError(f'{CONTAINER} is not running')
    labels = info.get('Config', {}).get('Labels') or {}
    if labels.get(LABEL + 'kind') != KIND:
        raise ValueError('This container was not created by this field launcher; use its original plan.sh or restart with plan live')
    path = Path(labels.get(LABEL + 'manifest', '')).resolve()
    if not path.is_relative_to(root / 'runs'):
        raise ValueError('Session manifest is outside this deployment runs directory')
    manifest = json.loads(path.read_text())
    limits = check_limits(**manifest['limits'])
    expected = {'kind': KIND, 'session': manifest['session'], 'root': str(root),
                'field': str(BASE), 'planner': manifest['planner'],
                'payload_sha256': manifest['payload_sha256'],
                'navigation_sha256': manifest['navigation_sha256'],
                **{k: repr(v) for k, v in limits.items()}}
    if (manifest['container_id'] != info['Id'] or manifest['image_id'] != info['Image']
            or manifest['deployment_root'] != str(root) or manifest['field_root'] != str(BASE)
            or manifest['kind'] != KIND or manifest['planner'] not in ('far', 'local')
            or any(labels.get(LABEL + key) != value for key, value in expected.items())):
        raise ValueError('Container/session/limit identity mismatch; restart this stack')
    if payload_digest() != manifest['payload_sha256']:
        raise ValueError('Field code changed since startup; restart before using this controller')
    navigation = Path(manifest['navigation_config'])
    if not navigation.resolve().is_relative_to(root / 'runs'):
        raise ValueError('Navigation profile outside deployment runs')
    if hashlib.sha256(navigation.read_bytes()).hexdigest() != manifest['navigation_sha256']:
        raise ValueError('Navigation profile changed since startup; restart to change speeds')
    return manifest


def control_args(manifest, enable_motion=False):
    limits = check_limits(**manifest['limits'])
    command = ['docker', 'exec', '-it', manifest['container_id'], ENTRY, 'python3',
               str(BASE / 'control/p9nav_control.py'), '--max-forward', str(limits['speed']),
               '--max-lateral', str(limits['lateral']), '--max-yaw', str(limits['yaw'])]
    if enable_motion:
        command += ['--enable-motion']
    return command


def execute(args, root):
    global LOCK_HANDLE
    if args.command == 'live':
        return live(args, root)
    if args.command == 'camera':
        os.execv(str(root / 'explore.sh'), [str(root / 'explore.sh'), 'camera'])
    if args.command == 'control':
        manifest = session(root)
        if not sys.stdin.isatty() or not sys.stdout.isatty():
            raise ValueError('Use a TurboVNC terminal or ssh -t for attended control')
        LOCK_HANDLE = (root / 'runs/navigation-control.lock').open('a')
        try:
            fcntl.flock(LOCK_HANDLE, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            raise ValueError('Another point-navigation control terminal holds the lock')
        os.set_inheritable(LOCK_HANDLE.fileno(), True)
        command = control_args(manifest, args.enable_motion)
        print('Using current run limits: ' + json.dumps(manifest['limits']), flush=True)
        os.execvp(command[0], command)
    if args.command == 'rviz':
        manifest = session(root)
        config = root / 'config' / ('navigation.rviz' if manifest['planner'] == 'far' else 'navigation-local.rviz')
        if not config.is_file():
            raise ValueError(f'Missing RViz configuration: {config}')
        env = ros_environment()
        env.setdefault('DISPLAY', ':1')
        env.setdefault('XAUTHORITY', str(Path.home() / '.Xauthority'))
        script = 'set -e; source /opt/ros/jazzy/setup.bash; exec vglrun rviz2 -d "$1"'
        os.execvpe('bash', ['bash', '-c', script, 'p9-field-rviz', str(config)], env)
    prefix = ['docker', 'exec', CONTAINER, ENTRY]
    if args.command == 'status':
        manifest = session(root)
        print(json.dumps({'planner': manifest['planner'], 'limits': manifest['limits'], 'output': manifest['output']}, indent=2), flush=True)
        return run(prefix + ['timeout', '8', 'ros2', 'topic', 'echo', '/p9/navigation/status',
                             'std_msgs/msg/String', '--once', '--full-length', '--qos-reliability', 'best_effort']).returncode
    if args.command == 'shutdown':
        # Stopping must remain possible even when files changed or validation fails.
        if not inspect():
            print('Point navigation is already stopped.')
            return 0
        run(prefix + ['p9nav', 'stop'], check=False)
        run(prefix + ['p9', 'save'], check=False)
        info = inspect()
        if info and not info.get('State', {}).get('Running'):
            return run(['docker', 'rm', CONTAINER]).returncode
        return run(['docker', 'stop', '--signal', 'SIGINT', '--time', '30', CONTAINER]).returncode
    if args.command == 'stop':
        return run(prefix + ['p9nav', 'stop']).returncode
    session(root)
    if args.command == 'save':
        return run(prefix + ['p9', 'save']).returncode
    if args.command == 'goal':
        if not all(math.isfinite(value) for value in (args.x, args.y)):
            raise ValueError('Goal coordinates must be finite')
        return run(prefix + ['p9nav', 'goal', str(args.x), str(args.y)]).returncode
    if args.command == 'doctor':
        print(json.dumps(session(root), indent=2), flush=True)
        for topic, msg in (('/p9/navigation/status', 'std_msgs/msg/String'),
                           ('/p9/navigation/raw_cmd_vel', 'geometry_msgs/msg/TwistStamped'),
                           ('/p9/navigation/attended_command', 'std_msgs/msg/String'),
                           ('/lf/sportmodestate', 'unitree_go/msg/SportModeState')):
            print('\nOBSERVING ' + topic, flush=True)
            run(prefix + ['timeout', '5', 'ros2', 'topic', 'echo', topic, msg, '--once',
                          '--full-length', '--qos-reliability', 'best_effort'], check=False)
        return 0
    raise ValueError('Unknown command')


def parser():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--deployment-root', type=Path, default=Path.home() / 'p9-explore')
    sub = p.add_subparsers(dest='command', required=True)
    s = sub.add_parser('live', help='Start localization, map and FAR/local planning; no motion bridge')
    s.add_argument('--planner', choices=('far', 'local'), default='far')
    s.add_argument('--speed', type=float, default=.5, help='Forward speed limit m/s, maximum .8')
    s.add_argument('--lateral', type=float, default=.5, help='Lateral speed limit m/s, maximum .5')
    s.add_argument('--yaw', type=float, default=1., help='Yaw rate limit rad/s, maximum 1')
    s = sub.add_parser('control', help='Read-only by default; obtains limits from the current run')
    s.add_argument('--enable-motion', action='store_true')
    s = sub.add_parser('goal', help='Goal X Y in camera_init metres')
    s.add_argument('x', type=float); s.add_argument('y', type=float)
    for name in ('camera', 'rviz', 'status', 'doctor', 'stop', 'save', 'shutdown'):
        sub.add_parser(name)
    return p


def main(argv=None):
    p = parser()
    args = p.parse_args(argv)
    try:
        return execute(args, args.deployment_root.expanduser().resolve()) or 0
    except (OSError, ValueError, KeyError, TypeError, subprocess.CalledProcessError) as error:
        print('Error: ' + str(error), file=sys.stderr)
        return 2


if __name__ == '__main__':
    sys.exit(main())
