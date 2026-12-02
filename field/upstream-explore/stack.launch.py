"""P9 scan-time body odometry -> official indoor TARE -> Go2 local planner."""
import os
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import ExecuteProcess, GroupAction, IncludeLaunchDescription, RegisterEventHandler, Shutdown
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import AnyLaunchDescriptionSource, PythonLaunchDescriptionSource
from launch_ros.actions import Node, SetRemap
import yaml

HERE = Path(__file__).resolve().parent


def include(pkg, file, **args):
    path = str(Path(get_package_share_directory(pkg)) / file)
    source = PythonLaunchDescriptionSource if pkg == 'tare_planner' else AnyLaunchDescriptionSource
    return IncludeLaunchDescription(source(path), launch_arguments=args.items())


def generate_launch_description():
    core = ExecuteProcess(cmd=['p9', 'live', '--config', os.environ['P9_LIVE_CONFIG'],
                               '--output', os.environ['P9_MAP_OUTPUT']], output='screen')
    config = yaml.safe_load(Path(os.environ['P9_LIVE_CONFIG']).read_text())
    mapping = config['mapping']
    if not (mapping.get('publish_terrain_inputs') and mapping.get('publish_base_frame')
            and mapping.get('base_frame', 'base_link') == 'base_link'):
        raise ValueError('Exploration requires P9 scan-time body odometry and registered scans')
    if mapping.get('publish_map_alias') and mapping.get('map_alias_frame', 'map') != 'map':
        raise ValueError('The TARE indoor profile uses map as its world frame')
    return assemble(core, mapping.get('publish_map_alias', False))


def assemble(core, map_alias_enabled, *, test_transport=False):
    ready = ExecuteProcess(cmd=['python3', str(HERE / 'wait_inputs.py')], output='screen')
    sport = ExecuteProcess(cmd=['python3', str(HERE / 'sport.py')] + (['--ros-args', '-r', '/api/sport/request:=/test/sport']
                        if test_transport else []), output='screen')
    tare = GroupAction([
        SetRemap(src='/state_estimation_at_scan', dst='/state_estimation'),
        include('tare_planner', 'explore_indoor.launch', rviz='false'),
    ])
    # P9 publishes the body pose already. Upstream local_planner.launch supplies sensor -> vehicle.
    transforms = [('base_link', 'sensor')]
    if not map_alias_enabled:
        transforms.append(('map', 'camera_init'))
    tf = [Node(package='tf2_ros', executable='static_transform_publisher',
               name='upstream_tf_' + child, arguments=['--frame-id', parent, '--child-frame-id', child])
          for parent, child in transforms]
    planners = [
        include('terrain_analysis', 'launch/terrain_analysis.launch'),
        include('terrain_analysis_ext', 'launch/terrain_analysis_ext.launch', checkTerrainConn='true'),
        GroupAction([SetRemap(src='/cmd_vel', dst='/p9/upstream/cmd_vel'),
                     include('local_planner', 'launch/local_planner.launch',
                             autonomyMode='true', is_real_robot='false', sensorOffsetX='0.0')]),
    ]

    def on_exit(event, context):
        if context.is_shutdown:
            return []
        if event.action is ready and event.returncode == 0:
            return [tare]
        return [Shutdown(reason=f'{event.process_name} exited ({event.returncode})')]

    return LaunchDescription([RegisterEventHandler(OnProcessExit(on_exit=on_exit)), core, *tf,
                              *planners, sport, ready])
