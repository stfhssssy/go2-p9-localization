"""Reuse the field FAR stack with the CSV mission as its navigation guard."""
import importlib.util
import os
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import OpaqueFunction, SetLaunchConfiguration

HERE = Path(__file__).resolve().parent


def assemble(localization_source=None):
    entry = Path(get_package_share_directory('go2_p9_navigation')) / 'launch/navigation.launch.py'
    spec = importlib.util.spec_from_file_location('p9_field_nav', entry)
    graph = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(graph)
    params = dict(mode='live', config=os.environ['P9_LIVE_CONFIG'], output=os.environ['P9_MISSION_OUTPUT'],
                  navigation_config=str(HERE/'navigation.json'), planner_mode='far',
                  sim_command_output='false', rviz='false')
    return LaunchDescription([*[SetLaunchConfiguration(k, v) for k, v in params.items()],
        OpaqueFunction(function=graph.setup, kwargs=dict(guard_program=str(HERE/'far_driver.py'),
                                                         localization_source=localization_source))])


def generate_launch_description():
    return assemble()
