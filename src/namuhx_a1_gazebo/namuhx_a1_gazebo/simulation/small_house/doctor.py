"""Offline dependency checks. Do not create any nodes or send commands."""

import ctypes
import importlib
import json
import subprocess
import sys
from xml.etree import ElementTree as ET

from ament_index_python.packages import get_package_prefix
from namuhx_a1_gazebo.simulation.small_house.config import (
    GUARD,
    missing_render_tools,
    NATIVE,
)
from namuhx_a1_gazebo.simulation.small_house.prepare import house_directory, robot_description
from navigation_manager.config import mission_binary, navigation_parameters


def check():
    if sys.version_info[:2] != (3, 12):
        raise RuntimeError('Expected Ubuntu Python 3.12')
    for module in (
        'a1_visualization.viser_viewer',
        'a1_visualization.lab_bridge',
        'navigation_manager.health',
        'namuhx_a1_gazebo.simulation.small_house.pedestrian',
        'gz.msgs10.empty_pb2',
        'gz.transport13',
        'gz.msgs10.scene_pb2',
    ):
        importlib.import_module(module)
    for package in (
        'nav2_amcl',
        'nav2_map_server',
        'nav2_navfn_planner',
        'nav2_planner',
        'nav2_mppi_controller',
        'nav2_controller',
        'nav2_bt_navigator',
        'nav2_lifecycle_manager',
        'nav2_smoother',
        'nav2_behaviors',
        'nav2_collision_monitor',
        'nav2_velocity_smoother',
        'ros_gz_bridge',
        'robot_state_publisher',
    ):
        get_package_prefix(package)

    for library in (GUARD, NATIVE / 'libpedestrian.so'):
        ctypes.CDLL(str(library))

    profile = json.loads(subprocess.check_output([mission_binary(), '--describe'], timeout=10))
    if profile != {'mode': 'point_goal', 'frame': 'map'}:
        raise RuntimeError('Rebuild the C++ point-goal controller with ./a1 build')

    house = house_directory()
    navigation_parameters(house / 'maps/home2.yaml')
    ET.parse(house / 'worlds/small_house.world')
    robot_description()
    print(
        'OK · Jazzy, Gazebo Harmonic, Nav2, A1 libraries and house assets '
        f'· Python {sys.version.split()[0]}'
    )
    missing = missing_render_tools()
    if missing:
        print(
            f'Software rendering needs {", ".join(missing)}. Install xvfb and xauth or use --egl.'
        )


if __name__ == '__main__':
    try:
        check()
    except (
        ImportError,
        OSError,
        LookupError,
        ValueError,
        RuntimeError,
        subprocess.SubprocessError,
    ) as error:
        raise SystemExit(f'A1 preflight failed: {error}') from error
