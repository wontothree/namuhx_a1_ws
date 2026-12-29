#!/usr/bin/env python3
"""Launch the Small House Nav2 supervisor with Gazebo Harmonic."""

import os
from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
from launch.substitutions import EnvironmentVariable, LaunchConfiguration
from launch_ros.substitutions import ExecutableInPackage


TRACKS = Path(__file__).resolve().parent.parent / 'tracks'
MAPS = sorted(p.parent.parent.name for p in TRACKS.glob('*/worlds/small_house.world'))


def _map_env(name):
    """Select a track. An empty name keeps A1_MAP_DIR as the caller set it."""
    if not name:
        return {}
    return {'A1_MAP_DIR': '' if name == 'small_house' else str(TRACKS / name)}


def _check_exit(event, context):
    # ExecuteProcess normally logs a nonzero exit without failing ros2 launch.
    if event.returncode and not context.is_shutdown:
        raise RuntimeError(f'Small House Nav2 exited with code {event.returncode}')


def _start_nav2(context):
    viewer = LaunchConfiguration('viewer').perform(context) == 'true'
    run_dir = LaunchConfiguration('run_dir').perform(context)
    cmd = [
        ExecutableInPackage(package='namuhx_a1_gazebo', executable='nav2'),
        'run' if viewer else 'house',
        '--domain', LaunchConfiguration('domain'),
        '--port', LaunchConfiguration('port'),
        ['--', LaunchConfiguration('renderer')],
    ]
    if run_dir:
        cmd.extend(['--run-dir', run_dir])

    # The supervisor owns its ROS children and needs up to 10 s to stop them.
    return [ExecuteProcess(
        additional_env={
            'A1_LAUNCH_PID': str(os.getpid()),
            **_map_env(LaunchConfiguration('map').perform(context)),
        },
        cmd=cmd, output='screen', sigterm_timeout='12', on_exit=_check_exit,
    )]


def generate_launch_description():
    """Declare options shared by the dashboard and headless runs."""
    return LaunchDescription([
        DeclareLaunchArgument(
            'map', default_value='', choices=['', 'small_house', *MAPS],
            description='Map to load. Empty uses A1_MAP_DIR, or Small House if it is unset.'),
        DeclareLaunchArgument(
            'domain', default_value=EnvironmentVariable('ROS_DOMAIN_ID', default_value='93'),
            description='ROS domain ID (0-101).'),
        DeclareLaunchArgument(
            'port', default_value='8810', description='Local dashboard port.'),
        DeclareLaunchArgument(
            'run_dir', default_value='',
            description='New log directory. Leave empty for a timestamped directory.'),
        DeclareLaunchArgument(
            'renderer', default_value='software', choices=['software', 'egl'],
            description='Render with Xvfb and Mesa or GPU EGL.'),
        DeclareLaunchArgument(
            'viewer', default_value='true', choices=['true', 'false'],
            description='Start the dashboard and overhead camera.'),
        OpaqueFunction(function=_start_nav2),
    ])
