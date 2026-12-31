"""Launch A1 navigation using installed upstream components (Apache-2.0)."""

from pathlib import Path
from tempfile import TemporaryDirectory

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, RegisterEventHandler, TimerAction
from launch.event_handlers import OnShutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from navigation_manager.config import build_nav_params


# The lifecycle manager activates nodes in this order. Each executable uses its
# own name as the node name, matching the keys in the ROS parameter file.
COMPONENTS = (
    ('nav2_map_server', 'map_server'),
    ('nav2_amcl', 'amcl'),
    ('nav2_planner', 'planner_server'),
    ('nav2_controller', 'controller_server'),
    ('nav2_smoother', 'smoother_server'),
    ('nav2_behaviors', 'behavior_server'),
    ('nav2_bt_navigator', 'bt_navigator'),
    ('nav2_velocity_smoother', 'velocity_smoother'),
    ('nav2_collision_monitor', 'collision_monitor'),
)

# Controllers → cmd_vel_nav → smoother → cmd_vel_smoothed → monitor → cmd_vel.
REMAPPINGS = {
    # Only the mission node may convert a manual /goal_pose to a Nav2 action.
    'bt_navigator': [('goal_pose', 'bt_navigator/goal_pose')],
    'controller_server': [('cmd_vel', 'cmd_vel_nav')],
    'behavior_server': [('cmd_vel', 'cmd_vel_nav')],
    'velocity_smoother': [('cmd_vel', 'cmd_vel_nav'), ('cmd_vel_smoothed', 'cmd_vel_smoothed')],
}


def _check_exit(event, context):
    if not context.is_shutdown:
        raise RuntimeError(f'Navigation process exited unexpectedly ({event.returncode})')


def _start(context):
    def value(name):
        return LaunchConfiguration(name).perform(context)

    sim_time = value('use_sim_time') == 'true'
    actions = []
    if value('run_dir'):
        work = Path(value('run_dir')).expanduser().resolve(strict=True)
    else:
        directory = TemporaryDirectory(prefix='a1-nav-')
        work = Path(directory.name)
        actions.append(RegisterEventHandler(OnShutdown(on_shutdown=[
            OpaqueFunction(function=lambda context: directory.cleanup())
        ])))
    timeout = value('nav_server_timeout_ms')
    build_nav_params(work, value('map_yaml'), int(timeout) if timeout else None,
                     use_sim_time=sim_time, mppi_traces=value('mppi_traces') == 'true')
    params = str(work / 'nav2.yaml')
    for package, name in COMPONENTS:
        actions.append(Node(
            package=package,
            executable=name,
            name=name,
            parameters=[params],
            remappings=REMAPPINGS.get(name, []),
            output='log', on_exit=_check_exit,
        ))

    # Allow DDS service discovery before the manager begins synchronous transitions.
    manager = Node(
        package='nav2_lifecycle_manager',
        executable='lifecycle_manager',
        name='lifecycle_manager_rtrnc',
        parameters=[{
            'use_sim_time': sim_time,
            'autostart': True,
            'node_names': [name for _, name in COMPONENTS],
            'bond_timeout': 10.,
        }],
        output='screen', on_exit=_check_exit,
    )
    actions.append(TimerAction(period=2., actions=[manager]))
    actions.append(Node(
        package='navigation_manager', executable='a1_mission', output='screen',
        parameters=[{'use_sim_time': sim_time}], on_exit=_check_exit,
    ))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('map_yaml', description='Occupancy map YAML, including its image path.'),
        DeclareLaunchArgument('use_sim_time', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('mppi_traces', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('run_dir', default_value='',
                              description='Existing log directory for a new nav2.yaml.'),
        DeclareLaunchArgument('nav_server_timeout_ms', default_value=''),
        OpaqueFunction(function=_start),
    ])
