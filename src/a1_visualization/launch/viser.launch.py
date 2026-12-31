"""Attach only the dashboard, reusing the Small House virtual environment."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.substitutions import EnvironmentVariable, LaunchConfiguration
from launch_ros.substitutions import ExecutableInPackage


def check_exit(event, context):
    if event.returncode and not context.is_shutdown:
        raise RuntimeError(f'Viser exited with code {event.returncode}')


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('port', default_value='8810'),
        DeclareLaunchArgument('domain', default_value=EnvironmentVariable(
            'ROS_DOMAIN_ID', default_value='93')),
        DeclareLaunchArgument('world', default_value='default'),
        ExecuteProcess(
            cmd=[ExecutableInPackage(package='namuhx_a1_gazebo', executable='nav2'),
                 'viewer', '--port', LaunchConfiguration('port'),
                 '--world', LaunchConfiguration('world')],
            additional_env={'ROS_DOMAIN_ID': LaunchConfiguration('domain')},
            output='screen', on_exit=check_exit,
        ),
    ])
