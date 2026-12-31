"""Attach RViz to an existing graph. This launch never starts a controller."""

from ament_index_python.packages import get_package_share_path
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    config = get_package_share_path('a1_visualization') / 'rviz/a1_nav2.rviz'
    return LaunchDescription([
        DeclareLaunchArgument('config', default_value=str(config)),
        DeclareLaunchArgument('use_sim_time', default_value='true', choices=['true', 'false']),
        Node(
            package='rviz2', executable='rviz2', name='a1_rviz',
            arguments=['-d', LaunchConfiguration('config')],
            parameters=[{'use_sim_time': ParameterValue(
                LaunchConfiguration('use_sim_time'), value_type=bool)}],
            output='screen',
        ),
    ])
