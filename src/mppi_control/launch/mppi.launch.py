"""Follow a track's centerline with a sampling-based MPC. Start sim.launch.py with the same map first.

  ros2 launch mppi_control mppi.launch.py map:=circle_track algorithm:=svg_mppi rviz:=true
"""

from ament_index_python.packages import get_package_share_path
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from mppi_control.algorithms import ALGORITHMS

SHARE = get_package_share_path('mppi_control')


def start(context):
    path = LaunchConfiguration('path').perform(context)
    if not path:
        name = LaunchConfiguration('map').perform(context)
        file = get_package_share_path('namuhx_a1_gazebo') / 'tracks' / name / 'paths/centerline.csv'
        if not file.is_file():
            raise FileNotFoundError(f'{file}: add centerline to track.yaml, run make_tracks.py, '
                                    'and rebuild namuhx_a1_gazebo')
        path = str(file)
    overrides = {'use_sim_time': True, 'path_file': path}
    if algorithm := LaunchConfiguration('algorithm').perform(context):
        overrides['algorithm'] = algorithm
    return [Node(
        package='mppi_control', executable='mppi_node', output='screen',
        parameters=[LaunchConfiguration('config').perform(context), overrides],
    )]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('map', default_value='circle_track',
                              description='Track whose centerline to follow.'),
        DeclareLaunchArgument('path', default_value='',
                              description='CSV with x and y columns. Overrides map.'),
        DeclareLaunchArgument('algorithm', default_value='', choices=['', *ALGORITHMS],
                              description='Overrides the algorithm in the parameter file.'),
        DeclareLaunchArgument('config', default_value=str(SHARE / 'config/mppi.yaml'),
                              description='Parameter file.'),
        DeclareLaunchArgument('rviz', default_value='false', choices=['true', 'false'],
                              description='Show every MPPI step in RViz.'),
        OpaqueFunction(function=start),
        Node(package='rviz2', executable='rviz2', arguments=['-d', str(SHARE / 'rviz/mppi.rviz')],
             parameters=[{'use_sim_time': True}],
             condition=IfCondition(LaunchConfiguration('rviz'))),
    ])
