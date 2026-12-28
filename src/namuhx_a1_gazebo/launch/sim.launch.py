"""Minimal simulation: Gazebo Harmonic, the A1 robot and a ROS bridge. Nothing else.
 
  ros2 launch namuhx_a1_gazebo sim.launch.py map:=circle_track gui:=true
 
Subscribes: /cmd_vel
Publishes:  /odom (wheel odometry), /ground_truth (exact pose), /scan_front, /scan_back,
            /joint_states, /tf, /clock
"""
 
from pathlib import Path
import xml.etree.ElementTree as ET
 
from ament_index_python.packages import get_package_share_path
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import xacro
 
TRACKS = Path(__file__).resolve().parent.parent / 'tracks'
MAPS = sorted(p.parent.parent.name for p in TRACKS.glob('*/worlds/small_house.world'))
 
# Gazebo Harmonic parts of the robot. The original xacro only has Gazebo Classic plugins.
DRIVE = """
<gazebo>
  <plugin filename="gz-sim-diff-drive-system" name="gz::sim::systems::DiffDrive">
    <left_joint>{left}</left_joint>
    <right_joint>{right}</right_joint>
    <wheel_separation>{separation}</wheel_separation>
    <wheel_radius>{radius}</wheel_radius>
    <topic>/cmd_vel</topic>
    <odom_topic>/odom</odom_topic>
    <tf_topic>/tf</tf_topic>
    <frame_id>odom</frame_id>
    <child_frame_id>base_link</child_frame_id>
    <odom_publish_frequency>30</odom_publish_frequency>
    <max_linear_velocity>0.25</max_linear_velocity>
    <min_linear_velocity>-0.12</min_linear_velocity>
    <max_angular_velocity>1.0</max_angular_velocity>
    <min_angular_velocity>-1.0</min_angular_velocity>
  </plugin>
  <plugin filename="gz-sim-odometry-publisher-system"
          name="gz::sim::systems::OdometryPublisher">
    <odom_topic>/ground_truth</odom_topic>
    <tf_topic>/ground_truth/tf</tf_topic>
    <odom_frame>map</odom_frame>
    <robot_base_frame>base_link</robot_base_frame>
    <odom_publish_frequency>50</odom_publish_frequency>
  </plugin>
  <plugin filename="gz-sim-joint-state-publisher-system"
          name="gz::sim::systems::JointStatePublisher">
    <topic>/joint_states</topic>
  </plugin>
</gazebo>
"""
LIDAR = """
<gazebo reference="base_sensor_lidar_{side}">
  <sensor name="lidar_{side}" type="gpu_lidar">
    <topic>/scan_{side}</topic>
    <gz_frame_id>base_sensor_lidar_{side}</gz_frame_id>
    <update_rate>{rate}</update_rate>
    <always_on>true</always_on>
  </sensor>
</gazebo>
"""
BRIDGE = [
    '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
    '/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist',
    '/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry',
    '/ground_truth@nav_msgs/msg/Odometry[gz.msgs.Odometry',
    '/tf@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V',
    '/joint_states@sensor_msgs/msg/JointState[gz.msgs.Model',
    '/scan_front@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan',
    '/scan_back@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan',
]
 
 
def robot_description():
    """Swap the Classic plugins in a1.xacro for Harmonic ones, keeping its values."""
    source = get_package_share_path('namuhx-a1')
    urdf = ET.fromstring(xacro.process_file(str(source / 'urdf/a1.xacro')).toxml())
    drive = urdf.find("./gazebo/plugin[@name='diff_drive_controller']")
    sensors = {side: urdf.find(f"./gazebo[@reference='base_sensor_lidar_{side}']/sensor")
               for side in ('front', 'back')}
    for tag in urdf.findall('gazebo'):
        urdf.remove(tag)
    for mesh in urdf.iter('mesh'):
        mesh.set('filename', (source / 'meshes' / Path(mesh.get('filename')).name).as_uri())
 
    urdf.append(ET.fromstring(DRIVE.format(
        left=drive.findtext('left_joint'), right=drive.findtext('right_joint'),
        separation=drive.findtext('wheel_separation'),
        radius=float(drive.findtext('wheel_diameter')) / 2)))
    for side, original in sensors.items():
        tag = ET.fromstring(LIDAR.format(side=side, rate=original.findtext('update_rate')))
        ray = original.find('ray')
        ray.tag = 'lidar'
        tag.find('sensor').append(ray)
        urdf.append(tag)
    return ET.tostring(urdf, encoding='unicode')
 
 
def start(context):
    world = TRACKS / LaunchConfiguration('map').perform(context) / 'worlds/small_house.world'
    gui = LaunchConfiguration('gui').perform(context) == 'true'
    description = robot_description()
    gazebo = get_package_share_path('ros_gz_sim') / 'launch/gz_sim.launch.py'
    options = '-r' if gui else '-r -s --headless-rendering'
    return [
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(gazebo)),
            launch_arguments={'gz_args': f'{options} {world}',
                              'on_exit_shutdown': 'true'}.items()),
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': description, 'use_sim_time': True}]),
        Node(package='ros_gz_sim', executable='create', output='screen',
             arguments=['-name', 'a1', '-string', description, '-z', '0.012']),
        Node(package='ros_gz_bridge', executable='parameter_bridge', arguments=BRIDGE,
             output='screen'),
    ]
 
 
def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('map', default_value='circle_track', choices=MAPS,
                              description='Track folder to load.'),
        DeclareLaunchArgument('gui', default_value='true', choices=['true', 'false'],
                              description='Open the Gazebo window.'),
        OpaqueFunction(function=start),
    ])
 