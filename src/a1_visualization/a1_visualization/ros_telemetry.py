"""ROS-only Nav2 telemetry and coordinate transforms shared by scene providers."""

from time import monotonic

from geometry_msgs.msg import PolygonStamped, PoseWithCovarianceStamped, Twist
from nav2_msgs.msg import CollisionMonitorState, ParticleCloud
from nav_msgs.msg import OccupancyGrid, Odometry, Path
from navigation_manager.health import MAX_TF_SKEW_NS
from navigation_manager.sensors import SCAN_TOPICS
import numpy as np
from rclpy.qos import DurabilityPolicy, qos_profile_sensor_data, QoSProfile
from rclpy.time import Time
from sensor_msgs.msg import JointState, LaserScan
from tf2_ros import Buffer, TransformException, TransformListener
from trimesh.transformations import quaternion_matrix
from visualization_msgs.msg import MarkerArray

TELEMETRY = {
    'front': (SCAN_TOPICS['front'], LaserScan),
    'back': (SCAN_TOPICS['back'], LaserScan),
    'amcl': ('/amcl_pose', PoseWithCovarianceStamped),
    'particles': ('/particle_cloud', ParticleCloud),
    'plan': ('/plan', Path),
    'optimal': ('/optimal_trajectory', Path),
    'candidates': ('/trajectories', MarkerArray),
    'costmap': ('/global_costmap/costmap', OccupancyGrid),
    'local_costmap': ('/local_costmap/costmap', OccupancyGrid),
    'guard': ('/collision_monitor_state', CollisionMonitorState),
    'footprint': ('/local_costmap/published_footprint', PolygonStamped),
    'raw': ('/cmd_vel_nav', Twist),
    'smoothed': ('/cmd_vel_smoothed', Twist),
    'drive': ('/cmd_vel', Twist),
    'odom': ('/odom', Odometry),
    'wheels': ('/joint_states', JointState),
}


def xyz(point):
    return point.x, point.y, point.z


def wxyz(quaternion):
    return quaternion.w, quaternion.x, quaternion.y, quaternion.z


def pose_values(pose):
    return xyz(pose.position), wxyz(pose.orientation)


def rotate(points, rotation):
    return np.asarray(points) @ quaternion_matrix(wxyz(rotation))[:3, :3].T


class Telemetry:
    def __init__(self, node):
        self.samples = {}
        self.dynamic = None
        self.walker = None
        self.tf = Buffer(node=node)
        self.listener = TransformListener(self.tf, node)
        # AMCL may not publish again while parked. Request the last estimate on late join.
        pose_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        for key, (topic, message_type) in TELEMETRY.items():
            qos = pose_qos if key == 'amcl' else qos_profile_sensor_data
            node.create_subscription(
                message_type, topic, lambda msg, k=key: self.save(k, msg), qos
            )

    def save(self, key, msg):
        now = monotonic()
        if key == 'odom':
            # Record motion at the subscription rate, including a short move between UI ticks.
            twist = msg.twist.twist
            previous = self.samples.get('odom')
            if not (abs(twist.linear.x) < 0.001 and abs(twist.angular.z) < 0.001) or (
                previous and now - previous[1] > 1.0
            ):
                self.samples['last_motion'] = (None, now)
        self.samples[key] = (msg, now)

    def localization_current(self, odom):
        # AMCL keeps broadcasting map→odom even when parked without a new particle update.
        try:
            stamp = self.tf.lookup_transform('map', 'odom', Time()).header.stamp
        except TransformException:
            return False
        t = Time.from_msg(stamp).nanoseconds
        return t > 0 and abs(Time.from_msg(odom.header.stamp).nanoseconds - t) <= MAX_TF_SKEW_NS

    def frame_points(self, points, frame, reference='map'):
        points = np.asarray(points).reshape(-1, 3)
        if not frame or not len(points) or not np.isfinite(points).all():
            return np.empty((0, 3))
        if frame == reference:
            return points
        try:
            tf = self.tf.lookup_transform(reference, frame, Time()).transform
        except TransformException:
            return np.empty((0, 3))
        return rotate(points, tf.rotation) + xyz(tf.translation)
