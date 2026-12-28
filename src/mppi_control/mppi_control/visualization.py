"""Publish each MPPI step for RViz. Nothing here affects control."""

from math import atan2, cos, sin

from geometry_msgs.msg import Point, PoseStamped, TransformStamped
from nav_msgs.msg import OccupancyGrid, Odometry, Path
import numpy as np
from rclpy.qos import DurabilityPolicy, qos_profile_sensor_data, QoSProfile
from std_msgs.msg import ColorRGBA
from tf2_ros import TransformBroadcaster
from visualization_msgs.msg import Marker, MarkerArray

SHOWN = 80   # Samples drawn, picked evenly from the lowest to the highest cost
BEST = 10    # Samples with the largest weights, drawn again on top
STRIDE = 4   # Draw every 4th step of a trajectory
RED = (0.9, 0.15, 0.1, 0.35)      # Collides
BLUE = (0.2, 0.45, 0.9, 0.35)     # Does not collide
GREEN = (0.0, 0.65, 0.25, 1.0)    # Largest weights
BROWN = (0.55, 0.3, 0.05, 1.0)    # Guide particles, or the plan after each annealing round


class Visualizer:
    def __init__(self, node, path):
        self.node = node
        self.middle = path.points.mean(axis=0)
        self.odometry = None
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.reference = node.create_publisher(Path, '/mppi/reference', latched)
        self.window = node.create_publisher(Path, '/mppi/window', 1)
        self.plan = node.create_publisher(Path, '/mppi/plan', 1)
        self.target = node.create_publisher(Path, '/mppi/svg_nominal', 1)
        self.samples = node.create_publisher(MarkerArray, '/mppi/samples', 1)
        self.costmap = node.create_publisher(OccupancyGrid, '/mppi/local_costmap', 1)
        self.broadcaster = TransformBroadcaster(node)
        node.create_subscription(Odometry, '/odom', self.on_odometry, qos_profile_sensor_data)
        self.reference.publish(self.line(np.vstack([path.points, path.points[:1]])))

    def on_odometry(self, message):
        self.odometry = message

    def update(self, pose, controller, cost, control):
        """Call once per control step. Topics that nobody watches cost nothing."""
        self.link_map(pose)
        if self.target.get_subscription_count():
            target = controller.target[:, :2]  # SVG-MPPI가 아니면 비어 있음
            self.target.publish(self.line(np.vstack([pose[:2], target]) if len(target) else target))
        if self.plan.get_subscription_count():
            self.plan.publish(self.line(np.vstack([pose[:2], controller.optimal[:, :2]])))
        if self.window.get_subscription_count():
            self.window.publish(self.line(cost.window_points()))
        if self.samples.get_subscription_count():
            self.samples.publish(self.sample_markers(pose, controller, cost, control))
        if self.costmap.get_subscription_count():
            self.costmap.publish(self.grid(cost))

    def link_map(self, pose):
        """Publish map -> odom, so that RViz draws the robot and scans at the true pose."""
        if self.odometry is None:
            return
        t = self.odometry.pose.pose
        yaw = pose[2] - 2 * atan2(t.orientation.z, t.orientation.w)
        message = TransformStamped()
        message.header.stamp = self.node.get_clock().now().to_msg()
        message.header.frame_id, message.child_frame_id = 'map', 'odom'
        x, y = t.position.x, t.position.y
        message.transform.translation.x = pose[0] - cos(yaw) * x + sin(yaw) * y
        message.transform.translation.y = pose[1] - sin(yaw) * x - cos(yaw) * y
        message.transform.rotation.z = sin(yaw / 2)
        message.transform.rotation.w = cos(yaw / 2)
        self.broadcaster.sendTransform(message)

    def header(self, message):
        message.header.frame_id = 'map'
        message.header.stamp = self.node.get_clock().now().to_msg()
        return message

    def line(self, points):
        message = self.header(Path())
        for x, y in points[:, :2]:
            pose = PoseStamped(header=message.header)
            pose.pose.position.x, pose.pose.position.y = float(x), float(y)
            pose.pose.orientation.w = 1.0
            message.poses.append(pose)
        return message

    def marker(self, name, kind, scale):
        marker = self.header(Marker())
        marker.ns, marker.type = name, kind
        marker.pose.orientation.w = 1.0
        marker.scale.x = scale
        return marker

    def trajectories(self, name, trajectories, colors, width, z):
        marker = self.marker(name, Marker.LINE_LIST, width)
        for trajectory, color in zip(trajectories[:, STRIDE - 1::STRIDE], colors):
            points = [Point(x=float(x), y=float(y), z=z) for x, y in trajectory[:, :2]]
            for a, b in zip(points, points[1:]):
                marker.points += [a, b]
            marker.colors += [ColorRGBA(r=color[0], g=color[1], b=color[2], a=color[3])
                              ] * (2 * len(points) - 2)
        return marker

    def sample_markers(self, pose, controller, cost, control):
        order = controller.costs.argsort()
        shown = order[np.linspace(0, len(order) - 1, min(SHOWN, len(order))).astype(int)]
        best = controller.weights.argsort()[-BEST:]
        colors = [RED if cost.collides[k] else BLUE for k in shown]
        text = self.marker('info', Marker.TEXT_VIEW_FACING, 0.0)
        text.scale.z = 0.2
        text.pose.position.x, text.pose.position.y = map(float, self.middle)
        text.pose.position.z = 0.6
        text.color = ColorRGBA(r=0.1, g=0.1, b=0.1, a=1.0)
        # How many samples really share the average. Near 1: a single sample decides.
        effective = 1 / np.sum(controller.weights**2)
        text.text = (f'v={control[0]:.2f} w={control[1]:+.2f}\n'
                     f'effective={effective:.0f}/{len(controller.weights)}\n'
                     f'colliding={100 * cost.collides.mean():.0f}%')
        body = self.marker('robot', Marker.CYLINDER, 2 * cost.body)
        body.scale.y, body.scale.z = body.scale.x, 0.005
        body.pose.position.x, body.pose.position.y = float(pose[0]), float(pose[1])
        body.color = ColorRGBA(r=0.3, g=0.3, b=0.3, a=0.6)
        return MarkerArray(markers=[
            body,
            self.trajectories('samples', controller.trajectories[shown], colors, 0.006, 0.02),
            self.trajectories('best samples', controller.trajectories[best], [GREEN] * len(best),
                              0.012, 0.03),
            self.trajectories('guides', controller.guides, [BROWN] * len(controller.guides),
                              0.02, 0.035),
            text])

    def grid(self, cost):
        """Turn the distance field into a costmap: 100 collides, 1-99 is close, 0 is free."""
        field = cost.field
        clearance = field.values - cost.radius
        values = np.where(clearance < 0, 100, 99 * np.clip(1 - clearance / cost.range, 0, 1)**2)
        message = self.header(OccupancyGrid())
        message.info.resolution = field.resolution
        message.info.width, message.info.height = field.shape
        message.info.origin.position.x = float(field.origin[0] - field.half)
        message.info.origin.position.y = float(field.origin[1] - field.half)
        message.info.origin.orientation.w = 1.0
        message.data = values.T.astype(np.int8).ravel().tolist()
        return message
