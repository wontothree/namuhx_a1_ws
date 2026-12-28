"""ROS node: read the robot pose and lidars, run MPPI, publish /cmd_vel."""

import csv
from math import atan2, cos, sin
import signal
from threading import Event

from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
import numpy as np
import rclpy
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformException, TransformListener

from mppi_control.algorithms import ALGORITHMS
from mppi_control.costs import ClosedPath, DistanceField, TrackCost
from mppi_control.visualization import Visualizer

from rcl_interfaces.msg import SetParametersResult

STALE = 0.5  # Stop when the pose or a scan is older than this [s]


def yaw_of(q):
    return atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def transform(points, x, y, yaw):
    c, s = cos(yaw), sin(yaw)
    return points @ np.array([[c, s], [-s, c]]) + (x, y)


class MppiNode(Node):
    def __init__(self):
        super().__init__('mppi_node')

        def param(name, default):
            return self.declare_parameter(name, default).value

        file = param('path_file', '')
        if not file:
            raise ValueError('path_file is empty. Start this node with mppi.launch.py')
        with open(file) as stream:
            self.path = ClosedPath([(float(r['x']), float(r['y'])) for r in csv.DictReader(stream)])

        name = param('algorithm', 'mppi')
        dt, horizon, v_max = param('dt', 0.1), param('horizon', 40), param('v_max', 0.25)
        w_max = param('w_max', 1.0)
        common = dict(
            samples=param('samples', 1000), horizon=horizon, dt=dt,
            temperature=param('temperature', 0.3), gamma=param('gamma', 0.015),
            std=(param('std_v', 0.1), param('std_w', 0.8)),
            lower=(param('v_min', 0.0), -w_max), upper=(v_max, w_max), seed=param('seed', 0))
        self.controllers = {}
        for key, algorithm in ALGORITHMS.items():
            options = {k: param(f'{key}.{k}', v) for k, v in algorithm.OPTIONS.items()}
            self.controllers[key] = algorithm(**common, **options)
        if name not in self.controllers:
            raise ValueError(f'Unknown algorithm {name}. Use one of {", ".join(ALGORITHMS)}')
        self.controller = self.controllers[name]
        self.add_on_set_parameters_callback(self.on_parameters)
        
        self.field = DistanceField()
        self.radius = param('robot_radius', 0.18)
        self.cost = TrackCost(
            self.path, self.field, robot_radius=self.radius, max_travel=v_max * horizon * dt,
            weight_path=param('weight_path', 20.0),
            weight_progress=param('weight_progress', 20.0),
            weight_obstacle=param('weight_obstacle', 5.0),
            weight_collision=param('weight_collision', 1000.0),
            safety_margin=param('safety_margin', 0.05),
            obstacle_range=param('obstacle_range', 0.25))

        self.pose = None
        self.pose_time = 0.0
        self.scans = {}   # Lidar points in the map frame, with their time
        self.mounts = {}  # Lidar poses on the robot
        self.travelled = 0.0
        self.last_arc = None
        self.lap = 0
        self.lap_log = []
        self.lap_start = None

        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        self.command = self.create_publisher(Twist, '/cmd_vel', 1)
        self.visualizer = Visualizer(self, self.path)
        self.create_subscription(Odometry, '/ground_truth', self.on_pose, qos_profile_sensor_data)
        for side in ('front', 'back'):
            self.create_subscription(LaserScan, f'/scan_{side}', self.on_scan,
                                     qos_profile_sensor_data)
        self.create_timer(dt, self.control)
        self.get_logger().info(f'{name}: following a {self.path.length:.1f} m loop')

    def on_parameters(self, parameters):
        for parameter in parameters:
            if parameter.name == 'algorithm':
                if parameter.value not in self.controllers:
                    return SetParametersResult(successful=False, reason='unknown algorithm')
                previous = self.controller.nominal
                self.controller = self.controllers[parameter.value]
                self.controller.reset()
                self.controller.nominal = previous  # Continue the current motion.
                self.get_logger().info(f'switched to {parameter.value}')
        return SetParametersResult(successful=True)
    
    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_pose(self, msg):
        p = msg.pose.pose
        self.pose = np.array([p.position.x, p.position.y, yaw_of(p.orientation)])
        self.pose_time = self.now()

    def on_scan(self, msg):
        frame = msg.header.frame_id
        if frame not in self.mounts:
            try:
                t = self.buffer.lookup_transform('base_link', frame, rclpy.time.Time()).transform
            except TransformException:
                return
            self.mounts[frame] = (t.translation.x, t.translation.y, yaw_of(t.rotation))
            if len(self.mounts) == 2:
                self.listener.unregister()  # The lidars are fixed. Stop processing /tf.
        if self.pose is None:
            return
        ranges = np.asarray(msg.ranges)
        angles = msg.angle_min + np.arange(len(ranges)) * msg.angle_increment
        valid = (ranges > msg.range_min) & (ranges < msg.range_max)
        points = ranges[valid, None] * np.stack([np.cos(angles[valid]), np.sin(angles[valid])], 1)
        points = transform(transform(points, *self.mounts[frame]), *self.pose)
        self.scans[frame] = (self.now(), points)

    def control(self):
        now = self.now()
        fresh = (self.pose is not None and now - self.pose_time < STALE and len(self.scans) == 2
                 and all(now - stamp < STALE for stamp, _ in self.scans.values()))
        if not fresh:
            self.command.publish(Twist())
            self.controller.reset()
            self.get_logger().warning('Waiting for /ground_truth and both scans',
                                      throttle_duration_sec=5)
            return

        points = np.vstack([points for _, points in self.scans.values()])
        self.field.build(points, self.pose[:2])
        self.track_progress(now, points)
        v, w = self.controller.solve(self.pose, self.cost)
        if self.cost.collides.all():
            self.command.publish(Twist())
            self.controller.reset()
            self.get_logger().warning('Every sample collides. Stopping', throttle_duration_sec=2)
            return
        message = Twist()
        message.linear.x, message.angular.z = float(v), float(w)
        self.command.publish(message)
        self.visualizer.update(self.pose, self.controller, self.cost, (v, w))

    def track_progress(self, now, points):
        """Print the time, path error and clearance of every lap."""
        arc, error = self.path.locate(self.pose[:2])
        if self.last_arc is None:
            self.lap_start = now
        else:
            half = self.path.length / 2
            self.travelled += (arc - self.last_arc + half) % self.path.length - half
        self.last_arc = arc
        clearance = np.linalg.norm(points - self.pose[:2], axis=1).min() - self.radius
        self.lap_log.append((error, clearance))
        if self.travelled >= (self.lap + 1) * self.path.length:
            self.lap += 1
            errors, clearances = zip(*self.lap_log)
            self.get_logger().info(
                f'lap {self.lap}: {now - self.lap_start:.1f} s, mean error '
                f'{np.mean(errors):.3f} m, max error {max(errors):.3f} m, '
                f'min clearance {min(clearances):.3f} m')
            self.lap_start, self.lap_log = now, []


def main():
    # Handle Ctrl+C and termination here, so that ROS stays up until the stop command is
    # out. Gazebo's drive keeps the last speed, so a missing stop means the robot runs on.
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    stopping = Event()
    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, lambda *_: stopping.set())
    node = MppiNode()
    while not stopping.is_set():
        rclpy.spin_once(node, timeout_sec=0.1)
    node.command.publish(Twist())
    node.command.wait_for_all_acked(Duration(seconds=1))
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
