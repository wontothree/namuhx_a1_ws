"""Advance a local path window and send FollowPath goals using localization only."""

from math import cos, hypot, sin

from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import FollowPath
from nav_msgs.msg import Path as PathMessage
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.parameter import Parameter
from tf2_ros import Buffer, TransformException, TransformListener

LOOKAHEAD = 5.0  # Path length sent at once [m]. Must stay well above MPPI's 1.4 m goal zone.
RESEND = 1.0     # Send a new window after this much progress [m]


class CenterlineFollower(Node):
    def __init__(self, line):
        super().__init__('centerline_follower',
                         parameter_overrides=[Parameter('use_sim_time', value=True)])
        self.line = line
        points = [(x, y) for x, y, _ in line]
        steps = [hypot(bx - ax, by - ay)
                 for (ax, ay), (bx, by) in zip(points, points[1:] + points[:1])]
        self.length = sum(steps)
        self.step = self.length / len(line)
        self.index = None        # Progress along the line in points. Grows past one lap.
        self.sent = None
        self.status = None       # Final status of the newest goal, once it has one
        self.goal_number = 0
        self.goal_handle = None
        self.client = ActionClient(self, FollowPath, 'follow_path')
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)

    def localized(self):
        try:
            t = self.buffer.lookup_transform('map', 'base_link', rclpy.time.Time())
        except TransformException:
            return None
        return t.transform.translation.x, t.transform.translation.y

    def advance(self, x, y):
        """Move progress to the nearest point, searching only nearby so laps stay distinct."""
        n = len(self.line)
        if self.index is None:
            candidates = range(n)
        else:
            reach = round(1.0 / self.step)
            candidates = range(self.index, self.index + reach)
        self.index = min(candidates, key=lambda k: hypot(self.line[k % n][0] - x,
                                                         self.line[k % n][1] - y))

    def send(self):
        path = PathMessage()
        path.header.frame_id = 'map'
        path.header.stamp = self.get_clock().now().to_msg()
        ahead = min(LOOKAHEAD, 0.6 * self.length)
        for k in range(self.index, self.index + round(ahead / self.step)):
            x, y, yaw = self.line[k % len(self.line)]
            pose = PoseStamped(header=path.header)
            pose.pose.position.x, pose.pose.position.y = x, y
            pose.pose.orientation.z, pose.pose.orientation.w = sin(yaw / 2), cos(yaw / 2)
            path.poses.append(pose)
        goal = FollowPath.Goal(path=path, controller_id='FollowPath',
                               goal_checker_id='general_goal_checker',
                               progress_checker_id='progress_checker')
        self.sent = self.index
        self.goal_number += 1
        number = self.goal_number

        def accepted(future):
            handle = future.result()
            if number != self.goal_number:
                return
            if not handle.accepted:
                self.status = GoalStatus.STATUS_ABORTED
                return
            self.goal_handle = handle
            handle.get_result_async().add_done_callback(finished)

        def finished(future):
            if number == self.goal_number:  # Replaced goals also end. Ignore those.
                self.status = future.result().status

        self.client.send_goal_async(goal).add_done_callback(accepted)

    def stop(self):
        if self.goal_handle is not None and self.status is None:
            future = self.goal_handle.cancel_goal_async()
            rclpy.spin_until_future_complete(self, future, timeout_sec=3)
