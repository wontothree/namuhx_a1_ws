#!/usr/bin/env python3
"""Drive laps along a track's centerline with the MPPI controller only (no A* planner).

  python3 follow_centerline.py circle_track --laps 2 --csv run.csv

Start the simulation with the same map first. The script sends the centerline straight to
Nav2's /follow_path action, so planner_server and bt_navigator are never used. It keeps
sending the next few meters, because on a closed loop the start is also the goal.
Do not click goals in the dashboard while it runs.

Progress uses the localized pose, as the controller does. Errors, clearance and lap times
use Gazebo's ground truth and simulation time.
"""

import argparse
import csv
from math import atan2, cos, hypot, sin
from pathlib import Path
import sys
import time

from geometry_msgs.msg import PoseStamped
from make_tracks import load, ROOT
from nav2_msgs.msg import CollisionMonitorState
from navigation_manager.centerline import CenterlineFollower, RESEND
import rclpy
from rclpy.qos import qos_profile_sensor_data
from ros_gz_interfaces.msg import Contacts

HALF = 0.20      # A1's footprint is a 0.4 m square
EDGE = [k * HALF / 5 for k in range(-5, 6)]
OUTLINE = [p for e in EDGE for p in ((e, -HALF), (e, HALF), (-HALF, e), (HALF, e))]


class Follower(CenterlineFollower):
    """Measure the navigation client's progress against Gazebo and track geometry."""

    def __init__(self, line, shapes):
        super().__init__(line)
        self.shapes = shapes
        self.truth = None        # Latest (time, x, y, yaw)
        self.samples = []
        self.contacts = set()
        self.interventions = 0
        self.monitor_active = False
        self.create_subscription(PoseStamped, '/a1/evaluation_pose', self.on_truth,
                                 qos_profile_sensor_data)
        self.create_subscription(Contacts, '/a1/contacts', self.on_contacts,
                                 qos_profile_sensor_data)
        self.create_subscription(CollisionMonitorState, '/collision_monitor_state',
                                 self.on_monitor, 10)

    def on_truth(self, msg):
        p, q = msg.pose.position, msg.pose.orientation
        yaw = atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        self.truth = (stamp, p.x, p.y, yaw)

    def on_contacts(self, msg):
        for contact in msg.contacts:
            names = {contact.collision1.name, contact.collision2.name}
            others = [n for n in names if not n.startswith(('a1::', 'ground_plane::'))]
            self.contacts.update(name.split('::')[0] for name in others)

    def on_monitor(self, msg):
        active = msg.action_type != CollisionMonitorState.DO_NOTHING
        self.interventions += active and not self.monitor_active
        self.monitor_active = active

    def record(self, lap):
        stamp, x, y, yaw = self.truth
        if self.samples and stamp - self.samples[-1][0] < 0.05:
            return
        error = min(hypot(px - x, py - y) for px, py, _ in self.line)
        c, s = cos(yaw), sin(yaw)
        clearance = min(shape.distance(x + c * u - s * v, y + s * u + c * v)
                        for u, v in OUTLINE for shape in self.shapes)
        self.samples.append((stamp, x, y, yaw, lap, error, clearance))

    def run(self, laps):
        """Return None after all laps, or the reason for stopping early."""
        if not self.client.wait_for_server(timeout_sec=10):
            return 'no /follow_path server. Is the simulation running with this ROS_DOMAIN_ID?'
        deadline = time.monotonic() + 10
        while self.truth is None or self.localized() is None:
            rclpy.spin_once(self, timeout_sec=0.1)
            if time.monotonic() > deadline:
                return 'no robot pose from Gazebo or AMCL'
        self.advance(*self.localized())
        x, y, _ = self.line[self.index]
        if hypot(self.truth[1] - x, self.truth[2] - y) > 1.0:
            return 'A1 is over 1 m from the centerline. Is this the map that is running?'
        first = self.index
        self.contacts.clear()
        self.send()
        lap = 0
        while True:
            rclpy.spin_once(self, timeout_sec=0.1)
            if self.status is not None:
                return f'MPPI gave up on lap {lap + 1} (goal status {self.status})'
            if pose := self.localized():
                self.advance(*pose)
            done = (self.index - first) // len(self.line)
            self.record(min(done, laps - 1) + 1)
            if done > lap:
                lap = done
                print(f'  lap {lap}/{laps} done', flush=True)
                if lap >= laps:
                    return None
            if (self.index - self.sent) * self.step >= RESEND:
                self.send()


def report(node, laps, failure):
    print(f'\n{"lap":>4} {"time [s]":>9} {"mean err [m]":>13} {"max err [m]":>12} '
          f'{"min clearance [m]":>18}')
    for lap in range(1, laps + 1):
        rows = [row for row in node.samples if row[4] == lap]
        if not rows:
            continue
        errors = [row[5] for row in rows]
        note = '  (incomplete)' if failure and lap == node.samples[-1][4] else ''
        print(f'{lap:>4} {rows[-1][0] - rows[0][0]:>9.1f} {sum(errors) / len(errors):>13.3f} '
              f'{max(errors):>12.3f} {min(row[6] for row in rows):>18.3f}{note}')
    print(f'contacts: {", ".join(sorted(node.contacts)) or "none"}')
    print(f'collision monitor interventions: {node.interventions}')
    print(f'result: {"FAILED - " + failure if failure else "completed"}')


def main():
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('track', help='Track folder name')
    parser.add_argument('--laps', type=int, default=1)
    parser.add_argument('--csv', type=Path, help='Save the trajectory to this file')
    args = parser.parse_args()
    folder = ROOT / args.track
    path = folder / 'paths/centerline.csv'
    if args.laps < 1:
        parser.error('--laps must be at least 1')
    if not path.is_file():
        parser.error(f'{path} not found. Add centerline to track.yaml and run make_tracks.py')
    with path.open() as file:
        line = [(float(r['x']), float(r['y']), float(r['yaw'])) for r in csv.DictReader(file)]
    shapes = [item.shape for item in load(folder)[1]]

    rclpy.init()
    node = Follower(line, shapes)
    print(f'{args.track}: {node.length:.1f} m per lap, {args.laps} lap(s), MPPI only')
    try:
        failure = node.run(args.laps)
    except KeyboardInterrupt:
        failure = 'interrupted'
    if rclpy.ok():
        node.stop()
    if node.samples:
        report(node, args.laps, failure)
        if args.csv:
            with args.csv.open('w', newline='') as file:
                writer = csv.writer(file)
                writer.writerow(['time', 'x', 'y', 'yaw', 'lap', 'error', 'clearance'])
                writer.writerows(node.samples)
    else:
        print(f'result: FAILED - {failure}')
    node.destroy_node()
    rclpy.try_shutdown()
    return int(failure is not None)


if __name__ == '__main__':
    sys.exit(main())
