"""Read-only view of the Jazzy MPPI visualizer. Never infer costs from marker colors."""

from collections import deque
from dataclasses import dataclass
from math import isfinite
from time import monotonic

import numpy as np


@dataclass(frozen=True)
class Sampling:
    batch: int
    steps: int
    dt: float
    stride: int
    every: int

    def __post_init__(self):
        if min(self.batch, self.steps, self.stride, self.every) < 1 or not (
            isfinite(self.dt) and self.dt > 0
        ):
            raise ValueError('Missing FollowPath sampling parameters')

    @property
    def shape(self):
        return len(range(0, self.batch, self.stride)), len(range(0, self.steps, self.every))


def decode_markers(message, profile, transform):
    """Both marker namespaces are from ONE optimizer tick, unlike independent Path reads.

    Nav2 1.3.13 emits trajectory-major SPHEREs. Check the time ramp and IDs
    before reshaping so a missing marker cannot produce a fictitious connection.
    """
    if message is None or profile is None:
        return None
    rows, cols = profile.shape
    count = rows * cols
    markers = message.markers
    if cols < 2 or len(markers) != count + profile.steps:
        return None
    frame = markers[0].header.frame_id
    if not frame:
        return None
    points = []
    for i, m in enumerate(markers):
        candidate = i < count
        expected = 'Candidate Trajectories' if candidate else 'Optimal Trajectory'
        if (m.ns != expected or m.header.frame_id != frame or m.action != m.ADD
                or m.type != m.SPHERE or m.id != i):
            return None
        if candidate:
            t = (i % cols) * profile.every / profile.steps
            if not (abs(m.color.g - t) < 1e-5 and abs(m.color.b - (1 - t)) < 1e-5):
                return None
        p = m.pose.position
        points.append((p.x, p.y, p.z))
    coords = transform(points, frame)
    if len(coords) != len(points) or not np.isfinite(coords).all():
        return None
    coords[:count, 2] = 0.078
    coords[count:, 2] = 0.106
    return coords[:count].reshape(rows, cols, 3), coords[count:]


def segments(paths):
    """Stack adjacent vertices within each path, never across row boundaries."""
    return np.stack((paths[:, :-1], paths[:, 1:]), axis=2).reshape(-1, 2, 3).astype(np.float32)


def mm(points, origin, rotation):
    return np.rint((points[..., :2] - origin) @ rotation * 1000).astype(np.int32).tolist()


class PredictionHistory:
    """Small in-memory ring. Clients may pause their view without stopping the robot."""

    def __init__(self, profile):
        self.profile = profile
        self.frames = deque(maxlen=80)
        self.last_stamp = None
        self.live = False

    def start_mission(self, now):
        self.frames.clear()
        self.live = False
        # Ignore the previous goal's markers while waiting for a fresh controller tick.
        self.last_stamp = now

    def capture(self, stamp, paths, best, plan, axes, cmd):
        if (self.last_stamp is not None and stamp <= self.last_stamp) or len(axes) != 2:
            return
        origin = axes[0, :2]
        x, y = axes[1, :2] - origin
        if not np.isfinite(axes).all() or np.hypot(x, y) < 1e-6:
            return
        # Coordinates are expressed in base_link, x forward, y left.
        rotation = np.array([[x, -y], [y, x]]) / np.hypot(x, y)
        route = []
        if plan is not None and len(plan):
            start = np.argmin(np.linalg.norm(plan[:, :2] - origin, axis=1))
            route = mm(plan[max(0, start - 6):start + 56], origin, rotation)
        twist = None
        if cmd and isfinite(cmd.linear.x) and isfinite(cmd.angular.z):
            twist = [round(cmd.linear.x, 3), round(cmd.angular.z, 3)]
        if self.frames and stamp - self.last_stamp > 1.5:
            self.frames.clear()
        self.frames.append({
            'stamp': stamp, 'paths': mm(paths, origin, rotation),
            'optimal': mm(best, origin, rotation), 'plan': route, 'cmd': twist,
            'distance': round(float(np.linalg.norm(np.diff(best[:, :2], axis=0), axis=1).sum()), 3),
        })
        self.last_stamp = stamp

    def response(self, since):
        p = self.profile
        fresh = bool(self.live and self.frames and monotonic() - self.last_stamp < 0.65)
        if self.frames and since > self.last_stamp:
            since = 0
        return {
            'live': fresh,
            'start': self.frames[0]['stamp'] if self.frames else None,
            'batch': p.batch if p else None,
            'dt': p.dt if p else None,
            'every': p.every if p else None,
            'steps': p.steps if p else None,
            'frames': [f for f in self.frames if f['stamp'] > since],
        }
