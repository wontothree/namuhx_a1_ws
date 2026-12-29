"""Path-following and obstacle costs shared by every algorithm."""

import numpy as np


class ClosedPath:
    """A closed loop of points, such as a track centerline."""

    def __init__(self, points):
        self.points = np.asarray(points, dtype=float)
        steps = np.linalg.norm(np.roll(self.points, -1, axis=0) - self.points, axis=1)
        self.length = steps.sum()
        self.arc = np.concatenate([[0.0], np.cumsum(steps)[:-1]])
        self.index = None

    def locate(self, position, reach=1.0):
        """Return (arc length, distance) of the nearest point, searching near the last one."""
        n = len(self.points)
        if self.index is None:
            ids = np.arange(n)
        else:
            width = int(reach / self.length * n)
            ids = np.arange(self.index - width, self.index + width + 1) % n
        distance = np.linalg.norm(self.points[ids] - position, axis=1)
        best = distance.argmin()
        self.index = int(ids[best])
        return self.arc[self.index], distance[best]

    def window(self, behind, ahead):
        """Return the points around the robot and their arc length relative to it."""
        n = len(self.points)
        step = self.length / n
        offsets = np.arange(-int(behind / step), int(ahead / step) + 1)
        return self.points[(self.index + offsets) % n], offsets * step


class DistanceField:
    """Distance to the nearest lidar point, on a square grid around the robot."""

    def __init__(self, size=3.0, resolution=0.05):
        self.half, self.resolution = size / 2, resolution
        cells = round(size / resolution)
        axis = (np.arange(cells) + 0.5) * resolution - self.half
        self.cells = np.stack(np.meshgrid(axis, axis, indexing='ij'), axis=-1).reshape(-1, 2)
        self.shape = (cells, cells)
        self.origin = np.zeros(2)
        self.values = np.full(self.shape, np.inf)

    def build(self, points, center):
        self.origin = np.asarray(center, dtype=float)
        local = points - self.origin
        local = local[np.abs(local).max(axis=1) < self.half + 0.5]
        if len(local) == 0:
            self.values = np.full(self.shape, np.inf)
            return
        squared = ((self.cells**2).sum(axis=1)[:, None] - 2 * self.cells @ local.T
                   + (local**2).sum(axis=1))
        self.values = np.sqrt(np.maximum(squared.min(axis=1), 0)).reshape(self.shape)

    def lookup(self, positions):
        """Return distances. Positions off the grid count as clear."""
        ids = np.floor((positions - self.origin + self.half) / self.resolution).astype(int)
        inside = np.all((ids >= 0) & (ids < self.shape[0]), axis=-1)
        ids = np.clip(ids, 0, self.shape[0] - 1)
        return np.where(inside, self.values[ids[..., 0], ids[..., 1]], np.inf)


class TrackCost:
    """Stay near the path, move along it, and keep away from obstacles."""

    def __init__(self, path, field, *, weight_path, weight_progress, weight_obstacle,
                 weight_collision, robot_radius, safety_margin, obstacle_range, max_travel):
        self.path, self.field = path, field
        self.weight_path, self.weight_progress = weight_path, weight_progress
        self.weight_obstacle, self.weight_collision = weight_obstacle, weight_collision
        self.body, self.radius = robot_radius, robot_radius + safety_margin
        self.range = obstacle_range
        self.max_travel = max_travel
        self.collides = None

    def window(self):
        return self.path.window(behind=0.5, ahead=self.max_travel + 0.5)

    def window_points(self):
        return self.window()[0]

    def __call__(self, trajectories):
        positions = trajectories[..., :2]
        points, arc = self.window()
        # Every second step is enough to follow the path, and halves the work.
        sparse = positions[:, 1::2]
        squared = ((sparse**2).sum(axis=-1)[..., None] - 2 * sparse @ points.T
                   + (points**2).sum(axis=1))
        nearest = squared.argmin(axis=-1)
        error = np.maximum(squared.min(axis=-1), 0).mean(axis=1)
        progress = arc[nearest[:, -1]]

        clearance = self.field.lookup(positions) - self.radius
        # Hitting something rules a trajectory out. Entering the safety margin costs per
        # step, so that a robot already inside it can tell which way leads out.
        self.collides = (clearance < self.body - self.radius).any(axis=1)
        inside = (clearance < 0).mean(axis=1)
        closeness = np.clip(1 - clearance / self.range, 0, 1) ** 2
        return (self.weight_path * error - self.weight_progress * progress
                + self.weight_obstacle * closeness.mean(axis=1)
                + self.weight_collision * (self.collides + inside))
