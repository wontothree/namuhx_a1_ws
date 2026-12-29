"""Check Nav2 Jazzy trajectory layout and the viewer's bounded replay buffer."""

from time import monotonic
from types import SimpleNamespace
import unittest

import numpy as np

from namuhx_a1_gazebo.visualization.mppi import (
    PredictionHistory, Sampling, decode_markers, segments,
)


class PredictionTest(unittest.TestCase):
    def setUp(self):
        # Non-divisible strides: candidates 0, 2 and time indices 0, 2, 4.
        self.profile = Sampling(3, 5, .05, 2, 2)
        self.msg = SimpleNamespace(markers=[])
        for i in range(11):
            t = (i % 3) * 2 / 5
            self.msg.markers.append(SimpleNamespace(
                id=i, type=2, SPHERE=2, action=0, ADD=0,
                ns='Candidate Trajectories' if i < 6 else 'Optimal Trajectory',
                header=SimpleNamespace(frame_id='odom'),
                color=SimpleNamespace(g=t, b=1-t),
                pose=SimpleNamespace(position=SimpleNamespace(x=float(i), y=3., z=0.)),
            ))

    @staticmethod
    def transform(points, frame):
        return np.array(points) if frame == 'odom' else np.empty((0, 3))

    def decode(self):
        return decode_markers(self.msg, self.profile, self.transform)

    def test_paths_are_disjoint_and_optimal_is_from_same_tick(self):
        paths, best = self.decode()
        self.assertEqual(paths.shape, (2, 3, 3))
        np.testing.assert_array_equal(segments(paths)[:, :, 0], [[0, 1], [1, 2], [3, 4], [4, 5]])
        np.testing.assert_array_equal(best[:, 0], [6, 7, 8, 9, 10])
        self.assertEqual(Sampling(1800, 80, .05, 100, 8).shape, (18, 10))

    def test_incomplete_or_incompatible_marker_stream_is_rejected(self):
        m = self.msg.markers[2]
        for obj, key, bad in (
            (m, 'id', 1), (m, 'action', 2), (m, 'type', 1), (m, 'ns', 'other'),
            (m.header, 'frame_id', 'map'), (m.color, 'g', 0.), (m.pose.position, 'x', np.nan),
        ):
            with self.subTest(key=key):
                original = getattr(obj, key)
                setattr(obj, key, bad)
                self.assertIsNone(self.decode())
                setattr(obj, key, original)
        self.assertIsNone(decode_markers(self.msg, None, self.transform))
        for marker in self.msg.markers:
            marker.header.frame_id = 'unknown'
        self.assertIsNone(self.decode())
        self.msg.markers.pop(0)
        self.assertIsNone(self.decode())
        with self.assertRaises(ValueError):
            Sampling(3, 5, .05, 0, 2)

    def test_replay_rotates_to_robot_coordinates_and_rejects_duplicates(self):
        history = PredictionHistory(self.profile)
        paths, best = self.decode()
        axes = np.array([[1., 2., 0.], [1., 3., 0.]])
        cmd = SimpleNamespace(linear=SimpleNamespace(x=.25), angular=SimpleNamespace(z=-.5))
        history.capture(1., paths, best, best, np.zeros((2, 3)), cmd)
        self.assertFalse(history.frames)
        for _ in range(2):
            history.capture(1., paths, best, best, axes, cmd)
        frame, = history.response(0)['frames']
        self.assertEqual(frame['paths'][0][0], [1000, 1000])
        self.assertEqual(frame['optimal'][0], [1000, -5000])
        self.assertEqual(frame['plan'], frame['optimal'])
        self.assertEqual(frame['cmd'], [.25, -.5])
        self.assertFalse(history.response(1.)['frames'])

    def test_ring_expiry_and_goal_changes(self):
        history = PredictionHistory(self.profile)
        paths, best = self.decode()
        axes = np.array([[0., 0., 0.], [1., 0., 0.]])
        def push(stamp):
            history.capture(stamp, paths, best, None, axes, None)

        now = monotonic()
        history.live = True
        for i in range(81):
            push(now - (80-i)*.1)
        self.assertEqual(len(history.frames), 80)
        self.assertTrue(history.response(now)['live'])
        self.assertEqual(len(history.response(now-.05)['frames']), 1)
        history.start_mission(now+.1)
        push(now)
        self.assertIsNone(history.response(0)['start'])
        self.assertFalse(history.response(0)['live'])
        push(now+.2)
        push(now+2.)
        self.assertEqual(history.response(0)['start'], now+2.)
        self.assertEqual(len(history.frames), 1)
