"""Closed-loop tests without ROS: the circle track, with ideal robot motion."""

import numpy as np
import pytest

from mppi_control.algorithms import ALGORITHMS, MPPI
from mppi_control.algorithms.dial_mpc import quadratic_spline
from mppi_control.costs import ClosedPath, DistanceField, TrackCost

ANGLES = np.linspace(-np.pi / 2, 1.5 * np.pi, 314, endpoint=False)


def circle(x, y, radius, count=200):
    a = np.linspace(0, 2 * np.pi, count, endpoint=False)
    return np.stack([x + radius * np.cos(a), y + radius * np.sin(a)], axis=1)


def drive(name, obstacles, seconds):
    path = ClosedPath(np.stack([2.5 * np.cos(ANGLES), 2.5 + 2.5 * np.sin(ANGLES)], axis=1))
    field = DistanceField()
    controller = ALGORITHMS[name](samples=1000, horizon=40, dt=0.1, temperature=0.3,
                                  std=(0.1, 0.8), lower=(0, -1), upper=(0.25, 1))
    cost = TrackCost(path, field, weight_path=20, weight_progress=20, weight_obstacle=5,
                     weight_collision=1000, robot_radius=0.18, safety_margin=0.05,
                     obstacle_range=0.25, max_travel=1.0)
    walls = np.vstack([circle(0, 2.5, 3.5, 600), circle(0, 2.5, 1.5, 300), *obstacles])
    state, errors, clearances = np.zeros(3), [], []
    for _ in range(int(seconds / 0.1)):
        field.build(walls, state[:2])
        errors.append(path.locate(state[:2])[1])
        control = controller.solve(state, cost)
        state = MPPI.rollout(controller, state, control[None, None])[0, 0]
        clearances.append(np.linalg.norm(walls - state[:2], axis=1).min() - 0.18)
    return state, np.array(errors), np.array(clearances)


@pytest.mark.parametrize('name', ALGORITHMS)
def test_follows_the_path(name):
    state, errors, _ = drive(name, [], 20)
    assert errors.max() < 0.3
    assert np.linalg.norm(state[:2]) > 3  # It went well along the loop.


@pytest.mark.parametrize('name', ALGORITHMS)
def test_passes_an_obstacle_on_the_path(name):
    a = np.deg2rad(-54)
    obstacle = circle(2.5 * np.cos(a), 2.5 + 2.5 * np.sin(a), 0.15, 40)
    state, _, clearances = drive(name, [obstacle], 20)
    assert clearances.min() > 0
    assert np.linalg.norm(state[:2]) > 3


def test_weights_prefer_low_cost():
    controller = MPPI(samples=3, horizon=2, dt=0.1, temperature=0.3, std=(1, 1),
                      lower=(-1, -1), upper=(1, 1))
    weights = controller.softmax(np.array([0.0, 1.0, 1e6]))
    assert np.isclose(weights.sum(), 1) and weights[0] > weights[1] > weights[2]


def test_spline_reproduces_a_parabola():
    nodes, points = np.linspace(0, 39, 6), np.arange(40)
    assert np.allclose(quadratic_spline(nodes, points) @ nodes**2, points**2)


def test_total_rollouts_stay_within_the_budget():
    for algorithm in ALGORITHMS.values():
        controller = algorithm(samples=1000, horizon=40, dt=0.1, temperature=0.3, std=(0.1, 0.8),
                               lower=(0, -1), upper=(0.25, 1))
        used = []

        def cost(trajectories):
            used.append(len(trajectories))
            return np.zeros(len(trajectories))

        controller.solve(np.zeros(3), cost)
        assert 0 < sum(used) <= 1000
