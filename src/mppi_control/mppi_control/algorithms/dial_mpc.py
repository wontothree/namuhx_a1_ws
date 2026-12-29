"""DIAL-MPC: several rounds of MPPI on spline nodes, with shrinking noise."""

import numpy as np

from mppi_control.algorithms.mppi import MPPI


class DIALMPC(MPPI):
    """Diffusion-inspired annealing MPC (Xue et al., ICRA 2025, arXiv:2409.15610).

    The plan is a smooth spline through a few nodes. Every round perturbs the nodes, takes
    MPPI's weighted average, and repeats around it with less noise. Noise also grows along
    the horizon, because later nodes will be refined again in later control steps.
    """

    OPTIONS = {
        'iterations': 4,         # Annealing rounds per control step
        'nodes': 6,              # Spline nodes over the horizon
        'round_factor': 0.5,     # Noise of a round, relative to the round before
        'horizon_factor': 0.9,   # Noise of a node, relative to the node after it
        'std_scale': 1.0,        # Noise of the last node in the first round, relative to std
    }

    def __init__(self, **arguments):
        super().__init__(**arguments)
        o = self.options
        if self.samples < 2 * o.iterations:
            raise ValueError('DIAL-MPC needs at least 2 samples per iteration')
        self.times = np.linspace(0, self.horizon - 1, o.nodes)
        self.basis = quadratic_spline(self.times, np.arange(self.horizon))

    def plan(self, state, cost):
        o = self.options
        steps = np.arange(self.horizon)
        nodes = np.stack([np.interp(self.times, steps, u) for u in self.nominal.T], axis=1)
        std = o.std_scale * o.horizon_factor ** np.arange(o.nodes)[::-1, None] * self.std
        rounds = []
        for k in range(o.iterations):
            count = self.samples // o.iterations - 1
            noisy = self.sample(nodes, std * o.round_factor**k, count)
            noisy = np.concatenate([noisy, nodes[None]])  # Also try the current plan.
            nodes = self.average(state, cost, noisy)
            rounds.append(self.basis @ nodes)
        self.guides = self.rollout(state, self.clip(np.stack(rounds)))
        return rounds[-1]

    def rollout(self, state, controls):
        if controls.shape[1] == self.options.nodes:
            controls = self.clip(self.basis @ controls)
        return super().rollout(state, controls)


def quadratic_spline(nodes, points):
    """Return the matrix that turns node values into quadratic spline values at points."""
    middle = (nodes[1:] + nodes[:-1]) / 2
    knots = np.concatenate([[nodes[0]] * 3, middle[1:-1], [nodes[-1]] * 3])

    def basis(x):
        # Cox-de Boor recursion. The last point belongs to the last interval.
        x = np.minimum(np.asarray(x, dtype=float), knots[-1] - 1e-9)[:, None]
        value = ((knots[:-1] <= x) & (x < knots[1:])).astype(float)
        for degree in (1, 2):
            left, right = knots[:-degree - 1], knots[degree + 1:]
            up = knots[degree:-1] - left
            down = right - knots[1:-degree]
            value = (np.where(up > 0, (x - left) / np.where(up > 0, up, 1), 0) * value[:, :-1]
                     + np.where(down > 0, (right - x) / np.where(down > 0, down, 1), 0)
                     * value[:, 1:])
        return value

    return basis(points) @ np.linalg.inv(basis(nodes))
