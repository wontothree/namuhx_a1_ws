"""Standard MPPI, and the parts that the other algorithms share."""

from types import SimpleNamespace

import numpy as np


class MPPI:
    """Standard MPPI for a unicycle robot. Controls are (v, w), states are (x, y, yaw)."""

    OPTIONS = {}

    def __init__(self, *, samples, horizon, dt, temperature, std, lower, upper,
                 gamma=0.015, seed=0, **options):
        if unknown := set(options) - set(self.OPTIONS):
            raise ValueError(f'Unknown options: {", ".join(sorted(unknown))}')
        self.options = SimpleNamespace(**{**self.OPTIONS, **options})
        self.samples, self.horizon, self.dt = samples, horizon, dt
        self.temperature, self.gamma = temperature, gamma
        self.std = np.asarray(std, dtype=float)
        self.lower, self.upper = np.asarray(lower, dtype=float), np.asarray(upper, dtype=float)
        self.rng = np.random.default_rng(seed)
        self.reset()

    def reset(self):
        """Forget the previous solution."""
        self.nominal = np.zeros((self.horizon, 2))
        self.guides = np.empty((0, self.horizon, 3))  # Trajectories of the steps before the last, for RViz
        self.target = np.empty((0, 3))

    def solve(self, state, cost):
        """Return the next control. cost maps (K, T, 3) trajectories to K costs."""
        plan = self.clip(self.plan(state, cost))
        self.optimal = self.rollout(state, plan[None])[0]
        self.nominal = self.shift(plan)
        return plan[0]

    def plan(self, state, cost):
        """Return a (T, 2) plan. Must leave trajectories, costs and weights of a round."""
        controls = self.sample(self.nominal, self.std, self.samples)
        # MPPI's control cost. With gamma equal to the temperature it is the textbook form,
        # which strongly pulls the controls toward zero.
        penalty = self.gamma * np.sum(
            self.nominal * (controls - self.nominal) / self.std**2, axis=(1, 2))
        return self.average(state, cost, controls, penalty)

    def average(self, state, cost, controls, penalty=0.0):
        """Roll out, score and combine samples. Mode averaging happens in the last line."""
        self.trajectories = self.rollout(state, controls)
        self.costs = cost(self.trajectories) + penalty
        self.weights = self.softmax(self.costs)
        return np.einsum('k,ktc->tc', self.weights, controls)

    def sample(self, mean, std, count):
        """Return (count, T, 2) controls around the mean, inside the limits."""
        return self.clip(mean + self.rng.normal(size=(count, *mean.shape)) * std)

    def clip(self, controls):
        return np.clip(controls, self.lower, self.upper)

    def softmax(self, costs):
        weights = np.exp(-(costs - costs.min()) / self.temperature)
        return weights / weights.sum()

    @staticmethod
    def shift(controls):
        """Move (..., T, 2) controls one step ahead for a warm start, repeating the last."""
        return np.concatenate([controls[..., 1:, :], controls[..., -1:, :]], axis=-2)

    def rollout(self, state, controls):
        """Integrate the unicycle model with the midpoint heading."""
        v, w = controls[..., 0], controls[..., 1]
        yaw = state[2] + np.cumsum(w, axis=1) * self.dt
        middle = yaw - w * self.dt / 2
        x = state[0] + np.cumsum(v * np.cos(middle), axis=1) * self.dt
        y = state[1] + np.cumsum(v * np.sin(middle), axis=1) * self.dt
        return np.stack([x, y, yaw], axis=-1)
