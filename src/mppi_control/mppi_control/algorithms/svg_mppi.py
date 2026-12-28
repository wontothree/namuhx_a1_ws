"""SVG-MPPI: guide particles find one mode, and MPPI is guided to it."""

import numpy as np

from mppi_control.algorithms.mppi import MPPI


class SVGMPPI(MPPI):
    """Stein Variational Guided MPPI (Honda et al., ICRA 2024, arXiv:2309.11040).

    1. Move a few guide particles along the gradient of the log optimal distribution. The
       gradient is estimated from samples. As in the authors' code, there is no kernel.
    2. Take the cheapest particle as the target mode.
    3. Fit a Gaussian to the particles' history to choose the noise of every time step.
    4. Run MPPI, guided to that mode.
    """

    OPTIONS = {
        'particles': 4,          # Number of guide particles
        'iterations': 3,         # Gradient steps per control step
        'gradient_samples': 25,  # Rollouts to estimate the gradient of one particle
        'gradient_std': 0.5,     # Noise of those rollouts, relative to std
        'step': 0.5,             # 1 moves a particle all the way to its weighted mean
        'prior': 0.1,            # Pull of the particles toward the previous plan
        'pull': 0.9,             # Pull of MPPI toward the target mode (1 - alpha in the paper)
        'min_std': 0.3,          # Limits of the fitted noise, relative to std
        'max_std': 1.0,
    }

    def reset(self):
        super().reset()
        o = self.options
        used = o.particles * o.iterations * (o.gradient_samples + 1) + 1
        self.remaining = self.samples - used
        if self.remaining < 1:
            raise ValueError(f'The guide particles alone need {used} samples')
        self.particles = self.sample(self.nominal, self.std, o.particles)

    def plan(self, state, cost):
        mode, history, history_costs = self.transport(state, cost)
        self.target = self.rollout(state, mode[None])[0]
        std = self.fit_std(history, self.softmax(history_costs))
        # The paper samples around the previous plan and adds the cost
        #   temperature * pull * (nominal - mode) / std^2 * controls.
        # That weighting turns the Gaussian around the plan into one around the point below,
        # so sampling there is equivalent, and wastes far fewer samples on a long horizon.
        center = self.nominal + self.options.pull * (mode - self.nominal)
        return self.average(state, cost, self.sample(center, std, self.remaining))

    def transport(self, state, cost):
        """Move the particles. Return the best one, and all visited ones with their costs."""
        o, (count, horizon, _) = self.options, self.particles.shape
        history, history_costs = [], []
        for _ in range(o.iterations):
            noise = self.rng.normal(size=(count, o.gradient_samples, horizon, 2))
            nearby = self.clip(self.particles[:, None] + noise * self.std * o.gradient_std)
            costs = cost(self.rollout(state, nearby.reshape(-1, horizon, 2)))
            costs = costs.reshape(count, -1) + self.temperature * o.prior * np.sum(
                ((nearby - self.nominal) / self.std)**2, axis=(2, 3))
            weights = np.stack([self.softmax(row) for row in costs])
            # For Gaussian noise the gradient is (weighted mean - particle) / variance.
            # Scaling the step by the variance gives v and w the same relative step.
            target = np.einsum('gk,gktc->gtc', weights, nearby)
            self.particles = self.particles + o.step * (target - self.particles)
            history.append(self.particles)
            self.guides = self.rollout(state, self.particles)
            history_costs.append(cost(self.guides))
        # The previous plan also competes. Otherwise, when every particle runs into an
        # obstacle, MPPI would be guided into it. (Not in the paper.)
        candidates = np.concatenate([self.particles, self.nominal[None]])
        previous = cost(self.rollout(state, self.nominal[None]))
        mode = candidates[np.concatenate([history_costs[-1], previous]).argmin()]
        self.particles = self.shift(self.particles)
        return mode, np.concatenate(history), np.concatenate(history_costs)

    def fit_std(self, points, density):
        """Fit a Gaussian to (points, density) for each step and control (Guo, 2011)."""
        x = (points - points.mean(axis=0)) / self.std  # (N, T, 2), well scaled
        y = np.maximum(density, 1e-10)
        powers = np.stack([np.ones_like(x), x, x**2], axis=-1)
        weighted = powers * (y**2)[:, None, None, None]
        a = np.einsum('ntci,ntcj->tcij', weighted, powers) + 1e-12 * np.eye(3)
        b = np.einsum('ntci,n->tci', weighted, np.log(y))
        curvature = np.linalg.solve(a, b[..., None])[..., 2, 0]
        # Where the density has no peak, the variance is unknown: explore as much as allowed.
        o = self.options
        std = np.where(curvature < 0, np.sqrt(0.5 / np.maximum(-curvature, 1e-12)), o.max_std)
        return np.clip(std, o.min_std, o.max_std) * self.std
