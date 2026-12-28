"""Sampling-based MPC algorithms. Pure NumPy, with no ROS, so they can be tested alone.

`samples` is the total number of rollouts per control step for every algorithm, so that
they are compared with the same budget. To add one, write a file with a subclass of MPPI
that has its own plan(), and add it to ALGORITHMS. Its OPTIONS become ROS parameters named
<algorithm>.<option>.
"""

from mppi_control.algorithms.dial_mpc import DIALMPC
from mppi_control.algorithms.mppi import MPPI
from mppi_control.algorithms.svg_mppi import SVGMPPI

ALGORITHMS = {'mppi': MPPI, 'svg_mppi': SVGMPPI, 'dial_mpc': DIALMPC}
