"""Start the Small House compatibility stack."""

from namuhx_a1_gazebo.simulation.small_house.bringup import description


def generate_launch_description():
    """Configure the Small House supervisor for this launch mode."""
    return description(simulation_only=False)
