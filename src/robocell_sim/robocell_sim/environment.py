"""Gymnasium entry point for the headless recovery experiment."""

import gymnasium as gym
from robocell_bench.environment import Recovery as Task

from robocell_sim.corner import Bend


def Recovery() -> Task:
    """Run the shared recovery task on the Waffle Pi."""
    return Task(Bend())


gym.register("RoboCell-Recovery-v0", entry_point="robocell_sim.environment:Recovery")
