"""Gymnasium entry point for the headless recovery experiment."""

from math import pi
from typing import Any, override

import gymnasium as gym
import numpy as np
from gymnasium.spaces import Box, Dict

from robocell_sim.corner import Bend
from robocell_sim.play import (
    BOUNDS,
    Action,
    Episode,
    Info,
    Observation,
    Result,
)


class Recovery(gym.Env[dict[str, Any], Action]):
    """Expose the recovery trial through the standard Gymnasium API."""

    def __init__(self) -> None:
        self._episode = Episode(Bend())
        bounds = np.array(BOUNDS, np.float32)
        self.action_space = Box(-bounds, bounds)
        pose = np.array([10, 10, pi], np.float32)
        self.observation_space = Dict(
            {
                "pose": Box(-pose, pose),
                "position": Box(-10, 10, (2,), np.float32),
                "map": Box(-1, 100, (80, 80), np.int8),
                "time": Box(0, 8, (1,), np.float32),
                "age": Box(-1, 8, (1,), np.float32),
                "frame": Box(0, 2, (1,), np.int8),
                "id": Box(-1, 1, (1,), np.int32),
            }
        )

    @override
    def reset(
        self, *, seed: int | None = None, options: dict[str, Any] | None = None
    ) -> tuple[Observation, Info]:
        super().reset(seed=seed)
        self._episode, view, info = self._episode.reset(
            self.np_random_seed, {} if options is None else options
        )
        return view, info

    @override
    def step(self, action: Action) -> Result:
        self._episode, result = self._episode.step(action)
        return result

    @override
    def close(self) -> None:
        self._episode = self._episode.close()


gym.register("RoboCell-Recovery-v0", entry_point="robocell_sim.environment:Recovery")
