"""Motion of the kinematic target in the MuJoCo workshop."""

import math
from dataclasses import dataclass
from typing import final, override

import mujoco

from robocell_sim.hardware.interfaces.prop import Prop


@final
@dataclass(frozen=True)
class Cube(Prop):
    """A movable target independent of the wheel drives."""

    _data: mujoco.MjData
    _index: int
    _height: float
    _spawn: tuple[float, float, float]

    @override
    def place(self) -> None:
        """Place the target at its configured planar pose and center height."""
        self._data.mocap_pos[self._index] = (
            self._spawn[0],
            self._spawn[1],
            self._height,
        )
        self._data.mocap_quat[self._index] = (
            math.cos(self._spawn[2] / 2),
            0,
            0,
            math.sin(self._spawn[2] / 2),
        )

    @override
    def move(self, velocity: tuple[float, float], elapsed: float) -> None:
        """Advance a planar command within the scene's prop bounds."""
        distance, turn = velocity[0] * elapsed, velocity[1] * elapsed
        west, east, south, north = self._data.model.numeric("prop_bounds").data
        position = self._data.mocap_pos[self._index]
        rotation = self._data.mocap_quat[self._index]
        heading = 2 * math.atan2(rotation[3], rotation[0])
        middle = heading + turn / 2
        position[0] = max(
            west, min(east, position[0] + distance * math.cos(middle))
        )
        position[1] = max(
            south, min(north, position[1] + distance * math.sin(middle))
        )
        rotation[:] = (
            math.cos((heading + turn) / 2),
            0,
            0,
            math.sin((heading + turn) / 2),
        )

    @override
    def pose(self) -> tuple[float, float, float]:
        """Read the position and heading in MuJoCo world coordinates."""
        position = self._data.mocap_pos[self._index]
        rotation = self._data.mocap_quat[self._index]
        return (
            float(position[0]),
            float(position[1]),
            2 * math.atan2(rotation[3], rotation[0]),
        )
