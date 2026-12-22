"""Wheel travel between consecutive encoder readings."""

import math
from dataclasses import dataclass
from typing import final

from robocell_sim.robot.interfaces.kinematics import Kinematics


@final
@dataclass(frozen=True)
class WheelMotion:
    """Distance and turn implied by the changes in wheel counts."""

    _kinematics: Kinematics
    _resolution: int

    def __call__(self, left: int, right: int) -> tuple[float, float]:
        """Convert ticks to wheel angles before applying the drive geometry."""
        return self._kinematics.velocity(
            left * 2 * math.pi / self._resolution,
            right * 2 * math.pi / self._resolution,
        )
