"""A waypoint separated from the target's occupied cell."""

from dataclasses import dataclass
from math import dist, isfinite
from typing import final

from robocell_sim.robot.interfaces.searching import History, Point


@final
@dataclass(frozen=True)
class Approached:
    """Allow extra space for a target approaching the robot."""

    _distance: float
    _history: History = ()

    def __call__(self, target: Point, robot: Point) -> Point:
        """Choose a point in front of the target or stay at the robot pose."""
        previous = self._history[0][1] if self._history else target
        values = (*previous, *target, *robot, self._distance)
        if not all(map(isfinite, values)) or self._distance <= 0:
            error = (
                "Approach requires finite coordinates and a positive distance"
            )
            raise ValueError(error)
        separation = dist(target, robot)
        distance = self._distance + max(0.0, dist(previous, robot) - separation)
        if separation <= distance:
            return robot
        return (
            target[0] + (robot[0] - target[0]) * distance / separation,
            target[1] + (robot[1] - target[1]) * distance / separation,
        )
