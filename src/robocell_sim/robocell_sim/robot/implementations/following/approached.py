"""A waypoint separated from the target's occupied cell."""

from collections.abc import Sequence
from dataclasses import dataclass
from math import dist, isfinite
from typing import final

Point = tuple[float, float]


def bend(robot: Point, goal: Point, trail: Sequence[Point]) -> Point:
    """Keep the bend between the nearest observed track point and the goal."""
    if not trail:
        return goal
    nearest = min(range(len(trail)), key=lambda index: dist(robot, trail[index]))
    start = trail[nearest]
    length = dist(start, goal)
    if length < 0.1:
        return goal
    dx, dy = goal[0] - start[0], goal[1] - start[1]

    def deviation(point: Point) -> float:
        return abs((point[0] - start[0]) * dy - (point[1] - start[1]) * dx) / length

    corner = max(trail[nearest:], key=deviation)
    return corner if deviation(corner) > 0.12 and dist(corner, robot) > 0.7 else goal


def route(
    points: Sequence[Point], distance: float, target: Point, robot: Point,
) -> tuple[Point, ...]:
    """Offer a measured route only when it extends behind a receding target."""
    separation = dist(target, robot)
    if separation <= distance:
        return ()
    remaining = distance
    end = target
    trail = tuple(points)
    for index in reversed(range(len(trail))):
        start = trail[index]
        segment = dist(start, end)
        if segment >= remaining:
            fraction = remaining / segment
            goal = (
                end[0] + fraction * (start[0] - end[0]),
                end[1] + fraction * (start[1] - end[1]),
            )
            if dist(robot, goal) < separation:
                return (bend(robot, goal, trail[:index + 1]),)
            break
        remaining -= segment
        end = start
    return ()


@final
@dataclass(frozen=True)
class Approached:
    """Keep the stand-off distance plus the target's recent travel toward the robot."""

    _distance: float
    _history: Sequence[tuple[int, Point]] = ()

    def __call__(
        self, target: tuple[float, float], robot: tuple[float, float]
    ) -> tuple[float, float]:
        """Choose a point in front of the target or stay at the robot pose."""
        previous = self._history[0][1] if self._history else target
        if (
            not all(
                isfinite(value) for value in (*previous, *target, *robot, self._distance)
            )
            or self._distance <= 0
        ):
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
