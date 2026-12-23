"""Progress of an unseen marker along a supported route."""

from typing import Protocol

from robocell_sim.robot.interfaces.estimating import Estimate
from robocell_sim.robot.interfaces.searching import Point, Trail

Goal = tuple[Point, float] | tuple[()]
Prediction = tuple[Point, Goal, float] | tuple[()]


class Forecasting(Protocol):
    """Keep predictions and stand-off goals separate from observations."""

    def predict(self, motion: Estimate, now: int, robot: Point) -> Prediction:
        """Estimate map position, reachable pose and unrepresented metres."""
        ...

    def advance(self, travel: float, robot: Point) -> Prediction:
        """Represent travel up to the last known point on the path."""
        ...

    def standoff(self, route: Trail, robot: Point) -> Goal:
        """Offer a pose only if the robot can approach it from behind."""
        ...

    def locate(self, travel: float) -> tuple[Trail, float]:
        """Trace the positive distance supported by the validated path."""
        ...

    def aim(self, path: Trail) -> Goal:
        """Align the camera with the outgoing leg at the stand-off."""
        ...
