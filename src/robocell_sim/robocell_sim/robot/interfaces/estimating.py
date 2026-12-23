"""Motion at the last observed target position in odometry."""

from typing import Protocol

from robocell_sim.robot.interfaces.searching import History, Point

Estimate = tuple[int, Point, Point, bool] | tuple[()]


class Estimating(Protocol):
    """Estimate motion from one continuous sequence of marker captures."""

    def __call__(self) -> Estimate:
        """Supply capture ns, position in m, velocity in m/s and validity."""
        ...

    def continuous(self) -> History:
        """Keep all consecutive captures since the most recent interruption."""
        ...

    def recent(self) -> History:
        """Isolate the latest movement uninterrupted by loss."""
        ...

    def velocity(self) -> Point:
        """Fit both odometry components or hold for uncertain motion."""
        ...
