"""Trajectory evidence and planning constraints in the current map."""

from typing import Protocol

from robocell_sim.robot.interfaces.passages import Region
from robocell_sim.robot.interfaces.resolving import Reason
from robocell_sim.robot.interfaces.searching import History, Point, Trail

Route = tuple[Reason, Trail, Region]


class Mapping(Protocol):
    """Relate a continuous observed trajectory to one map snapshot."""

    def resolve(self, history: History, robot: Point) -> Route:
        """Transform the observations and the resulting destination."""
        ...

    def aligned(self) -> bool:
        """Verify the frame, scale and dimensions of the occupancy grid."""
        ...
