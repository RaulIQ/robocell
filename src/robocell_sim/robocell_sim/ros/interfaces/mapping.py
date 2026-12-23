"""Trajectory evidence and planning constraints in the current map."""

from typing import Protocol

from robocell_sim.robot.interfaces.passages import Region
from robocell_sim.robot.interfaces.resolving import Cells, Choice, Reason
from robocell_sim.robot.interfaces.searching import History, Point, Trail
from robocell_sim.robot.interfaces.space import Cell

Route = tuple[Reason, Trail, Region]


class Mapping(Protocol):
    """Relate a continuous observed trajectory to one map snapshot."""

    def resolve(self, history: History, robot: Point) -> Route:
        """Transform the observations and the resulting destination."""
        ...

    def route(self, trail: Cells, robot: Cell) -> Choice:
        """Check target clearance before requesting a path."""
        ...

    def aligned(self) -> bool:
        """Verify the frame, scale and dimensions of the occupancy grid."""
        ...
