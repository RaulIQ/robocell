"""A destination within the current connected free space."""

from collections.abc import Iterator
from typing import Protocol

from robocell_sim.robot.interfaces.resolving import Cells
from robocell_sim.robot.interfaces.space import Cell


class Destination(Protocol):
    """Select a waypoint with room on every side."""

    def choose(self, tips: Cells, *, frontier: bool) -> Cells:
        """Locate the centre of a forward cross-section or known edge."""
        ...

    def options(self, tips: Cells, *, frontier: bool) -> Iterator[Cell]:
        """Yield clear positions in order of preference."""
        ...

    def fits(self, cell: Cell, radius: int) -> bool:
        """Check that the entire neighbourhood stays inside the passage."""
        ...
