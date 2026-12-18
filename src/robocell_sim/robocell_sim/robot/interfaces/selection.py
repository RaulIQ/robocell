"""Selection of an intermediate goal."""

from typing import Protocol

from robocell_sim.robot.interfaces.space import Cell


class Selection(Protocol):
    """Choose a reachable goal toward a target."""

    def choose(self, robot: Cell, target: Cell) -> tuple[Cell, ...]:
        """Return at most one cell to offer as a goal."""
        ...
